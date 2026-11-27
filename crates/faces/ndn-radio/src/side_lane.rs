//! The **side lane** of a phy: how a radio face takes a side frame (a channel frame,
//! `ndn_transport::side`) without ever waiting, although every phy's `send` is asynchronous.
//!
//! `Transport::forward_side` is called by the forwarder's reader task. It must queue or refuse at once.
//! A phy has no non-blocking send (`WirelessPhy::send`, `BlePhy`'s `AdvBackend::broadcast` and the Wi-Fi
//! `FrameIo::inject` are all `async`, and the drivers have no try-send), so each phy gets a lane: a
//! bounded queue of side frames and **one writer task** that drains it into the phy.
//!
//! # The rules
//!
//! * **Bounds.** A lane holds at most [`SideLimits::frames`] frames (default 64) and
//!   [`SideLimits::octets`] octets (default 128 KiB). The frame the writer holds mid-send is not
//!   queued. A frame that finds no room is refused [`SideRefused::Full`] on the spot and counted; one
//!   that could never fit the octet bound is [`SideRefused::TooLarge`], because waiting would not help.
//!   A frame that goes to several phys (macrodiversity) is queued on **all** of them or on none: a
//!   frame that reached only some of its phys is not a frame sent.
//! * **Order.** One lane per phy, first in, first out, one writer: frames leave a phy in the order
//!   they were queued.
//! * **One writer at a time per phy; NDN traffic is not queued behind channel frames.** The phy's
//!   send gate is a first-come, first-served semaphore with one permit. The NDN path
//!   ([`SideLane::direct`], used by `send_bytes` and the async `send_side`) takes it for one send, and
//!   the writer takes it for **one frame at a time**, so the two alternate when both have work. A channel
//!   flood delays an NDN packet by the one frame in flight, never by the depth of the queue, and
//!   saturating NDN traffic delays a queued channel frame by one NDN send. When NDN traffic keeps the
//!   phy busy the queue fills and the forwarder's fan-out sees `Full`: a channel frame is lost (the class
//!   is a datagram), an NDN packet is not.
//! * **Lifetime.** The writer task is aborted when the lane is dropped.
//!
//! The async `send_side` does not go through the queue: it waits its turn at the gate like an NDN packet,
//! so it may pass frames already queued by `forward_side`. A caller that needs one order uses one of the
//! two.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

use bytes::Bytes;
use ndn_transport::{FaceError, SIDE_MARKER, SideClass, SideRefused};
use smallvec::SmallVec;
use tokio::sync::{Notify, Semaphore};
use tokio::task::JoinHandle;

/// The bounds of one phy's side queue. Both apply; the frame in flight is not counted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SideLimits {
    /// Most frames queued.
    pub frames: usize,
    /// Most octets queued.
    pub octets: usize,
}

impl Default for SideLimits {
    /// 64 frames and 128 KiB: about two 2,272-octet Wi-Fi frames of airtime per slot at 1 MB/s is far
    /// below this, and a BLE advert queue of 64 is a few KiB. A deeper queue only adds latency to a datagram.
    fn default() -> Self {
        Self {
            frames: 64,
            octets: 128 * 1024,
        }
    }
}

/// What a lane (or a face's lanes together) has done and holds.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SideStats {
    /// Frames waiting in the queue.
    pub queued_frames: usize,
    /// Octets waiting in the queue.
    pub queued_octets: usize,
    /// Frames the phy accepted.
    pub sent: u64,
    /// Frames the phy failed to send (dropped: a side frame is a datagram).
    pub send_errors: u64,
    /// Frames refused `Full` for want of room.
    pub refused_full: u64,
}

impl std::ops::Add for SideStats {
    type Output = SideStats;
    fn add(self, o: SideStats) -> SideStats {
        SideStats {
            queued_frames: self.queued_frames + o.queued_frames,
            queued_octets: self.queued_octets + o.queued_octets,
            sent: self.sent + o.sent,
            send_errors: self.send_errors + o.send_errors,
            refused_full: self.refused_full + o.refused_full,
        }
    }
}

struct State {
    limits: SideLimits,
    frames: VecDeque<Bytes>,
    octets: usize,
}

impl State {
    fn admit(&self, len: usize) -> Result<(), SideRefused> {
        if len > self.limits.octets {
            return Err(SideRefused::TooLarge {
                size: len,
                max: self.limits.octets,
            });
        }
        if self.frames.len() >= self.limits.frames || self.octets + len > self.limits.octets {
            return Err(SideRefused::Full);
        }
        Ok(())
    }
}

struct Shared {
    state: Mutex<State>,
    /// Wakes the writer when a frame is queued.
    wake: Notify,
    /// The phy's send gate: one permit, handed to waiters in the order they asked.
    gate: Semaphore,
    sent: AtomicU64,
    send_errors: AtomicU64,
    refused_full: AtomicU64,
}

/// One phy's side queue and the gate its writer shares with the NDN path. See the module docs.
pub struct SideLane {
    shared: Arc<Shared>,
    writer: Mutex<Option<JoinHandle<()>>>,
}

impl SideLane {
    /// An empty lane with `limits`. No writer runs until [`start`](Self::start).
    pub fn new(limits: SideLimits) -> Self {
        Self {
            shared: Arc::new(Shared {
                state: Mutex::new(State {
                    limits,
                    frames: VecDeque::new(),
                    octets: 0,
                }),
                wake: Notify::new(),
                gate: Semaphore::new(1),
                sent: AtomicU64::new(0),
                send_errors: AtomicU64::new(0),
                refused_full: AtomicU64::new(0),
            }),
            writer: Mutex::new(None),
        }
    }

    /// Change the bounds. Frames already queued stay queued even if they now exceed them.
    pub fn set_limits(&self, limits: SideLimits) {
        self.shared.state.lock().unwrap().limits = limits;
    }

    /// Whether a writer has been started (see [`start`](Self::start)).
    pub fn is_started(&self) -> bool {
        self.writer.lock().unwrap().is_some()
    }

    /// Whether [`try_push_all`](Self::try_push_all) would find room here for a frame: fewer frames
    /// queued than the frame bound and fewer octets than the octet bound (a frame that would
    /// cross the octet bound is refused `Full` all the same, so this is a hint, as room is not
    /// reserved). The read the queue makes first, without the frame.
    pub fn has_room(&self) -> bool {
        let state = self.shared.state.lock().unwrap();
        state.frames.len() < state.limits.frames && state.octets < state.limits.octets
    }

    /// Whether [`try_push_all`](Self::try_push_all) would not refuse a frame of `len` octets
    /// `Full` here: the frame bound and the octet bound, with the frame's own octets counted
    /// (what [`has_room`](Self::has_room) leaves out). A frame that could never fit is refused
    /// `TooLarge`, not `Full`, and waiting does not help it: `true`. Still a hint, as room is not
    /// reserved.
    pub fn has_room_for(&self, len: usize) -> bool {
        let state = self.shared.state.lock().unwrap();
        state.admit(len) != Err(SideRefused::Full)
    }

    /// Start the writer: one task that sends the queued frames, in order, one at a time through
    /// `send`, each under the phy's gate. A send error drops that frame and is counted. Does nothing if
    /// a writer already runs. Refused when there is no Tokio runtime to run it on.
    pub fn start<F, Fut>(&self, send: F) -> Result<(), SideRefused>
    where
        F: Fn(Bytes) -> Fut + Send + 'static,
        Fut: Future<Output = Result<(), FaceError>> + Send + 'static,
    {
        let mut writer = self.writer.lock().unwrap();
        if writer.is_some() {
            return Ok(());
        }
        let rt = tokio::runtime::Handle::try_current().map_err(|_| {
            SideRefused::Io(
                "no Tokio runtime to run this face's side writer on; start the face inside one"
                    .into(),
            )
        })?;
        *writer = Some(rt.spawn(drain(self.shared.clone(), send)));
        Ok(())
    }

    /// Queue `frame` on every lane in `lanes` or on none. Never waits. Refused [`SideRefused::Full`] when
    /// any lane has no room (counted on the lane that had none), [`SideRefused::TooLarge`] when it
    /// could never fit a lane's octet bound. `lanes` must come in one fixed order for every caller
    /// (a face's phy order), which is the lock order.
    pub fn try_push_all(lanes: &[&SideLane], frame: &Bytes) -> Result<(), SideRefused> {
        let len = frame.len();
        let mut guards: SmallVec<[MutexGuard<'_, State>; 2]> = lanes
            .iter()
            .map(|l| l.shared.state.lock().unwrap())
            .collect();
        for (lane, guard) in lanes.iter().zip(guards.iter()) {
            if let Err(e) = guard.admit(len) {
                if e == SideRefused::Full {
                    lane.shared.refused_full.fetch_add(1, Ordering::Relaxed);
                }
                return Err(e);
            }
        }
        for guard in &mut guards {
            guard.frames.push_back(frame.clone());
            guard.octets += len;
        }
        drop(guards);
        for lane in lanes {
            lane.shared.wake.notify_one();
        }
        Ok(())
    }

    /// Run `send` as the NDN path's turn on this phy: wait for the phy's gate, hold it for the
    /// one send. Every direct send to the phy goes through here so that the writer and the NDN path
    /// take turns.
    pub async fn direct<T>(&self, send: impl Future<Output = T>) -> T {
        let _turn = self.shared.gate.acquire().await;
        send.await
    }

    /// What the lane holds and has done.
    pub fn stats(&self) -> SideStats {
        let state = self.shared.state.lock().unwrap();
        SideStats {
            queued_frames: state.frames.len(),
            queued_octets: state.octets,
            sent: self.shared.sent.load(Ordering::Relaxed),
            send_errors: self.shared.send_errors.load(Ordering::Relaxed),
            refused_full: self.shared.refused_full.load(Ordering::Relaxed),
        }
    }
}

impl Drop for SideLane {
    fn drop(&mut self) {
        if let Some(writer) = self.writer.lock().unwrap().take() {
            writer.abort();
        }
    }
}

async fn drain<F, Fut>(shared: Arc<Shared>, send: F)
where
    F: Fn(Bytes) -> Fut,
    Fut: Future<Output = Result<(), FaceError>>,
{
    loop {
        if shared.state.lock().unwrap().frames.is_empty() {
            shared.wake.notified().await;
            continue;
        }
        // Take the gate before the frame, so a frame waiting for its turn is still queued (and counted
        // against the bounds) and the turn is asked for in line behind any NDN send already waiting.
        let turn = shared.gate.acquire().await;
        let frame = {
            let mut state = shared.state.lock().unwrap();
            match state.frames.pop_front() {
                Some(frame) => {
                    state.octets -= frame.len();
                    frame
                }
                None => continue,
            }
        };
        let result = send(frame).await;
        drop(turn);
        match result {
            Ok(()) => shared.sent.fetch_add(1, Ordering::Relaxed),
            Err(e) => {
                tracing::debug!(error = %e, "side frame dropped: the phy refused it");
                shared.send_errors.fetch_add(1, Ordering::Relaxed)
            }
        };
    }
}

/// The refusals every side send makes before the queue is asked, in one order: the stream class and a
/// carrier of 0 are [`SideRefused::NotCarried`] (a radio has no stream, and a phy that frames NDN
/// differently carries none), a frame that does not start with the marker is
/// [`SideRefused::Malformed`] (an NDN packet never takes the side path), and one over `max` is
/// [`SideRefused::TooLarge`] (never fragmented).
pub fn check_side(frame: &[u8], class: SideClass, max: usize) -> Result<(), SideRefused> {
    if class == SideClass::Stream || max == 0 {
        return Err(SideRefused::NotCarried);
    }
    if frame.first() != Some(&SIDE_MARKER) {
        return Err(SideRefused::Malformed);
    }
    if frame.len() > max {
        return Err(SideRefused::TooLarge {
            size: frame.len(),
            max,
        });
    }
    Ok(())
}
