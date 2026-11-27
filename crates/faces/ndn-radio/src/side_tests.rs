//! The non-blocking side path of a [`Radio`] (`Transport::forward_side`): a bounded queue per phy,
//! drained by one task that shares each phy's send gate fairly with NDN packets. The phy here is a
//! `StepPhy`: it records every frame the moment its `send` starts and, when gated, holds each send
//! until the test grants a step, so the order and the timing of the writer are observable without
//! a clock.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use async_trait::async_trait;
use bytes::Bytes;
use ndn_transport::{FaceError, FaceId, SIDE_MARKER, SideClass, SideRefused, Transport};
use tokio::sync::Semaphore;

use super::*;

/// A phy that records what it is asked to send, in order, and can hold each send.
struct StepPhy {
    mtu: usize,
    carries: bool,
    /// `Some`: a send waits for a step (`grant`) after it is recorded. `None`: it returns at once.
    steps: Option<Semaphore>,
    sent: Mutex<Vec<Bytes>>,
    in_flight: AtomicUsize,
    max_in_flight: AtomicUsize,
}

impl StepPhy {
    fn new(mtu: usize, carries: bool, gated: bool) -> Arc<Self> {
        Arc::new(Self {
            mtu,
            carries,
            steps: gated.then(|| Semaphore::new(0)),
            sent: Mutex::new(Vec::new()),
            in_flight: AtomicUsize::new(0),
            max_in_flight: AtomicUsize::new(0),
        })
    }
    fn grant(&self, n: usize) {
        self.steps.as_ref().expect("a gated phy").add_permits(n);
    }
    fn sent(&self) -> Vec<Bytes> {
        self.sent.lock().unwrap().clone()
    }
    /// The most sends that were ever under way at once: one writer at a time means 1.
    fn max_in_flight(&self) -> usize {
        self.max_in_flight.load(Ordering::SeqCst)
    }
    /// Wait (bounded) until the phy has started `n` sends.
    async fn started(&self, n: usize) {
        for _ in 0..2000 {
            if self.sent.lock().unwrap().len() >= n {
                return;
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        panic!("the phy started {} sends, wanted {n}", self.sent().len());
    }
}

#[async_trait]
impl WirelessPhy for StepPhy {
    fn kind(&self) -> PhyKind {
        PhyKind::Wifi
    }
    fn mtu(&self) -> usize {
        self.mtu
    }
    fn range_rank(&self) -> u8 {
        1
    }
    fn carries_side(&self) -> bool {
        self.carries
    }
    async fn send(&self, wire: Bytes) -> Result<(), FaceError> {
        self.sent.lock().unwrap().push(wire);
        let now = self.in_flight.fetch_add(1, Ordering::SeqCst) + 1;
        self.max_in_flight.fetch_max(now, Ordering::SeqCst);
        if let Some(steps) = &self.steps {
            steps.acquire().await.unwrap().forget();
        }
        self.in_flight.fetch_sub(1, Ordering::SeqCst);
        Ok(())
    }
    async fn recv(&self) -> Result<Bytes, FaceError> {
        std::future::pending().await
    }
}

/// A side frame of `len` octets whose second octet is `tag`.
fn marked(tag: u8, len: usize) -> Bytes {
    let mut v = vec![tag; len.max(2)];
    v[0] = SIDE_MARKER;
    Bytes::from(v)
}

fn ndn(tag: u8) -> Bytes {
    Bytes::from(vec![0x05, 0x02, tag, tag])
}

fn radio(phys: &[&Arc<StepPhy>]) -> Radio {
    Radio::broadcast(
        FaceId(1),
        phys.iter()
            .map(|p| (*p).clone() as Arc<dyn WirelessPhy>)
            .collect(),
    )
}

/// A full queue refuses `Full` at once, from a plain `fn` that never yields to the runtime, and room
/// opens only when a frame leaves the queue for the phy. The frame the writer holds mid-send is
/// not queued.
#[tokio::test]
async fn a_full_queue_refuses_at_once_without_awaiting() {
    let phy = StepPhy::new(200, true, true);
    let radio = radio(&[&phy]).with_side_limits(SideLimits {
        frames: 3,
        octets: 1 << 20,
    });
    for i in 0..3 {
        radio
            .forward_side(marked(i, 10), SideClass::Datagram)
            .unwrap();
    }
    // The runtime has not run since the first push: this is refused within one poll.
    assert_eq!(
        radio.forward_side(marked(9, 10), SideClass::Datagram),
        Err(SideRefused::Full)
    );
    assert!(phy.sent().is_empty(), "the refusal gave the writer no turn");

    // The writer takes the first frame and holds it mid-send: one slot is free again.
    phy.started(1).await;
    radio
        .forward_side(marked(3, 10), SideClass::Datagram)
        .unwrap();
    assert_eq!(
        radio.forward_side(marked(4, 10), SideClass::Datagram),
        Err(SideRefused::Full)
    );
    let stats = radio.side_stats();
    assert_eq!(stats.queued_frames, 3);
    assert_eq!(stats.refused_full, 2);
}

/// The octet bound refuses like the frame bound, and a frame that could never fit the queue is
/// `TooLarge` (waiting would not help) rather than `Full`.
#[tokio::test]
async fn the_octet_bound_refuses_full_and_an_unfittable_frame_too_large() {
    let phy = StepPhy::new(200, true, true);
    let radio = radio(&[&phy]).with_side_limits(SideLimits {
        frames: 100,
        octets: 250,
    });
    radio
        .forward_side(marked(1, 200), SideClass::Datagram)
        .unwrap();
    assert_eq!(
        radio.forward_side(marked(2, 100), SideClass::Datagram),
        Err(SideRefused::Full)
    );
    radio
        .forward_side(marked(3, 50), SideClass::Datagram)
        .unwrap();
    assert_eq!(
        radio.forward_side(marked(4, 2), SideClass::Datagram),
        Err(SideRefused::Full),
        "250 octets are queued"
    );
    assert_eq!(radio.side_stats().queued_octets, 250);

    let tight = StepPhy::new(200, true, true);
    let tight_radio = self::radio(&[&tight]).with_side_limits(SideLimits {
        frames: 100,
        octets: 150,
    });
    assert_eq!(
        tight_radio.forward_side(marked(1, 200), SideClass::Datagram),
        Err(SideRefused::TooLarge {
            size: 200,
            max: 150
        })
    );
}

/// Frames leave in the order they were queued, whole and unchanged, on every phy the policy picks.
#[tokio::test]
async fn frames_leave_in_order() {
    let a = StepPhy::new(200, true, false);
    let b = StepPhy::new(120, true, false);
    let radio = radio(&[&a, &b]);
    let frames: Vec<Bytes> = (0..40).map(|i| marked(i, 10 + i as usize)).collect();
    for f in &frames {
        radio.forward_side(f.clone(), SideClass::Datagram).unwrap();
    }
    a.started(40).await;
    b.started(40).await;
    assert_eq!(a.sent(), frames);
    assert_eq!(b.sent(), frames);
}

/// A frame is queued on every phy it would be sent on or on none: one full phy refuses it for all,
/// and the phys with room hold nothing of it.
#[tokio::test]
async fn a_frame_is_queued_on_all_its_phys_or_none() {
    let a = StepPhy::new(200, true, true);
    let b = StepPhy::new(200, true, true);
    let radio = radio(&[&a, &b]).with_side_limits(SideLimits {
        frames: 2,
        octets: 1 << 20,
    });
    // Both phys' writers take frame 0 and hold it, so each queue has room for two more.
    radio
        .forward_side(marked(0, 10), SideClass::Datagram)
        .unwrap();
    a.started(1).await;
    b.started(1).await;
    radio
        .forward_side(marked(1, 10), SideClass::Datagram)
        .unwrap();
    radio
        .forward_side(marked(2, 10), SideClass::Datagram)
        .unwrap();
    assert_eq!(
        radio.forward_side(marked(3, 10), SideClass::Datagram),
        Err(SideRefused::Full)
    );

    // Release only `a`: its queue drains, `b`'s stays full, so a frame still goes nowhere.
    a.grant(2);
    a.started(3).await;
    assert_eq!(
        radio.forward_side(marked(4, 10), SideClass::Datagram),
        Err(SideRefused::Full),
        "b has no room, so the frame is not sent on a alone"
    );
    tokio::time::sleep(Duration::from_millis(20)).await;
    assert_eq!(a.sent().len(), 3, "a sent nothing of the refused frame");
    assert_eq!(
        radio.side_stats().queued_frames,
        2,
        "only b's two frames wait"
    );
}

/// A channel flood does not starve an NDN packet. The writer takes the phy's send gate for one frame
/// at a time and the gate is first come, first served, so an NDN packet that arrives behind a queue of
/// side frames goes out after the one frame in flight, not after the queue.
#[tokio::test]
async fn ndn_packets_are_not_starved_by_a_channel_flood() {
    let phy = StepPhy::new(200, true, true);
    let radio = Arc::new(radio(&[&phy]));
    for i in 0..8 {
        radio
            .forward_side(marked(i, 10), SideClass::Datagram)
            .unwrap();
    }
    phy.started(1).await; // frame 0 is in flight, seven more are queued

    let sender = {
        let radio = radio.clone();
        tokio::spawn(async move { radio.send_bytes(ndn(0xAA)).await })
    };
    tokio::task::yield_now().await;
    tokio::task::yield_now().await;
    phy.grant(100);
    sender.await.unwrap().unwrap();
    phy.started(9).await;
    assert_eq!(phy.max_in_flight(), 1, "one writer at a time on the phy");

    let order: Vec<u8> = phy.sent().iter().map(|f| f[0]).collect();
    assert_eq!(
        order.iter().position(|&b| b == 0x05),
        Some(1),
        "the NDN packet left right after the frame in flight, behind none of the queue: {order:02x?}"
    );
}

/// And the other way round: a saturating NDN sender does not starve a queued side frame, which leaves
/// after the NDN packet in flight and the one the sender queued first.
#[tokio::test]
async fn a_channel_frame_is_not_starved_by_ndn_traffic() {
    let phy = StepPhy::new(200, true, true);
    let radio = Arc::new(radio(&[&phy]));
    let sender = {
        let radio = radio.clone();
        tokio::spawn(async move {
            for i in 0..30 {
                radio.send_bytes(ndn(i)).await.unwrap();
            }
        })
    };
    phy.started(1).await; // NDN packet 0 is in flight
    radio
        .forward_side(marked(7, 10), SideClass::Datagram)
        .unwrap();
    tokio::task::yield_now().await;
    tokio::task::yield_now().await;
    phy.grant(100);
    sender.await.unwrap();
    phy.started(31).await;
    assert_eq!(phy.max_in_flight(), 1, "one writer at a time on the phy");

    let order: Vec<u8> = phy.sent().iter().map(|f| f[0]).collect();
    assert_eq!(
        order.iter().position(|&b| b == SIDE_MARKER),
        Some(1),
        "the side frame took its turn after the NDN packet in flight: {order:02x?}"
    );
}

/// Phys that cannot carry a side frame keep refusing with their reason, and one of them among the phys
/// the policy picks refuses the frame for all: nothing is queued or sent, even on the phys that could.
/// The class rule is the same everywhere: a radio has no stream, so the stream class is `NotCarried`.
#[tokio::test]
async fn an_unsupported_phy_refuses_with_its_reason_and_nothing_is_sent() {
    let plain = StepPhy::new(200, true, false);
    let odd = StepPhy::new(200, false, false);

    let alone = radio(&[&odd]);
    let mixed = radio(&[&plain, &odd]);
    let empty = Radio::broadcast(FaceId(2), Vec::new());
    for r in [&alone, &mixed, &empty] {
        for class in [SideClass::Datagram, SideClass::Stream] {
            assert_eq!(
                r.forward_side(marked(1, 10), class),
                Err(SideRefused::NotCarried)
            );
        }
        assert_eq!(r.side_stats().queued_frames, 0);
    }

    let ok = radio(&[&plain]);
    assert_eq!(
        ok.forward_side(marked(1, 10), SideClass::Stream),
        Err(SideRefused::NotCarried),
        "the radio has no stream"
    );
    assert_eq!(
        ok.forward_side(ndn(1), SideClass::Datagram),
        Err(SideRefused::Malformed),
        "an NDN packet never takes the side path"
    );
    assert_eq!(
        ok.forward_side(Bytes::new(), SideClass::Datagram),
        Err(SideRefused::Malformed)
    );
    assert_eq!(
        ok.forward_side(marked(1, 201), SideClass::Datagram),
        Err(SideRefused::TooLarge {
            size: 201,
            max: 200
        })
    );
    tokio::time::sleep(Duration::from_millis(20)).await;
    assert!(plain.sent().is_empty(), "no refused frame reached a phy");
    assert!(odd.sent().is_empty());
}

/// The phy's send error is the phy's, not the caller's: the frame is dropped, counted, and the writer
/// goes on with the next.
#[tokio::test]
async fn a_failed_phy_send_is_counted_and_the_writer_goes_on() {
    struct Flaky {
        sent: Mutex<Vec<Bytes>>,
    }
    #[async_trait]
    impl WirelessPhy for Flaky {
        fn kind(&self) -> PhyKind {
            PhyKind::Ble
        }
        fn mtu(&self) -> usize {
            100
        }
        fn range_rank(&self) -> u8 {
            1
        }
        fn carries_side(&self) -> bool {
            true
        }
        async fn send(&self, wire: Bytes) -> Result<(), FaceError> {
            let first = self.sent.lock().unwrap().is_empty();
            self.sent.lock().unwrap().push(wire);
            if first {
                Err(FaceError::Io(std::io::Error::other("radio busy")))
            } else {
                Ok(())
            }
        }
        async fn recv(&self) -> Result<Bytes, FaceError> {
            std::future::pending().await
        }
    }
    let phy = Arc::new(Flaky {
        sent: Mutex::new(Vec::new()),
    });
    let radio = Radio::broadcast(FaceId(1), vec![phy.clone() as Arc<dyn WirelessPhy>]);
    radio
        .forward_side(marked(1, 10), SideClass::Datagram)
        .unwrap();
    radio
        .forward_side(marked(2, 10), SideClass::Datagram)
        .unwrap();
    for _ in 0..2000 {
        if radio.side_stats().sent == 1 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    let stats = radio.side_stats();
    assert_eq!((stats.sent, stats.send_errors), (1, 1));
    assert_eq!(phy.sent.lock().unwrap().len(), 2);
}

/// A policy that sends a frame on the phy its second octet names, as a reach-class policy that
/// picks one phy for a class of frames does.
struct ByTag;

impl PhyPolicy for ByTag {
    fn select(&self, wire: &[u8], _phys: &[Arc<dyn WirelessPhy>]) -> SmallVec<[usize; 2]> {
        SmallVec::from_slice(&[usize::from(wire[1])])
    }
}

/// Room is judged for the frame, on the lanes of the phys the policy picks for it: a lane that is
/// full (a phy that never drains) says no to a frame for it and nothing to a frame for the other
/// phy, which `forward_side` takes. Without the frame the answer is the cautious one, every lane.
/// A face that said no for every frame while any lane was full held back, for good, the datagrams
/// of a node whose route's only sink it was, though they went to a phy with room.
#[tokio::test]
async fn room_is_judged_on_the_lanes_of_the_phys_the_policy_picks_for_the_frame() {
    let (stuck, live) = (
        StepPhy::new(200, true, true),
        StepPhy::new(200, true, false),
    );
    let radio = Radio::new(
        FaceId(1),
        vec![stuck.clone() as Arc<dyn WirelessPhy>, live.clone()],
        Arc::new(ByTag),
    )
    .with_side_limits(SideLimits {
        frames: 2,
        octets: 1 << 20,
    });
    // The stuck phy's lane fills (two frames; nothing was awaited, so its writer has not run).
    let mut pushed = 0;
    while radio
        .forward_side(marked(0, 10), SideClass::Datagram)
        .is_ok()
    {
        pushed += 1;
        assert!(pushed < 10, "the lane never filled");
    }
    let (to_stuck, to_live) = (marked(0, 10), marked(1, 10));
    assert!(
        !radio.side_room(SideClass::Datagram),
        "without a frame, a full lane says no"
    );
    assert!(
        !radio.side_room_for(&to_stuck, SideClass::Datagram),
        "a frame for the full lane waits"
    );
    assert!(
        radio.side_room_for(&to_live, SideClass::Datagram),
        "a frame for the phy with room does not wait for the lane it does not go to"
    );
    radio
        .forward_side(to_live.clone(), SideClass::Datagram)
        .expect("what room_for said room for is taken");
    assert_eq!(
        radio.forward_side(to_stuck, SideClass::Datagram),
        Err(SideRefused::Full)
    );
    // A frame that is refused for another reason than room is not one that waits for it.
    assert!(radio.side_room_for(&marked(1, 5_000), SideClass::Datagram));
}

/// The frame's own octets count: a lane under its octet bound with a frame in it has no room for
/// a frame that would cross the bound, which `forward_side` refuses `Full`, and the hint says so
/// (the read without the frame could not).
#[tokio::test]
async fn room_counts_the_octets_of_the_frame() {
    let phy = StepPhy::new(200, true, true);
    let radio = radio(&[&phy]).with_side_limits(SideLimits {
        frames: 8,
        octets: 100,
    });
    radio
        .forward_side(marked(1, 60), SideClass::Datagram)
        .unwrap();
    assert!(radio.side_room(SideClass::Datagram), "60 of 100 octets");
    let frame = marked(1, 60);
    assert!(!radio.side_room_for(&frame, SideClass::Datagram));
    assert_eq!(
        radio.forward_side(frame, SideClass::Datagram),
        Err(SideRefused::Full)
    );
    assert!(radio.side_room_for(&marked(1, 40), SideClass::Datagram));
}
