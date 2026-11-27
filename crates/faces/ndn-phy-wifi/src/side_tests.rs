//! The non-blocking side path of the Wi-Fi faces (`Transport::forward_side` on [`WifiPhy`], and on the
//! [`RunningMedium`](crate::RunningMedium) a `WifiPhy::into_face` mounts): a bounded queue drained by one
//! writer that takes turns with NDN packets at the radio's send gate (`ndn_radio::SideLane`). The
//! radio is a `HoldIo`: it records every frame when its `inject` starts and holds it until the test
//! grants a step.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bytes::Bytes;
use ndn_radio::SideLimits;
use ndn_transport::{FaceId, SIDE_MARKER, SideClass, SideRefused, Transport};

use crate::{CapturedFrame, FaceError, FrameIo, InjectFrame, LoopbackMonitorBus, WifiPhy};

struct HoldIo {
    sent: Mutex<Vec<Bytes>>,
    steps: tokio::sync::Semaphore,
    in_flight: AtomicUsize,
    max_in_flight: AtomicUsize,
}

impl HoldIo {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            sent: Mutex::new(Vec::new()),
            steps: tokio::sync::Semaphore::new(0),
            in_flight: AtomicUsize::new(0),
            max_in_flight: AtomicUsize::new(0),
        })
    }
    fn sent(&self) -> Vec<Bytes> {
        self.sent.lock().unwrap().clone()
    }
    async fn started(&self, n: usize) {
        for _ in 0..2000 {
            if self.sent().len() >= n {
                return;
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        panic!("the radio started {} frames, wanted {n}", self.sent().len());
    }
}

#[async_trait::async_trait]
impl FrameIo for HoldIo {
    async fn inject(&self, frame: InjectFrame) -> Result<(), FaceError> {
        self.sent.lock().unwrap().push(frame.payload);
        let now = self.in_flight.fetch_add(1, Ordering::SeqCst) + 1;
        self.max_in_flight.fetch_max(now, Ordering::SeqCst);
        self.steps.acquire().await.unwrap().forget();
        self.in_flight.fetch_sub(1, Ordering::SeqCst);
        Ok(())
    }
    async fn recv_frame(&self) -> Result<CapturedFrame, FaceError> {
        std::future::pending().await
    }
}

fn marked(tag: u8, len: usize) -> Bytes {
    let mut v = vec![tag; len.max(2)];
    v[0] = SIDE_MARKER;
    Bytes::from(v)
}

/// Read once, so the face builds its medium, as the forwarder's reader does the moment it takes the
/// face. Nothing is heard.
async fn start(face: &WifiPhy) {
    let _ = tokio::time::timeout(Duration::from_millis(5), face.recv_bytes()).await;
}

/// A face nobody has read from yet has no medium to queue on and says so; once read, it takes frames.
#[tokio::test]
async fn a_face_that_has_not_started_refuses_with_its_reason() {
    let io = HoldIo::new();
    let face = WifiPhy::new(FaceId(1), io.clone());
    match face.forward_side(marked(1, 10), SideClass::Datagram) {
        Err(SideRefused::Io(why)) => assert!(why.contains("not started"), "{why}"),
        other => panic!("{other:?}"),
    }
    start(&face).await;
    face.forward_side(marked(1, 10), SideClass::Datagram)
        .unwrap();
    io.started(1).await;
}

/// A full queue refuses `Full` at once, from a plain `fn` that gives the writer no turn, and a slot opens
/// only when the writer takes a frame.
#[tokio::test]
async fn a_full_queue_refuses_at_once_without_awaiting() {
    let io = HoldIo::new();
    let face = WifiPhy::new(FaceId(1), io.clone()).with_side_limits(SideLimits {
        frames: 2,
        octets: 1 << 20,
    });
    start(&face).await;
    assert!(
        face.side_room(SideClass::Datagram),
        "an empty queue has room"
    );
    face.forward_side(marked(0, 10), SideClass::Datagram)
        .unwrap();
    face.forward_side(marked(1, 10), SideClass::Datagram)
        .unwrap();
    assert_eq!(
        face.forward_side(marked(2, 10), SideClass::Datagram),
        Err(SideRefused::Full)
    );
    assert!(
        !face.side_room(SideClass::Datagram),
        "a full queue has no room"
    );
    assert!(io.sent().is_empty(), "the refusal gave the writer no turn");

    io.started(1).await;
    face.forward_side(marked(2, 10), SideClass::Datagram)
        .unwrap();
    assert_eq!(
        face.forward_side(marked(3, 10), SideClass::Datagram),
        Err(SideRefused::Full)
    );
    assert_eq!(face.side_stats().refused_full, 2);
}

/// Frames reach the air whole, unchanged and in the order they were queued, through a face mounted
/// with `into_face` (the transport is then the running medium, not the `WifiPhy`).
#[tokio::test]
async fn a_mounted_face_sends_side_frames_in_order() {
    let bus = LoopbackMonitorBus::new();
    let tx = WifiPhy::new(FaceId(1), Arc::new(bus.endpoint(1, -50))).into_face();
    let rx = WifiPhy::new(FaceId(2), Arc::new(bus.endpoint(2, -50)));
    assert!(
        tx.side_frame_max() > 0,
        "a mounted wifi face carries side frames"
    );
    // The reader the engine would run: it builds the receiving medium.
    let frames: Vec<Bytes> = (0..20).map(|i| marked(i, 5 + 3 * i as usize)).collect();
    let reader = {
        let n = frames.len();
        let rx = Arc::new(rx);
        tokio::spawn(async move {
            let mut got = Vec::new();
            while got.len() < n {
                got.push(rx.recv_bytes().await.unwrap());
            }
            got
        })
    };
    tokio::time::sleep(Duration::from_millis(10)).await;
    for f in &frames {
        tx.forward_side(f.clone(), SideClass::Datagram).unwrap();
    }
    let got = tokio::time::timeout(Duration::from_secs(2), reader)
        .await
        .expect("the peer hears every frame")
        .unwrap();
    assert_eq!(got, frames);
}

/// A channel flood does not starve an NDN packet: it leaves right after the frame in flight, behind none
/// of the queue, and the radio never has two injections under way.
#[tokio::test]
async fn ndn_packets_are_not_starved_by_a_channel_flood() {
    let io = HoldIo::new();
    let face = Arc::new(WifiPhy::new(FaceId(1), io.clone()));
    start(&face).await;
    for i in 0..8 {
        face.forward_side(marked(i, 10), SideClass::Datagram)
            .unwrap();
    }
    io.started(1).await;
    let sender = {
        let face = face.clone();
        tokio::spawn(async move {
            face.send_bytes(Bytes::from_static(&[0x05, 0x01, 0xAA]))
                .await
        })
    };
    tokio::task::yield_now().await;
    tokio::task::yield_now().await;
    io.steps.add_permits(100);
    sender.await.unwrap().unwrap();
    io.started(9).await;
    let order: Vec<u8> = io.sent().iter().map(|f| f[0]).collect();
    assert_eq!(
        order.iter().position(|&b| b == 0x05),
        Some(1),
        "the NDN packet followed the frame in flight: {order:02x?}"
    );
    assert_eq!(io.max_in_flight.load(Ordering::SeqCst), 1);
}

/// The refusals before the queue: the stream class is `NotCarried` (a radio has no stream), an NDN
/// packet or an empty frame is `Malformed`, one over the radio's MTU is `TooLarge`. Nothing is queued.
#[tokio::test]
async fn forward_side_refuses_with_its_reason_and_queues_nothing() {
    let io = HoldIo::new();
    let face = WifiPhy::espnow(FaceId(1), io.clone());
    start(&face).await;
    assert_eq!(
        face.forward_side(marked(1, 10), SideClass::Stream),
        Err(SideRefused::NotCarried)
    );
    assert_eq!(
        face.forward_side(Bytes::from_static(&[0x05, 0x01, 0x41]), SideClass::Datagram),
        Err(SideRefused::Malformed)
    );
    assert_eq!(
        face.forward_side(Bytes::new(), SideClass::Datagram),
        Err(SideRefused::Malformed)
    );
    let max = face.side_frame_max();
    assert_eq!(
        face.forward_side(marked(1, max + 1), SideClass::Datagram),
        Err(SideRefused::TooLarge { size: max + 1, max })
    );
    tokio::time::sleep(Duration::from_millis(20)).await;
    assert!(io.sent().is_empty());
    assert_eq!(face.side_stats().queued_frames, 0);
}
