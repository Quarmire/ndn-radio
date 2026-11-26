//! In-process tests for the `Radio` using a loopback phy that does **real phy-native
//! fragmentation** (splits a whole packet to its MTU and reassembles), so the face's job — phy selection,
//! RX merge, cross-phy dedup, and per-phy MTU — is exercised without hardware.

use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use async_trait::async_trait;
use bytes::Bytes;
use ndn_transport::{FaceError, FaceId, Transport};
use tokio::sync::{Mutex as AsyncMutex, broadcast};

use super::*;

/// One in-process broadcast medium (a bus). Phys on the same bus hear each other.
#[derive(Clone)]
struct LoopbackBus {
    tx: broadcast::Sender<Frame>,
}
#[derive(Clone)]
struct Frame {
    src: u64,
    obj: u64,
    seq: u16,
    last: bool,
    data: Bytes,
}
impl LoopbackBus {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            tx: broadcast::channel(4096).0,
        })
    }
}

static BEARER_IDS: AtomicU64 = AtomicU64::new(1);

/// A loopback phy over a [`LoopbackBus`] with a configurable MTU/kind/reach — it fragments a whole packet
/// into `mtu`-sized chunks on send and reassembles per `(src, obj)` on recv (skipping its own echoes).
struct LoopbackBearer {
    id: u64,
    bus: Arc<LoopbackBus>,
    rx: AsyncMutex<broadcast::Receiver<Frame>>,
    mtu: usize,
    kind: PhyKind,
    range_rank: u8,
    next_obj: AtomicU64,
    reasm: Mutex<HashMap<(u64, u64), Vec<Bytes>>>,
}

impl LoopbackBearer {
    fn new(bus: &Arc<LoopbackBus>, mtu: usize, kind: PhyKind, range_rank: u8) -> Arc<Self> {
        Arc::new(Self {
            id: BEARER_IDS.fetch_add(1, Ordering::Relaxed),
            bus: Arc::clone(bus),
            rx: AsyncMutex::new(bus.tx.subscribe()),
            mtu,
            kind,
            range_rank,
            next_obj: AtomicU64::new(0),
            reasm: Mutex::new(HashMap::new()),
        })
    }
}

#[async_trait]
impl WirelessPhy for LoopbackBearer {
    fn kind(&self) -> PhyKind {
        self.kind
    }
    fn mtu(&self) -> usize {
        self.mtu
    }
    fn range_rank(&self) -> u8 {
        self.range_rank
    }
    /// This bearer sends what it is given as chunks and reassembles them as is.
    fn carries_side(&self) -> bool {
        true
    }

    async fn send(&self, wire: Bytes) -> Result<(), FaceError> {
        let obj = self.next_obj.fetch_add(1, Ordering::Relaxed);
        let chunks: Vec<Bytes> = if wire.is_empty() {
            vec![Bytes::new()]
        } else {
            wire.chunks(self.mtu).map(Bytes::copy_from_slice).collect()
        };
        let n = chunks.len();
        for (seq, data) in chunks.into_iter().enumerate() {
            let _ = self.bus.tx.send(Frame {
                src: self.id,
                obj,
                seq: seq as u16,
                last: seq + 1 == n,
                data,
            });
        }
        Ok(())
    }

    async fn recv(&self) -> Result<Bytes, FaceError> {
        let mut rx = self.rx.lock().await;
        loop {
            let f = rx.recv().await.map_err(|_| FaceError::Closed)?;
            if f.src == self.id {
                continue; // skip our own echoes (loopback broadcasts to every subscriber, including us)
            }
            let mut r = self.reasm.lock().unwrap();
            let buf = r.entry((f.src, f.obj)).or_default();
            if buf.len() <= f.seq as usize {
                buf.resize(f.seq as usize + 1, Bytes::new());
            }
            buf[f.seq as usize] = f.data;
            if f.last {
                let parts = r.remove(&(f.src, f.obj)).unwrap();
                let mut whole = Vec::new();
                for p in parts {
                    whole.extend_from_slice(&p);
                }
                return Ok(Bytes::from(whole));
            }
        }
    }
}

fn ndn_wire(name: &[u8], content: &[u8]) -> Bytes {
    // A stand-in "network packet": distinctive bytes so dedup keys on the whole object.
    let mut v = Vec::new();
    v.extend_from_slice(name);
    v.push(0);
    v.extend_from_slice(content);
    Bytes::from(v)
}

/// Two nodes, each a Radio over a Wi-Fi bus + a BLE bus. A broadcasts on ALL phys (macrodiversity);
/// B must receive the object EXACTLY ONCE despite it arriving on both phys (cross-phy dedup).
#[tokio::test]
async fn broadcast_all_bearers_delivers_once_despite_two_paths() {
    let wifi = LoopbackBus::new();
    let ble = LoopbackBus::new();

    let a = Radio::broadcast(
        FaceId(1),
        vec![
            LoopbackBearer::new(&wifi, 2000, PhyKind::Wifi, 1),
            LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3),
        ],
    );
    let b = Radio::broadcast(
        FaceId(2),
        vec![
            LoopbackBearer::new(&wifi, 2000, PhyKind::Wifi, 1),
            LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3),
        ],
    );

    let obj = ndn_wire(b"/w/1", &vec![7u8; 500]); // 500 B: one Wi-Fi frame, but ~3 BLE fragments
    a.send_bytes(obj.clone()).await.unwrap();

    // First recv is the object; a second recv within a short window must NOT re-deliver it (deduped).
    let got = tokio::time::timeout(std::time::Duration::from_secs(1), b.recv_bytes())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(
        got, obj,
        "reassembled object matches (phy-native fragmentation on BLE, whole on Wi-Fi)"
    );

    let second = tokio::time::timeout(std::time::Duration::from_millis(200), b.recv_bytes()).await;
    assert!(
        second.is_err(),
        "the duplicate (same object via the other phy) was deduped, not re-delivered"
    );
}

/// The reach lever: a `ReachClassPolicy` sends Robust-class traffic on the highest-range phy (BLE here) and
/// Throughput-class on the highest-MTU phy (Wi-Fi). Prove each lands only on the intended bus.
#[tokio::test]
async fn reach_class_policy_selects_the_intended_bearer() {
    let wifi = LoopbackBus::new();
    let ble = LoopbackBus::new();

    // A witness on each bus (a lone phy that only receives).
    let wifi_witness = LoopbackBearer::new(&wifi, 2000, PhyKind::Wifi, 1);
    let ble_witness = LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3);

    // classify: first name byte 'R' ⇒ Robust, 'T' ⇒ Throughput.
    let policy = Arc::new(ReachClassPolicy {
        classify: |w: &[u8]| match w.first() {
            Some(b'R') => ReachClass::Robust,
            Some(b'T') => ReachClass::Throughput,
            _ => ReachClass::Redundant,
        },
    });
    let a = Radio::new(
        FaceId(1),
        vec![
            LoopbackBearer::new(&wifi, 2000, PhyKind::Wifi, 1), // highest MTU
            LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3),    // highest range_rank
        ],
        policy,
    );

    a.send_bytes(ndn_wire(b"R-far", b"x")).await.unwrap(); // Robust → BLE
    a.send_bytes(ndn_wire(b"T-fast", b"y")).await.unwrap(); // Throughput → Wi-Fi

    let ble_got = tokio::time::timeout(std::time::Duration::from_secs(1), ble_witness.recv())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(
        &ble_got[..1],
        b"R",
        "Robust class went out the long-reach (BLE) phy"
    );
    let wifi_got = tokio::time::timeout(std::time::Duration::from_secs(1), wifi_witness.recv())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(
        &wifi_got[..1],
        b"T",
        "Throughput class went out the high-MTU (Wi-Fi) phy"
    );

    // And the cross-check: the Robust object did NOT appear on Wi-Fi (a second wifi recv times out).
    let no_more_wifi =
        tokio::time::timeout(std::time::Duration::from_millis(200), wifi_witness.recv()).await;
    assert!(
        no_more_wifi.is_err(),
        "only the Throughput object rode Wi-Fi — selection, not broadcast"
    );
}

/// No single face MTU — the face reports `None`; each phy fragments to its own ceiling. A packet larger than
/// the BLE MTU but smaller than Wi-Fi's rides one Wi-Fi frame and several BLE fragments, and reassembles.
#[tokio::test]
async fn no_single_face_mtu_bearer_native_fragmentation() {
    let a = Radio::broadcast(
        FaceId(1),
        vec![LoopbackBearer::new(
            &LoopbackBus::new(),
            200,
            PhyKind::Ble,
            3,
        )],
    );
    assert_eq!(
        a.send_mtu(),
        None,
        "the wireless face exposes no single MTU upward"
    );

    let ble = LoopbackBus::new();
    let tx = Radio::broadcast(
        FaceId(1),
        vec![LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3)],
    );
    let rx = Radio::broadcast(
        FaceId(2),
        vec![LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3)],
    );
    let big = ndn_wire(b"/big", &vec![9u8; 1000]); // 1000 B ≫ 200 B BLE MTU ⇒ ~5 fragments
    tx.send_bytes(big.clone()).await.unwrap();
    let got = tokio::time::timeout(std::time::Duration::from_secs(1), rx.recv_bytes())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(
        got, big,
        "the oversize packet reassembled from phy-native BLE fragments"
    );
}

// --- adapter / classifier / engine-integration ---

/// A whole-packet loopback **Transport** over a shared bus — to wrap in [`TransportPhy`] and to serve as the
/// phy under a real engine's Radio.
#[derive(Clone)]
struct WholeBus {
    tx: broadcast::Sender<(u64, Bytes)>,
}
impl WholeBus {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            tx: broadcast::channel(4096).0,
        })
    }
}

struct LoopbackTransport {
    id: u64,
    bus: Arc<WholeBus>,
    rx: AsyncMutex<broadcast::Receiver<(u64, Bytes)>>,
}
impl LoopbackTransport {
    fn new(bus: &Arc<WholeBus>) -> Self {
        Self {
            id: BEARER_IDS.fetch_add(1, Ordering::Relaxed),
            bus: Arc::clone(bus),
            rx: AsyncMutex::new(bus.tx.subscribe()),
        }
    }
}
impl Transport for LoopbackTransport {
    fn id(&self) -> FaceId {
        FaceId(0)
    }
    fn kind(&self) -> ndn_transport::FaceKind {
        ndn_transport::FaceKind::Wfb
    }
    fn remote_uri(&self) -> Option<String> {
        Some("loop://".into())
    }
    fn link_type(&self) -> ndn_transport::LinkType {
        ndn_transport::LinkType::AdHoc
    }
    fn send_mtu(&self) -> Option<usize> {
        Some(65535)
    }
    async fn send_bytes(&self, wire: Bytes) -> Result<(), FaceError> {
        let _ = self.bus.tx.send((self.id, wire));
        Ok(())
    }
    async fn recv_bytes(&self) -> Result<Bytes, FaceError> {
        let mut rx = self.rx.lock().await;
        loop {
            let (src, w) = rx.recv().await.map_err(|_| FaceError::Closed)?;
            if src != self.id {
                return Ok(w);
            }
        }
    }
}

fn wifi_bearer(bus: &Arc<WholeBus>) -> Arc<dyn WirelessPhy> {
    Arc::new(TransportPhy::new(
        LoopbackTransport::new(bus),
        PhyKind::Wifi,
        1,
    ))
}

/// `TransportPhy` turns any `Transport` into a phy the face multiplexes.
#[tokio::test]
async fn transport_bearer_adapts_any_transport() {
    let bus = WholeBus::new();
    let a = Radio::broadcast(FaceId(1), vec![wifi_bearer(&bus)]);
    let b = Radio::broadcast(FaceId(2), vec![wifi_bearer(&bus)]);
    let obj = ndn_wire(b"/t", b"hello");
    a.send_bytes(obj.clone()).await.unwrap();
    let got = tokio::time::timeout(std::time::Duration::from_secs(1), b.recv_bytes())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(got, obj);
}

/// The name-computed classifier maps real Interest names to reach classes by longest-prefix rule.
#[tokio::test]
async fn name_reach_classifier_maps_names_to_classes() {
    use ndn_packet::Name;
    use ndn_packet::encode::InterestBuilder;
    let clf = NameReachClassifier::new(ReachClass::Redundant)
        .rule("/emergency".parse::<Name>().unwrap(), ReachClass::Robust)
        .rule("/video".parse::<Name>().unwrap(), ReachClass::Throughput);
    let emerg = InterestBuilder::new("/emergency/fire/1".parse::<Name>().unwrap()).build();
    let vid = InterestBuilder::new("/video/stream/9".parse::<Name>().unwrap()).build();
    let other = InterestBuilder::new("/misc/x".parse::<Name>().unwrap()).build();
    assert_eq!(
        clf.classify(&emerg),
        ReachClass::Robust,
        "/emergency → Robust (long reach)"
    );
    assert_eq!(
        clf.classify(&vid),
        ReachClass::Throughput,
        "/video → Throughput (high MTU)"
    );
    assert_eq!(
        clf.classify(&other),
        ReachClass::Redundant,
        "unmatched → default"
    );
}

/// The payoff: a real `ForwarderEngine` forwards a full NDN roundtrip over ONE `Radio` (the single
/// wireless face replacing per-phy faces). Consumer engine routes the prefix out its wireless face; the
/// producer engine, over its own wireless face on the shared bus, serves the Data back.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn engine_forwards_a_roundtrip_over_one_wireless_face() {
    use ndn_app::{EngineAppExt, EngineBuilder};
    use ndn_engine::builder::EngineConfig;
    use ndn_packet::Name;
    use ndn_packet::encode::DataBuilder;
    use tokio_util::sync::CancellationToken;

    let bus = WholeBus::new();
    let prefix: Name = "/ndn/wl/eng".parse().unwrap();

    let (engine_p, shutdown_p) = EngineBuilder::new(EngineConfig::default())
        .face(Radio::broadcast(FaceId(100), vec![wifi_bearer(&bus)]))
        .build()
        .await
        .unwrap();
    let cancel_p = CancellationToken::new();
    let producer = engine_p.register_producer(prefix.clone(), cancel_p.child_token());

    let (engine_c, shutdown_c) = EngineBuilder::new(EngineConfig::default())
        .face(Radio::broadcast(FaceId(200), vec![wifi_bearer(&bus)]))
        .build()
        .await
        .unwrap();
    engine_c.fib().add_nexthop(&prefix, FaceId(200), 0);
    let cancel_c = CancellationToken::new();
    let mut consumer = engine_c.app_consumer(cancel_c.child_token());

    let payload = b"one wireless face, N phys below".to_vec();
    let want = payload.clone();
    let producer_task = tokio::spawn(async move {
        let _ = producer
            .serve(move |interest, responder| {
                let name = (*interest.name).clone();
                let body = payload.clone();
                async move {
                    responder
                        .respond_bytes(DataBuilder::new(name, &body).build())
                        .await
                        .ok();
                }
            })
            .await;
    });

    let mut got = None;
    for _ in 0..40u32 {
        if let Ok(v) = consumer.fetch_unverified(prefix.clone()).await {
            got = Some(v.trust_unchecked());
            break;
        }
    }
    cancel_p.cancel();
    cancel_c.cancel();
    producer_task.abort();

    let data = got.expect("roundtrip did not complete over the wireless face");
    assert_eq!(data.content().map(|c| c.to_vec()).unwrap_or_default(), want);
    let _ = shutdown_p.shutdown().await;
    let _ = shutdown_c.shutdown().await;
}

fn two_bearers() -> Vec<Arc<dyn WirelessPhy>> {
    let a = LoopbackBus::new();
    let b = LoopbackBus::new();
    vec![
        LoopbackBearer::new(&a, 2000, PhyKind::Wifi, 1), // phy 0 = Wi-Fi
        LoopbackBearer::new(&b, 200, PhyKind::Ble, 3),   // phy 1 = BLE
    ]
}

/// The learning policy: cold ⇒ explore all phys; once Data for a prefix comes back on one phy, TX for
/// that prefix goes out ONLY that phy (airtime saved on the others) — the reach prior selecting a phy.
#[tokio::test]
async fn learned_policy_converges_to_the_reaching_bearer() {
    use ndn_packet::Name;
    use ndn_packet::encode::{DataBuilder, InterestBuilder};

    let policy = LearnedPhyPolicy::new();
    let phys = two_bearers();
    let interest = InterestBuilder::new("/svc/data/1".parse::<Name>().unwrap()).build();

    // Cold: no prior for /svc ⇒ explore every phy.
    assert_eq!(
        policy.select(&interest, &phys).into_vec(),
        vec![0, 1],
        "cold prefix floods all phys"
    );

    // Data for /svc arrives on phy 1 (BLE) — the reaching phy.
    let data = DataBuilder::new("/svc/data/1".parse::<Name>().unwrap(), b"x").build();
    policy.observe_delivery(&data, 1);

    // Now TX for /svc goes out ONLY the learned (BLE) phy.
    assert_eq!(
        policy.select(&interest, &phys).into_vec(),
        vec![1],
        "learned prefix → the reaching phy only"
    );

    // A different prefix is still cold ⇒ still explores all.
    let other = InterestBuilder::new("/misc/x".parse::<Name>().unwrap()).build();
    assert_eq!(
        policy.select(&other, &phys).into_vec(),
        vec![0, 1],
        "unrelated prefix stays exploratory"
    );
}

/// The face feeds RX into the policy: a Data arriving on the BLE phy teaches the shared policy, so the next
/// TX for that prefix selects BLE — end to end through `Radio`.
#[tokio::test]
async fn face_rx_teaches_the_learning_policy() {
    use ndn_packet::Name;
    use ndn_packet::encode::{DataBuilder, InterestBuilder};

    let wifi = LoopbackBus::new();
    let ble = LoopbackBus::new();
    let policy = Arc::new(LearnedPhyPolicy::new());
    let learner = Radio::new(
        FaceId(2),
        vec![
            LoopbackBearer::new(&wifi, 2000, PhyKind::Wifi, 1), // idx 0
            LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3),    // idx 1
        ],
        policy.clone(),
    );

    // A lone peer emits one Data for /svc on the BLE bus; the face receives it and teaches the policy.
    let peer_ble = LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3);
    peer_ble
        .send(DataBuilder::new("/svc/0".parse::<Name>().unwrap(), b"x").build())
        .await
        .unwrap();
    let _ = tokio::time::timeout(std::time::Duration::from_secs(1), learner.recv_bytes())
        .await
        .unwrap();

    // The shared policy now steers /svc traffic to the BLE phy (index 1).
    let interest = InterestBuilder::new("/svc/1".parse::<Name>().unwrap()).build();
    assert_eq!(
        policy.select(&interest, learner.phys()).into_vec(),
        vec![1],
        "face RX taught the policy → BLE"
    );
}

/// §5 wiring: a node stamps its `NdrCapability` on the Interests it sends, and the receiver reads it
/// off the reverse path into its soft-state store (item-8 on-wire integration).
#[tokio::test]
async fn ndr_capability_rides_interests_and_is_stored() {
    use crate::mac::capability::NdrCapability;
    let wifi = LoopbackBus::new();
    let cap = NdrCapability {
        max_rate: Some(6),
        hop: true,
        phys: 0b0000_0101,
        ..Default::default()
    };
    let a = Radio::broadcast(
        FaceId(1),
        vec![LoopbackBearer::new(&wifi, 2000, PhyKind::Wifi, 1)],
    )
    .with_capability(cap);
    let b = Radio::broadcast(
        FaceId(2),
        vec![LoopbackBearer::new(&wifi, 2000, PhyKind::Wifi, 1)],
    );
    // LP-wrapped Interest: 0x64 { 0x50 { 0x05 len { 0x07 { /w/1 } } } }
    let name = [0x07u8, 0x06, 0x08, 0x01, b'w', 0x08, 0x01, b'1'];
    let mut interest = vec![0x05u8, name.len() as u8];
    interest.extend_from_slice(&name);
    let mut frag = vec![0x50u8, interest.len() as u8];
    frag.extend_from_slice(&interest);
    let mut lp = vec![0x64u8, frag.len() as u8];
    lp.extend_from_slice(&frag);
    a.send_bytes(Bytes::from(lp)).await.unwrap();
    let _got = tokio::time::timeout(std::time::Duration::from_secs(1), b.recv_bytes())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(
        b.peer_capability(0),
        Some(cap),
        "the neighbour's NdrCapability was read off the Interest into the reverse-path store"
    );
    // And the worst-receiver merge a Data return would apply: min(our MCS 7, peer MaxRate 6) = 6.
    assert_eq!(b.peer_capability(0).unwrap().worst_receiver_mcs(7), 6);
}

/// Default actuation (integration pass): a face **auto-derives** its advertised capability from its phys
/// (no config), and `register_prefixes` reaches every gate-capable phy — the off-host parse gate's
/// default-actuation seam.
struct CapPhy {
    mcs: Option<u8>,
    prefixes: Mutex<Vec<Vec<u8>>>,
}
#[async_trait]
impl super::WirelessPhy for CapPhy {
    fn kind(&self) -> PhyKind {
        PhyKind::Wifi
    }
    fn mtu(&self) -> usize {
        2000
    }
    fn range_rank(&self) -> u8 {
        1
    }
    async fn send(&self, _wire: Bytes) -> Result<(), FaceError> {
        Ok(())
    }
    async fn recv(&self) -> Result<Bytes, FaceError> {
        std::future::pending().await
    }
    fn max_rx_mcs(&self) -> Option<u8> {
        self.mcs
    }
    fn set_relevance_prefixes(&self, p: &[Vec<u8>]) -> Result<(), FaceError> {
        *self.prefixes.lock().unwrap() = p.to_vec();
        Ok(())
    }
}

#[tokio::test]
async fn capability_is_auto_derived_and_prefixes_actuate_the_gate() {
    let phy = Arc::new(CapPhy {
        mcs: Some(7),
        prefixes: Mutex::new(vec![]),
    });
    let face = Radio::broadcast(FaceId(1), vec![phy.clone() as Arc<dyn super::WirelessPhy>]);
    // Advertised capability is derived from the phys with NO configuration.
    let cap = face.capability();
    assert_eq!(
        cap.max_rate,
        Some(7),
        "MaxRate auto-derived from the radio's max RX MCS"
    );
    assert_eq!(
        cap.phys, 0b0000_0001,
        "Wi-Fi bearer bit set from the phy kind"
    );
    assert!(
        !cap.is_floor(),
        "a real radio advertises a real capability by default"
    );
    // Registering served prefixes actuates the off-host parse gate on every gate-capable phy.
    face.register_prefixes(&[b"/ndn/svc".to_vec(), b"/ndn/alarm".to_vec()])
        .unwrap();
    assert_eq!(
        phy.prefixes.lock().unwrap().as_slice(),
        &[b"/ndn/svc".to_vec(), b"/ndn/alarm".to_vec()],
        "register_prefixes reached the phy's off-host gate"
    );
    // The consumable rate hint: with a peer we haven't heard, None (rate decider keeps its choice).
    assert_eq!(face.link_rate_hint(0), None);
}

/// A side frame (first octet `SIDE_MARKER`) is not an NDN packet and is never fragmented: it crosses the
/// face byte-identical when it fits the smallest phy MTU (`side_frame_max`) and is refused `TooLarge`,
/// with nothing on any bus, when it does not.
#[tokio::test]
async fn a_side_frame_fits_the_smallest_phy_or_is_refused() {
    use ndn_transport::{SIDE_MARKER, SideClass, SideRefused};

    let wifi = LoopbackBus::new();
    let ble = LoopbackBus::new();
    let a = Radio::broadcast(
        FaceId(1),
        vec![
            LoopbackBearer::new(&wifi, 2000, PhyKind::Wifi, 1),
            LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3),
        ],
    );
    let b = Radio::broadcast(
        FaceId(2),
        vec![
            LoopbackBearer::new(&wifi, 2000, PhyKind::Wifi, 1),
            LoopbackBearer::new(&ble, 200, PhyKind::Ble, 3),
        ],
    );
    assert_eq!(a.side_frame_max(), 200, "the smallest phy MTU");

    let mut fits = vec![0x5A; 200];
    fits[0] = SIDE_MARKER;
    let fits = Bytes::from(fits);
    a.send_side(fits.clone(), SideClass::Datagram)
        .await
        .unwrap();
    let got = tokio::time::timeout(std::time::Duration::from_secs(1), b.recv_bytes())
        .await
        .unwrap()
        .unwrap();
    assert_eq!(got, fits, "a marked frame arrives byte-identical");

    let mut over = vec![0x5A; 201];
    over[0] = SIDE_MARKER;
    assert_eq!(
        a.send_side(Bytes::from(over), SideClass::Stream).await,
        Err(SideRefused::TooLarge {
            size: 201,
            max: 200
        })
    );
    let none = tokio::time::timeout(std::time::Duration::from_millis(200), b.recv_bytes()).await;
    assert!(none.is_err(), "a refused frame reaches no phy");
}

/// Only a marked frame goes on the side path: an NDN packet or an empty frame is refused
/// `Malformed`, whether or not it fits the smallest phy MTU, and nothing reaches any bus.
#[tokio::test]
async fn a_radio_refuses_a_side_frame_without_the_marker() {
    use ndn_transport::{SideClass, SideRefused};

    let bus = LoopbackBus::new();
    let a = Radio::broadcast(
        FaceId(1),
        vec![LoopbackBearer::new(&bus, 200, PhyKind::Wifi, 1)],
    );
    let b = Radio::broadcast(
        FaceId(2),
        vec![LoopbackBearer::new(&bus, 200, PhyKind::Wifi, 1)],
    );
    let ndn = Bytes::from_static(&[0x05, 0x03, 0x07, 0x01, 0x41]);
    for frame in [ndn, Bytes::new(), Bytes::from(vec![0x05; 200])] {
        for class in [SideClass::Datagram, SideClass::Stream] {
            assert_eq!(
                a.send_side(frame.clone(), class).await,
                Err(SideRefused::Malformed),
                "{frame:02x?}"
            );
        }
    }
    let none = tokio::time::timeout(std::time::Duration::from_millis(200), b.recv_bytes()).await;
    assert!(none.is_err(), "a refused frame reaches no phy");
}

/// A phy carries side frames only because it says so: one that does not override `carries_side`
/// (`CapPhy`) makes its radio report a `side_frame_max` of 0 and refuse every frame `NotCarried`.
#[tokio::test]
async fn a_phy_that_does_not_opt_in_carries_no_side_frame() {
    use ndn_transport::{SIDE_MARKER, SideClass, SideRefused};

    let phy = Arc::new(CapPhy {
        mcs: None,
        prefixes: Mutex::new(vec![]),
    });
    assert!(!super::WirelessPhy::carries_side(&*phy));
    let radio = Radio::broadcast(FaceId(1), vec![phy as Arc<dyn super::WirelessPhy>]);
    assert_eq!(radio.side_frame_max(), 0);
    for class in [SideClass::Datagram, SideClass::Stream] {
        assert_eq!(
            radio
                .send_side(Bytes::from_static(&[SIDE_MARKER, 1, 2]), class)
                .await,
            Err(SideRefused::NotCarried)
        );
    }
}
