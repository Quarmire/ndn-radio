//! Connectionless **BLE advertising** face — a named-radio bearer.
//!
//! Unlike the GATT-based Bluetooth faces (`ndn-face-native`, `ndn-face-webble`),
//! this face carries NDN packets in BLE **advertisements**: connectionless,
//! pairless, association-less broadcast. There is no destination address — the
//! NDN *name* is the addressing. Every scanning peer in range hears every
//! frame and evaluates it against its own PIT/FIB/CS. Meshing is the
//! forwarder's job (a broadcast/self-learning strategy relaying across faces),
//! not the face's.
//!
//! ## How it slots into the engine
//!
//! - **`link_type() == AdHoc`** — the shared medium is one undifferentiated
//!   broadcast domain. The engine's Data path re-radiates Data back onto an
//!   ad-hoc face (the `forwarder.cpp:383` carve-out) so the nodes a relay
//!   serves can hear it.
//! - **Small `send_mtu`** — a BLE advertisement carries only a few dozen bytes.
//!   Returning `Some(small)` makes the paired `LpLinkService` fragment NDN
//!   packets across advertisements automatically (NDNLPv2 fragmentation); the
//!   receiver's `ReassemblyFeature` puts them back together. No custom chunking.
//! - **RSSI → `SignalStore`** — every scanned advertisement carries an RSSI.
//!   When a signal sink is wired, each received frame publishes `LinkSignals`
//!   for this face, feeding measured/CCLF strategies. BLE advertising is one of
//!   the cleanest per-packet RSSI sources in the stack.
//!
//! - **Framing** — two choices via [`BleFraming`]. `Ndnlpv2` (default) rides
//!   the engine's `LpLinkService`; its ~50-byte per-fragment overhead needs
//!   *extended* advertising and interoperates with NFD/ndnd. `Ndnts`
//!   ([`BlePhy::ndnts_framing`]) uses the esp8266ndn/NDNts 1-byte header so
//!   it fits a *legacy* advertisement, doing fragmentation and **per-sender**
//!   reassembly in the face itself (the 1-byte header has no sender id, so
//!   reassembly is keyed by the scanned BD_ADDR). Use
//!   [`BlePhy::into_face`] — it pairs the correct link service per framing.
//!
//! The radio itself is abstracted behind [`AdvBackend`]: implement it over
//! BlueZ/`bluer` (Linux), an HCI socket, or an embedded controller. A
//! hardware-free [`LoopbackAdvBus`] is provided for tests and simulation.

use std::sync::{Arc, Mutex};

use async_trait::async_trait;
use bytes::Bytes;
use ndn_ble_framing::{BleFraming, PerSenderReassembler};
use ndn_radio::{SideLane, SideLimits, SideStats, check_side};
use ndn_signals_core::{LinkSignals, SignalStore};
use ndn_transport::{
    Face, FaceAddr, FaceId, FaceKind, FacePersistency, LinkType, MtuError, PassthroughLinkService,
    PersistencyError, SideClass, SideRefused, Transport,
};
// Part of the public `AdvBackend` surface (its methods return it), so external
// backend implementors (e.g. the boltffi FFI adapter) can name it.
pub use ndn_transport::FaceError;

/// Usable advertising-payload budget for **legacy** advertising (31-byte AD
/// minus AD-structure + manufacturer/service-data overhead).
///
/// **Caveat:** this is *smaller than NDNLPv2's per-fragment overhead*
/// (`ndn_packet::fragment::FRAG_OVERHEAD` ≈ 50 bytes), so legacy advertising
/// **cannot carry LP-fragmented NDN** — a fragmenting send would have no room
/// for payload. Legacy mode is only viable for NDN packets that fit whole in
/// one advert (tiny names, no fragmentation). For real traffic use
/// [`BlePhy::new`]'s default (extended advertising). The same limit bites
/// other tiny-frame bearers (LoRa low spreading factors).
pub const LEGACY_ADV_MTU: usize = 26;

/// Usable payload for BLE 5 **extended** advertising (up to ~255 bytes minus
/// overhead). Offloads the bulk onto secondary channels via the AUX pointer.
/// Above the NDNLPv2 fragmentation floor, so this is the bearer that actually
/// carries fragmented NDN — hence the [`BlePhy`] default.
pub const EXTENDED_ADV_MTU: usize = 245;

/// One advertisement observed by the radio: the carried bytes plus what the
/// link layer knows about it (sender address, RSSI). The NDN layer forwards on
/// the *name* inside `frame`; `addr`/`rssi` are link-layer hints (dedup,
/// per-neighbour measurement), never the addressing.
#[derive(Clone, Debug)]
pub struct ScannedFrame {
    /// The advertised payload — a (possibly LP-fragmented) NDN packet.
    pub frame: Bytes,
    /// Sender BD_ADDR, if the controller surfaced it.
    pub addr: Option<[u8; 6]>,
    /// Received signal strength in dBm, if measured.
    pub rssi_dbm: Option<i8>,
}

/// The radio behind a [`BlePhy`]: broadcast a frame, and yield scanned
/// frames. `next_scanned` has a single consumer (the face's reader task);
/// `broadcast` may be called concurrently and must synchronise internally.
/// The BLE advertising PHY — the bearer's **reach** lever.
///
/// This is a capability, not a tuning parameter: the choice changes *who can hear us at all*, not just
/// how far. On BLE 5 only the extended advertising PDUs can select a PHY, so anything other than
/// [`Le1M`](AdvPhy::Le1M) is invisible to a legacy-only controller no matter how strong the signal —
/// which makes it the same worst-receiver question the Wi-Fi side answers when it drops to a legacy
/// rate for a legacy-only neighbour.
///
/// MEASURED, one ESP32-C5 advertising to two receivers (an extended+coded-capable C5, and an RTL8720DN
/// whose controller has no extended advertising at all):
///
/// | PHY | C5 | RTL8720DN |
/// |-----|----|-----------|
/// | `Le1M` | 11/20 | **20/20** |
/// | `Le2M` | 15/20 | 0/20 |
/// | `LeCoded` | **20/20** | 0/20 |
///
/// Note the coded gain shows up as *delivery*, not RSSI (−61 vs −63 dBm): S=8 buys decodability
/// through coding gain, which is exactly the currency a broadcast bearer with no feedback wants.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum AdvPhy {
    /// 1 Msym/s uncoded. The only PHY every BLE receiver can hear, and the only one legacy
    /// advertising can use — so it is the safe default and the fallback for a mixed neighbourhood.
    #[default]
    Le1M,
    /// 2 Msym/s uncoded: half the airtime per advert, less range. Extended PDUs only.
    Le2M,
    /// Coded, S=8: roughly 2–4x range for the same power, at an eighth of the symbol rate.
    /// Extended PDUs only. (S=2 is not selectable on the ESP32-C5 — that needs the v2 form of
    /// `LE Set Extended Advertising Parameters`, which its controller does not implement.)
    LeCoded,
}

impl AdvPhy {
    /// The wire code cognition speaks: 1 = 1M, 2 = 2M, 3 = Coded.
    ///
    /// Cognition decides a *code*, not an `AdvPhy`, for the same reason it decides a `max_rx_mcs`
    /// rather than an `McsDescriptor`: the decision belongs to the medium model and the encoding
    /// belongs to the bearer, and inverting that would make the cognition crate depend on every
    /// bearer it can reason about.
    pub fn code(self) -> u8 {
        match self {
            AdvPhy::Le1M => 1,
            AdvPhy::Le2M => 2,
            AdvPhy::LeCoded => 3,
        }
    }

    /// Map a cognition `ADV_PHY_*` code back to a PHY. Anything unrecognised becomes
    /// [`AdvPhy::Le1M`] — the universal PHY, which is the only safe reading of a value we do not
    /// understand, since the alternative silently excludes receivers.
    pub fn from_code(code: u8) -> Self {
        match code {
            2 => AdvPhy::Le2M,
            3 => AdvPhy::LeCoded,
            _ => AdvPhy::Le1M,
        }
    }
}

#[async_trait]
pub trait AdvBackend: Send + Sync + 'static {
    /// Transmit `frame` as a BLE advertisement on the medium. Fire-and-forget,
    /// unacknowledged — like all broadcast.
    async fn broadcast(&self, frame: Bytes) -> Result<(), FaceError>;

    /// Await the next advertisement heard on the medium. A node never hears its
    /// own transmissions (radios are half-duplex); the backend filters those.
    async fn next_scanned(&self) -> Result<ScannedFrame, FaceError>;

    /// The advertising PHYs this bearer can transmit on. Default: [`AdvPhy::Le1M`] only — the
    /// universally receivable one, which is the honest answer for a backend that has not been shown
    /// to do more.
    fn adv_phys(&self) -> &'static [AdvPhy] {
        &[AdvPhy::Le1M]
    }

    /// Select the advertising PHY.
    ///
    /// Errors rather than silently ignoring an unsupported request: a reach lever that quietly does
    /// nothing is worse than an absent one, because cognition then believes it has traded rate for
    /// range and has not. Check [`adv_phys`](Self::adv_phys) first.
    fn set_adv_phy(&self, _phy: AdvPhy) -> Result<(), FaceError> {
        Err(FaceError::Io(std::io::Error::other(
            "this BLE bearer exposes no advertising-PHY control",
        )))
    }
}

/// A connectionless BLE advertising face. Build a [`Face`] from it with
/// [`into_face`](Self::into_face) (which pairs the right link service for the
/// chosen framing); the engine treats it as an ad-hoc broadcast bearer.
pub struct BlePhy {
    id: FaceId,
    backend: Arc<dyn AdvBackend>,
    mtu: usize,
    /// Wire framing. `Ndnlpv2` (default) rides the engine's `LpLinkService`
    /// (needs extended adverts; NFD/ndnd interop). `Ndnts` does its own 1-byte
    /// fragmentation + per-sender reassembly here (fits legacy adverts;
    /// esp8266ndn/NDNts interop).
    framing: BleFraming,
    /// Optional sink for per-frame RSSI. When set, every scanned frame
    /// publishes `LinkSignals` for this face id.
    signal_sink: Option<Arc<dyn SignalStore<FaceId> + Send + Sync>>,
    /// Broadcast NDNts reassembly, keyed by sender BD_ADDR (the 1-byte header
    /// carries no sender id). Unused in `Ndnlpv2` framing.
    reasm: Mutex<PerSenderReassembler<[u8; 6]>>,
    /// The bounded queue and writer behind `forward_side`, and the send gate NDN packets take their
    /// turn at. Its writer starts on the first `forward_side`.
    lane: SideLane,
}

impl BlePhy {
    /// New advertising face over `backend`, sized for BLE 5 **extended**
    /// advertising — the mode large enough for NDNLPv2 fragmentation to apply
    /// (see [`LEGACY_ADV_MTU`] for why legacy can't fragment under NDNLPv2).
    pub fn new(id: FaceId, backend: Arc<dyn AdvBackend>) -> Self {
        Self {
            id,
            backend,
            mtu: EXTENDED_ADV_MTU,
            framing: BleFraming::Ndnlpv2,
            signal_sink: None,
            reasm: Mutex::new(PerSenderReassembler::new()),
            lane: SideLane::new(SideLimits::default()),
        }
    }

    /// Use the **NDNts / esp8266ndn** 1-byte fragmentation header instead of
    /// NDNLPv2. Per-fragment overhead drops from ~50 B to ~1 B, so it fits a
    /// legacy advertisement (where NDNLPv2 cannot fragment) and interoperates
    /// with stock NDNts / esp8266ndn peers — at the cost of the NDNLPv2 feature
    /// set (Nack, PitToken, reliability). The face owns framing and
    /// **per-sender** reassembly; [`into_face`](Self::into_face) pairs it with a
    /// passthrough link service accordingly.
    pub fn ndnts_framing(mut self) -> Self {
        self.framing = BleFraming::Ndnts;
        self
    }

    /// Opt into **legacy** advertising sizing (≈26 B). Pair with
    /// [`ndnts_framing`](Self::ndnts_framing): under NDNLPv2, legacy is below
    /// the fragmentation floor. See [`LEGACY_ADV_MTU`].
    pub fn legacy(mut self) -> Self {
        self.mtu = LEGACY_ADV_MTU;
        self
    }

    /// Build a [`Face`] pairing this transport with the link service its
    /// framing needs: `LpLinkService` for NDNLPv2 (the engine fragments and
    /// reassembles), or `PassthroughLinkService` for NDNts (this face owns
    /// framing + per-sender reassembly). Add the result to the engine via the
    /// face-table's pre-built-face path.
    pub fn into_face(self) -> Face {
        match self.framing {
            BleFraming::Ndnlpv2 => Face::from_transport(self),
            BleFraming::Ndnts => {
                Face::new(Arc::new(self), Arc::new(PassthroughLinkService::default()))
            }
        }
    }

    /// Override the advertising payload budget explicitly (e.g. for a custom
    /// PHY or a controller with a different usable size).
    pub fn with_mtu(mut self, mtu: usize) -> Self {
        self.mtu = mtu.max(1);
        self
    }

    /// Publish per-frame RSSI into `sink` keyed by this face's id, feeding
    /// measured strategies via [`ndn_signals_core::SignalView`].
    pub fn with_signal_sink(mut self, sink: Arc<dyn SignalStore<FaceId> + Send + Sync>) -> Self {
        self.signal_sink = Some(sink);
        self
    }

    /// Bound the side queue behind `forward_side` (default 64 frames and 128 KiB).
    pub fn with_side_limits(self, limits: SideLimits) -> Self {
        self.lane.set_limits(limits);
        self
    }

    /// What the side queue holds and has done.
    pub fn side_stats(&self) -> SideStats {
        self.lane.stats()
    }

    /// Receive one scanned frame, publishing its RSSI to the sink if wired.
    async fn recv_inner(&self) -> Result<ScannedFrame, FaceError> {
        let scanned = self.backend.next_scanned().await?;
        if let (Some(sink), Some(rssi)) = (self.signal_sink.as_ref(), scanned.rssi_dbm) {
            sink.set_link(
                self.id,
                LinkSignals {
                    rssi_dbm: Some(rssi),
                    updated_ms: now_ms(),
                    ..LinkSignals::default()
                },
            );
        }
        Ok(scanned)
    }
}

impl Transport for BlePhy {
    fn id(&self) -> FaceId {
        self.id
    }

    fn kind(&self) -> FaceKind {
        // Reuse the Bluetooth kind: a wire kind (LP framing on), NonLocal
        // scope. `link_type() == AdHoc` is what distinguishes the connectionless
        // advertising bearer from the GATT faces.
        FaceKind::Bluetooth
    }

    fn remote_uri(&self) -> Option<String> {
        Some("ble-adv://broadcast".to_string())
    }

    fn link_type(&self) -> LinkType {
        LinkType::AdHoc
    }

    fn send_mtu(&self) -> Option<usize> {
        Some(self.mtu)
    }

    async fn send_bytes(&self, wire: Bytes) -> Result<(), FaceError> {
        // One send at a time on the radio, taking turns with the side writer.
        self.lane
            .direct(async {
                match self.framing {
                    // NDNLPv2: the LpLinkService already framed/fragmented; each call is
                    // one advert.
                    BleFraming::Ndnlpv2 => self.backend.broadcast(wire).await,
                    // NDNts: this face fragments the whole packet into 1-byte-header
                    // adverts (paired with a passthrough link service).
                    BleFraming::Ndnts => {
                        for frag in BleFraming::Ndnts.frame(&wire, self.mtu, &mut 0) {
                            self.backend.broadcast(frag).await?;
                        }
                        Ok(())
                    }
                }
            })
            .await
    }

    /// NDNLPv2 framing sends one advert per call as is, so a side frame that
    /// fits the advert goes out unchanged (the default `send_side`: marker,
    /// length, then `send_bytes`). NDNts framing cannot carry one: the peer's
    /// reassembler reads a leading octet as a fragment header and the rest as
    /// TLV, so it reports 0 and the default refuses every frame. A side frame
    /// is never fragmented.
    fn side_frame_max(&self) -> usize {
        match self.framing {
            BleFraming::Ndnlpv2 => self.mtu,
            BleFraming::Ndnts => 0,
        }
    }

    /// The non-blocking side send: the frame is queued for this face's writer task, which advertises it
    /// unchanged. Refusals are `check_side`'s, then `Full` when the queue (64 frames, 128 KiB unless
    /// [`BlePhy::with_side_limits`] says otherwise) has no room. An advert has no stream, so the stream
    /// class is `NotCarried`; an NDNts-framed face reports a `side_frame_max` of 0 and is `NotCarried`
    /// for both. NDN packets are not queued behind side frames (see `ndn_radio::SideLane`). The
    /// writer starts on the first call, so it needs a Tokio runtime then, and stops when the face is
    /// dropped.
    fn forward_side(&self, frame: Bytes, class: SideClass) -> Result<(), SideRefused> {
        check_side(&frame, class, self.side_frame_max())?;
        if !self.lane.is_started() {
            let backend = Arc::clone(&self.backend);
            self.lane.start(move |advert| {
                let backend = Arc::clone(&backend);
                async move { backend.broadcast(advert).await }
            })?;
        }
        SideLane::try_push_all(&[&self.lane], &frame)
    }

    /// Whether the writer's queue has room for a frame: what `forward_side` reads first.
    fn side_room(&self, class: SideClass) -> bool {
        class != SideClass::Datagram || self.lane.has_room()
    }

    async fn recv_bytes(&self) -> Result<Bytes, FaceError> {
        self.recv_bytes_with_addr().await.map(|(b, _)| b)
    }

    async fn recv_bytes_with_addr(&self) -> Result<(Bytes, Option<FaceAddr>), FaceError> {
        match self.framing {
            BleFraming::Ndnlpv2 => {
                let s = self.recv_inner().await?;
                Ok((s.frame, s.addr.map(FaceAddr::Ether)))
            }
            // NDNts: feed each scanned advert into the per-sender reassembler
            // (keyed by BD_ADDR) and surface only complete packets.
            BleFraming::Ndnts => loop {
                let s = self.recv_inner().await?;
                let key = s.addr.unwrap_or([0u8; 6]);
                let whole = self.reasm.lock().unwrap().feed(key, &s.frame);
                if let Some(pkt) = whole {
                    return Ok((pkt, s.addr.map(FaceAddr::Ether)));
                }
            },
        }
    }

    /// Advertising payload size is fixed at construction (legacy vs extended).
    fn set_send_mtu(&self, _mtu: Option<u64>) -> Result<Option<u64>, MtuError> {
        Err(MtuError::Immutable)
    }

    /// A broadcast medium has no per-peer connection to keep alive.
    fn set_persistency(&self, _persistency: FacePersistency) -> Result<(), PersistencyError> {
        Err(PersistencyError::Immutable)
    }
}

fn now_ms() -> u32 {
    use std::sync::OnceLock;
    use std::time::Instant;
    static BASE: OnceLock<Instant> = OnceLock::new();
    BASE.get_or_init(Instant::now).elapsed().as_millis() as u32
}

// Hardware-free loopback bus (tests + simulation)
mod loopback;
pub use loopback::{LoopbackAdvBus, LoopbackEndpoint};

// The ESP32-C5 serial-bridged BLE backend (the first real AdvBackend, over BLE 5 extended advertising).
#[cfg(feature = "serial")]
mod serial;
#[cfg(feature = "serial")]
pub use serial::Esp32BleBackend;

// The shared-mux BLE backend: BLE over a *shared* SerialRadioBackend so one host connection carries both
// the Wi-Fi FrameIo and the BLE bearer of the unified ESP32-C5 firmware (see `SharedBleBackend`).
#[cfg(feature = "shared-mux")]
mod shared;
#[cfg(feature = "shared-mux")]
pub use shared::SharedBleBackend;

// The Mac's built-in Bluetooth (CoreBluetooth via btleplug) as a receive-capable named-radio BLE PHY.
#[cfg(feature = "mac")]
mod mac;
#[cfg(feature = "mac")]
pub use mac::MacBleBackend;

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;
    use std::time::Duration;

    use ndn_signals_core::{NodeSignals, SignalView};

    const ADDR_A: [u8; 6] = [0xA0; 6];
    const ADDR_B: [u8; 6] = [0xB0; 6];

    /// Minimal in-memory `SignalStore` for asserting RSSI plumbing.
    #[derive(Default)]
    struct TestSink {
        links: Mutex<std::collections::HashMap<u64, LinkSignals>>,
    }
    impl SignalView<FaceId> for TestSink {
        fn link(&self, face: FaceId) -> Option<LinkSignals> {
            self.links.lock().unwrap().get(&face.0).copied()
        }
        fn node(&self) -> NodeSignals {
            NodeSignals::default()
        }
        fn neighbor(&self, _face: FaceId) -> Option<NodeSignals> {
            None
        }
    }
    impl SignalStore<FaceId> for TestSink {
        fn set_link(&self, face: FaceId, signals: LinkSignals) {
            self.links.lock().unwrap().insert(face.0, signals);
        }
        fn set_node(&self, _signals: NodeSignals) {}
        fn set_neighbor(&self, _face: FaceId, _signals: NodeSignals) {}
    }

    #[tokio::test]
    async fn broadcast_reaches_peer_not_self() {
        let bus = LoopbackAdvBus::new();
        let a = Arc::new(bus.endpoint(1, ADDR_A, -50));
        let b = Arc::new(bus.endpoint(2, ADDR_B, -60));

        a.broadcast(Bytes::from_static(b"hello")).await.unwrap();

        // B hears A's advertisement, with A's address and B's observed RSSI.
        let got = tokio::time::timeout(Duration::from_millis(200), b.next_scanned())
            .await
            .expect("B should hear A")
            .unwrap();
        assert_eq!(got.frame, Bytes::from_static(b"hello"));
        assert_eq!(got.addr, Some(ADDR_A));
        assert_eq!(got.rssi_dbm, Some(-60));

        // A does NOT hear its own transmission (half-duplex radio).
        let self_heard = tokio::time::timeout(Duration::from_millis(100), a.next_scanned()).await;
        assert!(self_heard.is_err(), "a node must not hear its own advert");
    }

    #[tokio::test]
    async fn recv_publishes_rssi_to_sink() {
        let bus = LoopbackAdvBus::new();
        let sink = Arc::new(TestSink::default());
        let face = BlePhy::new(FaceId(7), Arc::new(bus.endpoint(7, ADDR_A, -42)))
            .with_signal_sink(sink.clone());
        let peer = Arc::new(bus.endpoint(8, ADDR_B, -42));

        peer.broadcast(Bytes::from_static(b"x")).await.unwrap();

        let (frame, addr) =
            tokio::time::timeout(Duration::from_millis(200), face.recv_bytes_with_addr())
                .await
                .expect("face should hear peer")
                .unwrap();
        assert_eq!(frame, Bytes::from_static(b"x"));
        assert!(
            matches!(addr, Some(FaceAddr::Ether(a)) if a == ADDR_B),
            "scanned frame must carry the sender BD_ADDR"
        );
        assert_eq!(
            sink.link(FaceId(7)).and_then(|s| s.rssi_dbm),
            Some(-42),
            "scanned RSSI must be published to the signal sink for this face"
        );
    }

    #[test]
    fn face_is_ad_hoc_with_small_mtu() {
        let bus = LoopbackAdvBus::new();
        let face = BlePhy::new(FaceId(1), Arc::new(bus.endpoint(1, ADDR_A, -50)));
        assert_eq!(face.link_type(), LinkType::AdHoc);
        assert_eq!(face.send_mtu(), Some(EXTENDED_ADV_MTU));
        assert_eq!(face.kind(), FaceKind::Bluetooth);
        let legacy = BlePhy::new(FaceId(1), Arc::new(bus.endpoint(1, ADDR_A, -50))).legacy();
        assert_eq!(legacy.send_mtu(), Some(LEGACY_ADV_MTU));
    }

    /// NDNts framing fits a legacy-advert MTU (where NDNLPv2 can't fragment):
    /// a 300-byte packet sent over 26-byte adverts is reassembled per-sender on
    /// the receiving face.
    #[tokio::test]
    async fn ndnts_legacy_round_trip_between_faces() {
        let bus = LoopbackAdvBus::new();
        let tx = BlePhy::new(FaceId(1), Arc::new(bus.endpoint(1, ADDR_A, -50)))
            .legacy()
            .ndnts_framing();
        let rx = BlePhy::new(FaceId(2), Arc::new(bus.endpoint(2, ADDR_B, -55)))
            .legacy()
            .ndnts_framing();

        // Valid Data TLV (0x06, 3-byte length 300) so reassembly can find the end.
        let pkt = {
            let mut v = vec![0x06u8, 253, 0x01, 0x2C];
            v.extend((0..300u32).map(|i| (i % 251) as u8));
            Bytes::from(v)
        };

        tx.send_bytes(pkt.clone()).await.unwrap();

        let (got, _addr) =
            tokio::time::timeout(Duration::from_millis(300), rx.recv_bytes_with_addr())
                .await
                .expect("rx should reassemble")
                .unwrap();
        assert_eq!(
            got, pkt,
            "NDNts framing must reassemble a large packet across legacy-sized adverts"
        );
    }

    /// A side frame crosses an NDNLPv2 BLE face unchanged when it fits one advert
    /// and is refused over it; an NDNts face carries none and sends nothing.
    #[tokio::test]
    async fn a_side_frame_needs_ndnlpv2_framing_and_one_advert() {
        use ndn_transport::{SIDE_MARKER, SideClass, SideRefused};
        let bus = LoopbackAdvBus::new();
        let tx = BlePhy::new(FaceId(1), Arc::new(bus.endpoint(1, ADDR_A, -50)));
        let rx = BlePhy::new(FaceId(2), Arc::new(bus.endpoint(2, ADDR_B, -55)));

        let mut fits = vec![0x42; tx.side_frame_max()];
        fits[0] = SIDE_MARKER;
        let fits = Bytes::from(fits);
        tx.send_side(fits.clone(), SideClass::Datagram)
            .await
            .unwrap();
        let got = tokio::time::timeout(Duration::from_millis(300), rx.recv_bytes())
            .await
            .expect("rx hears the advert")
            .unwrap();
        assert_eq!(got, fits, "a marked frame arrives byte-identical");

        let over = Bytes::from(vec![SIDE_MARKER; tx.side_frame_max() + 1]);
        assert!(matches!(
            tx.send_side(over, SideClass::Datagram).await,
            Err(SideRefused::TooLarge { .. })
        ));

        let ts = BlePhy::new(FaceId(3), Arc::new(bus.endpoint(3, ADDR_A, -50))).ndnts_framing();
        assert_eq!(ts.side_frame_max(), 0);
        assert_eq!(
            ts.send_side(Bytes::from_static(&[SIDE_MARKER, 1]), SideClass::Datagram)
                .await,
            Err(SideRefused::NotCarried)
        );
        let none = tokio::time::timeout(Duration::from_millis(100), rx.recv_bytes()).await;
        assert!(none.is_err(), "the refused frame was not advertised");
    }

    /// Only a marked frame goes on the side path: an NDN packet or an empty frame
    /// (marker missing) is refused `Malformed`, on the phy and through a `Radio`
    /// over it, whether or not it fits one advert, and nothing is advertised.
    #[tokio::test]
    async fn a_ble_phy_refuses_a_side_frame_without_the_marker() {
        use ndn_radio::{PhyKind, Radio, TransportPhy, WirelessPhy};
        use ndn_transport::{SideClass, SideRefused};
        let bus = LoopbackAdvBus::new();
        let tx = BlePhy::new(FaceId(1), Arc::new(bus.endpoint(1, ADDR_A, -50)));
        let rx = BlePhy::new(FaceId(2), Arc::new(bus.endpoint(2, ADDR_B, -55)));
        let radio = Radio::broadcast(
            FaceId(3),
            vec![Arc::new(TransportPhy::new(
                BlePhy::new(FaceId(4), Arc::new(bus.endpoint(4, ADDR_A, -50))),
                PhyKind::Ble,
                1,
            )) as Arc<dyn WirelessPhy>],
        );
        let ndn = Bytes::from_static(&[0x05, 0x03, 0x07, 0x01, 0x41]);
        for frame in [
            ndn,
            Bytes::new(),
            Bytes::from(vec![0x05; tx.side_frame_max()]),
        ] {
            assert_eq!(
                tx.send_side(frame.clone(), SideClass::Datagram).await,
                Err(SideRefused::Malformed),
                "{frame:02x?}"
            );
            assert_eq!(
                radio.send_side(frame, SideClass::Stream).await,
                Err(SideRefused::Malformed)
            );
        }
        let none = tokio::time::timeout(Duration::from_millis(100), rx.recv_bytes()).await;
        assert!(none.is_err(), "no refused frame was advertised");
    }

    /// A `Radio` carries a side frame over NDNLPv2 BLE phys and refuses it, fail
    /// closed, as soon as a phy it would send on is NDNts-framed (which would
    /// read the frame as TLV): `NotCarried`, `side_frame_max` 0, nothing sent.
    #[tokio::test]
    async fn a_radio_refuses_side_frames_over_an_ndnts_ble_phy() {
        use ndn_radio::{PhyKind, Radio, TransportPhy, WirelessPhy};
        use ndn_transport::{SIDE_MARKER, SideClass, SideRefused};

        let bus = LoopbackAdvBus::new();
        let phy = |id: u64, addr: [u8; 6], ndnts: bool| -> Arc<dyn WirelessPhy> {
            let ble = BlePhy::new(FaceId(id), Arc::new(bus.endpoint(id, addr, -50)));
            let ble = if ndnts { ble.ndnts_framing() } else { ble };
            Arc::new(TransportPhy::new(ble, PhyKind::Ble, 3))
        };
        assert!(phy(1, ADDR_A, false).carries_side());
        assert!(!phy(2, ADDR_A, true).carries_side());

        let rx = BlePhy::new(FaceId(9), Arc::new(bus.endpoint(9, ADDR_B, -55)));

        // NDNLPv2 only: carried, byte-identical.
        let lpv2 = Radio::broadcast(FaceId(10), vec![phy(3, ADDR_A, false)]);
        let mut frame = vec![0x24; lpv2.side_frame_max()];
        assert!(!frame.is_empty());
        frame[0] = SIDE_MARKER;
        let frame = Bytes::from(frame);
        lpv2.send_side(frame.clone(), SideClass::Datagram)
            .await
            .unwrap();
        let got = tokio::time::timeout(Duration::from_millis(300), rx.recv_bytes())
            .await
            .expect("rx hears the advert")
            .unwrap();
        assert_eq!(got, frame);

        // One NDNts phy among the phys the policy picks: refused, nothing sent.
        let mixed = Radio::broadcast(
            FaceId(11),
            vec![phy(4, ADDR_A, false), phy(5, ADDR_A, true)],
        );
        assert_eq!(mixed.side_frame_max(), 0);
        assert_eq!(
            mixed.send_side(frame, SideClass::Stream).await,
            Err(SideRefused::NotCarried)
        );
        let none = tokio::time::timeout(Duration::from_millis(100), rx.recv_bytes()).await;
        assert!(none.is_err(), "no phy sent a refused frame");
    }

    /// A backend that records each advert when its `broadcast` starts and holds it until the test
    /// grants a step, so the writer's order and pace are observable without a clock.
    struct HoldBackend {
        sent: Mutex<Vec<Bytes>>,
        steps: tokio::sync::Semaphore,
        in_flight: std::sync::atomic::AtomicUsize,
        max_in_flight: std::sync::atomic::AtomicUsize,
    }

    impl HoldBackend {
        fn new() -> Arc<Self> {
            Arc::new(Self {
                sent: Mutex::new(Vec::new()),
                steps: tokio::sync::Semaphore::new(0),
                in_flight: Default::default(),
                max_in_flight: Default::default(),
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
            panic!(
                "the backend started {} adverts, wanted {n}",
                self.sent().len()
            );
        }
    }

    #[async_trait]
    impl AdvBackend for HoldBackend {
        async fn broadcast(&self, frame: Bytes) -> Result<(), FaceError> {
            use std::sync::atomic::Ordering::SeqCst;
            self.sent.lock().unwrap().push(frame);
            let now = self.in_flight.fetch_add(1, SeqCst) + 1;
            self.max_in_flight.fetch_max(now, SeqCst);
            self.steps.acquire().await.unwrap().forget();
            self.in_flight.fetch_sub(1, SeqCst);
            Ok(())
        }
        async fn next_scanned(&self) -> Result<ScannedFrame, FaceError> {
            std::future::pending().await
        }
    }

    fn marked(tag: u8, len: usize) -> Bytes {
        let mut v = vec![tag; len.max(2)];
        v[0] = ndn_transport::SIDE_MARKER;
        Bytes::from(v)
    }

    /// `forward_side` never waits: a queue with no room refuses `Full` from a plain `fn` (the writer gets
    /// no turn), and a slot opens only when the writer takes a frame.
    #[tokio::test]
    async fn forward_side_refuses_full_at_once_and_never_awaits() {
        use ndn_radio::SideLimits;
        use ndn_transport::{SideClass, SideRefused};
        let backend = HoldBackend::new();
        let phy = BlePhy::new(FaceId(1), backend.clone()).with_side_limits(SideLimits {
            frames: 2,
            octets: 1 << 20,
        });
        assert!(
            phy.side_room(SideClass::Datagram),
            "an empty queue has room"
        );
        phy.forward_side(marked(0, 10), SideClass::Datagram)
            .unwrap();
        phy.forward_side(marked(1, 10), SideClass::Datagram)
            .unwrap();
        assert_eq!(
            phy.forward_side(marked(2, 10), SideClass::Datagram),
            Err(SideRefused::Full)
        );
        assert!(
            !phy.side_room(SideClass::Datagram),
            "a full queue has no room"
        );
        assert!(
            backend.sent().is_empty(),
            "the refusal gave the writer no turn"
        );

        backend.started(1).await;
        phy.forward_side(marked(2, 10), SideClass::Datagram)
            .unwrap();
        assert_eq!(
            phy.forward_side(marked(3, 10), SideClass::Datagram),
            Err(SideRefused::Full)
        );
        assert_eq!(phy.side_stats().refused_full, 2);
    }

    /// Side frames reach the air one advert each, unchanged and in the order they were queued.
    #[tokio::test]
    async fn forward_side_frames_leave_in_order() {
        use ndn_transport::SideClass;
        let bus = LoopbackAdvBus::new();
        let tx = BlePhy::new(FaceId(1), Arc::new(bus.endpoint(1, ADDR_A, -50)));
        let rx = BlePhy::new(FaceId(2), Arc::new(bus.endpoint(2, ADDR_B, -55)));
        let frames: Vec<Bytes> = (0..20).map(|i| marked(i, 5 + i as usize)).collect();
        for f in &frames {
            tx.forward_side(f.clone(), SideClass::Datagram).unwrap();
        }
        for want in &frames {
            let got = tokio::time::timeout(Duration::from_millis(500), rx.recv_bytes())
                .await
                .expect("rx hears the advert")
                .unwrap();
            assert_eq!(&got, want);
        }
    }

    /// A channel flood does not starve an NDN packet: it leaves right after the advert in flight, not
    /// behind the queue, and the phy never has two sends under way.
    #[tokio::test]
    async fn ndn_packets_are_not_starved_by_a_channel_flood_on_ble() {
        use ndn_transport::SideClass;
        let backend = HoldBackend::new();
        let phy = Arc::new(BlePhy::new(FaceId(1), backend.clone()));
        for i in 0..8 {
            phy.forward_side(marked(i, 10), SideClass::Datagram)
                .unwrap();
        }
        backend.started(1).await;
        let sender = {
            let phy = phy.clone();
            tokio::spawn(async move {
                phy.send_bytes(Bytes::from_static(&[0x05, 0x01, 0xAA]))
                    .await
            })
        };
        tokio::task::yield_now().await;
        tokio::task::yield_now().await;
        backend.steps.add_permits(100);
        sender.await.unwrap().unwrap();
        backend.started(9).await;
        let order: Vec<u8> = backend.sent().iter().map(|f| f[0]).collect();
        assert_eq!(
            order.iter().position(|&b| b == 0x05),
            Some(1),
            "the NDN packet followed the advert in flight: {order:02x?}"
        );
        assert_eq!(
            backend
                .max_in_flight
                .load(std::sync::atomic::Ordering::SeqCst),
            1,
            "one writer at a time"
        );
    }

    /// An NDNts-framed face carries no side frame and queues none; the stream class is `NotCarried` on
    /// every BLE face (an advert has no stream); an NDN packet is `Malformed` and an advert-sized
    /// limit is `TooLarge`. Nothing is advertised in any case.
    #[tokio::test]
    async fn forward_side_refuses_with_its_reason_and_advertises_nothing() {
        use ndn_transport::{SideClass, SideRefused};
        let bus = LoopbackAdvBus::new();
        let rx = BlePhy::new(FaceId(9), Arc::new(bus.endpoint(9, ADDR_B, -55)));
        let lpv2 = BlePhy::new(FaceId(1), Arc::new(bus.endpoint(1, ADDR_A, -50)));
        let ts = BlePhy::new(FaceId(2), Arc::new(bus.endpoint(2, ADDR_A, -50))).ndnts_framing();

        for class in [SideClass::Datagram, SideClass::Stream] {
            assert_eq!(
                ts.forward_side(marked(1, 10), class),
                Err(SideRefused::NotCarried)
            );
        }
        assert_eq!(
            lpv2.forward_side(marked(1, 10), SideClass::Stream),
            Err(SideRefused::NotCarried)
        );
        assert_eq!(
            lpv2.forward_side(Bytes::from_static(&[0x05, 0x01, 0x41]), SideClass::Datagram),
            Err(SideRefused::Malformed)
        );
        let max = lpv2.side_frame_max();
        assert_eq!(
            lpv2.forward_side(marked(1, max + 1), SideClass::Datagram),
            Err(SideRefused::TooLarge { size: max + 1, max })
        );
        let none = tokio::time::timeout(Duration::from_millis(100), rx.recv_bytes()).await;
        assert!(none.is_err(), "no refused frame was advertised");
        assert_eq!(lpv2.side_stats().queued_frames, 0);
    }

    /// Through a `Radio`, an NDNts-framed phy among those picked refuses the non-blocking path for the
    /// whole face, and the NDNLPv2 phy beside it advertises nothing.
    #[tokio::test]
    async fn a_radio_refuses_forward_side_when_a_picked_ble_phy_frames_ndnts() {
        use ndn_radio::{PhyKind, Radio, TransportPhy, WirelessPhy};
        use ndn_transport::{SideClass, SideRefused};
        let bus = LoopbackAdvBus::new();
        let rx = BlePhy::new(FaceId(9), Arc::new(bus.endpoint(9, ADDR_B, -55)));
        let phy = |id: u64, ndnts: bool| -> Arc<dyn WirelessPhy> {
            let ble = BlePhy::new(FaceId(id), Arc::new(bus.endpoint(id, ADDR_A, -50)));
            let ble = if ndnts { ble.ndnts_framing() } else { ble };
            Arc::new(TransportPhy::new(ble, PhyKind::Ble, 3))
        };
        let mixed = Radio::broadcast(FaceId(10), vec![phy(3, false), phy(4, true)]);
        assert_eq!(
            mixed.forward_side(marked(1, 10), SideClass::Datagram),
            Err(SideRefused::NotCarried)
        );
        let lpv2 = Radio::broadcast(FaceId(11), vec![phy(5, false)]);
        lpv2.forward_side(marked(2, 10), SideClass::Datagram)
            .unwrap();
        let got = tokio::time::timeout(Duration::from_millis(300), rx.recv_bytes())
            .await
            .expect("rx hears the advert")
            .unwrap();
        assert_eq!(got, marked(2, 10));
        let none = tokio::time::timeout(Duration::from_millis(100), rx.recv_bytes()).await;
        assert!(none.is_err(), "the mixed radio advertised nothing");
    }
}
