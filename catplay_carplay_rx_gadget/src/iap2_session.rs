use std::{
    collections::BTreeMap,
    fmt,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU32, Ordering},
    },
    time::{Duration, Instant},
};

use async_trait::async_trait;
use catplay_iap2_client::{CsmClientHandleRef, CsmFileTransferEvent, CsmSession, CsmSessionResult, tokio::ClientSessionHelper};
use catplay_mfi::MfiDeficeRef;
use catplay_util::{mpsc, spawn, AbortOnDropHandle};
use futures::StreamExt;
use log::{debug, info, warn};
use macaddr::MacAddr6;

use catplay_csm::{
    decoder::{CsmFlag, CsmPacketBox, CsmPacketId},
    msg::*,
};

/// M1: maximum RG_BOOT_RX summary lines per session (log-partition budget:
/// ~50 bytes/line * 200 = ~10 KB worst case, vs the 768 K partition).
const BOOT_RX_MAX: u32 = 200;

/// Phase 1 diagnostic: flush interval for the whole-session RX traffic
/// histogram (`RG_RX_TRAFFIC`) — one bounded line per interval.
const RX_TRAFFIC_FLUSH_SECS: u64 = 30;

/// Which iAP2 transport a CSM session runs on — tags the RG log markers
/// (`[BT]` / `[WIFI]`) so the bootstrap (BT) and the authoritative
/// (Wi-Fi iAP2-over-AirPlay) sessions are distinguishable in the logs.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum RgTransport {
    Bluetooth,
    AirPlay,
    Usb,
}

impl RgTransport {
    pub fn tag(self) -> &'static str {
        match self {
            RgTransport::Bluetooth => "BT",
            RgTransport::AirPlay => "WIFI",
            RgTransport::Usb => "USB",
        }
    }
}

static RG_SESSION_ID: AtomicU32 = AtomicU32::new(0);

/// Phase 1: the RouteGuidanceDisplayComponent identifier we declare to the
/// iPhone (dongle-as-car). The bridge remaps it to the A6's id explicitly
/// (never by assumption).
pub const RG_COMPONENT_ID: u16 = 1;

/// A CSM session to connect with iPhone's iAP2 over USB, Bluetooth(Wi-Fi details advertisement only), or AirPlay RTSP transports.
pub struct CarPlayServerSession {
    mfi: Option<MfiDeficeRef>,
    identity: CarPlaySessionIdentity,
    start: Instant,

    id: IdentificationInformation,
    wifi: Option<AccessoryWiFiConfigurationInformation>,

    now_playing: Option<NowPlayingUpdate>,
    now_playing_summary: NowPlayingSummary,
    now_playing_next_cover_art: Option<u8>,
    cover_art_transfer_start: Option<Instant>,

    gps_sub: bool,

    // M1 bootstrap capture state: bounded by BOOT_RX_MAX lines and the
    // 15 s window (see respond()).
    boot_rx_logged: u32,
    boot_rx_done: bool,

    // Phase 1: route-guidance bridge feed (None = not wired, events dropped).
    rg_sink: Option<RouteGuidanceSink>,
    /// Unique id of this CSM session (tags its RG events + log markers).
    session_id: u32,
    /// Transport tag for the RG log markers ([BT] / [WIFI] / [USB]).
    rg_tag: &'static str,
    /// Device accepted our identification — the 0x5200 route-guidance
    /// request is only sent after this (mirrors the A6's bootstrap order).
    id_accepted: bool,
    /// Device authentication completed.
    auth_succeeded: bool,
    /// The 0x5200 route-guidance request was sent exactly once
    /// (idempotent across the identification/auth callback order).
    rg_requested: bool,
    /// Phase 1 diagnostic: resubscribe trigger (None = not wired).
    rg_resub: Option<RouteGuidanceResub>,
    /// Shared with the resubscribe watcher task: true once BOTH
    /// identification-accepted and authentication-succeeded have been
    /// seen (the 0x5200 re-send is gated on it, like the first send).
    rg_ready: Arc<AtomicBool>,

    // Phase 1 diagnostic: whole-session RX traffic histogram (type name
    // -> count), SHARED with an independent 30 s flush task (spawned in
    // start()) — the flush runs on its own timer, so it fires even when
    // the iPhone goes CSM-quiet (a flush polled in respond() would never
    // run without incoming traffic). Unknown ids surface as
    // CsmUnknownPacket(0xNNNN) names.
    rx_traffic: Arc<std::sync::Mutex<BTreeMap<String, u32>>>,
    rx_traffic_total: Arc<AtomicU32>,
    /// Aborts the traffic-flush task when the session goes away.
    rg_flush_task: Option<AbortOnDropHandle<()>>,

    events_rx: mpsc::UnboundedReceiver<CarPlayServerSessionEventRx>,
    events_tx: mpsc::UnboundedSender<CarPlayServerSessionEventTx>,
}

#[derive(Debug, Clone)]
pub struct CarPlaySessionIdentity {
    pub name: String,             //  "MB Infotainment"
    pub model_identifier: String, // "MB_B-H-3"
    pub manufacturer: String,     // "Mercedes-Benz"
    pub serial_number: String,
    pub firmware_version: String,
    pub hardware_version: String,
    pub display_name: String, //  "MB Infotainment 29172"

    // USB transport (value should be 1; 1st interface on the gadget)
    pub ncm_iface: Option<u8>,

    // Wireless transport
    pub bt_mac: Option<MacAddr6>,
    pub wifi_ssid: Option<String>,
    pub wifi_passphrase: Option<String>,
    pub wifi_is_wpa: bool,
    pub wifi_channel: Option<u8>,

    /// Whether current session will be USB or Bluetooth/AirPlay one; some operations are illegal depending on the mode and will kill the connection.
    pub is_usb_transport: bool,

    pub has_gps: bool,

    /// Whether NowPlaying should be subscribed; useless for a temporary Bluetooth connection during CarPlay pairing.
    pub wants_now_playing: bool,
}

impl Default for CarPlaySessionIdentity {
    fn default() -> Self {
        Self {
            name: "CatPlay".into(),
            model_identifier: "CatPlay".into(),
            manufacturer: "CatPlay".into(),
            serial_number: "123456789".into(),
            firmware_version: "1.0".into(),
            hardware_version: "1.0".into(),
            display_name: "CatPlay HU".into(),
            ncm_iface: None,
            bt_mac: None,
            wifi_ssid: None,
            wifi_passphrase: None,
            wifi_is_wpa: true,
            wifi_channel: None,
            is_usb_transport: false,
            has_gps: false,
            wants_now_playing: false,
        }
    }
}

#[allow(clippy::large_enum_variant)]
pub enum CarPlayServerSessionEventTx {
    /// iPhone requests regular GPS updates.
    StartLocationInformation(StartLocationInformation),
    /// iPhone no longer needs regular GPS updates.
    StopLocationInformat(StopLocationInformation),

    /// Current status of NowPlaying; deltas are already automatically merged for convenience.
    NowPlayingMerged(NowPlayingUpdate),
    /// Transfer of new cover art was started.
    ///
    /// User can decide if the previous cover art should be shown temporarly or a placeholder should be shown instead.
    CoverArtInvalidated,
    /// Transfer of cover art has failed(for example, the size was insane).
    /// No automatic retries are expected until the current track changes.
    CoverArtFailure,
    /// JPEG data of latest cover art.
    ///
    /// Empty buffer may mean "no cover art available" or that it's being fetched from the internet and a real one will follow.
    CoverArt(Vec<u8>),
}

pub enum CarPlayServerSessionEventRx {
    /// Feed GPS GPRMC data.
    FeedGpsGprmc(GPRMCDataStatusValuesNotification),
    /// Feed GPS NMEA data.
    FeedGpsNmea(LocationInformation),
}

/// Route-guidance packets received FROM the real iPhone (Phase 1 bridge
/// input). The dongle-as-car side declares a RouteGuidanceDisplayComponent,
/// so the iPhone streams these once it starts a route.
///
/// Tagged with the producing session's id: wireless CarPlay runs TWO CSM
/// sessions (BT bootstrap, then Wi-Fi iAP2-over-AirPlay as the
/// authoritative one). A Disconnected from a SUPERSEDED session (e.g. the
/// BT teardown after the Wi-Fi session took over) must NOT clear route
/// state produced by the authoritative session.
#[derive(Debug, Clone)]
pub struct RouteGuidanceEvent {
    pub session_id: u32,
    pub kind: RouteGuidanceEventKind,
}

#[derive(Debug, Clone)]
pub enum RouteGuidanceEventKind {
    /// 0x5201 — live route state (distance to next maneuver, active index).
    Update(RouteGuidanceUpdate),
    /// 0x5202 — maneuver metadata (exit_info, road name, geometry).
    Maneuver(RouteGuidanceManeuverInformation),
    /// 0x5204 — lane guidance.
    Lanes(LaneGuidanceInformation),
    /// The RX session went away (pipe torn down): the bridge clears all
    /// route state and stops emitting — but only when the session that
    /// died is the one that produced the state (see RouteGuidanceEvent).
    Disconnected,
}

/// Cloneable handle the RX session uses to publish route-guidance events
/// to the c2a bridge (None = bridge not wired, events dropped).
#[derive(Clone)]
pub struct RouteGuidanceSink {
    tx: mpsc::UnboundedSender<RouteGuidanceEvent>,
}

impl RouteGuidanceSink {
    pub fn new(tx: mpsc::UnboundedSender<RouteGuidanceEvent>) -> Self {
        Self { tx }
    }

    /// Push a session-tagged event. Non-blocking and infallible
    /// (unbounded channel): the bridge is the sole consumer; a slow
    /// bridge only grows the queue, it can never stall the CSM callback.
    pub fn push(&self, session_id: u32, kind: RouteGuidanceEventKind) {
        let _ = self.tx.unbounded_send(RouteGuidanceEvent { session_id, kind });
    }
}

/// Phase 1 diagnostic: trigger to re-send the 0x5200 route-guidance
/// request on the CURRENT RX session (subscription-timing test — resend
/// 0x5200 while parked with Apple Maps navigation already running). The
/// sender side is stable across session re-estabishments: each new
/// session registers its own trigger channel, the latest registration
/// wins, and the previous session's watcher task dies with its receiver.
#[derive(Clone)]
pub struct RouteGuidanceResub {
    current: Arc<std::sync::Mutex<Option<mpsc::UnboundedSender<()>>>>,
}

impl RouteGuidanceResub {
    pub fn new() -> Self {
        Self {
            current: Arc::new(std::sync::Mutex::new(None)),
        }
    }

    /// c2a side: trigger a 0x5200 re-send on the current session.
    /// Returns false when there is no active session.
    pub fn trigger(&self) -> bool {
        let Some(tx) = self.current.lock().unwrap().clone() else {
            return false;
        };
        tx.unbounded_send(()).is_ok()
    }

    /// Session side: create this session's trigger channel, register the
    /// sender (replacing any previous registration — the old session is
    /// gone: its receiver is dropped and its watcher task ends), and
    /// return the receiver for the session's watcher task.
    pub fn session_channel(&self) -> mpsc::UnboundedReceiver<()> {
        let (tx, rx) = mpsc::unbounded();
        *self.current.lock().unwrap() = Some(tx);
        rx
    }
}

#[derive(Default, Eq, PartialEq)]
struct NowPlayingSummary {
    title: Option<String>,
    artists: Option<String>,
    album: Option<String>,
}

impl NowPlayingSummary {
    fn from_update(update: &NowPlayingUpdate) -> Self {
        let Some(media_item) = &update.media_item_attributes else {
            return Self::default();
        };

        Self {
            title: media_item.media_item_title.clone(),
            artists: media_item.media_item_artist.clone(),
            album: media_item.media_item_album_title.clone(),
        }
    }
}

impl fmt::Display for NowPlayingSummary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let title = self.title.as_deref().filter(|s| !s.is_empty());
        let artists = self.artists.as_deref().filter(|s| !s.is_empty());
        let album = self.album.as_deref().filter(|s| !s.is_empty());

        match (title, artists, album) {
            (Some(title), Some(artists), Some(album)) => write!(f, "{title} - {artists} ({album})"),
            (Some(title), Some(artists), None) => write!(f, "{title} - {artists}"),
            (Some(title), None, Some(album)) => write!(f, "{title} ({album})"),
            (Some(title), None, None) => f.write_str(title),
            (None, Some(artists), Some(album)) => write!(f, "{artists} ({album})"),
            (None, Some(artists), None) => f.write_str(artists),
            (None, None, Some(album)) => f.write_str(album),
            (None, None, None) => f.write_str("<unknown>"),
        }
    }
}

impl CarPlayServerSession {
    fn publish(&mut self, event: CarPlayServerSessionEventTx) {
        let _ = self.events_tx.unbounded_send(event);
    }

    pub fn on_event(&mut self, ev: CarPlayServerSessionEventRx, _handle: CsmClientHandleRef) {
        match ev {
            CarPlayServerSessionEventRx::FeedGpsGprmc(packet) => {
                if self.gps_sub {
                    _handle.send(&packet);
                } else {
                    warn!("Ignoring GPRMC because GPS sub is inactive");
                }
            }
            CarPlayServerSessionEventRx::FeedGpsNmea(packet) => {
                if self.gps_sub {
                    _handle.send(&packet);
                } else {
                    warn!("Ignoring NMEA because GPS sub is inactive");
                }
            }
        }
    }

    pub fn on_now_playing(&mut self, np: NowPlayingUpdate) {
        if self.now_playing.is_none() {
            self.now_playing.replace(np);
        } else {
            if let Some(Some(artwork_file_transfer_id)) = np
                .media_item_attributes
                .as_ref()
                .map(|m| m.media_item_artwork_file_transfer_identifier)
                && Some(artwork_file_transfer_id) != self.now_playing_next_cover_art
            {
                info!("Cover art invalidated; waiting for transfer ID {artwork_file_transfer_id}");
                self.publish(CarPlayServerSessionEventTx::CoverArtInvalidated);

                self.now_playing_next_cover_art
                    .replace(artwork_file_transfer_id);
                self.cover_art_transfer_start.replace(Instant::now());
            }

            let latest = self.now_playing.as_mut().unwrap();
            latest.deep_merge(np);
            debug!("Now playing: {latest:?}");
        }

        if let Some(now_playing) = &self.now_playing {
            let summary = NowPlayingSummary::from_update(now_playing);
            if summary != self.now_playing_summary {
                info!("Now playing summary: {summary}");
                self.now_playing_summary = summary;
            }
        }

        self.publish(CarPlayServerSessionEventTx::NowPlayingMerged(self.now_playing.clone().unwrap()));
    }

    pub fn new(
        mfi: Option<MfiDeficeRef>,
        identity: CarPlaySessionIdentity,
        rg_sink: Option<RouteGuidanceSink>,
        rg_resub: Option<RouteGuidanceResub>,
        transport: RgTransport,
    ) -> (
        Self,
        mpsc::UnboundedSender<CarPlayServerSessionEventRx>,
        mpsc::UnboundedReceiver<CarPlayServerSessionEventTx>,
    ) {
        let (events_tx0, events_rx0) = mpsc::unbounded();
        let (events_tx1, events_rx1) = mpsc::unbounded();

        (
            Self {
                mfi,
                start: Instant::now(),
                id: Self::id(&identity),
                wifi: Self::wifi(&identity),
                identity,
                session_id: RG_SESSION_ID.fetch_add(1, Ordering::Relaxed),
                rg_tag: transport.tag(),
                now_playing: None,
                now_playing_summary: NowPlayingSummary::default(),
                now_playing_next_cover_art: None,
                cover_art_transfer_start: None,
                events_rx: events_rx0,
                events_tx: events_tx1,
                gps_sub: false,
                boot_rx_logged: 0,
                boot_rx_done: false,
                rg_sink,
                id_accepted: false,
                auth_succeeded: false,
                rg_requested: false,
                rg_resub,
                rg_ready: Arc::new(AtomicBool::new(false)),
                rx_traffic: Arc::new(std::sync::Mutex::new(BTreeMap::new())),
                rx_traffic_total: Arc::new(AtomicU32::new(0)),
                rg_flush_task: None,
            },
            events_tx0,
            events_rx1,
        )
    }

    /// Pipe teardown: the bridge clears route state ONLY if this session
    /// is the one that produced it (session-tagged Disconnected — a
    /// superseded BT session dying after the Wi-Fi session took over
    /// must not wipe the live route state).
    fn drop_session(&mut self) {
        if let Some(sink) = &self.rg_sink {
            sink.push(self.session_id, RouteGuidanceEventKind::Disconnected);
        }
    }

    /// Both 0x5200 preconditions are met — the resubscribe watcher task
    /// may send (LIVE state: the task reads this Arc, never a captured
    /// copy — ChatGPT pre-flight P0).
    fn mark_rg_ready(&self) {
        if self.id_accepted && self.auth_succeeded && !self.rg_ready.load(Ordering::Relaxed) {
            self.rg_ready.store(true, Ordering::Relaxed);
            info!("RG_RX_RESUB_READY[{}]: id_accepted=true auth_succeeded=true — 0x5200 resubscribe armed", self.rg_tag);
        }
    }

    /// Phase 1: send the 0x5200 route-guidance request to the iPhone —
    /// exactly once, and only after BOTH identification was accepted
    /// and authentication succeeded (call order between the two
    /// callbacks is not assumed). Declares our display component and
    /// supports_exit_info (without it the iPhone never populates
    /// 0x5202.exit_info).
    fn maybe_start_route_guidance(&mut self, handle: &CsmClientHandleRef) -> CsmSessionResult<()> {
        if !self.id_accepted || !self.auth_succeeded || self.rg_requested {
            return Ok(());
        }
        handle.send(&StartRouteGuidanceUpdates {
            route_guidance_display_component_id: vec![RG_COMPONENT_ID],
            source_name: CsmFlag::Yes,
            source_supports_route_guidance: CsmFlag::Yes,
            supports_exit_info: CsmFlag::Yes,
            destination_time_zone_offset_minutes: CsmFlag::No,
            ev_charge_info: CsmFlag::No,
        })?;
        self.rg_requested = true;
        info!(
            "RG_RX_5200_SENT[{}] @ {:?}: requested route guidance updates from iPhone (component {RG_COMPONENT_ID}, exit_info=Yes)",
            self.rg_tag,
            Instant::now() - self.start
        );
        Ok(())
    }

    pub fn id(identity: &CarPlaySessionIdentity) -> IdentificationInformation {
        let mut id = IdentificationInformation {
            name: identity.name.clone(),
            model_identifier: identity.model_identifier.clone(),
            manufacturer: identity.manufacturer.clone(),
            serial_number: identity.serial_number.clone(),
            firmware_version: identity.firmware_version.clone(),
            hardware_version: identity.hardware_version.clone(),
            ..IdentificationInformation::default()
        };

        fn flatten_wants(groups: &[(bool, &[u16])]) -> Vec<u16> {
            let len = groups
                .iter()
                .filter_map(|(want, ids)| want.then_some(ids.len()))
                .sum();
            let mut out = Vec::with_capacity(len);
            for (want, ids) in groups {
                if *want {
                    out.extend_from_slice(ids);
                }
            }
            out
        }

        let wants_tx = [
            (
                true,
                &[
                    StartNowPlayingUpdates::PACKET_ID,
                    StopNowPlayingUpdates::PACKET_ID,
                    SetNowPlayingInformation::PACKET_ID,
                    StartCallStateUpdates::PACKET_ID,
                    StopCallStateUpdates::PACKET_ID,
                    InitiateCall::PACKET_ID,
                    StartListUpdates::PACKET_ID,
                    StopListUpdates::PACKET_ID,
                ][..],
            ),
            /* Phase 1: we (device/car) send 0x5200 (start) and 0x5203
               (stop) to the iPhone — both device->accessory, so both
               belong in messages_sent_by_accessory. This mirrors the
               A6's own accepted identification exactly (its sent list
               carries 0x5200 + 0x5203). */
            (
                true,
                &[
                    StartRouteGuidanceUpdates::PACKET_ID,
                    StopRouteGuidanceUpdates::PACKET_ID,
                ][..],
            ),
            /* Illegal if GPS is not declared */
            (identity.has_gps, &[LocationInformation::PACKET_ID][..]),
            /* Illegal if live transport is not USB */
            (
                identity.is_usb_transport,
                &[
                    StartPowerUpdates::PACKET_ID,
                    StopPowerUpdates::PACKET_ID,
                    PowerSourceUpdate::PACKET_ID,
                ][..],
            ),
            /* Illegal if Wi-Fi capability is not declared */
            (
                identity.wifi_ssid.is_some(),
                &[AccessoryWiFiConfigurationInformation::PACKET_ID][..],
            ),
        ];

        let wants_rx = [
            (
                true,
                &[
                    NowPlayingUpdate::PACKET_ID,
                    DeviceInformationUpdate::PACKET_ID,
                    DeviceUUIDUpdate::PACKET_ID,
                    CallStateUpdate::PACKET_ID,
                    ListUpdate::PACKET_ID,
                ][..],
            ),
            /* Phase 1: the iPhone (accessory) streams 0x5201/02/04 to us
               (dongle-as-car) — accessory->device, so they belong in
               messages_received_from_device. 0x5203 (stop) is NOT here:
               it is device->accessory — the CAR sends it (the A6 lists it
               in its own sent ids and we receive it from the A6 on the TX
               side). Listing it here is what the iPhone rejected. */
            (
                true,
                &[
                    RouteGuidanceUpdate::PACKET_ID,
                    RouteGuidanceManeuverInformation::PACKET_ID,
                    LaneGuidanceInformation::PACKET_ID,
                ][..],
            ),
            /* Illegal if GPS is not declared */
            (
                identity.has_gps,
                &[StartLocationInformation::PACKET_ID, StopLocationInformation::PACKET_ID][..],
            ),
            /* Illegal if EA session is not declared */
            (
                false,
                &[
                    StartExternalAccessoryProtocolSession::PACKET_ID,
                    StopExternalAccessoryProtocolSession::PACKET_ID,
                ][..],
            ),
            /* Illegal if Wi-Fi capability is not declared */
            (
                identity.wifi_ssid.is_some(),
                &[RequestAccessoryWiFiConfigurationInformation::PACKET_ID][..],
            ),
        ];

        id.messages_sent_by_accessory = IdentificationInformation::pack_ids(&flatten_wants(&wants_tx));
        id.messages_received_from_device = IdentificationInformation::pack_ids(&flatten_wants(&wants_rx));
        id.power_providing_capability = PowerProvidingCapability::Advanced;
        id.maximum_current_drawn_from_device = 0u16;
        id.supported_language = vec!["en".into()];
        id.current_language = "en".into();
        id.vehicle_information_component = Some(VehicleInformationComponent {
            identifier: 1,
            name: "VEH_INFO_USE".into(),
            display_name: identity.display_name.clone(),
            engine_type: vec![EngineTypes::Gasoline],
            ..VehicleInformationComponent::default()
        });

        // Phase 1: route-guidance display component. Generous caps: the
        // iPhone sends us full street/exit strings (the A6's own caps of
        // 6/6/20 are enforced by the c2a bridge at forward time, not here).
        id.route_guidance_display_component = vec![RouteGuidanceDisplayComponent {
            identifier: RG_COMPONENT_ID,
            name: "RG_HUD_USE".into(),
            max_current_road_name_length: Some(32),
            max_destination_name_length: Some(32),
            max_after_maneuver_road_name_length: Some(32),
            max_maneuver_description_length: Some(32),
            max_guidance_maneuver_storage_capacity: Some(4),
            max_lane_guidance_description_length: Some(32),
            max_lane_guidance_storage_capacity: Some(4),
        }];

        if identity.has_gps {
            id.location_information_component = Some(LocationInformationComponent {
                identifier: 4001,
                name: "LOC_USE".into(),
                global_positioning_system_fix_data: CsmFlag::Yes,
                recommended_minimum_specific_gps_transit_data: CsmFlag::Yes,
                gps_satellites_in_view: CsmFlag::No,
                vehicle_speed_data: CsmFlag::Yes,
                vehicle_gyro_data: CsmFlag::No,
                vehicle_accelerometer_data: CsmFlag::No,
                vehicle_heading_data: CsmFlag::No,
            });
        }

        if let Some(ncm_iface) = identity.ncm_iface {
            id.usb_host_transport_component = Some(USBHostTransportComponent {
                transport_component_identifier: 1001,
                transport_component_name: "USB_USE".into(),
                transport_supports_iap2_connection: CsmFlag::Yes,
                usb_host_transport_car_play_interface_number: Some(ncm_iface),
                transport_supports_car_play: CsmFlag::Yes,
                ..USBHostTransportComponent::default()
            });
        }

        if let Some(bt_mac) = identity.bt_mac {
            let mac_bytes = bt_mac.into_array();

            id.bluetooth_transport_component = vec![BluetoothTransportComponent {
                transport_component_identifier: 1,
                transport_component_name: "IAP2-Bluetooth".into(),
                transport_supports_iap2_connection: CsmFlag::Yes,
                bluetooth_transport_media_access_control_address: mac_bytes,
            }];
        }

        if identity.wifi_ssid.is_some() {
            id.wireless_car_play_transport_component = vec![WirelessCarPlayTransportComponent {
                transport_component_identifier: 2,
                transport_component_name: "IAP2-Wireless".into(),
                transport_supports_iap2_connection: CsmFlag::Yes,
                transport_supports_car_play: CsmFlag::Yes,
                ..WirelessCarPlayTransportComponent::default()
            }];
        }

        id
    }

    pub fn wifi(identity: &CarPlaySessionIdentity) -> Option<AccessoryWiFiConfigurationInformation> {
        let wifi_ssid = identity.wifi_ssid.clone()?;

        Some(AccessoryWiFiConfigurationInformation {
            wifi_ssid: wifi_ssid.clone(),
            passphrase: identity.wifi_passphrase.clone(),
            security_type: match (identity.wifi_is_wpa, identity.wifi_passphrase.clone()) {
                (true, Some(_)) => Some(AccessoryWiFiConfigurationSecurityType::Wpa2PersonalWpa3PersonalTransitionMode),
                (false, Some(_)) => Some(AccessoryWiFiConfigurationSecurityType::Wep),
                _ => Some(AccessoryWiFiConfigurationSecurityType::None),
            },
            channel: identity.wifi_channel,
        })
    }
}

impl Drop for CarPlayServerSession {
    fn drop(&mut self) {
        self.drop_session();
    }
}

#[async_trait]
impl CsmSession for CarPlayServerSession {
    async fn start(&mut self, handle: CsmClientHandleRef) -> CsmSessionResult<()> {
        info!(
            "RG_RX_SESSION_OPEN[{}] session_id={}: CSM session live on this iAP2 transport",
            self.rg_tag, self.session_id
        );
        // Phase 1 diagnostic: resubscribe watcher — re-sends 0x5200 on
        // trigger (one-shot `rg-resubscribe` command). Runs independent
        // of INCOMING traffic, so it works even when the iPhone is
        // CSM-quiet (the boot log shows zero iPhone CSM traffic after the
        // setup phase — polling a trigger in respond() would deadlock).
        if let Some(rg_resub) = &self.rg_resub {
            let mut rx = rg_resub.session_channel();
            let handle = handle.clone();
            let ready = self.rg_ready.clone();
            let tag = self.rg_tag;
            let session_id = self.session_id;
            tokio::spawn(async move {
                while let Some(()) = rx.next().await {
                    if !ready.load(Ordering::Relaxed) {
                        warn!("RG_RX_5200_RESUB[{tag}]: ignored — identification/auth not complete");
                        continue;
                    }
                    match handle.send(&StartRouteGuidanceUpdates {
                        route_guidance_display_component_id: vec![RG_COMPONENT_ID],
                        source_name: CsmFlag::Yes,
                        source_supports_route_guidance: CsmFlag::Yes,
                        supports_exit_info: CsmFlag::Yes,
                        destination_time_zone_offset_minutes: CsmFlag::No,
                        ev_charge_info: CsmFlag::No,
                    }) {
                        Ok(()) => info!("RG_RX_5200_RESUB[{tag}] session_id={session_id}: re-sent 0x5200 route-guidance request to iPhone (enqueued)"),
                        Err(err) => warn!("RG_RX_5200_RESUB[{tag}]: send failed: {err}"),
                    }
                }
            });
        }

        // Phase 1 diagnostic: INDEPENDENT traffic-flush timer (ChatGPT
        // pre-flight P0) — the histogram must flush even when the iPhone
        // is CSM-quiet, so it cannot live in respond() (which only runs
        // on incoming packets). One bounded line per interval; the task
        // is aborted with the session (rg_flush_task).
        {
            let traffic = self.rx_traffic.clone();
            let total = self.rx_traffic_total.clone();
            let tag = self.rg_tag;
            let session_id = self.session_id;
            self.rg_flush_task = Some(spawn(async move {
                let mut ticker = tokio::time::interval(Duration::from_secs(RX_TRAFFIC_FLUSH_SECS));
                loop {
                    ticker.tick().await;
                    let (summary, count) = {
                        let map = traffic.lock().unwrap();
                        let count = total.load(Ordering::Relaxed);
                        let summary = map
                            .iter()
                            .map(|(n, c)| format!("{n}={c}"))
                            .collect::<Vec<_>>()
                            .join(" ");
                        (summary, count)
                    };
                    if count > 0 {
                        info!("RG_RX_TRAFFIC[{tag}] session_id={session_id}: {summary} ({count} pkts since last flush)");
                        traffic.lock().unwrap().clear();
                        total.store(0, Ordering::Relaxed);
                    }
                }
            }));
        }
        Ok(())
    }

    async fn on_file_event(&mut self, id: u8, ev: CsmFileTransferEvent, _handle: CsmClientHandleRef) -> CsmSessionResult<()> {
        if Some(id) != self.now_playing_next_cover_art {
            debug!("Ignored event for file transfer id {id}");
            return Ok(());
        }

        match ev {
            CsmFileTransferEvent::Completed { data, size, .. } => {
                let transfer_start = self.cover_art_transfer_start.unwrap_or(Instant::now());
                info!("New cover art with size {size}; took {:?}", Instant::now() - transfer_start);
                self.publish(CarPlayServerSessionEventTx::CoverArt(data));
            }
            CsmFileTransferEvent::Cancelled => {
                warn!("Cover art transfer was cancelled at file id {id}");
                self.publish(CarPlayServerSessionEventTx::CoverArtFailure);
            }
            _ => {}
        }
        Ok(())
    }

    async fn respond(&mut self, packet: CsmPacketBox, _handle: CsmClientHandleRef) -> CsmSessionResult<()> {
        debug!("Received from iPhone @ {:?}: {:?}", Instant::now() - self.start, packet);

        // Route-guidance diagnostics (M1, revised per pre-flash review):
        // capture the REAL device's behavior in bounded, fixed-size lines
        // (an unbounded per-packet Debug dump was the fix10 partition-
        // exhaustion risk). Two parts:
        //   1) RG_BOOT_RX — type summary of every packet in the first 15 s,
        //      capped at BOOT_RX_MAX lines, terminated by RG_BOOT_RX_DONE.
        //   2) RG_RX_52xx — structured summaries of the real iPhone's route
        //      guidance for the WHOLE session: the M2 comparison data
        //      (what a genuine iPhone sends as 0x5201/0x5202/0x5203/0x5204).
        // Note: a device never sends IdentificationInformation (the iAP2
        // flow is StartIdentification -> accessory ID -> Accepted), so no
        // device-identification capture exists by design.
        let since = Instant::now() - self.start;
        // Type name from the Debug repr's first token (the repr is only
        // formatted, never logged) — shared by the boot capture and the
        // whole-session traffic histogram below.
        let d = format!("{packet:?}");
        let name = d.split(' ').next().unwrap_or("<unknown>");
        if !self.boot_rx_done {
            if since < Duration::from_secs(15) && self.boot_rx_logged < BOOT_RX_MAX {
                self.boot_rx_logged += 1;
                info!("RG_BOOT_RX @ {:?}: {name} len={}", since, packet.measure());
            } else {
                self.boot_rx_done = true;
                info!("RG_BOOT_RX_DONE: lines={} (15 s window closed or cap {})", self.boot_rx_logged, BOOT_RX_MAX);
            }
        }

        // Whole-session RX traffic histogram — accumulated here, flushed
        // by the independent timer task in start() (one bounded line per
        // RX_TRAFFIC_FLUSH_SECS, even when the iPhone is CSM-quiet).
        // Unknown ids surface as CsmUnknownPacket(0xNNNN) names.
        *self.rx_traffic.lock().unwrap().entry(name.to_string()).or_insert(0) += 1;
        self.rx_traffic_total.fetch_add(1, Ordering::Relaxed);

        if let Some(u) = packet.cast::<RouteGuidanceUpdate>() {
            info!(
                "RG_RX_5201[{}] session_id={} @ {:?}: state={:?} current_list={:?} total={:?} source={:?}",
                self.rg_tag,
                self.session_id,
                since,
                u.route_guidance_state,
                u.route_guidance_maneuver_current_list,
                u.route_guidance_maneuver_total_count,
                u.source_name,
            );
            // Phase 1: feed the bridge (live distance + route state).
            if let Some(sink) = &self.rg_sink {
                sink.push(self.session_id, RouteGuidanceEventKind::Update(u.clone()));
            }
        }
        if let Some(m) = packet.cast::<RouteGuidanceManeuverInformation>() {
            info!(
                "RG_RX_5202[{}] session_id={} @ {:?}: index={} type={:?} after_road={:?} dist_m={:?} exit_info={:?}",
                self.rg_tag, self.session_id, since, m.index, m.maneuver_type, m.after_maneuver_road_name, m.distance_between_maneuver, m.exit_info
            );
            // Phase 1: feed the bridge (maneuver metadata incl. exit_info).
            if let Some(sink) = &self.rg_sink {
                sink.push(self.session_id, RouteGuidanceEventKind::Maneuver(m.clone()));
            }
        }
        if packet.cast::<StopRouteGuidanceUpdates>().is_some() {
            info!("RG_RX_5203[{}] session_id={} @ {:?}: iPhone stopped route guidance updates", self.rg_tag, self.session_id, since);
            // Phase 1: route ended upstream — the bridge clears state.
            if let Some(sink) = &self.rg_sink {
                sink.push(self.session_id, RouteGuidanceEventKind::Disconnected);
            }
        }
        if let Some(l) = packet.cast::<LaneGuidanceInformation>() {
            info!("RG_RX_5204[{}] session_id={} @ {:?}: index={} lanes={}", self.rg_tag, self.session_id, since, l.lane_guidance_index, l.lane_information.len());
            // Phase 1: feed the bridge (lane guidance, pass-through).
            if let Some(sink) = &self.rg_sink {
                sink.push(self.session_id, RouteGuidanceEventKind::Lanes(l.clone()));
            }
        }

        if packet.cast::<IdentificationAccepted>().is_some() {
            info!("RG_RX_IDENT_ACCEPTED @ {:?}: device accepted dongle identification", since);
            self.id_accepted = true;
            self.maybe_start_route_guidance(&_handle)?;
            self.mark_rg_ready();
        }

        // if let Some(_) = packet.cast::<IdentificationAccepted>() {
        //     _handle.send(&PowerSourceUpdate {
        //         available_current_for_device: Some(1000),
        //         device_battery_should_charge_if_power_is_present: Some(true),
        //     })?;
        // }

        if let Some(np) = packet.cast::<NowPlayingUpdate>() {
            self.on_now_playing(np.clone());
        }

        if let Some(start_location) = packet.cast::<StartLocationInformation>() {
            self.gps_sub = true;
            info!("RG_RX_LOCATION_START @ {:?}: device requests location updates (gps_sub on)", since);
            self.publish(CarPlayServerSessionEventTx::StartLocationInformation(start_location.clone()));
        }

        if let Some(stop_location) = packet.cast::<StopLocationInformation>() {
            self.gps_sub = false;
            self.publish(CarPlayServerSessionEventTx::StopLocationInformat(stop_location.clone()));
        }

        if packet.cast::<AuthenticationSucceeded>().is_some() {
            info!("RG_RX_AUTH_SUCCEEDED @ {:?}: device authentication complete", since);
            // _handle.send(&StartPowerUpdates {
            //     maximum_current_drawn_from_accessory: CsmFlag::Yes,
            //     device_battery_will_charge_if_power_is_present: CsmFlag::Yes,
            //     ..StartPowerUpdates::default()
            // })?;
            // _handle.send(&PowerSourceUpdate {
            //     available_current_for_device: Some(1000),
            //     device_battery_should_charge_if_power_is_present: Some(true),
            // })?;

            if self.identity.wants_now_playing {
                _handle.send(&StartNowPlayingUpdates::all())?;
            }

            // Phase 1: ask the iPhone to stream route guidance (sent
            // exactly once via maybe_start_route_guidance, which requires
            // id_accepted as well — the call order of the two callbacks
            // is not assumed).
            self.auth_succeeded = true;
            self.maybe_start_route_guidance(&_handle)?;
            self.mark_rg_ready();
        }

        if ClientSessionHelper::handle_auth(self.mfi.clone(), &packet, _handle.clone()).await? {
            debug!("Handled auth");
            return Ok(());
        }

        let mut accepted = false;
        let mut responded_to_wifi = false;

        if ClientSessionHelper::handle_id(&packet, _handle.clone(), &mut accepted, &self.id).await? {
            debug!("Handled id");
            // if accepted {}
            return Ok(());
        }

        if let Some(wifi) = self.wifi.as_ref()
            && ClientSessionHelper::handle_wifi(&packet, _handle.clone(), &mut responded_to_wifi, wifi).await?
        {
            debug!("Handled wifi");
            return Ok(());
        }

        return Ok(());
    }
}
