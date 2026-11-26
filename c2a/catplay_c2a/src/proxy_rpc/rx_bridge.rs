use std::time::Duration;

use async_trait::async_trait;
use catplay_carplay::{
    audio::{AudioPlayerBox, AudioRecorderBox, AudioStreamBasicDescription},
    carplay_rx::{AirPlayReceiverHandleRef, AirPlayReceiverSink},
    modes::AirPlayModeState,
    msg::{AudioFormat, AudioType, Command, ControllerFeature, InfoMessageResponse, StreamType},
    rtsp_frame::{RtspError, RtspResponse, RtspResult},
    screen::rx::ScreenReceiverSinkBox,
};
use catplay_carplay_rx_gadget::{
    CarPlayServerSession, CarPlaySessionIdentity, RgTransport, RouteGuidanceResub, RouteGuidanceSink,
};
use catplay_iap2_client::CsmSessionBox;
use catplay_mfi::MfiDeficeRef;
use catplay_util::{AsyncShutdown, EventReconciler, EventSleeper};

use crate::proxy_rpc::tx_adapter::TxAdapter;

/// Everything needed to bring up the Wi-Fi iAP2 CSM session (IApChannel)
/// inside a live RTSP session. Wireless CarPlay tears down the BT iAP2
/// link once the Wi-Fi session is up, so the Wi-Fi channel must carry
/// its own CSM session — fresh detect/identification/auth, then a fresh
/// 0x5200 — for route guidance to flow at all.
#[derive(Clone)]
pub struct RxSessionConfig {
    pub mfi: Option<MfiDeficeRef>,
    /// Same stable accessory identity as the BT session, with
    /// Wi-appropriate transport fields (no BT MAC, no USB iface).
    pub identity: CarPlaySessionIdentity,
    /// Shared route-guidance event sink (feeds the c2a bridge).
    pub rg_sink: Option<RouteGuidanceSink>,
    /// Shared 0x5200 resubscribe trigger (re-registered per session).
    pub rg_resub: Option<RouteGuidanceResub>,
}

pub struct CarPlayRxSession {
    tx: Option<TxAdapter>,
    handle: Option<AirPlayReceiverHandleRef>,
    rx_cfg: Option<RxSessionConfig>,
    reject: bool,
}

impl CarPlayRxSession {
    pub fn new(tx: TxAdapter, rx_cfg: Option<RxSessionConfig>) -> Self {
        Self {
            tx: Some(tx),
            handle: None,
            rx_cfg,
            reject: false,
        }
    }

    pub fn reject() -> Self {
        Self {
            tx: None,
            handle: None,
            rx_cfg: None,
            reject: true,
        }
    }

    fn tx(&mut self) -> &mut TxAdapter {
        self.tx.as_mut().expect("missing TX adapter")
    }

    fn reject_if_needed(&mut self) -> RtspResult<()> {
        if self.reject {
            return Err(RtspError::UnexpectedState("no TX session while RX has connected".into()));
        }
        Ok(())
    }
}

#[async_trait]
impl AirPlayReceiverSink for CarPlayRxSession {
    fn init(&mut self, session: AirPlayReceiverHandleRef) -> RtspResult<()> {
        self.reject_if_needed()?;
        self.handle.replace(session.clone());
        self.tx().on_init(session);
        Ok(())
    }

    async fn open_audio(
        &mut self,
        latency: Duration,
        stream_type: StreamType,
        audio_type: AudioType,
        audio_format: AudioFormat,
        pcm_format: AudioStreamBasicDescription,
        duplex: bool,
    ) -> RtspResult<AudioPlayerBox<i16>> {
        self.reject_if_needed()?;
        self.tx()
            .proxy_audio(latency, stream_type, audio_type, audio_format, pcm_format, duplex)
            .await
    }

    async fn open_microphone(
        &mut self,
        stream_type: StreamType,
        audio_type: AudioType,
        pcm_format: AudioStreamBasicDescription,
    ) -> RtspResult<AudioRecorderBox<i16>> {
        self.reject_if_needed()?;
        self.tx()
            .proxy_microphone(stream_type, audio_type, pcm_format)
            .await
    }

    async fn on_record(&mut self) -> RtspResult<()> {
        self.reject_if_needed()?;
        self.tx().proxy_record().await
    }

    async fn open_iap2(&mut self) -> Option<CsmSessionBox> {
        // Wi-Fi iAP2 channel (IApChannel): the receiver starts a CSM
        // client over this session — the shared link layer sends the
        // iAP2 detect, identification/auth run fresh, and the session
        // sends its own 0x5200 once ready. This is the authoritative
        // CSM peer once the BT link is torn down after migration.
        let cfg = self.rx_cfg.as_ref()?;
        let (session, _events_tx, _events_rx) = CarPlayServerSession::new(
            cfg.mfi.clone(),
            cfg.identity.clone(),
            cfg.rg_sink.clone(),
            cfg.rg_resub.clone(),
            RgTransport::AirPlay,
        );
        Some(Box::new(session))
    }

    async fn on_info(&mut self, info: &mut InfoMessageResponse) {
        if self.reject {
            return;
        }

        self.tx().proxy_info(info).await
    }

    async fn on_initial_setup(&mut self) -> RtspResult<()> {
        self.reject_if_needed()?;
        // TODO check busy status
        Ok(())
    }

    async fn negotiate_features(&mut self, offered: &[ControllerFeature]) -> Vec<ControllerFeature> {
        if self.reject {
            return vec![];
        }

        self.tx().proxy_features(offered).await
    }

    async fn open_screen(&mut self, latency: Duration) -> RtspResult<ScreenReceiverSinkBox> {
        self.reject_if_needed()?;
        self.tx().proxy_screen(latency).await
    }

    async fn open_alt_screen(&mut self, latency: Duration, uuid: Option<String>) -> RtspResult<ScreenReceiverSinkBox> {
        self.reject_if_needed()?;
        self.tx().proxy_alt_screen(latency, uuid).await
    }

    async fn on_command_raw(&mut self, command: &Command) -> RtspResult<RtspResponse> {
        self.reject_if_needed()?;
        self.tx().proxy_cmd_and_spy(command).await
    }

    async fn on_modes(&mut self, modes: &AirPlayModeState) {
        if let Some(tx) = self.tx.as_mut() {
            tx.on_modes(*modes).await
        }
    }
}

impl EventReconciler for CarPlayRxSession {
    type Error = RtspError;
}

impl EventSleeper for CarPlayRxSession {}

impl AsyncShutdown for CarPlayRxSession {
    async fn shutdown(&mut self) {
        if self.reject {
            return;
        }

        self.tx().on_shutdown().await;
    }
}

impl Drop for CarPlayRxSession {
    fn drop(&mut self) {
        if self.reject {
            return;
        }

        self.tx().on_drop();
    }
}
