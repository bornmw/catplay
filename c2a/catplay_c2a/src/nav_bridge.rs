//! Live route-guidance bridge (Phase 1): iPhone 0x52xx (RX side,
//! dongle-as-car) -> A6 (TX side, dongle-as-iPhone).
//!
//! Single consumer task; owns all route state (single-threaded runtime,
//! no locking beyond the outbox's own state mutex).
//!
//! HUD combo (the project goal, v4): `after_maneuver_road_name` is
//! replaced with `"<label> <dist>"` — the street/exit label renders as
//! usual, the distance appended as a RIGHT-ALIGNED suffix
//! ("Lincoln Pl     200ft", "Ext 30         200ft"; over the 20-char
//! cap the label is cut and the distance follows with one space:
//! "A Very Long Pla 50ft"; see [`crate::nav_combo`]). The displayed
//! distance is the band's LOWER BOUND (53 bands: 5ft ... 200mi),
//! stable between repaints; band 0 ([0, 5ft)) has no suffix. The
//! combo refreshes when the distance crosses into a new band —
//! checked every 1 s below 2 mi (the dash is live at ~1 s; the HUD
//! must keep up) and at most every 5 s further out — plus
//! immediately on every genuine maneuver change.
//!
//! Synthetic TX index (the A6's cache identity): the A6 repaints ONLY
//! on a fresh 0x5202 index and rejects any index it has seen (evicted
//! or not — proven in-car). Every paint allocates the next monotonic
//! u16 (never reused within a TX session; u16 exhaustion disables
//! refresh rather than wrapping). The companion 0x5201 remaps
//! `current_list` to the painted index and sets `total_count = 1` —
//! the proven M1 probe pattern (experimental Audi-specific workaround;
//! the iPhone's real indices are never mutated).
//!
//! Invariants (per the ChatGPT-approved plan + pre-flash review fixes):
//! - Paint 0x5202 at forward time (genuine change), not only on the 5 s
//!   tick; repaint order is 0x5202 then 0x5201 (the proven probe order),
//!   and the paint state commits only after BOTH enqueues succeed on
//!   the same generation.
//! - Order-2 safe: a 0x5202 that arrives BEFORE the 0x5201 making its
//!   index current is cached and painted when that 0x5201 arrives (or
//!   when the 0x5202 finds its index already current).
//! - Identical-text suppression applies to SYNTHETIC refreshes of the
//!   same real maneuver only — a genuine maneuver change ALWAYS paints
//!   (fresh TX index), text or not.
//! - A combo is only attached when the distance sample MATCHES the
//!   maneuver (same index, same route epoch, < 3 s old). A redefinition
//!   of the current maneuver (same-index reroute) invalidates the
//!   sample until the next 0x5201 reconfirms it.
//! - Only the CURRENT real maneuver is painted to the A6 (its maneuver
//!   storage is 1); upcoming indexes are cached.
//! - 0x5204 (lane guidance) is forwarded with its INDEPENDENT lane
//!   index (a separate index space from the maneuver index); the A6
//!   lane-desc cap 0 is enforced by omitting the description.
//! - 0x5203 is NEVER forwarded toward the A6 (accessory-originated);
//!   route end => clean-stop inactive 0x5201 (proven in the M1 self-test).
//! - RX and TX component ids are mapped by explicit constants, not by
//!   assuming equality.
//! - Every forwarded packet is enforced against the A6's advertised
//!   caps (current_road 6, destination 6, after_maneuver 20 —
//!   truncated from the right, lane_desc 0 -> omit).
//! - A TX session boundary (outbox generation change) resets the
//!   synthetic index space (the A6's cache is fresh) and the TX-side
//!   markers; the RX route state survives and is replayed by the
//!   readiness-gate flush when the A6 re-subscribes.
//!
//! TX readiness gate: nothing is forwarded until the outbox reports a
//! live handle AND the A6's 0x5200 subscription; the latest bounded
//! state is held (one 0x5201 + maneuver cache + one distance sample)
//! and flushed when the gate opens.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use catplay_carplay_rx_gadget::{RouteGuidanceEvent, RouteGuidanceEventKind};
use catplay_carplay_tx_gadget::nav_outbox::NavOutbox;
use catplay_csm::decoder::CsmPacked;
use catplay_csm::msg::{
    LaneGuidanceInformation, RouteGuidanceManeuverInformation, RouteGuidanceState, RouteGuidanceUpdate,
};
use catplay_util::mpsc;
use futures::StreamExt;
use log::{debug, info, warn};

use crate::nav_combo::{distance_step, format_combo};

/// Component id we declare to the iPhone (RX side, dongle-as-car).
const RX_COMPONENT_ID: u16 = 1;
/// Component id the A6 declared (TX side target, dongle-as-iPhone).
const TX_COMPONENT_ID: u16 = 1;

/// A6 C8 advertised display caps (RG_CAPABILITY_AUDIT) — a contract, not
/// a hint: a native renderer may silently drop updates that exceed them.
const A6_MAX_CURRENT_ROAD: usize = 6;
const A6_MAX_DESTINATION: usize = 6;
const A6_MAX_AFTER_MANEUVER: usize = 20;

/// Band-crossing check cadence. The tick itself runs on a PERSISTENT
/// 1 s interval (recreating a sleep() per loop would be restarted by
/// every ~1 Hz 0x5201 and starve). Whether the check actually runs is
/// gated by [`Guidance::tick_due`]: every tick while NEAR (< 2 mi —
/// the dash is live at ~1 s, the HUD must keep up), at most every
/// 5 s while far.
const TICK_NEAR: Duration = Duration::from_secs(1);
const TICK_FAR: Duration = Duration::from_secs(5);
/// Near threshold: 2 mi = 3218.688 m; integer meters < 3219 are near.
const NEAR_LIMIT: u32 = 3219;
/// A distance sample older than this is stale: no combo, keep street name.
const DISTANCE_FRESH: Duration = Duration::from_secs(3);

/// Live distance sample from the latest 0x5201.
struct DistanceSample {
    meters: u32,
    /// First index of the 0x5201 current-maneuver list when sampled —
    /// the combo matching key (a sample is only valid for ITS maneuver).
    maneuver_index: u16,
    epoch: u32,
    at: Instant,
}

/// All route state. Bounded by design: one 0x5201, one distance sample,
/// one 0x5202 per maneuver index (evicted on route end / session change).
struct Guidance {
    /// Bumped on every inactive->active transition and every TX session
    /// boundary; distance samples from an older epoch never match.
    epoch: u32,
    active: bool,
    last_update: Option<RouteGuidanceUpdate>,
    distance: Option<DistanceSample>,
    maneuvers: BTreeMap<u16, RouteGuidanceManeuverInformation>,
    /// Last combo text sent to the A6, scoped to the route epoch that
    /// produced it. Change detection applies to SYNTHETIC refreshes of
    /// the same real maneuver only (no repaint => no flicker, no index
    /// burn). Genuine maneuver changes always paint, text or not.
    last_combo: Option<(u32, String)>,
    /// Synthetic monotonic TX maneuver index (the A6's cache identity):
    /// the A6 repaints ONLY on a fresh index and rejects any index it
    /// has seen (evicted or not — proven in-car). Every painted 0x5202
    /// gets the next one; never reused within a TX session.
    tx_index: u16,
    /// The TX index currently painted to the A6 for the CURRENT real
    /// maneuver (None = nothing painted this TX session: 0x5201
    /// current-lists pass through unremapped until the first paint).
    tx_painted: Option<u16>,
    /// Display step band of the last painted combo for the current real
    /// maneuver (None = not painted, or painted without a fresh
    /// distance). The tick repaints only on a band crossing.
    last_step: Option<u32>,
    /// Timestamp of the last FAR (>= 2 mi) band-crossing check — the
    /// far gate throttles the 1 s tick to at most one check per
    /// [`TICK_FAR`] (None = no far check yet this route => due).
    last_far_tick: Option<Instant>,

    last_tx_gen: u32,
    tx_ready: bool,
    /// The RX CSM session that most recently produced route state.
    /// Wireless CarPlay runs two sessions (BT bootstrap, then Wi-Fi
    /// iAP2-over-AirPlay); a Disconnected from a superseded session
    /// (BT teardown after the Wi-Fi session took over) must NOT clear
    /// state produced by the live one.
    last_active_session: Option<u32>,
}

impl Guidance {
    fn new() -> Self {
        Self {
            epoch: 0,
            active: false,
            last_update: None,
            distance: None,
            maneuvers: BTreeMap::new(),
            last_combo: None,
            tx_index: 0,
            tx_painted: None,
            last_step: None,
            last_far_tick: None,
            last_tx_gen: 0,
            tx_ready: false,
            last_active_session: None,
        }
    }

    /// Stamps the session that produced the event (called for every
    /// data event). The session id is monotonic per process, so
    /// "latest data wins" is simply the last stamp seen.
    fn mark_active_session(&mut self, session_id: u32) {
        self.last_active_session = Some(session_id);
    }

    /// First index of the latest 0x5201's current-maneuver list.
    fn current_index(&self) -> Option<u16> {
        self
            .last_update
            .as_ref()
            .and_then(|u| u.route_guidance_maneuver_current_list.as_ref())
            .and_then(|l| l.0.first().copied())
    }

    /// A distance sample is usable for `index` only when it is from the
    /// current epoch, sampled for the same maneuver, and fresh.
    fn fresh_distance(&self, index: u16) -> Option<&DistanceSample> {
        self
            .distance
            .as_ref()
            .filter(|d| d.epoch == self.epoch && d.maneuver_index == index && d.at.elapsed() < DISTANCE_FRESH)
    }

    /// The 1 s tick's near/far gate. Returns whether the band-crossing
    /// check should run on this tick: ALWAYS near (fresh distance
    /// sample < [`NEAR_LIMIT`] = 2 mi — the dash is live at ~1 s, so the
    /// HUD must keep up), at most every [`TICK_FAR`] far.
    fn tick_due(&mut self) -> bool {
        let near = self
            .current_index()
            .and_then(|i| self.fresh_distance(i))
            .is_some_and(|d| d.meters < NEAR_LIMIT);
        if near {
            return true;
        }
        let due = matches!(self.last_far_tick, None)
            || self
                .last_far_tick
                .map(|t| t.elapsed() >= TICK_FAR)
                .unwrap_or(true);
        if due {
            self.last_far_tick = Some(Instant::now());
        }
        due
    }

    fn clear(&mut self) {
        self.active = false;
        self.last_update = None;
        self.distance = None;
        self.maneuvers.clear();
        self.last_combo = None;
        self.tx_painted = None;
        self.last_step = None;
        self.last_far_tick = None;
        self.last_active_session = None;
        // tx_index is NOT reset: monotonic across routes within the TX
        // session (the A6 may reject any index it has seen).
    }

    /// Outbox generation tracking + TX readiness gate.
    ///
    /// A generation change is a TX session boundary (the A6's iAP2 pipe
    /// was replaced) — but the iPhone stream (RX side) is INDEPENDENT
    /// and still alive: the RX route state (maneuver cache, distance
    /// sample, active flag, epoch) is PRESERVED. Only the TX-side send
    /// markers are dropped; when the new A6 session re-subscribes,
    /// `flush_held` replays the current state (per pre-flash review:
    /// clearing the RX cache here left a reconnected A6 with distances
    /// but no HUD text until a brand-new 0x5202 arrived).
    fn sync_tx(&mut self, outbox: &NavOutbox) {
        let (handle, generation, subscribed) = outbox.snapshot();
        if generation != self.last_tx_gen {
            self.last_tx_gen = generation;
            self.last_combo = None;
            // TX session boundary: the A6 re-identified — its index
            // cache is fresh, so the synthetic index space restarts.
            self.tx_index = 0;
            self.tx_painted = None;
            self.last_step = None;
            self.last_far_tick = None;
            self.tx_ready = false;
            return;
        }
        let ready = handle.is_some() && subscribed;
        if ready && !self.tx_ready {
            info!("RG_BRIDGE_READY: gen={generation} — A6 subscribed, flushing held state");
            self.flush_held(outbox);
        }
        self.tx_ready = ready;
    }

    /// Gate just opened: replay the latest held 0x5201 (remapped when a
    /// paint is current), then paint the current maneuver (genuine).
    fn flush_held(&mut self, outbox: &NavOutbox) {
        if let Some(u) = self.last_update.clone() {
            let out = self.map_update(&u);
            let _ = outbox.send_if_current(self.last_tx_gen, &out);
        }
        if self.current_index().is_some() {
            self.repaint(outbox, true);
        }
    }

    /// Next synthetic TX index. Monotonic for the whole TX session (the
    /// A6 rejects any index it has seen, evicted or not); u16
    /// exhaustion disables synthetic refresh rather than wrapping to an
    /// already-used index.
    fn alloc_tx_index(&mut self) -> Option<u16> {
        if self.tx_index == u16::MAX {
            warn!("RG_TX_INDEX_EXHAUSTED: u16 index space used — synthetic refresh disabled (no wrap)");
            return None;
        }
        let next = self.tx_index;
        self.tx_index = next.wrapping_add(1);
        Some(next)
    }

    /// Paint the current real maneuver to the A6: a fresh synthetic TX
    /// index, the combo-transformed road name, 0x5202 then 0x5201 (the
    /// proven probe order).
    ///
    /// `genuine` = a real maneuver change/redefinition (ALWAYS paints —
    /// identical text on a new real maneuver must not be suppressed);
    /// synthetic = step-cadence refresh (unchanged text is suppressed —
    /// no repaint => no flicker, no index burn).
    ///
    /// The paint state commits only after BOTH enqueues succeed on the
    /// same generation: a half-paint (0x5202 without its 0x5201
    /// companion) is not assumed — the next update recovers with a
    /// fresh index (correctness over index economy).
    fn repaint(&mut self, outbox: &NavOutbox, genuine: bool) -> bool {
        let Some(index) = self.current_index() else {
            return false;
        };
        let Some(m) = self.maneuvers.get(&index).cloned() else {
            return false;
        };
        let Some(u) = self.last_update.clone() else {
            return false;
        };
        let meters = self.fresh_distance(index).map(|d| d.meters);
        let name = combo_or_plain(&m, meters);

        if !genuine
            && self
                .last_combo
                .as_ref()
                .filter(|(e, _)| *e == self.epoch)
                .map(|(_, t)| t.as_str())
                == Some(name.as_str())
        {
            return false;
        }

        let Some(tx) = self.alloc_tx_index() else {
            return false;
        };

        let mut out5202 = plain_maneuver(&m);
        out5202.index = tx;
        out5202.after_maneuver_road_name = Some(name.clone());

        // Companion 0x5201: current_list = [tx] (multi-element iPhone
        // lists collapse), total_count = 1 — the proven M1 probe
        // pattern. All distance/state fields pass through untouched
        // (the dashboard's live source; numeric unit fields never
        // touched).
        let mut out5201 = self.map_update(&u);
        out5201.route_guidance_maneuver_current_list = Some(CsmPacked::from(vec![tx]));
        out5201.route_guidance_maneuver_total_count = Some(1);

        if outbox.send_if_current(self.last_tx_gen, &out5202).is_err() {
            debug!("RG_REPAINT: 5202 send failed — repaint aborted (tx {tx} uncommitted)");
            return false;
        }
        if outbox.send_if_current(self.last_tx_gen, &out5201).is_err() {
            warn!("RG_REPAINT: 5201 send failed after 5202 — paint uncommitted; recovering on next update");
            return false;
        }

        self.tx_painted = Some(tx);
        self.last_step = meters.map(distance_step);
        self.last_combo = Some((self.epoch, name.clone()));
        info!(
            "RG_COMBO_SENT: '{name}' ({kind}) tx_index={tx} rx_index={index} step={step:?}",
            kind = if genuine { "genuine" } else { "step" },
            step = self.last_step,
        );
        true
    }

    /// 0x5201 for the A6: component remap + per-field cap enforcement
    /// (over-cap road/destination names are OMITTED — the M0/M1 lesson:
    /// an over-cap field poisons the whole update), and the
    /// current-maneuver reference remapped to the painted synthetic TX
    /// index — the A6's identity space. Before the first paint of this
    /// TX session the iPhone list passes through unremapped (transient:
    /// the first TX index is 0, matching the first real index in
    /// practice).
    fn map_update(&self, u: &RouteGuidanceUpdate) -> RouteGuidanceUpdate {
        let mut out = enforce_update_caps(u);
        if let Some(tx) = self.tx_painted {
            out.route_guidance_maneuver_current_list = Some(CsmPacked::from(vec![tx]));
            out.route_guidance_maneuver_total_count = Some(1);
        }
        out
    }

    fn on_update(&mut self, u: RouteGuidanceUpdate, outbox: &NavOutbox) {
        self.sync_tx(outbox);
        if let Some(first) = u.route_guidance_display_component_id.first() {
            check_rx_component_id("0x5201", *first);
        }

        match u.route_guidance_state {
            Some(RouteGuidanceState::NoRouteSetARouteIsNotSet)
            | Some(RouteGuidanceState::ArrivedArrivedAtTheDestination) => {
                if self.active {
                    info!("RG_ROUTE_END: route inactive/arrived — state cleared");
                }
                self.clear();
                if self.tx_ready {
                    // The proven clean stop: inactive 0x5201 (never 0x5203).
                    let stop = inactive_update();
                    match outbox.send_if_current(self.last_tx_gen, &stop) {
                        Ok(()) => debug!("RG_ROUTE_END: clean-stop 0x5201 sent"),
                        Err(e) => debug!("RG_ROUTE_END: clean-stop failed: {e}"),
                    }
                }
                return;
            }
            Some(RouteGuidanceState::RouteSetARouteIsSet) => {
                if !self.active {
                    self.active = true;
                    self.epoch += 1;
                    info!("RG_ACTIVE_ROUTE: iPhone route active (epoch {})", self.epoch);
                }
            }
            // Loading/Locating/Rerouting: keep state; the distance sample
            // ages out on its own (no stale combos).
            _ => {}
        }

        if let Some(meters) = u.distance_remaining_to_next_maneuver {
            let idx = current_index_of(&u).unwrap_or(0);
            self.distance = Some(DistanceSample {
                meters,
                maneuver_index: idx,
                epoch: self.epoch,
                at: Instant::now(),
            });
        }

        let prev_current = self.current_index();
        self.last_update = Some(u.clone());
        if !self.tx_ready {
            return; // held until the gate opens
        }

        // GENUINE maneuver transition: the current real index changed.
        // Always repaint (fresh TX index) — even when the composed text
        // is identical (identical-text suppression is for synthetic
        // refreshes of the SAME real maneuver only). When the
        // definition is not cached yet (0x5202 in flight), on_maneuver
        // paints when it arrives and finds its index current.
        let new_current = self.current_index();
        let painted =
            new_current != prev_current && new_current.is_some() && self.repaint(outbox, true);
        if painted {
            debug!("RG_FWD_5201: current transition — repaint carried the update");
        }

        if !painted {
            // Live update (dashboard distance source) — current-list
            // remapped to the painted TX index when one is current.
            let out = self.map_update(&u);
            match outbox.send_if_current(self.last_tx_gen, &out) {
                Ok(()) => {
                    debug!(
                        "RG_FWD_5201: state={:?} current_list={:?} tx_painted={:?} next_m={:?}",
                        u.route_guidance_state,
                        u.route_guidance_maneuver_current_list,
                        self.tx_painted,
                        out.distance_remaining_to_next_maneuver
                    );
                }
                Err(e) => debug!("RG_FWD_5201 failed: {e}"),
            }
        }
    }

    fn on_maneuver(&mut self, m: RouteGuidanceManeuverInformation, outbox: &NavOutbox) {
        self.sync_tx(outbox);
        check_rx_component_id("0x5202", m.route_guidance_display_component_id);

        let is_current = self.current_index() == Some(m.index);

        // A REDEFINITION of the current maneuver (same index re-sent —
        // e.g. a same-index reroute without an inactive transition)
        // makes the distance association uncertain: drop the sample;
        // the next 0x5201 (<= 1 s) reconfirms it, and the 5 s tick
        // resumes the combo. A first store for the index keeps the
        // sample (the index-match rule already guards it). Applied
        // before the tx_ready gate so it holds even while the gate is
        // closed.
        if is_current && self.maneuvers.contains_key(&m.index) {
            self.distance = None;
        }

        // The A6 stores ONE maneuver (storage capacity 1): paint only
        // the CURRENT index; upcoming indexes are cached and painted
        // when a 0x5201 makes them current.
        if !self.tx_ready || !is_current {
            self.maneuvers.insert(m.index, m);
            return;
        }
        self.maneuvers.insert(m.index, m.clone());
        info!("RG_ACTIVE_MANEUVER: index={} exit_info={:?}", m.index, m.exit_info);
        // First definition, order-2 arrival, or redefinition — all
        // genuine: always paint with a fresh TX index.
        self.repaint(outbox, true);
    }

    fn on_lanes(&mut self, l: LaneGuidanceInformation, outbox: &NavOutbox) {
        self.sync_tx(outbox);
        check_rx_component_id("0x5204", l.route_guidance_display_component_id);
        if !self.tx_ready {
            return;
        }
        let (index, lane_count) = (l.lane_guidance_index, l.lane_information.len());
        let mut out = l;
        out.route_guidance_display_component_id = TX_COMPONENT_ID;
        out.lane_guidance_description = None; // A6 lane-desc cap is 0
        match outbox.send_if_current(self.last_tx_gen, &out) {
            Ok(()) => debug!("RG_FWD_5204: index={index} lanes={lane_count}"),
            Err(e) => debug!("RG_FWD_5204 failed: {e}"),
        }
    }

    /// iPhone stream gone (0x5203 stop or RX session teardown): clear
    /// state; if the A6 is still subscribed, clear the HUD with the
    /// proven clean stop.
    fn on_disconnected(&mut self, session_id: u32, outbox: &NavOutbox) {
        // Gated clear: only the session that produced the current route
        // state may wipe it. A superseded session (e.g. the BT bootstrap
        // link dying ~2 s after the Wi-Fi iAP2 session became live) must
        // not kill the live route.
        if self.last_active_session != Some(session_id) {
            info!(
                "RG_SESSION_SUPERSEDED: session {session_id} gone (active={:?}) — route state kept",
                self.last_active_session
            );
            return;
        }
        self.sync_tx(outbox);
        if self.active {
            info!("RG_ROUTE_END: iPhone stream gone (0x5203 / session teardown) — state cleared");
        }
        self.clear();
        if self.tx_ready {
            let stop = inactive_update();
            let _ = outbox.send_if_current(self.last_tx_gen, &stop);
        }
    }

    /// 5 s cadence: the distance-step gate. A repaint (fresh TX index)
    /// happens ONLY when the current maneuver's fresh distance has
    /// crossed into a new display band — unchanged band => no repaint
    /// (no flicker, no index burn). A previous paint without a fresh
    /// distance (last_step None) is re-painted as soon as one exists.
    fn on_tick(&mut self, outbox: &NavOutbox) {
        self.sync_tx(outbox);
        if !self.tx_ready || !self.active {
            return;
        }
        let Some(index) = self.current_index() else {
            return;
        };
        let Some(d) = self.fresh_distance(index) else {
            return;
        };
        if self.last_step == Some(distance_step(d.meters)) {
            return;
        }
        self.repaint(outbox, false);
    }
}

/// Spawn the bridge. Lives for the process lifetime; exits only when the
/// RX event channel is closed (it is not, in practice).
pub fn spawn(mut events: mpsc::UnboundedReceiver<RouteGuidanceEvent>, outbox: Arc<NavOutbox>) {
    tokio::spawn(async move {
        info!(
            "RG_BRIDGE_START: iPhone->A6 route-guidance bridge live (combo check {TICK_NEAR:?} near / {TICK_FAR:?} far, < {NEAR_LIMIT} m; distance freshness {DISTANCE_FRESH:?})"
        );
        let mut g = Guidance::new();
        // PERSISTENT 1 s interval: recreating a sleep() per loop would be
        // restarted by every ~1 Hz 0x5201 and starve. The near/far
        // gating lives in Guidance::tick_due, not in the timer.
        let mut ticker = tokio::time::interval(TICK_NEAR);
        ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

        loop {
            tokio::select! {
                event = events.next() => match event {
                    Some(RouteGuidanceEvent { session_id, kind }) => match kind {
                        RouteGuidanceEventKind::Update(u) => {
                            g.mark_active_session(session_id);
                            g.on_update(u, &outbox);
                        }
                        RouteGuidanceEventKind::Maneuver(m) => {
                            g.mark_active_session(session_id);
                            g.on_maneuver(m, &outbox);
                        }
                        RouteGuidanceEventKind::Lanes(l) => {
                            g.mark_active_session(session_id);
                            g.on_lanes(l, &outbox);
                        }
                        RouteGuidanceEventKind::Disconnected => g.on_disconnected(session_id, &outbox),
                    },
                    None => {
                        info!("RG_BRIDGE_STOP: RX event channel closed — bridge exiting");
                        break;
                    }
                },
                _ = ticker.tick() => {
                    if g.tick_due() {
                        g.on_tick(&outbox);
                    }
                }
            }
        }
    });
}

// --- packet transforms (A6 caps + component remap + HUD combo) -----------

/// Explicit RX->TX component mapping guard (review fix #4): the ids are
/// both 1, but that is an assumption — if the iPhone ever addresses a
/// different component, log it (the remap to the A6's id still applies).
fn check_rx_component_id(context: &str, id: u16) {
    if id != RX_COMPONENT_ID {
        debug!(
            "RG_BRIDGE_WARN: {context} carries component id {id} (expected {RX_COMPONENT_ID}) — remapped to {TX_COMPONENT_ID}"
        );
    }
}

fn current_index_of(u: &RouteGuidanceUpdate) -> Option<u16> {
    u.route_guidance_maneuver_current_list
        .as_ref()
        .and_then(|l| l.0.first().copied())
}

/// 0x5201 for the A6: component remap + per-field cap enforcement
/// (over-cap road/destination names are OMITTED — the M0/M1 lesson: an
/// over-cap field poisons the whole update).
fn enforce_update_caps(u: &RouteGuidanceUpdate) -> RouteGuidanceUpdate {
    let mut out = u.clone();
    out.route_guidance_display_component_id = vec![TX_COMPONENT_ID];
    if let Some(s) = &out.current_road_name
        && s.chars().count() > A6_MAX_CURRENT_ROAD
    {
        out.current_road_name = None;
    }
    if let Some(s) = &out.destination_name
        && s.chars().count() > A6_MAX_DESTINATION
    {
        out.destination_name = None;
    }
    out
}

/// The HUD road name for a repaint: `"<dist> <label>"` (combo — distance
/// first, exit label or street name) when a fresh distance sample
/// exists, else the plain capped road name.
fn combo_or_plain(m: &RouteGuidanceManeuverInformation, meters: Option<u32>) -> String {
    let name = m.after_maneuver_road_name.as_deref();
    match (meters, m.exit_info.as_deref()) {
        (Some(m), exit) => format_combo(m, exit, name).unwrap_or_else(|| plain_name(name)),
        (None, _) => plain_name(name),
    }
}

/// Plain road name, truncated to the A6 cap when necessary.
fn plain_name(name: Option<&str>) -> String {
    name.map(|s| truncate_chars(s, A6_MAX_AFTER_MANEUVER)).unwrap_or_default()
}

/// 0x5202 for the A6: component remap + cap truncation of the road name.
/// All other fields (maneuver type, geometry, exit_info, static
/// distances) are preserved exactly as the iPhone sent them; the caller
/// sets the synthetic TX index and the final road name.
fn plain_maneuver(m: &RouteGuidanceManeuverInformation) -> RouteGuidanceManeuverInformation {
    let mut out = m.clone();
    out.route_guidance_display_component_id = TX_COMPONENT_ID;
    if let Some(name) = &out.after_maneuver_road_name
        && name.chars().count() > A6_MAX_AFTER_MANEUVER
    {
        out.after_maneuver_road_name = Some(truncate_chars(name, A6_MAX_AFTER_MANEUVER));
    }
    out
}

/// Clean stop to the A6: inactive 0x5201 (the M1-proven sequence).
fn inactive_update() -> RouteGuidanceUpdate {
    RouteGuidanceUpdate {
        route_guidance_display_component_id: vec![TX_COMPONENT_ID],
        route_guidance_state: Some(RouteGuidanceState::NoRouteSetARouteIsNotSet),
        ..Default::default()
    }
}

fn truncate_chars(s: &str, max: usize) -> String {
    s.chars().take(max).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    use catplay_csm::decoder::{AsCsmPacket, CsmPacketBox};
    use catplay_iap2_client::{CsmClientHandle, CsmRemote, CsmSessionResult, CsmSessionStatus};

    /// What the (mock) A6 received, in order.
    #[derive(Debug, PartialEq)]
    enum Sent {
        Update { cur: Option<u16>, total: Option<u16> },
        Maneuver { index: u16, name: Option<String> },
    }

    /// Recording TX handle: enqueued packets land in `sent`.
    #[derive(Clone)]
    struct RecHandle {
        sent: Arc<Mutex<Vec<Sent>>>,
        remote: CsmRemote,
    }

    impl RecHandle {
        fn new() -> (Self, Arc<Mutex<Vec<Sent>>>) {
            let sent = Arc::new(Mutex::new(Vec::new()));
            (Self { sent: sent.clone(), remote: CsmRemote::airplay() }, sent)
        }
    }

    impl CsmClientHandle for RecHandle {
        fn disconnect(&self) {}
        fn is_server(&self) -> bool {
            true
        }
        fn is_closed(&self) -> bool {
            false
        }
        fn is_downgrade(&self) -> bool {
            false
        }
        fn is_writable(&self) -> bool {
            true
        }
        fn remote(&self) -> &CsmRemote {
            &self.remote
        }
        fn status(&self) -> CsmSessionStatus {
            CsmSessionStatus::Writable
        }
        fn send(&self, packet: &dyn AsCsmPacket) -> CsmSessionResult<()> {
            let p = packet.as_csm();
            if let Some(u) = p.cast::<RouteGuidanceUpdate>() {
                let cur = u
                    .route_guidance_maneuver_current_list
                    .as_ref()
                    .and_then(|l| l.0.first().copied());
                self.sent.lock().unwrap().push(Sent::Update {
                    cur,
                    total: u.route_guidance_maneuver_total_count,
                });
            } else if let Some(m) = p.cast::<RouteGuidanceManeuverInformation>() {
                self.sent.lock().unwrap().push(Sent::Maneuver {
                    index: m.index,
                    name: m.after_maneuver_road_name.clone(),
                });
            }
            Ok(())
        }
        fn send_all(&self, _packets: &[CsmPacketBox]) -> CsmSessionResult<()> {
            Ok(())
        }
        fn send_file_reserve(&self) -> Option<u8> {
            None
        }
        fn send_file(&self, _file_id: u8, _file_type: u16, _setup_data: &[u8], _source: Vec<u8>) {}
    }

    fn maneuver(index: u16, street: Option<&str>, exit: Option<&str>) -> RouteGuidanceManeuverInformation {
        RouteGuidanceManeuverInformation {
            route_guidance_display_component_id: RX_COMPONENT_ID,
            index,
            after_maneuver_road_name: street.map(|s| s.into()),
            exit_info: exit.map(|s| s.into()),
            ..Default::default()
        }
    }

    fn update(list: Vec<u16>, meters: u32) -> RouteGuidanceUpdate {
        RouteGuidanceUpdate {
            route_guidance_display_component_id: vec![RX_COMPONENT_ID],
            route_guidance_state: Some(RouteGuidanceState::RouteSetARouteIsSet),
            distance_remaining_to_next_maneuver: Some(meters),
            route_guidance_maneuver_current_list: Some(CsmPacked::from(list)),
            route_guidance_maneuver_total_count: Some(7),
            ..Default::default()
        }
    }

    fn sample(meters: u32, index: u16, epoch: u32) -> DistanceSample {
        DistanceSample {
            meters,
            maneuver_index: index,
            epoch,
            at: Instant::now(),
        }
    }

    /// Subscribed outbox with a recording handle (the handle is returned
    /// so a TX-session boundary test can publish a CLONE — sharing the
    /// same `sent` vec).
    fn subscribed_outbox() -> (Arc<NavOutbox>, Arc<Mutex<Vec<Sent>>>, RecHandle) {
        let (handle, sent) = RecHandle::new();
        let outbox = NavOutbox::new();
        let generation = outbox.publish(Arc::new(handle.clone()));
        outbox.mark_route_subscribed(generation);
        (outbox, sent, handle)
    }

    #[test]
    fn combo_or_plain_prefers_combo_with_fresh_distance() {
        let m = maneuver(0, Some("I-87 North"), Some("Exit 30"));
        // Fresh distance: combo (label first, right-aligned band
        // token — 3210 m is in the [1.9mi, 2mi) bracket => "1.9mi").
        assert_eq!(
            combo_or_plain(&m, Some(3210)),
            "Ext 30         1.9mi"
        );
        // No distance sample: plain street name.
        assert_eq!(combo_or_plain(&m, None), "I-87 North");
        // No street name at all: the right-aligned band token alone.
        let m2 = maneuver(0, None, None);
        assert_eq!(
            combo_or_plain(&m2, Some(3210)),
            format!("{:>width$}", "1.9mi", width = 20)
        );
    }

    #[test]
    fn cap_enforcement_on_update() {
        let u = RouteGuidanceUpdate {
            route_guidance_display_component_id: vec![RX_COMPONENT_ID],
            current_road_name: Some("Main Street Long".into()), // 16 > 6
            destination_name: Some("Test Destination".into()), // 18 > 6
            ..Default::default()
        };
        let out = enforce_update_caps(&u);
        assert_eq!(out.current_road_name, None);
        assert_eq!(out.destination_name, None);
        assert_eq!(out.route_guidance_display_component_id, vec![TX_COMPONENT_ID]);

        let u2 = RouteGuidanceUpdate {
            route_guidance_display_component_id: vec![RX_COMPONENT_ID],
            current_road_name: Some("Main".into()),
            destination_name: Some("Test".into()),
            ..Default::default()
        };
        let out2 = enforce_update_caps(&u2);
        assert_eq!(out2.current_road_name.as_deref(), Some("Main"));
        assert_eq!(out2.destination_name.as_deref(), Some("Test"));
    }

    #[test]
    fn plain_maneuver_truncates_over_cap_street() {
        let m = maneuver(0, Some("A Very Long Street Name Indeed"), None);
        let out = plain_maneuver(&m);
        let name = out.after_maneuver_road_name.as_deref().unwrap();
        assert!(name.chars().count() <= A6_MAX_AFTER_MANEUVER);
        assert_eq!(name, "A Very Long Street N");
    }

    #[test]
    fn genuine_transition_repaints_identical_text() {
        let (outbox, sent, _handle) = subscribed_outbox();
        let mut g = Guidance::new();
        g.active = true;
        g.epoch = 1;

        // Maneuver 0 "Main St" becomes current at 320 m:
        // paint tx_index=0 with "Main St        500ft" (320 m is in
        // the [500ft, 0.2mi) bracket => lower bound "500ft").
        g.on_maneuver(maneuver(0, Some("Main St"), None), &outbox);
        g.on_update(update(vec![0], 320), &outbox);
        assert_eq!(
            *sent.lock().unwrap(),
            vec![
                Sent::Maneuver { index: 0, name: Some("Main St        500ft".into()) },
                Sent::Update { cur: Some(0), total: Some(1) },
            ]
        );
        assert_eq!(g.tx_painted, Some(0));

        // GENUINE transition to maneuver 1 with the IDENTICAL text:
        // must still paint (fresh tx_index=1) — identical-text
        // suppression is for synthetic refreshes of the SAME maneuver
        // only (ChatGPT P0).
        g.on_maneuver(maneuver(1, Some("Main St"), None), &outbox);
        g.on_update(update(vec![1], 320), &outbox);
        let s = sent.lock().unwrap();
        assert_eq!(s.len(), 4);
        assert_eq!(s[2], Sent::Maneuver { index: 1, name: Some("Main St        500ft".into()) });
        assert_eq!(s[3], Sent::Update { cur: Some(1), total: Some(1) });
        drop(s);
        assert_eq!(g.tx_painted, Some(1));

        // Live 0x5201 for the same current maneuver: current-list
        // remapped to the painted TX index, total_count = 1.
        g.on_update(update(vec![1], 300), &outbox);
        let s = sent.lock().unwrap();
        assert_eq!(s[4], Sent::Update { cur: Some(1), total: Some(1) });
    }

    #[test]
    fn step_gate_repaints_only_on_band_crossing() {
        let (outbox, sent, _handle) = subscribed_outbox();
        let mut g = Guidance::new();
        g.active = true;
        g.epoch = 1;

        g.on_maneuver(maneuver(0, Some("Elm St"), None), &outbox);
        g.on_update(update(vec![0], 300), &outbox); // band 8 (500ft band)
        assert_eq!(sent.lock().unwrap().len(), 2);
        assert_eq!(g.last_step, Some(distance_step(300)));

        // Same band (250 m, still < 321.8688): no repaint, no index burn.
        g.distance = Some(sample(250, 0, 1));
        g.on_tick(&outbox);
        assert_eq!(sent.lock().unwrap().len(), 2);
        assert_eq!(g.tx_painted, Some(0));

        // Band crossing (140 m < 152.4 = 400ft band): fresh tx_index.
        g.distance = Some(sample(140, 0, 1));
        g.on_tick(&outbox);
        let s = sent.lock().unwrap();
        assert_eq!(s.len(), 4);
        assert_eq!(s[2], Sent::Maneuver { index: 1, name: Some("Elm St         400ft".into()) });
        assert_eq!(s[3], Sent::Update { cur: Some(1), total: Some(1) });
        drop(s);
        assert_eq!(g.tx_painted, Some(1));
    }

    #[test]
    fn band_zero_crossing_repaints_plain_name() {
        // Crossing into band 0 ([0, 5ft)) REMOVES the suffix — a real
        // HUD transition (suffix -> plain street name), so it repaints
        // with a fresh TX index and must NOT be suppressed.
        let (outbox, sent, _handle) = subscribed_outbox();
        let mut g = Guidance::new();
        g.active = true;
        g.epoch = 1;

        g.on_maneuver(maneuver(0, Some("Elm St"), None), &outbox);
        g.on_update(update(vec![0], 10), &outbox); // band 2: "25ft"
        assert_eq!(sent.lock().unwrap().len(), 2);
        assert_eq!(g.last_step, Some(distance_step(10)));

        // 1 m < 1.524 (5ft): band 0 — the suffix is gone.
        g.distance = Some(sample(1, 0, 1));
        g.on_tick(&outbox);
        let s = sent.lock().unwrap();
        assert_eq!(s.len(), 4);
        assert_eq!(s[2], Sent::Maneuver { index: 1, name: Some("Elm St".into()) });
        assert_eq!(s[3], Sent::Update { cur: Some(1), total: Some(1) });
        drop(s);
        assert_eq!(g.tx_painted, Some(1));
    }

    #[test]
    fn tick_gate_near_every_far_throttled() {
        let mut g = Guidance::new();
        g.active = true;
        g.epoch = 1;
        g.last_update = Some(update(vec![0], 5000)); // 5000 m >= 2 mi

        // Far, no far check yet: due (first check), then throttled.
        g.distance = Some(sample(5000, 0, 1));
        assert!(g.tick_due());
        assert!(!g.tick_due());

        // Near (< 2 mi): due on EVERY tick, no throttling.
        g.distance = Some(sample(1000, 0, 1));
        assert!(g.tick_due());
        assert!(g.tick_due());

        // Stale sample (neither near nor fresh) falls back to the far
        // gate, which is now due again after the prior far check.
        g.distance = Some(sample(5000, 0, 1));
        g.distance.as_mut().unwrap().at = Instant::now() - DISTANCE_FRESH - Duration::from_secs(1);
        assert!(!g.tick_due()); // far gate: throttled within 5 s
    }

    #[test]
    fn tx_session_boundary_resets_index_space() {
        let (outbox, sent, handle) = subscribed_outbox();
        let mut g = Guidance::new();
        g.active = true;
        g.epoch = 1;
        g.on_maneuver(maneuver(0, Some("Elm St"), None), &outbox);
        g.on_update(update(vec![0], 300), &outbox);
        assert_eq!(g.tx_painted, Some(0));
        assert_eq!(g.tx_index, 1);

        // The A6 re-identified (new generation): the index cache is
        // fresh, so the synthetic space restarts at 0. The first event
        // after the boundary settles the gate (held); the second
        // opens it — flush_held replays the held 0x5201 (pass-through)
        // and PAINTS the current maneuver at the restarted tx 0.
        let new_gen = outbox.publish(Arc::new(handle.clone()));
        outbox.mark_route_subscribed(new_gen); // the A6 re-subscribes (0x5200)
        g.on_update(update(vec![0], 300), &outbox); // gate settle (held)
        g.on_update(update(vec![0], 300), &outbox); // gate opens + replay
        let s = sent.lock().unwrap();
        assert_eq!(s.len(), 6);
        assert_eq!(s[2], Sent::Update { cur: Some(0), total: Some(7) }); // flush pass-through
        assert_eq!(s[3], Sent::Maneuver { index: 0, name: Some("Elm St         500ft".into()) });
        assert_eq!(s[4], Sent::Update { cur: Some(0), total: Some(1) }); // companion
        drop(s);
        assert_eq!(g.tx_painted, Some(0));
    }

    #[test]
    fn u16_exhaustion_disables_refresh_without_wrap() {
        let (outbox, sent, _handle) = subscribed_outbox();
        let mut g = Guidance::new();
        g.active = true;
        g.epoch = 1;
        g.on_maneuver(maneuver(0, Some("Elm St"), None), &outbox);
        g.on_update(update(vec![0], 300), &outbox);
        assert_eq!(g.tx_painted, Some(0));

        g.tx_index = u16::MAX; // exhausted
        g.on_maneuver(maneuver(1, Some("Oak St"), None), &outbox);
        g.on_update(update(vec![1], 300), &outbox);
        // No PAINT, no wrap to 0: the live 0x5201 still flows, remapped
        // to the last painted index (the HUD keeps the last known text
        // until a fresh index can be allocated).
        let s = sent.lock().unwrap();
        assert_eq!(s.len(), 3);
        assert_eq!(s[2], Sent::Update { cur: Some(0), total: Some(1) });
        drop(s);
        assert_eq!(g.tx_painted, Some(0));
        assert_eq!(g.tx_index, u16::MAX);
    }

    #[test]
    fn update_passthrough_before_first_paint() {
        let (outbox, sent, _handle) = subscribed_outbox();
        let mut g = Guidance::new();
        g.active = true;
        g.epoch = 1;
        // Settle the TX gate (first sync consumes the generation
        // boundary; the second opens it).
        g.sync_tx(&outbox);
        g.sync_tx(&outbox);

        // No maneuver cached, nothing painted: the iPhone's
        // current-list (multi-element) and total pass through.
        g.on_update(update(vec![5, 6], 100), &outbox);
        let s = sent.lock().unwrap();
        assert_eq!(s.len(), 1);
        assert_eq!(s[0], Sent::Update { cur: Some(5), total: Some(7) });
        assert_eq!(g.tx_painted, None);
    }

    #[test]
    fn non_current_maneuver_is_cached_only() {
        let (outbox, _sent, _handle) = subscribed_outbox();
        let mut g = Guidance::new();
        g.active = true;
        g.epoch = 1;
        g.last_update = Some(update(vec![0], 100));
        let m = maneuver(5, Some("Upcoming St"), None); // upcoming, not current
        g.on_maneuver(m, &outbox);
        // Cached for the order-2 paint; the A6 (storage 1) never sees
        // a non-current index, and nothing is painted.
        assert!(g.maneuvers.contains_key(&5));
        assert_eq!(g.tx_painted, None);
    }

    #[test]
    fn redefined_current_maneuver_invalidates_distance_and_repaints() {
        let (outbox, sent, _handle) = subscribed_outbox();
        let mut g = Guidance::new();
        g.active = true;
        g.epoch = 1;

        g.on_maneuver(maneuver(0, Some("Route A Street"), Some("Exit 30")), &outbox);
        g.on_update(update(vec![0], 3200), &outbox);
        assert!(g.fresh_distance(0).is_some());
        assert_eq!(sent.lock().unwrap().len(), 2);

        // Same-index redefinition (reroute without an inactive
        // transition): the distance association is now uncertain — the
        // sample is dropped; the redefinition is genuine and repaints
        // (plain name until the next 0x5201 reconfirms the distance).
        g.on_maneuver(maneuver(0, Some("Route B Street"), Some("Exit 12")), &outbox);
        assert!(g.fresh_distance(0).is_none());
        let s = sent.lock().unwrap();
        assert_eq!(s.len(), 4);
        assert_eq!(s[2], Sent::Maneuver { index: 1, name: Some("Route B Street".into()) });
    }
}
