//! GUI-independent pure presentation state (`DOMAIN_AND_DATA_MODEL.md §3.4–3.5`,
//! `UX_AND_MULTI_ECHELON_OPS.md §3`).
//!
//! Zero world authority: consumes only server-projected `ObservedSnapshotBatch`, `StateFrame`,
//! `TacticalGraphicBatch`, `FactEventBatch`, and `TimeScaleSync` updates, supporting local
//! `PresentationTime` read-only freeze while background `C_NET` keeps live state current.

use std::collections::{BTreeMap, VecDeque};

use glam::DVec3;
use our_schema::OrgId;
use our_sim_kernel::SyncTier;
use our_spatial::{
    ecef_to_lla, lla_to_ecef, BoundingSphereEcef, EcefPos, LlaCoord, LocalEnuFrame, SpaceZoneId,
};

use our_session_net::state_frame::{WireControlMode, WireInfoKind, WireLinkState};
use our_session_net::wire::pb;
use our_session_net::StateFrame;

const MAX_EVENT_LOG_ENTRIES: usize = 256;
const MAX_CHAPTER_MILESTONES: usize = 64;
/// Maximum simulation speed multiplier permitting direct stick-level `ControlSlot` takeover
/// without forcing a synchronous fallback to `1x` (`UX_AND_MULTI_ECHELON_OPS.md §3.3`).
pub const MAX_DIRECT_TAKEOVER_SPEED: f32 = 2.0;

/// Distinguishes own-faction truth/actual entities from isolated `TrackTable` contacts whose
/// monotonic `track_id` space overlaps numerically (`1..N`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EntityKey {
    pub is_track: bool,
    pub id: u64,
}

impl EntityKey {
    #[inline]
    pub const fn from_pb_info_kind(info_kind: i32, id: u64) -> Self {
        Self {
            is_track: info_kind != (pb::InfoKind::Actual as i32)
                && info_kind != (pb::InfoKind::Reported as i32),
            id,
        }
    }

    #[inline]
    pub const fn from_wire_info_kind(info_kind: WireInfoKind, id: u64) -> Self {
        Self {
            is_track: !matches!(info_kind, WireInfoKind::Actual | WireInfoKind::Reported),
            id,
        }
    }
}

/// Camera bookmark saved during Alert -> Drill-down (`UX_AND_MULTI_ECHELON_OPS.md §3.1`).
#[derive(Debug, Clone, PartialEq)]
pub struct ViewBookmark {
    pub name: String,
    pub sync_tier: SyncTier,
    pub anchor_lla: LlaCoord,
    pub half_extent_m: f64,
}

/// Read-only visual projection of one entity or `TrackTable` contact.
#[derive(Debug, Clone, PartialEq)]
pub struct EntityViewEntry {
    pub key: EntityKey,
    pub info_kind: i32,
    pub affiliation: i32,
    pub domain: i32,
    pub echelon: i32,
    pub function_code: String,
    pub pos_ecef: EcefPos,
    pub vel_mps: [f32; 3],
    pub health_ratio: f32,
    pub comms_state: i32,
    pub control_mode: i32,
    pub posture: i32,
    pub observed_tick: u64,
    pub confidence: f32,
    pub pos_uncertainty: Option<pb::ImpactZone>,
    pub embarked_in_parent: u64,
}

/// Strategic-tier organization cluster entry from `StateFrame::Cluster`.
#[derive(Debug, Clone, PartialEq)]
pub struct ClusterViewEntry {
    pub org_id: OrgId,
    pub centroid_ecef: EcefPos,
    pub mean_vel_mps: [f32; 3],
    pub dispersion_radius_m: f32,
    pub active_member_count: u32,
    pub avg_health_ratio: f32,
    pub echelon: i32,
    pub observed_tick: u64,
}

/// Merged tactical graphic rings ready for local ENU polygon rendering.
#[derive(Debug, Clone, PartialEq)]
pub struct TacticalGraphicView {
    pub graphic_id: u64,
    pub layer_id: String,
    pub kind: i32,
    pub affiliation: i32,
    pub info_kind: i32,
    pub channel_id: String,
    pub label: String,
    pub outer_rings: Vec<Vec<EcefPos>>,
    pub hole_rings: Vec<Vec<EcefPos>>,
}

/// Human-readable alert / event item surfaced in the 2D HUD event ticker.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AlertEventEntry {
    pub tick: u64,
    pub seq_in_tick: u64,
    pub event_type: String,
    pub summary: String,
    pub related_entity_id: Option<u64>,
    pub is_alert: bool,
}

/// Structured `ControlLeaseAck` outcome stored without baking presentation language strings into state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LeaseStatusNotice {
    pub granted: bool,
    pub entity_id: u64,
    pub slot_id: String,
    pub lease_token: u64,
    pub reject_reason: String,
}

/// Client-side tracking of server-driven independent `ReplayTime` playback (`1.4a.2`, `AC-023`).
#[derive(Debug, Clone, PartialEq)]
pub struct ReplayViewStatus {
    pub in_replay_mode: bool,
    pub replay_tick: u64,
    pub replay_speed: f32,
    pub earliest_available_tick: u64,
    pub latest_available_tick: u64,
    pub last_reject_reason: Option<String>,
}

impl Default for ReplayViewStatus {
    fn default() -> Self {
        Self {
            in_replay_mode: false,
            replay_tick: 0,
            replay_speed: 1.0,
            earliest_available_tick: 0,
            latest_available_tick: 0,
            last_reject_reason: None,
        }
    }
}

/// Leak-filtered tactical milestone indexed for one-click timeline chapter jump (`1.4a.2`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChapterMilestone {
    pub tick: u64,
    pub seq_in_tick: u64,
    pub event_type: String,
    pub related_entity_id: Option<u64>,
}

/// Outcome of an online `ForkSessionReq` (`1.4a.2`, `AC-024`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ForkRoomNotice {
    pub accepted: bool,
    pub session_name: String,
    pub forked_tick: u64,
    pub quic_addr: String,
    pub cert_sha256: String,
    pub state_hash_hex: String,
    pub reject_reason: String,
}

/// Point-in-time read-only world presentation snapshot (separately stored for `live` vs `frozen`).
#[derive(Debug, Clone, PartialEq)]
pub struct SandboxSnapshot {
    pub server_tick: u64,
    pub requested_speed: f32,
    pub actual_speed: f32,
    pub is_paused: bool,
    pub units: BTreeMap<EntityKey, EntityViewEntry>,
    pub clusters: BTreeMap<OrgId, ClusterViewEntry>,
    pub graphics: Vec<TacticalGraphicView>,
    pub events: VecDeque<AlertEventEntry>,
    pub active_leases: BTreeMap<(u64, String), u64>,
    pub last_lease_notice: Option<LeaseStatusNotice>,
}

impl Default for SandboxSnapshot {
    fn default() -> Self {
        Self {
            server_tick: 0,
            requested_speed: 1.0,
            actual_speed: 1.0,
            is_paused: false,
            units: BTreeMap::new(),
            clusters: BTreeMap::new(),
            graphics: Vec::new(),
            events: VecDeque::with_capacity(MAX_EVENT_LOG_ENTRIES),
            active_leases: BTreeMap::new(),
            last_lease_notice: None,
        }
    }
}

/// Complete client-side presentation controller separating `live` network ingestion from
/// server-driven `ReplayTime` (`replay`) and optional locally frozen `PresentationTime`,
/// camera Floating Origin `LocalEnuFrame`, chapter milestones, and bookmarks.
#[derive(Debug, Clone)]
pub struct SandboxViewState {
    pub live: SandboxSnapshot,
    pub replay: SandboxSnapshot,
    pub replay_status: ReplayViewStatus,
    pub chapters: VecDeque<ChapterMilestone>,
    pub last_fork_notice: Option<ForkRoomNotice>,
    frozen_snapshot: Option<SandboxSnapshot>,
    pub active_tier: SyncTier,
    pub camera_anchor_lla: LlaCoord,
    pub camera_enu: LocalEnuFrame,
    pub view_half_extent_m: f64,
    pub enable_coverage_merge: bool,
    pub layer_sensor: bool,
    pub layer_comms: bool,
    pub layer_effectors: bool,
    pub selected_unit: Option<EntityKey>,
    pub bookmark_stack: Vec<ViewBookmark>,
}

impl SandboxViewState {
    pub fn new(initial_anchor_lla: LlaCoord, half_extent_m: f64) -> Self {
        let camera_enu = LocalEnuFrame::from_lla(initial_anchor_lla);
        Self {
            live: SandboxSnapshot::default(),
            replay: SandboxSnapshot::default(),
            replay_status: ReplayViewStatus::default(),
            chapters: VecDeque::with_capacity(MAX_CHAPTER_MILESTONES),
            last_fork_notice: None,
            frozen_snapshot: None,
            active_tier: SyncTier::Tactical,
            camera_anchor_lla: initial_anchor_lla,
            camera_enu,
            view_half_extent_m: half_extent_m.clamp(500.0, 6_000_000.0),
            enable_coverage_merge: true,
            layer_sensor: true,
            layer_comms: true,
            layer_effectors: true,
            selected_unit: None,
            bookmark_stack: Vec::new(),
        }
    }

    /// True if high-speed fast-forward requires explicit fallback to `1x` before stick takeover.
    #[inline]
    pub fn takeover_requires_speed_fallback(&self) -> bool {
        self.live.actual_speed > MAX_DIRECT_TAKEOVER_SPEED && !self.live.is_paused
    }

    /// Re-center camera Floating Origin ENU frame at `anchor_lla` (`f64` precision).
    pub fn set_camera_center_lla(&mut self, anchor_lla: LlaCoord) {
        self.camera_anchor_lla = anchor_lla;
        self.camera_enu = LocalEnuFrame::from_lla(anchor_lla);
    }

    /// Re-center camera Floating Origin ENU frame at an ECEF point.
    pub fn set_camera_center_ecef(&mut self, pos: EcefPos) -> Result<(), our_spatial::SpatialError> {
        self.camera_anchor_lla = ecef_to_lla(pos)?;
        self.camera_enu = LocalEnuFrame::from_ecef(pos)?;
        Ok(())
    }

    /// Project world ECEF position onto local 2D East-North meters relative to camera origin.
    #[inline]
    pub fn ecef_to_local_en(&self, pos: EcefPos) -> [f64; 2] {
        let v = self.camera_enu.ecef_to_enu_f64(pos);
        [v.x, v.y]
    }

    /// Reconstruct global ECEF position from local East-North meters (`z = 0`).
    #[inline]
    pub fn local_en_to_ecef(&self, east_m: f64, north_m: f64) -> EcefPos {
        self.camera_enu
            .enu_f64_to_ecef(DVec3::new(east_m, north_m, 0.0))
    }

    /// Build `SubscriptionUpdate` reflecting the current tier, camera bounding sphere, and layers.
    pub fn current_subscription(&self) -> pb::SubscriptionUpdate {
        let sync_tier = match self.active_tier {
            SyncTier::Strategic => pb::SyncTier::Strategic,
            SyncTier::Operational => pb::SyncTier::Operational,
            SyncTier::Tactical => pb::SyncTier::Tactical,
            SyncTier::Unit => pb::SyncTier::Unit,
        };
        let focus_region = if self.view_half_extent_m >= 3_500_000.0 {
            // Global orbital / strategic views subscribe globally without chord-sphere clipping.
            None
        } else {
            let center_ecef = lla_to_ecef(self.camera_anchor_lla);
            BoundingSphereEcef::try_new(
                SpaceZoneId::GLOBAL,
                center_ecef,
                (self.view_half_extent_m * 1.6).max(5_000.0),
            )
            .ok()
            .map(|s| pb::BoundingSphereEcef {
                center: Some(pb::Vec3F64 {
                    x: s.center().x(),
                    y: s.center().y(),
                    z: s.center().z(),
                }),
                radius_m: s.radius_m(),
                space_zone_id: s.zone().0,
            })
        };

        let mut visible_layer_ids = Vec::new();
        let any_layer = self.layer_sensor || self.layer_comms || self.layer_effectors;
        let enable_merge = self.enable_coverage_merge && any_layer;
        if enable_merge && !(self.layer_sensor && self.layer_comms && self.layer_effectors) {
            if self.layer_sensor {
                visible_layer_ids.push("coverage:sensor".to_owned());
            }
            if self.layer_comms {
                visible_layer_ids.push("coverage:comms".to_owned());
            }
            if self.layer_effectors {
                visible_layer_ids.push("coverage:effector:KINETIC_STRUCTURAL".to_owned());
                visible_layer_ids.push("coverage:effector:EM_JAMMING".to_owned());
            }
        }

        pb::SubscriptionUpdate {
            sync_tier: sync_tier as i32,
            focus_region,
            visible_layer_ids,
            enable_coverage_merge: enable_merge,
            max_bandwidth_kbps: 0,
        }
    }

    /// Freeze local `PresentationTime` snapshot while network keeps updating `self.live` / `self.replay`.
    pub fn freeze_presentation(&mut self) {
        if self.frozen_snapshot.is_none() {
            let active = if self.replay_status.in_replay_mode {
                self.replay.clone()
            } else {
                self.live.clone()
            };
            self.frozen_snapshot = Some(active);
        }
    }

    /// Unfreeze `PresentationTime`, jumping smoothly back to active `ReplayTime` or `live`.
    pub fn unfreeze_presentation(&mut self) {
        self.frozen_snapshot = None;
    }

    #[inline]
    pub fn is_presentation_frozen(&self) -> bool {
        self.frozen_snapshot.is_some()
    }

    #[inline]
    pub fn is_in_replay_mode(&self) -> bool {
        self.replay_status.in_replay_mode
    }

    /// Active snapshot displayed to the renderer (`frozen_snapshot` > `replay` > `live`).
    #[inline]
    pub fn displayed(&self) -> &SandboxSnapshot {
        if let Some(ref frozen) = self.frozen_snapshot {
            frozen
        } else if self.replay_status.in_replay_mode {
            &self.replay
        } else {
            &self.live
        }
    }

    /// Save current view on bookmark stack and fly camera cleanly to `target_ecef` (`L_Tactical`).
    pub fn drill_down_to_ecef(
        &mut self,
        bookmark_name: String,
        target_ecef: EcefPos,
        new_tier: SyncTier,
        new_half_extent_m: f64,
    ) -> Result<(), our_spatial::SpatialError> {
        self.bookmark_stack.push(ViewBookmark {
            name: bookmark_name,
            sync_tier: self.active_tier,
            anchor_lla: self.camera_anchor_lla,
            half_extent_m: self.view_half_extent_m,
        });
        self.active_tier = new_tier;
        self.view_half_extent_m = new_half_extent_m.clamp(500.0, 6_000_000.0);
        self.set_camera_center_ecef(target_ecef)
    }

    /// Restore the most recent camera bookmark (`Return` step of Alert-to-Action loop).
    pub fn pop_bookmark(&mut self) -> Option<ViewBookmark> {
        let bm = self.bookmark_stack.pop()?;
        self.active_tier = bm.sync_tier;
        self.view_half_extent_m = bm.half_extent_m;
        self.set_camera_center_lla(bm.anchor_lla);
        Some(bm)
    }

    /// Seed initial clock metadata from accepted `ServerWelcome`.
    pub fn apply_welcome(&mut self, welcome: &pb::ServerWelcome) {
        self.live.server_tick = welcome.current_tick;
        self.live.requested_speed = welcome.actual_speed.max(1.0);
        self.live.actual_speed = welcome.actual_speed;
        self.live.is_paused = welcome.is_paused;
        self.replay_status.earliest_available_tick =
            self.replay_status.earliest_available_tick.min(welcome.current_tick);
        self.replay_status.latest_available_tick = welcome.current_tick;
    }

    /// Apply any incoming reliable `ServerEnvelope` cleanly onto `self.live` or `self.replay`.
    pub fn apply_server_envelope(&mut self, env: pb::ServerEnvelope) {
        let Some(payload) = env.payload else {
            return;
        };
        match payload {
            pb::server_envelope::Payload::Welcome(w) => self.apply_welcome(&w),
            pb::server_envelope::Payload::TimeScaleSync(sync) => {
                self.live.server_tick = self.live.server_tick.max(sync.server_tick);
                self.live.requested_speed = sync.requested_speed;
                self.live.actual_speed = sync.actual_speed;
                self.live.is_paused = sync.is_paused;
                self.replay_status.latest_available_tick = self
                    .replay_status
                    .latest_available_tick
                    .max(sync.server_tick);
            }
            pb::server_envelope::Payload::ReplayStatus(st) => {
                self.replay_status.earliest_available_tick = st.earliest_available_tick;
                self.replay_status.latest_available_tick = self
                    .replay_status
                    .latest_available_tick
                    .max(st.latest_available_tick);
                if st.accepted {
                    let entered = !self.replay_status.in_replay_mode && st.in_replay_mode;
                    self.replay_status.in_replay_mode = st.in_replay_mode;
                    self.replay_status.replay_tick = st.replay_tick;
                    self.replay_status.replay_speed = st.replay_speed;
                    self.replay_status.last_reject_reason = None;
                    self.replay.server_tick = st.replay_tick;
                    self.replay.requested_speed = st.replay_speed;
                    self.replay.actual_speed = st.replay_speed;
                    self.replay.is_paused = st.replay_speed == 0.0;
                    if entered {
                        // Entering ReplayTime automatically releases active live stick leases on server.
                        self.live.active_leases.clear();
                        self.replay.events.clear();
                    }
                } else {
                    self.replay_status.last_reject_reason = Some(st.reject_reason);
                }
            }
            pb::server_envelope::Payload::ForkAck(ack) => {
                let state_hash_hex: String = ack
                    .state_hash
                    .iter()
                    .map(|b| format!("{b:02x}"))
                    .collect();
                self.last_fork_notice = Some(ForkRoomNotice {
                    accepted: ack.accepted,
                    session_name: ack.session_name,
                    forked_tick: ack.forked_tick,
                    quic_addr: ack.quic_addr,
                    cert_sha256: ack.cert_sha256,
                    state_hash_hex,
                    reject_reason: ack.reject_reason,
                });
            }
            pb::server_envelope::Payload::LeaseAck(ack) => {
                if ack.granted {
                    self.live
                        .active_leases
                        .insert((ack.entity_id, ack.slot_id.clone()), ack.lease_token);
                } else {
                    self.live
                        .active_leases
                        .remove(&(ack.entity_id, ack.slot_id.clone()));
                }
                self.live.last_lease_notice = Some(LeaseStatusNotice {
                    granted: ack.granted,
                    entity_id: ack.entity_id,
                    slot_id: ack.slot_id,
                    lease_token: ack.lease_token,
                    reject_reason: ack.reject_reason,
                });
            }
            pb::server_envelope::Payload::SnapshotBatch(batch) => {
                let mut next_units = BTreeMap::new();
                for e in batch.entities {
                    let Some(tf) = e.est_transform else {
                        continue;
                    };
                    let Some(p) = tf.pos_ecef else {
                        continue;
                    };
                    let Ok(pos_ecef) = EcefPos::try_new(p.x, p.y, p.z) else {
                        continue;
                    };
                    let vel_mps = e
                        .est_vel_ecef
                        .map_or([0.0, 0.0, 0.0], |v| [v.x as f32, v.y as f32, v.z as f32]);
                    let sym = e.symbol.unwrap_or_default();
                    let key = if sym.affiliation == pb::Affiliation::Friendly as i32 {
                        EntityKey {
                            is_track: false,
                            id: e.track_or_entity_id,
                        }
                    } else {
                        EntityKey::from_pb_info_kind(e.info_kind, e.track_or_entity_id)
                    };
                    next_units.insert(
                        key,
                        EntityViewEntry {
                            key,
                            info_kind: e.info_kind,
                            affiliation: sym.affiliation,
                            domain: sym.domain,
                            echelon: sym.echelon,
                            function_code: sym.function_code,
                            pos_ecef,
                            vel_mps,
                            health_ratio: sym.health_ratio,
                            comms_state: sym.comms_state,
                            control_mode: sym.control_mode,
                            posture: e.posture,
                            observed_tick: e.observed_tick,
                            confidence: e.confidence,
                            pos_uncertainty: e.pos_uncertainty,
                            embarked_in_parent: e.embarked_in_parent,
                        },
                    );
                }
                if batch.is_replay_frame {
                    self.replay.server_tick = batch.server_tick;
                    self.replay_status.replay_tick = batch.server_tick;
                    self.replay.units = next_units;
                } else {
                    self.live.server_tick = self.live.server_tick.max(batch.server_tick);
                    self.replay_status.latest_available_tick = self
                        .replay_status
                        .latest_available_tick
                        .max(batch.server_tick);
                    self.live.units = next_units;
                }
            }
            pb::server_envelope::Payload::TacticalGraphics(batch) => {
                let target = if self.replay_status.in_replay_mode {
                    self.replay.server_tick = batch.server_tick;
                    &mut self.replay.graphics
                } else {
                    self.live.server_tick = self.live.server_tick.max(batch.server_tick);
                    self.replay_status.latest_available_tick = self
                        .replay_status
                        .latest_available_tick
                        .max(batch.server_tick);
                    &mut self.live.graphics
                };
                let mut next_graphics = if batch.replace_layer {
                    Vec::with_capacity(batch.graphics.len())
                } else {
                    let mut existing = std::mem::take(target);
                    existing.retain(|g| !batch.removed_graphic_ids.contains(&g.graphic_id));
                    existing
                };
                for g in batch.graphics {
                    let outer_rings = decode_pb_rings(&g.outer_rings);
                    let hole_rings = decode_pb_rings(&g.hole_rings);
                    next_graphics.push(TacticalGraphicView {
                        graphic_id: g.graphic_id,
                        layer_id: g.layer_id,
                        kind: g.kind,
                        affiliation: g.affiliation,
                        info_kind: g.info_kind,
                        channel_id: g.channel_id,
                        label: g.label,
                        outer_rings,
                        hole_rings,
                    });
                }
                *target = next_graphics;
            }
            pb::server_envelope::Payload::FactEvents(batch) => {
                if batch.is_replay_stream {
                    self.replay.server_tick = batch.to_tick;
                    self.replay_status.replay_tick = batch.to_tick;
                    for ev in batch.events {
                        self.ingest_fact_event(ev, true);
                    }
                } else {
                    self.live.server_tick = self.live.server_tick.max(batch.to_tick);
                    self.replay_status.latest_available_tick = self
                        .replay_status
                        .latest_available_tick
                        .max(batch.to_tick);
                    for ev in batch.events {
                        self.ingest_fact_event(ev, false);
                    }
                }
            }
        }
    }

    /// Apply an unreliable high-frequency 56B `StateFrame` datagram cleanly onto `self.live` or `self.replay`.
    pub fn apply_state_frame(&mut self, frame: StateFrame) {
        match frame {
            StateFrame::Unit {
                is_replay_frame,
                tick,
                records,
                ..
            } => {
                let target_snap = if is_replay_frame {
                    if !self.replay_status.in_replay_mode {
                        return;
                    }
                    self.replay.server_tick = tick;
                    self.replay_status.replay_tick = tick;
                    &mut self.replay
                } else {
                    self.live.server_tick = self.live.server_tick.max(tick);
                    self.replay_status.latest_available_tick =
                        self.replay_status.latest_available_tick.max(tick);
                    &mut self.live
                };
                for rec in records {
                    let key = EntityKey::from_wire_info_kind(rec.info_kind, rec.track_or_entity_id);
                    let info_kind_i32 = wire_info_to_pb(rec.info_kind) as i32;
                    let health_ratio = (rec.health_u8 as f32) / 255.0;
                    let comms_state = wire_link_to_pb(rec.link_state) as i32;
                    let control_mode = wire_ctrl_to_pb(rec.control_mode) as i32;

                    if let Some(existing) = target_snap.units.get_mut(&key) {
                        existing.pos_ecef = rec.pos_ecef;
                        existing.vel_mps = rec.vel_ecef_mps;
                        existing.health_ratio = health_ratio;
                        existing.comms_state = comms_state;
                        existing.control_mode = control_mode;
                        existing.observed_tick = tick;
                    } else {
                        target_snap.units.insert(
                            key,
                            EntityViewEntry {
                                key,
                                info_kind: info_kind_i32,
                                affiliation: if key.is_track {
                                    pb::Affiliation::Unknown as i32
                                } else {
                                    pb::Affiliation::Friendly as i32
                                },
                                domain: pb::BattleDimension::DomainUnspecified as i32,
                                echelon: pb::EchelonLevel::EchelonIndividual as i32,
                                function_code: "unit".to_owned(),
                                pos_ecef: rec.pos_ecef,
                                vel_mps: rec.vel_ecef_mps,
                                health_ratio,
                                comms_state,
                                control_mode,
                                posture: pb::PostureState::PostureUnspecified as i32,
                                observed_tick: tick,
                                confidence: 1.0,
                                pos_uncertainty: None,
                                embarked_in_parent: 0,
                            },
                        );
                    }
                }
            }
            StateFrame::Cluster {
                is_replay_frame,
                tick,
                records,
                ..
            } => {
                let target_snap = if is_replay_frame {
                    if !self.replay_status.in_replay_mode {
                        return;
                    }
                    self.replay.server_tick = tick;
                    self.replay_status.replay_tick = tick;
                    &mut self.replay
                } else {
                    self.live.server_tick = self.live.server_tick.max(tick);
                    self.replay_status.latest_available_tick =
                        self.replay_status.latest_available_tick.max(tick);
                    &mut self.live
                };
                let mut next = BTreeMap::new();
                for rec in records {
                    next.insert(
                        rec.org_id,
                        ClusterViewEntry {
                            org_id: rec.org_id,
                            centroid_ecef: rec.centroid_ecef,
                            mean_vel_mps: rec.mean_vel_ecef_mps,
                            dispersion_radius_m: rec.dispersion_radius_m,
                            active_member_count: rec.active_member_count,
                            avg_health_ratio: (rec.avg_health_u8 as f32) / 255.0,
                            echelon: rec.echelon as i32,
                            observed_tick: tick,
                        },
                    );
                }
                target_snap.clusters = next;
            }
        }
    }

    fn ingest_fact_event(&mut self, ev: pb::FactEvent, is_replay_stream: bool) {
        let related_entity_id = extract_related_entity_id(&ev.payload_json);
        let is_alert = matches!(
            ev.event_type.as_str(),
            "comms_link_changed"
                | "control_lease_fallback"
                | "entity_damaged"
                | "track_detected"
                | "ihl_audit_alert"
                | "command_rejected"
                | "command_delivery_failed"
        );
        let is_chapter = matches!(
            ev.event_type.as_str(),
            "director_audit"
                | "entity_damaged"
                | "comms_link_changed"
                | "control_lease_fallback"
                | "ihl_audit_alert"
                | "track_detected"
        );
        if is_chapter
            && !self
                .chapters
                .iter()
                .any(|c| c.tick == ev.tick && c.seq_in_tick == ev.seq_in_tick)
        {
            if self.chapters.len() >= MAX_CHAPTER_MILESTONES {
                self.chapters.pop_front();
            }
            self.chapters.push_back(ChapterMilestone {
                tick: ev.tick,
                seq_in_tick: ev.seq_in_tick,
                event_type: ev.event_type.clone(),
                related_entity_id,
            });
        }

        if !is_replay_stream {
            if ev.event_type == "entity_despawned" {
                if let Some(eid) = related_entity_id {
                    if self.selected_unit.is_some_and(|sel| !sel.is_track && sel.id == eid) {
                        self.selected_unit = None;
                    }
                    self.live
                        .active_leases
                        .retain(|&(lease_eid, _), _| lease_eid != eid);
                }
            }
            if ev.event_type == "control_lease_released"
                || ev.event_type == "control_lease_fallback"
            {
                if let Ok(v) = serde_json::from_slice::<serde_json::Value>(&ev.payload_json) {
                    let inner = v
                        .as_object()
                        .and_then(|m| m.values().next())
                        .and_then(|x| x.as_object());
                    if let Some(obj) = inner {
                        if let (Some(eid), Some(slot)) = (
                            obj.get("entity_id").and_then(|x| x.as_u64()),
                            obj.get("slot_id").and_then(|x| x.as_str()),
                        ) {
                            self.live.active_leases.remove(&(eid, slot.to_owned()));
                        }
                    }
                }
            }
        }

        let target_events = if is_replay_stream {
            &mut self.replay.events
        } else {
            &mut self.live.events
        };
        let summary = format!("[t={}] {}", ev.tick, ev.event_type);
        if ev.event_type == "missing_dem_tile" {
            if let Some(existing) = target_events
                .iter_mut()
                .find(|e| e.event_type == "missing_dem_tile")
            {
                existing.tick = ev.tick;
                existing.seq_in_tick = ev.seq_in_tick;
                existing.summary = summary;
                return;
            }
        }
        if target_events.len() >= MAX_EVENT_LOG_ENTRIES {
            target_events.pop_front();
        }
        target_events.push_back(AlertEventEntry {
            tick: ev.tick,
            seq_in_tick: ev.seq_in_tick,
            event_type: ev.event_type,
            summary,
            related_entity_id,
            is_alert,
        });
    }
}

fn extract_related_entity_id(payload_json: &[u8]) -> Option<u64> {
    let v: serde_json::Value = serde_json::from_slice(payload_json).ok()?;
    let inner = v.as_object()?.values().next()?.as_object()?;
    inner
        .get("entity_id")
        .or_else(|| inner.get("target_entity_id"))
        .or_else(|| inner.get("source_entity_id"))
        .and_then(|x| x.as_u64())
}

fn decode_pb_rings(rings: &[pb::PolygonRingEcef]) -> Vec<Vec<EcefPos>> {
    rings
        .iter()
        .filter_map(|ring| {
            let pts: Vec<EcefPos> = ring
                .points_ecef
                .iter()
                .filter_map(|p| EcefPos::try_new(p.x, p.y, p.z).ok())
                .collect();
            if pts.len() >= 3 {
                Some(pts)
            } else {
                None
            }
        })
        .collect()
}

const fn wire_info_to_pb(k: WireInfoKind) -> pb::InfoKind {
    match k {
        WireInfoKind::Unspecified => pb::InfoKind::Unspecified,
        WireInfoKind::Actual => pb::InfoKind::Actual,
        WireInfoKind::Observed => pb::InfoKind::Observed,
        WireInfoKind::Reported => pb::InfoKind::Reported,
        WireInfoKind::Estimated => pb::InfoKind::Estimated,
        WireInfoKind::Historical => pb::InfoKind::Historical,
        WireInfoKind::Annotation => pb::InfoKind::Annotation,
    }
}

const fn wire_link_to_pb(s: WireLinkState) -> pb::LinkState {
    match s {
        WireLinkState::Unspecified => pb::LinkState::Unspecified,
        WireLinkState::Connected => pb::LinkState::Connected,
        WireLinkState::Degraded => pb::LinkState::Degraded,
        WireLinkState::Lost => pb::LinkState::Lost,
    }
}

const fn wire_ctrl_to_pb(c: WireControlMode) -> pb::ActiveControlMode {
    match c {
        WireControlMode::Unspecified => pb::ActiveControlMode::ControlModeUnspecified,
        WireControlMode::ScriptedBot => pb::ActiveControlMode::ControlModeScriptedBot,
        WireControlMode::OnboardAI => pb::ActiveControlMode::ControlModeOnboardAi,
        WireControlMode::SimulatedOperatorAI => pb::ActiveControlMode::ControlModeSimulatedOperatorAi,
        WireControlMode::HumanRemote => pb::ActiveControlMode::ControlModeHumanRemote,
    }
}
