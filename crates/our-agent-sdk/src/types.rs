//! Strongly-typed dual-role configuration, merged dual-channel `ObservationSnapshot`,
//! and WGS84 ellipsoid tangent-plane intercept guidance helpers (`ROADMAP.md §1.4b.1`).

use std::collections::{BTreeMap, VecDeque};
use std::net::SocketAddr;
use std::path::PathBuf;
use std::time::Duration;

use glam::{DVec3, Quat, Vec3};

use our_schema::{EmconLevel, FactionId, PostureState};
use our_session_net::state_frame::{StateFrame, WireInfoKind};
use our_session_net::wire::{fact_event_from_pb, pb, transform_from_pb, PermissionMask};
use our_sim_kernel::{
    ActiveControlMode, ControlFallbackReason, EffectAimTarget, FactEvent, FactPayload, ImpactZone,
    InfoKind, LinkState, SyncTier,
};
use our_spatial::{
    ellipsoid_normal_ecef, BoundingSphereEcef, EcefPos, EntityId, SpaceZoneId, TransformEcef,
};

use crate::AgentSdkError;

/// Default policy-loop standby heartbeat interval (`400 ms` < `2,000 ms` default server lease timeout).
pub const DEFAULT_HEARTBEAT_INTERVAL: Duration = Duration::from_millis(400);

const MAX_RECENT_AGENT_EVENTS: usize = 128;

/// Physical & informational domain role of an external policy agent (`REQUIREMENTS.md §5.1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AgentRole {
    /// Front-line onboard edge compute: sees ONLY bound unit + local sensor detections;
    /// zero C2 radio delay, immune to `LinkState::Lost`, hot-standby under remote takeover,
    /// degrades to `ScriptedBot` on timeout/crash.
    OnboardAi,
    /// Rear-C2 simulated operator: sees faction-shared `TrackTable` + C2 friendly reports;
    /// subject to C2 downlink propagation delay and `LinkState::Lost -> OnboardAI` fallback.
    SimulatedOperatorAi,
}

impl AgentRole {
    #[inline]
    pub const fn to_wire_pb(self) -> pb::ActiveControlMode {
        match self {
            Self::OnboardAi => pb::ActiveControlMode::ControlModeOnboardAi,
            Self::SimulatedOperatorAi => pb::ActiveControlMode::ControlModeSimulatedOperatorAi,
        }
    }
}

/// TLS server authentication mode for `AgentSession::connect`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AgentTlsVerification {
    /// Pin the server's ephemeral self-signed certificate SHA-256 hex digest (`--local-mode` / `Fork`).
    PinnedSha256(String),
    /// Verify against a PEM CA / server certificate file (`server.toml` dedicated room).
    CaPemPath(PathBuf),
}

/// Connection, authentication, role, and initial subscription parameters for [`crate::AgentSession`].
#[derive(Debug, Clone)]
pub struct AgentConnectConfig {
    pub server_addr: SocketAddr,
    pub server_name: String,
    pub tls: AgentTlsVerification,
    pub client_id: String,
    pub auth_token: String,
    pub role: AgentRole,
    pub sync_tier: SyncTier,
    pub focus_region: Option<BoundingSphereEcef>,
    pub heartbeat_interval: Duration,
}

impl AgentConnectConfig {
    /// Construct a pinned-certificate agent config (typical for local hosts, benchmarks, and forked rooms).
    pub fn pinned(
        server_addr: SocketAddr,
        cert_sha256_hex: impl Into<String>,
        client_id: impl Into<String>,
        auth_token: impl Into<String>,
        role: AgentRole,
    ) -> Self {
        Self {
            server_addr,
            server_name: "localhost".to_owned(),
            tls: AgentTlsVerification::PinnedSha256(cert_sha256_hex.into()),
            client_id: client_id.into(),
            auth_token: auth_token.into(),
            role,
            sync_tier: SyncTier::Unit,
            focus_region: None,
            heartbeat_interval: DEFAULT_HEARTBEAT_INTERVAL,
        }
    }

    pub fn validate(&self) -> Result<(), AgentSdkError> {
        if self.client_id.trim().is_empty() {
            return Err(AgentSdkError::InvalidConfig {
                field: "client_id",
                reason: "client_id must be non-empty".to_owned(),
            });
        }
        if self.server_name.trim().is_empty() {
            return Err(AgentSdkError::InvalidConfig {
                field: "server_name",
                reason: "server_name must be non-empty".to_owned(),
            });
        }
        if self.heartbeat_interval.is_zero() {
            return Err(AgentSdkError::InvalidConfig {
                field: "heartbeat_interval",
                reason: "heartbeat_interval must be > 0".to_owned(),
            });
        }
        Ok(())
    }
}

/// Granted slot lease handle returned by [`crate::AgentSession::acquire_slot`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SlotBinding {
    pub entity_id: EntityId,
    pub slot_id: String,
    pub lease_token: u64,
    pub role: AgentRole,
}

/// Tracked status of a slot lease acquired by this agent session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlotLeaseStatus {
    Active {
        lease_token: u64,
        active_mode: ActiveControlMode,
    },
    Revoked {
        revoked_token: u64,
        reason: Option<ControlFallbackReason>,
        fallback_mode: ActiveControlMode,
    },
}

/// Continuous flight/helm actuation + optional tactical posture transition for a bound `ControlSlot`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlotControlAction {
    pub desired_throttle: f32,
    pub desired_yaw_rate: f32,
    pub desired_pitch_or_climb: f32,
    pub gimbal_yaw: f32,
    pub gimbal_pitch: f32,
    pub requested_posture: Option<PostureState>,
}

impl SlotControlAction {
    #[inline]
    pub const fn flight(throttle: f32, yaw_rate: f32, pitch_or_climb: f32) -> Self {
        Self {
            desired_throttle: throttle,
            desired_yaw_rate: yaw_rate,
            desired_pitch_or_climb: pitch_or_climb,
            gimbal_yaw: 0.0,
            gimbal_pitch: 0.0,
            requested_posture: None,
        }
    }

    #[inline]
    pub const fn with_posture(mut self, posture: PostureState) -> Self {
        self.requested_posture = Some(posture);
        self
    }
}

/// Per-step decision returned by an async policy closure inside [`crate::AgentSession::run_slot_policy`].
#[derive(Debug, Clone, PartialEq)]
pub enum PolicyDecision {
    /// Submit kinematic control intent (automatically degrades to hot-standby heartbeat if a
    /// higher-priority remote operator currently holds `active_lease` over an `OnboardAi` agent).
    Actuate(SlotControlAction),
    /// Keep the slot binding alive via policy-coupled `LeaseHeartbeat` without altering stick inputs.
    HoldStandby,
    /// Trigger an effector slot (`PointEcef` for `OnboardAi`, `TrackId` or `PointEcef` for `SimulatedOperatorAi`).
    TriggerEffector {
        effector_slot_id: String,
        aim: EffectAimTarget,
    },
    /// Switch entity EMCON level (`Alpha..=Delta`).
    SetEmcon(EmconLevel),
    /// Voluntarily release the slot lease and exit `run_slot_policy` cleanly.
    ReleaseAndExit,
}

/// Own-faction platform state perceived by this agent (strictly isolated from `track_contacts` per `Lesson 15`).
#[derive(Debug, Clone, PartialEq)]
pub struct PerceivedOwnUnit {
    pub entity_id: EntityId,
    pub info_kind: InfoKind,
    pub observed_tick: u64,
    pub transform: TransformEcef,
    pub vel_ecef: [f64; 3],
    pub health_ratio: f32,
    pub link_state: Option<LinkState>,
    pub control_mode: Option<ActiveControlMode>,
    pub posture: Option<PostureState>,
    pub embarked_in_parent: Option<EntityId>,
    pub pos_uncertainty: Option<ImpactZone>,
}

/// Non-friendly sensor/track contact perceived by this agent (`truth_entity_id` physically absent, `AC-027`).
#[derive(Debug, Clone, PartialEq)]
pub struct PerceivedTrackContact {
    pub track_id: u64,
    pub info_kind: InfoKind,
    pub observed_tick: u64,
    pub confidence: f32,
    pub transform: TransformEcef,
    pub vel_ecef: [f64; 3],
    pub pos_uncertainty: Option<ImpactZone>,
    pub function_code: String,
}

/// Consistent, leak-safe world observation snapshot merging `BiStream` Protobuf batches and `Datagram` 56B `StateFrame`s.
#[derive(Debug, Clone)]
pub struct ObservationSnapshot {
    pub session_id: u64,
    pub faction_id: FactionId,
    pub permissions: PermissionMask,
    pub fixed_dt_ms: u64,
    pub server_tick: u64,
    pub actual_speed: f32,
    pub is_paused: bool,
    pub own_units: BTreeMap<EntityId, PerceivedOwnUnit>,
    pub track_contacts: BTreeMap<u64, PerceivedTrackContact>,
    pub leases: BTreeMap<(EntityId, String), SlotLeaseStatus>,
    pub recent_events: VecDeque<FactEvent>,
}

impl ObservationSnapshot {
    pub(crate) fn from_welcome(welcome: &pb::ServerWelcome) -> Self {
        let permissions =
            PermissionMask::try_from_bits(welcome.permission_mask).unwrap_or(PermissionMask::NONE);
        Self {
            session_id: welcome.assigned_session_id,
            faction_id: FactionId::new(welcome.faction_id),
            permissions,
            fixed_dt_ms: welcome.fixed_dt_ms,
            server_tick: welcome.current_tick,
            actual_speed: welcome.actual_speed,
            is_paused: welcome.is_paused,
            own_units: BTreeMap::new(),
            track_contacts: BTreeMap::new(),
            leases: BTreeMap::new(),
            recent_events: VecDeque::with_capacity(MAX_RECENT_AGENT_EVENTS),
        }
    }

    #[inline]
    pub fn own_unit(&self, entity_id: EntityId) -> Option<&PerceivedOwnUnit> {
        self.own_units.get(&entity_id)
    }

    /// Find the closest currently perceived non-friendly track contact in the same `SpaceZoneId`.
    pub fn nearest_track_to(&self, zone: SpaceZoneId, origin: EcefPos) -> Option<&PerceivedTrackContact> {
        self.track_contacts
            .values()
            .filter(|t| t.transform.space_zone() == zone)
            .min_by(|a, b| {
                let da = origin.distance_sq_m2(a.transform.pos_ecef());
                let db = origin.distance_sq_m2(b.transform.pos_ecef());
                da.total_cmp(&db)
            })
    }

    pub(crate) fn apply_snapshot_batch(&mut self, batch: pb::ObservedSnapshotBatch) {
        if batch.is_replay_frame || batch.server_tick < self.server_tick {
            return;
        }
        self.server_tick = batch.server_tick;
        let mut next_own = BTreeMap::new();
        let mut next_tracks = BTreeMap::new();

        for raw in batch.entities {
            let Some(tf_pb) = raw.est_transform.as_ref() else {
                continue;
            };
            let Ok(tf) = transform_from_pb(tf_pb) else {
                continue;
            };
            let vel = raw
                .est_vel_ecef
                .map_or([0.0, 0.0, 0.0], |v| [v.x, v.y, v.z]);
            let unc = raw.pos_uncertainty.and_then(|u| {
                let c = u.center_ecef?;
                let pos = EcefPos::try_new(c.x, c.y, c.z).ok()?;
                Some(ImpactZone::new_canonical(
                    pos,
                    u.semi_major_m,
                    u.semi_minor_m,
                    u.orientation_rad,
                ))
            });
            let info_kind = decode_pb_info_kind(raw.info_kind);
            // Friendly affiliation is ALWAYS an own-faction unit (including `Estimated` and
            // `Historical` frozen C2 reports after extended radio silence, `1.4a.0b`).
            let is_own = raw
                .symbol
                .as_ref()
                .is_some_and(|s| s.affiliation == pb::Affiliation::Friendly as i32);

            if is_own {
                let health_ratio = raw.symbol.as_ref().map_or(1.0, |s| s.health_ratio);
                let link_state = raw
                    .symbol
                    .as_ref()
                    .and_then(|s| decode_pb_link_state(s.comms_state));
                let control_mode = raw
                    .symbol
                    .as_ref()
                    .and_then(|s| decode_pb_control_mode(s.control_mode));
                let posture = decode_pb_posture(raw.posture);
                let embarked = (raw.embarked_in_parent != 0).then_some(raw.embarked_in_parent);
                next_own.insert(
                    raw.track_or_entity_id,
                    PerceivedOwnUnit {
                        entity_id: raw.track_or_entity_id,
                        info_kind,
                        observed_tick: raw.observed_tick,
                        transform: tf,
                        vel_ecef: vel,
                        health_ratio,
                        link_state,
                        control_mode,
                        posture,
                        embarked_in_parent: embarked,
                        pos_uncertainty: unc,
                    },
                );
            } else {
                let fn_code = raw
                    .symbol
                    .as_ref()
                    .map(|s| s.function_code.clone())
                    .unwrap_or_else(|| "unknown".to_owned());
                next_tracks.insert(
                    raw.track_or_entity_id,
                    PerceivedTrackContact {
                        track_id: raw.track_or_entity_id,
                        info_kind,
                        observed_tick: raw.observed_tick,
                        confidence: raw.confidence,
                        transform: tf,
                        vel_ecef: vel,
                        pos_uncertainty: unc,
                        function_code: fn_code,
                    },
                );
            }
        }

        self.own_units = next_own;
        self.track_contacts = next_tracks;
    }

    pub(crate) fn apply_state_frame(&mut self, frame: StateFrame) {
        let StateFrame::Unit {
            is_replay_frame,
            tick,
            records,
            ..
        } = frame
        else {
            return;
        };
        if is_replay_frame || tick < self.server_tick {
            return;
        }
        self.server_tick = tick;

        for rec in records {
            let Ok(ori) = rec.unpack_ori_quat() else {
                continue;
            };
            let Ok(tf) = TransformEcef::try_new(
                SpaceZoneId(rec.space_zone_u8 as u32),
                rec.pos_ecef,
                ori,
            ) else {
                continue;
            };
            let vel = [
                rec.vel_ecef_mps[0] as f64,
                rec.vel_ecef_mps[1] as f64,
                rec.vel_ecef_mps[2] as f64,
            ];
            let info_kind = rec.info_kind.to_kernel().unwrap_or(InfoKind::Observed);

            if matches!(rec.info_kind, WireInfoKind::Actual | WireInfoKind::Reported) {
                let link_state = rec.link_state.to_kernel();
                let control_mode = rec.control_mode.to_kernel();
                let health_ratio = (rec.health_u8 as f32 / 255.0).clamp(0.0, 1.0);
                self.own_units
                    .entry(rec.track_or_entity_id)
                    .and_modify(|u| {
                        u.info_kind = info_kind;
                        u.observed_tick = tick;
                        u.transform = tf;
                        u.vel_ecef = vel;
                        u.health_ratio = health_ratio;
                        u.link_state = link_state;
                        u.control_mode = control_mode;
                        u.pos_uncertainty = None;
                    })
                    .or_insert(PerceivedOwnUnit {
                        entity_id: rec.track_or_entity_id,
                        info_kind,
                        observed_tick: tick,
                        transform: tf,
                        vel_ecef: vel,
                        health_ratio,
                        link_state,
                        control_mode,
                        posture: None,
                        embarked_in_parent: None,
                        pos_uncertainty: None,
                    });
            } else {
                self.track_contacts
                    .entry(rec.track_or_entity_id)
                    .and_modify(|t| {
                        t.info_kind = info_kind;
                        t.observed_tick = tick;
                        t.transform = tf;
                        t.vel_ecef = vel;
                    })
                    .or_insert(PerceivedTrackContact {
                        track_id: rec.track_or_entity_id,
                        info_kind,
                        observed_tick: tick,
                        confidence: 0.75,
                        transform: tf,
                        vel_ecef: vel,
                        pos_uncertainty: None,
                        function_code: "unknown".to_owned(),
                    });
            }
        }
    }

    pub(crate) fn apply_fact_events(&mut self, batch: pb::FactEventBatch) {
        if batch.is_replay_stream {
            return;
        }
        self.server_tick = self.server_tick.max(batch.to_tick);

        for raw in &batch.events {
            let Ok(ev) = fact_event_from_pb(raw) else {
                continue;
            };
            match &ev.payload {
                FactPayload::ControlLeaseAcquired {
                    entity_id,
                    slot_id,
                    holder_session_id,
                    active_mode,
                    lease_token,
                    ..
                } => {
                    let key = (*entity_id, slot_id.as_str().to_owned());
                    if *holder_session_id == self.session_id {
                        self.leases.insert(
                            key,
                            SlotLeaseStatus::Active {
                                lease_token: *lease_token,
                                active_mode: *active_mode,
                            },
                        );
                    } else if let Some(SlotLeaseStatus::Active {
                        lease_token: my_tok,
                        ..
                    }) = self.leases.get(&key).copied()
                    {
                        // A higher-priority remote operator acquired `active_lease` while our
                        // `OnboardAi` lease remains active in hot-standby.
                        self.leases.insert(
                            key,
                            SlotLeaseStatus::Active {
                                lease_token: my_tok,
                                active_mode: *active_mode,
                            },
                        );
                    }
                }
                FactPayload::ControlLeaseFallback {
                    entity_id,
                    slot_id,
                    revoked_token,
                    reason,
                    fallback_mode,
                } => {
                    let key = (*entity_id, slot_id.as_str().to_owned());
                    if let Some(SlotLeaseStatus::Active { lease_token, .. }) =
                        self.leases.get(&key).copied()
                    {
                        if lease_token == *revoked_token {
                            self.leases.insert(
                                key,
                                SlotLeaseStatus::Revoked {
                                    revoked_token: *revoked_token,
                                    reason: Some(*reason),
                                    fallback_mode: *fallback_mode,
                                },
                            );
                        } else {
                            // Remote operator's lease fell back (e.g. `CommsLost -> OnboardAI`),
                            // activating our hot-standby `OnboardAi` lease!
                            self.leases.insert(
                                key,
                                SlotLeaseStatus::Active {
                                    lease_token,
                                    active_mode: *fallback_mode,
                                },
                            );
                        }
                    }
                }
                FactPayload::ControlLeaseReleased {
                    entity_id,
                    slot_id,
                    released_token,
                    new_mode,
                    ..
                } => {
                    let key = (*entity_id, slot_id.as_str().to_owned());
                    if let Some(SlotLeaseStatus::Active { lease_token, .. }) =
                        self.leases.get(&key).copied()
                    {
                        if lease_token == *released_token {
                            self.leases.insert(
                                key,
                                SlotLeaseStatus::Revoked {
                                    revoked_token: *released_token,
                                    reason: None,
                                    fallback_mode: *new_mode,
                                },
                            );
                        } else {
                            self.leases.insert(
                                key,
                                SlotLeaseStatus::Active {
                                    lease_token,
                                    active_mode: *new_mode,
                                },
                            );
                        }
                    }
                }
                FactPayload::EntityDespawned { entity_id, .. } => {
                    self.own_units.remove(entity_id);
                }
                FactPayload::TrackDropped { track_id, .. } => {
                    self.track_contacts.remove(track_id);
                }
                _ => {}
            }

            // In-place deduplication for sustained MissingDemTile warnings (`Lesson 18`).
            if let FactPayload::MissingDemTile { tile } = &ev.payload {
                if let Some(existing) = self.recent_events.iter_mut().find(
                    |prev| matches!(&prev.payload, FactPayload::MissingDemTile { tile: t } if t == tile),
                ) {
                    *existing = ev;
                    continue;
                }
            }
            if self.recent_events.len() >= MAX_RECENT_AGENT_EVENTS {
                self.recent_events.pop_front();
            }
            self.recent_events.push_back(ev);
        }
    }
}

/// Compute proportional 3D WGS84 ellipsoid tangent-plane flight/helm stick inputs toward `goal_ecef`
/// (`Lesson 17`: decomposes horizontal bearing and vertical climb along the true ellipsoid normal,
/// NEVER treating ECEF `+Z` as local altitude!).
pub fn compute_intercept_stick(
    current_tf: TransformEcef,
    goal_ecef: EcefPos,
    desired_throttle: f32,
    max_yaw_rate_rps: f32,
) -> Result<SlotControlAction, AgentSdkError> {
    let pos = current_tf.pos_ecef();
    let delta = goal_ecef.as_dvec3() - pos.as_dvec3();
    let dist = delta.length();
    if dist <= 1.0 {
        return Ok(SlotControlAction::flight(0.0, 0.0, 0.0));
    }

    let up = ellipsoid_normal_ecef(pos)?;
    let ori: Quat = current_tf.ori_quat();
    let fwd3 = ori * Vec3::X;
    let fwd = DVec3::new(fwd3.x as f64, fwd3.y as f64, fwd3.z as f64);
    let fwd_proj = fwd - up * fwd.dot(up);
    let fwd_len = fwd_proj.length();
    let fwd_h = if fwd_len > 1e-9 {
        fwd_proj / fwd_len
    } else {
        let ref_axis = if up.y.abs() < 0.9 { DVec3::Y } else { DVec3::X };
        ref_axis.cross(up).normalize()
    };
    let left_h = up.cross(fwd_h);

    let horiz_delta = delta - up * delta.dot(up);
    let horiz_len = horiz_delta.length();
    let max_yaw = (max_yaw_rate_rps.abs() as f64).max(0.05);
    let yaw_cmd = if horiz_len > 1e-3 {
        let dir = horiz_delta / horiz_len;
        let left_err = left_h.dot(dir);
        let fwd_cos = fwd_h.dot(dir);
        if fwd_cos < 0.0 {
            if left_err >= 0.0 {
                max_yaw
            } else {
                -max_yaw
            }
        } else {
            (2.0 * left_err * max_yaw).clamp(-max_yaw, max_yaw)
        }
    } else {
        0.0
    };

    let desired_pitch_sin = (delta.dot(up) / dist).clamp(-0.35, 0.35);
    let pitch_cmd = ((desired_pitch_sin - fwd.dot(up)) * 2.5).clamp(-1.0, 1.0);

    Ok(SlotControlAction::flight(
        desired_throttle.clamp(-1.0, 1.0),
        yaw_cmd as f32,
        pitch_cmd as f32,
    ))
}

#[inline]
fn decode_pb_info_kind(raw: i32) -> InfoKind {
    match pb::InfoKind::try_from(raw) {
        Ok(pb::InfoKind::Actual) => InfoKind::Actual,
        Ok(pb::InfoKind::Observed) => InfoKind::Observed,
        Ok(pb::InfoKind::Reported) => InfoKind::Reported,
        Ok(pb::InfoKind::Estimated) => InfoKind::Estimated,
        Ok(pb::InfoKind::Historical) => InfoKind::Historical,
        Ok(pb::InfoKind::Annotation) => InfoKind::Annotation,
        _ => InfoKind::Observed,
    }
}

#[inline]
fn decode_pb_link_state(raw: i32) -> Option<LinkState> {
    match pb::LinkState::try_from(raw) {
        Ok(pb::LinkState::Connected) => Some(LinkState::Connected),
        Ok(pb::LinkState::Degraded) => Some(LinkState::Degraded),
        Ok(pb::LinkState::Lost) => Some(LinkState::Lost),
        _ => None,
    }
}

#[inline]
fn decode_pb_control_mode(raw: i32) -> Option<ActiveControlMode> {
    match pb::ActiveControlMode::try_from(raw) {
        Ok(pb::ActiveControlMode::ControlModeScriptedBot) => Some(ActiveControlMode::ScriptedBot),
        Ok(pb::ActiveControlMode::ControlModeOnboardAi) => Some(ActiveControlMode::OnboardAI),
        Ok(pb::ActiveControlMode::ControlModeSimulatedOperatorAi) => {
            Some(ActiveControlMode::SimulatedOperatorAI)
        }
        Ok(pb::ActiveControlMode::ControlModeHumanRemote) => Some(ActiveControlMode::HumanRemote),
        _ => None,
    }
}

#[inline]
fn decode_pb_posture(raw: i32) -> Option<PostureState> {
    match pb::PostureState::try_from(raw) {
        Ok(pb::PostureState::PostureTransit) => Some(PostureState::Transit),
        Ok(pb::PostureState::PostureCombat) => Some(PostureState::Combat),
        Ok(pb::PostureState::PostureStealth) => Some(PostureState::Stealth),
        Ok(pb::PostureState::PostureDeploying) => Some(PostureState::Deploying),
        _ => None,
    }
}
