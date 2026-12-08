//! Orthogonal Layer 0 runtime ECS components mounted selectively per `EntityTemplate::ComponentBundle`
//! (`DOMAIN_AND_DATA_MODEL.md §3.1–§3.3`, `ARCHITECTURE.md §3.1`, `INFO_WAR_AND_COMMS.md §3`).
//!
//! No God Struct: a static ground radar mounts `IdentityComponent + TransformComponent +
//! CommsRuntimeComponent + SensorMountSet` without `KinematicsStateComponent`; a civilian facility
//! mounts `IdentityComponent + TransformComponent + IntegrityComponent` with zero effectors; pure
//! non-spatial cyber nodes mount only `IdentityComponent (+ CommsRuntimeComponent / PropertyBag)`.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use our_schema::{
    CommsSpec, ContentHash, EffectorSpec, EmconLevel, FactionId, Identifier, PostureState,
    ProtectedStatus, ProvenanceKind, RoEPolicy, SensorSpec, SignaturesSpec, SubsystemMask,
};
use our_spatial::{
    canonicalize_f32, EcefPos, EntityId, KinematicsComponent, MotionIntent, TransformEcef,
};

/// Mandatory identity component on every `hecs` entity (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct IdentityComponent {
    pub entity_id: EntityId,
    pub template_hash: ContentHash,
    pub faction_id: FactionId,
    pub protected_tag: ProtectedStatus,
    pub provenance: ProvenanceKind,
    pub roe: RoEPolicy,
}

/// Spatial presence component wrapping validated `TransformEcef` (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TransformComponent {
    pub transform: TransformEcef,
    pub bounding_radius_m: f32,
}

/// Second-order ECEF kinematics & active motion intent (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct KinematicsStateComponent {
    pub kinematics: KinematicsComponent,
    pub intent: MotionIntent,
}

/// Five-axis structural & subsystem damage state (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct IntegrityComponent {
    pub overall_ratio: f32,
    pub max_structural_hp: f32,
    pub subsystem_flags: SubsystemMask,
}

/// Tactical operational posture & suppression state (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PostureComponent {
    pub posture: PostureState,
    pub deploy_remaining_ticks: u32,
    pub suppression_ratio: f32,
}

/// Runtime state of a single named `ResourcePool` (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ResourcePoolState {
    pub current: f32,
    pub max: f32,
    pub regen_per_sec: f32,
}

impl ResourcePoolState {
    /// Deterministically advance resource regeneration for `dt_sec`, clamped to `[0.0, max]`
    /// and IEEE-754 `-0.0`-canonicalized (`Stage 4`).
    #[inline]
    pub fn step_regen(&mut self, dt_sec: f64) {
        if self.regen_per_sec > 0.0 && self.current < self.max {
            let next = (self.current + self.regen_per_sec * (dt_sec as f32)).clamp(0.0, self.max);
            self.current = canonicalize_f32(next);
        }
    }
}

/// Sorted deterministic map of resource pools (`BTreeMap` — never `HashMap`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct ResourcePoolSet {
    pub pools: BTreeMap<Identifier, ResourcePoolState>,
}

/// Runtime multi-spectral observability baseline cloned from `SignaturesSpec`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SignaturesComponent {
    pub spec: SignaturesSpec,
}

/// Physical communications link state (`INFO_WAR_AND_COMMS.md §3` & `proto::LinkState`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub enum LinkState {
    #[default]
    Connected,
    Degraded,
    Lost,
}

/// Four-tier C2 control mode (`DOMAIN_AND_DATA_MODEL.md §3.3` & `proto::ActiveControlMode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub enum ActiveControlMode {
    #[default]
    ScriptedBot,
    OnboardAI,
    SimulatedOperatorAI,
    HumanRemote,
}

/// Runtime communications & PNT/EMCON state (`INFO_WAR_AND_COMMS.md §3`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CommsRuntimeComponent {
    pub spec: CommsSpec,
    /// Active Tactical Data Link (TDL) logical network memberships (`INFO_WAR_AND_COMMS.md §1, §4.2`).
    pub active_tdl_nets: BTreeSet<Identifier>,
    /// True if this instance is wired directly into Faction rear C2 backhaul (e.g. GCS / Command Post).
    pub is_c2_anchor: bool,
    pub emcon_level: EmconLevel,
    /// External `EM_JAMMING` suppression ratio in `[0.0, 1.0]` (`0.0` = clean spectrum, `>= 0.95` = severed).
    pub jamming_ratio: f32,
    /// Dynamic `Stage 6` `EM_JAMMING` intensity in `[0.0, 1.0]` (recomputed/decayed independently of manual `jamming_ratio`).
    pub ew_jamming_ratio: f32,
    /// Remaining ticks for transient `ew_jamming_ratio` before decaying back to `0.0`.
    pub ew_jamming_ticks_remaining: u32,
    pub link_state: LinkState,
    /// Consecutive ticks spent in `LinkState::Lost` (feeds Layer 1a `CommsLostTicksExceed`).
    pub comms_lost_ticks: u32,
    pub active_relay_hops: u8,
    pub rtt_ms: u32,
    pub effective_bandwidth_bps: u64,
    /// True if physical one-way C2 downlink / guard-channel broadcast reaches this receiver
    /// (`ALPHA` wake-up or `BRAVO` silent RX), independent of whether uplink (`link_state`) is open.
    pub downlink_rx_available: bool,
    /// Physical one-way propagation + jamming ARQ latency (`ms`) on the best C2 downlink path.
    pub downlink_one_way_ms: u32,
    pub gnss_locked: bool,
    /// Runtime toggle for optical/TERCOM terrain matching (`true` only if `spec.has_visual_terrain_matching()`).
    pub visual_matching_active: bool,
    /// Cumulative INS position estimate error `perceived_ecef - actual_ecef` in meters (`[dx, dy, dz]`).
    pub gnss_drift_offset_ecef: [f64; 3],
}

impl CommsRuntimeComponent {
    pub fn from_spec(spec: CommsSpec, is_c2_anchor: bool) -> Self {
        let emcon_level = spec.default_emcon();
        let active_tdl_nets = spec.default_tdl_nets().clone();
        let visual_matching_active = spec.has_visual_terrain_matching();
        let can_tx = matches!(emcon_level, EmconLevel::Charlie | EmconLevel::Delta);
        let raw_bw: u64 = spec.bearers().iter().map(|b| b.max_bandwidth_bps()).sum();
        let (link_state, effective_bandwidth_bps) = if spec.bearers().is_empty() || !can_tx {
            (LinkState::Lost, 0)
        } else if emcon_level == EmconLevel::Charlie {
            (LinkState::Degraded, (raw_bw * 15 / 100).max(1))
        } else {
            (LinkState::Connected, raw_bw)
        };
        let downlink_rx_available = is_c2_anchor || !spec.bearers().is_empty();
        Self {
            spec,
            active_tdl_nets,
            is_c2_anchor,
            emcon_level,
            jamming_ratio: 0.0,
            ew_jamming_ratio: 0.0,
            ew_jamming_ticks_remaining: 0,
            link_state,
            comms_lost_ticks: 0,
            active_relay_hops: 0,
            rtt_ms: 0,
            effective_bandwidth_bps,
            downlink_rx_available,
            downlink_one_way_ms: 0,
            gnss_locked: true,
            visual_matching_active,
            gnss_drift_offset_ecef: [0.0, 0.0, 0.0],
        }
    }

    /// Combined electromagnetic jamming ratio across manual injections and Stage 6 EW volumes.
    #[inline]
    pub fn effective_jamming_ratio(&self) -> f32 {
        self.jamming_ratio.max(self.ew_jamming_ratio)
    }

    /// Scalar Euclidean INS drift error magnitude `||gnss_drift_offset_ecef||` in meters
    /// (`DOMAIN_AND_DATA_MODEL.md §3.3`: `gnss_drift_error_m`).
    #[inline]
    pub fn gnss_drift_error_m(&self) -> f32 {
        let [dx, dy, dz] = self.gnss_drift_offset_ecef;
        canonicalize_f32((dx * dx + dy * dy + dz * dz).sqrt() as f32)
    }
}

/// Mounted multi-modal sensor array (`DOMAIN_AND_DATA_MODEL.md §3.1` `SensorMount`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct SensorMountSet {
    pub sensors: Vec<SensorSpec>,
}

/// Runtime state of one effector slot (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EffectorSlotRuntime {
    pub spec: EffectorSpec,
    pub cooldown_remaining_ticks: u32,
}

/// Mounted effector slots (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct EffectorSlotSet {
    pub slots: Vec<EffectorSlotRuntime>,
}

/// Active remote control lease bound to a `ControlSlot` (`DOMAIN_AND_DATA_MODEL.md §3.3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ControlLease {
    pub lease_token: u64,
    pub holder_session_id: u64,
    pub acquired_tick: u64,
    pub last_heartbeat_tick: u64,
}

/// Runtime state of a single named `ControlSlot` (`DOMAIN_AND_DATA_MODEL.md §3.3`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ControlSlotRuntime {
    pub slot_id: Identifier,
    pub fallback_bot_id: Identifier,
    pub onboard_ai_id: Option<Identifier>,
    pub allow_remote_takeover: bool,
    pub drives_kinematics: bool,
    pub active_mode: ActiveControlMode,
    pub active_lease: Option<ControlLease>,
    /// Preempted `SimulatedOperatorAI` session restored when `HumanRemote` voluntarily releases.
    pub standby_operator_session_id: Option<u64>,
    /// External `OnboardAI` edge-compute session bound directly to this front-line slot (`1.4b.0`).
    /// Orthogonal to remote `active_lease`: stays in hot-standby while a remote operator holds
    /// `active_lease`, takes over with zero link delay upon `CommsLost`, and degrades to
    /// `ScriptedBot` if its own onboard heartbeat times out or disconnects.
    pub onboard_ai_lease: Option<ControlLease>,
}

impl ControlSlotRuntime {
    /// Local autonomous fallback mode (`OnboardAI` when configured, otherwise `ScriptedBot`).
    #[inline]
    pub const fn default_local_mode(&self) -> ActiveControlMode {
        if self.onboard_ai_id.is_some() {
            ActiveControlMode::OnboardAI
        } else {
            ActiveControlMode::ScriptedBot
        }
    }
}

/// Sorted deterministic control slot table (`BTreeMap` — never `HashMap`).
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct ControlSlotSet {
    pub slots: BTreeMap<Identifier, ControlSlotRuntime>,
}

/// Carrier / mothership embarkation bay (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CarrierBayComponent {
    pub capacity: u32,
    pub embarked_children: BTreeSet<EntityId>,
}

/// Embarked child tag marking an entity currently inside a carrier (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct EmbarkedInComponent {
    pub parent_entity_id: EntityId,
}

/// Abstract commander task intent verb matching `proto::TaskVerb` (`DOMAIN_AND_DATA_MODEL.md §3.3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum TaskVerb {
    MoveWaypoints,
    PatrolCap,
    ReconZone,
    RelayOrbit,
    EngageStrike,
    JamSuppress,
    DefendHold,
    Escort,
    ReturnToBase,
}

/// Active autonomous mission order carried by an entity (`DOMAIN_AND_DATA_MODEL.md §3.3` `TaskOrder`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TaskOrderComponent {
    pub order_id: u64,
    pub verb: TaskVerb,
    pub target_posture: PostureState,
    pub waypoints_ecef: Vec<EcefPos>,
    pub current_waypoint_idx: usize,
    pub zone_radius_m: f64,
    pub target_speed_mps: f32,
    pub designated_track_id: Option<u64>,
    pub designated_target_entity_id: Option<EntityId>,
}
