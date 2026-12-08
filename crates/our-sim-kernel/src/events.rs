//! Immutable causal fact events (`FactEvent`) with deterministic `(tick, seq_in_tick)` ordering
//! (`DOMAIN_AND_DATA_MODEL.md §3.5`, `DYNAMIC_ARCHITECTURE.md §2`, `proto::FactEvent`).

use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};

use our_schema::{
    ContentHash, EffectChannelId, EmconLevel, FactionId, Identifier, PostureState, ProtectedStatus,
    SubsystemMask,
};
use our_spatial::{DemTileKey, EntityId};

use crate::components::{ActiveControlMode, LinkState, TaskVerb};
use crate::pipeline::CommandRejectReason;
use crate::sensors::InfoKind;

/// Wire-safe classification of how an effector delivery was launched (`Stage 6`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum EffectDeliveryKind {
    DirectLine,
    Trajectory,
    PersistentVolume,
}

/// Observation & event stratification tier (`DOMAIN_AND_DATA_MODEL.md §3.4` & `proto::SyncTier`).
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub enum SyncTier {
    Strategic = 1,
    Operational = 2,
    Tactical = 3,
    Unit = 4,
}

/// Origin category of a causal `FactEvent` (`proto::FactEvent.source_kind`).
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub enum EventSourceKind {
    Rule,
    Player,
    Agent,
    Director,
}

impl EventSourceKind {
    /// Canonical lowercase wire identifier matching `proto::FactEvent.source_kind`.
    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Rule => "rule",
            Self::Player => "player",
            Self::Agent => "agent",
            Self::Director => "director",
        }
    }
}

/// Cause of an automatic `ControlSlot` remote lease revocation (`DYNAMIC_ARCHITECTURE.md §3.1`).
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub enum ControlFallbackReason {
    CommsLost,
    LeaseTimeout,
    EntityEmbarked,
}

/// Typed causal payload carried inside `FactEvent`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum FactPayload {
    EntitySpawned {
        entity_id: EntityId,
        template_hash: ContentHash,
        faction_id: FactionId,
    },
    MotionIntentApplied {
        source_entity_id: EntityId,
        target_entity_id: EntityId,
        client_seq: u64,
    },
    EmconLevelSet {
        source_entity_id: EntityId,
        target_entity_id: EntityId,
        client_seq: u64,
        emcon_level: EmconLevel,
    },
    CommandRejected {
        source_entity_id: EntityId,
        target_entity_id: EntityId,
        client_seq: u64,
        reason: CommandRejectReason,
    },
    CommandDispatched {
        source_entity_id: EntityId,
        target_entity_id: EntityId,
        client_seq: u64,
        arrival_tick: u64,
        one_way_latency_ms: u32,
    },
    CommandDeliveryFailed {
        source_entity_id: EntityId,
        target_entity_id: EntityId,
        client_seq: u64,
        reason: CommandRejectReason,
    },
    CommsLinkChanged {
        entity_id: EntityId,
        previous: LinkState,
        current: LinkState,
        active_relay_hops: u8,
    },
    ControlLeaseAcquired {
        entity_id: EntityId,
        slot_id: Identifier,
        holder_session_id: u64,
        active_mode: ActiveControlMode,
        lease_token: u64,
        preempted_operator: bool,
    },
    ControlLeaseReleased {
        entity_id: EntityId,
        slot_id: Identifier,
        released_token: u64,
        new_mode: ActiveControlMode,
        restored_lease_token: Option<u64>,
    },
    ControlLeaseFallback {
        entity_id: EntityId,
        slot_id: Identifier,
        revoked_token: u64,
        reason: ControlFallbackReason,
        fallback_mode: ActiveControlMode,
    },
    LocalControlModeChanged {
        entity_id: EntityId,
        slot_id: Identifier,
        new_mode: ActiveControlMode,
    },
    GnssDenialZoneUpdated {
        zone_id: u64,
        active: bool,
    },
    VisualMatchingChanged {
        entity_id: EntityId,
        enabled: bool,
    },
    GnssLockChanged {
        entity_id: EntityId,
        gnss_locked: bool,
    },
    PostureChanged {
        entity_id: EntityId,
        previous: PostureState,
        current: PostureState,
        deploy_remaining_ticks: u32,
    },
    TrackDetected {
        observer_faction: FactionId,
        track_id: u64,
        classification: InfoKind,
        confidence_milli: u16,
    },
    TrackHistorical {
        observer_faction: FactionId,
        track_id: u64,
        last_observed_tick: u64,
    },
    TrackDecoyUnmasked {
        observer_faction: FactionId,
        track_id: u64,
    },
    TrackDropped {
        observer_faction: FactionId,
        track_id: u64,
    },
    EffectorTriggered {
        shooter_entity_id: EntityId,
        slot_id: Identifier,
        delivery_kind: EffectDeliveryKind,
    },
    TrajectoryImpacted {
        trajectory_id: u64,
        source_entity_id: EntityId,
        impacted_targets: u32,
    },
    EffectVolumeExpired {
        volume_id: u64,
    },
    EntityDamaged {
        target_entity_id: EntityId,
        channel: EffectChannelId,
        overall_ratio_milli: u16,
        subsystem_flags: SubsystemMask,
    },
    IhlAuditAlert {
        source_entity_id: EntityId,
        target_entity_id: EntityId,
        protected_status: ProtectedStatus,
    },
    DeclarativeRuleTriggered {
        entity_id: EntityId,
        rule_id: Identifier,
    },
    TdlMembershipsUpdated {
        entity_id: EntityId,
        tdl_nets: BTreeSet<Identifier>,
    },
    MissionOrderAssigned {
        entity_id: EntityId,
        order_id: u64,
        verb: TaskVerb,
        target_posture: PostureState,
    },
    TargetDesignated {
        sensor_entity_id: EntityId,
        shooter_entity_id: EntityId,
        track_id: u64,
    },
    ChildLaunched {
        carrier_entity_id: EntityId,
        child_entity_id: EntityId,
    },
    ChildRecovered {
        carrier_entity_id: EntityId,
        child_entity_id: EntityId,
    },
    DeployCompleted {
        entity_id: EntityId,
        new_posture: PostureState,
    },
    EntityDespawned {
        entity_id: EntityId,
        faction_id: FactionId,
    },
    DirectorAudit {
        intervention_kind: String,
        target_entity_id: Option<EntityId>,
        zone_id: Option<u64>,
        reason: String,
    },
    MissingDemTile {
        tile: DemTileKey,
    },
}

impl FactPayload {
    /// Canonical event type string matching `proto::FactEvent.event_type`.
    #[inline]
    pub const fn event_type(&self) -> &'static str {
        match self {
            Self::EntitySpawned { .. } => "entity_spawned",
            Self::MotionIntentApplied { .. } => "motion_intent_applied",
            Self::EmconLevelSet { .. } => "emcon_level_set",
            Self::CommandRejected { .. } => "command_rejected",
            Self::CommandDispatched { .. } => "command_dispatched",
            Self::CommandDeliveryFailed { .. } => "command_delivery_failed",
            Self::CommsLinkChanged { .. } => "comms_link_changed",
            Self::ControlLeaseAcquired { .. } => "control_lease_acquired",
            Self::ControlLeaseReleased { .. } => "control_lease_released",
            Self::ControlLeaseFallback { .. } => "control_lease_fallback",
            Self::LocalControlModeChanged { .. } => "local_control_mode_changed",
            Self::GnssDenialZoneUpdated { .. } => "gnss_denial_zone_updated",
            Self::VisualMatchingChanged { .. } => "visual_matching_changed",
            Self::GnssLockChanged { .. } => "gnss_lock_changed",
            Self::PostureChanged { .. } => "posture_changed",
            Self::TrackDetected { .. } => "track_detected",
            Self::TrackHistorical { .. } => "track_historical",
            Self::TrackDecoyUnmasked { .. } => "track_decoy_unmasked",
            Self::TrackDropped { .. } => "track_dropped",
            Self::EffectorTriggered { .. } => "effector_triggered",
            Self::TrajectoryImpacted { .. } => "trajectory_impacted",
            Self::EffectVolumeExpired { .. } => "effect_volume_expired",
            Self::EntityDamaged { .. } => "entity_damaged",
            Self::IhlAuditAlert { .. } => "ihl_audit_alert",
            Self::DeclarativeRuleTriggered { .. } => "declarative_rule_triggered",
            Self::TdlMembershipsUpdated { .. } => "tdl_memberships_updated",
            Self::MissionOrderAssigned { .. } => "mission_order_assigned",
            Self::TargetDesignated { .. } => "target_designated",
            Self::ChildLaunched { .. } => "child_launched",
            Self::ChildRecovered { .. } => "child_recovered",
            Self::DeployCompleted { .. } => "deploy_completed",
            Self::EntityDespawned { .. } => "entity_despawned",
            Self::DirectorAudit { .. } => "director_audit",
            Self::MissingDemTile { .. } => "missing_dem_tile",
        }
    }
}

/// Immutable authoritative simulation fact record keyed by monotonic `(tick, seq_in_tick)`
/// (`DOMAIN_AND_DATA_MODEL.md §3.5`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FactEvent {
    pub tick: u64,
    pub seq_in_tick: u64,
    pub min_tier: SyncTier,
    pub source_kind: EventSourceKind,
    pub payload: FactPayload,
}
