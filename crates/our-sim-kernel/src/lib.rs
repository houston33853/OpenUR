//! M3: `our-sim-kernel` — Deterministic headless `hecs` authoritative simulation kernel.
//!
//! Unidirectional DAG rule (`ARCHITECTURE.md §2`): depends ONLY on `M1: our-spatial` and
//! `M2: our-schema`, with zero awareness of `quinn`, `tokio`, `our-session-net`, or rendering.

#![forbid(unsafe_code)]

pub mod c2_transit;
pub mod carrier;
pub mod clock;
pub mod comms;
pub mod components;
pub mod control;
pub mod effects;
pub mod events;
pub mod mission;
pub mod pipeline;
pub mod pnt;
pub mod sensors;
pub mod snapshot;
pub mod world;

pub use c2_transit::{
    one_way_delay_ticks, FriendlyTelemetryReport, InFlightC2Command, InFlightCommandKey,
    InFlightUplinkKey,
};
pub use carrier::DEFAULT_EMBARK_RECOVERY_RANGE_M;
pub use clock::{SessionClock, DEFAULT_FIXED_DT_MS, MAX_FIXED_DT_MS, MIN_FIXED_DT_MS};
pub use components::{
    ActiveControlMode, CarrierBayComponent, CommsRuntimeComponent, ControlLease,
    ControlSlotRuntime, ControlSlotSet, EffectorSlotRuntime, EffectorSlotSet, EmbarkedInComponent,
    IdentityComponent, IntegrityComponent, KinematicsStateComponent, LinkState, PostureComponent,
    ResourcePoolSet, ResourcePoolState, SensorMountSet, SignaturesComponent, TaskOrderComponent,
    TaskVerb, TransformComponent,
};
pub use control::{RemoteControlKind, DEFAULT_LEASE_TIMEOUT_TICKS};
pub use effects::{
    ActiveEffectVolume, EffectAimTarget, TrajectoryInstance, EW_EFFECT_DECAY_TICKS,
    SUPPRESSION_DECAY_PER_TICK,
};
pub use events::{
    ControlFallbackReason, EffectDeliveryKind, EventSourceKind, FactEvent, FactPayload, SyncTier,
};
pub use mission::OrgAggregateSummary;
pub use pipeline::{
    CommandRejectReason, KernelCommand, KernelInputEnvelope, RejectedCommand, TickReport,
};
pub use sensors::{
    derive_salted_onboard_track_id, ImpactZone, InfoKind, ProjectedTrackObservation, TrackRecord,
    TrackTable, TRACK_HISTORICAL_AFTER_TICKS, TRACK_PRUNE_AFTER_TICKS,
};
pub use snapshot::{WorldSnapshot, SNAPSHOT_FORMAT_VERSION};
pub use world::{SimWorld, SpawnParams};

use our_schema::ContentHash;
use our_spatial::EntityId;

/// Fail-fast kernel errors for session clock, spawning, pipeline stepping, and snapshots.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum KernelError {
    #[error("spatial constraint violation in kernel: {0}")]
    Spatial(#[from] our_spatial::SpatialError),

    #[error("schema violation in kernel: {0}")]
    Schema(#[from] our_schema::SchemaError),

    #[error("invalid session clock parameter `{field}`: {reason}")]
    InvalidClockParam {
        field: &'static str,
        reason: &'static str,
    },

    #[error("logical simulation tick counter overflowed u64::MAX")]
    TickOverflow,

    #[error("stale input envelope for target_tick {target_tick} (current_tick is {current_tick})")]
    StaleInputTick { target_tick: u64, current_tick: u64 },

    #[error("duplicate input key (target_tick={target_tick}, client_seq={client_seq}, source_entity_id={source_entity_id})")]
    DuplicateInputKey {
        target_tick: u64,
        client_seq: u64,
        source_entity_id: EntityId,
    },

    #[error("EntityId counter overflowed u64::MAX")]
    EntityIdExhausted,

    #[error("ControlLease token counter overflowed u64::MAX")]
    LeaseTokenExhausted,

    #[error("TrackTable track_id counter overflowed u64::MAX")]
    TrackIdExhausted,

    #[error("Effect/trajectory id counter overflowed u64::MAX")]
    EffectIdExhausted,

    #[error("Mission order id counter overflowed u64::MAX")]
    OrderIdExhausted,

    #[error("cannot spawn entity: template_hash {template_hash} is not registered in CatalogRegistry")]
    UnknownTemplateHash { template_hash: ContentHash },

    #[error("invalid entity spawn parameters: {reason}")]
    InvalidSpawnParams { reason: &'static str },

    #[error("invalid runtime parameter `{field}` for EntityId({entity_id}): {reason}")]
    InvalidRuntimeParam {
        entity_id: EntityId,
        field: &'static str,
        reason: &'static str,
    },

    #[error("corrupt entity state for EntityId({entity_id}): {reason}")]
    CorruptEntityState {
        entity_id: EntityId,
        reason: &'static str,
    },

    #[error("canonical serialization failed in `{context}`")]
    CanonicalSerializationFailed { context: &'static str },

    #[error("invalid world snapshot: {reason}")]
    InvalidSnapshot { reason: &'static str },

    #[error("snapshot scenario_hash {snapshot} does not match loaded catalog {catalog}")]
    SnapshotScenarioMismatch {
        snapshot: ContentHash,
        catalog: ContentHash,
    },

    #[error("restored snapshot state_hash {actual} does not match expected {expected}")]
    SnapshotStateHashMismatch {
        expected: ContentHash,
        actual: ContentHash,
    },

    #[error("pre-start lobby director setup is only permitted while paused at tick 0 (current_tick={current_tick}, is_paused={is_paused})")]
    PrestartSetupForbidden {
        current_tick: u64,
        is_paused: bool,
    },
}
