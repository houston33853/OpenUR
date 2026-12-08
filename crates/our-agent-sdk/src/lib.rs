//! `M7b: our-agent-sdk` — Async external policy Agent SDK supporting isomorphic `OnboardAI`
//! (front-line edge compute) and `SimulatedOperatorAI` (rear C2 operator) integration over
//! dual-channel QUIC (`REQUIREMENTS.md §5.1–§5.2, §8.2`, `ARCHITECTURE.md §2`, `ROADMAP.md §1.4b.1`).
//!
//! Core architectural invariants:
//! 1. **Dual-Domain Isomorphism (`AgentRole`)**: The exact same async policy interface drives either
//!    `AgentRole::OnboardAi` or `AgentRole::SimulatedOperatorAi`; the authoritative server enforces
//!    local-sensor-only perception & zero C2 link delay for `OnboardAi`, and faction-wide `TrackTable`
//!    & C2 radio link constraints for `SimulatedOperatorAi`.
//! 2. **Non-Blocking I/O + True Policy-Liveness Watchdog**: Incoming QUIC `BiStream` snapshots/events
//!    and `Datagram` 56B `StateFrame`s are drained continuously in a background receiver task (zero
//!    socket backpressure if inference is slow), while `LeaseHeartbeat` emission is strictly coupled
//!    to policy loop progress—if a user policy deadlocks or stalls beyond `lease_timeout_ticks`
//!    (`2.0 s` default), no fake heartbeats are sent and `Stage 3` immediately triggers local
//!    `OnboardAI / ScriptedBot` fallback with zero room clock stall.
//! 3. **Physical Hardware Protocol Isolation (`REQUIREMENTS.md §8.2`)**: Communicates exclusively via
//!    OUR's clean-room `proto/` + `56B StateFrame` contract; strictly zero MAVLink, PX4, or ArduPilot
//!    dependencies, messages, or bridges.

#![forbid(unsafe_code)]

pub mod session;
pub mod types;

pub use session::AgentSession;
pub use types::{
    compute_intercept_stick, AgentConnectConfig, AgentRole, AgentTlsVerification,
    ObservationSnapshot, PerceivedOwnUnit, PerceivedTrackContact, PolicyDecision, SlotBinding,
    SlotControlAction, SlotLeaseStatus, DEFAULT_HEARTBEAT_INTERVAL,
};

use our_sim_kernel::{ActiveControlMode, ControlFallbackReason};
use our_spatial::EntityId;

/// Explicit Fail-Fast error taxonomy for `our-agent-sdk`.
#[derive(Debug, thiserror::Error)]
pub enum AgentSdkError {
    #[error("invalid agent configuration (`{field}`): {reason}")]
    InvalidConfig {
        field: &'static str,
        reason: String,
    },

    #[error("spatial math violation in agent SDK: {0}")]
    Spatial(#[from] our_spatial::SpatialError),

    #[error("schema violation in agent SDK: {0}")]
    Schema(#[from] our_schema::SchemaError),

    #[error("QUIC session/wire error: {0}")]
    Session(#[from] our_session_net::SessionError),

    #[error("control slot lease rejected for EntityId({entity_id}) slot '{slot_id}': {reason}")]
    LeaseRejected {
        entity_id: EntityId,
        slot_id: String,
        reason: String,
    },

    #[error(
        "control slot lease revoked for EntityId({entity_id}) slot '{slot_id}' (reason={reason:?}, fallback_mode={fallback_mode:?})"
    )]
    LeaseRevoked {
        entity_id: EntityId,
        slot_id: String,
        reason: Option<ControlFallbackReason>,
        fallback_mode: ActiveControlMode,
    },

    #[error("agent QUIC connection closed: {reason}")]
    ConnectionClosed { reason: String },

    #[error("agent outbound command queue full (capacity={capacity}); consumer or transport congested")]
    OutboundQueueFull { capacity: usize },
}
