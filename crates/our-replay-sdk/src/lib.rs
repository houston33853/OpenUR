//! `M7: our-replay-sdk` — Deterministic `RollingReplayBuffer` checkpoint ring, read-only
//! `ReplayTime` playback cursor (`ReplayCursor`), milestone chapter indexing, and isolated
//! time-travel `SimWorld` branching (`Fork`) (`DOMAIN_AND_DATA_MODEL.md §3.5`,
//! `DYNAMIC_ARCHITECTURE.md §3.4`, `ROADMAP.md §1.4a.1`).
//!
//! Core architectural invariants:
//! 1. **Segment-Aligned Bounded Sliding Window**: Periodic `WorldSnapshot` checkpoints (`OURSNAP1`
//!    canonical binary bytes) are paired with a strictly contiguous sliding window of per-tick
//!    `committed_inputs`, `FactEvent`s, and `state_hash`es. Eviction always drops whole oldest
//!    checkpoint segments (`C_0 -> C_1`) under either tick-horizon (`max_window_ticks`) or memory
//!    quota (`max_memory_bytes`), guaranteeing 100% reconstructibility across
//!    `[earliest_tick()..=latest_tick()]`.
//! 2. **Bit-Identical Self-Auditing Reconstruction**: Seeking or forking any historical tick `T`
//!    restores the nearest `checkpoint_tick <= T`, replays `committed_inputs(K+1..=T)`, and
//!    Fail-Fast verifies that every intermediate and final `state_hash` matches the authoritative
//!    live timeline bit-for-bit.
//! 3. **Zero Live-Timeline Pollution**: Both `ReplayCursor` (independent `ReplayTime` speed/pause)
//!    and `fork_world_at` operate on completely isolated `SimWorld` instances; divergent inputs
//!    injected into a forked `SimWorld` never mutate the live `SimWorld` or `RollingReplayBuffer`.

pub mod buffer;
pub mod cursor;

use our_schema::{ContentHash, SchemaError};
use our_sim_kernel::KernelError;
use thiserror::Error;

pub use buffer::{
    CheckpointSummary, ReplayBufferConfig, ReplayChapterKind, ReplayChapterMark, ReplayTickRecord,
    RollingReplayBuffer, DEFAULT_MAX_REPLAY_MEMORY_BYTES, DEFAULT_MAX_WINDOW_TICKS,
    DEFAULT_SNAPSHOT_INTERVAL_TICKS, MIN_REPLAY_MEMORY_BYTES,
};
pub use cursor::ReplayCursor;

/// Explicit Fail-Fast error taxonomy for `RollingReplayBuffer`, `ReplayCursor`, and `Fork`.
#[derive(Debug, Error)]
pub enum ReplayError {
    #[error("invalid ReplayBufferConfig ({field}): {reason}")]
    InvalidConfig {
        field: &'static str,
        reason: &'static str,
    },

    #[error("simulation kernel error during replay/fork: {0}")]
    Kernel(#[from] KernelError),

    #[error("schema error during replay catalog verification: {0}")]
    Schema(#[from] SchemaError),

    #[error(
        "scenario catalog hash mismatch: replay buffer bound to {expected}, got world/catalog {actual}"
    )]
    ScenarioHashMismatch {
        expected: ContentHash,
        actual: ContentHash,
    },

    #[error(
        "world tick {world_tick} does not match TickReport tick {report_tick} or state_hash mismatch"
    )]
    WorldReportMismatch { world_tick: u64, report_tick: u64 },

    #[error("non-contiguous tick recorded into RollingReplayBuffer: expected {expected_tick}, got {got_tick}")]
    NonContiguousTick { expected_tick: u64, got_tick: u64 },

    #[error(
        "baseline reset forbidden after causal history has advanced (current buffer ticks {earliest_tick}..={latest_tick}, world tick {world_tick})"
    )]
    BaselineResetForbidden {
        earliest_tick: u64,
        latest_tick: u64,
        world_tick: u64,
    },

    #[error(
        "single anchor WorldSnapshot ({snapshot_bytes} B) exceeds configured max_memory_bytes ({max_memory_bytes} B)"
    )]
    AnchorExceedsMemoryQuota {
        snapshot_bytes: usize,
        max_memory_bytes: usize,
    },

    #[error(
        "requested replay tick {target_tick} lies outside available rolling window [{earliest_tick}..={latest_tick}]"
    )]
    TickOutOfWindow {
        target_tick: u64,
        earliest_tick: u64,
        latest_tick: u64,
    },

    #[error("internal replay invariant violated: missing tick record for tick {tick}")]
    MissingTickRecord { tick: u64 },

    #[error(
        "determinism divergence detected while replaying tick {tick}: expected state_hash {expected}, got {actual}"
    )]
    DeterminismDivergence {
        tick: u64,
        expected: ContentHash,
        actual: ContentHash,
    },

    #[error("determinism event stream divergence detected while replaying tick {tick}")]
    EventStreamDivergence { tick: u64 },
}
