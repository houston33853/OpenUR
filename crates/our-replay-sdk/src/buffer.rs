//! Bounded checkpoint ring (`WorldSnapshot` bytes) + contiguous `committed_inputs` & `FactEvent`
//! sliding window (`DOMAIN_AND_DATA_MODEL.md §3.5`, `ROADMAP.md §1.4a.1`).

use std::collections::VecDeque;
use std::mem::size_of;
use std::sync::Arc;

use serde::{Deserialize, Serialize};

use our_schema::{CatalogRegistry, ContentHash, Identifier, OrgId};
use our_sim_kernel::{
    FactEvent, FactPayload, KernelCommand, KernelInputEnvelope, LinkState, SimWorld, TickReport,
    WorldSnapshot,
};
use our_spatial::{EcefPos, EntityId, EnvProvider};

use crate::ReplayError;

/// Default periodic checkpoint interval: `100 ticks` (`5.0 s` at `50 ms/tick`).
pub const DEFAULT_SNAPSHOT_INTERVAL_TICKS: u64 = 100;

/// Default sliding history horizon: `18,000 ticks` (`15 minutes` at `50 ms/tick`, `DYNAMIC_ARCHITECTURE.md §3.4`).
pub const DEFAULT_MAX_WINDOW_TICKS: u64 = 18_000;

/// Default hard memory ceiling for `RollingReplayBuffer`: `256 MiB`.
pub const DEFAULT_MAX_REPLAY_MEMORY_BYTES: usize = 256 * 1024 * 1024;

/// Minimum permissible memory ceiling (`8 KiB`) so configuration typos fail fast at startup.
pub const MIN_REPLAY_MEMORY_BYTES: usize = 8 * 1024;

/// Configuration governing checkpoint cadence, tick horizon, and OOM memory ceiling.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReplayBufferConfig {
    snapshot_interval_ticks: u64,
    max_window_ticks: u64,
    max_memory_bytes: usize,
}

impl ReplayBufferConfig {
    /// Validate and construct a `ReplayBufferConfig` (Fail-Fast on zero intervals or inverted bounds).
    pub fn try_new(
        snapshot_interval_ticks: u64,
        max_window_ticks: u64,
        max_memory_bytes: usize,
    ) -> Result<Self, ReplayError> {
        if snapshot_interval_ticks == 0 {
            return Err(ReplayError::InvalidConfig {
                field: "snapshot_interval_ticks",
                reason: "must be >= 1",
            });
        }
        if max_window_ticks < snapshot_interval_ticks {
            return Err(ReplayError::InvalidConfig {
                field: "max_window_ticks",
                reason: "must be >= snapshot_interval_ticks",
            });
        }
        if max_memory_bytes < MIN_REPLAY_MEMORY_BYTES {
            return Err(ReplayError::InvalidConfig {
                field: "max_memory_bytes",
                reason: "must be >= MIN_REPLAY_MEMORY_BYTES (8 KiB)",
            });
        }
        Ok(Self {
            snapshot_interval_ticks,
            max_window_ticks,
            max_memory_bytes,
        })
    }

    /// Canonical `15-minute` rolling window at `50 ms/tick` (`100`-tick checkpoints, `18,000`-tick horizon, `256 MiB` cap).
    #[inline]
    pub const fn standard_15min_50ms() -> Self {
        Self {
            snapshot_interval_ticks: DEFAULT_SNAPSHOT_INTERVAL_TICKS,
            max_window_ticks: DEFAULT_MAX_WINDOW_TICKS,
            max_memory_bytes: DEFAULT_MAX_REPLAY_MEMORY_BYTES,
        }
    }

    #[inline]
    pub const fn snapshot_interval_ticks(&self) -> u64 {
        self.snapshot_interval_ticks
    }

    #[inline]
    pub const fn max_window_ticks(&self) -> u64 {
        self.max_window_ticks
    }

    #[inline]
    pub const fn max_memory_bytes(&self) -> usize {
        self.max_memory_bytes
    }
}

impl Default for ReplayBufferConfig {
    fn default() -> Self {
        Self::standard_15min_50ms()
    }
}

/// Read-only metadata summary of one retained `WorldSnapshot` checkpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CheckpointSummary {
    pub tick: u64,
    pub state_hash: ContentHash,
    pub byte_len: usize,
}

#[derive(Debug, Clone)]
struct CheckpointEntry {
    tick: u64,
    state_hash: ContentHash,
    /// Immutable ref-counted `OURSNAP1` binary bytes so cloning `RollingReplayBuffer` for off-thread
    /// `S_REPLAY` cursor scrubbing and `Fork` room spawning requires zero byte-array deep copies.
    snapshot_bytes: Arc<[u8]>,
}

impl CheckpointEntry {
    #[inline]
    fn retained_bytes(&self) -> usize {
        size_of::<Self>() + self.snapshot_bytes.len()
    }
}

fn estimate_command_extra_heap(cmd: &KernelCommand) -> usize {
    match cmd {
        KernelCommand::MissionTask {
            entity_ids,
            org_ids,
            waypoints_ecef,
            ..
        } => entity_ids
            .capacity()
            .saturating_mul(size_of::<EntityId>())
            .saturating_add(org_ids.capacity().saturating_mul(size_of::<OrgId>()))
            .saturating_add(waypoints_ecef.capacity().saturating_mul(size_of::<EcefPos>())),
        KernelCommand::DesignateTarget {
            shooter_entity_ids, ..
        } => shooter_entity_ids
            .capacity()
            .saturating_mul(size_of::<EntityId>()),
        KernelCommand::SetTdlMemberships { tdl_nets, .. } => tdl_nets
            .iter()
            .map(|id| size_of::<Identifier>().saturating_add(id.as_str().len()))
            .sum(),
        KernelCommand::SetGnssDenialZone { reason, .. }
        | KernelCommand::ClearGnssDenialZone { reason, .. }
        | KernelCommand::DirectorSpawnEntity { reason, .. }
        | KernelCommand::DirectorDespawnEntity { reason, .. }
        | KernelCommand::DirectorSetEntityJamming { reason, .. }
        | KernelCommand::DirectorSetSubsystemDamage { reason, .. } => reason.capacity(),
        _ => 0,
    }
}

fn estimate_event_extra_heap(ev: &FactEvent) -> usize {
    match &ev.payload {
        FactPayload::DirectorAudit {
            intervention_kind,
            reason,
            ..
        } => intervention_kind.capacity().saturating_add(reason.capacity()),
        FactPayload::TdlMembershipsUpdated { tdl_nets, .. } => tdl_nets
            .iter()
            .map(|id| size_of::<Identifier>().saturating_add(id.as_str().len()))
            .sum(),
        _ => 0,
    }
}

/// Immutable per-tick causal record retained inside `RollingReplayBuffer`.
#[derive(Debug, Clone, PartialEq)]
pub struct ReplayTickRecord {
    pub tick: u64,
    pub state_hash: ContentHash,
    pub committed_inputs: Vec<KernelInputEnvelope>,
    pub events: Vec<FactEvent>,
    approx_bytes: usize,
}

impl ReplayTickRecord {
    fn new(
        tick: u64,
        state_hash: ContentHash,
        committed_inputs: Vec<KernelInputEnvelope>,
        events: Vec<FactEvent>,
    ) -> Self {
        let nested_in: usize = committed_inputs
            .iter()
            .map(|e| estimate_command_extra_heap(&e.command))
            .sum();
        let nested_ev: usize = events.iter().map(estimate_event_extra_heap).sum();
        let approx_bytes = size_of::<Self>()
            .saturating_add(
                committed_inputs
                    .capacity()
                    .saturating_mul(size_of::<KernelInputEnvelope>()),
            )
            .saturating_add(events.capacity().saturating_mul(size_of::<FactEvent>()))
            .saturating_add(nested_in)
            .saturating_add(nested_ev);
        Self {
            tick,
            state_hash,
            committed_inputs,
            events,
            approx_bytes,
        }
    }
}

/// High-salience timeline milestone categories for chapter jump UI & AAR indexing (`1.4a.1 / 1.4a.2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReplayChapterKind {
    DirectorIntervention,
    EntityDamaged,
    EntityDestroyed,
    CommsLinkLost,
    ControlLeaseFallback,
    IhlAuditAlert,
}

/// Indexed chapter marker pointing to an authoritative `(tick, seq_in_tick)` `FactEvent`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReplayChapterMark {
    pub tick: u64,
    pub seq_in_tick: u64,
    pub kind: ReplayChapterKind,
    pub primary_entity_id: Option<EntityId>,
}

/// Bounded ring of periodic `WorldSnapshot` checkpoints + contiguous per-tick `committed_inputs`
/// and `FactEvent` log (`DOMAIN_AND_DATA_MODEL.md §3.5`).
///
/// Cloning `RollingReplayBuffer` only clones `Arc` handles (no snapshot byte or event vector deep
/// copies), allowing `S_SIM` and off-thread `S_REPLAY` workers to exchange immutable timeline views
/// with sub-microsecond lock hold time.
#[derive(Debug, Clone)]
pub struct RollingReplayBuffer {
    config: ReplayBufferConfig,
    scenario_hash: ContentHash,
    fixed_dt_ms: u64,
    checkpoints: VecDeque<CheckpointEntry>,
    tick_records: VecDeque<Arc<ReplayTickRecord>>,
    total_memory_bytes: usize,
}

impl RollingReplayBuffer {
    /// Initialize a `RollingReplayBuffer` anchored at `world`'s current state (typically `tick = 0`
    /// right after scenario entities are spawned).
    pub fn from_world(config: ReplayBufferConfig, world: &SimWorld) -> Result<Self, ReplayError> {
        let mut buf = Self {
            config,
            scenario_hash: world.catalog().catalog_hash()?,
            fixed_dt_ms: world.clock().fixed_dt_ms(),
            checkpoints: VecDeque::new(),
            tick_records: VecDeque::new(),
            total_memory_bytes: 0,
        };
        buf.capture_anchor_from_world(world, world.buffered_fact_events().to_vec())?;
        Ok(buf)
    }

    /// Refresh the `tick == 0` baseline anchor snapshot after paused pre-start Director setup
    /// mutations (`apply_prestart_director_command`), before `tick = 1` advances.
    ///
    /// Fails fast with [`ReplayError::BaselineResetForbidden`] once simulation has advanced past the
    /// initial anchor tick.
    pub fn refresh_prestart_baseline(&mut self, world: &SimWorld) -> Result<(), ReplayError> {
        let world_tick = world.clock().current_tick();
        if self.tick_records.len() > 1 || world_tick != self.earliest_tick() {
            return Err(ReplayError::BaselineResetForbidden {
                earliest_tick: self.earliest_tick(),
                latest_tick: self.latest_tick(),
                world_tick,
            });
        }
        let actual_catalog_hash = world.catalog().catalog_hash()?;
        if actual_catalog_hash != self.scenario_hash {
            return Err(ReplayError::ScenarioHashMismatch {
                expected: self.scenario_hash,
                actual: actual_catalog_hash,
            });
        }
        self.checkpoints.clear();
        self.tick_records.clear();
        self.total_memory_bytes = 0;
        self.capture_anchor_from_world(world, world.buffered_fact_events().to_vec())
    }

    fn capture_anchor_from_world(
        &mut self,
        world: &SimWorld,
        initial_events: Vec<FactEvent>,
    ) -> Result<(), ReplayError> {
        let snap = world.export_snapshot()?;
        if snap.scenario_hash != self.scenario_hash {
            return Err(ReplayError::ScenarioHashMismatch {
                expected: self.scenario_hash,
                actual: snap.scenario_hash,
            });
        }
        let snapshot_bytes: Arc<[u8]> = Arc::from(snap.to_bytes()?.into_boxed_slice());
        let cp = CheckpointEntry {
            tick: snap.tick,
            state_hash: snap.state_hash,
            snapshot_bytes,
        };
        let cp_bytes = cp.retained_bytes();
        let rec = Arc::new(ReplayTickRecord::new(
            snap.tick,
            snap.state_hash,
            Vec::new(),
            initial_events,
        ));
        let needed = cp_bytes.saturating_add(rec.approx_bytes);
        if needed > self.config.max_memory_bytes {
            return Err(ReplayError::AnchorExceedsMemoryQuota {
                snapshot_bytes: needed,
                max_memory_bytes: self.config.max_memory_bytes,
            });
        }
        self.total_memory_bytes = needed;
        self.checkpoints.push_back(cp);
        self.tick_records.push_back(rec);
        Ok(())
    }

    /// Record one committed `TickReport` alongside post-tick `SimWorld`, capturing a periodic
    /// `WorldSnapshot` every `snapshot_interval_ticks` and evicting expired oldest segments.
    ///
    /// Zero per-tick full-catalog SHA-256 hashing (`scenario_hash` is verified on checkpoint exports).
    pub fn record_tick(&mut self, world: &SimWorld, report: &TickReport) -> Result<(), ReplayError> {
        let world_tick = world.clock().current_tick();
        if world_tick != report.tick {
            return Err(ReplayError::WorldReportMismatch {
                world_tick,
                report_tick: report.tick,
            });
        }
        let expected_tick = self
            .latest_tick()
            .checked_add(1)
            .ok_or(our_sim_kernel::KernelError::TickOverflow)?;
        if report.tick != expected_tick {
            return Err(ReplayError::NonContiguousTick {
                expected_tick,
                got_tick: report.tick,
            });
        }

        let rec = Arc::new(ReplayTickRecord::new(
            report.tick,
            report.state_hash,
            report.committed_inputs.clone(),
            report.events.clone(),
        ));
        let rec_bytes = rec.approx_bytes;
        self.total_memory_bytes = self.total_memory_bytes.saturating_add(rec_bytes);
        self.tick_records.push_back(rec);

        let last_cp_tick = self
            .checkpoints
            .back()
            .map(|c| c.tick)
            .unwrap_or(report.tick);
        let due_for_checkpoint =
            report.tick.saturating_sub(last_cp_tick) >= self.config.snapshot_interval_ticks;

        // Also force an emergency checkpoint before memory eviction if no secondary checkpoint exists
        // yet and per-tick input/event logs alone pushed total_memory_bytes past max_memory_bytes.
        let memory_pressure_needs_anchor =
            self.total_memory_bytes > self.config.max_memory_bytes && self.checkpoints.len() == 1;

        if due_for_checkpoint || memory_pressure_needs_anchor {
            let snap = world.export_snapshot()?;
            if snap.scenario_hash != self.scenario_hash {
                return Err(ReplayError::ScenarioHashMismatch {
                    expected: self.scenario_hash,
                    actual: snap.scenario_hash,
                });
            }
            if snap.state_hash != report.state_hash {
                return Err(ReplayError::DeterminismDivergence {
                    tick: report.tick,
                    expected: report.state_hash,
                    actual: snap.state_hash,
                });
            }
            let snapshot_bytes: Arc<[u8]> = Arc::from(snap.to_bytes()?.into_boxed_slice());
            let cp = CheckpointEntry {
                tick: snap.tick,
                state_hash: snap.state_hash,
                snapshot_bytes,
            };
            let cp_bytes = cp.retained_bytes();
            if cp_bytes.saturating_add(rec_bytes) > self.config.max_memory_bytes {
                return Err(ReplayError::AnchorExceedsMemoryQuota {
                    snapshot_bytes: cp_bytes,
                    max_memory_bytes: self.config.max_memory_bytes,
                });
            }
            self.total_memory_bytes = self.total_memory_bytes.saturating_add(cp_bytes);
            self.checkpoints.push_back(cp);
        }

        self.evict_expired_segments();
        Ok(())
    }

    /// Evict whole oldest checkpoint segments `[C_0 .. C_1)` whenever:
    /// 1. `C_1` alone still covers `>= max_window_ticks` of history (`latest_tick - C_1.tick >= max_window_ticks`), OR
    /// 2. `total_memory_bytes > max_memory_bytes`.
    ///
    /// Always retains at least one checkpoint (`checkpoints.len() >= 1`) and keeps `tick_records`
    /// strictly contiguous from `checkpoints[0].tick ..= latest_tick`.
    fn evict_expired_segments(&mut self) {
        let latest = self.latest_tick();
        while self.checkpoints.len() >= 2 {
            let next_cp_tick = self.checkpoints[1].tick;
            let beyond_window = latest.saturating_sub(next_cp_tick) >= self.config.max_window_ticks;
            let over_memory = self.total_memory_bytes > self.config.max_memory_bytes;
            if !beyond_window && !over_memory {
                break;
            }

            if let Some(removed_cp) = self.checkpoints.pop_front() {
                self.total_memory_bytes = self
                    .total_memory_bytes
                    .saturating_sub(removed_cp.retained_bytes());
            }
            let new_earliest = self.checkpoints[0].tick;
            while self
                .tick_records
                .front()
                .is_some_and(|rec| rec.tick < new_earliest)
            {
                if let Some(removed_rec) = self.tick_records.pop_front() {
                    self.total_memory_bytes = self
                        .total_memory_bytes
                        .saturating_sub(removed_rec.approx_bytes);
                }
            }
        }
    }

    #[inline]
    pub const fn config(&self) -> ReplayBufferConfig {
        self.config
    }

    #[inline]
    pub const fn scenario_hash(&self) -> ContentHash {
        self.scenario_hash
    }

    #[inline]
    pub const fn fixed_dt_ms(&self) -> u64 {
        self.fixed_dt_ms
    }

    /// Earliest historical tick still reconstructible inside the active sliding window.
    #[inline]
    pub fn earliest_tick(&self) -> u64 {
        self.checkpoints.front().map_or(0, |c| c.tick)
    }

    /// Most recent authoritative tick recorded into this buffer.
    #[inline]
    pub fn latest_tick(&self) -> u64 {
        self.tick_records.back().map_or(0, |r| r.tick)
    }

    /// True if `tick` lies inside `[earliest_tick()..=latest_tick()]`.
    #[inline]
    pub fn contains_tick(&self, tick: u64) -> bool {
        tick >= self.earliest_tick() && tick <= self.latest_tick()
    }

    /// Number of retained `WorldSnapshot` checkpoints currently in the ring.
    #[inline]
    pub fn checkpoint_count(&self) -> usize {
        self.checkpoints.len()
    }

    /// Current tracked memory footprint in bytes across checkpoints and per-tick logs.
    #[inline]
    pub const fn total_memory_bytes(&self) -> usize {
        self.total_memory_bytes
    }

    /// Ordered summaries of all currently retained checkpoints (`ascending tick`).
    pub fn checkpoints(&self) -> Vec<CheckpointSummary> {
        self.checkpoints
            .iter()
            .map(|c| CheckpointSummary {
                tick: c.tick,
                state_hash: c.state_hash,
                byte_len: c.snapshot_bytes.len(),
            })
            .collect()
    }

    /// Locate the nearest retained checkpoint tick `<= target_tick` in `O(log C)`.
    pub fn nearest_checkpoint_tick(&self, target_tick: u64) -> Result<u64, ReplayError> {
        let idx = self.nearest_checkpoint_index(target_tick)?;
        Ok(self.checkpoints[idx].tick)
    }

    fn nearest_checkpoint_index(&self, target_tick: u64) -> Result<usize, ReplayError> {
        let earliest = self.earliest_tick();
        let latest = self.latest_tick();
        if target_tick < earliest || target_tick > latest {
            return Err(ReplayError::TickOutOfWindow {
                target_tick,
                earliest_tick: earliest,
                latest_tick: latest,
            });
        }
        let upper = self
            .checkpoints
            .partition_point(|cp| cp.tick <= target_tick);
        debug_assert!(upper >= 1);
        Ok(upper - 1)
    }

    /// Look up the immutable [`ReplayTickRecord`] for `tick` in `O(1)`.
    pub fn tick_record(&self, tick: u64) -> Result<&ReplayTickRecord, ReplayError> {
        let earliest = self.earliest_tick();
        let latest = self.latest_tick();
        if tick < earliest || tick > latest {
            return Err(ReplayError::TickOutOfWindow {
                target_tick: tick,
                earliest_tick: earliest,
                latest_tick: latest,
            });
        }
        let base_tick = self
            .tick_records
            .front()
            .ok_or(ReplayError::MissingTickRecord { tick })?
            .tick;
        let offset = (tick - base_tick) as usize;
        let rec = self
            .tick_records
            .get(offset)
            .ok_or(ReplayError::MissingTickRecord { tick })?;
        if rec.tick != tick {
            return Err(ReplayError::MissingTickRecord { tick });
        }
        Ok(rec.as_ref())
    }

    /// Authoritative `state_hash` recorded at `tick`.
    #[inline]
    pub fn state_hash_at(&self, tick: u64) -> Result<ContentHash, ReplayError> {
        Ok(self.tick_record(tick)?.state_hash)
    }

    /// Authoritative `FactEvent`s emitted at `tick`.
    #[inline]
    pub fn events_at(&self, tick: u64) -> Result<&[FactEvent], ReplayError> {
        Ok(&self.tick_record(tick)?.events)
    }

    /// Collect all authoritative `FactEvent`s across inclusive range `[start_tick..=end_tick]`.
    pub fn events_in_range(
        &self,
        start_tick: u64,
        end_tick: u64,
    ) -> Result<Vec<&FactEvent>, ReplayError> {
        if start_tick > end_tick {
            return Ok(Vec::new());
        }
        let earliest = self.earliest_tick();
        let latest = self.latest_tick();
        if start_tick < earliest || end_tick > latest {
            return Err(ReplayError::TickOutOfWindow {
                target_tick: if start_tick < earliest {
                    start_tick
                } else {
                    end_tick
                },
                earliest_tick: earliest,
                latest_tick: latest,
            });
        }
        let mut out = Vec::new();
        for t in start_tick..=end_tick {
            let rec = self.tick_record(t)?;
            out.extend(rec.events.iter());
        }
        Ok(out)
    }

    /// Authoritative `committed_inputs` executed at `tick`.
    #[inline]
    pub fn committed_inputs_at(&self, tick: u64) -> Result<&[KernelInputEnvelope], ReplayError> {
        Ok(&self.tick_record(tick)?.committed_inputs)
    }

    /// Extract authoritative tactical chapter markers across the active sliding window in causal order.
    ///
    /// Security note (`AC-027`): This method inspects ground-truth events for privileged/offline AAR
    /// or Director callers; network projection to non-Director seats MUST filter events through
    /// `filter_fact_event_for_client` before surfacing chapter markers.
    pub fn chapter_marks(&self) -> Vec<ReplayChapterMark> {
        let mut marks = Vec::new();
        for rec in &self.tick_records {
            for ev in &rec.events {
                let classified = match &ev.payload {
                    FactPayload::DirectorAudit {
                        target_entity_id, ..
                    } => Some((ReplayChapterKind::DirectorIntervention, *target_entity_id)),
                    FactPayload::EntityDamaged {
                        target_entity_id,
                        overall_ratio_milli,
                        ..
                    } => {
                        let kind = if *overall_ratio_milli == 0 {
                            ReplayChapterKind::EntityDestroyed
                        } else {
                            ReplayChapterKind::EntityDamaged
                        };
                        Some((kind, Some(*target_entity_id)))
                    }
                    FactPayload::CommsLinkChanged {
                        entity_id,
                        current: LinkState::Lost,
                        ..
                    } => Some((ReplayChapterKind::CommsLinkLost, Some(*entity_id))),
                    FactPayload::ControlLeaseFallback { entity_id, .. } => {
                        Some((ReplayChapterKind::ControlLeaseFallback, Some(*entity_id)))
                    }
                    FactPayload::IhlAuditAlert {
                        target_entity_id, ..
                    } => Some((ReplayChapterKind::IhlAuditAlert, Some(*target_entity_id))),
                    _ => None,
                };
                if let Some((kind, primary_entity_id)) = classified {
                    marks.push(ReplayChapterMark {
                        tick: ev.tick,
                        seq_in_tick: ev.seq_in_tick,
                        kind,
                        primary_entity_id,
                    });
                }
            }
        }
        marks
    }

    /// Reconstruct an exact `SimWorld` at `target_tick` from the nearest preceding `WorldSnapshot`
    /// checkpoint `K <= target_tick` + deterministic replay of `committed_inputs(K+1..=target_tick)`,
    /// Fail-Fast verifying every intermediate and final `state_hash` and `FactEvent` stream.
    pub fn reconstruct_world_at(
        &self,
        target_tick: u64,
        catalog: CatalogRegistry,
        env: Arc<dyn EnvProvider>,
        requested_speed: f32,
        is_paused: bool,
    ) -> Result<SimWorld, ReplayError> {
        let actual_catalog_hash = catalog.catalog_hash()?;
        if actual_catalog_hash != self.scenario_hash {
            return Err(ReplayError::ScenarioHashMismatch {
                expected: self.scenario_hash,
                actual: actual_catalog_hash,
            });
        }
        self.reconstruct_world_unchecked_catalog(
            target_tick,
            catalog,
            env,
            requested_speed,
            is_paused,
        )
    }

    pub(crate) fn reconstruct_world_unchecked_catalog(
        &self,
        target_tick: u64,
        catalog: CatalogRegistry,
        env: Arc<dyn EnvProvider>,
        requested_speed: f32,
        is_paused: bool,
    ) -> Result<SimWorld, ReplayError> {
        let cp_idx = self.nearest_checkpoint_index(target_tick)?;
        let cp = &self.checkpoints[cp_idx];
        let snap = WorldSnapshot::from_bytes(&cp.snapshot_bytes)?;
        let effective_paused = is_paused || requested_speed == 0.0;
        let mut world = SimWorld::restore_snapshot(&snap, catalog, env, requested_speed, false)?;
        self.replay_forward_onto(&mut world, cp.tick, target_tick)?;
        world
            .clock_mut()
            .set_time_scale(effective_paused, requested_speed)?;
        Ok(world)
    }

    /// Advance an already-restored `world` from `from_tick` (`== world.clock().current_tick()`)
    /// up to `target_tick`, injecting recorded `committed_inputs` and asserting bit-identical
    /// `state_hash` + `FactEvent` parity on every micro-step.
    pub(crate) fn replay_forward_onto(
        &self,
        world: &mut SimWorld,
        from_tick: u64,
        target_tick: u64,
    ) -> Result<Vec<TickReport>, ReplayError> {
        debug_assert_eq!(world.clock().current_tick(), from_tick);
        if target_tick <= from_tick {
            return Ok(Vec::new());
        }
        let was_paused = world.clock().is_paused();
        let cur_speed = world.clock().requested_speed();
        world
            .clock_mut()
            .set_time_scale(false, cur_speed.max(1.0))?;

        let mut reports = Vec::with_capacity((target_tick - from_tick) as usize);
        for t in (from_tick + 1)..=target_tick {
            let rec = self.tick_record(t)?;
            for env in &rec.committed_inputs {
                world.submit_input(env.clone())?;
            }
            let rep = world.step_one_tick()?;
            if rep.state_hash != rec.state_hash {
                return Err(ReplayError::DeterminismDivergence {
                    tick: t,
                    expected: rec.state_hash,
                    actual: rep.state_hash,
                });
            }
            if rep.events != rec.events {
                return Err(ReplayError::EventStreamDivergence { tick: t });
            }
            reports.push(rep);
        }

        world.clock_mut().set_time_scale(was_paused, cur_speed)?;
        Ok(reports)
    }

    /// Time-travel `Fork`: spawn a 100% isolated `SimWorld` at `fork_tick` (`DYNAMIC_ARCHITECTURE.md §3.4`,
    /// `ROADMAP.md §1.4a.1`), ready to accept divergent future `submit_input` commands with zero
    /// shared mutable state or side effects on the live `SimWorld` or `RollingReplayBuffer`.
    pub fn fork_world_at(
        &self,
        fork_tick: u64,
        catalog: CatalogRegistry,
        env: Arc<dyn EnvProvider>,
        requested_speed: f32,
        is_paused: bool,
    ) -> Result<SimWorld, ReplayError> {
        let mut forked =
            self.reconstruct_world_at(fork_tick, catalog, env, requested_speed, is_paused)?;
        let _ = forked.drain_fact_events();
        Ok(forked)
    }
}
