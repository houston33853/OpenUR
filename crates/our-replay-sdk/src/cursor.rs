//! Independent read-only `ReplayTime` playback & scrubbing cursor (`DYNAMIC_ARCHITECTURE.md §3.4`,
//! `ROADMAP.md §1.4a.1`).
//!
//! Enables high-echelon commanders, instructors, or AAR analysts to scrub backward/forward across
//! `[earliest_tick..=latest_tick]`, play back historical battlefields at independent `ReplayTime`
//! speeds (`0x` paused .. `60x` fast-forward), and `Fork` an isolated `SimWorld` from the current
//! cursor tick without perturbing the live `Host SimulationTime` loop.

use std::sync::Arc;

use our_schema::{CatalogRegistry, ContentHash};
use our_sim_kernel::{SimWorld, TickReport};
use our_spatial::EnvProvider;

use crate::{ReplayError, RollingReplayBuffer};

/// Stateful read-only `ReplayTime` playback head backed by an isolated reconstructed `SimWorld`.
pub struct ReplayCursor {
    world: SimWorld,
    catalog: CatalogRegistry,
    catalog_hash: ContentHash,
    env: Arc<dyn EnvProvider>,
}

impl ReplayCursor {
    /// Open a read-only `ReplayCursor` positioned at `initial_tick` with independent `replay_speed`
    /// (`>= 0.0`, where `0.0` pauses on `initial_tick`) and `is_paused` state.
    pub fn open_at(
        buffer: &RollingReplayBuffer,
        initial_tick: u64,
        catalog: CatalogRegistry,
        env: Arc<dyn EnvProvider>,
        replay_speed: f32,
        is_paused: bool,
    ) -> Result<Self, ReplayError> {
        let catalog_hash = catalog.catalog_hash()?;
        if catalog_hash != buffer.scenario_hash() {
            return Err(ReplayError::ScenarioHashMismatch {
                expected: buffer.scenario_hash(),
                actual: catalog_hash,
            });
        }
        let world = buffer.reconstruct_world_unchecked_catalog(
            initial_tick,
            catalog.clone(),
            Arc::clone(&env),
            replay_speed,
            is_paused || replay_speed == 0.0,
        )?;
        Ok(Self {
            world,
            catalog,
            catalog_hash,
            env,
        })
    }

    /// Current `ReplayTime` tick of this cursor.
    #[inline]
    pub fn current_tick(&self) -> u64 {
        self.world.clock().current_tick()
    }

    /// Current `ReplayTime` speed multiplier (`requested_speed`).
    #[inline]
    pub fn replay_speed(&self) -> f32 {
        self.world.clock().requested_speed()
    }

    /// True if `ReplayTime` is currently paused on this cursor.
    #[inline]
    pub fn is_paused(&self) -> bool {
        self.world.clock().is_paused()
    }

    /// Update independent `ReplayTime` playback speed without affecting `Host SimulationTime`.
    /// Passing `requested_speed == 0.0` pauses the cursor cleanly; passing `> 0.0` resumes unless
    /// explicitly paused via [`Self::set_paused`].
    pub fn set_replay_speed(&mut self, requested_speed: f32) -> Result<(), ReplayError> {
        let paused = requested_speed == 0.0;
        self.world
            .clock_mut()
            .set_time_scale(paused, requested_speed)?;
        Ok(())
    }

    /// Pause or resume independent `ReplayTime` playback on this cursor.
    pub fn set_paused(&mut self, is_paused: bool) -> Result<(), ReplayError> {
        let speed = if !is_paused && self.replay_speed() == 0.0 {
            1.0
        } else {
            self.replay_speed()
        };
        self.world.clock_mut().set_time_scale(is_paused, speed)?;
        Ok(())
    }

    /// Read-only reference to the reconstructed `SimWorld` at `current_tick()` for projection
    /// (`TickProjectionData::capture(cursor.world())`).
    #[inline]
    pub const fn world(&self) -> &SimWorld {
        &self.world
    }

    /// Compute or inspect the reconstructed `state_hash` at `current_tick()`.
    #[inline]
    pub fn current_state_hash(&self) -> Result<ContentHash, ReplayError> {
        Ok(self.world.compute_state_hash()?)
    }

    /// Scrub `ReplayTime` to arbitrary `target_tick` inside `buffer`:
    /// - No-op if `target_tick == current_tick()`;
    /// - Incremental fast-forward (`0` snapshot deserializations) if `target_tick > current_tick()`,
    ///   `current_tick() >= buffer.earliest_tick()`, and no closer checkpoint lies in
    ///   `(current_tick()..=target_tick]`;
    /// - Nearest-checkpoint jump + deterministic replay otherwise (backward seek or cross-checkpoint jump).
    pub fn seek_to_tick(
        &mut self,
        buffer: &RollingReplayBuffer,
        target_tick: u64,
    ) -> Result<(), ReplayError> {
        if self.catalog_hash != buffer.scenario_hash() {
            return Err(ReplayError::ScenarioHashMismatch {
                expected: buffer.scenario_hash(),
                actual: self.catalog_hash,
            });
        }
        let earliest = buffer.earliest_tick();
        let latest = buffer.latest_tick();
        if target_tick < earliest || target_tick > latest {
            return Err(ReplayError::TickOutOfWindow {
                target_tick,
                earliest_tick: earliest,
                latest_tick: latest,
            });
        }

        let cur = self.current_tick();
        if target_tick == cur {
            return Ok(());
        }

        let nearest_cp = buffer.nearest_checkpoint_tick(target_tick)?;
        if target_tick > cur && cur >= earliest && nearest_cp <= cur {
            buffer.replay_forward_onto(&mut self.world, cur, target_tick)?;
            return Ok(());
        }

        let speed = self.replay_speed();
        let paused = self.is_paused();
        self.world = buffer.reconstruct_world_unchecked_catalog(
            target_tick,
            self.catalog.clone(),
            Arc::clone(&self.env),
            speed,
            paused,
        )?;
        Ok(())
    }

    /// If a paused cursor fell behind `buffer.earliest_tick()` due to rolling window eviction,
    /// snap it cleanly onto `buffer.earliest_tick()`. Returns `true` if clamped.
    pub fn clamp_to_window(&mut self, buffer: &RollingReplayBuffer) -> Result<bool, ReplayError> {
        let earliest = buffer.earliest_tick();
        if self.current_tick() < earliest {
            self.seek_to_tick(buffer, earliest)?;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Advance `ReplayTime` by exactly 1 historical tick (even if paused, for single-frame stepping).
    /// Returns `Ok(None)` when already at `buffer.latest_tick()`.
    pub fn step_one_replay_tick(
        &mut self,
        buffer: &RollingReplayBuffer,
    ) -> Result<Option<TickReport>, ReplayError> {
        self.clamp_to_window(buffer)?;
        let cur = self.current_tick();
        if cur >= buffer.latest_tick() {
            return Ok(None);
        }
        let mut reps = buffer.replay_forward_onto(&mut self.world, cur, cur + 1)?;
        Ok(reps.pop())
    }

    /// Advance `ReplayTime` across host elapsed `wall_dt_ns` according to `replay_speed()` and
    /// `is_paused()`, automatically clamping at `buffer.latest_tick()`.
    pub fn step_wall_frame(
        &mut self,
        buffer: &RollingReplayBuffer,
        wall_dt_ns: u64,
        max_ticks_per_frame: u32,
    ) -> Result<Vec<TickReport>, ReplayError> {
        self.clamp_to_window(buffer)?;
        let planned = self
            .world
            .clock_mut()
            .plan_frame_ticks(wall_dt_ns, max_ticks_per_frame);
        if planned == 0 {
            return Ok(Vec::new());
        }
        let cur = self.current_tick();
        let available = buffer.latest_tick().saturating_sub(cur);
        let to_run = (planned as u64).min(available);
        if to_run == 0 {
            return Ok(Vec::new());
        }
        buffer.replay_forward_onto(&mut self.world, cur, cur + to_run)
    }

    /// Branch an isolated, writable `SimWorld` directly from the cursor's current `ReplayTime` tick
    /// in `O(1)` ticks (zero replay from earlier checkpoint required).
    pub fn fork_here(
        &self,
        requested_speed: f32,
        is_paused: bool,
    ) -> Result<SimWorld, ReplayError> {
        let snap = self.world.export_snapshot()?;
        let bytes = snap.to_bytes()?;
        let decoded = our_sim_kernel::WorldSnapshot::from_bytes(&bytes)?;
        let mut forked = SimWorld::restore_snapshot(
            &decoded,
            self.catalog.clone(),
            Arc::clone(&self.env),
            requested_speed,
            is_paused,
        )?;
        let _ = forked.drain_fact_events();
        Ok(forked)
    }
}
