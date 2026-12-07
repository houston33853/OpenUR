//! Deterministic fixed-step host session clock (`SessionClock`)
//! (`DOMAIN_AND_DATA_MODEL.md §3.5`, `REQUIREMENTS.md §6`, `DYNAMIC_ARCHITECTURE.md §2`).
//!
//! Design invariants:
//! 1. **Immutable Fixed Micro-Step**: `fixed_dt_ms` (`Δt_fixed`) is locked at session creation and
//!    NEVER scaled when switching time multipliers (`0x / 1x / 16x / 60x`), ensuring `1x` and `60x`
//!    fast-forward step through identical causal sequences and emit bit-identical `state_hash`es.
//! 2. **Clean Separation from World State**: `requested_speed`, `actual_speed`, `is_paused`, and
//!    `tick_accumulator_ns` govern host stepping pace ONLY and NEVER enter simulation `state_hash`.

use serde::{Deserialize, Serialize};

use crate::KernelError;

/// Default authoritative simulation micro-step duration (`50 ms` = `20 Hz`, `OPERATIONS_AND_CONFIG.md §2.1`).
pub const DEFAULT_FIXED_DT_MS: u64 = 50;

/// Minimum allowed fixed micro-step duration (`1 ms` = `1000 Hz`).
pub const MIN_FIXED_DT_MS: u64 = 1;

/// Maximum allowed fixed micro-step duration (`10,000 ms` = `10 s`).
pub const MAX_FIXED_DT_MS: u64 = 10_000;

/// Authoritative session clock controlling causal tick progression (`DOMAIN_AND_DATA_MODEL.md §3.5`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SessionClock {
    current_tick: u64,
    fixed_dt_ms: u64,
    requested_speed: f32,
    actual_speed: f32,
    is_paused: bool,
    tick_accumulator_ns: u128,
}

impl SessionClock {
    /// Construct a validated `SessionClock` starting at `current_tick = 0`.
    pub fn try_new(
        fixed_dt_ms: u64,
        requested_speed: f32,
        is_paused: bool,
    ) -> Result<Self, KernelError> {
        Self::try_with_tick(0, fixed_dt_ms, requested_speed, is_paused)
    }

    /// Construct a validated `SessionClock` at an explicit `current_tick` (used by snapshot restore).
    pub fn try_with_tick(
        current_tick: u64,
        fixed_dt_ms: u64,
        requested_speed: f32,
        is_paused: bool,
    ) -> Result<Self, KernelError> {
        if !(MIN_FIXED_DT_MS..=MAX_FIXED_DT_MS).contains(&fixed_dt_ms) {
            return Err(KernelError::InvalidClockParam {
                field: "SessionClock.fixed_dt_ms",
                reason: "must be in 1..=10_000 milliseconds",
            });
        }
        validate_speed(requested_speed)?;

        let canonical_req = our_spatial::canonicalize_f32(requested_speed);
        let actual_speed = if is_paused || canonical_req == 0.0 {
            0.0
        } else {
            canonical_req
        };

        Ok(Self {
            current_tick,
            fixed_dt_ms,
            requested_speed: canonical_req,
            actual_speed,
            is_paused,
            tick_accumulator_ns: 0,
        })
    }

    #[inline]
    pub const fn current_tick(&self) -> u64 {
        self.current_tick
    }

    #[inline]
    pub const fn fixed_dt_ms(&self) -> u64 {
        self.fixed_dt_ms
    }

    #[inline]
    pub fn fixed_dt_sec(&self) -> f64 {
        (self.fixed_dt_ms as f64) * 0.001
    }

    #[inline]
    pub const fn requested_speed(&self) -> f32 {
        self.requested_speed
    }

    #[inline]
    pub const fn actual_speed(&self) -> f32 {
        self.actual_speed
    }

    #[inline]
    pub const fn is_paused(&self) -> bool {
        self.is_paused
    }

    /// Pause or resume causal simulation and update `requested_speed` without altering `fixed_dt_ms`.
    pub fn set_time_scale(
        &mut self,
        is_paused: bool,
        requested_speed: f32,
    ) -> Result<(), KernelError> {
        validate_speed(requested_speed)?;
        let canonical = our_spatial::canonicalize_f32(requested_speed);
        self.is_paused = is_paused;
        self.requested_speed = canonical;
        if is_paused || canonical == 0.0 {
            self.actual_speed = 0.0;
            // Clear sub-tick fractional debt on pause so unpausing never jumps forward.
            self.tick_accumulator_ns = 0;
        } else {
            self.actual_speed = canonical;
        }
        Ok(())
    }

    /// Advance logical `current_tick` by exactly one fixed micro-step (`Stage 0`).
    #[inline]
    pub(crate) fn advance_one_tick(&mut self) -> Result<u64, KernelError> {
        let next = self
            .current_tick
            .checked_add(1)
            .ok_or(KernelError::TickOverflow)?;
        self.current_tick = next;
        Ok(next)
    }

    /// Consume `wall_dt_ns` of host elapsed time and return how many fixed `tick(Δt_fixed)` steps
    /// should execute in this frame (capped by `max_ticks_per_frame`, smoothly throttling
    /// `actual_speed` instead of amplifying `Δt_fixed`).
    pub fn plan_frame_ticks(&mut self, wall_dt_ns: u64, max_ticks_per_frame: u32) -> u32 {
        if self.is_paused || self.requested_speed == 0.0 || max_ticks_per_frame == 0 {
            self.actual_speed = 0.0;
            return 0;
        }
        let step_ns = (self.fixed_dt_ms as u128) * 1_000_000;
        // Scale elapsed wall nanoseconds deterministically into requested simulation nanoseconds.
        let scaled_ns = ((wall_dt_ns as f64) * (self.requested_speed as f64)) as u128;
        self.tick_accumulator_ns = self.tick_accumulator_ns.saturating_add(scaled_ns);

        let raw_ticks = self.tick_accumulator_ns / step_ns;
        let max_u128 = max_ticks_per_frame as u128;
        let ticks_to_run = raw_ticks.min(max_u128) as u32;
        self.tick_accumulator_ns -= (ticks_to_run as u128) * step_ns;

        if raw_ticks > max_u128 && wall_dt_ns > 0 {
            // Adaptive CPU throttle (`OPERATIONS_AND_CONFIG.md §2.1`): clamp excess backlog and
            // reflect achieved speed without modifying fixed_dt_ms or dropping committed ticks.
            self.tick_accumulator_ns = self.tick_accumulator_ns.min(step_ns.saturating_sub(1));
            let achieved = ((ticks_to_run as f64) * (step_ns as f64) / (wall_dt_ns as f64)) as f32;
            self.actual_speed = our_spatial::canonicalize_f32(achieved.min(self.requested_speed));
        } else {
            self.actual_speed = self.requested_speed;
        }

        ticks_to_run
    }
}

#[inline]
fn validate_speed(speed: f32) -> Result<(), KernelError> {
    if !speed.is_finite() || speed < 0.0 {
        return Err(KernelError::InvalidClockParam {
            field: "SessionClock.requested_speed",
            reason: "speed multiplier must be finite and non-negative (>= 0.0)",
        });
    }
    Ok(())
}
