//! C2 command downlink propagation transit queue, mid-flight link-loss drop arbitration,
//! and friendly uplink telemetry delay / disconnection-freeze state (`INFO_WAR_AND_COMMS.md §3.1`,
//! `ROADMAP.md §1.4a.0b`).
//!
//! Determinism & Snapshot Invariants:
//! - All in-flight downlink commands (`in_flight_c2_commands`), in-flight uplink telemetry packets
//!   (`in_flight_uplink_reports`), and last-received C2 friendly reports (`last_c2_reports`) are
//!   stored in deterministic `BTreeMap`s, canonicalized (`-0.0 -> +0.0`), hashed into `state_hash`,
//!   and persisted inside `WorldSnapshot::serialized_c2_transit`.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use our_schema::{EmconLevel, FactionId, PostureState, SubsystemMask};
use our_spatial::{canonicalize_f32, canonicalize_f64, EntityId, TransformEcef};

use crate::components::{
    ActiveControlMode, CommsRuntimeComponent, ControlSlotSet, EmbarkedInComponent,
    IdentityComponent, IntegrityComponent, KinematicsStateComponent, LinkState, PostureComponent,
    TransformComponent,
};
use crate::events::{EventSourceKind, FactPayload, SyncTier};
use crate::pipeline::{CommandRejectReason, KernelCommand};
use crate::{KernelError, SimWorld};

/// Ordering key `(arrival_tick, delivery_id)` for deterministic in-flight C2 command delivery.
pub type InFlightCommandKey = (u64, u64);

/// Ordering key `(arrival_tick, entity_id)` for deterministic in-flight uplink telemetry arrival.
pub type InFlightUplinkKey = (u64, EntityId);

/// Reception policy tier for a remote C2 downlink command (`INFO_WAR_AND_COMMS.md §3.1.1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum C2CommandClass {
    /// Requires active two-way TX/RX link (`link_state != Lost`, i.e. `Charlie | Delta`).
    InteractiveTwoWay,
    /// One-way tactical broadcast (`Bravo | Charlie | Delta` with `downlink_rx_available == true`).
    TacticalDownlink,
    /// Guard-channel EMCON wake-up/switch (`Alpha | Bravo | Charlie | Delta` with `downlink_rx_available == true`).
    EmconGuard,
}

/// Authoritative in-flight C2 downlink command awaiting physical arrival at `arrival_tick`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InFlightC2Command {
    pub dispatched_tick: u64,
    pub arrival_tick: u64,
    pub delivery_id: u64,
    pub client_seq: u64,
    pub source_entity_id: EntityId,
    pub target_entity_id: EntityId,
    pub command: KernelCommand,
}

/// Last telemetry snapshot actually received by Faction rear C2 from an own-faction entity.
///
/// When an entity loses uplink (`LinkState::Lost` or `EMCON::Alpha / Bravo`), this record freezes
/// at its last `reported_tick`, preventing rear non-Director operators from seeing omniscient live
/// coordinates or uncommunicated damage (`INFO_WAR_AND_COMMS.md §3.1.3`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FriendlyTelemetryReport {
    pub entity_id: EntityId,
    pub faction_id: FactionId,
    pub reported_tick: u64,
    pub transform: Option<TransformEcef>,
    pub vel_ecef: [f64; 3],
    pub overall_ratio: f32,
    pub posture: Option<PostureState>,
    pub control_mode: Option<ActiveControlMode>,
    pub embarked_in_parent: Option<EntityId>,
}

/// Convert a physical one-way link latency (`ms`) into discrete simulation ticks (`Δt_fixed`),
/// rounding to the nearest micro-step (`< 0.5 * Δt` light-speed LOS RF executes on current tick `0`).
#[inline]
pub const fn one_way_delay_ticks(one_way_ms: u32, fixed_dt_ms: u64) -> u64 {
    if fixed_dt_ms == 0 {
        return 0;
    }
    ((one_way_ms as u64).saturating_add(fixed_dt_ms / 2)) / fixed_dt_ms
}

impl SimWorld {
    /// Read the latest C2-received telemetry report for `entity_id`.
    #[inline]
    pub fn last_c2_report(&self, entity_id: EntityId) -> Option<&FriendlyTelemetryReport> {
        self.last_c2_reports.get(&entity_id)
    }

    /// Read all last-received C2 telemetry reports in deterministic ascending `EntityId` order.
    #[inline]
    pub const fn last_c2_reports(&self) -> &BTreeMap<EntityId, FriendlyTelemetryReport> {
        &self.last_c2_reports
    }

    /// Read all currently in-flight downlink C2 commands in `(arrival_tick, delivery_id)` order.
    #[inline]
    pub const fn in_flight_c2_commands(&self) -> &BTreeMap<InFlightCommandKey, InFlightC2Command> {
        &self.in_flight_c2_commands
    }

    /// True if `entity_id` currently has an operational uplink back to its Faction rear C2
    /// (wired backhaul / non-comms facility, powered `is_c2_anchor`, or wireless `link_state != Lost`).
    pub fn is_entity_c2_uplink_active(&self, entity_id: EntityId) -> bool {
        let Some(&handle) = self.ordered_entities.get(&entity_id) else {
            return false;
        };
        if let Ok(emb) = self.ecs.get::<&EmbarkedInComponent>(handle) {
            return self.is_entity_c2_uplink_active(emb.parent_entity_id);
        }
        let power_intact = self
            .ecs
            .get::<&IntegrityComponent>(handle)
            .map(|int| int.overall_ratio > 0.0 && !int.subsystem_flags.contains(SubsystemMask::POWER))
            .unwrap_or(true);
        if !power_intact {
            return false;
        }
        match self.ecs.get::<&CommsRuntimeComponent>(handle) {
            Ok(comms) => {
                if comms.is_c2_anchor {
                    true
                } else {
                    comms.link_state != LinkState::Lost
                }
            }
            Err(_) => true,
        }
    }

    /// Build a canonicalized truth telemetry snapshot for `entity_id` at `tick`.
    pub(crate) fn build_entity_telemetry_snapshot(
        &self,
        entity_id: EntityId,
        tick: u64,
    ) -> Option<FriendlyTelemetryReport> {
        let &handle = self.ordered_entities.get(&entity_id)?;
        let id = self.ecs.get::<&IdentityComponent>(handle).ok()?;
        let transform = self
            .ecs
            .get::<&TransformComponent>(handle)
            .ok()
            .map(|t| t.transform);
        let vel_ecef = self
            .ecs
            .get::<&KinematicsStateComponent>(handle)
            .ok()
            .map(|k| {
                let v = k.kinematics.vel_ecef();
                [
                    canonicalize_f64(v.x),
                    canonicalize_f64(v.y),
                    canonicalize_f64(v.z),
                ]
            })
            .unwrap_or([0.0, 0.0, 0.0]);
        let overall_ratio = self
            .ecs
            .get::<&IntegrityComponent>(handle)
            .ok()
            .map(|i| canonicalize_f32(i.overall_ratio))
            .unwrap_or(1.0);
        let posture = self
            .ecs
            .get::<&PostureComponent>(handle)
            .ok()
            .map(|p| p.posture);
        let control_mode = self
            .ecs
            .get::<&ControlSlotSet>(handle)
            .ok()
            .and_then(|s| {
                s.slots
                    .values()
                    .find(|slot| slot.drives_kinematics)
                    .or_else(|| s.slots.values().next())
                    .map(|slot| slot.active_mode)
            });
        let embarked_in_parent = self
            .ecs
            .get::<&EmbarkedInComponent>(handle)
            .ok()
            .map(|e| e.parent_entity_id);

        Some(FriendlyTelemetryReport {
            entity_id,
            faction_id: id.faction_id,
            reported_tick: tick,
            transform,
            vel_ecef,
            overall_ratio,
            posture,
            control_mode,
            embarked_in_parent,
        })
    }

    /// Evaluate downlink reachability and one-way propagation delay `(delay_ticks, one_way_ms)`
    /// for a C2 command targeting `target_entity_id`.
    ///
    /// Note: Missing entities or embarked children return `Ok((0, 0))` when checking slot/embark
    /// guards so downstream handlers emit their canonical `EntityNotFound` / `EntityEmbarked` /
    /// `NoCommsComponent` diagnostics without priority inversion.
    pub(crate) fn evaluate_c2_downlink(
        &self,
        target_entity_id: EntityId,
        class: C2CommandClass,
    ) -> Result<(u64, u32), CommandRejectReason> {
        let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
            return Ok((0, 0));
        };
        if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
            return Ok((0, 0));
        }
        let Ok(comms) = self.ecs.get::<&CommsRuntimeComponent>(handle) else {
            return Ok((0, 0));
        };
        let power_intact = self
            .ecs
            .get::<&IntegrityComponent>(handle)
            .map(|int| int.overall_ratio > 0.0 && !int.subsystem_flags.contains(SubsystemMask::POWER))
            .unwrap_or(true);

        if comms.is_c2_anchor {
            if power_intact {
                return Ok((0, 0));
            } else {
                return Err(CommandRejectReason::CommsLinkLost);
            }
        }

        if !power_intact {
            return Err(CommandRejectReason::CommsLinkLost);
        }

        let one_way_ms = match class {
            C2CommandClass::InteractiveTwoWay => {
                if comms.link_state == LinkState::Lost {
                    return Err(CommandRejectReason::CommsLinkLost);
                }
                (comms.rtt_ms / 2).max(1)
            }
            C2CommandClass::TacticalDownlink => {
                if !comms.downlink_rx_available || comms.emcon_level == EmconLevel::Alpha {
                    return Err(CommandRejectReason::CommsLinkLost);
                }
                comms.downlink_one_way_ms
            }
            C2CommandClass::EmconGuard => {
                if !comms.downlink_rx_available {
                    return Err(CommandRejectReason::CommsLinkLost);
                }
                comms.downlink_one_way_ms
            }
        };

        let delay_ticks = one_way_delay_ticks(one_way_ms, self.clock.fixed_dt_ms());
        Ok((delay_ticks, one_way_ms))
    }

    /// Allocate the next monotonic `delivery_id` and enqueue an in-flight C2 command.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn enqueue_in_flight_c2_command(
        &mut self,
        dispatched_tick: u64,
        delay_ticks: u64,
        one_way_latency_ms: u32,
        client_seq: u64,
        source_entity_id: EntityId,
        target_entity_id: EntityId,
        command: KernelCommand,
        pending_events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) -> Result<(), KernelError> {
        let arrival_tick = dispatched_tick
            .checked_add(delay_ticks)
            .ok_or(KernelError::TickOverflow)?;
        let delivery_id = self.next_c2_delivery_id;
        self.next_c2_delivery_id = delivery_id
            .checked_add(1)
            .ok_or(KernelError::OrderIdExhausted)?;

        self.in_flight_c2_commands.insert(
            (arrival_tick, delivery_id),
            InFlightC2Command {
                dispatched_tick,
                arrival_tick,
                delivery_id,
                client_seq,
                source_entity_id,
                target_entity_id,
                command,
            },
        );
        pending_events.push((
            SyncTier::Tactical,
            EventSourceKind::Player,
            FactPayload::CommandDispatched {
                source_entity_id,
                target_entity_id,
                client_seq,
                arrival_tick,
                one_way_latency_ms,
            },
        ));
        Ok(())
    }

    /// Stage 6b: Deliver due in-flight uplink telemetry packets and transmit new post-tick reports
    /// for all entities with active C2 uplink (`INFO_WAR_AND_COMMS.md §3.1.3`).
    pub(crate) fn step_stage_6b_c2_uplink_telemetry(&mut self, tick: u64) -> Result<(), KernelError> {
        // 1. Deliver due in-flight uplink packets arriving at `tick`.
        let due_uplinks = match tick.checked_add(1) {
            Some(next_tick) => {
                let remaining = self.in_flight_uplink_reports.split_off(&(next_tick, 0));
                std::mem::replace(&mut self.in_flight_uplink_reports, remaining)
            }
            None => std::mem::take(&mut self.in_flight_uplink_reports),
        };
        for ((_arr_tick, entity_id), report) in due_uplinks {
            // Drop in-flight uplink bursts if the entity was despawned or its C2 uplink broke mid-flight.
            if self.ordered_entities.contains_key(&entity_id)
                && self.is_entity_c2_uplink_active(entity_id)
            {
                let accept = self
                    .last_c2_reports
                    .get(&entity_id)
                    .is_none_or(|prev| report.reported_tick >= prev.reported_tick);
                if accept {
                    self.last_c2_reports.insert(entity_id, report);
                }
            }
        }

        // 2. Capture post-Stage-6 telemetry for all uplink-active entities.
        let fixed_dt_ms = self.clock.fixed_dt_ms();
        let eids: Vec<EntityId> = self.ordered_entities.keys().copied().collect();
        for eid in eids {
            if !self.is_entity_c2_uplink_active(eid) {
                continue;
            }
            let Some(report) = self.build_entity_telemetry_snapshot(eid, tick) else {
                continue;
            };
            let delay_ticks = self.uplink_delay_ticks_for_entity(eid, fixed_dt_ms);
            if delay_ticks == 0 {
                self.last_c2_reports.insert(eid, report);
            } else {
                let arrival_tick = tick
                    .checked_add(delay_ticks)
                    .ok_or(KernelError::TickOverflow)?;
                self.in_flight_uplink_reports
                    .insert((arrival_tick, eid), report);
            }
        }

        Ok(())
    }

    fn uplink_delay_ticks_for_entity(&self, entity_id: EntityId, fixed_dt_ms: u64) -> u64 {
        let Some(&handle) = self.ordered_entities.get(&entity_id) else {
            return 0;
        };
        if let Ok(emb) = self.ecs.get::<&EmbarkedInComponent>(handle) {
            return self.uplink_delay_ticks_for_entity(emb.parent_entity_id, fixed_dt_ms);
        }
        let Ok(comms) = self.ecs.get::<&CommsRuntimeComponent>(handle) else {
            return 0;
        };
        if comms.is_c2_anchor || comms.link_state == LinkState::Lost {
            0
        } else {
            one_way_delay_ticks((comms.rtt_ms / 2).max(1), fixed_dt_ms)
        }
    }
}

pub(crate) fn validate_restored_c2_transit(
    in_flight_cmds: &BTreeMap<InFlightCommandKey, InFlightC2Command>,
    last_reports: &BTreeMap<EntityId, FriendlyTelemetryReport>,
    in_flight_uplinks: &BTreeMap<InFlightUplinkKey, FriendlyTelemetryReport>,
    valid_entities: &BTreeMap<EntityId, hecs::Entity>,
    next_c2_delivery_id: u64,
    snapshot_tick: u64,
) -> Result<(), KernelError> {
    if next_c2_delivery_id == 0 {
        return Err(KernelError::InvalidSnapshot {
            reason: "next_c2_delivery_id must be >= 1",
        });
    }
    for (&(arr_tick, deliv_id), entry) in in_flight_cmds {
        if arr_tick <= snapshot_tick
            || deliv_id == 0
            || deliv_id >= next_c2_delivery_id
            || entry.arrival_tick != arr_tick
            || entry.delivery_id != deliv_id
            || entry.dispatched_tick > snapshot_tick
        {
            return Err(KernelError::InvalidSnapshot {
                reason: "corrupted InFlightC2Command in WorldSnapshot",
            });
        }
    }
    for (&eid, rep) in last_reports {
        if eid != rep.entity_id
            || !valid_entities.contains_key(&eid)
            || rep.reported_tick > snapshot_tick
            || !rep.overall_ratio.is_finite()
            || !(0.0..=1.0).contains(&rep.overall_ratio)
            || !rep.vel_ecef.iter().all(|v| v.is_finite())
        {
            return Err(KernelError::InvalidSnapshot {
                reason: "corrupted FriendlyTelemetryReport in WorldSnapshot::last_c2_reports",
            });
        }
    }
    for (&(arr_tick, eid), rep) in in_flight_uplinks {
        if arr_tick <= snapshot_tick
            || eid != rep.entity_id
            || !valid_entities.contains_key(&eid)
            || rep.reported_tick > snapshot_tick
            || !rep.overall_ratio.is_finite()
            || !(0.0..=1.0).contains(&rep.overall_ratio)
            || !rep.vel_ecef.iter().all(|v| v.is_finite())
        {
            return Err(KernelError::InvalidSnapshot {
                reason: "corrupted FriendlyTelemetryReport in WorldSnapshot::in_flight_uplink_reports",
            });
        }
    }
    Ok(())
}
