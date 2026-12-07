//! Stage 6 multi-channel effects, abstract trajectories (`TrajectorySpec`), persistent AOE
//! volumes (`ActiveEffectVolume`), `Deploying` blocking, `SubsystemMask` damage, IHL audit, and
//! Layer 1a declarative `BehaviorSpec` rule execution (`DOMAIN_AND_DATA_MODEL.md §3.1–§3.2`,
//! `DYNAMIC_ARCHITECTURE.md §2 Stage 6, §3.5`, Step `1.2d.2`).

use std::collections::{BTreeMap, BTreeSet};

use glam::Quat;
use serde::{Deserialize, Serialize};

use our_schema::{
    ChannelContribution, EffectChannelId, EffectDeliverySpec, FactionId, FalloffCurve, Identifier,
    PostureState, RoEPolicy, RuleAction, RuleTrigger, SpatialVolumeSpec, SubsystemMask,
    TrajectoryProfileKind,
};
use our_spatial::{
    canonicalize_f32, ellipsoid_normal_ecef, within_fov_cone, BoundingSphereEcef, DemTileKey,
    EcefPos, EntityId, MotionIntent, SpaceZoneId,
};

use crate::components::{
    CommsRuntimeComponent, EffectorSlotSet, EmbarkedInComponent, IdentityComponent,
    IntegrityComponent, KinematicsStateComponent, PostureComponent, ResourcePoolSet,
    TransformComponent,
};
use crate::events::{EffectDeliveryKind, EventSourceKind, FactPayload, SyncTier};
use crate::pipeline::{push_command_rejection, CommandRejectReason, RejectedCommand};
use crate::{KernelError, SimWorld};

/// Number of ticks a transient Stage 6 `EM_JAMMING` hit persists before decaying back to `0.0`.
pub const EW_EFFECT_DECAY_TICKS: u32 = 4;

/// Passive decay rate per tick for `PostureComponent.suppression_ratio`.
pub const SUPPRESSION_DECAY_PER_TICK: f32 = 0.02;

/// Spatial aim target supplied to [`crate::KernelCommand::TriggerEffector`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum EffectAimTarget {
    /// Direct 3D WGS84 ECEF coordinate.
    PointEcef(EcefPos),
    /// Per-faction `TrackTable` `track_id` resolved inside shooter's faction picture (`AC-027` safe).
    TrackId(u64),
    /// Direct target `EntityId` (e.g. close friendly logistics supply or direct visual target).
    EntityId(EntityId),
}

pub(crate) struct QueuedEffectorTrigger {
    pub shooter_entity_id: EntityId,
    pub slot_id: Identifier,
    pub aim: EffectAimTarget,
}

/// Active abstract non-classified kinetic trajectory in flight (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrajectoryInstance {
    pub trajectory_id: u64,
    pub source_entity_id: EntityId,
    pub source_faction: FactionId,
    pub slot_id: Identifier,
    pub zone: SpaceZoneId,
    pub profile: TrajectoryProfileKind,
    pub launch_ecef: EcefPos,
    pub target_ecef: EcefPos,
    pub launch_tick: u64,
    pub eta_tick: u64,
    pub cep_m: f32,
    pub max_range_m: f32,
    pub channels: Vec<ChannelContribution>,
}

impl TrajectoryInstance {
    /// Deterministic interpolated ECEF position at `tick` (zero transcendental math).
    pub fn position_at_tick(&self, tick: u64) -> Result<EcefPos, KernelError> {
        let span = self.eta_tick.saturating_sub(self.launch_tick).max(1) as f64;
        let t = ((tick.saturating_sub(self.launch_tick)) as f64 / span).clamp(0.0, 1.0);
        let a = self.launch_ecef.as_dvec3();
        let b = self.target_ecef.as_dvec3();
        let dist_m = a.distance(b);
        let chord = a + (b - a) * t;
        let up = ellipsoid_normal_ecef(EcefPos::from_dvec3(chord)?)?;
        let lift_m = match self.profile {
            TrajectoryProfileKind::StraightLine => 0.0,
            TrajectoryProfileKind::BallisticArc => {
                4.0 * t * (1.0 - t) * (0.15 * dist_m).clamp(40.0, 25_000.0)
            }
            TrajectoryProfileKind::GuidedCruise => {
                4.0 * t * (1.0 - t) * (0.04 * dist_m).clamp(20.0, 1_500.0)
            }
            TrajectoryProfileKind::TerminalDive => {
                let one_minus_t = 1.0 - t;
                6.75 * t * one_minus_t * one_minus_t * (0.12 * dist_m).clamp(30.0, 6_000.0)
            }
        };
        Ok(EcefPos::from_dvec3(chord + up * lift_m)?)
    }
}

/// Active periodic 3D AOE / EW / hazard volume (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActiveEffectVolume {
    pub volume_id: u64,
    pub owner_entity_id: EntityId,
    pub owner_faction: FactionId,
    pub zone: SpaceZoneId,
    pub origin_ecef: EcefPos,
    pub ori_quat: Quat,
    pub geometry: SpatialVolumeSpec,
    pub max_range_m: f32,
    pub channels: Vec<ChannelContribution>,
    pub start_tick: u64,
    pub expire_tick: u64,
    pub pulse_interval_ticks: u32,
    pub next_pulse_tick: u64,
}

impl ActiveEffectVolume {
    #[inline]
    pub fn bounding_radius_m(&self) -> f64 {
        match self.geometry {
            SpatialVolumeSpec::Sphere { radius_m } => radius_m as f64,
            SpatialVolumeSpec::Cylinder {
                radius_m,
                half_height_m,
            } => {
                let r = radius_m as f64;
                let h = half_height_m as f64;
                (r * r + h * h).sqrt()
            }
            SpatialVolumeSpec::ConeSector { range_m, .. } => range_m as f64,
        }
    }

    pub fn contains_point(
        &self,
        pt_zone: SpaceZoneId,
        pt: EcefPos,
    ) -> Result<Option<f64>, KernelError> {
        if pt_zone != self.zone {
            return Ok(None);
        }
        let delta = pt.as_dvec3() - self.origin_ecef.as_dvec3();
        let dist_sq = delta.length_squared();
        match self.geometry {
            SpatialVolumeSpec::Sphere { radius_m } => {
                let r = radius_m as f64;
                if dist_sq <= r * r {
                    Ok(Some(dist_sq.sqrt()))
                } else {
                    Ok(None)
                }
            }
            SpatialVolumeSpec::Cylinder {
                radius_m,
                half_height_m,
            } => {
                let up = ellipsoid_normal_ecef(self.origin_ecef)?;
                let v = delta.dot(up);
                if v.abs() > half_height_m as f64 {
                    return Ok(None);
                }
                let radial_sq = (dist_sq - v * v).max(0.0);
                let r = radius_m as f64;
                if radial_sq <= r * r {
                    Ok(Some(radial_sq.sqrt()))
                } else {
                    Ok(None)
                }
            }
            SpatialVolumeSpec::ConeSector {
                range_m,
                half_angle_rad,
            } => {
                let r = range_m as f64;
                if dist_sq > r * r {
                    return Ok(None);
                }
                let fov = (half_angle_rad * 2.0).min(core::f32::consts::TAU);
                if within_fov_cone(self.ori_quat, delta, fov) {
                    Ok(Some(dist_sq.sqrt()))
                } else {
                    Ok(None)
                }
            }
        }
    }
}

pub(crate) fn validate_restored_effect_state(
    trajectories: &BTreeMap<u64, TrajectoryInstance>,
    volumes: &BTreeMap<u64, ActiveEffectVolume>,
    fired_rules: &BTreeMap<EntityId, BTreeSet<Identifier>>,
    valid_entities: &BTreeMap<EntityId, hecs::Entity>,
    next_effect_id: u64,
    snapshot_tick: u64,
) -> Result<(), KernelError> {
    if next_effect_id == 0 {
        return Err(KernelError::InvalidSnapshot {
            reason: "next_effect_id must be >= 1",
        });
    }
    for (&tid, traj) in trajectories {
        if tid == 0
            || tid != traj.trajectory_id
            || tid >= next_effect_id
            || traj.launch_tick > traj.eta_tick
            || traj.eta_tick < snapshot_tick
            || !traj.cep_m.is_finite()
            || traj.cep_m < 0.0
            || !traj.max_range_m.is_finite()
            || traj.max_range_m <= 0.0
        {
            return Err(KernelError::InvalidSnapshot {
                reason: "corrupted TrajectoryInstance in WorldSnapshot",
            });
        }
    }
    for (&vid, vol) in volumes {
        if vid == 0
            || vid != vol.volume_id
            || vid >= next_effect_id
            || vol.start_tick > vol.expire_tick
            || vol.pulse_interval_ticks == 0
            || !vol.max_range_m.is_finite()
            || vol.max_range_m <= 0.0
            || vol.geometry.validate_and_canonicalize().is_err()
        {
            return Err(KernelError::InvalidSnapshot {
                reason: "corrupted ActiveEffectVolume in WorldSnapshot",
            });
        }
    }
    for eid in fired_rules.keys() {
        if !valid_entities.contains_key(eid) {
            return Err(KernelError::InvalidSnapshot {
                reason: "fired_behavior_rules references missing EntityId",
            });
        }
    }
    Ok(())
}

pub(crate) struct Stage6Outcome {
    pub applied_commands: usize,
    pub rejected_commands: Vec<RejectedCommand>,
    pub missing_dem_tiles: BTreeSet<DemTileKey>,
    pub events: Vec<(SyncTier, EventSourceKind, FactPayload)>,
}

#[inline]
fn eval_falloff(curve: FalloffCurve, dist_m: f64, max_range_m: f64) -> f64 {
    match curve {
        FalloffCurve::Constant => 1.0,
        FalloffCurve::Linear => {
            if max_range_m <= 0.0 {
                0.0
            } else {
                (1.0 - (dist_m / max_range_m)).clamp(0.0, 1.0)
            }
        }
        FalloffCurve::InverseSquare { ref_dist_m } => {
            let ratio = dist_m / (ref_dist_m as f64).max(1e-3);
            1.0 / (1.0 + ratio * ratio)
        }
    }
}

#[inline]
fn default_affected_subsystems(channel: &EffectChannelId) -> SubsystemMask {
    match channel.as_str() {
        EffectChannelId::KINETIC_STRUCTURAL | EffectChannelId::AREA_DENIAL_HAZARD => {
            SubsystemMask::ALL_FIVE
        }
        EffectChannelId::THERMAL_BLAST => SubsystemMask::SENSOR
            .union(SubsystemMask::COMMS)
            .union(SubsystemMask::EFFECTOR)
            .union(SubsystemMask::POWER),
        EffectChannelId::SENSOR_DAZZLE => SubsystemMask::SENSOR,
        EffectChannelId::EM_JAMMING | EffectChannelId::C2_CYBER_DISRUPT => SubsystemMask::COMMS,
        EffectChannelId::MOBILITY_IMPAIR => SubsystemMask::MOBILITY,
        _ => SubsystemMask::NONE,
    }
}

#[inline]
fn is_pure_support_channels(channels: &[ChannelContribution]) -> bool {
    channels
        .iter()
        .all(|c| c.channel().as_str() == EffectChannelId::RESOURCE_SUPPLY)
}

impl SimWorld {
    /// Read-only view of active in-flight kinematic trajectories ordered by `trajectory_id`.
    #[inline]
    pub const fn active_trajectories(&self) -> &BTreeMap<u64, TrajectoryInstance> {
        &self.active_trajectories
    }

    /// Read-only view of active persistent effect volumes ordered by `volume_id`.
    #[inline]
    pub const fn active_effect_volumes(&self) -> &BTreeMap<u64, ActiveEffectVolume> {
        &self.active_effect_volumes
    }

    /// Execute Stage 6:
    /// 1. Decay passive suppression & transient EW jamming timers;
    /// 2. Arbitrate queued `TriggerEffector` commands against Stage 4/5 state & `Deploying` guards;
    /// 3. Advance `TrajectoryInstance` flights & detonate arrived warheads;
    /// 4. Pulse & expire `ActiveEffectVolume` persistent fields;
    /// 5. Evaluate Layer 1a `BehaviorSpec` declarative rules (`RuleTrigger -> RuleAction`).
    pub(crate) fn evaluate_stage_6_effects_and_rules(
        &mut self,
        tick: u64,
        trigger_cmds: Vec<((u64, EntityId), QueuedEffectorTrigger)>,
    ) -> Result<Stage6Outcome, KernelError> {
        let sim_time_sec = (tick as f64) * self.clock.fixed_dt_sec();
        let mut applied_commands = 0usize;
        let mut rejected_commands = Vec::new();
        let mut missing_dem_tiles = BTreeSet::new();
        let mut events = Vec::new();

        // 6a. Passive suppression decay & transient EW pulse timeout across sorted entities:
        for &handle in self.ordered_entities.values() {
            if let Ok(mut posture) = self.ecs.get::<&mut PostureComponent>(handle) {
                if posture.suppression_ratio > 0.0 {
                    posture.suppression_ratio = canonicalize_f32(
                        (posture.suppression_ratio - SUPPRESSION_DECAY_PER_TICK).max(0.0),
                    );
                }
            }
            if let Ok(mut comms) = self.ecs.get::<&mut CommsRuntimeComponent>(handle) {
                if comms.ew_jamming_ticks_remaining > 0 {
                    comms.ew_jamming_ticks_remaining -= 1;
                    if comms.ew_jamming_ticks_remaining == 0 {
                        comms.ew_jamming_ratio = 0.0;
                    }
                }
            }
        }

        // 6b. Arbitrate queued TriggerEffector activations in canonical `(client_seq, source_entity_id)` order:
        for ((client_seq, source_entity_id), cmd) in trigger_cmds {
            self.process_queued_trigger(
                tick,
                sim_time_sec,
                client_seq,
                source_entity_id,
                cmd,
                &mut applied_commands,
                &mut rejected_commands,
                &mut missing_dem_tiles,
                &mut events,
            )?;
        }

        // 6c. Advance in-flight TrajectoryInstances and detonate arrived impacts:
        let arrived_ids: Vec<u64> = self
            .active_trajectories
            .iter()
            .filter_map(|(&tid, tr)| if tick >= tr.eta_tick { Some(tid) } else { None })
            .collect();
        for tid in arrived_ids {
            if let Some(traj) = self.active_trajectories.remove(&tid) {
                let impact_radius = (traj.cep_m as f64).max(30.0);
                let sphere = BoundingSphereEcef::try_new(
                    traj.zone,
                    traj.target_ecef,
                    impact_radius,
                )?;
                let mut impacted_count = 0u32;
                let candidates = self.spatial_index.query_sphere(&sphere);
                for tgt_eid in candidates {
                    if tgt_eid == traj.source_entity_id && is_pure_support_channels(&traj.channels)
                    {
                        continue;
                    }
                    let Some(&tgt_h) = self.ordered_entities.get(&tgt_eid) else {
                        continue;
                    };
                    let Ok(tgt_tf) = self.ecs.get::<&TransformComponent>(tgt_h) else {
                        continue;
                    };
                    let tgt_pos = tgt_tf.transform.pos_ecef();
                    drop(tgt_tf);
                    let dist_m = traj.target_ecef.distance_m(tgt_pos);
                    if dist_m <= impact_radius {
                        let applied = self.apply_channels_to_target(
                            traj.source_entity_id,
                            tgt_eid,
                            &traj.channels,
                            dist_m,
                            impact_radius,
                            &mut events,
                        )?;
                        if applied {
                            impacted_count += 1;
                        }
                    }
                }
                events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Rule,
                    FactPayload::TrajectoryImpacted {
                        trajectory_id: tid,
                        source_entity_id: traj.source_entity_id,
                        impacted_targets: impacted_count,
                    },
                ));
            }
        }

        // 6d. Pulse & expire ActiveEffectVolumes in ascending volume_id order:
        let volume_ids: Vec<u64> = self.active_effect_volumes.keys().copied().collect();
        for vid in volume_ids {
            let mut should_pulse = false;
            let mut should_expire = false;
            let (vol_zone, vol_origin, vol_radius) = {
                let vol = self
                    .active_effect_volumes
                    .get_mut(&vid)
                    .expect("volume id iterated from keys");
                if tick >= vol.next_pulse_tick && tick < vol.expire_tick {
                    should_pulse = true;
                    vol.next_pulse_tick = tick.saturating_add(vol.pulse_interval_ticks as u64);
                }
                if tick.saturating_add(1) >= vol.expire_tick {
                    should_expire = true;
                }
                (vol.zone, vol.origin_ecef, vol.bounding_radius_m())
            };

            if should_pulse {
                let sphere = BoundingSphereEcef::try_new(vol_zone, vol_origin, vol_radius)?;
                let candidates = self.spatial_index.query_sphere(&sphere);
                let vol = self.active_effect_volumes[&vid].clone();
                for tgt_eid in candidates {
                    if tgt_eid == vol.owner_entity_id {
                        continue;
                    }
                    let Some(&tgt_h) = self.ordered_entities.get(&tgt_eid) else {
                        continue;
                    };
                    let Ok(tgt_tf) = self.ecs.get::<&TransformComponent>(tgt_h) else {
                        continue;
                    };
                    let tgt_zone = tgt_tf.transform.space_zone();
                    let tgt_pos = tgt_tf.transform.pos_ecef();
                    drop(tgt_tf);
                    if let Some(dist_m) = vol.contains_point(tgt_zone, tgt_pos)? {
                        self.apply_channels_to_target(
                            vol.owner_entity_id,
                            tgt_eid,
                            &vol.channels,
                            dist_m,
                            vol_radius.max(1.0),
                            &mut events,
                        )?;
                    }
                }
            }

            if should_expire {
                self.active_effect_volumes.remove(&vid);
                events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Rule,
                    FactPayload::EffectVolumeExpired { volume_id: vid },
                ));
            }
        }

        // 6e. Layer 1a Declarative BehaviorSpec Rules in ascending EntityId order:
        self.evaluate_declarative_behavior_rules(&mut events);

        Ok(Stage6Outcome {
            applied_commands,
            rejected_commands,
            missing_dem_tiles,
            events,
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn process_queued_trigger(
        &mut self,
        tick: u64,
        sim_time_sec: f64,
        client_seq: u64,
        source_entity_id: EntityId,
        cmd: QueuedEffectorTrigger,
        applied_commands: &mut usize,
        rejected_commands: &mut Vec<RejectedCommand>,
        missing_dem_tiles: &mut BTreeSet<DemTileKey>,
        events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) -> Result<(), KernelError> {
        let shooter_id = cmd.shooter_entity_id;
        let Some(&shooter_h) = self.ordered_entities.get(&shooter_id) else {
            push_command_rejection(
                client_seq,
                source_entity_id,
                shooter_id,
                CommandRejectReason::EntityNotFound,
                rejected_commands,
                events,
            );
            return Ok(());
        };
        if self.ecs.get::<&EmbarkedInComponent>(shooter_h).is_ok() {
            push_command_rejection(
                client_seq,
                source_entity_id,
                shooter_id,
                CommandRejectReason::EntityEmbarked,
                rejected_commands,
                events,
            );
            return Ok(());
        }
        if self
            .ecs
            .get::<&PostureComponent>(shooter_h)
            .is_ok_and(|p| p.posture == PostureState::Deploying)
        {
            push_command_rejection(
                client_seq,
                source_entity_id,
                shooter_id,
                CommandRejectReason::DeployingInProgress,
                rejected_commands,
                events,
            );
            return Ok(());
        }
        if let Ok(int) = self.ecs.get::<&IntegrityComponent>(shooter_h) {
            if int.overall_ratio <= 0.0
                || int.subsystem_flags.contains(SubsystemMask::POWER)
                || int.subsystem_flags.contains(SubsystemMask::EFFECTOR)
            {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::SubsystemImpaired,
                    rejected_commands,
                    events,
                );
                return Ok(());
            }
        }

        let (shooter_faction, shooter_roe) = {
            let id_comp = self.ecs.get::<&IdentityComponent>(shooter_h).map_err(|_| {
                KernelError::CorruptEntityState {
                    entity_id: shooter_id,
                    reason: "missing mandatory IdentityComponent in Stage 6",
                }
            })?;
            (id_comp.faction_id, id_comp.roe)
        };
        let (shooter_zone, shooter_pos, shooter_ori) = {
            let Ok(tf) = self.ecs.get::<&TransformComponent>(shooter_h) else {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::OutOfRangeOrFov,
                    rejected_commands,
                    events,
                );
                return Ok(());
            };
            (
                tf.transform.space_zone(),
                tf.transform.pos_ecef(),
                tf.transform.ori_quat(),
            )
        };

        // Locate effector slot & pre-check cooldown + resource balance (without mutating yet):
        let (slot_idx, slot_spec) = {
            let Ok(eff_set) = self.ecs.get::<&EffectorSlotSet>(shooter_h) else {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::EffectorSlotNotFound,
                    rejected_commands,
                    events,
                );
                return Ok(());
            };
            let Some((idx, slot)) = eff_set
                .slots
                .iter()
                .enumerate()
                .find(|(_, s)| s.spec.slot_id() == &cmd.slot_id)
            else {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::EffectorSlotNotFound,
                    rejected_commands,
                    events,
                );
                return Ok(());
            };
            if slot.cooldown_remaining_ticks > 0 {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::EffectorOnCooldown,
                    rejected_commands,
                    events,
                );
                return Ok(());
            }
            (idx, slot.spec.clone())
        };

        let pure_support = is_pure_support_channels(slot_spec.channels());
        if !pure_support && shooter_roe == RoEPolicy::WeaponsHold {
            push_command_rejection(
                client_seq,
                source_entity_id,
                shooter_id,
                CommandRejectReason::RoeWeaponsHold,
                rejected_commands,
                events,
            );
            return Ok(());
        }

        if let Some(cost) = slot_spec.cost_per_use() {
            let has_res = self
                .ecs
                .get::<&ResourcePoolSet>(shooter_h)
                .ok()
                .and_then(|pools| pools.pools.get(cost.resource_id()).map(|p| p.current))
                .is_some_and(|cur| cur + 1e-6 >= cost.amount());
            if !has_res {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::InsufficientResource,
                    rejected_commands,
                    events,
                );
                return Ok(());
            }
        }

        // Resolve AimTarget cleanly (TrackId stays isolated to shooter_faction's TrackTable!):
        let (aim_zone, aim_pos, explicit_target_eid) = match cmd.aim {
            EffectAimTarget::PointEcef(pos) => (shooter_zone, pos, None),
            EffectAimTarget::TrackId(tid) => {
                let Some(rec) = self
                    .track_tables
                    .get(&shooter_faction)
                    .and_then(|tbl| tbl.tracks.get(&tid))
                else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        shooter_id,
                        CommandRejectReason::TrackNotFound,
                        rejected_commands,
                        events,
                    );
                    return Ok(());
                };
                (
                    rec.est_transform.space_zone(),
                    rec.est_transform.pos_ecef(),
                    Some(rec.truth_entity_id),
                )
            }
            EffectAimTarget::EntityId(tgt_eid) => {
                let Some(&tgt_h) = self.ordered_entities.get(&tgt_eid) else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        tgt_eid,
                        CommandRejectReason::EntityNotFound,
                        rejected_commands,
                        events,
                    );
                    return Ok(());
                };
                if self.ecs.get::<&EmbarkedInComponent>(tgt_h).is_ok() {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        tgt_eid,
                        CommandRejectReason::EntityEmbarked,
                        rejected_commands,
                        events,
                    );
                    return Ok(());
                }
                let Ok(tgt_tf) = self.ecs.get::<&TransformComponent>(tgt_h) else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        tgt_eid,
                        CommandRejectReason::OutOfRangeOrFov,
                        rejected_commands,
                        events,
                    );
                    return Ok(());
                };
                (
                    tgt_tf.transform.space_zone(),
                    tgt_tf.transform.pos_ecef(),
                    Some(tgt_eid),
                )
            }
        };

        if aim_zone != shooter_zone {
            push_command_rejection(
                client_seq,
                source_entity_id,
                shooter_id,
                CommandRejectReason::OutOfRangeOrFov,
                rejected_commands,
                events,
            );
            return Ok(());
        }

        let delta = aim_pos.as_dvec3() - shooter_pos.as_dvec3();
        let dist_m = delta.length();
        let cov = slot_spec.coverage();
        if dist_m < (cov.min_range_m() as f64)
            || dist_m > (cov.max_range_m() as f64)
            || !within_fov_cone(shooter_ori, delta, cov.sector_fov_rad())
        {
            push_command_rejection(
                client_seq,
                source_entity_id,
                shooter_id,
                CommandRejectReason::OutOfRangeOrFov,
                rejected_commands,
                events,
            );
            return Ok(());
        }

        // All validation passed: consume resource cost & arm cooldown atomically!
        if let Some(cost) = slot_spec.cost_per_use() {
            if let Ok(mut pools) = self.ecs.get::<&mut ResourcePoolSet>(shooter_h) {
                if let Some(pool) = pools.pools.get_mut(cost.resource_id()) {
                    pool.current = canonicalize_f32((pool.current - cost.amount()).max(0.0));
                }
            }
        }
        if let Ok(mut eff_set) = self.ecs.get::<&mut EffectorSlotSet>(shooter_h) {
            if let Some(slot) = eff_set.slots.get_mut(slot_idx) {
                slot.cooldown_remaining_ticks = slot_spec.cooldown_ticks();
            }
        }

        *applied_commands += 1;
        events.push((
            SyncTier::Tactical,
            EventSourceKind::Player,
            FactPayload::EffectorTriggered {
                shooter_entity_id: shooter_id,
                slot_id: cmd.slot_id.clone(),
                delivery_kind: match slot_spec.delivery() {
                    EffectDeliverySpec::DirectLine => EffectDeliveryKind::DirectLine,
                    EffectDeliverySpec::Trajectory { .. } => EffectDeliveryKind::Trajectory,
                    EffectDeliverySpec::PersistentVolume { .. } => {
                        EffectDeliveryKind::PersistentVolume
                    }
                },
            },
        ));

        match slot_spec.delivery() {
            EffectDeliverySpec::DirectLine => {
                let los = self.env.query_los(
                    shooter_zone,
                    shooter_pos,
                    aim_zone,
                    aim_pos,
                    sim_time_sec,
                )?;
                if let Some(tile) = los.first_missing_tile {
                    missing_dem_tiles.insert(tile);
                }
                if los.clear {
                    let target_eid_opt = if let Some(eid) = explicit_target_eid {
                        Some(eid)
                    } else {
                        let sphere =
                            BoundingSphereEcef::try_new(aim_zone, aim_pos, 30.0)?;
                        self.spatial_index
                            .query_sphere(&sphere)
                            .into_iter()
                            .find(|&id| id != shooter_id)
                    };
                    if let Some(tgt_eid) = target_eid_opt {
                        self.apply_channels_to_target(
                            shooter_id,
                            tgt_eid,
                            slot_spec.channels(),
                            dist_m,
                            cov.max_range_m() as f64,
                            events,
                        )?;
                    }
                }
            }
            EffectDeliverySpec::Trajectory {
                profile,
                cruise_speed_mps,
                cep_m,
            } => {
                let dt_sec = self.clock.fixed_dt_sec();
                let flight_ticks =
                    ((dist_m / (cruise_speed_mps as f64) / dt_sec).ceil() as u64).max(1);
                let traj_id = self.allocate_effect_id()?;
                self.active_trajectories.insert(
                    traj_id,
                    TrajectoryInstance {
                        trajectory_id: traj_id,
                        source_entity_id: shooter_id,
                        source_faction: shooter_faction,
                        slot_id: cmd.slot_id,
                        zone: shooter_zone,
                        profile,
                        launch_ecef: shooter_pos,
                        target_ecef: aim_pos,
                        launch_tick: tick,
                        eta_tick: tick.saturating_add(flight_ticks),
                        cep_m,
                        max_range_m: cov.max_range_m(),
                        channels: slot_spec.channels().to_vec(),
                    },
                );
            }
            EffectDeliverySpec::PersistentVolume {
                geometry,
                duration_ticks,
                pulse_interval_ticks,
            } => {
                let vol_id = self.allocate_effect_id()?;
                self.active_effect_volumes.insert(
                    vol_id,
                    ActiveEffectVolume {
                        volume_id: vol_id,
                        owner_entity_id: shooter_id,
                        owner_faction: shooter_faction,
                        zone: aim_zone,
                        origin_ecef: aim_pos,
                        ori_quat: shooter_ori,
                        geometry,
                        max_range_m: cov.max_range_m(),
                        channels: slot_spec.channels().to_vec(),
                        start_tick: tick,
                        expire_tick: tick.saturating_add(duration_ticks as u64),
                        pulse_interval_ticks,
                        next_pulse_tick: tick, // First pulse fires immediately on launch tick!
                    },
                );
            }
        }

        Ok(())
    }

    fn apply_channels_to_target(
        &mut self,
        source_entity_id: EntityId,
        target_entity_id: EntityId,
        channels: &[ChannelContribution],
        dist_m: f64,
        max_range_m: f64,
        events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) -> Result<bool, KernelError> {
        let Some(&tgt_h) = self.ordered_entities.get(&target_entity_id) else {
            return Ok(false);
        };
        if self.ecs.get::<&EmbarkedInComponent>(tgt_h).is_ok() {
            return Ok(false);
        }
        let (tgt_template_hash, tgt_protected) = {
            let Ok(id_comp) = self.ecs.get::<&IdentityComponent>(tgt_h) else {
                return Ok(false);
            };
            (id_comp.template_hash, id_comp.protected_tag)
        };
        let resistance_profile = self
            .catalog
            .get_template_by_hash(&tgt_template_hash)
            .and_then(|t| t.components().integrity())
            .map(|i| i.resistance_profile().clone())
            .unwrap_or_default();

        let pure_support = is_pure_support_channels(channels);
        if !pure_support && tgt_protected.is_protected() {
            events.push((
                SyncTier::Strategic,
                EventSourceKind::Rule,
                FactPayload::IhlAuditAlert {
                    source_entity_id,
                    target_entity_id,
                    protected_status: tgt_protected,
                },
            ));
        }

        let mut total_suppression_delta = 0.0_f64;
        let mut any_effect_applied = false;

        for contrib in channels {
            let falloff = eval_falloff(contrib.falloff(), dist_m, max_range_m);
            if falloff <= 0.0 {
                continue;
            }
            let channel = contrib.channel();
            let res = resistance_profile.get(channel);
            let vuln = res.map_or(1.0_f64, |r| r.vulnerability_mult() as f64);
            let impair_thresh = res.map_or(0.50_f32, |r| r.subsystem_impair_threshold());
            let mapped_subsystems =
                res.map_or_else(|| default_affected_subsystems(channel), |r| r.affected_subsystems());
            let eff_mag = (contrib.base_magnitude() as f64) * falloff * vuln;
            if eff_mag <= 0.0 {
                continue;
            }
            any_effect_applied = true;

            match channel.as_str() {
                EffectChannelId::KINETIC_STRUCTURAL
                | EffectChannelId::THERMAL_BLAST
                | EffectChannelId::AREA_DENIAL_HAZARD => {
                    if let Ok(mut int) = self.ecs.get::<&mut IntegrityComponent>(tgt_h) {
                        let prev_ratio = int.overall_ratio;
                        let prev_flags = int.subsystem_flags;
                        let cur_hp = (int.overall_ratio as f64) * (int.max_structural_hp as f64);
                        let new_hp = (cur_hp - eff_mag).max(0.0);
                        int.overall_ratio =
                            canonicalize_f32((new_hp / (int.max_structural_hp as f64)) as f32);
                        if int.overall_ratio <= 0.0 {
                            int.subsystem_flags = SubsystemMask::ALL_FIVE;
                        } else if int.overall_ratio <= impair_thresh {
                            int.subsystem_flags = int.subsystem_flags.union(mapped_subsystems);
                        }
                        total_suppression_delta +=
                            (eff_mag / (int.max_structural_hp as f64).max(1.0)).clamp(0.05, 0.50);
                        if (int.overall_ratio - prev_ratio).abs() > 1e-6
                            || int.subsystem_flags != prev_flags
                        {
                            events.push((
                                SyncTier::Tactical,
                                EventSourceKind::Rule,
                                FactPayload::EntityDamaged {
                                    target_entity_id,
                                    channel: channel.clone(),
                                    overall_ratio_milli: (int.overall_ratio * 1000.0).round()
                                        as u16,
                                    subsystem_flags: int.subsystem_flags,
                                },
                            ));
                        }
                    }
                }
                EffectChannelId::EM_JAMMING => {
                    let jam = (eff_mag as f32).clamp(0.0, 1.0);
                    if let Ok(mut comms) = self.ecs.get::<&mut CommsRuntimeComponent>(tgt_h) {
                        comms.ew_jamming_ratio =
                            canonicalize_f32(comms.ew_jamming_ratio.max(jam));
                        comms.ew_jamming_ticks_remaining = EW_EFFECT_DECAY_TICKS;
                    }
                    total_suppression_delta += (jam as f64) * 0.25;
                }
                EffectChannelId::SENSOR_DAZZLE
                | EffectChannelId::C2_CYBER_DISRUPT
                | EffectChannelId::MOBILITY_IMPAIR => {
                    if let Ok(mut int) = self.ecs.get::<&mut IntegrityComponent>(tgt_h) {
                        let prev_flags = int.subsystem_flags;
                        if (eff_mag as f32) >= impair_thresh {
                            int.subsystem_flags = int.subsystem_flags.union(mapped_subsystems);
                        }
                        if int.subsystem_flags != prev_flags {
                            events.push((
                                SyncTier::Tactical,
                                EventSourceKind::Rule,
                                FactPayload::EntityDamaged {
                                    target_entity_id,
                                    channel: channel.clone(),
                                    overall_ratio_milli: (int.overall_ratio * 1000.0).round()
                                        as u16,
                                    subsystem_flags: int.subsystem_flags,
                                },
                            ));
                        }
                    }
                    total_suppression_delta += (eff_mag * 0.30).clamp(0.05, 0.45);
                }
                EffectChannelId::RESOURCE_SUPPLY => {
                    let supply = (contrib.base_magnitude() as f64) * falloff;
                    if let Ok(mut pools) = self.ecs.get::<&mut ResourcePoolSet>(tgt_h) {
                        for pool in pools.pools.values_mut() {
                            pool.current = canonicalize_f32(
                                (pool.current + supply as f32).clamp(0.0, pool.max),
                            );
                        }
                    }
                    if let Ok(mut int) = self.ecs.get::<&mut IntegrityComponent>(tgt_h) {
                        if int.overall_ratio > 0.0 {
                            if int.overall_ratio < 1.0 {
                                let heal_ratio =
                                    (supply * 0.25) / (int.max_structural_hp as f64).max(1.0);
                                int.overall_ratio = canonicalize_f32(
                                    ((int.overall_ratio as f64 + heal_ratio).min(1.0)) as f32,
                                );
                            }
                            if int.overall_ratio > 0.75 {
                                int.subsystem_flags = SubsystemMask::NONE;
                            }
                        }
                    }
                }
                _ => {
                    // Custom user-defined channel from M2 Schema: map cleanly via ResistanceMapping!
                    if let Ok(mut int) = self.ecs.get::<&mut IntegrityComponent>(tgt_h) {
                        let cur_hp = (int.overall_ratio as f64) * (int.max_structural_hp as f64);
                        let new_hp = (cur_hp - eff_mag).max(0.0);
                        int.overall_ratio =
                            canonicalize_f32((new_hp / (int.max_structural_hp as f64)) as f32);
                        if int.overall_ratio <= impair_thresh {
                            int.subsystem_flags = int.subsystem_flags.union(mapped_subsystems);
                        }
                        events.push((
                            SyncTier::Tactical,
                            EventSourceKind::Rule,
                            FactPayload::EntityDamaged {
                                target_entity_id,
                                channel: channel.clone(),
                                overall_ratio_milli: (int.overall_ratio * 1000.0).round() as u16,
                                subsystem_flags: int.subsystem_flags,
                            },
                        ));
                    }
                }
            }
        }

        if total_suppression_delta > 0.0 {
            if let Ok(mut posture) = self.ecs.get::<&mut PostureComponent>(tgt_h) {
                posture.suppression_ratio = canonicalize_f32(
                    (posture.suppression_ratio + total_suppression_delta as f32).clamp(0.0, 1.0),
                );
            }
        }

        Ok(any_effect_applied)
    }

    fn evaluate_declarative_behavior_rules(
        &mut self,
        events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) {
        let entity_ids: Vec<EntityId> = self.ordered_entities.keys().copied().collect();
        for entity_id in entity_ids {
            let handle = self.ordered_entities[&entity_id];
            if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
                continue;
            }
            let template_hash = {
                let Ok(id_comp) = self.ecs.get::<&IdentityComponent>(handle) else {
                    continue;
                };
                id_comp.template_hash
            };
            let Some(rules) = self
                .catalog
                .get_template_by_hash(&template_hash)
                .map(|t| t.behavior_spec().rules().to_vec())
            else {
                continue;
            };
            if rules.is_empty() {
                continue;
            }

            for rule in rules {
                let triggered = match &rule.trigger {
                    RuleTrigger::ResourceRatioBelow {
                        resource_id,
                        threshold_ratio,
                    } => self
                        .ecs
                        .get::<&ResourcePoolSet>(handle)
                        .ok()
                        .and_then(|pools| pools.pools.get(resource_id).map(|p| p.current / p.max))
                        .is_some_and(|ratio| ratio < *threshold_ratio),
                    RuleTrigger::StructuralRatioBelow { threshold_ratio } => self
                        .ecs
                        .get::<&IntegrityComponent>(handle)
                        .is_ok_and(|int| int.overall_ratio < *threshold_ratio),
                    RuleTrigger::CommsLostTicksExceed { ticks } => self
                        .ecs
                        .get::<&CommsRuntimeComponent>(handle)
                        .is_ok_and(|c| c.comms_lost_ticks > *ticks),
                };

                if !triggered {
                    if let Some(fired) = self.fired_behavior_rules.get_mut(&entity_id) {
                        fired.remove(&rule.rule_id);
                        if fired.is_empty() {
                            self.fired_behavior_rules.remove(&entity_id);
                        }
                    }
                    continue;
                }

                let newly_fired = self
                    .fired_behavior_rules
                    .entry(entity_id)
                    .or_default()
                    .insert(rule.rule_id.clone());
                if !newly_fired {
                    continue;
                }

                match rule.action {
                    RuleAction::ReturnToBase => {
                        if let Ok(mut kin) = self.ecs.get::<&mut KinematicsStateComponent>(handle) {
                            kin.intent = MotionIntent::HOLD_ZERO;
                        }
                        if let Ok(mut post) = self.ecs.get::<&mut PostureComponent>(handle) {
                            post.posture = PostureState::Transit;
                            post.deploy_remaining_ticks = 0;
                        }
                    }
                    RuleAction::SwitchPosture { posture } => {
                        let deploy_ticks = if posture == PostureState::Deploying {
                            self.catalog
                                .get_template_by_hash(&template_hash)
                                .and_then(|t| t.components().posture())
                                .map_or(0, |p| p.deploy_transition_ticks())
                        } else {
                            0
                        };
                        if let Ok(mut post) = self.ecs.get::<&mut PostureComponent>(handle) {
                            let prev = post.posture;
                            post.posture = posture;
                            post.deploy_remaining_ticks = deploy_ticks;
                            events.push((
                                SyncTier::Tactical,
                                EventSourceKind::Rule,
                                FactPayload::PostureChanged {
                                    entity_id,
                                    previous: prev,
                                    current: posture,
                                    deploy_remaining_ticks: deploy_ticks,
                                },
                            ));
                        }
                    }
                    RuleAction::SwitchEmcon { level } => {
                        if let Ok(mut comms) = self.ecs.get::<&mut CommsRuntimeComponent>(handle) {
                            comms.emcon_level = level;
                        }
                    }
                    RuleAction::SwitchRoE { roe } => {
                        if let Ok(mut id_comp) = self.ecs.get::<&mut IdentityComponent>(handle) {
                            id_comp.roe = roe;
                        }
                    }
                }

                events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Rule,
                    FactPayload::DeclarativeRuleTriggered {
                        entity_id,
                        rule_id: rule.rule_id,
                    },
                ));
            }
        }
    }
}
