//! Dynamic carrier / mothership embarkation, launch & recovery (`EmbarkControlCmd`,
//! `CarrierBayComponent`, `EmbarkedInComponent`, `DOMAIN_AND_DATA_MODEL.md §3.1`,
//! `ROADMAP.md §1.2d`, Step `1.2d.3`).

use glam::{DVec3, Vec3};

use our_schema::SubsystemMask;
use our_spatial::{
    canonicalize_f64, ecef_to_lla, ellipsoid_normal_ecef, lla_to_ecef, EcefPos, EntityId,
    LlaCoord, MobilityDomain, MotionIntent, TransformEcef,
};

use crate::components::{
    ActiveControlMode, CarrierBayComponent, ControlSlotSet, EmbarkedInComponent, IdentityComponent,
    IntegrityComponent, KinematicsStateComponent, TaskOrderComponent, TransformComponent,
};
use crate::events::{ControlFallbackReason, EventSourceKind, FactPayload, SyncTier};
use crate::pipeline::{push_command_rejection, CommandRejectReason, RejectedCommand};
use crate::{KernelError, SimWorld};

/// Maximum 3D ECEF separation (`m`) within which an autonomous child may dock/recover into a carrier bay.
pub const DEFAULT_EMBARK_RECOVERY_RANGE_M: f64 = 250.0;

impl SimWorld {
    /// Execute Stage 1 `KernelCommand::EmbarkControl` (`launch = true` releases an embarked child
    /// from carrier bay into world space; `launch = false` recovers a nearby child back aboard).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn apply_embark_control(
        &mut self,
        tick: u64,
        carrier_entity_id: EntityId,
        child_entity_id: EntityId,
        launch: bool,
        client_seq: u64,
        source_entity_id: EntityId,
        applied_commands: &mut usize,
        rejected_commands: &mut Vec<RejectedCommand>,
        pending_events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) -> Result<(), KernelError> {
        let sim_time_sec = (tick as f64) * self.clock.fixed_dt_sec();
        if carrier_entity_id == child_entity_id {
            push_command_rejection(
                client_seq,
                source_entity_id,
                carrier_entity_id,
                CommandRejectReason::InvalidMissionOrder,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        }

        let Some(&carrier_h) = self.ordered_entities.get(&carrier_entity_id) else {
            push_command_rejection(
                client_seq,
                source_entity_id,
                carrier_entity_id,
                CommandRejectReason::EntityNotFound,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        };
        let Some(&child_h) = self.ordered_entities.get(&child_entity_id) else {
            push_command_rejection(
                client_seq,
                source_entity_id,
                child_entity_id,
                CommandRejectReason::EntityNotFound,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        };

        if self.ecs.get::<&EmbarkedInComponent>(carrier_h).is_ok() {
            push_command_rejection(
                client_seq,
                source_entity_id,
                carrier_entity_id,
                CommandRejectReason::EntityEmbarked,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        }
        if self.ecs.get::<&IntegrityComponent>(carrier_h).is_ok_and(|int| {
            int.overall_ratio <= 0.0 || int.subsystem_flags.contains(SubsystemMask::POWER)
        }) {
            push_command_rejection(
                client_seq,
                source_entity_id,
                carrier_entity_id,
                CommandRejectReason::SubsystemImpaired,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        }

        let (carrier_tpl_hash, carrier_faction) = {
            let id = self.ecs.get::<&IdentityComponent>(carrier_h).map_err(|_| {
                KernelError::CorruptEntityState {
                    entity_id: carrier_entity_id,
                    reason: "missing mandatory IdentityComponent on carrier",
                }
            })?;
            (id.template_hash, id.faction_id)
        };
        let child_faction = self
            .ecs
            .get::<&IdentityComponent>(child_h)
            .map_err(|_| KernelError::CorruptEntityState {
                entity_id: child_entity_id,
                reason: "missing mandatory IdentityComponent on child",
            })?
            .faction_id;

        if child_faction != carrier_faction {
            push_command_rejection(
                client_seq,
                source_entity_id,
                child_entity_id,
                CommandRejectReason::CrossFactionCommand,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        }

        let Some(bay_spec) = self
            .catalog
            .get_template_by_hash(&carrier_tpl_hash)
            .and_then(|t| t.components().carrier_bay().cloned())
        else {
            push_command_rejection(
                client_seq,
                source_entity_id,
                carrier_entity_id,
                CommandRejectReason::NoCarrierBay,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        };
        if self.ecs.get::<&CarrierBayComponent>(carrier_h).is_err() {
            push_command_rejection(
                client_seq,
                source_entity_id,
                carrier_entity_id,
                CommandRejectReason::NoCarrierBay,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        }
        let Ok(carrier_tf) = self.ecs.get::<&TransformComponent>(carrier_h).map(|t| t.transform) else {
            push_command_rejection(
                client_seq,
                source_entity_id,
                carrier_entity_id,
                CommandRejectReason::OutOfRangeOrFov,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        };

        if launch {
            let currently_aboard = self
                .ecs
                .get::<&EmbarkedInComponent>(child_h)
                .ok()
                .is_some_and(|e| e.parent_entity_id == carrier_entity_id);
            if !currently_aboard {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    child_entity_id,
                    CommandRejectReason::NotEmbarkedInCarrier,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            }

            let child_domain = self
                .ecs
                .get::<&KinematicsStateComponent>(child_h)
                .ok()
                .map(|k| k.kinematics.domain());

            let carrier_pos = carrier_tf.pos_ecef();
            let carrier_ori = carrier_tf.ori_quat();
            let carrier_zone = carrier_tf.space_zone();
            let up = ellipsoid_normal_ecef(carrier_pos)?;
            let fwd3 = carrier_ori * Vec3::X;
            let fwd = DVec3::new(fwd3.x as f64, fwd3.y as f64, fwd3.z as f64);
            let fwd_proj = fwd - up * fwd.dot(up);
            let fwd_h = if fwd_proj.length_squared() > 1e-9 {
                fwd_proj.normalize()
            } else {
                DVec3::Y.cross(up).normalize()
            };

            let release_raw = EcefPos::from_dvec3(carrier_pos.as_dvec3() + fwd_h * 15.0)?;
            let release_pos = if let Some(domain) = child_domain {
                let lla = ecef_to_lla(release_raw)?;
                let sample = self.env.query_env(carrier_zone, release_raw, sim_time_sec)?;
                let desired_alt = match domain {
                    MobilityDomain::Air => lla.alt_m() + 20.0,
                    MobilityDomain::Subsurface => lla.alt_m() - 12.0,
                    MobilityDomain::Surface | MobilityDomain::Ground => lla.alt_m(),
                    MobilityDomain::Space => lla.alt_m() + 100.0,
                };
                let final_alt = sample.clamp_altitude_for_domain(domain, desired_alt);
                lla_to_ecef(LlaCoord::from_radians(lla.lat_rad(), lla.lon_rad(), final_alt)?)
            } else {
                release_raw
            };
            let release_tf = TransformEcef::try_new(carrier_zone, release_pos, carrier_ori)?;

            // Remove EmbarkedInComponent, update carrier bay, position child, and sync SpatialIndex3d:
            let _ = self.ecs.remove_one::<EmbarkedInComponent>(child_h);
            if let Ok(mut bay) = self.ecs.get::<&mut CarrierBayComponent>(carrier_h) {
                bay.embarked_children.remove(&child_entity_id);
            }
            if let Ok(mut child_tf) = self.ecs.get::<&mut TransformComponent>(child_h) {
                child_tf.transform = release_tf;
            }
            if let Ok(mut kin) = self.ecs.get::<&mut KinematicsStateComponent>(child_h) {
                kin.intent = MotionIntent::HOLD_ZERO;
                let env = *kin.kinematics.envelope();
                let domain = kin.kinematics.domain();
                let init_vel = if domain == MobilityDomain::Air && env.min_speed_mps() > 0.0 {
                    fwd_h * (canonicalize_f64(env.min_speed_mps() as f64) + 1.0)
                } else {
                    DVec3::ZERO
                };
                kin.kinematics = our_spatial::KinematicsComponent::try_new(
                    domain,
                    init_vel,
                    Vec3::ZERO,
                    env,
                )?;
            }

            self.rebuild_spatial_index()?;
            *applied_commands += 1;
            pending_events.push((
                SyncTier::Tactical,
                EventSourceKind::Player,
                FactPayload::ChildLaunched {
                    carrier_entity_id,
                    child_entity_id,
                },
            ));
        } else {
            // Recovery: dock an autonomous child back into CarrierBay.
            if self.ecs.get::<&EmbarkedInComponent>(child_h).is_ok() {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    child_entity_id,
                    CommandRejectReason::EntityEmbarked,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            }

            let Ok(child_domain) = self
                .ecs
                .get::<&KinematicsStateComponent>(child_h)
                .map(|k| k.kinematics.domain())
            else {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    child_entity_id,
                    CommandRejectReason::DomainNotAllowedInBay,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            };
            if !bay_spec.allowed_domains().contains(&child_domain) {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    child_entity_id,
                    CommandRejectReason::DomainNotAllowedInBay,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            }

            let Ok(child_tf) = self.ecs.get::<&TransformComponent>(child_h).map(|t| t.transform) else {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    child_entity_id,
                    CommandRejectReason::OutOfRangeOrFov,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            };
            if child_tf.space_zone() != carrier_tf.space_zone()
                || child_tf.pos_ecef().distance_m(carrier_tf.pos_ecef())
                    > DEFAULT_EMBARK_RECOVERY_RANGE_M
            {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    child_entity_id,
                    CommandRejectReason::OutOfRangeOrFov,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            }

            let bay_full = self
                .ecs
                .get::<&CarrierBayComponent>(carrier_h)
                .map(|b| b.embarked_children.len() >= bay_spec.capacity() as usize)
                .unwrap_or(true);
            if bay_full {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    carrier_entity_id,
                    CommandRejectReason::CarrierBayFull,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            }

            // Revoke any active remote or external onboard control leases on child upon embarkation (`DYNAMIC_ARCHITECTURE §3.1`):
            if let Ok(mut slots) = self.ecs.get::<&mut ControlSlotSet>(child_h) {
                for slot in slots.slots.values_mut() {
                    if let Some(lease) = slot.active_lease.take() {
                        let fallback_mode = slot.default_local_mode();
                        slot.standby_operator_session_id = None;
                        slot.active_mode = fallback_mode;
                        pending_events.push((
                            SyncTier::Tactical,
                            EventSourceKind::Rule,
                            FactPayload::ControlLeaseFallback {
                                entity_id: child_entity_id,
                                slot_id: slot.slot_id.clone(),
                                revoked_token: lease.lease_token,
                                reason: ControlFallbackReason::EntityEmbarked,
                                fallback_mode,
                            },
                        ));
                    }
                    if let Some(ob_lease) = slot.onboard_ai_lease.take() {
                        slot.active_mode = ActiveControlMode::ScriptedBot;
                        pending_events.push((
                            SyncTier::Tactical,
                            EventSourceKind::Rule,
                            FactPayload::ControlLeaseFallback {
                                entity_id: child_entity_id,
                                slot_id: slot.slot_id.clone(),
                                revoked_token: ob_lease.lease_token,
                                reason: ControlFallbackReason::EntityEmbarked,
                                fallback_mode: ActiveControlMode::ScriptedBot,
                            },
                        ));
                    }
                }
            }

            if let Ok(mut bay) = self.ecs.get::<&mut CarrierBayComponent>(carrier_h) {
                bay.embarked_children.insert(child_entity_id);
            }
            if let Ok(mut child_tf) = self.ecs.get::<&mut TransformComponent>(child_h) {
                child_tf.transform = carrier_tf;
            }
            if let Ok(mut kin) = self.ecs.get::<&mut KinematicsStateComponent>(child_h) {
                kin.intent = MotionIntent::HOLD_ZERO;
                let env = *kin.kinematics.envelope();
                let domain = kin.kinematics.domain();
                kin.kinematics =
                    our_spatial::KinematicsComponent::stationary(domain, env);
            }
            let _ = self.ecs.remove_one::<TaskOrderComponent>(child_h);
            let _ = self.ecs.insert_one(
                child_h,
                EmbarkedInComponent {
                    parent_entity_id: carrier_entity_id,
                },
            );

            self.rebuild_spatial_index()?;
            *applied_commands += 1;
            pending_events.push((
                SyncTier::Tactical,
                EventSourceKind::Player,
                FactPayload::ChildRecovered {
                    carrier_entity_id,
                    child_entity_id,
                },
            ));
        }

        Ok(())
    }
}
