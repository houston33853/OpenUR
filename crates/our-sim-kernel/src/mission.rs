//! `MissionTaskCmd` (`TaskVerb`), `OrgHierarchy` subtree dispatch, TDL network isolation,
//! Sensor-to-Shooter `DesignateTargetCmd` handoff & Stage 3 autonomous waypoint/target guidance
//! (`DOMAIN_AND_DATA_MODEL.md §3.3`, `INFO_WAR_AND_COMMS.md §4.2`, `ROADMAP.md §1.2d`, Step `1.2d.3`).

use std::collections::{BTreeMap, BTreeSet};

use glam::{DVec3, Vec3};

use our_schema::{FactionId, Identifier, OrgId, PostureState, RoEPolicy, SubsystemMask};
use our_spatial::{
    ellipsoid_normal_ecef, EcefPos, EntityId, MobilityDomain, MotionIntent,
};

use crate::c2_transit::C2CommandClass;
use crate::components::{
    ActiveControlMode, CommsRuntimeComponent, ControlSlotSet, EmbarkedInComponent,
    IdentityComponent, IntegrityComponent, KinematicsStateComponent, LinkState, PostureComponent,
    ResourcePoolSet, TaskOrderComponent, TaskVerb, TransformComponent,
};
use crate::events::{EventSourceKind, FactPayload, SyncTier};
use crate::pipeline::{push_command_rejection, CommandRejectReason, RejectedCommand};
use crate::{KernelError, SimWorld};

impl SimWorld {
    /// Apply Stage 1 `KernelCommand::SetTdlMemberships`, updating a comms node's logical TDL
    /// network keys independently of its Layer-1 `CommsBearer` connectivity (`INFO_WAR_AND_COMMS.md §4.2`).
    pub(crate) fn apply_set_tdl_memberships(
        &mut self,
        source_seq: (u64, EntityId),
        target_entity_id: EntityId,
        tdl_nets: BTreeSet<our_schema::Identifier>,
        applied_commands: &mut usize,
        rejected_commands: &mut Vec<RejectedCommand>,
        pending_events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) {
        let (client_seq, source_entity_id) = source_seq;
        let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
            push_command_rejection(
                client_seq,
                source_entity_id,
                target_entity_id,
                CommandRejectReason::EntityNotFound,
                rejected_commands,
                pending_events,
            );
            return;
        };
        match self.ecs.get::<&mut CommsRuntimeComponent>(handle) {
            Ok(mut comms) => {
                comms.active_tdl_nets = tdl_nets.clone();
                *applied_commands += 1;
                pending_events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Player,
                    FactPayload::TdlMembershipsUpdated {
                        entity_id: target_entity_id,
                        tdl_nets,
                    },
                ));
            }
            Err(_) => {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    target_entity_id,
                    CommandRejectReason::NoCommsComponent,
                    rejected_commands,
                    pending_events,
                );
            }
        }
    }

    /// Resolve `MissionTask` targets and route each target through `evaluate_c2_downlink`:
    /// immediate `0`-delay targets execute in `Stage 1`, disconnected targets reject with
    /// `CommsLinkLost`, and high-RTT links enqueue per-entity in-flight delivery.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn apply_mission_task(
        &mut self,
        tick: u64,
        client_seq: u64,
        source_entity_id: EntityId,
        entity_ids: Vec<EntityId>,
        org_ids: Vec<OrgId>,
        verb: TaskVerb,
        target_posture: PostureState,
        waypoints_ecef: Vec<EcefPos>,
        zone_radius_m: f64,
        target_speed_mps: f32,
        roe_policy: Option<RoEPolicy>,
        designated_track_or_entity_id: Option<u64>,
        applied_commands: &mut usize,
        rejected_commands: &mut Vec<RejectedCommand>,
        pending_events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) -> Result<(), KernelError> {
        if !zone_radius_m.is_finite()
            || zone_radius_m < 0.0
            || !target_speed_mps.is_finite()
            || target_speed_mps < 0.0
        {
            push_command_rejection(
                client_seq,
                source_entity_id,
                entity_ids.first().copied().unwrap_or(0),
                CommandRejectReason::InvalidMissionOrder,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        }

        let mut targets: BTreeSet<EntityId> = BTreeSet::new();
        for eid in entity_ids {
            if !self.ordered_entities.contains_key(&eid) {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    eid,
                    CommandRejectReason::EntityNotFound,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            }
            targets.insert(eid);
        }

        for org_id in org_ids {
            match self.catalog.orgs().collect_subtree_members(org_id) {
                Ok(members) => {
                    for eid in members {
                        if self.ordered_entities.contains_key(&eid) {
                            targets.insert(eid);
                        }
                    }
                }
                Err(_) => {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        org_id.as_u64(),
                        CommandRejectReason::OrgNodeNotFound,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                }
            }
        }

        if targets.is_empty() {
            push_command_rejection(
                client_seq,
                source_entity_id,
                0,
                CommandRejectReason::InvalidMissionOrder,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        }

        for target_eid in targets {
            let handle = self.ordered_entities[&target_eid];
            if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    target_eid,
                    CommandRejectReason::EntityEmbarked,
                    rejected_commands,
                    pending_events,
                );
                continue;
            }

            match self.evaluate_c2_downlink(target_eid, C2CommandClass::TacticalDownlink) {
                Ok((0, _)) => {
                    self.execute_single_mission_task(
                        target_eid,
                        verb,
                        target_posture,
                        &waypoints_ecef,
                        zone_radius_m,
                        target_speed_mps,
                        roe_policy,
                        designated_track_or_entity_id,
                        client_seq,
                        source_entity_id,
                        applied_commands,
                        rejected_commands,
                        pending_events,
                    )?;
                }
                Ok((delay_ticks, one_way_ms)) => {
                    self.enqueue_in_flight_c2_command(
                        tick,
                        delay_ticks,
                        one_way_ms,
                        client_seq,
                        source_entity_id,
                        target_eid,
                        crate::pipeline::KernelCommand::MissionTask {
                            entity_ids: vec![target_eid],
                            org_ids: Vec::new(),
                            verb,
                            target_posture,
                            waypoints_ecef: waypoints_ecef.clone(),
                            zone_radius_m,
                            target_speed_mps,
                            roe_policy,
                            designated_track_or_entity_id,
                        },
                        pending_events,
                    )?;
                }
                Err(reason) => {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_eid,
                        reason,
                        rejected_commands,
                        pending_events,
                    );
                }
            }
        }

        Ok(())
    }

    /// Single Canonical Entry executing one `TaskOrderComponent` update once delivered to `target_eid`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn execute_single_mission_task(
        &mut self,
        target_eid: EntityId,
        verb: TaskVerb,
        target_posture: PostureState,
        waypoints_ecef: &[EcefPos],
        zone_radius_m: f64,
        target_speed_mps: f32,
        roe_policy: Option<RoEPolicy>,
        designated_track_or_entity_id: Option<u64>,
        client_seq: u64,
        source_entity_id: EntityId,
        applied_commands: &mut usize,
        rejected_commands: &mut Vec<RejectedCommand>,
        pending_events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) -> Result<(), KernelError> {
        let Some(&handle) = self.ordered_entities.get(&target_eid) else {
            push_command_rejection(
                client_seq,
                source_entity_id,
                target_eid,
                CommandRejectReason::EntityNotFound,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        };
        if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
            push_command_rejection(
                client_seq,
                source_entity_id,
                target_eid,
                CommandRejectReason::EntityEmbarked,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        }

        let order_id = self.allocate_order_id()?;
        let template_hash = {
            let mut id_comp = self.ecs.get::<&mut IdentityComponent>(handle).map_err(|_| {
                KernelError::CorruptEntityState {
                    entity_id: target_eid,
                    reason: "missing mandatory IdentityComponent in MissionTask",
                }
            })?;
            if let Some(roe) = roe_policy {
                id_comp.roe = roe;
            }
            id_comp.template_hash
        };

        if let Ok(mut post) = self.ecs.get::<&mut PostureComponent>(handle) {
            if post.posture != target_posture {
                let prev = post.posture;
                let deploy_ticks = if target_posture == PostureState::Deploying {
                    self.catalog
                        .get_template_by_hash(&template_hash)
                        .and_then(|t| t.components().posture())
                        .map_or(0, |p| p.deploy_transition_ticks())
                } else {
                    0
                };
                post.posture = target_posture;
                post.deploy_remaining_ticks = deploy_ticks;
                pending_events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Player,
                    FactPayload::PostureChanged {
                        entity_id: target_eid,
                        previous: prev,
                        current: target_posture,
                        deploy_remaining_ticks: deploy_ticks,
                    },
                ));
            }
        }

        let (designated_track_id, designated_target_entity_id) = match verb {
            TaskVerb::Escort => (None, designated_track_or_entity_id),
            TaskVerb::EngageStrike | TaskVerb::JamSuppress => (designated_track_or_entity_id, None),
            _ => (None, None),
        };

        let order = TaskOrderComponent {
            order_id,
            verb,
            target_posture,
            waypoints_ecef: waypoints_ecef.to_vec(),
            current_waypoint_idx: 0,
            zone_radius_m,
            target_speed_mps,
            designated_track_id,
            designated_target_entity_id,
        };
        let _ = self.ecs.insert_one(handle, order);

        *applied_commands += 1;
        pending_events.push((
            SyncTier::Operational,
            EventSourceKind::Player,
            FactPayload::MissionOrderAssigned {
                entity_id: target_eid,
                order_id,
                verb,
                target_posture,
            },
        ));
        Ok(())
    }

    /// Apply Sensor-to-Shooter target handoff (`DesignateTargetCmd`, `INFO_WAR_AND_COMMS.md §4.2`):
    /// validates BOTH physical communications (`LinkState != Lost`) AND shared logical `TDL`
    /// network key membership between sensor and each designated shooter.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn apply_designate_target(
        &mut self,
        client_seq: u64,
        source_entity_id: EntityId,
        sensor_entity_id: EntityId,
        target_track_id: u64,
        shooter_entity_ids: Vec<EntityId>,
        applied_commands: &mut usize,
        rejected_commands: &mut Vec<RejectedCommand>,
        pending_events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) -> Result<(), KernelError> {
        let Some(&sensor_h) = self.ordered_entities.get(&sensor_entity_id) else {
            push_command_rejection(
                client_seq,
                source_entity_id,
                sensor_entity_id,
                CommandRejectReason::EntityNotFound,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        };
        if self.ecs.get::<&EmbarkedInComponent>(sensor_h).is_ok() {
            push_command_rejection(
                client_seq,
                source_entity_id,
                sensor_entity_id,
                CommandRejectReason::EntityEmbarked,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        }
        let sensor_faction = self
            .ecs
            .get::<&IdentityComponent>(sensor_h)
            .map_err(|_| KernelError::CorruptEntityState {
                entity_id: sensor_entity_id,
                reason: "missing mandatory IdentityComponent in DesignateTarget",
            })?
            .faction_id;

        let sensor_tdls = {
            let Ok(sensor_comms) = self.ecs.get::<&CommsRuntimeComponent>(sensor_h) else {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    sensor_entity_id,
                    CommandRejectReason::NoCommsComponent,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            };
            if sensor_comms.link_state == LinkState::Lost {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    sensor_entity_id,
                    CommandRejectReason::CommsLinkLost,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            }
            if sensor_comms.active_tdl_nets.is_empty() {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    sensor_entity_id,
                    CommandRejectReason::TdlNetworkIsolated,
                    rejected_commands,
                    pending_events,
                );
                return Ok(());
            }
            sensor_comms.active_tdl_nets.clone()
        };

        let Some(track_est_pos) = self
            .track_tables
            .get(&sensor_faction)
            .and_then(|tbl| tbl.tracks.get(&target_track_id))
            .map(|r| r.est_transform.pos_ecef())
        else {
            push_command_rejection(
                client_seq,
                source_entity_id,
                sensor_entity_id,
                CommandRejectReason::TrackNotFound,
                rejected_commands,
                pending_events,
            );
            return Ok(());
        };

        for shooter_id in shooter_entity_ids {
            let Some(&shooter_h) = self.ordered_entities.get(&shooter_id) else {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::EntityNotFound,
                    rejected_commands,
                    pending_events,
                );
                continue;
            };
            if self.ecs.get::<&EmbarkedInComponent>(shooter_h).is_ok() {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::EntityEmbarked,
                    rejected_commands,
                    pending_events,
                );
                continue;
            }
            let shooter_faction = self
                .ecs
                .get::<&IdentityComponent>(shooter_h)
                .map_err(|_| KernelError::CorruptEntityState {
                    entity_id: shooter_id,
                    reason: "missing mandatory IdentityComponent on shooter",
                })?
                .faction_id;
            if shooter_faction != sensor_faction {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::CrossFactionCommand,
                    rejected_commands,
                    pending_events,
                );
                continue;
            }

            let tdl_ok = {
                let Ok(shooter_comms) = self.ecs.get::<&CommsRuntimeComponent>(shooter_h) else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        shooter_id,
                        CommandRejectReason::NoCommsComponent,
                        rejected_commands,
                        pending_events,
                    );
                    continue;
                };
                if shooter_comms.link_state == LinkState::Lost {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        shooter_id,
                        CommandRejectReason::CommsLinkLost,
                        rejected_commands,
                        pending_events,
                    );
                    continue;
                }
                !sensor_tdls.is_disjoint(&shooter_comms.active_tdl_nets)
            };
            if !tdl_ok {
                push_command_rejection(
                    client_seq,
                    source_entity_id,
                    shooter_id,
                    CommandRejectReason::TdlNetworkIsolated,
                    rejected_commands,
                    pending_events,
                );
                continue;
            }

            let mut assigned = false;
            if let Ok(mut existing) = self.ecs.get::<&mut TaskOrderComponent>(shooter_h) {
                existing.designated_track_id = Some(target_track_id);
                if existing.waypoints_ecef.is_empty() {
                    existing.waypoints_ecef.push(track_est_pos);
                    existing.current_waypoint_idx = 0;
                }
                assigned = true;
            }
            if !assigned {
                let order_id = self.allocate_order_id()?;
                let new_order = TaskOrderComponent {
                    order_id,
                    verb: TaskVerb::EngageStrike,
                    target_posture: PostureState::Combat,
                    waypoints_ecef: vec![track_est_pos],
                    current_waypoint_idx: 0,
                    zone_radius_m: 150.0,
                    target_speed_mps: 0.0,
                    designated_track_id: Some(target_track_id),
                    designated_target_entity_id: None,
                };
                let _ = self.ecs.insert_one(shooter_h, new_order);
            }

            *applied_commands += 1;
            pending_events.push((
                SyncTier::Tactical,
                EventSourceKind::Player,
                FactPayload::TargetDesignated {
                    sensor_entity_id,
                    shooter_entity_id: shooter_id,
                    track_id: target_track_id,
                },
            ));
        }

        Ok(())
    }

    /// Execute Stage 3 local autonomous navigation (`OnboardAI | ScriptedBot`) for entities
    /// holding an active `TaskOrderComponent` (`DOMAIN_AND_DATA_MODEL.md §3.3`).
    pub(crate) fn step_stage_3_autonomous_mission_tasks(&mut self) -> Result<(), KernelError> {
        let entity_ids: Vec<EntityId> = self.ordered_entities.keys().copied().collect();
        for entity_id in entity_ids {
            let handle = self.ordered_entities[&entity_id];
            if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
                continue;
            }
            if self.ecs.get::<&IntegrityComponent>(handle).is_ok_and(|int| {
                int.overall_ratio <= 0.0 || int.subsystem_flags.contains(SubsystemMask::MOBILITY)
            }) {
                continue;
            }

            // Do not override active remote kinematic leases (`HumanRemote` / `SimulatedOperatorAI`)
            // or an actively bound external `OnboardAI` session (`1.4b.0`).
            let externally_driven = self.ecs.get::<&ControlSlotSet>(handle).is_ok_and(|slots| {
                slots.slots.values().any(|s| {
                    s.drives_kinematics
                        && (matches!(
                            s.active_mode,
                            ActiveControlMode::HumanRemote | ActiveControlMode::SimulatedOperatorAI
                        ) || (s.active_mode == ActiveControlMode::OnboardAI
                            && s.onboard_ai_lease.is_some()))
                })
            });
            if externally_driven {
                continue;
            }

            let faction_id = match self.ecs.get::<&IdentityComponent>(handle) {
                Ok(id) => id.faction_id,
                Err(_) => continue,
            };
            let Ok(tf_pos) = self.ecs.get::<&TransformComponent>(handle).map(|t| (t.transform.pos_ecef(), t.transform.ori_quat())) else {
                continue;
            };
            let (pos, ori) = tf_pos;

            let Some((goal_opt, target_speed_mps)) = (|| -> Option<(Option<EcefPos>, f32)> {
                let mut order = self.ecs.get::<&mut TaskOrderComponent>(handle).ok()?;
                if order.verb == TaskVerb::DefendHold {
                    return Some((None, 0.0));
                }
                if let Some(tid) = order.designated_track_id {
                    if let Some(rec) = self
                        .track_tables
                        .get(&faction_id)
                        .and_then(|tbl| tbl.tracks.get(&tid))
                    {
                        return Some((Some(rec.est_transform.pos_ecef()), order.target_speed_mps));
                    }
                }
                if let Some(escort_eid) = order.designated_target_entity_id {
                    if let Some(&escort_h) = self.ordered_entities.get(&escort_eid) {
                        let same_faction = self
                            .ecs
                            .get::<&IdentityComponent>(escort_h)
                            .is_ok_and(|id| id.faction_id == faction_id);
                        if same_faction && self.ecs.get::<&EmbarkedInComponent>(escort_h).is_err() {
                            if let Ok(escort_tf) = self.ecs.get::<&TransformComponent>(escort_h) {
                                return Some((Some(escort_tf.transform.pos_ecef()), order.target_speed_mps));
                            }
                        }
                    }
                }
                if order.waypoints_ecef.is_empty() {
                    return Some((None, 0.0));
                }
                let reach = order.zone_radius_m.clamp(35.0, 250.0);
                let cur_wp = order.waypoints_ecef[order.current_waypoint_idx];
                if pos.distance_m(cur_wp) <= reach {
                    let cyclic = matches!(
                        order.verb,
                        TaskVerb::PatrolCap | TaskVerb::ReconZone | TaskVerb::RelayOrbit
                    );
                    if order.current_waypoint_idx + 1 < order.waypoints_ecef.len() {
                        order.current_waypoint_idx += 1;
                    } else if cyclic {
                        order.current_waypoint_idx = 0;
                    } else {
                        return Some((None, 0.0));
                    }
                }
                let next_wp = order.waypoints_ecef[order.current_waypoint_idx];
                Some((Some(next_wp), order.target_speed_mps))
            })() else {
                continue;
            };

            let Ok(mut kin) = self.ecs.get::<&mut KinematicsStateComponent>(handle) else {
                continue;
            };
            let Some(goal_pos) = goal_opt else {
                kin.intent = MotionIntent::HOLD_ZERO;
                continue;
            };

            let up = ellipsoid_normal_ecef(pos)?;
            let fwd3 = ori * Vec3::X;
            let fwd = DVec3::new(fwd3.x as f64, fwd3.y as f64, fwd3.z as f64);
            let fwd_proj = fwd - up * fwd.dot(up);
            let fwd_len = fwd_proj.length();
            let fwd_h = if fwd_len > 1e-9 {
                fwd_proj / fwd_len
            } else {
                // Guard against radial-up collinearity with +Y near (0°N, ±90°E).
                let ref_axis = if up.y.abs() < 0.9 { DVec3::Y } else { DVec3::X };
                ref_axis.cross(up).normalize()
            };
            let left_h = up.cross(fwd_h);

            let delta = goal_pos.as_dvec3() - pos.as_dvec3();
            let dist = delta.length();
            if dist <= 1e-3 {
                kin.intent = MotionIntent::HOLD_ZERO;
                continue;
            }
            let horiz_delta = delta - up * delta.dot(up);
            let horiz_len = horiz_delta.length();
            let env = kin.kinematics.envelope();
            let max_yaw = env.max_yaw_rate_rps() as f64;
            let yaw_cmd = if horiz_len > 1e-3 {
                let dir = horiz_delta / horiz_len;
                let left_err = left_h.dot(dir);
                let fwd_cos = fwd_h.dot(dir);
                if fwd_cos < 0.0 {
                    if left_err >= 0.0 { max_yaw } else { -max_yaw }
                } else {
                    (2.0 * left_err * max_yaw).clamp(-max_yaw, max_yaw)
                }
            } else {
                0.0
            };

            let pitch_cmd = if matches!(
                kin.kinematics.domain(),
                MobilityDomain::Air | MobilityDomain::Subsurface
            ) {
                let desired_pitch_sin = (delta.dot(up) / dist).clamp(-0.35, 0.35);
                ((desired_pitch_sin - fwd.dot(up)) * 2.5).clamp(-1.0, 1.0)
            } else {
                0.0
            };

            let throttle_cmd = if target_speed_mps > 0.0
                && env.max_speed_mps() > env.min_speed_mps()
            {
                ((target_speed_mps - env.min_speed_mps())
                    / (env.max_speed_mps() - env.min_speed_mps()))
                .clamp(0.1, 1.0)
            } else {
                0.75
            };

            kin.intent = MotionIntent::try_new(throttle_cmd, yaw_cmd as f32, pitch_cmd as f32)?;
        }
        Ok(())
    }

    /// Derive read-only organizational subtree rollup statistics strictly from live `SimWorld` ECS
    /// entities (`DOMAIN_AND_DATA_MODEL.md §3.3` Single Source of Truth, zero cached rollup drift).
    pub fn aggregate_org_summary(&self, org_id: OrgId) -> Result<OrgAggregateSummary, KernelError> {
        let members = self.catalog.orgs().collect_subtree_members(org_id)?;
        let faction_id = self
            .catalog
            .orgs()
            .get(org_id)
            .ok_or(KernelError::CorruptEntityState {
                entity_id: org_id.as_u64(),
                reason: "OrgId missing after OrgHierarchy::collect_subtree_members",
            })?
            .faction_id();

        let mut spawned_members = 0usize;
        let mut alive_count = 0usize;
        let mut destroyed_count = 0usize;
        let mut embarked_count = 0usize;
        let mut damaged_count = 0usize;
        let mut ratio_sum = 0.0f64;
        let mut total_resource_amounts: BTreeMap<Identifier, f64> = BTreeMap::new();
        let mut deployed_ecef_sum = DVec3::ZERO;
        let mut deployed_count = 0usize;

        for entity_id in &members {
            let Some(&handle) = self.ordered_entities.get(entity_id) else {
                continue;
            };
            spawned_members += 1;

            let integrity = self.ecs.get::<&IntegrityComponent>(handle).map_err(|_| {
                KernelError::CorruptEntityState {
                    entity_id: *entity_id,
                    reason: "missing mandatory IntegrityComponent in org aggregation",
                }
            })?;
            let ratio = integrity.overall_ratio as f64;
            ratio_sum += ratio;

            let is_alive = integrity.overall_ratio > 0.0;
            if is_alive {
                alive_count += 1;
                if integrity.overall_ratio < 1.0 || integrity.subsystem_flags.bits() != 0 {
                    damaged_count += 1;
                }
            } else {
                destroyed_count += 1;
            }

            let is_embarked = self.ecs.get::<&EmbarkedInComponent>(handle).is_ok();
            if is_embarked {
                embarked_count += 1;
            } else if is_alive {
                let tf = self.ecs.get::<&TransformComponent>(handle).map_err(|_| {
                    KernelError::CorruptEntityState {
                        entity_id: *entity_id,
                        reason: "missing mandatory TransformComponent in org aggregation",
                    }
                })?;
                deployed_ecef_sum += tf.transform.pos_ecef().as_dvec3();
                deployed_count += 1;
            }

            if let Ok(pools) = self.ecs.get::<&ResourcePoolSet>(handle) {
                for (pool_id, pool_state) in &pools.pools {
                    *total_resource_amounts.entry(pool_id.clone()).or_insert(0.0) +=
                        pool_state.current as f64;
                }
            }
        }

        let mean_overall_ratio = if spawned_members > 0 {
            ratio_sum / (spawned_members as f64)
        } else {
            0.0
        };
        let live_centroid_ecef = if deployed_count > 0 {
            Some(EcefPos::from_dvec3(deployed_ecef_sum / (deployed_count as f64))?)
        } else {
            None
        };

        Ok(OrgAggregateSummary {
            org_id,
            faction_id,
            total_declared_members: members.len(),
            spawned_members,
            alive_count,
            destroyed_count,
            embarked_count,
            damaged_count,
            mean_overall_ratio,
            total_resource_amounts,
            live_centroid_ecef,
        })
    }
}

/// Canonical SSOT rollup computed directly from bottom-up ECS entities in an `OrgHierarchy` subtree.
#[derive(Debug, Clone, PartialEq)]
pub struct OrgAggregateSummary {
    pub org_id: OrgId,
    pub faction_id: FactionId,
    pub total_declared_members: usize,
    pub spawned_members: usize,
    pub alive_count: usize,
    pub destroyed_count: usize,
    pub embarked_count: usize,
    pub damaged_count: usize,
    pub mean_overall_ratio: f64,
    pub total_resource_amounts: BTreeMap<Identifier, f64>,
    pub live_centroid_ecef: Option<EcefPos>,
}
