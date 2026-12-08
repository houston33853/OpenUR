//! Single-writer 8-stage deterministic tick pipeline (`DYNAMIC_ARCHITECTURE.md §2`, Step `1.2b.2`).
//!
//! Pipeline order per fixed micro-step `Δt_fixed` (`SimWorld::step_one_tick`):
//! - **Stage 0**: Advance logical tick (`SessionClock::advance_one_tick`) and converge inputs
//!   strictly sorted by `(target_tick, client_seq, source_entity_id)`.
//! - **Stage 1**: Apply discrete commands & motion intents (explicitly rejecting invalid targets).
//! - **Stage 2**: Evaluate physical `CommsBearer` links, DEM LOS occlusion, EMCON/jamming, and
//!   multi-hop C2 relay topology (`comms.rs`).
//! - **Stage 3**: `ControlSlot` 4-mode lease arbitration, watchdog/link-loss automatic fallback, and
//!   slot-gated control inputs (`control.rs`).
//! - **Stage 4**: Iterate entities in strictly ascending `EntityId` order (skipping `EmbarkedIn`),
//!   advance posture deploy timers, effector cooldowns, and resource pools, integrate 3D ECEF
//!   second-order kinematics + terrain clamping via `our_spatial::step_kinematics_with_env`, collect
//!   missing-DEM warnings (`AC-030`), and rebuild `SpatialIndex3d`.
//! - **Stage 5**: Multi-modal sensing & `TrackTable` hook (implemented in `1.2d`).
//! - **Stage 6**: Multi-channel effects, trajectories, AOE & Layer 1 rules hook (implemented in `1.2d`).
//! - **Stage 7**: Compute canonical SHA-256 `state_hash` and emit deterministic `TickReport`.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use our_schema::{
    ContentHash, EffectChannelId, EmconLevel, Identifier, OrgId, PostureState, RoEPolicy,
    SubsystemMask,
};
use our_spatial::{
    canonicalize_f32, step_kinematics_with_env, BoundingSphereEcef, DemTileKey, EcefPos, EntityId,
    MotionIntent,
};

use crate::c2_transit::C2CommandClass;
use crate::components::{
    CommsRuntimeComponent, ControlSlotSet, EffectorSlotSet, EmbarkedInComponent,
    IdentityComponent, IntegrityComponent, KinematicsStateComponent, PostureComponent,
    ResourcePoolSet, TaskVerb, TransformComponent,
};
use crate::control::{QueuedSlotCommand, RemoteControlKind};
use crate::effects::{EffectAimTarget, QueuedEffectorTrigger};
use crate::events::{EventSourceKind, FactEvent, FactPayload, SyncTier};
use crate::pnt::step_mobile_pnt_drift;
use crate::{KernelError, SimWorld, SpawnParams};

/// Canonical input ordering key `(target_tick, client_seq, source_entity_id)`.
pub(crate) type InputOrderKey = (u64, u64, EntityId);

/// Discrete command payloads queued for causal Stage 1 / Stage 3 application.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum KernelCommand {
    /// Direct unslotted `MotionIntent` (director / bare entities without `ControlSlot` lock).
    SetMotionIntent {
        target_entity_id: EntityId,
        intent: MotionIntent,
    },
    /// Update the four-tier Electromagnetic Emission Control (`EmconLevel`) state of an entity.
    SetEmconLevel {
        target_entity_id: EntityId,
        emcon_level: EmconLevel,
    },
    /// Request a remote `ControlSlot` possession lease (`SimulatedOperatorAI` or `HumanRemote`).
    AcquireControlLease {
        target_entity_id: EntityId,
        slot_id: Identifier,
        holder_session_id: u64,
        kind: RemoteControlKind,
    },
    /// Voluntarily release an active remote `ControlSlot` lease matching `lease_token`.
    ReleaseControlLease {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
    },
    /// Keep an active remote `ControlSlot` lease alive without changing motion intent.
    LeaseHeartbeat {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
    },
    /// Submit lease-authenticated remote control input to a specific `ControlSlot`.
    ControlSlotInput {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
        intent: MotionIntent,
    },
    /// Switch local autonomous mode (`ScriptedBot <-> OnboardAI`) when no remote lease is active.
    SetLocalControlMode {
        target_entity_id: EntityId,
        slot_id: Identifier,
        use_onboard_ai: bool,
    },
    /// Bind an external front-line `OnboardAI` edge-compute session directly to `(target_entity_id, slot_id)` (`1.4b.0`).
    AcquireOnboardAiLease {
        target_entity_id: EntityId,
        slot_id: Identifier,
        holder_session_id: u64,
    },
    /// Voluntarily unbind an external `OnboardAI` edge-compute session, degrading local autonomy to `ScriptedBot`.
    ReleaseOnboardAiLease {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
    },
    /// Refresh an external `OnboardAI` edge-compute session's onboard watchdog (`0` remote C2 delay).
    OnboardAiHeartbeat {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
    },
    /// Submit local onboard `MotionIntent` from a bound `OnboardAI` session (`0` remote C2 delay, immune to `LinkState::Lost`).
    OnboardAiSlotInput {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
        intent: MotionIntent,
    },
    /// Enable or disable optical/TERCOM visual terrain matching on a platform supporting it.
    SetVisualMatching {
        target_entity_id: EntityId,
        enabled: bool,
    },
    /// Activate or update an authoritative 3D PNT / GNSS denial volume (`INFO_WAR_AND_COMMS.md §2.3`).
    SetGnssDenialZone {
        zone_id: u64,
        area: BoundingSphereEcef,
        reason: String,
    },
    /// Remove an active PNT / GNSS denial volume by `zone_id`.
    ClearGnssDenialZone { zone_id: u64, reason: String },
    /// Director runtime intervention (`Stage 1`): spawn a new entity with audit `reason`.
    DirectorSpawnEntity {
        params: SpawnParams,
        reason: String,
    },
    /// Director runtime intervention (`Stage 1`): despawn an existing entity with audit `reason`.
    DirectorDespawnEntity {
        target_entity_id: EntityId,
        reason: String,
    },
    /// Director runtime intervention (`Stage 1`): inject external jamming ratio `[0.0, 1.0]` with audit `reason`.
    DirectorSetEntityJamming {
        target_entity_id: EntityId,
        jamming_ratio: f32,
        reason: String,
    },
    /// Director runtime intervention (`Stage 1`): overwrite subsystem damage mask with audit `reason`.
    DirectorSetSubsystemDamage {
        target_entity_id: EntityId,
        subsystem_flags: SubsystemMask,
        reason: String,
    },
    /// Command an entity with `PostureComponent` to transition tactical posture (`Combat/Transit/Stealth/Deploying`).
    SetPosture {
        target_entity_id: EntityId,
        posture: PostureState,
    },
    /// Activate a mounted `EffectorSlot` (`DirectLine`, `Trajectory`, or `PersistentVolume`) in `Stage 6`.
    TriggerEffector {
        target_entity_id: EntityId,
        slot_id: Identifier,
        aim: EffectAimTarget,
    },
    /// Dynamically update an entity's logical `TDL` memberships without tearing down physical comms.
    SetTdlMemberships {
        target_entity_id: EntityId,
        tdl_nets: BTreeSet<Identifier>,
    },
    /// Issue commander task intent across entities and/or `OrgHierarchy` subtrees (`proto::MissionTaskCmd`).
    MissionTask {
        entity_ids: Vec<EntityId>,
        org_ids: Vec<OrgId>,
        verb: TaskVerb,
        target_posture: PostureState,
        waypoints_ecef: Vec<EcefPos>,
        zone_radius_m: f64,
        target_speed_mps: f32,
        roe_policy: Option<RoEPolicy>,
        designated_track_or_entity_id: Option<u64>,
    },
    /// Handoff a track from a sensor to one or more friendly shooters over TDL (`proto::DesignateTargetCmd`).
    DesignateTarget {
        sensor_entity_id: EntityId,
        target_track_id: u64,
        shooter_entity_ids: Vec<EntityId>,
    },
    /// Launch or recover an embarked child craft into/from a `CarrierBay` (`proto::EmbarkControlCmd`).
    EmbarkControl {
        carrier_entity_id: EntityId,
        child_entity_id: EntityId,
        launch: bool,
    },
}

/// Deterministic input envelope tagged with causal tick, per-sender sequence, and source entity
/// (`DYNAMIC_ARCHITECTURE.md §2 Stage 0`: ordered strictly by `(target_tick, client_seq, source_entity_id)`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KernelInputEnvelope {
    pub target_tick: u64,
    pub client_seq: u64,
    pub source_entity_id: EntityId,
    pub command: KernelCommand,
}

/// Explicit rejection reason when a queued command cannot legally apply (zero silent drops).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CommandRejectReason {
    /// Target `EntityId` is not present in `SimWorld::ordered_entities`.
    EntityNotFound,
    /// Embarked child entity cannot execute independent physical motion or remote takeover.
    EntityEmbarked,
    /// Target entity or `ControlSlot` cannot drive `KinematicsStateComponent`.
    NotKinematic,
    /// Target entity omits `CommsRuntimeComponent`.
    NoCommsComponent,
    /// Target entity omits `ControlSlotSet` or the requested `slot_id`.
    ControlSlotNotFound,
    /// `ControlSlotSpec.allow_remote_takeover` is `false`.
    RemoteTakeoverDisallowed,
    /// Remote takeover refused because `CommsRuntimeComponent.link_state` is `Lost` (or absent).
    CommsLinkLost,
    /// Slot is already locked by an equal-or-higher priority remote controller.
    SlotAlreadyLocked,
    /// `lease_token` does not match the slot's currently active lease (revoked, expired, or forged).
    InvalidOrExpiredLease,
    /// Requested `OnboardAI` mode on a slot whose `onboard_ai_id` is `None`.
    OnboardAiNotConfigured,
    /// Requested `visual_matching_active = true` on a platform lacking visual/terrain matching hardware.
    VisualMatchingNotSupported,
    /// Attempted to clear a non-existent `gnss_denial_zone` `zone_id`.
    GnssZoneNotFound,
    /// Target entity omits `PostureComponent`.
    NoPostureComponent,
    /// Target entity omits `EffectorSlotSet` or the requested effector `slot_id`.
    EffectorSlotNotFound,
    /// Effector blocked while entity is transitioning in `PostureState::Deploying`.
    DeployingInProgress,
    /// Effector blocked because `POWER` or `EFFECTOR` subsystem is impaired (or `overall_ratio <= 0.0`).
    SubsystemImpaired,
    /// Effector still cooling down (`cooldown_remaining_ticks > 0`).
    EffectorOnCooldown,
    /// Required per-use `ResourcePool` balance is insufficient.
    InsufficientResource,
    /// ROE policy (`WeaponsHold`) forbids triggering harmful effectors.
    RoeWeaponsHold,
    /// Referenced `track_id` does not exist in shooter faction's `TrackTable`.
    TrackNotFound,
    /// Aim target lies outside effector `[min_range_m, max_range_m]`, `sector_fov_rad`, or `SpaceZoneId`.
    OutOfRangeOrFov,
    /// Referenced `OrgId` does not exist in scenario `OrgHierarchy`.
    OrgNodeNotFound,
    /// Invalid mission order parameter or self-embarkation command.
    InvalidMissionOrder,
    /// Sensor and designated shooter lack a shared active `TDL` logical network key.
    TdlNetworkIsolated,
    /// Cross-faction target designation or carrier embarkation is forbidden.
    CrossFactionCommand,
    /// Carrier entity omits `CarrierBayComponent` / `CarrierBaySpec`.
    NoCarrierBay,
    /// Child entity is not currently embarked inside the specified carrier bay.
    NotEmbarkedInCarrier,
    /// Child `MobilityDomain` is not permitted by `CarrierBaySpec.allowed_domains`.
    DomainNotAllowedInBay,
    /// Carrier bay has reached its maximum embarked child capacity.
    CarrierBayFull,
    /// Target entity omits `IntegrityComponent`.
    NoIntegrityComponent,
    /// Director intervention carried invalid runtime parameters (e.g. out-of-range jamming or incompatible template spawn params).
    InvalidDirectorParams,
}

/// Explicit diagnostic emitted for any Stage 1 command rejected during a tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct RejectedCommand {
    pub client_seq: u64,
    pub source_entity_id: EntityId,
    pub target_entity_id: EntityId,
    pub reason: CommandRejectReason,
}

/// Deterministic summary emitted by `SimWorld::step_one_tick` at Stage 7.
#[derive(Debug, Clone, PartialEq)]
pub struct TickReport {
    pub tick: u64,
    pub state_hash: ContentHash,
    pub committed_inputs: Vec<KernelInputEnvelope>,
    pub applied_commands: usize,
    pub rejected_commands: Vec<RejectedCommand>,
    pub moved_entities: usize,
    pub missing_dem_tiles: BTreeSet<DemTileKey>,
    pub events: Vec<FactEvent>,
}

#[inline]
pub(crate) fn push_command_rejection(
    client_seq: u64,
    source_entity_id: EntityId,
    target_entity_id: EntityId,
    reason: CommandRejectReason,
    rejected_commands: &mut Vec<RejectedCommand>,
    pending_events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
) {
    rejected_commands.push(RejectedCommand {
        client_seq,
        source_entity_id,
        target_entity_id,
        reason,
    });
    pending_events.push((
        SyncTier::Tactical,
        EventSourceKind::Rule,
        FactPayload::CommandRejected {
            source_entity_id,
            target_entity_id,
            client_seq,
            reason,
        },
    ));
}

struct Stage1Outcome {
    applied_commands: usize,
    rejected_commands: Vec<RejectedCommand>,
    pending_events: Vec<(SyncTier, EventSourceKind, FactPayload)>,
    queued_slot_commands: Vec<((u64, EntityId), QueuedSlotCommand)>,
    queued_effect_triggers: Vec<((u64, EntityId), QueuedEffectorTrigger)>,
}

struct Stage4Outcome {
    moved_entities: usize,
    missing_dem_tiles: BTreeSet<DemTileKey>,
    completed_deploys: Vec<EntityId>,
}

impl SimWorld {
    /// Enqueue a deterministic causal input for future `target_tick` (`target_tick > current_tick`).
    ///
    /// Fails fast on stale ticks or duplicate `(target_tick, client_seq, source_entity_id)` keys so
    /// network packet reordering NEVER changes canonical execution order or overrides silently.
    pub fn submit_input(&mut self, input: KernelInputEnvelope) -> Result<(), KernelError> {
        let current = self.clock.current_tick();
        if input.target_tick <= current {
            return Err(KernelError::StaleInputTick {
                target_tick: input.target_tick,
                current_tick: current,
            });
        }
        let key = (input.target_tick, input.client_seq, input.source_entity_id);
        if self.pending_inputs.contains_key(&key) {
            return Err(KernelError::DuplicateInputKey {
                target_tick: input.target_tick,
                client_seq: input.client_seq,
                source_entity_id: input.source_entity_id,
            });
        }
        self.pending_inputs.insert(key, input.command);
        Ok(())
    }

    /// Execute a Director setup command during the paused `tick == 0` pre-start lobby phase ONLY.
    ///
    /// Fails fast with [`KernelError::PrestartSetupForbidden`] whenever `current_tick > 0` or
    /// `!is_paused` so committed ticks are NEVER mutated outside `Stage 0 -> Stage 1`.
    pub fn apply_prestart_director_command(
        &mut self,
        client_seq: u64,
        source_entity_id: EntityId,
        cmd: KernelCommand,
    ) -> Result<Vec<RejectedCommand>, KernelError> {
        let current_tick = self.clock.current_tick();
        let is_paused = self.clock.is_paused();
        if current_tick != 0 || !is_paused {
            return Err(KernelError::PrestartSetupForbidden {
                current_tick,
                is_paused,
            });
        }
        let mut spatial_dirty = false;
        let mut applied_commands = 0usize;
        let mut rejected_commands = Vec::new();
        let mut pending_events = Vec::new();
        self.apply_director_stage1_command(
            client_seq,
            source_entity_id,
            cmd,
            &mut spatial_dirty,
            &mut applied_commands,
            &mut rejected_commands,
            &mut pending_events,
        )?;
        if spatial_dirty {
            self.rebuild_spatial_index()?;
        }
        for (tier, src, payload) in pending_events {
            let ev = self.allocate_fact_event(tier, src, payload);
            self.buffered_events.push(ev);
        }
        Ok(rejected_commands)
    }

    /// Execute one fixed `Δt_fixed` micro-step across all 8 single-writer pipeline stages (`Stage 0..=7`).
    pub fn step_one_tick(&mut self) -> Result<TickReport, KernelError> {
        // Stage 0: Clock advance & input convergence ordered strictly by (tick, client_seq, source_entity_id).
        let (tick, due_inputs) = self.stage_0_clock_and_converge_inputs()?;
        let committed_inputs: Vec<KernelInputEnvelope> = due_inputs
            .iter()
            .map(
                |(&(target_tick, client_seq, source_entity_id), command)| KernelInputEnvelope {
                    target_tick,
                    client_seq,
                    source_entity_id,
                    command: command.clone(),
                },
            )
            .collect();

        // Stage 1: Discrete command, C2 downlink routing, & director interventions.
        let stage1 = self.stage_1_discrete_commands(tick, due_inputs)?;
        let mut events = Vec::with_capacity(stage1.pending_events.len());
        for (tier, src, payload) in stage1.pending_events {
            events.push(self.allocate_fact_event(tier, src, payload));
        }

        // Stage 2: Physical CommsBearer connectivity, DEM LOS, multi-hop relay & in-flight C2 delivery.
        let stage2 = self.evaluate_stage_2_comms(tick)?;
        for (tier, src, payload) in stage2.link_events {
            events.push(self.allocate_fact_event(tier, src, payload));
        }
        let stage2b = self.deliver_due_in_flight_c2_commands(tick)?;
        for (tier, src, payload) in stage2b.pending_events {
            events.push(self.allocate_fact_event(tier, src, payload));
        }

        // Stage 3: ControlSlot automatic fallback, lease/input arbitration & autonomous TaskOrder guidance.
        let mut all_slot_cmds = stage1.queued_slot_commands;
        all_slot_cmds.extend(stage2b.queued_slot_commands);
        let stage3 = self.evaluate_stage_3_control_slots(tick, all_slot_cmds)?;
        for (tier, src, payload) in stage3.events {
            events.push(self.allocate_fact_event(tier, src, payload));
        }
        self.step_stage_3_autonomous_mission_tasks()?;

        // Stage 4: Kinematics integration, DEM clamping, resource regen, timers & SpatialIndex3d rebuild.
        let stage4 = self.stage_4_kinematics_terrain_resources_and_index(tick)?;
        for entity_id in stage4.completed_deploys {
            events.push(self.allocate_fact_event(
                SyncTier::Tactical,
                EventSourceKind::Rule,
                FactPayload::DeployCompleted {
                    entity_id,
                    new_posture: PostureState::Combat,
                },
            ));
        }
        // Stage 5: Multi-modal sensor detection, LOS & Stealth evaluation -> per-faction TrackTable.
        let stage5 = self.evaluate_stage_5_sensors_and_tracks(tick)?;
        for (tier, src, payload) in stage5.events {
            events.push(self.allocate_fact_event(tier, src, payload));
        }

        // Stage 6: Multi-channel effects, TrajectorySpec flights, ActiveEffectVolume AOE & Layer 1a rules,
        // plus Stage 6b delayed C2 uplink telemetry delivery/snapshot.
        let mut all_effect_triggers = stage1.queued_effect_triggers;
        all_effect_triggers.extend(stage2b.queued_effect_triggers);
        let stage6 = self.evaluate_stage_6_effects_and_rules(tick, all_effect_triggers)?;
        for (tier, src, payload) in stage6.events {
            events.push(self.allocate_fact_event(tier, src, payload));
        }
        self.step_stage_6b_c2_uplink_telemetry(tick)?;

        let mut missing_dem_tiles = stage2.missing_dem_tiles;
        missing_dem_tiles.extend(stage4.missing_dem_tiles);
        missing_dem_tiles.extend(stage5.missing_dem_tiles);
        missing_dem_tiles.extend(stage6.missing_dem_tiles);
        for &tile in &missing_dem_tiles {
            events.push(self.allocate_fact_event(
                SyncTier::Operational,
                EventSourceKind::Rule,
                FactPayload::MissingDemTile { tile },
            ));
        }

        // Stage 7: Canonical SHA-256 `state_hash` finalization.
        let state_hash = self.stage_7_finalize_hash()?;

        let mut rejected_commands = stage1.rejected_commands;
        rejected_commands.extend(stage2b.rejected_commands);
        rejected_commands.extend(stage3.rejected_commands);
        rejected_commands.extend(stage6.rejected_commands);

        Ok(TickReport {
            tick,
            state_hash,
            committed_inputs,
            applied_commands: stage1.applied_commands
                + stage2b.applied_commands
                + stage3.applied_commands
                + stage6.applied_commands,
            rejected_commands,
            moved_entities: stage4.moved_entities,
            missing_dem_tiles,
            events,
        })
    }

    /// Advance host elapsed frame time (`wall_dt_ns`) using `SessionClock::plan_frame_ticks` and
    /// run `step_one_tick()` for each scheduled micro-step (`1x` and `60x` remain bit-identical).
    pub fn step_wall_frame(
        &mut self,
        wall_dt_ns: u64,
        max_ticks_per_frame: u32,
    ) -> Result<Vec<TickReport>, KernelError> {
        let ticks_to_run = self.clock.plan_frame_ticks(wall_dt_ns, max_ticks_per_frame);
        let mut reports = Vec::with_capacity(ticks_to_run as usize);
        for _ in 0..ticks_to_run {
            reports.push(self.step_one_tick()?);
        }
        Ok(reports)
    }

    fn stage_0_clock_and_converge_inputs(
        &mut self,
    ) -> Result<(u64, BTreeMap<InputOrderKey, KernelCommand>), KernelError> {
        let tick = self.clock.advance_one_tick()?;
        let due_map = match tick.checked_add(1) {
            Some(next_tick) => {
                let remaining = self.pending_inputs.split_off(&(next_tick, 0, 0));
                std::mem::replace(&mut self.pending_inputs, remaining)
            }
            None => std::mem::take(&mut self.pending_inputs),
        };
        debug_assert!(due_map.keys().all(|(t, _, _)| *t == tick));
        Ok((tick, due_map))
    }

    fn stage_1_discrete_commands(
        &mut self,
        tick: u64,
        due_inputs: BTreeMap<InputOrderKey, KernelCommand>,
    ) -> Result<Stage1Outcome, KernelError> {
        let mut applied_commands = 0usize;
        let mut rejected_commands = Vec::new();
        let mut pending_events = Vec::new();
        let mut queued_slot_commands = Vec::new();
        let mut queued_effect_triggers = Vec::new();
        let mut spatial_dirty = false;

        for ((_target_tick, client_seq, source_entity_id), cmd) in due_inputs {
            match cmd {
                cmd @ KernelCommand::SetMotionIntent { .. } => {
                    // Direct unslotted onboard/kernel kinematic actuation (never exposed on remote C2 wire).
                    self.execute_routable_command(
                        tick,
                        client_seq,
                        source_entity_id,
                        cmd,
                        &mut applied_commands,
                        &mut rejected_commands,
                        &mut pending_events,
                        &mut queued_slot_commands,
                        &mut queued_effect_triggers,
                    )?;
                }
                KernelCommand::ReleaseControlLease {
                    target_entity_id,
                    slot_id,
                    lease_token,
                } => {
                    queued_slot_commands.push((
                        (client_seq, source_entity_id),
                        QueuedSlotCommand::ReleaseLease {
                            target_entity_id,
                            slot_id,
                            lease_token,
                        },
                    ));
                }
                KernelCommand::AcquireOnboardAiLease {
                    target_entity_id,
                    slot_id,
                    holder_session_id,
                } => {
                    queued_slot_commands.push((
                        (client_seq, source_entity_id),
                        QueuedSlotCommand::AcquireOnboardAi {
                            target_entity_id,
                            slot_id,
                            holder_session_id,
                        },
                    ));
                }
                KernelCommand::ReleaseOnboardAiLease {
                    target_entity_id,
                    slot_id,
                    lease_token,
                } => {
                    queued_slot_commands.push((
                        (client_seq, source_entity_id),
                        QueuedSlotCommand::ReleaseOnboardAi {
                            target_entity_id,
                            slot_id,
                            lease_token,
                        },
                    ));
                }
                KernelCommand::OnboardAiHeartbeat {
                    target_entity_id,
                    slot_id,
                    lease_token,
                } => {
                    queued_slot_commands.push((
                        (client_seq, source_entity_id),
                        QueuedSlotCommand::OnboardAiHeartbeat {
                            target_entity_id,
                            slot_id,
                            lease_token,
                        },
                    ));
                }
                KernelCommand::OnboardAiSlotInput {
                    target_entity_id,
                    slot_id,
                    lease_token,
                    intent,
                } => {
                    queued_slot_commands.push((
                        (client_seq, source_entity_id),
                        QueuedSlotCommand::OnboardAiControlInput {
                            target_entity_id,
                            slot_id,
                            lease_token,
                            intent,
                        },
                    ));
                }
                cmd @ (KernelCommand::SetGnssDenialZone { .. }
                | KernelCommand::ClearGnssDenialZone { .. }
                | KernelCommand::DirectorSpawnEntity { .. }
                | KernelCommand::DirectorDespawnEntity { .. }
                | KernelCommand::DirectorSetEntityJamming { .. }
                | KernelCommand::DirectorSetSubsystemDamage { .. }) => {
                    self.apply_director_stage1_command(
                        client_seq,
                        source_entity_id,
                        cmd,
                        &mut spatial_dirty,
                        &mut applied_commands,
                        &mut rejected_commands,
                        &mut pending_events,
                    )?;
                }
                KernelCommand::MissionTask {
                    entity_ids,
                    org_ids,
                    verb,
                    target_posture,
                    waypoints_ecef,
                    zone_radius_m,
                    target_speed_mps,
                    roe_policy,
                    designated_track_or_entity_id,
                } => {
                    self.apply_mission_task(
                        tick,
                        client_seq,
                        source_entity_id,
                        entity_ids,
                        org_ids,
                        verb,
                        target_posture,
                        waypoints_ecef,
                        zone_radius_m,
                        target_speed_mps,
                        roe_policy,
                        designated_track_or_entity_id,
                        &mut applied_commands,
                        &mut rejected_commands,
                        &mut pending_events,
                    )?;
                }
                other => {
                    if let Some((target_eid, class)) = Self::routable_command_target(&other) {
                        // Local avionics-bus execution (`REQUIREMENTS.md §5.1`): when `source_entity_id`
                        // holds an active `onboard_ai_lease` on `target_eid` AND `active_mode == OnboardAI`,
                        // local platform commands execute directly with zero remote C2 radio delay/block.
                        let is_local_onboard_bus = matches!(
                            other,
                            KernelCommand::SetPosture { .. }
                                | KernelCommand::SetEmconLevel { .. }
                                | KernelCommand::SetVisualMatching { .. }
                                | KernelCommand::TriggerEffector { .. }
                        ) && self
                            .has_active_onboard_ai_session(target_eid, source_entity_id);
                        if is_local_onboard_bus {
                            self.execute_routable_command(
                                tick,
                                client_seq,
                                source_entity_id,
                                other,
                                &mut applied_commands,
                                &mut rejected_commands,
                                &mut pending_events,
                                &mut queued_slot_commands,
                                &mut queued_effect_triggers,
                            )?;
                            continue;
                        }

                        let is_stage3_slot_cmd = matches!(
                            other,
                            KernelCommand::AcquireControlLease { .. }
                                | KernelCommand::LeaseHeartbeat { .. }
                                | KernelCommand::ControlSlotInput { .. }
                        );
                        match self.evaluate_c2_downlink(target_eid, class) {
                            Ok((0, _)) => {
                                self.execute_routable_command(
                                    tick,
                                    client_seq,
                                    source_entity_id,
                                    other,
                                    &mut applied_commands,
                                    &mut rejected_commands,
                                    &mut pending_events,
                                    &mut queued_slot_commands,
                                    &mut queued_effect_triggers,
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
                                    other,
                                    &mut pending_events,
                                )?;
                            }
                            // For Stage 3 ControlSlot lease/input commands (`AcquireControlLease`,
                            // `LeaseHeartbeat`, `ControlSlotInput`), defer `link_alive` failure
                            // arbitration to `Stage 3` (which runs AFTER `Stage 2` evaluates any
                            // same-tick `SetEmconLevel` / relay restoration or jamming changes).
                            Err(_) if is_stage3_slot_cmd => {
                                self.execute_routable_command(
                                    tick,
                                    client_seq,
                                    source_entity_id,
                                    other,
                                    &mut applied_commands,
                                    &mut rejected_commands,
                                    &mut pending_events,
                                    &mut queued_slot_commands,
                                    &mut queued_effect_triggers,
                                )?;
                            }
                            Err(reason) => {
                                push_command_rejection(
                                    client_seq,
                                    source_entity_id,
                                    target_eid,
                                    reason,
                                    &mut rejected_commands,
                                    &mut pending_events,
                                );
                            }
                        }
                    }
                }
            }
        }

        // Synchronize SpatialIndex3d immediately when Stage 1 spawned/despawned entities so Stage 2
        // C2 multi-hop relay evaluation observes the exact post-Stage-1 entity set on this tick.
        if spatial_dirty {
            self.rebuild_spatial_index()?;
        }

        Ok(Stage1Outcome {
            applied_commands,
            rejected_commands,
            pending_events,
            queued_slot_commands,
            queued_effect_triggers,
        })
    }

    /// Deliver due `in_flight_c2_commands` immediately after `Stage 2` physical link evaluation,
    /// verifying that the downlink stayed reachable during transit (`CommandDeliveryFailed` if lost).
    fn deliver_due_in_flight_c2_commands(&mut self, tick: u64) -> Result<Stage1Outcome, KernelError> {
        let mut applied_commands = 0usize;
        let mut rejected_commands = Vec::new();
        let mut pending_events = Vec::new();
        let mut queued_slot_commands = Vec::new();
        let mut queued_effect_triggers = Vec::new();

        let due = match tick.checked_add(1) {
            Some(next_tick) => {
                let remaining = self.in_flight_c2_commands.split_off(&(next_tick, 0));
                std::mem::replace(&mut self.in_flight_c2_commands, remaining)
            }
            None => std::mem::take(&mut self.in_flight_c2_commands),
        };

        for (_key, entry) in due {
            if !self.ordered_entities.contains_key(&entry.target_entity_id) {
                rejected_commands.push(RejectedCommand {
                    client_seq: entry.client_seq,
                    source_entity_id: entry.source_entity_id,
                    target_entity_id: entry.target_entity_id,
                    reason: CommandRejectReason::EntityNotFound,
                });
                pending_events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Rule,
                    FactPayload::CommandDeliveryFailed {
                        source_entity_id: entry.source_entity_id,
                        target_entity_id: entry.target_entity_id,
                        client_seq: entry.client_seq,
                        reason: CommandRejectReason::EntityNotFound,
                    },
                ));
                continue;
            }
            let class = Self::routable_command_target(&entry.command)
                .map(|(_, c)| c)
                .unwrap_or(C2CommandClass::TacticalDownlink);
            if let Err(reason) = self.evaluate_c2_downlink(entry.target_entity_id, class) {
                rejected_commands.push(RejectedCommand {
                    client_seq: entry.client_seq,
                    source_entity_id: entry.source_entity_id,
                    target_entity_id: entry.target_entity_id,
                    reason,
                });
                pending_events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Rule,
                    FactPayload::CommandDeliveryFailed {
                        source_entity_id: entry.source_entity_id,
                        target_entity_id: entry.target_entity_id,
                        client_seq: entry.client_seq,
                        reason,
                    },
                ));
                continue;
            }

            if let KernelCommand::MissionTask {
                verb,
                target_posture,
                waypoints_ecef,
                zone_radius_m,
                target_speed_mps,
                roe_policy,
                designated_track_or_entity_id,
                ..
            } = entry.command
            {
                self.execute_single_mission_task(
                    entry.target_entity_id,
                    verb,
                    target_posture,
                    &waypoints_ecef,
                    zone_radius_m,
                    target_speed_mps,
                    roe_policy,
                    designated_track_or_entity_id,
                    entry.client_seq,
                    entry.source_entity_id,
                    &mut applied_commands,
                    &mut rejected_commands,
                    &mut pending_events,
                )?;
            } else {
                self.execute_routable_command(
                    tick,
                    entry.client_seq,
                    entry.source_entity_id,
                    entry.command,
                    &mut applied_commands,
                    &mut rejected_commands,
                    &mut pending_events,
                    &mut queued_slot_commands,
                    &mut queued_effect_triggers,
                )?;
            }
        }

        Ok(Stage1Outcome {
            applied_commands,
            rejected_commands,
            pending_events,
            queued_slot_commands,
            queued_effect_triggers,
        })
    }

    #[inline]
    fn routable_command_target(cmd: &KernelCommand) -> Option<(EntityId, C2CommandClass)> {
        match cmd {
            KernelCommand::SetVisualMatching { target_entity_id, .. }
            | KernelCommand::SetLocalControlMode { target_entity_id, .. }
            | KernelCommand::SetPosture { target_entity_id, .. }
            | KernelCommand::TriggerEffector { target_entity_id, .. }
            | KernelCommand::SetTdlMemberships { target_entity_id, .. } => {
                Some((*target_entity_id, C2CommandClass::TacticalDownlink))
            }
            KernelCommand::SetEmconLevel { target_entity_id, .. } => {
                Some((*target_entity_id, C2CommandClass::EmconGuard))
            }
            KernelCommand::AcquireControlLease { target_entity_id, .. }
            | KernelCommand::LeaseHeartbeat { target_entity_id, .. }
            | KernelCommand::ControlSlotInput { target_entity_id, .. } => {
                Some((*target_entity_id, C2CommandClass::InteractiveTwoWay))
            }
            KernelCommand::DesignateTarget { sensor_entity_id, .. } => {
                Some((*sensor_entity_id, C2CommandClass::InteractiveTwoWay))
            }
            KernelCommand::EmbarkControl { carrier_entity_id, .. } => {
                Some((*carrier_entity_id, C2CommandClass::TacticalDownlink))
            }
            KernelCommand::SetMotionIntent { .. }
            | KernelCommand::ReleaseControlLease { .. }
            | KernelCommand::AcquireOnboardAiLease { .. }
            | KernelCommand::ReleaseOnboardAiLease { .. }
            | KernelCommand::OnboardAiHeartbeat { .. }
            | KernelCommand::OnboardAiSlotInput { .. }
            | KernelCommand::SetGnssDenialZone { .. }
            | KernelCommand::ClearGnssDenialZone { .. }
            | KernelCommand::DirectorSpawnEntity { .. }
            | KernelCommand::DirectorDespawnEntity { .. }
            | KernelCommand::DirectorSetEntityJamming { .. }
            | KernelCommand::DirectorSetSubsystemDamage { .. }
            | KernelCommand::MissionTask { .. } => None,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn execute_routable_command(
        &mut self,
        tick: u64,
        client_seq: u64,
        source_entity_id: EntityId,
        cmd: KernelCommand,
        applied_commands: &mut usize,
        rejected_commands: &mut Vec<RejectedCommand>,
        pending_events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
        queued_slot_commands: &mut Vec<((u64, EntityId), QueuedSlotCommand)>,
        queued_effect_triggers: &mut Vec<((u64, EntityId), QueuedEffectorTrigger)>,
    ) -> Result<(), KernelError> {
        match cmd {
            KernelCommand::SetMotionIntent {
                target_entity_id,
                intent,
            } => {
                let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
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
                        target_entity_id,
                        CommandRejectReason::EntityEmbarked,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                }

                // Guard against bypassing an active remote `ControlSlot` lease (`Audit 1.2c.2`):
                let locked_by_remote = self.ecs.get::<&ControlSlotSet>(handle).is_ok_and(|s| {
                    s.slots
                        .values()
                        .any(|slot| slot.drives_kinematics && slot.active_lease.is_some())
                });
                if locked_by_remote {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
                        CommandRejectReason::SlotAlreadyLocked,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                }

                match self.ecs.get::<&mut KinematicsStateComponent>(handle) {
                    Ok(mut kin) => {
                        kin.intent = intent;
                        *applied_commands += 1;
                        pending_events.push((
                            SyncTier::Unit,
                            EventSourceKind::Player,
                            FactPayload::MotionIntentApplied {
                                source_entity_id,
                                target_entity_id,
                                client_seq,
                            },
                        ));
                    }
                    Err(_) => {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::NotKinematic,
                            rejected_commands,
                            pending_events,
                        );
                    }
                }
            }
            KernelCommand::SetEmconLevel {
                target_entity_id,
                emcon_level,
            } => {
                let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
                        CommandRejectReason::EntityNotFound,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                };

                match self.ecs.get::<&mut CommsRuntimeComponent>(handle) {
                    Ok(mut comms) => {
                        comms.emcon_level = emcon_level;
                        *applied_commands += 1;
                        pending_events.push((
                            SyncTier::Tactical,
                            EventSourceKind::Player,
                            FactPayload::EmconLevelSet {
                                source_entity_id,
                                target_entity_id,
                                client_seq,
                                emcon_level,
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
            KernelCommand::SetVisualMatching {
                target_entity_id,
                enabled,
            } => {
                let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
                        CommandRejectReason::EntityNotFound,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                };

                match self.ecs.get::<&mut CommsRuntimeComponent>(handle) {
                    Ok(mut comms) => {
                        if enabled && !comms.spec.has_visual_terrain_matching() {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::VisualMatchingNotSupported,
                                rejected_commands,
                                pending_events,
                            );
                            return Ok(());
                        }
                        comms.visual_matching_active = enabled;
                        *applied_commands += 1;
                        pending_events.push((
                            SyncTier::Tactical,
                            EventSourceKind::Player,
                            FactPayload::VisualMatchingChanged {
                                entity_id: target_entity_id,
                                enabled,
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
            KernelCommand::AcquireControlLease {
                target_entity_id,
                slot_id,
                holder_session_id,
                kind,
            } => {
                queued_slot_commands.push((
                    (client_seq, source_entity_id),
                    QueuedSlotCommand::AcquireLease {
                        target_entity_id,
                        slot_id,
                        holder_session_id,
                        kind,
                    },
                ));
            }
            KernelCommand::LeaseHeartbeat {
                target_entity_id,
                slot_id,
                lease_token,
            } => {
                queued_slot_commands.push((
                    (client_seq, source_entity_id),
                    QueuedSlotCommand::Heartbeat {
                        target_entity_id,
                        slot_id,
                        lease_token,
                    },
                ));
            }
            KernelCommand::ControlSlotInput {
                target_entity_id,
                slot_id,
                lease_token,
                intent,
            } => {
                queued_slot_commands.push((
                    (client_seq, source_entity_id),
                    QueuedSlotCommand::ControlInput {
                        target_entity_id,
                        slot_id,
                        lease_token,
                        intent,
                    },
                ));
            }
            KernelCommand::SetLocalControlMode {
                target_entity_id,
                slot_id,
                use_onboard_ai,
            } => {
                queued_slot_commands.push((
                    (client_seq, source_entity_id),
                    QueuedSlotCommand::SetLocalMode {
                        target_entity_id,
                        slot_id,
                        use_onboard_ai,
                    },
                ));
            }
            KernelCommand::SetPosture {
                target_entity_id,
                posture,
            } => {
                let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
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
                        target_entity_id,
                        CommandRejectReason::EntityEmbarked,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                }
                let Ok((identity, post_comp)) = self
                    .ecs
                    .query_one_mut::<(&IdentityComponent, &mut PostureComponent)>(handle)
                else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
                        CommandRejectReason::NoPostureComponent,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                };
                let previous = post_comp.posture;
                let deploy_remaining_ticks = if posture == PostureState::Deploying {
                    self.catalog
                        .get_template_by_hash(&identity.template_hash)
                        .and_then(|t| t.components().posture())
                        .map_or(0, |p| p.deploy_transition_ticks())
                } else {
                    0
                };
                post_comp.posture = posture;
                post_comp.deploy_remaining_ticks = deploy_remaining_ticks;
                *applied_commands += 1;
                pending_events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Player,
                    FactPayload::PostureChanged {
                        entity_id: target_entity_id,
                        previous,
                        current: posture,
                        deploy_remaining_ticks,
                    },
                ));
            }
            KernelCommand::TriggerEffector {
                target_entity_id,
                slot_id,
                aim,
            } => {
                queued_effect_triggers.push((
                    (client_seq, source_entity_id),
                    QueuedEffectorTrigger {
                        shooter_entity_id: target_entity_id,
                        slot_id,
                        aim,
                    },
                ));
            }
            KernelCommand::SetTdlMemberships {
                target_entity_id,
                tdl_nets,
            } => {
                self.apply_set_tdl_memberships(
                    (client_seq, source_entity_id),
                    target_entity_id,
                    tdl_nets,
                    applied_commands,
                    rejected_commands,
                    pending_events,
                );
            }
            KernelCommand::DesignateTarget {
                sensor_entity_id,
                target_track_id,
                shooter_entity_ids,
            } => {
                self.apply_designate_target(
                    client_seq,
                    source_entity_id,
                    sensor_entity_id,
                    target_track_id,
                    shooter_entity_ids,
                    applied_commands,
                    rejected_commands,
                    pending_events,
                )?;
            }
            KernelCommand::EmbarkControl {
                carrier_entity_id,
                child_entity_id,
                launch,
            } => {
                self.apply_embark_control(
                    tick,
                    carrier_entity_id,
                    child_entity_id,
                    launch,
                    client_seq,
                    source_entity_id,
                    applied_commands,
                    rejected_commands,
                    pending_events,
                )?;
            }
            _ => {}
        }
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn apply_director_stage1_command(
        &mut self,
        client_seq: u64,
        source_entity_id: EntityId,
        cmd: KernelCommand,
        spatial_dirty: &mut bool,
        applied_commands: &mut usize,
        rejected_commands: &mut Vec<RejectedCommand>,
        pending_events: &mut Vec<(SyncTier, EventSourceKind, FactPayload)>,
    ) -> Result<(), KernelError> {
        match cmd {
            KernelCommand::SetGnssDenialZone {
                zone_id,
                area,
                reason,
            } => {
                self.gnss_denial_zones.insert(zone_id, area);
                *applied_commands += 1;
                pending_events.push((
                    SyncTier::Operational,
                    EventSourceKind::Director,
                    FactPayload::GnssDenialZoneUpdated {
                        zone_id,
                        active: true,
                    },
                ));
                pending_events.push((
                    SyncTier::Operational,
                    EventSourceKind::Director,
                    FactPayload::DirectorAudit {
                        intervention_kind: "set_gnss_denial_zone".to_owned(),
                        target_entity_id: None,
                        zone_id: Some(zone_id),
                        reason,
                    },
                ));
            }
            KernelCommand::ClearGnssDenialZone { zone_id, reason } => {
                if self.gnss_denial_zones.remove(&zone_id).is_some() {
                    *applied_commands += 1;
                    pending_events.push((
                        SyncTier::Operational,
                        EventSourceKind::Director,
                        FactPayload::GnssDenialZoneUpdated {
                            zone_id,
                            active: false,
                        },
                    ));
                    pending_events.push((
                        SyncTier::Operational,
                        EventSourceKind::Director,
                        FactPayload::DirectorAudit {
                            intervention_kind: "clear_gnss_denial_zone".to_owned(),
                            target_entity_id: None,
                            zone_id: Some(zone_id),
                            reason,
                        },
                    ));
                } else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        0,
                        CommandRejectReason::GnssZoneNotFound,
                        rejected_commands,
                        pending_events,
                    );
                }
            }
            KernelCommand::DirectorSpawnEntity { params, reason } => {
                match self.spawn_entity_without_event(&params) {
                    Ok(entity_id) => {
                        *spatial_dirty = true;
                        *applied_commands += 1;
                        pending_events.push((
                            SyncTier::Tactical,
                            EventSourceKind::Director,
                            FactPayload::EntitySpawned {
                                entity_id,
                                template_hash: params.template_hash,
                                faction_id: params.faction_id,
                            },
                        ));
                        pending_events.push((
                            SyncTier::Operational,
                            EventSourceKind::Director,
                            FactPayload::DirectorAudit {
                                intervention_kind: "spawn_entity".to_owned(),
                                target_entity_id: Some(entity_id),
                                zone_id: None,
                                reason,
                            },
                        ));
                    }
                    Err(KernelError::EntityIdExhausted) => {
                        return Err(KernelError::EntityIdExhausted);
                    }
                    Err(_) => {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            0,
                            CommandRejectReason::InvalidDirectorParams,
                            rejected_commands,
                            pending_events,
                        );
                    }
                }
            }
            KernelCommand::DirectorDespawnEntity {
                target_entity_id,
                reason,
            } => match self.despawn_entity_inner(target_entity_id, pending_events) {
                Ok(faction_id) => {
                    *spatial_dirty = true;
                    *applied_commands += 1;
                    pending_events.push((
                        SyncTier::Tactical,
                        EventSourceKind::Director,
                        FactPayload::EntityDespawned {
                            entity_id: target_entity_id,
                            faction_id,
                        },
                    ));
                    pending_events.push((
                        SyncTier::Operational,
                        EventSourceKind::Director,
                        FactPayload::DirectorAudit {
                            intervention_kind: "despawn_entity".to_owned(),
                            target_entity_id: Some(target_entity_id),
                            zone_id: None,
                            reason,
                        },
                    ));
                }
                Err(reject_reason) => {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
                        reject_reason,
                        rejected_commands,
                        pending_events,
                    );
                }
            },
            KernelCommand::DirectorSetEntityJamming {
                target_entity_id,
                jamming_ratio,
                reason,
            } => {
                if !jamming_ratio.is_finite() || !(0.0..=1.0).contains(&jamming_ratio) {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
                        CommandRejectReason::InvalidDirectorParams,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                }
                let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
                        CommandRejectReason::EntityNotFound,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                };
                match self.ecs.get::<&mut CommsRuntimeComponent>(handle) {
                    Ok(mut comms) => {
                        comms.jamming_ratio = canonicalize_f32(jamming_ratio);
                        *applied_commands += 1;
                        pending_events.push((
                            SyncTier::Operational,
                            EventSourceKind::Director,
                            FactPayload::DirectorAudit {
                                intervention_kind: "set_entity_jamming".to_owned(),
                                target_entity_id: Some(target_entity_id),
                                zone_id: None,
                                reason,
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
            KernelCommand::DirectorSetSubsystemDamage {
                target_entity_id,
                subsystem_flags,
                reason,
            } => {
                let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                    push_command_rejection(
                        client_seq,
                        source_entity_id,
                        target_entity_id,
                        CommandRejectReason::EntityNotFound,
                        rejected_commands,
                        pending_events,
                    );
                    return Ok(());
                };
                match self.ecs.get::<&mut IntegrityComponent>(handle) {
                    Ok(mut int) => {
                        int.subsystem_flags = subsystem_flags;
                        let overall_ratio_milli = (int.overall_ratio * 1000.0).round() as u16;
                        drop(int);
                        *applied_commands += 1;
                        let fault_channel = EffectChannelId::try_new("DIRECTOR_FAULT")?;
                        pending_events.push((
                            SyncTier::Tactical,
                            EventSourceKind::Director,
                            FactPayload::EntityDamaged {
                                target_entity_id,
                                channel: fault_channel,
                                overall_ratio_milli,
                                subsystem_flags,
                            },
                        ));
                        pending_events.push((
                            SyncTier::Operational,
                            EventSourceKind::Director,
                            FactPayload::DirectorAudit {
                                intervention_kind: "set_subsystem_damage".to_owned(),
                                target_entity_id: Some(target_entity_id),
                                zone_id: None,
                                reason,
                            },
                        ));
                    }
                    Err(_) => {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::NoIntegrityComponent,
                            rejected_commands,
                            pending_events,
                        );
                    }
                }
            }
            _ => {
                return Err(KernelError::InvalidRuntimeParam {
                    entity_id: source_entity_id,
                    field: "KernelCommand",
                    reason: "non-director command passed to apply_director_stage1_command",
                });
            }
        }
        Ok(())
    }

    fn stage_4_kinematics_terrain_resources_and_index(
        &mut self,
        tick: u64,
    ) -> Result<Stage4Outcome, KernelError> {
        let dt_sec = self.clock.fixed_dt_sec();
        let sim_time_sec = (tick as f64) * dt_sec;
        let mut moved_entities = 0usize;
        let mut missing_dem_tiles = BTreeSet::new();
        let mut completed_deploys = Vec::new();

        // Strictly iterate ascending EntityId; disjoint struct borrows avoid cloning entity lists.
        for (&entity_id, &handle) in &self.ordered_entities {
            if let Ok(mut posture) = self.ecs.get::<&mut PostureComponent>(handle) {
                if posture.deploy_remaining_ticks > 0 {
                    posture.deploy_remaining_ticks -= 1;
                    if posture.deploy_remaining_ticks == 0
                        && posture.posture == PostureState::Deploying
                    {
                        posture.posture = PostureState::Combat;
                        completed_deploys.push(entity_id);
                    }
                }
            }

            if let Ok(mut effs) = self.ecs.get::<&mut EffectorSlotSet>(handle) {
                for slot in &mut effs.slots {
                    slot.cooldown_remaining_ticks = slot.cooldown_remaining_ticks.saturating_sub(1);
                }
            }

            if let Ok(mut resources) = self.ecs.get::<&mut ResourcePoolSet>(handle) {
                for pool in resources.pools.values_mut() {
                    pool.step_regen(dt_sec);
                }
            }

            if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
                continue;
            }

            if let Ok((tf, kin, comms_opt, integrity_opt, posture_opt, identity)) =
                self.ecs.query_one_mut::<(
                    &mut TransformComponent,
                    &mut KinematicsStateComponent,
                    Option<&mut CommsRuntimeComponent>,
                    Option<&IntegrityComponent>,
                    Option<&PostureComponent>,
                    &IdentityComponent,
                )>(handle)
            {
                let visual_matching_intact = match integrity_opt {
                    Some(int) => {
                        int.overall_ratio > 0.0
                            && !int.subsystem_flags.contains(SubsystemMask::POWER)
                            && !int.subsystem_flags.contains(SubsystemMask::SENSOR)
                    }
                    None => true,
                };
                let mobility_impaired = integrity_opt.is_some_and(|int| {
                    int.overall_ratio <= 0.0 || int.subsystem_flags.contains(SubsystemMask::MOBILITY)
                });
                let effective_intent = if mobility_impaired {
                    MotionIntent::HOLD_ZERO
                } else if posture_opt.is_some_and(|p| p.posture == PostureState::Stealth) {
                    let mult = self
                        .catalog
                        .get_template_by_hash(&identity.template_hash)
                        .and_then(|t| t.components().posture())
                        .map_or(1.0, |p| p.stealth_speed_mult());
                    MotionIntent::try_new(
                        kin.intent.throttle() * mult,
                        kin.intent.yaw_rate_rps(),
                        kin.intent.pitch_or_climb(),
                    )?
                } else {
                    kin.intent
                };
                let sample = step_kinematics_with_env(
                    &mut tf.transform,
                    &mut kin.kinematics,
                    effective_intent,
                    &*self.env,
                    sim_time_sec,
                    dt_sec,
                )?;
                if let Some(tile) = sample.missing_tile_warning() {
                    missing_dem_tiles.insert(tile);
                }
                if let Some(comms) = comms_opt {
                    step_mobile_pnt_drift(
                        entity_id,
                        &mut tf.transform,
                        &kin.kinematics,
                        comms,
                        &sample,
                        visual_matching_intact,
                        dt_sec,
                    )?;
                }
                moved_entities += 1;
            }
        }

        // Rebuild 3D spatial index from post-Stage-4 world transforms before Stage 5 sensors query it.
        self.rebuild_spatial_index()?;

        Ok(Stage4Outcome {
            moved_entities,
            missing_dem_tiles,
            completed_deploys,
        })
    }

    #[inline]
    fn stage_7_finalize_hash(&self) -> Result<ContentHash, KernelError> {
        self.compute_state_hash()
    }
}
