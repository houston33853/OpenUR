//! Stage 3 `ControlSlot` 4-mode possession state machine, lease mutex & link-loss fallback
//! (`DOMAIN_AND_DATA_MODEL.md §3.3`, `DYNAMIC_ARCHITECTURE.md §2 Stage 3, §3.1–§3.2`, Step `1.2c.2`).
//!
//! Invariants:
//! 1. **Slot-Granular Possession (`Lesson 5`)**: Leases lock individual `(EntityId, slot_id)` slots
//!    rather than whole entities, enabling multi-seat composite platforms (e.g. helm + deck ops).
//! 2. **4-Tier Priority (`HumanRemote > SimulatedOperatorAI > OnboardAI > ScriptedBot`)**:
//!    - `HumanRemote` may preempt an active `SimulatedOperatorAI` lease (saving the operator in
//!      `standby_operator_session_id` for seamless handback on voluntary `ReleaseControlLease`),
//!      while concurrent `HumanRemote` vs `HumanRemote` or `SimulatedOperatorAI` vs any remote lock
//!      is deterministically rejected (`SlotAlreadyLocked`).
//! 3. **Zero-Jump Link-Loss & Watchdog Revocation**: When `Stage 2` marks `LinkState::Lost`, an
//!    entity embarks, or `tick - last_heartbeat_tick > lease_timeout_ticks`, `Stage 3` immediately
//!    revokes the monotonic `lease_token`, falls back to `OnboardAI` (or `ScriptedBot`), levels
//!    transient remote stick rates without resetting `EntityId`, `pos_ecef`, or `vel_ecef`, and
//!    permanently rejects delayed historical `ControlSlotInput` packets carrying the old token.

use serde::{Deserialize, Serialize};

use our_schema::Identifier;
use our_spatial::{EntityId, MotionIntent};

use crate::components::{
    ActiveControlMode, CommsRuntimeComponent, ControlLease, ControlSlotSet, EmbarkedInComponent,
    KinematicsStateComponent, LinkState,
};
use crate::events::{ControlFallbackReason, EventSourceKind, FactPayload, SyncTier};
use crate::pipeline::{push_command_rejection, CommandRejectReason, RejectedCommand};
use crate::{KernelError, SimWorld};

/// Default remote control lease watchdog timeout (`40 ticks` = `2.0 s` at `50 ms/tick`).
pub const DEFAULT_LEASE_TIMEOUT_TICKS: u64 = 40;

/// Remote controller role requesting a `ControlSlot` lease (`DYNAMIC_ARCHITECTURE.md §3.1`).
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub enum RemoteControlKind {
    SimulatedOperatorAI,
    HumanRemote,
}

impl RemoteControlKind {
    #[inline]
    pub const fn to_active_mode(self) -> ActiveControlMode {
        match self {
            Self::SimulatedOperatorAI => ActiveControlMode::SimulatedOperatorAI,
            Self::HumanRemote => ActiveControlMode::HumanRemote,
        }
    }

    #[inline]
    pub const fn event_source(self) -> EventSourceKind {
        match self {
            Self::SimulatedOperatorAI => EventSourceKind::Agent,
            Self::HumanRemote => EventSourceKind::Player,
        }
    }
}

pub(crate) enum QueuedSlotCommand {
    AcquireLease {
        target_entity_id: EntityId,
        slot_id: Identifier,
        holder_session_id: u64,
        kind: RemoteControlKind,
    },
    ReleaseLease {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
    },
    Heartbeat {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
    },
    ControlInput {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
        intent: MotionIntent,
    },
    SetLocalMode {
        target_entity_id: EntityId,
        slot_id: Identifier,
        use_onboard_ai: bool,
    },
    AcquireOnboardAi {
        target_entity_id: EntityId,
        slot_id: Identifier,
        holder_session_id: u64,
    },
    ReleaseOnboardAi {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
    },
    OnboardAiHeartbeat {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
    },
    OnboardAiControlInput {
        target_entity_id: EntityId,
        slot_id: Identifier,
        lease_token: u64,
        intent: MotionIntent,
    },
}

pub(crate) struct Stage3Outcome {
    pub applied_commands: usize,
    pub rejected_commands: Vec<RejectedCommand>,
    pub events: Vec<(SyncTier, EventSourceKind, FactPayload)>,
}

/// Level off transient remote turn/dive stick rates upon fallback to local autonomy without
/// altering authoritative `pos_ecef` or `vel_ecef` (`DYNAMIC_ARCHITECTURE.md §3.1`).
#[inline]
fn stabilize_fallback_intent(ecs: &mut hecs::World, handle: hecs::Entity) {
    if let Ok(mut kin) = ecs.get::<&mut KinematicsStateComponent>(handle) {
        let safe_throttle = kin.intent.throttle().max(0.0);
        if let Ok(safe_intent) = MotionIntent::try_new(safe_throttle, 0.0, 0.0) {
            kin.intent = safe_intent;
        }
    }
}

impl SimWorld {
    /// Execute Stage 3:
    /// 1. Revoke any remote leases invalidated by `Stage 2` link loss, embarkation, or watchdog timeout;
    /// 2. Arbitrate queued `ControlSlot` lease, heartbeat, input, and local-mode commands in canonical order.
    pub(crate) fn evaluate_stage_3_control_slots(
        &mut self,
        tick: u64,
        slot_cmds: Vec<((u64, EntityId), QueuedSlotCommand)>,
    ) -> Result<Stage3Outcome, KernelError> {
        let mut applied_commands = 0usize;
        let mut rejected_commands = Vec::new();
        let mut events = Vec::new();
        let timeout_ticks = self.lease_timeout_ticks;

        // Pass 3a: Automatic link-loss, embarkation, and watchdog timeout revocations
        // in strictly ascending (EntityId, slot_id) order.
        for (&entity_id, &handle) in &self.ordered_entities {
            let embarked = self.ecs.get::<&EmbarkedInComponent>(handle).is_ok();
            let link_alive = self
                .ecs
                .get::<&CommsRuntimeComponent>(handle)
                .is_ok_and(|c| c.link_state != LinkState::Lost);

            let mut needs_stabilize = false;
            if let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) {
                for slot in slot_set.slots.values_mut() {
                    if let Some(lease) = slot.active_lease {
                        let fallback_reason = if embarked {
                            Some(ControlFallbackReason::EntityEmbarked)
                        } else if !link_alive {
                            Some(ControlFallbackReason::CommsLost)
                        } else if tick.saturating_sub(lease.last_heartbeat_tick) > timeout_ticks {
                            Some(ControlFallbackReason::LeaseTimeout)
                        } else {
                            None
                        };

                        if let Some(reason) = fallback_reason {
                            let fallback_mode = slot.default_local_mode();
                            slot.active_lease = None;
                            slot.standby_operator_session_id = None;
                            slot.active_mode = fallback_mode;
                            needs_stabilize |= slot.drives_kinematics;
                            events.push((
                                SyncTier::Tactical,
                                EventSourceKind::Rule,
                                FactPayload::ControlLeaseFallback {
                                    entity_id,
                                    slot_id: slot.slot_id.clone(),
                                    revoked_token: lease.lease_token,
                                    reason,
                                    fallback_mode,
                                },
                            ));
                        }
                    }

                    // External front-line `OnboardAI` watchdog (`1.4b.0`): completely immune to
                    // remote C2 `LinkState::Lost`, revoked ONLY on embarkation or heartbeat stall,
                    // degrading local slot control from `OnboardAI -> ScriptedBot` (`DYNAMIC_ARCHITECTURE.md §3.1`).
                    if let Some(ob_lease) = slot.onboard_ai_lease {
                        let ob_reason = if embarked {
                            Some(ControlFallbackReason::EntityEmbarked)
                        } else if tick.saturating_sub(ob_lease.last_heartbeat_tick) > timeout_ticks
                        {
                            Some(ControlFallbackReason::LeaseTimeout)
                        } else {
                            None
                        };

                        if let Some(reason) = ob_reason {
                            slot.onboard_ai_lease = None;
                            if slot.active_lease.is_none() {
                                slot.active_mode = ActiveControlMode::ScriptedBot;
                                needs_stabilize |= slot.drives_kinematics;
                            }
                            events.push((
                                SyncTier::Tactical,
                                EventSourceKind::Rule,
                                FactPayload::ControlLeaseFallback {
                                    entity_id,
                                    slot_id: slot.slot_id.clone(),
                                    revoked_token: ob_lease.lease_token,
                                    reason,
                                    fallback_mode: slot.active_mode,
                                },
                            ));
                        }
                    }
                }
            }

            if needs_stabilize {
                stabilize_fallback_intent(&mut self.ecs, handle);
            }
        }

        // Pass 3b: Arbitrate queued Stage 3 commands in canonical (client_seq, source_entity_id) order.
        for ((client_seq, source_entity_id), cmd) in slot_cmds {
            match cmd {
                QueuedSlotCommand::AcquireLease {
                    target_entity_id,
                    slot_id,
                    holder_session_id,
                    kind,
                } => {
                    let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityEmbarked,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    }
                    let link_alive = self
                        .ecs
                        .get::<&CommsRuntimeComponent>(handle)
                        .is_ok_and(|c| c.link_state != LinkState::Lost);

                    // Validate slot eligibility & contention before minting a monotonic token.
                    let (preempted_holder, drives_kinematics) = {
                        let Ok(slot_set) = self.ecs.get::<&ControlSlotSet>(handle) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        let Some(slot) = slot_set.slots.get(&slot_id) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        if !slot.allow_remote_takeover {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::RemoteTakeoverDisallowed,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                        if !link_alive {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::CommsLinkLost,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                        let preempted = match slot.active_mode {
                            ActiveControlMode::HumanRemote => {
                                push_command_rejection(
                                    client_seq,
                                    source_entity_id,
                                    target_entity_id,
                                    CommandRejectReason::SlotAlreadyLocked,
                                    &mut rejected_commands,
                                    &mut events,
                                );
                                continue;
                            }
                            ActiveControlMode::SimulatedOperatorAI => match kind {
                                RemoteControlKind::SimulatedOperatorAI => {
                                    push_command_rejection(
                                        client_seq,
                                        source_entity_id,
                                        target_entity_id,
                                        CommandRejectReason::SlotAlreadyLocked,
                                        &mut rejected_commands,
                                        &mut events,
                                    );
                                    continue;
                                }
                                RemoteControlKind::HumanRemote => {
                                    slot.active_lease.map(|l| l.holder_session_id)
                                }
                            },
                            ActiveControlMode::OnboardAI | ActiveControlMode::ScriptedBot => None,
                        };
                        (preempted, slot.drives_kinematics)
                    };

                    let lease_token = self.allocate_lease_token()?;
                    let new_mode = kind.to_active_mode();
                    if let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) {
                        if let Some(slot) = slot_set.slots.get_mut(&slot_id) {
                            if let Some(prev_op) = preempted_holder {
                                slot.standby_operator_session_id = Some(prev_op);
                            }
                            slot.active_mode = new_mode;
                            slot.active_lease = Some(ControlLease {
                                lease_token,
                                holder_session_id,
                                acquired_tick: tick,
                                last_heartbeat_tick: tick,
                            });
                        }
                    }
                    // When HumanRemote preempts an active SimulatedOperatorAI on a flight/helm slot,
                    // level transient angular/climb stick rates until the human's own input arrives.
                    if preempted_holder.is_some() && drives_kinematics {
                        stabilize_fallback_intent(&mut self.ecs, handle);
                    }
                    applied_commands += 1;
                    events.push((
                        SyncTier::Tactical,
                        kind.event_source(),
                        FactPayload::ControlLeaseAcquired {
                            entity_id: target_entity_id,
                            slot_id,
                            holder_session_id,
                            active_mode: new_mode,
                            lease_token,
                            preempted_operator: preempted_holder.is_some(),
                        },
                    ));
                }

                QueuedSlotCommand::ReleaseLease {
                    target_entity_id,
                    slot_id,
                    lease_token,
                } => {
                    let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    let link_alive = self
                        .ecs
                        .get::<&CommsRuntimeComponent>(handle)
                        .is_ok_and(|c| c.link_state != LinkState::Lost);

                    let release_plan = {
                        let Ok(slot_set) = self.ecs.get::<&ControlSlotSet>(handle) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        let Some(slot) = slot_set.slots.get(&slot_id) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        if slot.active_lease.map(|l| l.lease_token) != Some(lease_token) {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::InvalidOrExpiredLease,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                        let restore_op = if slot.active_mode == ActiveControlMode::HumanRemote
                            && link_alive
                        {
                            slot.standby_operator_session_id
                        } else {
                            None
                        };
                        (
                            slot.active_mode,
                            restore_op,
                            slot.default_local_mode(),
                            slot.drives_kinematics,
                        )
                    };

                    let (prev_mode, restore_op, fallback_local_mode, drives_kinematics) =
                        release_plan;
                    let restored_token = match restore_op {
                        Some(_) => Some(self.allocate_lease_token()?),
                        None => None,
                    };

                    let new_mode = match (restore_op, restored_token) {
                        (Some(op_session), Some(new_tok)) => {
                            if let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) {
                                if let Some(slot) = slot_set.slots.get_mut(&slot_id) {
                                    slot.standby_operator_session_id = None;
                                    slot.active_mode = ActiveControlMode::SimulatedOperatorAI;
                                    slot.active_lease = Some(ControlLease {
                                        lease_token: new_tok,
                                        holder_session_id: op_session,
                                        acquired_tick: tick,
                                        last_heartbeat_tick: tick,
                                    });
                                }
                            }
                            ActiveControlMode::SimulatedOperatorAI
                        }
                        _ => {
                            if let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) {
                                if let Some(slot) = slot_set.slots.get_mut(&slot_id) {
                                    slot.standby_operator_session_id = None;
                                    slot.active_lease = None;
                                    slot.active_mode = fallback_local_mode;
                                }
                            }
                            fallback_local_mode
                        }
                    };

                    if drives_kinematics {
                        stabilize_fallback_intent(&mut self.ecs, handle);
                    }
                    let src = if prev_mode == ActiveControlMode::SimulatedOperatorAI {
                        EventSourceKind::Agent
                    } else {
                        EventSourceKind::Player
                    };
                    applied_commands += 1;
                    events.push((
                        SyncTier::Tactical,
                        src,
                        FactPayload::ControlLeaseReleased {
                            entity_id: target_entity_id,
                            slot_id,
                            released_token: lease_token,
                            new_mode,
                            restored_lease_token: restored_token,
                        },
                    ));
                }

                QueuedSlotCommand::Heartbeat {
                    target_entity_id,
                    slot_id,
                    lease_token,
                } => {
                    let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::ControlSlotNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    let Some(slot) = slot_set.slots.get_mut(&slot_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::ControlSlotNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    match &mut slot.active_lease {
                        Some(lease) if lease.lease_token == lease_token => {
                            lease.last_heartbeat_tick = tick;
                            applied_commands += 1;
                        }
                        _ => {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::InvalidOrExpiredLease,
                                &mut rejected_commands,
                                &mut events,
                            );
                        }
                    }
                }

                QueuedSlotCommand::ControlInput {
                    target_entity_id,
                    slot_id,
                    lease_token,
                    intent,
                } => {
                    let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityEmbarked,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    }

                    let active_mode = {
                        let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        let Some(slot) = slot_set.slots.get_mut(&slot_id) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        let Some(lease) = &mut slot.active_lease else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::InvalidOrExpiredLease,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        if lease.lease_token != lease_token {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::InvalidOrExpiredLease,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                        if !slot.drives_kinematics {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::NotKinematic,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                        lease.last_heartbeat_tick = tick;
                        slot.active_mode
                    };

                    match self.ecs.get::<&mut KinematicsStateComponent>(handle) {
                        Ok(mut kin) => {
                            kin.intent = intent;
                            applied_commands += 1;
                            let src = if active_mode == ActiveControlMode::SimulatedOperatorAI {
                                EventSourceKind::Agent
                            } else {
                                EventSourceKind::Player
                            };
                            events.push((
                                SyncTier::Unit,
                                src,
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
                                &mut rejected_commands,
                                &mut events,
                            );
                        }
                    }
                }

                QueuedSlotCommand::SetLocalMode {
                    target_entity_id,
                    slot_id,
                    use_onboard_ai,
                } => {
                    let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::ControlSlotNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    let Some(slot) = slot_set.slots.get_mut(&slot_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::ControlSlotNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    if slot.active_lease.is_some() {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::SlotAlreadyLocked,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    }
                    if use_onboard_ai && slot.onboard_ai_id.is_none() {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::OnboardAiNotConfigured,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    }
                    let new_mode = if use_onboard_ai {
                        ActiveControlMode::OnboardAI
                    } else {
                        ActiveControlMode::ScriptedBot
                    };
                    slot.active_mode = new_mode;
                    applied_commands += 1;
                    events.push((
                        SyncTier::Tactical,
                        EventSourceKind::Player,
                        FactPayload::LocalControlModeChanged {
                            entity_id: target_entity_id,
                            slot_id,
                            new_mode,
                        },
                    ));
                }

                QueuedSlotCommand::AcquireOnboardAi {
                    target_entity_id,
                    slot_id,
                    holder_session_id,
                } => {
                    let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityEmbarked,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    }
                    // A single onboard edge-compute process cannot inhabit two separate physical platforms.
                    if let Some(bound_eid) = self.onboard_bound_entity_for_session(holder_session_id)
                    {
                        if bound_eid != target_entity_id {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::SlotAlreadyLocked,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                    }

                    {
                        let Ok(slot_set) = self.ecs.get::<&ControlSlotSet>(handle) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        let Some(slot) = slot_set.slots.get(&slot_id) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        if slot.onboard_ai_id.is_none() {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::OnboardAiNotConfigured,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                        if slot.onboard_ai_lease.is_some() {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::SlotAlreadyLocked,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                    }

                    let lease_token = self.allocate_lease_token()?;
                    let mut resulting_mode = ActiveControlMode::OnboardAI;
                    if let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) {
                        if let Some(slot) = slot_set.slots.get_mut(&slot_id) {
                            slot.onboard_ai_lease = Some(ControlLease {
                                lease_token,
                                holder_session_id,
                                acquired_tick: tick,
                                last_heartbeat_tick: tick,
                            });
                            if slot.active_lease.is_none() {
                                slot.active_mode = ActiveControlMode::OnboardAI;
                            }
                            resulting_mode = slot.active_mode;
                        }
                    }
                    applied_commands += 1;
                    events.push((
                        SyncTier::Tactical,
                        EventSourceKind::Agent,
                        FactPayload::ControlLeaseAcquired {
                            entity_id: target_entity_id,
                            slot_id,
                            holder_session_id,
                            active_mode: resulting_mode,
                            lease_token,
                            preempted_operator: false,
                        },
                    ));
                }

                QueuedSlotCommand::ReleaseOnboardAi {
                    target_entity_id,
                    slot_id,
                    lease_token,
                } => {
                    let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    let (new_mode, should_stabilize) = {
                        let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        let Some(slot) = slot_set.slots.get_mut(&slot_id) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        if slot.onboard_ai_lease.map(|l| l.lease_token) != Some(lease_token) {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::InvalidOrExpiredLease,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                        slot.onboard_ai_lease = None;
                        let mut stab = false;
                        if slot.active_lease.is_none() {
                            slot.active_mode = ActiveControlMode::ScriptedBot;
                            stab = slot.drives_kinematics;
                        }
                        (slot.active_mode, stab)
                    };

                    if should_stabilize {
                        stabilize_fallback_intent(&mut self.ecs, handle);
                    }
                    applied_commands += 1;
                    events.push((
                        SyncTier::Tactical,
                        EventSourceKind::Agent,
                        FactPayload::ControlLeaseReleased {
                            entity_id: target_entity_id,
                            slot_id,
                            released_token: lease_token,
                            new_mode,
                            restored_lease_token: None,
                        },
                    ));
                }

                QueuedSlotCommand::OnboardAiHeartbeat {
                    target_entity_id,
                    slot_id,
                    lease_token,
                } => {
                    let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::ControlSlotNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    let Some(slot) = slot_set.slots.get_mut(&slot_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::ControlSlotNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    match &mut slot.onboard_ai_lease {
                        Some(lease) if lease.lease_token == lease_token => {
                            lease.last_heartbeat_tick = tick;
                            applied_commands += 1;
                        }
                        _ => {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::InvalidOrExpiredLease,
                                &mut rejected_commands,
                                &mut events,
                            );
                        }
                    }
                }

                QueuedSlotCommand::OnboardAiControlInput {
                    target_entity_id,
                    slot_id,
                    lease_token,
                    intent,
                } => {
                    let Some(&handle) = self.ordered_entities.get(&target_entity_id) else {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityNotFound,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    };
                    if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
                        push_command_rejection(
                            client_seq,
                            source_entity_id,
                            target_entity_id,
                            CommandRejectReason::EntityEmbarked,
                            &mut rejected_commands,
                            &mut events,
                        );
                        continue;
                    }

                    {
                        let Ok(mut slot_set) = self.ecs.get::<&mut ControlSlotSet>(handle) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        let Some(slot) = slot_set.slots.get_mut(&slot_id) else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::ControlSlotNotFound,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        let Some(ob_lease) = &mut slot.onboard_ai_lease else {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::InvalidOrExpiredLease,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        };
                        if ob_lease.lease_token != lease_token {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::InvalidOrExpiredLease,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                        // Keep hot-standby heartbeat alive even while a remote operator holds `active_lease`.
                        ob_lease.last_heartbeat_tick = tick;
                        if slot.active_mode != ActiveControlMode::OnboardAI {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::SlotAlreadyLocked,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                        if !slot.drives_kinematics {
                            push_command_rejection(
                                client_seq,
                                source_entity_id,
                                target_entity_id,
                                CommandRejectReason::NotKinematic,
                                &mut rejected_commands,
                                &mut events,
                            );
                            continue;
                        }
                    }

                    match self.ecs.get::<&mut KinematicsStateComponent>(handle) {
                        Ok(mut kin) => {
                            kin.intent = intent;
                            applied_commands += 1;
                            events.push((
                                SyncTier::Unit,
                                EventSourceKind::Agent,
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
                                &mut rejected_commands,
                                &mut events,
                            );
                        }
                    }
                }
            }
        }

        Ok(Stage3Outcome {
            applied_commands,
            rejected_commands,
            events,
        })
    }
}
