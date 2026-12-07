use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::Arc;

use glam::Quat;
use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, CommsBearerKind, CommsBearerSpec, CommsSpec,
    ComponentBundle, ComponentBundleParts, ControlSlotSpec, EchelonLevel, EmconLevel,
    EntityTemplate, FactionId, Identifier, IdentitySpec, KinematicsSpec, PresentationSpec,
    ProtectedStatus, ProvenanceKind, ProvenanceMeta, RoEPolicy, SymbolTemplateSpec, TransformSpec,
};
use our_spatial::{
    lla_to_ecef, AnalyticalRidgeEnv, EnvProvider, KinematicEnvelope, LlaCoord, MobilityDomain,
    MotionIntent, SpaceZoneId, TransformEcef,
};

use our_sim_kernel::{
    ActiveControlMode, CommandRejectReason, CommsRuntimeComponent, ControlFallbackReason,
    ControlSlotSet, EventSourceKind, FactPayload, KernelCommand, KernelInputEnvelope,
    KinematicsStateComponent, LinkState, RemoteControlKind, SessionClock, SimWorld, SpawnParams,
    TransformComponent, WorldSnapshot,
};

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

fn starter_catalog() -> CatalogRegistry {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("our-schema/examples/starter_catalog.toml");
    our_schema::CatalogManifest::load_registry_from_toml_file(&path).unwrap()
}

fn make_multi_slot_carrier_template() -> EntityTemplate {
    let env = KinematicEnvelope::try_new(-4.0, 20.0, 2.0, 3.0, 0.0, 0.3, 0.0, 0.8).unwrap();
    let comms = CommsSpec::try_new(
        vec![CommsBearerSpec::try_new(
            id("satcom_ka"),
            CommsBearerKind::Satcom,
            38_000_000.0,
            10_000_000,
            false,
        )
        .unwrap()],
        BTreeSet::from([id("tdl_fleet")]),
        EmconLevel::Delta,
        true,
        2,
        0.1,
        false,
    )
    .unwrap();

    EntityTemplate::try_new(
        id("our:surface/multi_slot_usv"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Node 1.2c.2 ControlSlot Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 15.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Surface, env)),
            comms: Some(comms),
            control_slots: vec![
                ControlSlotSpec {
                    slot_id: id("helm"),
                    fallback_bot_id: id("bot_station_keep"),
                    default_onboard_ai_id: Some(id("ai_surface_nav")),
                    allow_remote_takeover: true,
                },
                ControlSlotSpec {
                    slot_id: id("deck_ops"),
                    fallback_bot_id: id("bot_deck_safe"),
                    default_onboard_ai_id: None, // ScriptedBot only!
                    allow_remote_takeover: true,
                },
                ControlSlotSpec {
                    slot_id: id("reactor_safety"),
                    fallback_bot_id: id("bot_scram_guard"),
                    default_onboard_ai_id: None,
                    allow_remote_takeover: false, // Locked against remote takeover!
                },
            ],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Surface,
                default_echelon: EchelonLevel::Individual,
                function_code: id("usv_carrier"),
            },
            [12.0, 4.0, 3.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap()
}

fn make_gcs_template() -> EntityTemplate {
    let comms = CommsSpec::try_new(
        vec![CommsBearerSpec::try_new(
            id("uhf_los"),
            CommsBearerKind::RadioRf,
            100_000.0,
            5_000_000,
            true,
        )
        .unwrap()],
        BTreeSet::from([id("tdl_swarm_mesh")]),
        EmconLevel::Delta,
        false,
        0,
        0.0,
        true,
    )
    .unwrap();
    EntityTemplate::try_new(
        id("our:ground/c2_station"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Node 1.2c.2 GCS Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 8.0).unwrap()),
            comms: Some(comms),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("c2_gcs"),
            },
            [4.0, 4.0, 3.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap()
}

#[test]
fn four_mode_lifecycle_human_preemption_handback_and_mutex_contention() {
    let mut catalog = starter_catalog();
    let carrier_hash = catalog
        .register_template(make_multi_slot_carrier_template())
        .unwrap();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 500.0, 15_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    let usv_id = world
        .spawn_entity(SpawnParams {
            template_hash: carrier_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.0, 122.1, 0.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let usv_h = world.ecs_handle(usv_id).unwrap();

    // Tick 1: Switch `helm` OnboardAI -> ScriptedBot -> OnboardAI; try invalid OnboardAI on `deck_ops`:
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: usv_id,
            command: KernelCommand::SetLocalControlMode {
                target_entity_id: usv_id,
                slot_id: id("helm"),
                use_onboard_ai: false,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 2,
            source_entity_id: usv_id,
            command: KernelCommand::SetLocalControlMode {
                target_entity_id: usv_id,
                slot_id: id("deck_ops"),
                use_onboard_ai: true, // Not configured on deck_ops!
            },
        })
        .unwrap();
    let r1 = world.step_one_tick().unwrap();
    assert_eq!(r1.rejected_commands.len(), 1);
    assert_eq!(
        r1.rejected_commands[0].reason,
        CommandRejectReason::OnboardAiNotConfigured
    );
    assert_eq!(
        world
            .ecs()
            .get::<&ControlSlotSet>(usv_h)
            .unwrap()
            .slots[&id("helm")]
            .active_mode,
        ActiveControlMode::ScriptedBot
    );

    // Tick 2: SimulatedOperatorAI #10 acquires `helm` (token=1), while SimulatedOperatorAI #11 loses mutex!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 10,
            source_entity_id: 10,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: usv_id,
                slot_id: id("helm"),
                holder_session_id: 10,
                kind: RemoteControlKind::SimulatedOperatorAI,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 11,
            source_entity_id: 11,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: usv_id,
                slot_id: id("helm"),
                holder_session_id: 11,
                kind: RemoteControlKind::SimulatedOperatorAI,
            },
        })
        .unwrap();
    let r2 = world.step_one_tick().unwrap();
    assert_eq!(r2.rejected_commands.len(), 1);
    assert_eq!(
        r2.rejected_commands[0].reason,
        CommandRejectReason::SlotAlreadyLocked
    );
    {
        let s = &world.ecs().get::<&ControlSlotSet>(usv_h).unwrap().slots[&id("helm")];
        assert_eq!(s.active_mode, ActiveControlMode::SimulatedOperatorAI);
        assert_eq!(s.active_lease.unwrap().lease_token, 1);
        assert_eq!(s.active_lease.unwrap().holder_session_id, 10);
    }

    // Rival HumanRemote #88, stale token=1 input, AND unslotted SetMotionIntent bypass attempt
    // are ALL rejected!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 3,
            client_seq: 20,
            source_entity_id: 99,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: usv_id,
                slot_id: id("helm"),
                holder_session_id: 99,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 3,
            client_seq: 21,
            source_entity_id: 88,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: usv_id,
                slot_id: id("helm"),
                holder_session_id: 88,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 3,
            client_seq: 22,
            source_entity_id: 10,
            command: KernelCommand::ControlSlotInput {
                target_entity_id: usv_id,
                slot_id: id("helm"),
                lease_token: 1, // preempted old token!
                intent: MotionIntent::try_new(1.0, 0.0, 0.0).unwrap(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 3,
            client_seq: 23,
            source_entity_id: 77,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: usv_id, // unslotted bypass while locked!
                intent: MotionIntent::try_new(1.0, 0.2, 0.0).unwrap(),
            },
        })
        .unwrap();
    let r3 = world.step_one_tick().unwrap();
    assert_eq!(r3.rejected_commands.len(), 3);
    assert_eq!(
        r3.rejected_commands[0].reason,
        CommandRejectReason::SlotAlreadyLocked
    );
    assert_eq!(
        r3.rejected_commands[1].reason,
        CommandRejectReason::SlotAlreadyLocked
    );
    assert_eq!(
        r3.rejected_commands[2].reason,
        CommandRejectReason::InvalidOrExpiredLease
    );
    {
        let s = &world.ecs().get::<&ControlSlotSet>(usv_h).unwrap().slots[&id("helm")];
        assert_eq!(s.active_mode, ActiveControlMode::HumanRemote);
        assert_eq!(s.active_lease.unwrap().lease_token, 2);
        assert_eq!(s.standby_operator_session_id, Some(10));
    }

    // Tick 4: HumanRemote #99 voluntarily releases token=2 -> seamlessly hands back to SimulatedOperatorAI #10
    // with fresh monotonic token=3!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 4,
            client_seq: 30,
            source_entity_id: 99,
            command: KernelCommand::ReleaseControlLease {
                target_entity_id: usv_id,
                slot_id: id("helm"),
                lease_token: 2,
            },
        })
        .unwrap();
    let r4 = world.step_one_tick().unwrap();
    assert!(r4.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::ControlLeaseReleased {
            released_token: 2,
            new_mode: ActiveControlMode::SimulatedOperatorAI,
            restored_lease_token: Some(3),
            ..
        }
    )));
    {
        let s = &world.ecs().get::<&ControlSlotSet>(usv_h).unwrap().slots[&id("helm")];
        assert_eq!(s.active_mode, ActiveControlMode::SimulatedOperatorAI);
        assert_eq!(s.active_lease.unwrap().lease_token, 3);
        assert_eq!(s.active_lease.unwrap().holder_session_id, 10);
        assert_eq!(s.standby_operator_session_id, None);
    }

    // Tick 5: SimulatedOperatorAI #10 releases token=3 -> falls back cleanly to OnboardAI!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 5,
            client_seq: 40,
            source_entity_id: 10,
            command: KernelCommand::ReleaseControlLease {
                target_entity_id: usv_id,
                slot_id: id("helm"),
                lease_token: 3,
            },
        })
        .unwrap();
    let r5 = world.step_one_tick().unwrap();
    assert!(r5.events.iter().any(|e| {
        e.source_kind == EventSourceKind::Agent
            && matches!(
                e.payload,
                FactPayload::ControlLeaseReleased {
                    released_token: 3,
                    new_mode: ActiveControlMode::OnboardAI,
                    ..
                }
            )
    }));
    {
        let s = &world.ecs().get::<&ControlSlotSet>(usv_h).unwrap().slots[&id("helm")];
        assert_eq!(s.active_mode, ActiveControlMode::OnboardAI);
        assert!(s.active_lease.is_none());
    }
}

#[test]
fn relay_jamming_link_loss_revokes_remote_lease_zero_jump_and_blocks_stale_packets() {
    let mut catalog = starter_catalog();
    let gcs_hash = catalog.register_template(make_gcs_template()).unwrap();
    let uav_hash = catalog
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 1800.0, 18_000.0, -250.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    // GCS south of 1,800 m ridge + High-Altitude Relay above ridge + Valley UAV north of ridge:
    let _gcs = world
        .spawn_entity(SpawnParams {
            template_hash: gcs_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(24.80, 121.0, 30.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let relay_id = world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.00, 121.0, 4500.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let valley_uav = world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.20, 121.0, 400.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let valley_h = world.ecs_handle(valley_uav).unwrap();

    // Tick 1: HumanRemote acquires `flight_primary` on Valley UAV via airborne relay (token = 1):
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: 500,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: valley_uav,
                slot_id: id("flight_primary"),
                holder_session_id: 500,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(
        world
            .ecs()
            .get::<&ControlSlotSet>(valley_h)
            .unwrap()
            .slots[&id("flight_primary")]
            .active_mode,
        ActiveControlMode::HumanRemote
    );

    // Tick 2..=4: HumanRemote commands steep banking climb (`throttle=0.8, yaw=0.5, pitch=0.7`):
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 2,
            source_entity_id: 500,
            command: KernelCommand::ControlSlotInput {
                target_entity_id: valley_uav,
                slot_id: id("flight_primary"),
                lease_token: 1,
                intent: MotionIntent::try_new(0.8, 0.5, 0.7).unwrap(),
            },
        })
        .unwrap();
    for _ in 2..=4 {
        world.step_one_tick().unwrap();
    }

    let pos_before_jam = world
        .ecs()
        .get::<&TransformComponent>(valley_h)
        .unwrap()
        .transform
        .pos_ecef();
    let vel_before_jam = world
        .ecs()
        .get::<&KinematicsStateComponent>(valley_h)
        .unwrap()
        .kinematics
        .vel_ecef();
    assert!(vel_before_jam.length() > 20.0);

    // Tick 5: Relay UAV suffers severe EM_JAMMING (`0.98`), AND an in-flight hard-dive packet
    // (`pitch = -1.0`, `lease_token = 1`) arrives on the exact same tick 5 + delayed packet at tick 7!
    world.set_entity_jamming_ratio(relay_id, 0.98).unwrap();
    for delayed_tick in [5, 7] {
        world
            .submit_input(KernelInputEnvelope {
                target_tick: delayed_tick,
                client_seq: 10 + delayed_tick,
                source_entity_id: 500,
                command: KernelCommand::ControlSlotInput {
                    target_entity_id: valley_uav,
                    slot_id: id("flight_primary"),
                    lease_token: 1,
                    intent: MotionIntent::try_new(1.0, -0.6, -1.0).unwrap(),
                },
            })
            .unwrap();
    }

    let r5 = world.step_one_tick().unwrap();
    // Stage 2 severed link -> Stage 3 revoked token=1 -> fallback OnboardAI -> rejected tick-5 packet!
    assert_eq!(r5.rejected_commands.len(), 1);
    assert_eq!(
        r5.rejected_commands[0].reason,
        CommandRejectReason::InvalidOrExpiredLease
    );
    assert!(r5.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::ControlLeaseFallback {
            entity_id,
            revoked_token: 1,
            reason: ControlFallbackReason::CommsLost,
            fallback_mode: ActiveControlMode::OnboardAI,
            ..
        } if entity_id == valley_uav
    )));

    // Zero teleport / zero velocity reset: single 50ms tick advanced position smoothly by ~vel * 0.05s (< 5 m)!
    let pos_after_jam = world
        .ecs()
        .get::<&TransformComponent>(valley_h)
        .unwrap()
        .transform
        .pos_ecef();
    let step_disp = pos_before_jam.distance_m(pos_after_jam);
    assert!(step_disp > 0.5 && step_disp < 5.0);

    // Transient remote stick rates were leveled (`yaw = 0, pitch = 0`), NOT set to the rejected -1.0 dive:
    {
        let kin_after = world.ecs().get::<&KinematicsStateComponent>(valley_h).unwrap();
        assert_eq!(kin_after.intent.yaw_rate_rps(), 0.0);
        assert_eq!(kin_after.intent.pitch_or_climb(), 0.0);
    }

    // Tick 6: Jamming clears -> link reconnects, but slot stays OnboardAI;
    // Tick 7: Delayed historical packet carrying old `lease_token = 1` STILL gets rejected!
    world.set_entity_jamming_ratio(relay_id, 0.0).unwrap();
    world.step_one_tick().unwrap(); // tick 6: link Connected
    assert_eq!(
        world
            .ecs()
            .get::<&CommsRuntimeComponent>(valley_h)
            .unwrap()
            .link_state,
        LinkState::Connected
    );
    let r7 = world.step_one_tick().unwrap(); // tick 7: delayed old packet arrives
    assert_eq!(r7.rejected_commands.len(), 1);
    assert_eq!(
        r7.rejected_commands[0].reason,
        CommandRejectReason::InvalidOrExpiredLease
    );
    assert_eq!(
        world
            .ecs()
            .get::<&ControlSlotSet>(valley_h)
            .unwrap()
            .slots[&id("flight_primary")]
            .active_mode,
        ActiveControlMode::OnboardAI
    );
}

#[test]
fn multi_slot_independence_watchdog_timeout_and_snapshot_continuity() {
    let mut catalog = starter_catalog();
    let carrier_hash = catalog
        .register_template(make_multi_slot_carrier_template())
        .unwrap();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 500.0, 15_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );
    world.set_lease_timeout_ticks(4).unwrap();

    let usv_id = world
        .spawn_entity(SpawnParams {
            template_hash: carrier_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.0, 122.1, 0.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Tick 1: Operator A acquires `helm` (token=1), Operator B acquires `deck_ops` (token=2),
    // Operator C tries locked `reactor_safety` (RemoteTakeoverDisallowed):
    for (seq, slot, holder) in [(1, "helm", 101), (2, "deck_ops", 202), (3, "reactor_safety", 303)] {
        world
            .submit_input(KernelInputEnvelope {
                target_tick: 1,
                client_seq: seq,
                source_entity_id: holder,
                command: KernelCommand::AcquireControlLease {
                    target_entity_id: usv_id,
                    slot_id: id(slot),
                    holder_session_id: holder,
                    kind: RemoteControlKind::HumanRemote,
                },
            })
            .unwrap();
    }
    let r1 = world.step_one_tick().unwrap();
    assert_eq!(r1.applied_commands, 2);
    assert_eq!(r1.rejected_commands.len(), 1);
    assert_eq!(
        r1.rejected_commands[0].reason,
        CommandRejectReason::RemoteTakeoverDisallowed
    );

    // Tick 2: `deck_ops` (non-kinematic secondary slot) attempts steering -> rejected (NotKinematic):
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 10,
            source_entity_id: 202,
            command: KernelCommand::ControlSlotInput {
                target_entity_id: usv_id,
                slot_id: id("deck_ops"),
                lease_token: 2,
                intent: MotionIntent::try_new(1.0, 0.0, 0.0).unwrap(),
            },
        })
        .unwrap();
    let r2 = world.step_one_tick().unwrap();
    assert_eq!(r2.rejected_commands[0].reason, CommandRejectReason::NotKinematic);

    // Advance to tick 4, send Heartbeat ONLY for `helm` (token=1) at tick 5 (`5 - 1 == 4 <= timeout 4`):
    world.step_one_tick().unwrap(); // tick 3
    world.step_one_tick().unwrap(); // tick 4
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 5,
            client_seq: 20,
            source_entity_id: 101,
            command: KernelCommand::LeaseHeartbeat {
                target_entity_id: usv_id,
                slot_id: id("helm"),
                lease_token: 1,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap(); // tick 5: `helm` refreshed (`last_heartbeat_tick = 5`), `deck_ops` still at `1`!

    // Export & restore binary snapshot at tick 5 -> verify tick 6 expires ONLY `deck_ops` (`6 - 1 = 5 > 4`)!
    let snap = WorldSnapshot::from_bytes(&world.export_snapshot().unwrap().to_bytes().unwrap()).unwrap();
    let mut restored = SimWorld::restore_snapshot(&snap, catalog, env, 1.0, false).unwrap();

    let r6_orig = world.step_one_tick().unwrap();
    let r6_rest = restored.step_one_tick().unwrap();
    assert_eq!(r6_orig.state_hash, r6_rest.state_hash);
    assert_eq!(r6_orig.events, r6_rest.events);

    let slots = restored
        .ecs()
        .get::<&ControlSlotSet>(restored.ecs_handle(usv_id).unwrap())
        .unwrap();
    assert_eq!(slots.slots[&id("helm")].active_mode, ActiveControlMode::HumanRemote);
    assert_eq!(
        slots.slots[&id("deck_ops")].active_mode,
        ActiveControlMode::ScriptedBot
    );
    assert!(r6_rest.events.iter().any(|e| matches!(
        &e.payload,
        FactPayload::ControlLeaseFallback {
            slot_id,
            revoked_token: 2,
            reason: ControlFallbackReason::LeaseTimeout,
            fallback_mode: ActiveControlMode::ScriptedBot,
            ..
        } if slot_id == &id("deck_ops")
    )));
}
