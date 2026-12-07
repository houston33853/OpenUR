use std::collections::BTreeSet;
use std::f32::consts::TAU;
use std::path::PathBuf;
use std::sync::Arc;

use our_schema::{
    BattleDimension, BehaviorSpec, CarrierBaySpec, CatalogRegistry, CommsBearerKind,
    CommsBearerSpec, CommsSpec, ComponentBundle, ComponentBundleParts, ControlSlotSpec,
    EchelonLevel, EmconLevel, EntityTemplate, FactionId, Identifier, IdentitySpec, IntegritySpec,
    KinematicsSpec, OrgHierarchy, OrgId, OrgNode, PostureSpec, PostureState, PresentationSpec,
    ProtectedStatus, ProvenanceKind, ProvenanceMeta, ResourcePoolSpec, RoEPolicy, SensorDomain,
    SensorSpec, SignaturesSpec, SymbolTemplateSpec, TransformSpec,
};
use our_spatial::{
    ecef_to_lla, lla_to_ecef, orientation_from_enu_heading_pitch, AnalyticalRidgeEnv,
    BoundingSphereEcef, EnvProvider, KinematicEnvelope, LlaCoord, LocalEnuFrame, MobilityDomain,
    SpaceZoneId, TransformEcef,
};

use our_sim_kernel::{
    ActiveControlMode, CarrierBayComponent, CommandRejectReason, ControlFallbackReason,
    ControlSlotSet, EmbarkedInComponent, FactPayload, KernelCommand, KernelInputEnvelope,
    RemoteControlKind, ResourcePoolSet, SessionClock, SimWorld, SpawnParams, TaskOrderComponent,
    TaskVerb, TransformComponent, WorldSnapshot,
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

fn level_tf(lat_deg: f64, lon_deg: f64, alt_m: f64) -> TransformEcef {
    let pos = lla_to_ecef(LlaCoord::from_degrees(lat_deg, lon_deg, alt_m).unwrap());
    let enu = LocalEnuFrame::from_ecef(pos).unwrap();
    let ori = orientation_from_enu_heading_pitch(&enu, 0.0, 0.0).unwrap();
    TransformEcef::try_new(SpaceZoneId::GLOBAL, pos, ori).unwrap()
}

#[test]
fn mission_task_org_subtree_dispatch_and_tdl_vs_physical_bearer_isolation() {
    let mut catalog = starter_catalog();
    let rf = || {
        CommsSpec::try_new(
            vec![CommsBearerSpec::try_new(
                id("uhf_los"),
                CommsBearerKind::RadioRf,
                120_000.0,
                5_000_000,
                true,
            )
            .unwrap()],
            BTreeSet::from([id("tdl_swarm")]),
            EmconLevel::Delta,
            false,
            0,
            0.0,
            false,
        )
        .unwrap()
    };
    let air_env = KinematicEnvelope::try_new(15.0, 75.0, 10.0, 10.0, 8.0, 1.0, 0.5, 2.5).unwrap();

    let scout_tpl = EntityTemplate::try_new(
        id("our:air/tdl_scout"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.3 TDL Scout Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 4.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Air, air_env)),
            comms: Some(rf()),
            sensors: vec![SensorSpec::try_new(
                id("radar"),
                SensorDomain::ActiveRadar,
                80_000.0,
                TAU,
                0.20,
                true,
            )
            .unwrap()],
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.5, 0.5).unwrap()),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Air,
                default_echelon: EchelonLevel::Individual,
                function_code: id("scout"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let shooter_tpl = EntityTemplate::try_new(
        id("our:air/tdl_shooter"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.3 TDL Shooter Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 4.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Air, air_env)),
            comms: Some(rf()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.5, 0.5).unwrap()),
            control_slots: vec![ControlSlotSpec {
                slot_id: id("flight"),
                fallback_bot_id: id("bot_rtb"),
                default_onboard_ai_id: Some(id("ai_shooter")),
                allow_remote_takeover: true,
            }],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Air,
                default_echelon: EchelonLevel::Individual,
                function_code: id("shooter"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let target_tpl = EntityTemplate::try_new(
        id("our:ground/dummy_target"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.3 Dummy Target Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            signatures: Some(SignaturesSpec::try_new(2.0, 1.0, 0.2, 0.1, None).unwrap()),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("target"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    // EntityIds will be: scout = 1, shooter = 2, enemy = 3; wire OrgHierarchy subtree {100 -> 101} over {1, 2}:
    let org_brigade = OrgNode::try_new(
        OrgId::try_new(100).unwrap(),
        FactionId::new(1),
        "1st UAV Brigade",
        EchelonLevel::Brigade,
        None,
        [],
        RoEPolicy::WeaponsFree,
    )
    .unwrap();
    let org_platoon = OrgNode::try_new(
        OrgId::try_new(101).unwrap(),
        FactionId::new(1),
        "Recon-Strike Platoon",
        EchelonLevel::Platoon,
        Some(OrgId::try_new(100).unwrap()),
        [1, 2],
        RoEPolicy::WeaponsFree,
    )
    .unwrap();
    catalog.set_orgs(OrgHierarchy::try_from_nodes([org_brigade, org_platoon]).unwrap());

    let scout_h = catalog.register_template(scout_tpl).unwrap();
    let shooter_h = catalog.register_template(shooter_tpl).unwrap();
    let tgt_h = catalog.register_template(target_tpl).unwrap();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 50.0, 5_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    let scout = world
        .spawn_entity(SpawnParams {
            template_hash: scout_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.20, 121.00, 1500.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let shooter = world
        .spawn_entity(SpawnParams {
            template_hash: shooter_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.18, 121.00, 1500.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let _enemy = world
        .spawn_entity(SpawnParams {
            template_hash: tgt_h,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.30, 121.02, 50.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Tick 1: Issue Brigade-level MissionTask (`OrgId(100)`) -> expands subtree `[scout, shooter]`,
    // sets WeaponsFree + PatrolCap waypoints north, and scout populates TrackId(1) in Stage 5!
    let wp1 = level_tf(25.205, 121.00, 1500.0).pos_ecef();
    let wp2 = level_tf(25.215, 121.01, 1500.0).pos_ecef();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: 1,
            command: KernelCommand::MissionTask {
                entity_ids: vec![],
                org_ids: vec![OrgId::try_new(100).unwrap()],
                verb: TaskVerb::PatrolCap,
                target_posture: PostureState::Combat,
                waypoints_ecef: vec![wp1, wp2],
                zone_radius_m: 120.0,
                target_speed_mps: 60.0,
                roe_policy: Some(RoEPolicy::WeaponsFree),
                designated_track_or_entity_id: None,
            },
        })
        .unwrap();
    let r1 = world.step_one_tick().unwrap();
    assert!(r1.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::MissionOrderAssigned {
            entity_id,
            verb: TaskVerb::PatrolCap,
            ..
        } if entity_id == shooter
    )));
    assert_eq!(world.projected_tracks_for_faction(FactionId::new(1)).len(), 1);

    // Tick 2: With shared TDL ("tdl_swarm") & physical RF intact, DesignateTarget succeeds!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 10,
            source_entity_id: scout,
            command: KernelCommand::DesignateTarget {
                sensor_entity_id: scout,
                target_track_id: 1,
                shooter_entity_ids: vec![shooter],
            },
        })
        .unwrap();
    let r2 = world.step_one_tick().unwrap();
    assert!(r2.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::TargetDesignated {
            sensor_entity_id,
            shooter_entity_id,
            track_id: 1,
        } if sensor_entity_id == scout && shooter_entity_id == shooter
    )));
    assert_eq!(
        world
            .ecs()
            .get::<&TaskOrderComponent>(world.ecs_handle(shooter).unwrap())
            .unwrap()
            .designated_track_id,
        Some(1)
    );

    // Tick 3: Sever shooter's logical TDL membership (leave physical CommsBearer RF intact!):
    // - Remote ControlSlot HumanRemote lease MUST STILL SUCCEED (`Connected`)!
    // - Yet Sensor-to-Shooter DesignateTarget MUST FAIL FAST with `TdlNetworkIsolated` (`INFO_WAR_AND_COMMS.md §4.2`)!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 3,
            client_seq: 20,
            source_entity_id: shooter,
            command: KernelCommand::SetTdlMemberships {
                target_entity_id: shooter,
                tdl_nets: BTreeSet::new(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 3,
            client_seq: 21,
            source_entity_id: 901,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: shooter,
                slot_id: id("flight"),
                holder_session_id: 901,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 3,
            client_seq: 22,
            source_entity_id: scout,
            command: KernelCommand::DesignateTarget {
                sensor_entity_id: scout,
                target_track_id: 1,
                shooter_entity_ids: vec![shooter],
            },
        })
        .unwrap();
    let r3 = world.step_one_tick().unwrap();
    assert_eq!(r3.rejected_commands.len(), 1);
    assert_eq!(
        r3.rejected_commands[0].reason,
        CommandRejectReason::TdlNetworkIsolated
    );
    assert_eq!(
        world
            .ecs()
            .get::<&ControlSlotSet>(world.ecs_handle(shooter).unwrap())
            .unwrap()
            .slots[&id("flight")]
            .active_mode,
        ActiveControlMode::HumanRemote
    );
}

#[test]
fn carrier_bay_launch_recovery_domain_capacity_lease_revocation_and_snapshot() {
    let mut catalog = starter_catalog();
    let rf_sat = || {
        CommsSpec::try_new(
            vec![CommsBearerSpec::try_new(
                id("satcom"),
                CommsBearerKind::Satcom,
                38_000_000.0,
                10_000_000,
                false,
            )
            .unwrap()],
            BTreeSet::from([id("tdl_fleet")]),
            EmconLevel::Delta,
            false,
            0,
            0.0,
            false,
        )
        .unwrap()
    };

    let carrier_tpl = EntityTemplate::try_new(
        id("our:surface/usv_carrier"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.3 Carrier Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 15.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(
                MobilityDomain::Surface,
                KinematicEnvelope::try_new(-2.0, 20.0, 4.0, 6.0, 0.0, 0.4, 0.0, 1.0).unwrap(),
            )),
            integrity: Some(IntegritySpec::try_new(500.0, Default::default()).unwrap()),
            comms: Some(rf_sat()),
            carrier_bay: Some(CarrierBaySpec::try_new(1, vec![MobilityDomain::Air]).unwrap()),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Surface,
                default_echelon: EchelonLevel::Individual,
                function_code: id("carrier"),
            },
            [12.0, 4.0, 3.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let child_uav_tpl = EntityTemplate::try_new(
        id("our:air/deck_child_uav"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.3 Child UAV Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 3.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(
                MobilityDomain::Air,
                KinematicEnvelope::try_new(12.0, 55.0, 8.0, 10.0, 8.0, 1.0, 0.6, 2.0).unwrap(),
            )),
            comms: Some(rf_sat()),
            resources: vec![ResourcePoolSpec::try_new(id("fuel"), 50.0, 37.5, 0.0).unwrap()],
            control_slots: vec![ControlSlotSpec {
                slot_id: id("flight"),
                fallback_bot_id: id("bot_orbit"),
                default_onboard_ai_id: Some(id("ai_child")),
                allow_remote_takeover: true,
            }],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Air,
                default_echelon: EchelonLevel::Individual,
                function_code: id("uav"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let ugv_tpl = EntityTemplate::try_new(
        id("our:ground/incompatible_ugv"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.3 Incompatible UGV Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 3.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(
                MobilityDomain::Ground,
                KinematicEnvelope::try_new(0.0, 20.0, 5.0, 5.0, 0.0, 0.8, 0.0, 1.5).unwrap(),
            )),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("ugv"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let carrier_h = catalog.register_template(carrier_tpl).unwrap();
    let child_h = catalog.register_template(child_uav_tpl).unwrap();
    let ugv_h = catalog.register_template(ugv_tpl).unwrap();

    // Ocean east of 121.8 E:
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 200.0, 10_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    let deck_pos = level_tf(25.00, 122.10, 0.0);
    let carrier = world
        .spawn_entity(SpawnParams {
            template_hash: carrier_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(deck_pos),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let child_1 = world
        .spawn_entity(SpawnParams {
            template_hash: child_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.00, 122.1003, 5.0)), // ~30 m away (< 250 m)
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let child_2 = world
        .spawn_entity(SpawnParams {
            template_hash: child_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.00, 122.1004, 5.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let ugv = world
        .spawn_entity(SpawnParams {
            template_hash: ugv_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.00, 122.1002, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Tick 1: Acquire HumanRemote lease on child_1:
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: 901,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: child_1,
                slot_id: id("flight"),
                holder_session_id: 901,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();

    // Tick 2: Recover `child_1` aboard `carrier`, try incompatible `ugv` (`DomainNotAllowedInBay`) &
    // second `child_2` (`CarrierBayFull`), and sail `carrier` North via `MoveWaypoints`!
    let sail_wp = level_tf(25.10, 122.10, 0.0).pos_ecef();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 10,
            source_entity_id: 1,
            command: KernelCommand::EmbarkControl {
                carrier_entity_id: carrier,
                child_entity_id: child_1,
                launch: false,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 11,
            source_entity_id: 1,
            command: KernelCommand::EmbarkControl {
                carrier_entity_id: carrier,
                child_entity_id: ugv,
                launch: false,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 12,
            source_entity_id: 1,
            command: KernelCommand::EmbarkControl {
                carrier_entity_id: carrier,
                child_entity_id: child_2,
                launch: false,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 13,
            source_entity_id: 1,
            command: KernelCommand::MissionTask {
                entity_ids: vec![carrier],
                org_ids: vec![],
                verb: TaskVerb::MoveWaypoints,
                target_posture: PostureState::Transit,
                waypoints_ecef: vec![sail_wp],
                zone_radius_m: 100.0,
                target_speed_mps: 20.0,
                roe_policy: None,
                designated_track_or_entity_id: None,
            },
        })
        .unwrap();
    let r2 = world.step_one_tick().unwrap();
    assert_eq!(r2.rejected_commands.len(), 2);
    assert_eq!(
        r2.rejected_commands[0].reason,
        CommandRejectReason::DomainNotAllowedInBay
    );
    assert_eq!(
        r2.rejected_commands[1].reason,
        CommandRejectReason::CarrierBayFull
    );
    assert!(r2.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::ControlLeaseFallback {
            entity_id,
            reason: ControlFallbackReason::EntityEmbarked,
            fallback_mode: ActiveControlMode::OnboardAI,
            ..
        } if entity_id == child_1
    )));
    assert!(r2.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::ChildRecovered {
            carrier_entity_id,
            child_entity_id,
        } if carrier_entity_id == carrier && child_entity_id == child_1
    )));
    assert_eq!(
        world
            .ecs()
            .get::<&EmbarkedInComponent>(world.ecs_handle(child_1).unwrap())
            .unwrap()
            .parent_entity_id,
        carrier
    );

    // Sail carrier north for 100 ticks (5.0 s -> ~50 m North) & snapshot roundtrip mid-embarkation!
    for _ in 3..=100 {
        world.step_one_tick().unwrap();
    }
    let snap = WorldSnapshot::from_bytes(&world.export_snapshot().unwrap().to_bytes().unwrap()).unwrap();
    let mut restored = SimWorld::restore_snapshot(&snap, catalog, env, 1.0, false).unwrap();
    assert_eq!(
        world.compute_state_hash().unwrap(),
        restored.compute_state_hash().unwrap()
    );

    // Carrier moved North of 25.00 N while `child_1` is absent from SpatialIndex3d:
    let carrier_pos_100 = restored
        .ecs()
        .get::<&TransformComponent>(restored.ecs_handle(carrier).unwrap())
        .unwrap()
        .transform
        .pos_ecef();
    assert!(ecef_to_lla(carrier_pos_100).unwrap().lat_deg() > 25.0003);
    let nearby = restored.spatial_index().query_sphere(
        &BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, carrier_pos_100, 500.0).unwrap(),
    );
    assert!(!nearby.contains(&child_1));

    // Tick 101: Launch `child_1` from moving carrier bay!
    // Verify exact EntityId & fuel pool (37.5) continuity, Air altitude above carrier, and re-appearance in SpatialIndex3d!
    let launch_cmd = KernelInputEnvelope {
        target_tick: 101,
        client_seq: 50,
        source_entity_id: 1,
        command: KernelCommand::EmbarkControl {
            carrier_entity_id: carrier,
            child_entity_id: child_1,
            launch: true,
        },
    };
    world.submit_input(launch_cmd.clone()).unwrap();
    restored.submit_input(launch_cmd).unwrap();
    let r101_w = world.step_one_tick().unwrap();
    let r101_r = restored.step_one_tick().unwrap();
    assert_eq!(r101_w.state_hash, r101_r.state_hash);
    assert!(r101_r.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::ChildLaunched {
            carrier_entity_id,
            child_entity_id,
        } if carrier_entity_id == carrier && child_entity_id == child_1
    )));

    assert!(restored
        .ecs()
        .get::<&EmbarkedInComponent>(restored.ecs_handle(child_1).unwrap())
        .is_err());
    assert!(restored
        .ecs()
        .get::<&CarrierBayComponent>(restored.ecs_handle(carrier).unwrap())
        .unwrap()
        .embarked_children
        .is_empty());
    assert_eq!(
        restored
            .ecs()
            .get::<&ResourcePoolSet>(restored.ecs_handle(child_1).unwrap())
            .unwrap()
            .pools[&id("fuel")]
            .current,
        37.5
    );
    let launched_pos = restored
        .ecs()
        .get::<&TransformComponent>(restored.ecs_handle(child_1).unwrap())
        .unwrap()
        .transform
        .pos_ecef();
    assert!(ecef_to_lla(launched_pos).unwrap().alt_m() > 15.0);
    assert!(restored
        .spatial_index()
        .query_sphere(&BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, launched_pos, 50.0).unwrap())
        .contains(&child_1));

    // Recover right back inside 250 m -> roundtrip recovery succeeded!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 102,
            client_seq: 60,
            source_entity_id: 1,
            command: KernelCommand::EmbarkControl {
                carrier_entity_id: carrier,
                child_entity_id: child_1,
                launch: false,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert!(world
        .ecs()
        .get::<&CarrierBayComponent>(world.ecs_handle(carrier).unwrap())
        .unwrap()
        .embarked_children
        .contains(&child_1));
}
