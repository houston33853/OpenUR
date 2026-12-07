use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;

use glam::Quat;
use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, ComponentBundle, ComponentBundleParts,
    EchelonLevel, EntityTemplate, Identifier, IdentitySpec, KinematicsSpec, PostureSpec,
    PostureState, PresentationSpec, ProtectedStatus, ProvenanceKind, ProvenanceMeta,
    ResourcePoolSpec, RoEPolicy, SymbolTemplateSpec, TransformSpec,
};
use our_spatial::{
    ecef_to_lla, lla_to_ecef, orientation_from_enu_heading_pitch, AnalyticalRidgeEnv,
    BoundingSphereEcef, DemTileKey, EnvProvider, KinematicEnvelope, LlaCoord, LocalEnuFrame,
    MobilityDomain, MotionIntent, SpaceZoneId, TransformEcef,
};

use our_sim_kernel::{
    CommandRejectReason, KernelCommand, KernelError, KernelInputEnvelope, PostureComponent,
    ResourcePoolSet, SessionClock, SimWorld, SpawnParams, TransformComponent,
};

fn starter_catalog() -> CatalogRegistry {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("our-schema/examples/starter_catalog.toml");
    our_schema::CatalogManifest::load_registry_from_toml_file(&path).unwrap()
}

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

fn make_ground_ugv_template() -> EntityTemplate {
    let envelope =
        KinematicEnvelope::try_new(-5.0, 30.0, 5.0, 8.0, 0.0, 0.8, 0.0, 2.0).unwrap();
    let provenance = ProvenanceMeta::try_new(
        ProvenanceKind::FictionalParam,
        "Pipeline Stage-4 Test Fixture",
        "GPL-3.0-only",
    )
    .unwrap();
    let components = ComponentBundle::try_new(ComponentBundleParts {
        identity: IdentitySpec {
            protected_status: ProtectedStatus::None,
        },
        transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 2.5).unwrap()),
        kinematics: Some(KinematicsSpec::new(MobilityDomain::Ground, envelope)),
        posture: Some(PostureSpec::try_new(PostureState::Deploying, 3, 0.5, 0.5).unwrap()),
        resources: vec![ResourcePoolSpec::try_new(id("battery_kwh"), 10.0, 1.0, 2.0).unwrap()],
        ..ComponentBundleParts::default()
    })
    .unwrap();

    let presentation = PresentationSpec::try_new(
        SymbolTemplateSpec {
            pack_id: id("app6_std"),
            domain: BattleDimension::Ground,
            default_echelon: EchelonLevel::Individual,
            function_code: id("ugv_scout"),
        },
        [2.0, 1.2, 0.8],
        None,
        vec![],
        None,
    )
    .unwrap();

    EntityTemplate::try_new(
        id("our:ground/test_ugv"),
        1,
        provenance,
        components,
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        presentation,
    )
    .unwrap()
}

#[test]
fn stage4_terrain_clamping_static_immutability_deploy_countdown_and_resource_regen() {
    let mut catalog = starter_catalog();
    let ugv_tpl = make_ground_ugv_template();
    let ugv_hash = ugv_tpl.template_hash();
    catalog.register_template(ugv_tpl).unwrap();

    let uav_hash = catalog
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();
    let radar_hash = catalog
        .latest_template(&id("our:ground/static_ew_radar"))
        .unwrap()
        .template_hash();

    let env = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 1200.0, 25_000.0, -200.0).unwrap(),
    );

    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    // 1. UAV at (25.00 N, 121.00 E, 2000 m), heading East.
    let uav_lla = LlaCoord::from_degrees(25.0, 121.0, 2000.0).unwrap();
    let uav_pos = lla_to_ecef(uav_lla);
    let uav_enu = LocalEnuFrame::from_ecef(uav_pos).unwrap();
    let uav_ori = orientation_from_enu_heading_pitch(&uav_enu, std::f64::consts::FRAC_PI_2, 0.0).unwrap();
    let uav_id = world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: our_schema::FactionId::new(1),
            initial_transform: Some(TransformEcef::try_new(SpaceZoneId::GLOBAL, uav_pos, uav_ori).unwrap()),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // 2. Ground UGV on southern slope (24.90 N, 121.00 E), heading strictly North into rising ridge!
    let ugv_start_sample = env.sample_at_degrees(24.90, 121.0, 0.0).unwrap();
    let ugv_pos = lla_to_ecef(
        LlaCoord::from_degrees(24.90, 121.0, ugv_start_sample.terrain_alt_m).unwrap(),
    );
    let ugv_enu = LocalEnuFrame::from_ecef(ugv_pos).unwrap();
    let ugv_ori = orientation_from_enu_heading_pitch(&ugv_enu, 0.0, 0.0).unwrap();
    let ugv_id = world
        .spawn_entity(SpawnParams {
            template_hash: ugv_hash,
            faction_id: our_schema::FactionId::new(1),
            initial_transform: Some(TransformEcef::try_new(SpaceZoneId::GLOBAL, ugv_pos, ugv_ori).unwrap()),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Verify 1.2b.1 audit fix: Deploying entity initialized with deploy_remaining_ticks == 3!
    let ugv_handle = world.ecs_handle(ugv_id).unwrap();
    {
        let p = world.ecs().get::<&PostureComponent>(ugv_handle).unwrap();
        assert_eq!(p.posture, PostureState::Deploying);
        assert_eq!(p.deploy_remaining_ticks, 3);
    }

    // 3. Static EW Radar (zero KinematicsStateComponent, must remain completely static).
    let radar_pos = lla_to_ecef(LlaCoord::from_degrees(25.05, 121.05, 500.0).unwrap());
    let radar_id = world
        .spawn_entity(SpawnParams {
            template_hash: radar_hash,
            faction_id: our_schema::FactionId::new(2),
            initial_transform: Some(TransformEcef::try_new(SpaceZoneId::GLOBAL, radar_pos, Quat::IDENTITY).unwrap()),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let radar_handle = world.ecs_handle(radar_id).unwrap();

    // Command both UAV and UGV full forward throttle starting at tick 1.
    for target in [uav_id, ugv_id] {
        world
            .submit_input(KernelInputEnvelope {
                target_tick: 1,
                client_seq: target,
                source_entity_id: target,
                command: KernelCommand::SetMotionIntent {
                    target_entity_id: target,
                    intent: MotionIntent::try_new(1.0, 0.0, 0.0).unwrap(),
                },
            })
            .unwrap();
    }

    // Step 20 ticks (1.0 s total): UGV finishes deploying at tick 3 and climbs mountain ridge!
    for expected_tick in 1..=20 {
        let rep = world.step_one_tick().unwrap();
        assert_eq!(rep.tick, expected_tick);
        assert_eq!(rep.moved_entities, 2); // Only UAV + UGV have KinematicsStateComponent!
        assert!(rep.missing_dem_tiles.is_empty());

        let p = world.ecs().get::<&PostureComponent>(ugv_handle).unwrap();
        if expected_tick < 3 {
            assert_eq!(p.posture, PostureState::Deploying);
            assert_eq!(p.deploy_remaining_ticks, 3 - expected_tick as u32);
        } else {
            assert_eq!(p.posture, PostureState::Combat);
            assert_eq!(p.deploy_remaining_ticks, 0);
        }
    }

    // Static EW radar moved 0.0 m:
    let radar_tf = world.ecs().get::<&TransformComponent>(radar_handle).unwrap();
    assert_eq!(radar_tf.transform.pos_ecef(), radar_pos);

    // UGV climbed north up the AnalyticalRidgeEnv and stayed pinned on terrain surface!
    let ugv_tf = world.ecs().get::<&TransformComponent>(ugv_handle).unwrap();
    let ugv_end_lla = ecef_to_lla(ugv_tf.transform.pos_ecef()).unwrap();
    let expected_end_sample = env
        .query_env(SpaceZoneId::GLOBAL, ugv_tf.transform.pos_ecef(), 1.0)
        .unwrap();
    assert!(ugv_end_lla.lat_deg() > 24.90);
    assert!(expected_end_sample.terrain_alt_m > ugv_start_sample.terrain_alt_m);
    assert!((ugv_end_lla.alt_m() - expected_end_sample.terrain_alt_m).abs() < 1e-4);

    // Resource pool regenerated cleanly: initial 1.0 + 2.0/s * 1.0s = 3.0 kWh:
    let res = world.ecs().get::<&ResourcePoolSet>(ugv_handle).unwrap();
    let bat = res.pools.get(&id("battery_kwh")).unwrap();
    assert!((bat.current - 3.0).abs() < 1e-4);

    // SpatialIndex3d reflects post-Stage-4 moved UGV coordinates immediately:
    let query = BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, ugv_tf.transform.pos_ecef(), 5.0).unwrap();
    let found = world.spatial_index().query_sphere(&query);
    assert_eq!(found, vec![ugv_id]);
}

#[test]
fn stage0_out_of_order_input_convergence_and_fail_fast_rejections() {
    let catalog_a = starter_catalog();
    let catalog_b = starter_catalog();
    let uav_hash = catalog_a
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();
    let radar_hash = catalog_a
        .latest_template(&id("our:ground/static_ew_radar"))
        .unwrap()
        .template_hash();

    let mut world_a = SimWorld::new(catalog_a, SessionClock::try_new(50, 1.0, false).unwrap());
    let mut world_b = SimWorld::new(catalog_b, SessionClock::try_new(50, 1.0, false).unwrap());

    let pos = lla_to_ecef(LlaCoord::from_degrees(10.0, 20.0, 3000.0).unwrap());
    let tf = TransformEcef::try_new(SpaceZoneId::GLOBAL, pos, Quat::IDENTITY).unwrap();

    for w in [&mut world_a, &mut world_b] {
        assert_eq!(
            w.spawn_entity(SpawnParams {
                template_hash: uav_hash,
                faction_id: our_schema::FactionId::new(1),
                initial_transform: Some(tf),
                initial_vel_ecef: None,
            is_c2_anchor: false,
            })
            .unwrap(),
            1
        );
        assert_eq!(
            w.spawn_entity(SpawnParams {
                template_hash: radar_hash,
                faction_id: our_schema::FactionId::new(2),
                initial_transform: Some(tf),
                initial_vel_ecef: None,
            is_c2_anchor: false,
            })
            .unwrap(),
            2
        );
    }

    // Fail-Fast checks on invalid submissions:
    assert!(matches!(
        world_a.submit_input(KernelInputEnvelope {
            target_tick: 0, // stale: current_tick == 0
            client_seq: 1,
            source_entity_id: 1,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: 1,
                intent: MotionIntent::HOLD_ZERO,
            },
        }),
        Err(KernelError::StaleInputTick { .. })
    ));

    let commands = vec![
        // Same target_tick=1, multiple ordered seq + rejections on radar (id=2) & missing (id=999):
        KernelInputEnvelope {
            target_tick: 1,
            client_seq: 10,
            source_entity_id: 100,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: 1,
                intent: MotionIntent::try_new(0.2, 0.1, 0.0).unwrap(),
            },
        },
        KernelInputEnvelope {
            target_tick: 1,
            client_seq: 20,
            source_entity_id: 100,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: 1,
                intent: MotionIntent::try_new(0.9, -0.25, 0.4).unwrap(),
            },
        },
        KernelInputEnvelope {
            target_tick: 1,
            client_seq: 25,
            source_entity_id: 101,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: 2, // static EW radar -> NotKinematic!
                intent: MotionIntent::try_new(1.0, 0.0, 0.0).unwrap(),
            },
        },
        KernelInputEnvelope {
            target_tick: 2,
            client_seq: 30,
            source_entity_id: 100,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: 999, // missing entity -> EntityNotFound!
                intent: MotionIntent::HOLD_ZERO,
            },
        },
    ];

    for cmd in &commands {
        world_a.submit_input(cmd.clone()).unwrap();
    }
    // Duplicate key rejected immediately (no silent overwrite):
    assert!(matches!(
        world_a.submit_input(commands[0].clone()),
        Err(KernelError::DuplicateInputKey { .. })
    ));

    // World B receives the exact same inputs in completely reversed arrival order!
    for cmd in commands.iter().rev() {
        world_b.submit_input(cmd.clone()).unwrap();
    }

    let r1_a = world_a.step_one_tick().unwrap();
    let r1_b = world_b.step_one_tick().unwrap();
    assert_eq!(r1_a.state_hash, r1_b.state_hash);
    assert_eq!(r1_a.applied_commands, 2);
    assert_eq!(r1_a.rejected_commands.len(), 1);
    assert_eq!(r1_a.rejected_commands[0].reason, CommandRejectReason::NotKinematic);
    assert_eq!(r1_a.rejected_commands, r1_b.rejected_commands);

    let r2_a = world_a.step_one_tick().unwrap();
    let r2_b = world_b.step_one_tick().unwrap();
    assert_eq!(r2_a.state_hash, r2_b.state_hash);
    assert_eq!(r2_a.rejected_commands.len(), 1);
    assert_eq!(r2_a.rejected_commands[0].reason, CommandRejectReason::EntityNotFound);
    assert_eq!(world_a.pending_input_count(), 0);
}

#[test]
fn speed_1x_vs_60x_and_cpu_throttle_produce_identical_per_tick_state_hashes() {
    let catalog_1x = starter_catalog();
    let catalog_60x = starter_catalog();
    let uav_v1 = catalog_1x
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();
    let uav_v2 = catalog_1x
        .get_template_by_version(&id("our:air/recon_uav"), 2)
        .unwrap()
        .template_hash();

    let mut world_1x = SimWorld::new(catalog_1x, SessionClock::try_new(50, 1.0, false).unwrap());
    let mut world_60x = SimWorld::new(catalog_60x, SessionClock::try_new(50, 60.0, false).unwrap());

    let tf1 = TransformEcef::try_new(
        SpaceZoneId::GLOBAL,
        lla_to_ecef(LlaCoord::from_degrees(89.5, -179.5, 4000.0).unwrap()),
        Quat::IDENTITY,
    )
    .unwrap();
    let tf2 = TransformEcef::try_new(
        SpaceZoneId::GLOBAL,
        lla_to_ecef(LlaCoord::from_degrees(-89.2, 179.7, 3500.0).unwrap()),
        Quat::IDENTITY,
    )
    .unwrap();

    for w in [&mut world_1x, &mut world_60x] {
        w.spawn_entity(SpawnParams {
            template_hash: uav_v1,
            faction_id: our_schema::FactionId::new(1),
            initial_transform: Some(tf1),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
        w.spawn_entity(SpawnParams {
            template_hash: uav_v2,
            faction_id: our_schema::FactionId::new(2),
            initial_transform: Some(tf2),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

        for (seq, tick, target, intent) in [
            (1, 1, 1, MotionIntent::try_new(1.0, 0.3, 0.4).unwrap()),
            (2, 1, 2, MotionIntent::try_new(0.8, -0.4, -0.2).unwrap()),
            (3, 17, 1, MotionIntent::try_new(0.4, -0.5, 0.0).unwrap()),
            (4, 35, 2, MotionIntent::try_new(1.0, 0.2, 0.6).unwrap()),
        ] {
            w.submit_input(KernelInputEnvelope {
                target_tick: tick,
                client_seq: seq,
                source_entity_id: target,
                command: KernelCommand::SetMotionIntent {
                    target_entity_id: target,
                    intent,
                },
            })
            .unwrap();
        }
    }

    // 1x: sixty 50ms wall frames (1 tick/frame):
    let mut hashes_1x = BTreeMap::new();
    for _ in 0..60 {
        let reps = world_1x.step_wall_frame(50_000_000, 100).unwrap();
        assert_eq!(reps.len(), 1);
        hashes_1x.insert(reps[0].tick, reps[0].state_hash);
    }
    assert_eq!(world_1x.clock().actual_speed(), 1.0);

    // 60x throttled cleanly to max 20 ticks/frame across three 50ms frames:
    let mut hashes_60x = BTreeMap::new();
    for _ in 0..3 {
        let reps = world_60x.step_wall_frame(50_000_000, 20).unwrap();
        assert_eq!(reps.len(), 20);
        assert_eq!(world_60x.clock().fixed_dt_ms(), 50);
        assert!((world_60x.clock().actual_speed() - 20.0).abs() < 1e-4);
        for r in reps {
            hashes_60x.insert(r.tick, r.state_hash);
        }
    }

    assert_eq!(hashes_1x.len(), 60);
    assert_eq!(hashes_1x, hashes_60x);
}

#[test]
fn stage4_missing_dem_tile_emits_explicit_warning_in_tick_report() {
    let catalog = starter_catalog();
    let uav_hash = catalog
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();

    let mut world = SimWorld::new(catalog, SessionClock::try_new(50, 1.0, false).unwrap());
    let lla = LlaCoord::from_degrees(25.4, 121.6, 1500.0).unwrap();
    world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: our_schema::FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(lla), Quat::IDENTITY).unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    let rep = world.step_one_tick().unwrap();
    let expected_tile = DemTileKey::from_lla_1deg(lla);
    assert!(rep.missing_dem_tiles.contains(&expected_tile));
}
