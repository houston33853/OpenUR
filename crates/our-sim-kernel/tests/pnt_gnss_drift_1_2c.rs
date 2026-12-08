use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::Arc;

use glam::Quat;
use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, CommsBearerKind, CommsBearerSpec, CommsSpec,
    ComponentBundle, ComponentBundleParts, EchelonLevel, EmconLevel, EntityTemplate, FactionId,
    Identifier, IdentitySpec, IntegritySpec, KinematicsSpec, PresentationSpec, ProtectedStatus,
    ProvenanceKind, ProvenanceMeta, RoEPolicy, SubsystemMask, SymbolTemplateSpec, TransformSpec,
};
use our_spatial::{
    ecef_to_lla, lla_to_ecef, orientation_from_enu_heading_pitch, AnalyticalRidgeEnv,
    BoundingSphereEcef, EnvProvider, KinematicEnvelope, LlaCoord, LocalEnuFrame, MobilityDomain,
    MotionIntent, SpaceZoneId, TransformEcef,
};

use our_sim_kernel::{
    CommandRejectReason, CommsRuntimeComponent, FactPayload, IntegrityComponent, KernelCommand,
    KernelInputEnvelope, SessionClock, SimWorld, SpawnParams, TransformComponent, WorldSnapshot,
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

fn make_pnt_vehicle_template(
    logical_id: &str,
    domain: MobilityDomain,
    drift_rate_mps: f32,
    has_visual_matching: bool,
) -> EntityTemplate {
    let env = KinematicEnvelope::try_new(0.0, 50.0, 10.0, 10.0, 8.0, 0.6, 0.5, 1.5).unwrap();
    let comms = CommsSpec::try_new(
        vec![CommsBearerSpec::try_new(
            id("uhf_los"),
            CommsBearerKind::RadioRf,
            80_000.0,
            2_000_000,
            true,
        )
        .unwrap()],
        BTreeSet::from([id("tdl_nav")]),
        EmconLevel::Delta,
        false,
        0,
        drift_rate_mps,
        has_visual_matching,
    )
    .unwrap();

    EntityTemplate::try_new(
        id(logical_id),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Node 1.2c.3 PNT Drift Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 4.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(domain, env)),
            integrity: Some(IntegritySpec::try_new(100.0, Default::default()).unwrap()),
            comms: Some(comms),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: match domain {
                    MobilityDomain::Subsurface => BattleDimension::Subsurface,
                    _ => BattleDimension::Air,
                },
                default_echelon: EchelonLevel::Individual,
                function_code: id("pnt_unit"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap()
}

#[test]
fn gnss_denial_zone_diverges_true_course_accumulates_ins_error_and_relock_converges() {
    let mut catalog = starter_catalog();
    let ins_uav_hash = catalog
        .register_template(make_pnt_vehicle_template(
            "our:air/ins_only_uav",
            MobilityDomain::Air,
            2.0,   // 2.0 m/s INS drift rate
            false, // no visual/TERCOM matching!
        ))
        .unwrap();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 200.0, 15_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    // Spawn two identical INS-only UAVs heading strictly due North (`heading = 0.0`):
    // - UAV 1 at (25.00 N, 121.00 E, 1500 m) -> INSIDE 20 km GNSS Denial Zone!
    // - UAV 2 at (25.00 N, 121.50 E, 1500 m) -> ~50 km East, OUTSIDE Denial Zone (clean GPS)!
    let make_north_tf = |lat_deg: f64, lon_deg: f64, alt_m: f64| {
        let pos = lla_to_ecef(LlaCoord::from_degrees(lat_deg, lon_deg, alt_m).unwrap());
        let enu = LocalEnuFrame::from_ecef(pos).unwrap();
        let ori = orientation_from_enu_heading_pitch(&enu, 0.0, 0.0).unwrap();
        TransformEcef::try_new(SpaceZoneId::GLOBAL, pos, ori).unwrap()
    };

    let denied_uav = world
        .spawn_entity(SpawnParams {
            template_hash: ins_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(make_north_tf(25.0, 121.00, 1500.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let clean_uav = world
        .spawn_entity(SpawnParams {
            template_hash: ins_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(make_north_tf(25.0, 121.50, 1500.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();

    // Activate 20 km GNSS denial bubble around (25.00 N, 121.00 E) and command both UAVs North:
    let denial_sphere = BoundingSphereEcef::try_new(
        SpaceZoneId::GLOBAL,
        lla_to_ecef(LlaCoord::from_degrees(25.0, 121.00, 1500.0).unwrap()),
        20_000.0,
    )
    .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: 1,
            command: KernelCommand::SetGnssDenialZone {
                zone_id: 42,
                area: denial_sphere,
                reason: "test_denial_42".to_owned(),
            },
        })
        .unwrap();
    for (seq, uid) in [(2, denied_uav), (3, clean_uav)] {
        world
            .submit_input(KernelInputEnvelope {
                target_tick: 1,
                client_seq: seq,
                source_entity_id: uid,
                command: KernelCommand::SetMotionIntent {
                    target_entity_id: uid,
                    intent: MotionIntent::try_new(0.8, 0.0, 0.0).unwrap(),
                },
            })
            .unwrap();
    }

    let r1 = world.step_one_tick().unwrap();
    assert!(r1.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::GnssLockChanged {
            entity_id,
            gnss_locked: false,
        } if entity_id == denied_uav
    )));

    // Step through tick 200 (10.0 seconds total):
    for _ in 2..=200 {
        world.step_one_tick().unwrap();
    }

    let denied_h = world.ecs_handle(denied_uav).unwrap();
    let clean_h = world.ecs_handle(clean_uav).unwrap();

    {
        let c_denied = world.ecs().get::<&CommsRuntimeComponent>(denied_h).unwrap();
        let c_clean = world.ecs().get::<&CommsRuntimeComponent>(clean_h).unwrap();
        assert!(!c_denied.gnss_locked);
        assert!(c_clean.gnss_locked);

        // 2.0 m/s * 10.0 s = 20.0 m accumulated INS drift error on denied UAV; 0.0 m on clean UAV:
        assert!((c_denied.gnss_drift_error_m() - 20.0).abs() < 0.25);
        assert_eq!(c_clean.gnss_drift_error_m(), 0.0);
    }

    // Verify true ECEF coordinate physically drifted off the 121.00 E meridian while perceived
    // INS coordinate still believes it is flying right along 121.00 E!
    let true_denied_pos = world
        .ecs()
        .get::<&TransformComponent>(denied_h)
        .unwrap()
        .transform
        .pos_ecef();
    let perceived_denied_pos = world.perceived_pos_ecef(denied_uav).unwrap().unwrap();
    let clean_pos = world
        .ecs()
        .get::<&TransformComponent>(clean_h)
        .unwrap()
        .transform
        .pos_ecef();

    let true_denied_lla = ecef_to_lla(true_denied_pos).unwrap();
    let perceived_denied_lla = ecef_to_lla(perceived_denied_pos).unwrap();
    let clean_lla = ecef_to_lla(clean_pos).unwrap();

    assert!((clean_lla.lon_deg() - 121.50).abs() < 1e-6);
    assert!(
        (true_denied_lla.lon_deg() - 121.00).abs() > 1e-4,
        "true airframe must drift laterally off 121.00 E meridian"
    );
    assert!(
        (perceived_denied_lla.lon_deg() - 121.00).abs() < 1e-5,
        "onboard INS perceived coordinate remains blind to uncompensated lateral drift"
    );

    // Reject unsupported SetVisualMatching & unknown ClearGnssDenialZone:
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 201,
            client_seq: 50,
            source_entity_id: denied_uav,
            command: KernelCommand::SetVisualMatching {
                target_entity_id: denied_uav,
                enabled: true,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 201,
            client_seq: 51,
            source_entity_id: 1,
            command: KernelCommand::ClearGnssDenialZone {
                zone_id: 999,
                reason: "test_clear_999".to_owned(),
            },
        })
        .unwrap();
    let r201 = world.step_one_tick().unwrap();
    assert_eq!(r201.rejected_commands.len(), 2);
    assert_eq!(
        r201.rejected_commands[0].reason,
        CommandRejectReason::VisualMatchingNotSupported
    );
    assert_eq!(
        r201.rejected_commands[1].reason,
        CommandRejectReason::GnssZoneNotFound
    );

    // Clear GNSS Denial Zone 42 at tick 202 -> GNSS relocks without teleporting true_pos_ecef,
    // and converges gnss_drift_error_m to 0.0 within 0.5 s (10 ticks at 50 m/s)!
    let pos_before_relock = world
        .ecs()
        .get::<&TransformComponent>(denied_h)
        .unwrap()
        .transform
        .pos_ecef();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 202,
            client_seq: 60,
            source_entity_id: 1,
            command: KernelCommand::ClearGnssDenialZone {
                zone_id: 42,
                reason: "test_clear_42".to_owned(),
            },
        })
        .unwrap();
    let r202 = world.step_one_tick().unwrap();
    assert!(r202.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::GnssLockChanged {
            entity_id,
            gnss_locked: true,
        } if entity_id == denied_uav
    )));
    let pos_after_relock = world
        .ecs()
        .get::<&TransformComponent>(denied_h)
        .unwrap()
        .transform
        .pos_ecef();
    assert!(pos_before_relock.distance_m(pos_after_relock) < 3.0);

    for _ in 0..10 {
        world.step_one_tick().unwrap();
    }
    let c_relocked = world.ecs().get::<&CommsRuntimeComponent>(denied_h).unwrap();
    assert!(c_relocked.gnss_locked);
    assert_eq!(c_relocked.gnss_drift_error_m(), 0.0);
}

#[test]
fn visual_terrain_matching_arrests_and_trims_drift_inside_denial_zone_with_snapshot() {
    let mut catalog = starter_catalog();
    let tercom_uav_hash = catalog
        .register_template(make_pnt_vehicle_template(
            "our:air/tercom_uav",
            MobilityDomain::Air,
            3.0,  // 3.0 m/s INS drift when visual matching is disabled
            true, // hardware supports visual/TERCOM matching!
        ))
        .unwrap();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 600.0, 20_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    let center = lla_to_ecef(LlaCoord::from_degrees(25.0, 121.0, 1200.0).unwrap());
    let uav_id = world
        .spawn_entity(SpawnParams {
            template_hash: tercom_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(SpaceZoneId::GLOBAL, center, Quat::IDENTITY).unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();

    // Tick 1: Enter GNSS denial zone AND disable visual matching -> INS drift begins!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: 1,
            command: KernelCommand::SetGnssDenialZone {
                zone_id: 7,
                area: BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, center, 50_000.0).unwrap(),
                reason: "test_denial_7".to_owned(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 2,
            source_entity_id: uav_id,
            command: KernelCommand::SetVisualMatching {
                target_entity_id: uav_id,
                enabled: false,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 3,
            source_entity_id: uav_id,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: uav_id,
                intent: MotionIntent::try_new(0.6, 0.0, 0.0).unwrap(),
            },
        })
        .unwrap();

    for _ in 1..=80 {
        world.step_one_tick().unwrap();
    }
    let err_at_80 = world
        .ecs()
        .get::<&CommsRuntimeComponent>(world.ecs_handle(uav_id).unwrap())
        .unwrap()
        .gnss_drift_error_m();
    // 4.0 s * 3.0 m/s = 12.0 m accumulated error:
    assert!((err_at_80 - 12.0).abs() < 0.25);

    // Export binary WorldSnapshot (including active gnss_denial_zones!) & restore:
    let snap = WorldSnapshot::from_bytes(&world.export_snapshot().unwrap().to_bytes().unwrap()).unwrap();
    let mut restored = SimWorld::restore_snapshot(&snap, catalog, env, 1.0, false).unwrap();
    assert_eq!(restored.gnss_denial_zones().len(), 1);

    // Enable visual matching at tick 81 while STILL inside the GNSS denial zone:
    let enable_cmd = KernelInputEnvelope {
        target_tick: 81,
        client_seq: 10,
        source_entity_id: uav_id,
        command: KernelCommand::SetVisualMatching {
            target_entity_id: uav_id,
            enabled: true,
        },
    };
    world.submit_input(enable_cmd.clone()).unwrap();
    restored.submit_input(enable_cmd).unwrap();

    // Run 60 ticks (3.0 s * 5.0 m/s trim = 15 m >= 12 m -> trims back to 0.0 m inside denial zone!):
    for _ in 81..=140 {
        assert_eq!(
            world.step_one_tick().unwrap().state_hash,
            restored.step_one_tick().unwrap().state_hash
        );
    }

    let c_final = restored
        .ecs()
        .get::<&CommsRuntimeComponent>(restored.ecs_handle(uav_id).unwrap())
        .unwrap();
    assert!(!c_final.gnss_locked); // Still inside GNSS denial zone!
    assert!(c_final.visual_matching_active);
    assert_eq!(c_final.gnss_drift_error_m(), 0.0);
    drop(c_final);

    // Damage SENSOR subsystem on `restored` while still in denial zone: optical/TERCOM matching
    // is disabled even though `visual_matching_active == true`, so INS drift resumes!
    {
        let mut int = restored
            .ecs()
            .get::<&mut IntegrityComponent>(restored.ecs_handle(uav_id).unwrap())
            .unwrap();
        int.subsystem_flags = SubsystemMask::SENSOR;
    }
    for _ in 141..=180 {
        restored.step_one_tick().unwrap();
    }
    let c_impaired = restored
        .ecs()
        .get::<&CommsRuntimeComponent>(restored.ecs_handle(uav_id).unwrap())
        .unwrap();
    assert!(c_impaired.visual_matching_active);
    assert!((c_impaired.gnss_drift_error_m() - 6.0).abs() < 0.2); // 2.0 s * 3.0 m/s = 6.0 m
}

#[test]
fn submerged_uuv_loses_gnss_underwater_and_recovers_on_surfacing() {
    let mut catalog = starter_catalog();
    let uuv_hash = catalog
        .register_template(make_pnt_vehicle_template(
            "our:subsurface/ins_uuv",
            MobilityDomain::Subsurface,
            1.5,
            false,
        ))
        .unwrap();

    // East of 121.8 E is ocean basin (`water = 0 m`, `seabed = -300 m`):
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 300.0, 15_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    let uuv_pos = lla_to_ecef(LlaCoord::from_degrees(25.0, 122.1, -40.0).unwrap());
    let uuv_enu = LocalEnuFrame::from_ecef(uuv_pos).unwrap();
    let uuv_ori = orientation_from_enu_heading_pitch(&uuv_enu, 0.0, 0.0).unwrap();
    let uuv_id = world
        .spawn_entity(SpawnParams {
            template_hash: uuv_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(SpaceZoneId::GLOBAL, uuv_pos, uuv_ori).unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let uuv_h = world.ecs_handle(uuv_id).unwrap();

    // Cruise underwater at -40 m for 40 ticks (2.0 s) -> gnss_locked = false, drift = ~3.0 m:
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: uuv_id,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: uuv_id,
                intent: MotionIntent::try_new(0.4, 0.0, 0.0).unwrap(),
            },
        })
        .unwrap();
    for _ in 1..=40 {
        world.step_one_tick().unwrap();
    }
    {
        let c = world.ecs().get::<&CommsRuntimeComponent>(uuv_h).unwrap();
        assert!(!c.gnss_locked);
        assert!((c.gnss_drift_error_m() - 3.0).abs() < 0.2);
    }

    // Pitch nose up ~30 deg for 1.0 s (ticks 41..=60), then hold climb to broach sea surface (0.0 m):
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 41,
            client_seq: 2,
            source_entity_id: uuv_id,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: uuv_id,
                intent: MotionIntent::try_new(0.6, 0.0, 1.0).unwrap(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 61,
            client_seq: 3,
            source_entity_id: uuv_id,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: uuv_id,
                intent: MotionIntent::try_new(0.6, 0.0, 0.0).unwrap(),
            },
        })
        .unwrap();
    for _ in 41..=260 {
        world.step_one_tick().unwrap();
    }

    let c_surfaced = world.ecs().get::<&CommsRuntimeComponent>(uuv_h).unwrap();
    assert!(c_surfaced.gnss_locked);
    assert_eq!(c_surfaced.gnss_drift_error_m(), 0.0);
}
