use std::path::PathBuf;
use std::sync::Arc;

use glam::Quat;
use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, ComponentBundle, ComponentBundleParts,
    EchelonLevel, EntityTemplate, FactionId, Identifier, IdentitySpec, KinematicsSpec,
    PostureSpec, PostureState, PresentationSpec, ProtectedStatus, ProvenanceKind, ProvenanceMeta,
    ResourcePoolSpec, RoEPolicy, SymbolTemplateSpec, TransformSpec,
};
use our_spatial::{
    lla_to_ecef, AnalyticalRidgeEnv, BoundingSphereEcef, EnvProvider, KinematicEnvelope, LlaCoord,
    MobilityDomain, MotionIntent, SpaceZoneId, TransformEcef, Wgs84FallbackEnv,
};

use our_sim_kernel::{
    CommandRejectReason, EventSourceKind, FactPayload, KernelCommand, KernelError,
    KernelInputEnvelope, SessionClock, SimWorld, SpawnParams, SyncTier, WorldSnapshot,
    SNAPSHOT_FORMAT_VERSION,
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

fn add_deploying_ugv(catalog: &mut CatalogRegistry) -> our_schema::ContentHash {
    let envelope =
        KinematicEnvelope::try_new(-5.0, 30.0, 5.0, 8.0, 0.0, 0.8, 0.0, 2.0).unwrap();
    let tpl = EntityTemplate::try_new(
        id("our:ground/snap_ugv"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "Snapshot Test UGV",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 2.5).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Ground, envelope)),
            posture: Some(PostureSpec::try_new(PostureState::Deploying, 12, 0.4, 0.6).unwrap()),
            resources: vec![ResourcePoolSpec::try_new(id("battery_kwh"), 12.0, 2.0, 1.5).unwrap()],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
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
        .unwrap(),
    )
    .unwrap();
    let hash = tpl.template_hash();
    catalog.register_template(tpl).unwrap();
    hash
}

#[test]
fn fact_event_dual_sequence_numbering_and_stage_emission() {
    let mut catalog = starter_catalog();
    let ugv_hash = add_deploying_ugv(&mut catalog);
    let radar_hash = catalog
        .latest_template(&id("our:ground/static_ew_radar"))
        .unwrap()
        .template_hash();

    let mut world = SimWorld::new(catalog, SessionClock::try_new(50, 1.0, false).unwrap());
    let lla = LlaCoord::from_degrees(25.2, 121.2, 0.0).unwrap();
    let tf = TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(lla), Quat::IDENTITY).unwrap();

    // Tick 0 spawns should record monotonic `(tick=0, seq_in_tick=1..=2)` in buffered events.
    let ugv_id = world
        .spawn_entity(SpawnParams {
            template_hash: ugv_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(tf),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let radar_id = world
        .spawn_entity(SpawnParams {
            template_hash: radar_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(tf),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    let setup_events = world.drain_fact_events();
    assert_eq!(setup_events.len(), 2);
    assert_eq!(setup_events[0].tick, 0);
    assert_eq!(setup_events[0].seq_in_tick, 1);
    assert_eq!(setup_events[0].source_kind.as_str(), "director");
    assert_eq!(setup_events[0].payload.event_type(), "entity_spawned");
    assert_eq!(setup_events[1].tick, 0);
    assert_eq!(setup_events[1].seq_in_tick, 2);
    assert!(world.drain_fact_events().is_empty());

    // Queue one valid MotionIntent (tick 1) and one invalid MotionIntent on static radar (tick 1).
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: ugv_id,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: ugv_id,
                intent: MotionIntent::try_new(0.8, 0.0, 0.0).unwrap(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 2,
            source_entity_id: ugv_id,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: radar_id,
                intent: MotionIntent::HOLD_ZERO,
            },
        })
        .unwrap();

    let rep1 = world.step_one_tick().unwrap();
    assert_eq!(rep1.tick, 1);
    // Tick 1 emits: (1,1) MotionIntentApplied, (1,2) CommandRejected, (1,3) MissingDemTile (Wgs84FallbackEnv)
    assert_eq!(rep1.events.len(), 3);
    for (idx, ev) in rep1.events.iter().enumerate() {
        assert_eq!(ev.tick, 1);
        assert_eq!(ev.seq_in_tick, (idx + 1) as u64);
    }
    assert_eq!(rep1.events[0].min_tier, SyncTier::Unit);
    assert_eq!(rep1.events[0].source_kind, EventSourceKind::Player);
    assert!(matches!(
        rep1.events[0].payload,
        FactPayload::MotionIntentApplied { target_entity_id, .. } if target_entity_id == ugv_id
    ));
    assert!(matches!(
        rep1.events[1].payload,
        FactPayload::CommandRejected {
            target_entity_id,
            reason: CommandRejectReason::NotKinematic,
            ..
        } if target_entity_id == radar_id
    ));
    assert!(matches!(rep1.events[2].payload, FactPayload::MissingDemTile { .. }));

    // Step to tick 12: UGV (deploy_transition_ticks=12) emits DeployCompleted at tick 12!
    let mut deploy_tick = None;
    for _ in 2..=12 {
        let r = world.step_one_tick().unwrap();
        for ev in &r.events {
            if let FactPayload::DeployCompleted {
                entity_id,
                new_posture,
            } = ev.payload
            {
                assert_eq!(entity_id, ugv_id);
                assert_eq!(new_posture, PostureState::Combat);
                deploy_tick = Some((ev.tick, ev.seq_in_tick));
            }
        }
    }
    assert_eq!(deploy_tick, Some((12, 1)));
}

#[test]
fn snapshot_roundtrip_and_continuation_matches_uninterrupted_run() {
    let mut catalog = starter_catalog();
    let ugv_hash = add_deploying_ugv(&mut catalog);
    let uav_v1 = catalog
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();
    let uav_v2 = catalog
        .get_template_by_version(&id("our:air/recon_uav"), 2)
        .unwrap()
        .template_hash();
    let radar_hash = catalog
        .latest_template(&id("our:ground/static_ew_radar"))
        .unwrap()
        .template_hash();

    let ridge = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 1200.0, 30_000.0, -250.0).unwrap(),
    );
    let env: Arc<dyn EnvProvider> = ridge.clone();

    let mut continuous = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    let tf_air = TransformEcef::try_new(
        SpaceZoneId::GLOBAL,
        lla_to_ecef(LlaCoord::from_degrees(25.0, 121.0, 2200.0).unwrap()),
        Quat::IDENTITY,
    )
    .unwrap();
    let ugv_sample = ridge.sample_at_degrees(24.92, 121.0, 0.0).unwrap();
    let tf_ground = TransformEcef::try_new(
        SpaceZoneId::GLOBAL,
        lla_to_ecef(LlaCoord::from_degrees(24.92, 121.0, ugv_sample.terrain_alt_m).unwrap()),
        Quat::IDENTITY,
    )
    .unwrap();

    for (tpl, tf, faction) in [
        (uav_v1, tf_air, 1),
        (uav_v2, tf_air, 1),
        (ugv_hash, tf_ground, 1),
        (radar_hash, tf_ground, 2),
    ] {
        continuous
            .spawn_entity(SpawnParams {
                template_hash: tpl,
                faction_id: FactionId::new(faction),
                initial_transform: Some(tf),
                initial_vel_ecef: None,
            is_c2_anchor: false,
            })
            .unwrap();
    }

    // Phase 1 commands (ticks 1..=10)
    for (seq, tick, target, intent) in [
        (1, 1, 1, MotionIntent::try_new(1.0, 0.2, 0.3).unwrap()),
        (2, 1, 3, MotionIntent::try_new(0.9, -0.1, 0.0).unwrap()),
        (3, 6, 2, MotionIntent::try_new(1.0, -0.35, 0.1).unwrap()),
    ] {
        continuous
            .submit_input(KernelInputEnvelope {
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

    for _ in 0..10 {
        continuous.step_one_tick().unwrap();
    }
    assert_eq!(continuous.clock().current_tick(), 10);

    // Export binary WorldSnapshot at tick K = 10 -> wire bytes -> decode -> restore at 16x speed!
    let snapshot = continuous.export_snapshot().unwrap();
    assert_eq!(snapshot.format_version, SNAPSHOT_FORMAT_VERSION);
    assert_eq!(snapshot.tick, 10);
    let wire_bytes = snapshot.to_bytes().unwrap();
    let decoded = WorldSnapshot::from_bytes(&wire_bytes).unwrap();
    assert_eq!(snapshot, decoded);

    let mut restored = SimWorld::restore_snapshot(&decoded, catalog, env, 16.0, false).unwrap();
    assert_eq!(
        continuous.compute_state_hash().unwrap(),
        restored.compute_state_hash().unwrap()
    );
    assert_eq!(restored.clock().current_tick(), 10);
    assert_eq!(restored.clock().requested_speed(), 16.0);

    // Phase 2 identical commands (ticks 11..=30) fed into BOTH uninterrupted and restored worlds:
    let post_inputs = [
        KernelInputEnvelope {
            target_tick: 11,
            client_seq: 100,
            source_entity_id: 1,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: 1,
                intent: MotionIntent::try_new(0.5, -0.4, -0.2).unwrap(),
            },
        },
        KernelInputEnvelope {
            target_tick: 18,
            client_seq: 101,
            source_entity_id: 3,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: 3,
                intent: MotionIntent::try_new(-0.5, 0.3, 0.0).unwrap(),
            },
        },
    ];
    for cmd in &post_inputs {
        continuous.submit_input(cmd.clone()).unwrap();
        restored.submit_input(cmd.clone()).unwrap();
    }

    for tick in 11..=30 {
        let r_cont = continuous.step_one_tick().unwrap();
        let r_rest = restored.step_one_tick().unwrap();
        assert_eq!(r_cont.tick, tick);
        assert_eq!(r_rest.tick, tick);
        assert_eq!(r_cont.state_hash, r_rest.state_hash);
        assert_eq!(r_cont.events, r_rest.events);
    }

    // SpatialIndex3d queries on restored match uninterrupted world identically:
    let sphere = BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, tf_ground.pos_ecef(), 200.0).unwrap();
    assert_eq!(
        continuous.spatial_index().query_sphere(&sphere),
        restored.spatial_index().query_sphere(&sphere)
    );
}

#[test]
fn snapshot_restore_fails_fast_on_corruption_tampering_or_wrong_catalog() {
    let catalog = starter_catalog();
    let uav_v1 = catalog
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();

    let mut world = SimWorld::new(catalog.clone(), SessionClock::try_new(50, 1.0, false).unwrap());
    world
        .spawn_entity(SpawnParams {
            template_hash: uav_v1,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(12.0, 34.0, 1000.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    world.step_one_tick().unwrap();

    let snap = world.export_snapshot().unwrap();
    let raw = snap.to_bytes().unwrap();

    // 1. Corrupt header magic -> InvalidSnapshot
    let mut bad_magic = raw.clone();
    bad_magic[0] = b'X';
    assert!(matches!(
        WorldSnapshot::from_bytes(&bad_magic),
        Err(KernelError::InvalidSnapshot { .. })
    ));

    // 1b. Trailing garbage bytes -> InvalidSnapshot (never silently ignored)
    let mut trailing = raw.clone();
    trailing.push(0xAB);
    assert!(matches!(
        WorldSnapshot::from_bytes(&trailing),
        Err(KernelError::InvalidSnapshot { .. })
    ));

    // 2. Mismatched CatalogRegistry -> SnapshotScenarioMismatch
    let mut other_catalog = catalog.clone();
    add_deploying_ugv(&mut other_catalog);
    assert!(matches!(
        SimWorld::restore_snapshot(
            &snap,
            other_catalog,
            Arc::new(Wgs84FallbackEnv),
            1.0,
            false
        ),
        Err(KernelError::SnapshotScenarioMismatch { .. })
    ));

    // 3. Tampered expected state_hash -> SnapshotStateHashMismatch
    let mut bad_hash_snap = snap.clone();
    let mut bytes = *bad_hash_snap.state_hash.as_bytes();
    bytes[0] ^= 0xFF;
    bad_hash_snap.state_hash = our_schema::ContentHash::from_bytes(bytes);
    assert!(matches!(
        SimWorld::restore_snapshot(
            &bad_hash_snap,
            catalog.clone(),
            Arc::new(Wgs84FallbackEnv),
            1.0,
            false
        ),
        Err(KernelError::SnapshotStateHashMismatch { .. })
    ));

    // 4. Unsupported format version -> InvalidSnapshot
    let mut bad_ver_snap = snap;
    bad_ver_snap.format_version = 999;
    assert!(matches!(
        SimWorld::restore_snapshot(
            &bad_ver_snap,
            catalog,
            Arc::new(Wgs84FallbackEnv),
            1.0,
            false
        ),
        Err(KernelError::InvalidSnapshot { .. })
    ));
}
