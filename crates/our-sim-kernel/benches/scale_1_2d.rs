//! Single-core `--release` scalability benchmark for Node `1.2d` Exit Criteria (`ROADMAP.md §1.2d`):
//! Measures single-threaded full 8-stage `SimWorld::step_one_tick` latency across
//! `1,000`, `5,000`, and `10,000` active entities in realistic multi-domain theater densities.

use std::collections::{BTreeMap, BTreeSet};
use std::f32::consts::TAU;
use std::hint::black_box;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use criterion::{criterion_group, criterion_main, BenchmarkId, Criterion};

use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, CommsBearerKind, CommsBearerSpec, CommsSpec,
    ComponentBundle, ComponentBundleParts, EchelonLevel, EmconLevel, EntityTemplate, FactionId,
    Identifier, IdentitySpec, IntegritySpec, KinematicsSpec, PostureSpec, PostureState,
    PresentationSpec, ProtectedStatus, ProvenanceKind, ProvenanceMeta, RoEPolicy, SensorDomain,
    SensorSpec, SignaturesSpec, SymbolTemplateSpec, TransformSpec,
};
use our_spatial::{
    lla_to_ecef, orientation_from_enu_heading_pitch, AnalyticalRidgeEnv, EnvProvider,
    KinematicEnvelope, LlaCoord, LocalEnuFrame, MobilityDomain, SpaceZoneId, TransformEcef,
};

use our_sim_kernel::{
    KernelCommand, KernelInputEnvelope, SessionClock, SimWorld, SpawnParams, TaskVerb,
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

fn build_scaled_world(entity_count: usize) -> SimWorld {
    let mut catalog = starter_catalog();
    let air_env = KinematicEnvelope::try_new(10.0, 75.0, 10.0, 10.0, 8.0, 1.0, 0.5, 2.5).unwrap();
    let rf_comms = CommsSpec::try_new(
        vec![CommsBearerSpec::try_new(
            id("uhf"),
            CommsBearerKind::RadioRf,
            40_000.0,
            2_000_000,
            true,
        )
        .unwrap()],
        BTreeSet::from([id("tdl_main")]),
        EmconLevel::Delta,
        false,
        0,
        0.0,
        false,
    )
    .unwrap();

    // 10% sensor+comms C2/ISR nodes, 90% mobile tactical nodes (mirrors realistic brigade/division mix)
    let sensor_tpl = EntityTemplate::try_new(
        id("our:air/bench_sensor_uav"),
        1,
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "1.2d Scale Bench", "GPL-3.0-only")
            .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 3.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Air, air_env)),
            integrity: Some(IntegritySpec::try_new(100.0, BTreeMap::new()).unwrap()),
            signatures: Some(SignaturesSpec::try_new(1.5, 0.8, 0.1, 0.05, None).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.5, 0.6).unwrap()),
            comms: Some(rf_comms),
            sensors: vec![SensorSpec::try_new(
                id("radar"),
                SensorDomain::ActiveRadar,
                20_000.0,
                TAU,
                0.20,
                true,
            )
            .unwrap()],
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
            [3.0, 3.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let mobile_tpl = EntityTemplate::try_new(
        id("our:air/bench_mobile_unit"),
        1,
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "1.2d Scale Bench", "GPL-3.0-only")
            .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 3.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Air, air_env)),
            integrity: Some(IntegritySpec::try_new(100.0, BTreeMap::new()).unwrap()),
            signatures: Some(SignaturesSpec::try_new(1.5, 0.8, 0.1, 0.05, None).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Transit, 0, 0.5, 0.6).unwrap()),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Air,
                default_echelon: EchelonLevel::Individual,
                function_code: id("unit"),
            },
            [3.0, 3.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let sensor_hash = catalog.register_template(sensor_tpl).unwrap();
    let mobile_hash = catalog.register_template(mobile_tpl).unwrap();

    let env = std::sync::Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 50.0, 5_000.0, -300.0).unwrap(),
    ) as std::sync::Arc<dyn EnvProvider>;

    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    let mut assigned_ids = Vec::with_capacity(entity_count);
    // Spread across ~400 km × 400 km regional theater so spatial queries mirror operational density.
    let grid_side = (entity_count as f64).sqrt().ceil() as usize;
    for i in 0..entity_count {
        let gx = (i % grid_side) as f64;
        let gy = (i / grid_side) as f64;
        let lat = 23.0 + (gy / grid_side as f64) * 3.6;
        let lon = 119.0 + (gx / grid_side as f64) * 3.8;
        let alt = 400.0 + ((i % 20) as f64) * 80.0;
        let pos = lla_to_ecef(LlaCoord::from_degrees(lat, lon, alt).unwrap());
        let enu = LocalEnuFrame::from_ecef(pos).unwrap();
        let ori = orientation_from_enu_heading_pitch(&enu, ((i % 8) as f64) * 0.785, 0.0).unwrap();
        let tf = TransformEcef::try_new(SpaceZoneId::GLOBAL, pos, ori).unwrap();

        let is_sensor = i % 10 == 0 || i == 1;
        let faction = FactionId::new(if i % 2 == 0 { 1 } else { 2 });
        let eid = world
            .spawn_entity(SpawnParams {
                template_hash: if is_sensor { sensor_hash } else { mobile_hash },
                faction_id: faction,
                initial_transform: Some(tf),
                initial_vel_ecef: None,
                is_c2_anchor: i < 2,
            })
            .unwrap();
        assigned_ids.push(eid);
    }

    // Issue autonomous patrol waypoints to all units so Stage 3 guidance & kinematics are active.
    let wp = lla_to_ecef(LlaCoord::from_degrees(24.8, 120.9, 900.0).unwrap());
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: 1,
            command: KernelCommand::MissionTask {
                entity_ids: assigned_ids,
                org_ids: vec![],
                verb: TaskVerb::PatrolCap,
                target_posture: PostureState::Combat,
                waypoints_ecef: vec![wp],
                zone_radius_m: 120.0,
                target_speed_mps: 45.0,
                roe_policy: None,
                designated_track_or_entity_id: None,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    world
}

fn bench_kernel_scale_1_2d(c: &mut Criterion) {
    let mut group = c.benchmark_group("sim_kernel_1_2d_single_core_tick");
    group.sample_size(20);
    group.measurement_time(Duration::from_secs(4));

    for &n in &[1_000usize, 5_000usize, 10_000usize] {
        let mut world = build_scaled_world(n);
        // Print one direct wall-clock 10-tick average before criterion loop for easy reading
        let t0 = Instant::now();
        for _ in 0..10 {
            black_box(world.step_one_tick().unwrap());
        }
        let avg_ms = t0.elapsed().as_secs_f64() * 1000.0 / 10.0;
        eprintln!("[scale_1_2d] N={n} active entities: warmup 10-tick avg = {avg_ms:.3} ms/tick");

        group.bench_with_input(BenchmarkId::from_parameter(n), &n, |b, &_count| {
            b.iter(|| {
                black_box(world.step_one_tick().unwrap());
            });
        });
    }
    group.finish();
}

criterion_group!(benches, bench_kernel_scale_1_2d);
criterion_main!(benches);
