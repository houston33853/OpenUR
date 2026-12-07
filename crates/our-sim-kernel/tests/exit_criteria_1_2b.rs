use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;

use glam::Quat;
use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, ComponentBundle, ComponentBundleParts,
    ContentHash, EchelonLevel, EntityTemplate, FactionId, Identifier, IdentitySpec,
    KinematicsSpec, PostureSpec, PostureState, PresentationSpec, ProtectedStatus, ProvenanceKind,
    ProvenanceMeta, ResourcePoolSpec, RoEPolicy, SymbolTemplateSpec, TransformSpec,
};
use our_spatial::{
    ecef_to_lla, lla_to_ecef, AnalyticalRidgeEnv, BoundingSphereEcef, EnvProvider,
    KinematicEnvelope, LlaCoord, MobilityDomain, MotionIntent, SpaceZoneId, TransformEcef,
};
use proptest::prelude::*;

use our_sim_kernel::{
    FactEvent, KernelCommand, KernelInputEnvelope, ResourcePoolSet, SessionClock, SimWorld,
    SpawnParams, TickReport, TransformComponent, WorldSnapshot,
};

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

fn build_unit_template(
    logical_id: &str,
    domain: MobilityDomain,
    envelope: KinematicEnvelope,
    deploy_ticks: u32,
) -> EntityTemplate {
    EntityTemplate::try_new(
        id(logical_id),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Node 1.2b Exit Criteria Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(domain, envelope)),
            posture: Some(
                PostureSpec::try_new(PostureState::Deploying, deploy_ticks, 0.4, 0.65).unwrap(),
            ),
            resources: vec![ResourcePoolSpec::try_new(id("energy"), 100.0, 20.0, 1.5).unwrap()],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: match domain {
                    MobilityDomain::Air => BattleDimension::Air,
                    MobilityDomain::Ground => BattleDimension::Ground,
                    MobilityDomain::Surface => BattleDimension::Surface,
                    MobilityDomain::Subsurface => BattleDimension::Subsurface,
                    MobilityDomain::Space => BattleDimension::Space,
                },
                default_echelon: EchelonLevel::Individual,
                function_code: id("exit_unit"),
            },
            [3.0, 3.0, 1.5],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap()
}

struct TestCatalog {
    registry: CatalogRegistry,
    air_hash: ContentHash,
    ground_hash: ContentHash,
    surface_hash: ContentHash,
    subsurface_hash: ContentHash,
    space_hash: ContentHash,
    radar_hash: ContentHash,
}

fn make_multi_domain_catalog() -> TestCatalog {
    let manifest_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("our-schema/examples/starter_catalog.toml");
    let mut registry = our_schema::CatalogManifest::load_registry_from_toml_file(&manifest_path).unwrap();
    let air_hash = registry
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();
    let radar_hash = registry
        .latest_template(&id("our:ground/static_ew_radar"))
        .unwrap()
        .template_hash();

    let ground_tpl = build_unit_template(
        "our:ground/exit_ugv",
        MobilityDomain::Ground,
        KinematicEnvelope::try_new(-4.0, 28.0, 5.0, 8.0, 0.0, 0.9, 0.0, 2.0).unwrap(),
        4,
    );
    let surface_tpl = build_unit_template(
        "our:surface/exit_usv",
        MobilityDomain::Surface,
        KinematicEnvelope::try_new(-3.0, 22.0, 3.0, 5.0, 0.0, 0.6, 0.0, 1.5).unwrap(),
        2,
    );
    let sub_tpl = build_unit_template(
        "our:subsurface/exit_uuv",
        MobilityDomain::Subsurface,
        KinematicEnvelope::try_new(0.0, 18.0, 2.5, 4.0, 4.0, 0.5, 0.4, 1.0).unwrap(),
        0,
    );
    let space_tpl = build_unit_template(
        "our:space/exit_sat",
        MobilityDomain::Space,
        KinematicEnvelope::try_new(0.0, 4000.0, 15.0, 15.0, 0.0, 0.2, 0.2, 0.5).unwrap(),
        0,
    );

    let ground_hash = registry.register_template(ground_tpl).unwrap();
    let surface_hash = registry.register_template(surface_tpl).unwrap();
    let subsurface_hash = registry.register_template(sub_tpl).unwrap();
    let space_hash = registry.register_template(space_tpl).unwrap();

    TestCatalog {
        registry,
        air_hash,
        ground_hash,
        surface_hash,
        subsurface_hash,
        space_hash,
        radar_hash,
    }
}

fn make_coastal_env() -> (Arc<AnalyticalRidgeEnv>, Arc<dyn EnvProvider>) {
    // Ridge centered at (25 N, 121 E), ocean east of 121.8 E at depth -300 m.
    let ridge = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 900.0, 20_000.0, -300.0).unwrap(),
    );
    let env: Arc<dyn EnvProvider> = ridge.clone();
    (ridge, env)
}

fn populate_multi_domain_world(
    cat: &TestCatalog,
    ridge: &AnalyticalRidgeEnv,
    world: &mut SimWorld,
) -> Vec<u64> {
    let ground_alt = ridge.sample_at_degrees(24.94, 121.05, 0.0).unwrap().terrain_alt_m;
    let specs = [
        // 1: Polar UAV
        (cat.air_hash, 1, LlaCoord::from_degrees(89.4, -179.4, 3500.0).unwrap(), None),
        // 2: Mountain Ground UGV
        (cat.ground_hash, 1, LlaCoord::from_degrees(24.94, 121.05, ground_alt).unwrap(), None),
        // 3: Coastal Ocean Surface USV
        (cat.surface_hash, 1, LlaCoord::from_degrees(25.1, 122.1, 0.0).unwrap(), None),
        // 4: Subsurface UUV inside [-300 m, 0 m] ocean basin
        (cat.subsurface_hash, 1, LlaCoord::from_degrees(25.15, 122.2, -90.0).unwrap(), None),
        // 5: GEO Orbital Satellite (~35,786 km altitude, tangential orbit velocity in ECEF ~ 0)
        (cat.space_hash, 2, LlaCoord::from_degrees(0.0, 121.0, 35_786_000.0).unwrap(), Some([0.0, 0.0, 0.0])),
        // 6: Static EW Radar (Zero Kinematics)
        (cat.radar_hash, 2, LlaCoord::from_degrees(25.02, 121.1, 500.0).unwrap(), None),
    ];

    specs
        .into_iter()
        .map(|(tpl, faction, lla, vel)| {
            world
                .spawn_entity(SpawnParams {
                    template_hash: tpl,
                    faction_id: FactionId::new(faction),
                    initial_transform: Some(
                        TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(lla), Quat::IDENTITY)
                            .unwrap(),
                    ),
                    initial_vel_ecef: vel,
                    is_c2_anchor: false,
                })
                .unwrap()
        })
        .collect()
}

#[derive(Debug, Clone)]
struct InputSpec {
    target_tick: u64,
    client_seq: u64,
    target_slot: usize,
    throttle: f32,
    yaw_rate: f32,
    pitch: f32,
}

fn input_schedule_strategy(max_tick: u64) -> impl Strategy<Value = Vec<InputSpec>> {
    proptest::collection::vec(
        (
            1u64..=max_tick,
            0usize..7usize, // deliberately includes index 5 (static radar -> NotKinematic) and 6 (missing -> EntityNotFound)!
            -100i32..=100i32,
            -80i32..=80i32,
            -100i32..=100i32,
        ),
        1..28,
    )
    .prop_map(|items| {
        items
            .into_iter()
            .enumerate()
            .map(|(idx, (t, slot, th, yaw, pt))| InputSpec {
                target_tick: t,
                client_seq: (idx + 1) as u64,
                target_slot: slot,
                throttle: (th as f32) / 100.0,
                yaw_rate: (yaw as f32) / 100.0,
                pitch: (pt as f32) / 100.0,
            })
            .collect()
    })
}

fn to_envelopes(ids: &[u64], schedule: &[InputSpec]) -> Vec<KernelInputEnvelope> {
    schedule
        .iter()
        .map(|s| {
            let target_entity_id = if s.target_slot < ids.len() {
                ids[s.target_slot]
            } else {
                99_999
            };
            KernelInputEnvelope {
                target_tick: s.target_tick,
                client_seq: s.client_seq,
                source_entity_id: s.client_seq,
                command: KernelCommand::SetMotionIntent {
                    target_entity_id,
                    intent: MotionIntent::try_new(s.throttle, s.yaw_rate, s.pitch).unwrap(),
                },
            }
        })
        .collect()
}

fn drain_to_tick(
    world: &mut SimWorld,
    fixed_dt_ms: u64,
    target_tick: u64,
    wall_ns_per_call: u64,
    max_ticks_per_frame: u32,
    toggle_pause_at: Option<u64>,
) -> BTreeMap<u64, (ContentHash, Vec<FactEvent>)> {
    let mut history = BTreeMap::new();
    let mut paused_once = false;

    while world.clock().current_tick() < target_tick {
        if let Some(p_tick) = toggle_pause_at {
            if !paused_once && world.clock().current_tick() >= p_tick {
                paused_once = true;
                let req = world.clock().requested_speed();
                world.clock_mut().set_time_scale(true, req).unwrap();
                let zero = world.step_wall_frame(wall_ns_per_call, max_ticks_per_frame).unwrap();
                assert!(zero.is_empty());
                assert_eq!(world.clock().actual_speed(), 0.0);
                world.clock_mut().set_time_scale(false, req).unwrap();
            }
        }

        let remaining = (target_tick - world.clock().current_tick()) as u32;
        let reps: Vec<TickReport> = world
            .step_wall_frame(wall_ns_per_call, max_ticks_per_frame.min(remaining))
            .unwrap();
        assert_eq!(world.clock().fixed_dt_ms(), fixed_dt_ms);
        for r in reps {
            history.insert(r.tick, (r.state_hash, r.events));
        }
    }
    history
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(16))]

    #[test]
    fn exit_criterion_1_2b_speed_invariance_1x_10x_60x_and_shuffled_inputs(
        fixed_dt_ms in prop_oneof![Just(20u64), Just(50u64), Just(100u64)],
        schedule in input_schedule_strategy(40),
        pause_tick in 5u64..=30u64,
    ) {
        let cat = make_multi_domain_catalog();
        let (ridge, env) = make_coastal_env();

        let mut w_1x = SimWorld::with_env(
            cat.registry.clone(),
            SessionClock::try_new(fixed_dt_ms, 1.0, false).unwrap(),
            env.clone(),
        );
        let mut w_10x = SimWorld::with_env(
            cat.registry.clone(),
            SessionClock::try_new(fixed_dt_ms, 10.0, false).unwrap(),
            env.clone(),
        );
        let mut w_60x = SimWorld::with_env(
            cat.registry.clone(),
            SessionClock::try_new(fixed_dt_ms, 60.0, false).unwrap(),
            env,
        );

        let ids_1x = populate_multi_domain_world(&cat, &ridge, &mut w_1x);
        let ids_10x = populate_multi_domain_world(&cat, &ridge, &mut w_10x);
        let ids_60x = populate_multi_domain_world(&cat, &ridge, &mut w_60x);
        prop_assert_eq!(&ids_1x, &ids_10x);
        prop_assert_eq!(&ids_1x, &ids_60x);

        let envs = to_envelopes(&ids_1x, &schedule);
        // Feed 1x forward, 10x rotated, 60x reversed!
        for e in &envs {
            w_1x.submit_input(e.clone()).unwrap();
        }
        let mid = envs.len() / 2;
        for e in envs[mid..].iter().chain(envs[..mid].iter()) {
            w_10x.submit_input(e.clone()).unwrap();
        }
        for e in envs.iter().rev() {
            w_60x.submit_input(e.clone()).unwrap();
        }

        let dt_ns = fixed_dt_ms * 1_000_000;
        let hist_1x = drain_to_tick(&mut w_1x, fixed_dt_ms, 40, dt_ns, 100, None);
        let hist_10x = drain_to_tick(&mut w_10x, fixed_dt_ms, 40, dt_ns, 100, Some(pause_tick));
        let hist_60x = drain_to_tick(&mut w_60x, fixed_dt_ms, 40, dt_ns, 13, None);

        prop_assert_eq!(hist_1x.len(), 40);
        prop_assert_eq!(&hist_1x, &hist_10x);
        prop_assert_eq!(&hist_1x, &hist_60x);
    }

    #[test]
    fn exit_criterion_1_2b_snapshot_k_restore_continue_and_isolated_fork(
        k in 1u64..=30u64,
        m in 5u64..=20u64,
        pre_sched in input_schedule_strategy(30),
        post_sched in input_schedule_strategy(50),
    ) {
        let total = k + m;
        let cat = make_multi_domain_catalog();
        let (ridge, env) = make_coastal_env();

        let mut uninterrupted = SimWorld::with_env(
            cat.registry.clone(),
            SessionClock::try_new(50, 1.0, false).unwrap(),
            env.clone(),
        );
        let ids = populate_multi_domain_world(&cat, &ridge, &mut uninterrupted);

        // Split pre-checkpoint (`<= k`) and post-checkpoint (`> k`) inputs:
        for e in to_envelopes(&ids, &pre_sched)
            .into_iter()
            .filter(|e| e.target_tick <= k)
        {
            uninterrupted.submit_input(e).unwrap();
        }

        for _ in 0..k {
            uninterrupted.step_one_tick().unwrap();
        }

        let snap = uninterrupted.export_snapshot().unwrap();
        let snap_bytes = snap.to_bytes().unwrap();
        let parsed = WorldSnapshot::from_bytes(&snap_bytes).unwrap();
        prop_assert_eq!(&snap, &parsed);

        let mut restored = SimWorld::restore_snapshot(
            &parsed,
            cat.registry.clone(),
            env.clone(),
            60.0,
            false,
        )
        .unwrap();
        let mut forked = SimWorld::restore_snapshot(
            &parsed,
            cat.registry.clone(),
            env,
            16.0,
            false,
        )
        .unwrap();

        prop_assert_eq!(
            uninterrupted.compute_state_hash().unwrap(),
            restored.compute_state_hash().unwrap()
        );

        // Apply identical `target_tick in (k + 1)..=total` inputs to uninterrupted and restored:
        for e in to_envelopes(&ids, &post_sched)
            .into_iter()
            .filter(|e| e.target_tick > k && e.target_tick <= total)
        {
            uninterrupted.submit_input(e.clone()).unwrap();
            restored.submit_input(e).unwrap();
        }

        // Apply divergent steering input to `forked` at `k + 1` on UAV #1:
        forked
            .submit_input(KernelInputEnvelope {
                target_tick: k + 1,
                client_seq: 999_999,
                source_entity_id: 999_999,
                command: KernelCommand::SetMotionIntent {
                    target_entity_id: ids[0],
                    intent: MotionIntent::try_new(-1.0, 0.99, -0.99).unwrap(),
                },
            })
            .unwrap();

        for tick in (k + 1)..=total {
            let r_un = uninterrupted.step_one_tick().unwrap();
            let r_re = restored.step_one_tick().unwrap();
            let r_fk = forked.step_one_tick().unwrap();

            prop_assert_eq!(r_un.tick, tick);
            prop_assert_eq!(r_re.tick, tick);
            prop_assert_eq!(r_un.state_hash, r_re.state_hash);
            prop_assert_eq!(r_un.events, r_re.events);

            if tick >= k + 2 {
                // Divergent command at k+1 integrates distinct velocity/attitude into forked branch
                // without ever affecting uninterrupted or restored timelines!
                prop_assert_ne!(r_fk.state_hash, r_un.state_hash);
            }
        }

        // Spatial index on restored matches uninterrupted identically across the whole theater:
        let theater_sphere = BoundingSphereEcef::try_new(
            SpaceZoneId::GLOBAL,
            lla_to_ecef(LlaCoord::from_degrees(25.0, 121.5, 0.0).unwrap()),
            300_000.0,
        )
        .unwrap();
        prop_assert_eq!(
            uninterrupted.spatial_index().query_sphere(&theater_sphere),
            restored.spatial_index().query_sphere(&theater_sphere)
        );
    }
}

#[test]
fn exit_criterion_1_2b_ocean_surface_subsurface_clamping_and_resource_continuity() {
    let cat = make_multi_domain_catalog();
    let (ridge, env) = make_coastal_env();
    let mut world = SimWorld::with_env(
        cat.registry.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );
    let ids = populate_multi_domain_world(&cat, &ridge, &mut world);

    // Command USV (#3) full forward, and UUV (#4) trying to dive below seabed (-300 m) or climb out of water:
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: ids[2],
            command: KernelCommand::SetMotionIntent {
                target_entity_id: ids[2],
                intent: MotionIntent::try_new(1.0, 0.0, 0.0).unwrap(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 2,
            source_entity_id: ids[3],
            command: KernelCommand::SetMotionIntent {
                target_entity_id: ids[3],
                intent: MotionIntent::try_new(1.0, 0.0, 1.0).unwrap(),
            },
        })
        .unwrap();

    for _ in 0..25 {
        world.step_one_tick().unwrap();
    }
    let snap = world.export_snapshot().unwrap();
    let mut restored = SimWorld::restore_snapshot(&snap, cat.registry, env, 1.0, false).unwrap();
    for _ in 25..50 {
        assert_eq!(
            world.step_one_tick().unwrap().state_hash,
            restored.step_one_tick().unwrap().state_hash
        );
    }

    // USV remains pinned strictly at water surface (0.0 m), UUV clamped inside [-300.0, 0.0],
    // static radar untouched, and energy pool regenerated accurately to `min(20 + 2.5*1.5, 100) = 23.75`:
    let usv_lla = ecef_to_lla(
        restored
            .ecs()
            .get::<&TransformComponent>(restored.ecs_handle(ids[2]).unwrap())
            .unwrap()
            .transform
            .pos_ecef(),
    )
    .unwrap();
    assert!(usv_lla.alt_m().abs() < 1e-4);

    let uuv_lla = ecef_to_lla(
        restored
            .ecs()
            .get::<&TransformComponent>(restored.ecs_handle(ids[3]).unwrap())
            .unwrap()
            .transform
            .pos_ecef(),
    )
    .unwrap();
    assert!((-300.0..=1e-4).contains(&uuv_lla.alt_m()));

    let res = restored
        .ecs()
        .get::<&ResourcePoolSet>(restored.ecs_handle(ids[2]).unwrap())
        .unwrap();
    assert!((res.pools.get(&id("energy")).unwrap().current - 23.75).abs() < 1e-3);
}
