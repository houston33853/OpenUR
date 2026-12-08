use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::Arc;

use glam::Quat;
use proptest::prelude::*;

use our_replay_sdk::{
    ReplayBufferConfig, ReplayChapterKind, ReplayCursor, ReplayError, RollingReplayBuffer,
    MIN_REPLAY_MEMORY_BYTES,
};
use our_schema::{
    BattleDimension, BehaviorSpec, CatalogManifest, CatalogRegistry, CommsBearerKind,
    CommsBearerSpec, CommsSpec, ComponentBundle, ComponentBundleParts, ContentHash, EchelonLevel,
    EmconLevel, EntityTemplate, FactionId, Identifier, IdentitySpec, IntegritySpec, KinematicsSpec,
    PostureSpec, PostureState, PresentationSpec, ProtectedStatus, ProvenanceKind, ProvenanceMeta,
    RoEPolicy, SubsystemMask, SymbolTemplateSpec, TransformSpec,
};
use our_sim_kernel::{
    KernelCommand, KernelInputEnvelope, RemoteControlKind, SessionClock, SimWorld, SpawnParams,
    TaskVerb,
};
use our_spatial::{
    lla_to_ecef, BoundingSphereEcef, EnvProvider, KinematicEnvelope, LlaCoord, MobilityDomain,
    MotionIntent, SpaceZoneId, TransformEcef, Wgs84FallbackEnv,
};

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

fn build_replay_test_catalog() -> (CatalogRegistry, ContentHash, ContentHash) {
    let starter_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("our-schema/examples/starter_catalog.toml");
    let mut catalog = CatalogManifest::load_registry_from_toml_file(&starter_path).unwrap();

    let uav_hash = catalog
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();

    // Register a GEO SATCOM USV (`250 ms` RTT -> `3`-tick one-way C2 downlink & uplink delay at `50 ms/tick`)
    // so checkpointing & seek reconstruction exercise in-flight C2 packets across checkpoint boundaries!
    let sat_usv = EntityTemplate::try_new(
        id("our:surface/replay_satcom_usv"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "1.4a.1 Replay & Fork Test Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 6.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(
                MobilityDomain::Surface,
                KinematicEnvelope::try_new(-2.0, 22.0, 3.0, 4.0, 0.0, 0.4, 0.0, 1.0).unwrap(),
            )),
            integrity: Some(IntegritySpec::try_new(120.0, Default::default()).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.5, 0.7).unwrap()),
            comms: Some(
                CommsSpec::try_new(
                    vec![CommsBearerSpec::try_new(
                        id("sat_ka"),
                        CommsBearerKind::Satcom,
                        38_000_000.0,
                        4_000_000,
                        false,
                    )
                    .unwrap()],
                    BTreeSet::from([id("tdl_swarm_mesh")]),
                    EmconLevel::Delta,
                    false,
                    0,
                    0.0,
                    false,
                )
                .unwrap(),
            ),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, Vec::new(), None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Surface,
                default_echelon: EchelonLevel::Individual,
                function_code: id("usv"),
            },
            [5.0, 2.0, 2.0],
            None,
            Vec::new(),
            None,
        )
        .unwrap(),
    )
    .unwrap();
    let sat_hash = catalog.register_template(sat_usv).unwrap();

    (catalog, uav_hash, sat_hash)
}

#[test]
fn ten_thousand_ticks_rolling_eviction_and_exact_seek_reconstruction() {
    let (catalog, uav_hash, sat_hash) = build_replay_test_catalog();
    let env: Arc<dyn EnvProvider> = Arc::new(Wgs84FallbackEnv);

    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        Arc::clone(&env),
    );

    let _anchor = world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(24.0, 121.5, 1_200.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();

    let scout_uav = world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(24.05, 121.52, 1_200.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    let sat_usv = world
        .spawn_entity(SpawnParams {
            template_hash: sat_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(24.0, 122.2, 0.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // 250-tick checkpoint interval, 2,000-tick rolling window across 10,500 continuous ticks:
    let cfg = ReplayBufferConfig::try_new(250, 2_000, 64 * 1024 * 1024).unwrap();
    let mut buffer = RollingReplayBuffer::from_world(cfg, &world).unwrap();

    let total_ticks = 10_500u64;
    let mut truth_hashes = Vec::with_capacity((total_ticks + 1) as usize);
    truth_hashes.push(world.compute_state_hash().unwrap());

    let mut next_seq = 1u64;
    for next_tick in 1..=total_ticks {
        // Inject periodic MissionTask onto GEO Satcom USV (creates 3-tick in-flight downlink & uplink packets
        // straddling checkpoint multiples like 8,500, 9,000, 9,500, 10,000):
        if next_tick % 249 == 0 {
            let lat = 24.0 + ((next_tick % 10) as f64) * 0.02;
            let wp = lla_to_ecef(LlaCoord::from_degrees(lat, 122.25, 0.0).unwrap());
            world
                .submit_input(KernelInputEnvelope {
                    target_tick: next_tick,
                    client_seq: next_seq,
                    source_entity_id: 1,
                    command: KernelCommand::MissionTask {
                        entity_ids: vec![sat_usv],
                        org_ids: Vec::new(),
                        verb: TaskVerb::MoveWaypoints,
                        target_posture: PostureState::Combat,
                        waypoints_ecef: vec![wp],
                        zone_radius_m: 150.0,
                        target_speed_mps: 16.0,
                        roe_policy: None,
                        designated_track_or_entity_id: None,
                    },
                })
                .unwrap();
            next_seq += 1;
        }

        // Inject tactical waypoint changes & EMCON transitions on RF scout UAV:
        if next_tick % 400 == 10 {
            let lon = 121.52 + ((next_tick / 400) % 5) as f64 * 0.01;
            let wp = lla_to_ecef(LlaCoord::from_degrees(24.08, lon, 1_300.0).unwrap());
            world
                .submit_input(KernelInputEnvelope {
                    target_tick: next_tick,
                    client_seq: next_seq,
                    source_entity_id: 1,
                    command: KernelCommand::MissionTask {
                        entity_ids: vec![scout_uav],
                        org_ids: Vec::new(),
                        verb: TaskVerb::MoveWaypoints,
                        target_posture: PostureState::Combat,
                        waypoints_ecef: vec![wp],
                        zone_radius_m: 200.0,
                        target_speed_mps: 45.0,
                        roe_policy: None,
                        designated_track_or_entity_id: None,
                    },
                })
                .unwrap();
            next_seq += 1;
        }

        // Inject Stage 1 Director jamming & GNSS denial zone toggles inside the retained window:
        if next_tick == 9_100 {
            let center = lla_to_ecef(LlaCoord::from_degrees(24.05, 121.52, 1_200.0).unwrap());
            world
                .submit_input(KernelInputEnvelope {
                    target_tick: next_tick,
                    client_seq: next_seq,
                    source_entity_id: 99,
                    command: KernelCommand::SetGnssDenialZone {
                        zone_id: 1,
                        area: BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, center, 35_000.0)
                            .unwrap(),
                        reason: "1.4a.1_gnss_drill".to_owned(),
                    },
                })
                .unwrap();
            next_seq += 1;
        }
        if next_tick == 9_600 {
            world
                .submit_input(KernelInputEnvelope {
                    target_tick: next_tick,
                    client_seq: next_seq,
                    source_entity_id: 99,
                    command: KernelCommand::DirectorSetEntityJamming {
                        target_entity_id: scout_uav,
                        jamming_ratio: 0.99,
                        reason: "1.4a.1_jam_drill".to_owned(),
                    },
                })
                .unwrap();
            next_seq += 1;
        }
        if next_tick == 9_850 {
            world
                .submit_input(KernelInputEnvelope {
                    target_tick: next_tick,
                    client_seq: next_seq,
                    source_entity_id: 99,
                    command: KernelCommand::DirectorSetEntityJamming {
                        target_entity_id: scout_uav,
                        jamming_ratio: 0.0,
                        reason: "1.4a.1_jam_clear".to_owned(),
                    },
                })
                .unwrap();
            next_seq += 1;
        }

        let report = world.step_one_tick().unwrap();
        truth_hashes.push(report.state_hash);
        buffer.record_tick(&world, &report).unwrap();
    }

    assert_eq!(buffer.latest_tick(), 10_500);
    // Rolling window `max_window_ticks = 2,000` with `250`-tick checkpoints retains `[8_500..=10_500]`.
    assert_eq!(buffer.earliest_tick(), 8_500);
    assert!(buffer.checkpoint_count() <= 10);

    // Seeking evicted ticks `< earliest_tick` MUST fail fast with `TickOutOfWindow`:
    assert!(matches!(
        buffer.reconstruct_world_at(8_499, catalog.clone(), Arc::clone(&env), 1.0, false),
        Err(ReplayError::TickOutOfWindow {
            target_tick: 8_499,
            earliest_tick: 8_500,
            latest_tick: 10_500,
        })
    ));

    // Reconstruct boundary ticks, mid-segment ticks, in-flight SATCOM transit ticks (`249 * 35 = 8715`, `+1`, `+2`),
    // jamming/recovery ticks, and `latest_tick`:
    let sample_ticks = [
        8_500, 8_501, 8_715, 8_716, 8_717, 9_000, 9_100, 9_101, 9_600, 9_605, 9_850, 10_249,
        10_500,
    ];
    for &t in &sample_ticks {
        let reconstructed = buffer
            .reconstruct_world_at(t, catalog.clone(), Arc::clone(&env), 1.0, true)
            .unwrap();
        assert_eq!(reconstructed.clock().current_tick(), t);
        assert!(reconstructed.clock().is_paused());
        let got_hash = reconstructed.compute_state_hash().unwrap();
        assert_eq!(
            got_hash, truth_hashes[t as usize],
            "reconstructed state_hash at tick {t} MUST match original live timeline bit-for-bit"
        );
    }

    // Chapter markers inside `[8_500..=10_500]` captured Director interventions and CommsLinkLost:
    let chapters = buffer.chapter_marks();
    assert!(
        chapters
            .iter()
            .any(|m| m.tick == 9_600 && m.kind == ReplayChapterKind::DirectorIntervention),
        "chapter marks must index DirectorAudit at tick 9600"
    );
    assert!(
        chapters
            .iter()
            .any(|m| m.tick == 9_600 && m.kind == ReplayChapterKind::CommsLinkLost),
        "chapter marks must index CommsLinkLost at tick 9600"
    );
}

#[test]
fn replay_cursor_scrubbing_16x_wall_playback_and_isolated_fork_zero_pollution() {
    let (catalog, uav_hash, _sat_hash) = build_replay_test_catalog();
    let env: Arc<dyn EnvProvider> = Arc::new(Wgs84FallbackEnv);

    let mut live_world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, true).unwrap(),
        Arc::clone(&env),
    );
    let _anchor = live_world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.0, 121.5, 1_000.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();

    let cfg = ReplayBufferConfig::try_new(40, 160, 16 * 1024 * 1024).unwrap();
    let mut buffer = RollingReplayBuffer::from_world(cfg, &live_world).unwrap();

    // Exercise pre-start Director setup at paused `tick == 0` + `refresh_prestart_baseline`:
    let wingman_pos = lla_to_ecef(LlaCoord::from_degrees(25.02, 121.52, 1_000.0).unwrap());
    let rej = live_world
        .apply_prestart_director_command(
            1,
            99,
            KernelCommand::DirectorSpawnEntity {
                params: SpawnParams {
                    template_hash: uav_hash,
                    faction_id: FactionId::new(1),
                    initial_transform: Some(
                        TransformEcef::try_new(SpaceZoneId::GLOBAL, wingman_pos, Quat::IDENTITY)
                            .unwrap(),
                    ),
                    initial_vel_ecef: None,
                    is_c2_anchor: false,
                },
                reason: "prestart_wingman".to_owned(),
            },
        )
        .unwrap();
    assert!(rej.is_empty());
    buffer.refresh_prestart_baseline(&live_world).unwrap();

    live_world.clock_mut().set_time_scale(false, 1.0).unwrap();
    let wingman_id = 2;

    // Acquire lease on wingman at tick 1 and fly for 120 ticks:
    live_world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 10,
            source_entity_id: 500,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: wingman_id,
                slot_id: id("flight_primary"),
                holder_session_id: 500,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();

    for t in 1..=120u64 {
        if t % 10 == 2 {
            live_world
                .submit_input(KernelInputEnvelope {
                    target_tick: t,
                    client_seq: 100 + t,
                    source_entity_id: 500,
                    command: KernelCommand::ControlSlotInput {
                        target_entity_id: wingman_id,
                        slot_id: id("flight_primary"),
                        lease_token: 1,
                        intent: MotionIntent::try_new(0.8, 0.15, 0.0).unwrap(),
                    },
                })
                .unwrap();
        }
        if t % 20 == 0 {
            live_world
                .submit_input(KernelInputEnvelope {
                    target_tick: t,
                    client_seq: 500 + t,
                    source_entity_id: 500,
                    command: KernelCommand::LeaseHeartbeat {
                        target_entity_id: wingman_id,
                        slot_id: id("flight_primary"),
                        lease_token: 1,
                    },
                })
                .unwrap();
        }
        let rep = live_world.step_one_tick().unwrap();
        buffer.record_tick(&live_world, &rep).unwrap();
    }

    // Cannot reset pre-start baseline once history has advanced:
    assert!(matches!(
        buffer.refresh_prestart_baseline(&live_world),
        Err(ReplayError::BaselineResetForbidden { .. })
    ));

    // Open ReplayCursor at tick 10 at 16x ReplayTime speed:
    let mut cursor =
        ReplayCursor::open_at(&buffer, 10, catalog.clone(), Arc::clone(&env), 16.0, false).unwrap();
    assert_eq!(cursor.current_tick(), 10);
    assert_eq!(
        cursor.current_state_hash().unwrap(),
        buffer.state_hash_at(10).unwrap()
    );

    // Incremental forward scrub within same checkpoint segment (`10 -> 25`, checkpoint is at `0` & `40`):
    cursor.seek_to_tick(&buffer, 25).unwrap();
    assert_eq!(
        cursor.current_state_hash().unwrap(),
        buffer.state_hash_at(25).unwrap()
    );

    // Cross-checkpoint forward jump (`25 -> 95`) and backward scrub (`95 -> 42` and `42 -> 0`):
    for &seek_t in &[95u64, 42, 0, 55] {
        cursor.seek_to_tick(&buffer, seek_t).unwrap();
        assert_eq!(cursor.current_tick(), seek_t);
        assert_eq!(
            cursor.current_state_hash().unwrap(),
            buffer.state_hash_at(seek_t).unwrap()
        );
    }

    // Advance cursor at 16x ReplayTime across 100 ms wall frames (`100 ms * 16x = 1,600 ms = 32 ticks/frame`):
    let frame_reps = cursor.step_wall_frame(&buffer, 100_000_000, 64).unwrap();
    assert_eq!(frame_reps.len(), 32);
    assert_eq!(cursor.current_tick(), 87);
    assert_eq!(
        cursor.current_state_hash().unwrap(),
        buffer.state_hash_at(87).unwrap()
    );

    // Fork an isolated SimWorld at tick 60 (`buffer.fork_world_at`) AND at tick 87 (`cursor.fork_here`),
    // inject aggressive divergent inputs into both forks, and prove zero mutation of live_world & buffer!
    let live_hash_before_fork = live_world.compute_state_hash().unwrap();
    let buf_hash_60_before = buffer.state_hash_at(60).unwrap();
    let buf_hash_87_before = buffer.state_hash_at(87).unwrap();

    let mut fork_60 = buffer
        .fork_world_at(60, catalog.clone(), Arc::clone(&env), 1.0, false)
        .unwrap();
    assert_eq!(fork_60.compute_state_hash().unwrap(), buf_hash_60_before);

    fork_60
        .submit_input(KernelInputEnvelope {
            target_tick: 61,
            client_seq: 9_999,
            source_entity_id: 99,
            command: KernelCommand::DirectorSetSubsystemDamage {
                target_entity_id: wingman_id,
                subsystem_flags: SubsystemMask::MOBILITY.union(SubsystemMask::SENSOR),
                reason: "what_if_mobility_kill".to_owned(),
            },
        })
        .unwrap();
    for _ in 61..=87 {
        fork_60.step_one_tick().unwrap();
    }
    let fork_60_hash_at_87 = fork_60.compute_state_hash().unwrap();
    assert_ne!(
        fork_60_hash_at_87, buf_hash_87_before,
        "divergent what-if intervention on forked SimWorld must evolve along an independent causal branch"
    );

    let mut fork_87 = cursor.fork_here(1.0, false).unwrap();
    assert_eq!(fork_87.compute_state_hash().unwrap(), buf_hash_87_before);
    fork_87
        .submit_input(KernelInputEnvelope {
            target_tick: 88,
            client_seq: 8_888,
            source_entity_id: 500,
            command: KernelCommand::ControlSlotInput {
                target_entity_id: wingman_id,
                slot_id: id("flight_primary"),
                lease_token: 1,
                intent: MotionIntent::try_new(1.0, -0.8, 0.5).unwrap(),
            },
        })
        .unwrap();
    let rep_fork_88 = fork_87.step_one_tick().unwrap();
    assert_eq!(rep_fork_88.tick, 88);

    // Live world & replay buffer hashes remain 100% untouched:
    assert_eq!(live_world.compute_state_hash().unwrap(), live_hash_before_fork);
    assert_eq!(buffer.state_hash_at(60).unwrap(), buf_hash_60_before);
    assert_eq!(buffer.state_hash_at(87).unwrap(), buf_hash_87_before);

    // Pause cursor at tick 87 while live_world advances 200 more ticks (evicting tick 87 out of the 160-tick window),
    // and verify `clamp_to_window` snaps the paused cursor cleanly onto `buffer.earliest_tick()`!
    cursor.set_paused(true).unwrap();
    for t in 121..=320u64 {
        if t % 20 == 0 {
            live_world
                .submit_input(KernelInputEnvelope {
                    target_tick: t,
                    client_seq: 500 + t,
                    source_entity_id: 500,
                    command: KernelCommand::LeaseHeartbeat {
                        target_entity_id: wingman_id,
                        slot_id: id("flight_primary"),
                        lease_token: 1,
                    },
                })
                .unwrap();
        }
        let rep = live_world.step_one_tick().unwrap();
        buffer.record_tick(&live_world, &rep).unwrap();
    }
    assert!(buffer.earliest_tick() > 87);
    let clamped = cursor.clamp_to_window(&buffer).unwrap();
    assert!(clamped);
    assert_eq!(cursor.current_tick(), buffer.earliest_tick());
    assert_eq!(
        cursor.current_state_hash().unwrap(),
        buffer.state_hash_at(buffer.earliest_tick()).unwrap()
    );
}

#[test]
fn memory_quota_eviction_and_fail_fast_error_guards() {
    assert!(matches!(
        ReplayBufferConfig::try_new(0, 100, MIN_REPLAY_MEMORY_BYTES),
        Err(ReplayError::InvalidConfig {
            field: "snapshot_interval_ticks",
            ..
        })
    ));
    assert!(matches!(
        ReplayBufferConfig::try_new(50, 49, MIN_REPLAY_MEMORY_BYTES),
        Err(ReplayError::InvalidConfig {
            field: "max_window_ticks",
            ..
        })
    ));
    assert!(matches!(
        ReplayBufferConfig::try_new(10, 100, MIN_REPLAY_MEMORY_BYTES - 1),
        Err(ReplayError::InvalidConfig {
            field: "max_memory_bytes",
            ..
        })
    ));

    let (catalog, uav_hash, _) = build_replay_test_catalog();
    let env: Arc<dyn EnvProvider> = Arc::new(Wgs84FallbackEnv);
    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        Arc::clone(&env),
    );
    world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 500.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();

    // Tight 16 KiB memory quota with a huge 50,000-tick horizon forces memory-driven eviction:
    let tight_quota = 16 * 1024;
    let cfg = ReplayBufferConfig::try_new(10, 50_000, tight_quota).unwrap();
    let mut buffer = RollingReplayBuffer::from_world(cfg, &world).unwrap();

    for _ in 1..=400 {
        let rep = world.step_one_tick().unwrap();
        buffer.record_tick(&world, &rep).unwrap();
        assert!(
            buffer.total_memory_bytes() <= tight_quota,
            "memory quota violated: {} > {}",
            buffer.total_memory_bytes(),
            tight_quota
        );
    }
    assert!(
        buffer.earliest_tick() > 0,
        "tight memory quota must evict oldest checkpoints long before the 50,000-tick horizon"
    );

    // Non-contiguous tick submission fails fast:
    let rep_401 = world.step_one_tick().unwrap();
    let rep_402 = world.step_one_tick().unwrap();
    assert!(matches!(
        buffer.record_tick(&world, &rep_402),
        Err(ReplayError::NonContiguousTick {
            expected_tick: 401,
            got_tick: 402,
        })
    ));
    // World already at 402 vs report at 401 also fails fast:
    assert!(matches!(
        buffer.record_tick(&world, &rep_401),
        Err(ReplayError::WorldReportMismatch {
            world_tick: 402,
            report_tick: 401,
        })
    ));
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(12))]

    #[test]
    fn proptest_arbitrary_command_schedule_seek_and_fork_determinism(
        cp_interval in 5u64..25,
        window_mult in 2u64..5,
        total_steps in 60u64..130,
        cmd_mask in prop::collection::vec(0u8..5, 130),
        seek_frac in 0.0f64..1.0,
    ) {
        let (catalog, uav_hash, sat_hash) = build_replay_test_catalog();
        let env: Arc<dyn EnvProvider> = Arc::new(Wgs84FallbackEnv);
        let mut world = SimWorld::with_env(
            catalog.clone(),
            SessionClock::try_new(50, 1.0, false).unwrap(),
            Arc::clone(&env),
        );
        let _anchor = world
            .spawn_entity(SpawnParams {
                template_hash: uav_hash,
                faction_id: FactionId::new(1),
                initial_transform: Some(
                    TransformEcef::try_new(
                        SpaceZoneId::GLOBAL,
                        lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 1_000.0).unwrap()),
                        Quat::IDENTITY,
                    )
                    .unwrap(),
                ),
                initial_vel_ecef: None,
                is_c2_anchor: true,
            })
            .unwrap();
        let uav = world
            .spawn_entity(SpawnParams {
                template_hash: uav_hash,
                faction_id: FactionId::new(1),
                initial_transform: Some(
                    TransformEcef::try_new(
                        SpaceZoneId::GLOBAL,
                        lla_to_ecef(LlaCoord::from_degrees(24.03, 121.03, 1_000.0).unwrap()),
                        Quat::IDENTITY,
                    )
                    .unwrap(),
                ),
                initial_vel_ecef: None,
                is_c2_anchor: false,
            })
            .unwrap();
        let sat = world
            .spawn_entity(SpawnParams {
                template_hash: sat_hash,
                faction_id: FactionId::new(1),
                initial_transform: Some(
                    TransformEcef::try_new(
                        SpaceZoneId::GLOBAL,
                        lla_to_ecef(LlaCoord::from_degrees(24.0, 122.0, 0.0).unwrap()),
                        Quat::IDENTITY,
                    )
                    .unwrap(),
                ),
                initial_vel_ecef: None,
                is_c2_anchor: false,
            })
            .unwrap();

        let cfg = ReplayBufferConfig::try_new(cp_interval, cp_interval * window_mult, 16 * 1024 * 1024).unwrap();
        let mut buffer = RollingReplayBuffer::from_world(cfg, &world).unwrap();
        let mut hashes = vec![world.compute_state_hash().unwrap()];

        for t in 1..=total_steps {
            match cmd_mask[(t - 1) as usize] {
                1 => {
                    let wp = lla_to_ecef(LlaCoord::from_degrees(24.05 + (t as f64) * 0.001, 121.05, 1_100.0).unwrap());
                    world.submit_input(KernelInputEnvelope {
                        target_tick: t,
                        client_seq: t,
                        source_entity_id: 1,
                        command: KernelCommand::MissionTask {
                            entity_ids: vec![uav],
                            org_ids: Vec::new(),
                            verb: TaskVerb::MoveWaypoints,
                            target_posture: PostureState::Combat,
                            waypoints_ecef: vec![wp],
                            zone_radius_m: 100.0,
                            target_speed_mps: 40.0,
                            roe_policy: None,
                            designated_track_or_entity_id: None,
                        },
                    }).unwrap();
                }
                2 => {
                    let wp = lla_to_ecef(LlaCoord::from_degrees(24.02, 122.05 + (t as f64) * 0.001, 0.0).unwrap());
                    world.submit_input(KernelInputEnvelope {
                        target_tick: t,
                        client_seq: t,
                        source_entity_id: 1,
                        command: KernelCommand::MissionTask {
                            entity_ids: vec![sat],
                            org_ids: Vec::new(),
                            verb: TaskVerb::MoveWaypoints,
                            target_posture: PostureState::Combat,
                            waypoints_ecef: vec![wp],
                            zone_radius_m: 120.0,
                            target_speed_mps: 15.0,
                            roe_policy: None,
                            designated_track_or_entity_id: None,
                        },
                    }).unwrap();
                }
                3 => {
                    let lvl = if t % 2 == 0 { EmconLevel::Bravo } else { EmconLevel::Delta };
                    world.submit_input(KernelInputEnvelope {
                        target_tick: t,
                        client_seq: t,
                        source_entity_id: 1,
                        command: KernelCommand::SetEmconLevel {
                            target_entity_id: uav,
                            emcon_level: lvl,
                        },
                    }).unwrap();
                }
                _ => {}
            }
            let rep = world.step_one_tick().unwrap();
            hashes.push(rep.state_hash);
            buffer.record_tick(&world, &rep).unwrap();
        }

        let earliest = buffer.earliest_tick();
        let latest = buffer.latest_tick();
        let span = latest - earliest;
        let seek_tick = earliest + ((span as f64) * seek_frac).round() as u64;

        let rec_world = buffer
            .reconstruct_world_at(seek_tick, catalog.clone(), Arc::clone(&env), 1.0, false)
            .unwrap();
        prop_assert_eq!(rec_world.compute_state_hash().unwrap(), hashes[seek_tick as usize]);

        let mut forked = buffer
            .fork_world_at(seek_tick, catalog, env, 1.0, false)
            .unwrap();
        if seek_tick < latest {
            for next_t in (seek_tick + 1)..=latest {
                for env_in in buffer.committed_inputs_at(next_t).unwrap() {
                    forked.submit_input(env_in.clone()).unwrap();
                }
                let r = forked.step_one_tick().unwrap();
                prop_assert_eq!(r.state_hash, hashes[next_t as usize]);
            }
        }
    }
}
