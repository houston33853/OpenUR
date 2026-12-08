//! Step `1.4a.0b` verification (`INFO_WAR_AND_COMMS.md §3.1`, `ROADMAP.md §1.4a.0b`):
//! 1. Physical C2 downlink latency (`one_way_delay_ticks`) & `EMCON` guard wake-up vs tactical
//!    downlink gating (`Alpha` blocks `MissionTask`, allows `SetEmconLevel`; mountain/jamming blocks both).
//! 2. Mid-flight downlink interruption drops due `in_flight_c2_commands` with `CommandDeliveryFailed`
//!    and preserves 100% bit-identical determinism across `WorldSnapshot` (`SNAPSHOT_FORMAT_VERSION = 2`).
//! 3. Live QUIC anti-omniscience for non-Director operators: disconnected own-faction units freeze at
//!    their last C2-reported position/health with `Estimated` + expanding `ImpactZone` error ellipse
//!    and zero leaked `EntityDamaged` events, while `DIRECTING` sees ground truth and reconnection
//!    resynchronizes telemetry cleanly.

#![forbid(unsafe_code)]

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use glam::Quat;
use tokio::time::timeout;

use our_schema::{
    BattleDimension, BehaviorSpec, CatalogManifest, CatalogRegistry, CommsBearerKind,
    CommsBearerSpec, CommsSpec, ComponentBundle, ComponentBundleParts, EchelonLevel, EmconLevel,
    EntityTemplate, FactionId, Identifier, IdentitySpec, IntegritySpec, KinematicsSpec,
    PostureSpec, PostureState, PresentationSpec, ProtectedStatus, ProvenanceKind, ProvenanceMeta,
    RoEPolicy, SubsystemMask, SymbolTemplateSpec, TransformSpec,
};
use our_sim_kernel::{
    CommandRejectReason, CommsRuntimeComponent, FactPayload, KernelCommand, KernelInputEnvelope,
    LinkState, PostureComponent, SessionClock, SimWorld, SpawnParams, TaskOrderComponent, TaskVerb,
    WorldSnapshot,
};
use our_spatial::{
    lla_to_ecef, AnalyticalRidgeEnv, EnvProvider, KinematicEnvelope, LlaCoord, MobilityDomain,
    SpaceZoneId, TransformEcef, Wgs84FallbackEnv,
};

use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{OurClient, OurServer, RoomAuthConfig, ServerConfig, TokenGrant};

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

fn build_c2_friction_catalog() -> (CatalogRegistry, our_schema::ContentHash, our_schema::ContentHash) {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("scenarios/joint_sandbox_demo.toml");
    let mut catalog = CatalogManifest::load_registry_from_toml_file(&scenario_path).unwrap();

    let surface_env =
        KinematicEnvelope::try_new(0.0, 22.0, 4.0, 4.0, 0.0, 0.4, 0.0, 1.0).unwrap();
    let sat_usv = EntityTemplate::try_new(
        id("our:maritime/satcom_usv_14a0b"),
        1,
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "1.4a.0b Satcom USV", "GPL-3.0-only")
            .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 8.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Surface, surface_env)),
            integrity: Some(IntegritySpec::try_new(100.0, BTreeMap::new()).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.5, 0.5).unwrap()),
            comms: Some(
                CommsSpec::try_new(
                    vec![CommsBearerSpec::try_new(
                        id("satcom_ka"),
                        CommsBearerKind::Satcom,
                        38_000_000.0,
                        8_000_000,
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
                .unwrap(),
            ),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Surface,
                default_echelon: EchelonLevel::Individual,
                function_code: id("usv"),
            },
            [4.0, 4.0, 2.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let ridge_uav = EntityTemplate::try_new(
        id("our:air/rf_only_uav_14a0b"),
        1,
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "1.4a.0b RF UAV", "GPL-3.0-only")
            .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 4.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(
                MobilityDomain::Air,
                KinematicEnvelope::try_new(15.0, 60.0, 6.0, 6.0, 6.0, 0.6, 0.5, 1.5).unwrap(),
            )),
            integrity: Some(IntegritySpec::try_new(80.0, BTreeMap::new()).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.4, 0.6).unwrap()),
            comms: Some(
                CommsSpec::try_new(
                    vec![CommsBearerSpec::try_new(
                        id("uhf_los"),
                        CommsBearerKind::RadioRf,
                        80_000.0,
                        5_000_000,
                        true,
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

    let sat_h = catalog.register_template(sat_usv).unwrap();
    let rf_h = catalog.register_template(ridge_uav).unwrap();
    (catalog, sat_h, rf_h)
}

#[test]
fn kernel_c2_downlink_delay_loss_and_snapshot_replay() {
    let (catalog, sat_h, rf_h) = build_c2_friction_catalog();
    // 3,000 m E-W ridge at lat 24.0 deg; ocean basin east of 121.8 E.
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(24.0, 121.0, 3_000.0, 10_000.0, -300.0).unwrap(),
    );

    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        Arc::clone(&env),
    );

    // GCS south of ridge (`is_c2_anchor = true`)
    let _gcs = world
        .spawn_entity(SpawnParams {
            template_hash: rf_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(23.75, 121.0, 20.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();

    // Isolated valley RF UAV north of 3,000 m ridge (`LinkState::Lost`, `downlink_rx_available = false`)
    let valley_rf_uav = world
        .spawn_entity(SpawnParams {
            template_hash: rf_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(24.25, 121.0, 200.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Satcom USV at ocean surface (`250 ms` GEO RTT -> `125 ms` one-way -> `3` ticks delay at `50 ms/tick`)
    let sat_usv = world
        .spawn_entity(SpawnParams {
            template_hash: sat_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(24.0, 122.1, 0.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Tick 1 establishes physical Stage 2 comms links.
    world.step_one_tick().unwrap();
    {
        let c_rf = world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(valley_rf_uav).unwrap())
            .unwrap();
        assert_eq!(c_rf.link_state, LinkState::Lost);
        assert!(!c_rf.downlink_rx_available);

        let c_sat = world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(sat_usv).unwrap())
            .unwrap();
        assert_eq!(c_sat.link_state, LinkState::Connected);
        assert_eq!(c_sat.rtt_ms, 250);
        assert_eq!(c_sat.downlink_one_way_ms, 125);
        assert!(c_sat.downlink_rx_available);
    }

    // Tick 2: Mountain-occluded `valley_rf_uav` MUST reject BOTH MissionTask and SetEmconLevel!
    let wp = lla_to_ecef(LlaCoord::from_degrees(24.1, 122.2, 0.0).unwrap());
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 10,
            source_entity_id: 1,
            command: KernelCommand::MissionTask {
                entity_ids: vec![valley_rf_uav],
                org_ids: vec![],
                verb: TaskVerb::MoveWaypoints,
                target_posture: PostureState::Transit,
                waypoints_ecef: vec![wp],
                zone_radius_m: 100.0,
                target_speed_mps: 25.0,
                roe_policy: None,
                designated_track_or_entity_id: None,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 11,
            source_entity_id: 1,
            command: KernelCommand::SetEmconLevel {
                target_entity_id: valley_rf_uav,
                emcon_level: EmconLevel::Alpha,
            },
        })
        .unwrap();
    // Also dispatch MissionTask to `sat_usv` (should queue for tick 2 + 3 = 5!):
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 12,
            source_entity_id: 1,
            command: KernelCommand::MissionTask {
                entity_ids: vec![sat_usv],
                org_ids: vec![],
                verb: TaskVerb::MoveWaypoints,
                target_posture: PostureState::Transit,
                waypoints_ecef: vec![wp],
                zone_radius_m: 100.0,
                target_speed_mps: 18.0,
                roe_policy: None,
                designated_track_or_entity_id: None,
            },
        })
        .unwrap();

    let r2 = world.step_one_tick().unwrap();
    assert_eq!(r2.rejected_commands.len(), 2);
    assert_eq!(r2.rejected_commands[0].reason, CommandRejectReason::CommsLinkLost);
    assert_eq!(r2.rejected_commands[1].reason, CommandRejectReason::CommsLinkLost);
    assert!(r2.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::CommandDispatched {
            target_entity_id,
            arrival_tick: 5,
            one_way_latency_ms: 125,
            ..
        } if target_entity_id == sat_usv
    )));
    assert_eq!(world.in_flight_c2_commands().len(), 1);
    assert!(
        world
            .ecs()
            .get::<&TaskOrderComponent>(world.ecs_handle(sat_usv).unwrap())
            .is_err(),
        "Satcom order must NOT take effect at tick 2 before 125 ms propagation finishes"
    );

    // Ticks 3 & 4: still in flight!
    world.step_one_tick().unwrap();
    assert!(world
        .ecs()
        .get::<&TaskOrderComponent>(world.ecs_handle(sat_usv).unwrap())
        .is_err());
    world.step_one_tick().unwrap();
    assert!(world
        .ecs()
        .get::<&TaskOrderComponent>(world.ecs_handle(sat_usv).unwrap())
        .is_err());

    // Tick 5: arrives and executes!
    let r5 = world.step_one_tick().unwrap();
    assert!(world.in_flight_c2_commands().is_empty());
    assert!(r5.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::MissionOrderAssigned {
            entity_id,
            verb: TaskVerb::MoveWaypoints,
            ..
        } if entity_id == sat_usv
    )));
    assert_eq!(
        world
            .ecs()
            .get::<&PostureComponent>(world.ecs_handle(sat_usv).unwrap())
            .unwrap()
            .posture,
        PostureState::Transit
    );

    // Put Satcom USV into `EMCON_ALPHA` -> confirm `MissionTask` rejects, while `EmconGuard`
    // (`SetEmconLevel(Delta)`) succeeds over 3-tick guard-channel broadcast!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 6,
            client_seq: 20,
            source_entity_id: 1,
            command: KernelCommand::SetEmconLevel {
                target_entity_id: sat_usv,
                emcon_level: EmconLevel::Alpha,
            },
        })
        .unwrap();
    for _ in 6..=9 {
        world.step_one_tick().unwrap();
    }
    assert_eq!(
        world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(sat_usv).unwrap())
            .unwrap()
            .emcon_level,
        EmconLevel::Alpha
    );
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 10,
            client_seq: 21,
            source_entity_id: 1,
            command: KernelCommand::SetPosture {
                target_entity_id: sat_usv,
                posture: PostureState::Combat,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 10,
            client_seq: 22,
            source_entity_id: 1,
            command: KernelCommand::SetEmconLevel {
                target_entity_id: sat_usv,
                emcon_level: EmconLevel::Delta,
            },
        })
        .unwrap();
    let r10 = world.step_one_tick().unwrap();
    assert_eq!(r10.rejected_commands.len(), 1);
    assert_eq!(
        r10.rejected_commands[0].reason,
        CommandRejectReason::CommsLinkLost,
        "EMCON_ALPHA blocks SetPosture/MissionTask tactical downlink"
    );
    assert!(r10.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::CommandDispatched {
            target_entity_id,
            client_seq: 22,
            ..
        } if target_entity_id == sat_usv
    )));
    for _ in 11..=14 {
        world.step_one_tick().unwrap();
    }
    assert_eq!(
        world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(sat_usv).unwrap())
            .unwrap()
            .link_state,
        LinkState::Connected
    );

    // Mid-flight interruption + WorldSnapshot(v2) determinism verification:
    // At tick 15, dispatch SetPosture(Stealth) -> arrival_tick = 18.
    // Export WorldSnapshot at tick 16 mid-flight, inject jamming = 0.99 at tick 17 on BOTH
    // original and restored worlds, and assert BOTH drop the in-flight packet at tick 18 with identical
    // CommandDeliveryFailed and bit-identical state_hash!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 15,
            client_seq: 30,
            source_entity_id: 1,
            command: KernelCommand::SetPosture {
                target_entity_id: sat_usv,
                posture: PostureState::Stealth,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap(); // tick 15 (enqueued for 18)
    world.step_one_tick().unwrap(); // tick 16 (still in flight)
    assert_eq!(world.in_flight_c2_commands().len(), 1);

    let snap_bytes = world.export_snapshot().unwrap().to_bytes().unwrap();
    let snap = WorldSnapshot::from_bytes(&snap_bytes).unwrap();
    let mut restored =
        SimWorld::restore_snapshot(&snap, catalog, Arc::clone(&env), 1.0, false).unwrap();
    assert_eq!(
        world.compute_state_hash().unwrap(),
        restored.compute_state_hash().unwrap()
    );

    let jam_env = KernelInputEnvelope {
        target_tick: 17,
        client_seq: 31,
        source_entity_id: 9001,
        command: KernelCommand::DirectorSetEntityJamming {
            target_entity_id: sat_usv,
            jamming_ratio: 0.99,
            reason: "sever_satcom_mid_flight".to_owned(),
        },
    };
    world.submit_input(jam_env.clone()).unwrap();
    restored.submit_input(jam_env).unwrap();

    let r17_a = world.step_one_tick().unwrap();
    let r17_b = restored.step_one_tick().unwrap();
    assert_eq!(r17_a.state_hash, r17_b.state_hash);

    let r18_a = world.step_one_tick().unwrap();
    let r18_b = restored.step_one_tick().unwrap();
    assert_eq!(r18_a.state_hash, r18_b.state_hash);
    assert_eq!(r18_a.events, r18_b.events);
    assert!(r18_a.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::CommandDeliveryFailed {
            target_entity_id,
            client_seq: 30,
            reason: CommandRejectReason::CommsLinkLost,
            ..
        } if target_entity_id == sat_usv
    )));
    assert_ne!(
        world
            .ecs()
            .get::<&PostureComponent>(world.ecs_handle(sat_usv).unwrap())
            .unwrap()
            .posture,
        PostureState::Stealth
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn quic_friendly_uplink_freeze_blocks_truth_telemetry_and_recovers() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario =
        CatalogManifest::load_scenario_from_toml_file(&repo_root.join("scenarios/joint_sandbox_demo.toml"))
            .unwrap();

    let mut tokens = BTreeMap::new();
    tokens.insert(
        "white_dir".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::LOCAL_FULL,
        },
    );
    tokens.insert(
        "blue_op".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::OPERATOR_DEFAULT,
        },
    );

    let mut cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    cfg.simulation.fixed_dt_ms = 50;
    cfg.simulation.default_pause_on_start = false;
    cfg.auth = RoomAuthConfig {
        local_open_host: false,
        allow_anonymous_observer: false,
        tokens,
    };

    // Start empty scenario catalog (no hostile auto-destruction interference) and spawn explicit Faction-1 anchor + scout.
    let mut env_world_cfg = scenario.clone();
    env_world_cfg.initial_entities.clear();
    let server = OurServer::start_with_env(
        cfg,
        env_world_cfg.registry.clone(),
        Arc::new(Wgs84FallbackEnv),
    )
    .await
    .unwrap();
    let ready = server.ready_info().clone();

    let make_hello = |cid: &str, tok: &str| pb::ClientHello {
        protocol_version: PROTOCOL_VERSION,
        client_id: cid.to_owned(),
        auth_token: tok.to_owned(),
        is_agent_client: false,
        agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
    };

    let mut director = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        make_hello("white", "white_dir"),
    )
    .await
    .unwrap();
    let mut blue_op = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        make_hello("blue", "blue_op"),
    )
    .await
    .unwrap();

    for c in [&mut director, &mut blue_op] {
        c.send_subscription(pb::SubscriptionUpdate {
            sync_tier: pb::SyncTier::Tactical as i32,
            focus_region: None,
            visible_layer_ids: Vec::new(),
            enable_coverage_merge: true,
            max_bandwidth_kbps: 0,
        })
        .await
        .unwrap();
    }

    let anchor_pos = lla_to_ecef(LlaCoord::from_degrees(24.00, 121.00, 1_500.0).unwrap());
    let uav_pos = lla_to_ecef(LlaCoord::from_degrees(24.02, 121.02, 1_500.0).unwrap());
    let fly_wp = lla_to_ecef(LlaCoord::from_degrees(24.20, 121.02, 1_500.0).unwrap());

    for (seq, pos, anchor) in [(1u64, anchor_pos, true), (2u64, uav_pos, false)] {
        director
            .send_command(pb::CommandEnvelope {
                client_seq: seq,
                target_tick: 0,
                payload: Some(pb::command_envelope::Payload::DirectorCmd(
                    pb::DirectorInterventionCmd {
                        reason: "freeze_test_spawn".to_owned(),
                        intervention_kind: "spawn_entity".to_owned(),
                        params_json: serde_json::to_vec(&serde_json::json!({
                            "logical_id": "our:air/recon_uav",
                            "version": 1,
                            "faction_id": 1,
                            "pos_ecef": [pos.x(), pos.y(), pos.z()],
                            "is_c2_anchor": anchor
                        }))
                        .unwrap(),
                    },
                )),
            })
            .await
            .unwrap();
    }

    // Give UAV #2 a north flight waypoint via MissionTask and wait until blue_op observes Actual UAV #2.
    let deadline_a = tokio::time::Instant::now() + Duration::from_secs(4);
    let mut saw_uav2 = false;
    while tokio::time::Instant::now() < deadline_a && !saw_uav2 {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(120), blue_op.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::SnapshotBatch(b)) = env.payload {
                if b.entities.iter().any(|e| e.track_or_entity_id == 2) {
                    saw_uav2 = true;
                }
            }
        }
    }
    assert!(saw_uav2, "blue_op must initially observe connected UAV #2");

    blue_op
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::MissionTask(
                pb::MissionTaskCmd {
                    entity_ids: vec![2],
                    org_ids: Vec::new(),
                    task_verb: pb::TaskVerb::MoveWaypoints as i32,
                    target_posture: pb::PostureState::PostureCombat as i32,
                    waypoints_ecef: vec![pb::Vec3F64 {
                        x: fly_wp.x(),
                        y: fly_wp.y(),
                        z: fly_wp.z(),
                    }],
                    zone_radius_m: 500.0,
                    target_speed_mps: 60.0,
                    roe_policy: 0,
                    target_track_or_entity_id: 0,
                },
            )),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(250)).await;

    // White cell injects jamming = 1.0 AND subsystem SENSOR+COMMS damage onto disconnected UAV #2.
    director
        .send_command(pb::CommandEnvelope {
            client_seq: 3,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::DirectorCmd(
                pb::DirectorInterventionCmd {
                    reason: "freeze_cut_link".to_owned(),
                    intervention_kind: "set_entity_jamming".to_owned(),
                    params_json: serde_json::to_vec(&serde_json::json!({
                        "entity_id": 2,
                        "jamming_ratio": 1.0
                    }))
                    .unwrap(),
                },
            )),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(150)).await;
    director
        .send_command(pb::CommandEnvelope {
            client_seq: 4,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::DirectorCmd(
                pb::DirectorInterventionCmd {
                    reason: "unreported_damage".to_owned(),
                    intervention_kind: "set_subsystem_damage".to_owned(),
                    params_json: serde_json::to_vec(&serde_json::json!({
                        "entity_id": 2,
                        "subsystem_bits": SubsystemMask::SENSOR.bits()
                    }))
                    .unwrap(),
                },
            )),
        })
        .await
        .unwrap();

    // Let simulation run ~700 ms while UAV #2 is jammed and moving autonomously northward.
    tokio::time::sleep(Duration::from_millis(700)).await;

    let mut blue_uav2_frozen_samples: Vec<(u64, i32, [f64; 3], Option<f32>)> = Vec::new();
    let mut blue_saw_unreported_damage = false;
    let drain_blue_until = tokio::time::Instant::now() + Duration::from_millis(300);
    while tokio::time::Instant::now() < drain_blue_until {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(50), blue_op.recv_server_envelope()).await
        {
            match env.payload {
                Some(pb::server_envelope::Payload::SnapshotBatch(b)) => {
                    if let Some(u2) = b.entities.iter().find(|e| e.track_or_entity_id == 2) {
                        if u2.info_kind == (pb::InfoKind::Estimated as i32)
                            || u2.info_kind == (pb::InfoKind::Historical as i32)
                        {
                            let p = u2.est_transform.as_ref().unwrap().pos_ecef.as_ref().unwrap();
                            blue_uav2_frozen_samples.push((
                                u2.observed_tick,
                                u2.info_kind,
                                [p.x, p.y, p.z],
                                u2.pos_uncertainty.as_ref().map(|z| z.semi_major_m),
                            ));
                        }
                    }
                }
                Some(pb::server_envelope::Payload::FactEvents(batch)) => {
                    for pe in &batch.events {
                        if let Ok(fe) = fact_event_from_pb(pe) {
                            if let FactPayload::EntityDamaged {
                                target_entity_id: 2,
                                ..
                            } = fe.payload
                            {
                                blue_saw_unreported_damage = true;
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }

    assert!(
        !blue_saw_unreported_damage,
        "non-Director blue_op MUST NOT receive EntityDamaged from a jammed LinkState::Lost friendly unit!"
    );
    assert!(
        !blue_uav2_frozen_samples.is_empty(),
        "blue_op must observe Estimated/Historical frozen samples for disconnected UAV #2"
    );
    let frozen_first = &blue_uav2_frozen_samples[0];
    let frozen_last = blue_uav2_frozen_samples.last().unwrap();
    assert_eq!(
        frozen_first.0, frozen_last.0,
        "observed_tick on disconnected unit MUST stay frozen at last C2 report"
    );
    assert_eq!(
        frozen_first.2, frozen_last.2,
        "frozen coordinates on disconnected unit MUST NOT secretly update with live motion"
    );
    assert!(
        frozen_last.3.is_some_and(|r| r >= 50.0),
        "disconnected friendly unit must display expanding ImpactZone uncertainty (got {:?})",
        frozen_last.3
    );

    // Director (White Cell) sees live true moved position!
    let mut director_live_pos = None;
    let drain_dir_until = tokio::time::Instant::now() + Duration::from_millis(300);
    while tokio::time::Instant::now() < drain_dir_until {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(50), director.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::SnapshotBatch(b)) = env.payload {
                if let Some(u2) = b.entities.iter().find(|e| e.track_or_entity_id == 2) {
                    let p = u2.est_transform.as_ref().unwrap().pos_ecef.as_ref().unwrap();
                    director_live_pos = Some([p.x, p.y, p.z]);
                }
            }
        }
    }
    let dir_p = director_live_pos.expect("Director must see ground truth UAV #2");
    let dx = dir_p[0] - frozen_last.2[0];
    let dy = dir_p[1] - frozen_last.2[1];
    let dz = dir_p[2] - frozen_last.2[2];
    let true_moved_m = (dx * dx + dy * dy + dz * dz).sqrt();
    assert!(
        true_moved_m > 10.0,
        "UAV #2 kept flying while frozen to blue_op (true_moved_m={true_moved_m:.2})"
    );

    // Restore link -> blue_op immediately snaps back to InfoKind::Actual matching moved position!
    director
        .send_command(pb::CommandEnvelope {
            client_seq: 5,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::DirectorCmd(
                pb::DirectorInterventionCmd {
                    reason: "restore_link".to_owned(),
                    intervention_kind: "set_entity_jamming".to_owned(),
                    params_json: serde_json::to_vec(&serde_json::json!({
                        "entity_id": 2,
                        "jamming_ratio": 0.0
                    }))
                    .unwrap(),
                },
            )),
        })
        .await
        .unwrap();

    let rec_deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    let mut blue_recovered_actual = false;
    while tokio::time::Instant::now() < rec_deadline && !blue_recovered_actual {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(80), blue_op.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::SnapshotBatch(b)) = env.payload {
                if let Some(u2) = b.entities.iter().find(|e| e.track_or_entity_id == 2) {
                    if u2.info_kind == (pb::InfoKind::Actual as i32) {
                        let p = u2.est_transform.as_ref().unwrap().pos_ecef.as_ref().unwrap();
                        let moved = ((p.x - frozen_last.2[0]).powi(2)
                            + (p.y - frozen_last.2[1]).powi(2)
                            + (p.z - frozen_last.2[2]).powi(2))
                        .sqrt();
                        if moved > 10.0 && u2.pos_uncertainty.is_none() {
                            blue_recovered_actual = true;
                        }
                    }
                }
            }
        }
    }
    assert!(
        blue_recovered_actual,
        "reconnected UAV #2 must clear error ellipse and synchronize moved position to blue_op"
    );

    server.shutdown().await;
}
