//! Step `1.4a.0` verification (`ROADMAP.md §1.4a.0`, `SCENARIO_AND_DIRECTOR_OPS.md §三`):
//! 1. All 6 Director intervention primitives (`spawn_entity`, `despawn_entity`,
//!    `set_entity_jamming`, `set_subsystem_damage`, `set_gnss_denial_zone`,
//!    `clear_gnss_denial_zone`) converge through `Stage 0 -> Stage 1` `KernelCommand` execution
//!    and are recorded in `TickReport.committed_inputs`.
//! 2. Replaying `TickReport.committed_inputs` (`K+1..=K+M`) onto a restored `WorldSnapshot(K)`
//!    reproduces 100% bit-identical `state_hash` and `FactEvent` streams at every single tick,
//!    and post-despawn `WorldSnapshot` export/restore preserves full referential integrity.
//! 3. Over live QUIC (`OurServer` + `OurClient`), `FactPayload::DirectorAudit` (`EventSourceKind::Director`)
//!    preserves `reason` for `PermissionMask::DIRECTING` sessions (`AC-029`) while leaking ZERO
//!    `director_audit` events or cross-faction `EntityId`s to non-Director faction operators (`AC-027`).

#![forbid(unsafe_code)]

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use prost::Message;
use tokio::time::timeout;

use our_schema::{CatalogManifest, CompiledScenario, FactionId, SubsystemMask};
use our_sim_kernel::{
    EventSourceKind, FactEvent, FactPayload, KernelCommand, KernelError, KernelInputEnvelope,
    SessionClock, SimWorld, SpawnParams, WorldSnapshot,
};
use our_spatial::{
    lla_to_ecef, BoundingSphereEcef, LlaCoord, MotionIntent, SpaceZoneId, TransformEcef,
    Wgs84FallbackEnv,
};

use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{OurClient, OurServer, RoomAuthConfig, ServerConfig, TokenGrant};

fn load_demo_scenario() -> CompiledScenario {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let path = repo_root.join("scenarios/joint_sandbox_demo.toml");
    CatalogManifest::load_scenario_from_toml_file(&path)
        .expect("joint_sandbox_demo.toml must validate")
}

fn hello(client_id: &str, token: &str) -> pb::ClientHello {
    pb::ClientHello {
        protocol_version: PROTOCOL_VERSION,
        client_id: client_id.to_owned(),
        auth_token: token.to_owned(),
        is_agent_client: false,
        agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
    }
}

#[test]
fn kernel_stage1_director_committed_inputs_replay_bit_identical_and_snapshot_clean() {
    let scenario = load_demo_scenario();
    let catalog = scenario.registry.clone();

    let mut world = SimWorld::new(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
    );
    for sp in &scenario.initial_entities {
        let tf = TransformEcef::try_new(sp.space_zone, sp.pos_ecef, glam::Quat::IDENTITY).unwrap();
        world
            .spawn_entity(SpawnParams {
                template_hash: sp.template_hash,
                faction_id: sp.faction_id,
                initial_transform: Some(tf),
                initial_vel_ecef: None,
                is_c2_anchor: sp.is_c2_anchor,
            })
            .unwrap();
    }
    let _ = world.drain_fact_events();

    // Pre-start lobby shortcut MUST fail fast whenever !is_paused or current_tick > 0.
    let err_unpaused = world
        .apply_prestart_director_command(
            1,
            900,
            KernelCommand::ClearGnssDenialZone {
                zone_id: 1,
                reason: "forbidden_unpaused".to_owned(),
            },
        )
        .unwrap_err();
    assert!(matches!(
        err_unpaused,
        KernelError::PrestartSetupForbidden {
            current_tick: 0,
            is_paused: false
        }
    ));

    // Advance to checkpoint tick K = 5 (allowing Stage 5 sensors to populate TrackTables).
    for _ in 1..=5 {
        world.step_one_tick().unwrap();
    }
    world.clock_mut().set_time_scale(true, 1.0).unwrap();
    let err_nonzero_tick = world
        .apply_prestart_director_command(
            2,
            900,
            KernelCommand::ClearGnssDenialZone {
                zone_id: 1,
                reason: "forbidden_after_tick0".to_owned(),
            },
        )
        .unwrap_err();
    assert!(matches!(
        err_nonzero_tick,
        KernelError::PrestartSetupForbidden {
            current_tick: 5,
            is_paused: true
        }
    ));
    world.clock_mut().set_time_scale(false, 1.0).unwrap();

    let checkpoint_bytes = world.export_snapshot().unwrap().to_bytes().unwrap();

    // Pick existing kinematic Faction-1 UAV template hash & entity from scenario spawns.
    let uav_spawn_template = scenario
        .initial_entities
        .iter()
        .find(|s| !s.is_c2_anchor && s.faction_id == FactionId::new(1))
        .expect("scenario must contain a non-anchor Faction 1 unit")
        .template_hash;
    let first_f1_uav = world
        .entity_ids()
        .find(|&eid| {
            let h = world.ecs_handle(eid).unwrap();
            world
                .ecs()
                .get::<&our_sim_kernel::IdentityComponent>(h)
                .is_ok_and(|id| id.template_hash == uav_spawn_template)
        })
        .expect("spawned Faction 1 UAV must exist");

    let spawn_pos = lla_to_ecef(LlaCoord::from_degrees(24.47, 120.96, 1600.0).unwrap());
    let spawn_tf =
        TransformEcef::try_new(SpaceZoneId::GLOBAL, spawn_pos, glam::Quat::IDENTITY).unwrap();
    let denial_area =
        BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, spawn_pos, 25_000.0).unwrap();

    // Schedule mixed Player + all 6 Director Stage-1 commands across ticks 6..=11.
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 6,
            client_seq: 10,
            source_entity_id: 9001,
            command: KernelCommand::DirectorSpawnEntity {
                params: SpawnParams {
                    template_hash: uav_spawn_template,
                    faction_id: FactionId::new(1),
                    initial_transform: Some(spawn_tf),
                    initial_vel_ecef: Some([20.0, 0.0, 0.0]),
                    is_c2_anchor: false,
                },
                reason: "inject_reinforcement_uav".to_owned(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 7,
            client_seq: 11,
            source_entity_id: 1001,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: first_f1_uav,
                intent: MotionIntent::try_new(0.6, 0.05, 0.0).unwrap(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 7,
            client_seq: 12,
            source_entity_id: 9001,
            command: KernelCommand::DirectorSetEntityJamming {
                target_entity_id: first_f1_uav,
                jamming_ratio: 0.92,
                reason: "ew_corridor_stress_test".to_owned(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 8,
            client_seq: 13,
            source_entity_id: 9001,
            command: KernelCommand::DirectorSetSubsystemDamage {
                target_entity_id: first_f1_uav,
                subsystem_flags: SubsystemMask::SENSOR.union(SubsystemMask::COMMS),
                reason: "simulate_antenna_shrapnel".to_owned(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 9,
            client_seq: 14,
            source_entity_id: 9001,
            command: KernelCommand::SetGnssDenialZone {
                zone_id: 77,
                area: denial_area,
                reason: "activate_regional_gnss_denial".to_owned(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 11,
            client_seq: 15,
            source_entity_id: 9001,
            command: KernelCommand::ClearGnssDenialZone {
                zone_id: 77,
                reason: "restore_gnss_constellation".to_owned(),
            },
        })
        .unwrap();

    let mut recorded_inputs: Vec<KernelInputEnvelope> = Vec::new();
    let mut primary_timeline: Vec<(u64, our_schema::ContentHash, Vec<FactEvent>)> = Vec::new();
    let mut spawned_id_opt = None;

    for expected_tick in 6..=11 {
        let rep = world.step_one_tick().unwrap();
        assert_eq!(rep.tick, expected_tick);
        if expected_tick == 6 {
            for ev in &rep.events {
                if let FactPayload::EntitySpawned { entity_id, .. } = ev.payload {
                    spawned_id_opt = Some(entity_id);
                }
            }
        }
        recorded_inputs.extend(rep.committed_inputs.iter().cloned());
        primary_timeline.push((rep.tick, rep.state_hash, rep.events));
    }

    let spawned_id = spawned_id_opt.expect("tick 6 must spawn reinforcement entity in Stage 1");

    // Tick 12..=15: despawn both the newly tracked/active entity and an original scenario UAV
    // so TrackTable cleanup (`entity_to_track_id` & `observing_sensors`) is exercised.
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 12,
            client_seq: 16,
            source_entity_id: 9001,
            command: KernelCommand::DirectorDespawnEntity {
                target_entity_id: spawned_id,
                reason: "withdraw_reinforcement_uav".to_owned(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 13,
            client_seq: 17,
            source_entity_id: 9001,
            command: KernelCommand::DirectorDespawnEntity {
                target_entity_id: first_f1_uav,
                reason: "remove_primary_sensor_node".to_owned(),
            },
        })
        .unwrap();

    for expected_tick in 12..=15 {
        let rep = world.step_one_tick().unwrap();
        assert_eq!(rep.tick, expected_tick);
        recorded_inputs.extend(rep.committed_inputs.iter().cloned());
        primary_timeline.push((rep.tick, rep.state_hash, rep.events));
    }

    // Verify post-despawn WorldSnapshot round-trip passes 100% of TrackTable / ECS validators.
    let post_despawn_bytes = world.export_snapshot().unwrap().to_bytes().unwrap();
    let post_despawn_snap = WorldSnapshot::from_bytes(&post_despawn_bytes).unwrap();
    let post_restored = SimWorld::restore_snapshot(
        &post_despawn_snap,
        catalog.clone(),
        Arc::new(Wgs84FallbackEnv),
        1.0,
        false,
    )
    .unwrap();
    assert_eq!(
        post_restored.compute_state_hash().unwrap(),
        world.compute_state_hash().unwrap()
    );

    // Deterministically replay ticks 6..=15 from WorldSnapshot(5) + committed_inputs ONLY!
    let snap_k = WorldSnapshot::from_bytes(&checkpoint_bytes).unwrap();
    let mut replay_world =
        SimWorld::restore_snapshot(&snap_k, catalog, Arc::new(Wgs84FallbackEnv), 1.0, false)
            .unwrap();
    for env in recorded_inputs {
        replay_world.submit_input(env).unwrap();
    }

    for (expected_tick, expected_hash, expected_events) in &primary_timeline {
        let rep = replay_world.step_one_tick().unwrap();
        assert_eq!(rep.tick, *expected_tick);
        assert_eq!(
            rep.state_hash, *expected_hash,
            "state_hash diverged during Stage 1 Director replay at tick {expected_tick}"
        );
        assert_eq!(
            rep.events, *expected_events,
            "FactEvent stream diverged during Stage 1 Director replay at tick {expected_tick}"
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn quic_online_director_interventions_stage1_audit_and_anti_leakage_ac027_ac029() {
    let scenario = load_demo_scenario();

    let mut tokens = BTreeMap::new();
    tokens.insert(
        "white_director".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::LOCAL_FULL,
        },
    );
    tokens.insert(
        "blue_operator".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::OPERATOR_DEFAULT,
        },
    );
    tokens.insert(
        "red_operator".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(2),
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

    let server = OurServer::start_scenario(cfg, scenario.clone())
        .await
        .expect("OurServer::start_scenario failed");
    let ready = server.ready_info().clone();

    let mut director = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("white-excon", "white_director"),
    )
    .await
    .unwrap();
    let mut blue_op = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("blue-f1", "blue_operator"),
    )
    .await
    .unwrap();
    let mut red_op = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("red-f2", "red_operator"),
    )
    .await
    .unwrap();

    for c in [&mut director, &mut blue_op, &mut red_op] {
        c.send_subscription(pb::SubscriptionUpdate {
            sync_tier: pb::SyncTier::Tactical as i32,
            focus_region: None,
            visible_layer_ids: Vec::new(),
            enable_coverage_merge: false,
            max_bandwidth_kbps: 0,
        })
        .await
        .unwrap();
    }

    // Obtain a valid Faction-1 template hash hex & pos from the loaded scenario (zero hardcoded IDs).
    let f1_uav_spawn = scenario
        .initial_entities
        .iter()
        .find(|s| !s.is_c2_anchor && s.faction_id == FactionId::new(1))
        .unwrap();
    let tpl_hex = f1_uav_spawn.template_hash.to_string();
    let p = lla_to_ecef(LlaCoord::from_degrees(24.48, 120.95, 1400.0).unwrap());

    // 1. Unknown JSON field on DirectorInterventionCmd must Fail-Fast with CommandRejected.
    director
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::DirectorCmd(
                pb::DirectorInterventionCmd {
                    reason: "bad_json_field_check".to_owned(),
                    intervention_kind: "set_entity_jamming".to_owned(),
                    params_json: serde_json::to_vec(&serde_json::json!({
                        "entity_id": 1,
                        "jamming_ratio": 0.5,
                        "typo_extra_field": true
                    }))
                    .unwrap(),
                },
            )),
        })
        .await
        .unwrap();

    // 2. Spawn new Faction-1 entity in Stage 1 with secret white-cell audit reason.
    let secret_spawn_reason = "EXCON_WHITE_SECRET_SPAWN_9941";
    director
        .send_command(pb::CommandEnvelope {
            client_seq: 2,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::DirectorCmd(
                pb::DirectorInterventionCmd {
                    reason: secret_spawn_reason.to_owned(),
                    intervention_kind: "spawn_entity".to_owned(),
                    params_json: serde_json::to_vec(&serde_json::json!({
                        "template_hash": tpl_hex,
                        "faction_id": 1,
                        "pos_ecef": [p.x(), p.y(), p.z()],
                        "is_c2_anchor": false
                    }))
                    .unwrap(),
                },
            )),
        })
        .await
        .unwrap();

    let mut spawned_eid = None;
    let mut saw_typo_reject = false;
    let mut director_audits: Vec<(String, String)> = Vec::new();
    let deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    while tokio::time::Instant::now() < deadline
        && (spawned_eid.is_none() || !saw_typo_reject || director_audits.is_empty())
    {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(200), director.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for pe in &batch.events {
                    let fe = fact_event_from_pb(pe).unwrap();
                    match fe.payload {
                        FactPayload::CommandRejected { client_seq: 1, .. } => {
                            saw_typo_reject = true;
                        }
                        FactPayload::EntitySpawned { entity_id, .. } if fe.tick >= 1 => {
                            spawned_eid = Some(entity_id);
                        }
                        FactPayload::DirectorAudit {
                            intervention_kind,
                            reason,
                            ..
                        } => {
                            assert_eq!(fe.source_kind, EventSourceKind::Director);
                            director_audits.push((intervention_kind, reason));
                        }
                        _ => {}
                    }
                }
            }
        }
    }
    assert!(saw_typo_reject, "deny_unknown_fields must reject typo field");
    let target_eid = spawned_eid.expect("Director Stage 1 spawn_entity must emit EntitySpawned");

    // 3. Execute remaining 5 Director primitives on target_eid & GNSS zone 88.
    let interventions = [
        (
            3u64,
            "set_entity_jamming",
            "EXCON_WHITE_SECRET_JAM_9942",
            serde_json::json!({ "entity_id": target_eid, "jamming_ratio": 0.85 }),
        ),
        (
            4u64,
            "set_subsystem_damage",
            "EXCON_WHITE_SECRET_DMG_9943",
            serde_json::json!({
                "entity_id": target_eid,
                "subsystem_bits": SubsystemMask::SENSOR.bits()
            }),
        ),
        (
            5u64,
            "set_gnss_denial_zone",
            "EXCON_WHITE_SECRET_GNSS_ON_9944",
            serde_json::json!({
                "zone_id": 88,
                "center_ecef": [p.x(), p.y(), p.z()],
                "radius_m": 15000.0
            }),
        ),
        (
            6u64,
            "clear_gnss_denial_zone",
            "EXCON_WHITE_SECRET_GNSS_OFF_9945",
            serde_json::json!({ "zone_id": 88 }),
        ),
        (
            7u64,
            "despawn_entity",
            "EXCON_WHITE_SECRET_DESPAWN_9946",
            serde_json::json!({ "entity_id": target_eid }),
        ),
    ];

    for (seq, kind, reason, body) in &interventions {
        director
            .send_command(pb::CommandEnvelope {
                client_seq: *seq,
                target_tick: 0,
                payload: Some(pb::command_envelope::Payload::DirectorCmd(
                    pb::DirectorInterventionCmd {
                        reason: (*reason).to_owned(),
                        intervention_kind: (*kind).to_owned(),
                        params_json: serde_json::to_vec(body).unwrap(),
                    },
                )),
            })
            .await
            .unwrap();
    }

    let audit_deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    while tokio::time::Instant::now() < audit_deadline && director_audits.len() < 6 {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(200), director.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for pe in &batch.events {
                    let fe = fact_event_from_pb(pe).unwrap();
                    if let FactPayload::DirectorAudit {
                        intervention_kind,
                        reason,
                        ..
                    } = fe.payload
                    {
                        assert_eq!(fe.source_kind, EventSourceKind::Director);
                        director_audits.push((intervention_kind, reason));
                    }
                }
            }
        }
    }

    let expected_audits = [
        ("spawn_entity", secret_spawn_reason),
        ("set_entity_jamming", "EXCON_WHITE_SECRET_JAM_9942"),
        ("set_subsystem_damage", "EXCON_WHITE_SECRET_DMG_9943"),
        ("set_gnss_denial_zone", "EXCON_WHITE_SECRET_GNSS_ON_9944"),
        ("clear_gnss_denial_zone", "EXCON_WHITE_SECRET_GNSS_OFF_9945"),
        ("despawn_entity", "EXCON_WHITE_SECRET_DESPAWN_9946"),
    ];
    for (ek, er) in expected_audits {
        assert!(
            director_audits
                .iter()
                .any(|(k, r)| k == ek && r == er),
            "Director missing audit ({ek}, {er}); got {director_audits:?}"
        );
    }

    // Drain Blue (Faction 1) and Red (Faction 2) operator streams and verify AC-027 anti-leakage!
    let mut blue_saw_despawn = false;
    let mut red_saw_gnss_zone = false;
    let drain_until = tokio::time::Instant::now() + Duration::from_millis(600);
    while tokio::time::Instant::now() < drain_until {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(40), blue_op.recv_server_envelope()).await
        {
            let raw_bytes = env.encode_to_vec();
            assert!(
                !String::from_utf8_lossy(&raw_bytes).contains("EXCON_WHITE_SECRET"),
                "Blue non-Director operator stream leaked white-cell DirectorAudit reason!"
            );
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for pe in &batch.events {
                    assert_ne!(
                        pe.event_type, "director_audit",
                        "non-Director must never receive director_audit"
                    );
                    if pe.event_type == "entity_despawned" {
                        blue_saw_despawn = true;
                    }
                }
            }
        }
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(40), red_op.recv_server_envelope()).await
        {
            let raw_bytes = env.encode_to_vec();
            assert!(
                !String::from_utf8_lossy(&raw_bytes).contains("EXCON_WHITE_SECRET"),
                "Red enemy operator stream leaked white-cell DirectorAudit reason!"
            );
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for pe in &batch.events {
                    assert_ne!(pe.event_type, "director_audit");
                    if pe.event_type == "gnss_denial_zone_updated" {
                        red_saw_gnss_zone = true;
                    }
                    let fe = fact_event_from_pb(pe).unwrap();
                    match fe.payload {
                        FactPayload::EntitySpawned { faction_id, .. }
                        | FactPayload::EntityDespawned { faction_id, .. } => {
                            assert_eq!(
                                faction_id,
                                FactionId::new(2),
                                "Red Faction 2 received Faction 1 spawn/despawn event!"
                            );
                        }
                        FactPayload::EntityDamaged {
                            target_entity_id, ..
                        } => {
                            assert_ne!(
                                target_entity_id, target_eid,
                                "Red Faction 2 received Faction 1 subsystem fault event!"
                            );
                        }
                        _ => {}
                    }
                }
            }
        }
    }

    assert!(
        blue_saw_despawn,
        "Blue Faction 1 operator must receive own-faction entity_despawned"
    );
    assert!(
        red_saw_gnss_zone,
        "Red Faction 2 operator must receive operational gnss_denial_zone_updated"
    );

    server.shutdown().await;
}
