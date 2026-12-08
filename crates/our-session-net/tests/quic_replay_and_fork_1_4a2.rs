use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::time::Duration;

use our_schema::{CatalogManifest, FactionId};
use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{OurClient, OurServer, RoomAuthConfig, ServerConfig, TokenGrant};
use our_sim_kernel::FactPayload;
use our_spatial::{lla_to_ecef, LlaCoord};
use tokio::time::timeout;

fn make_hello(cid: &str, tok: &str) -> pb::ClientHello {
    pb::ClientHello {
        protocol_version: PROTOCOL_VERSION,
        client_id: cid.to_owned(),
        auth_token: tok.to_owned(),
        is_agent_client: false,
        agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn quic_16x_replay_time_scrubbing_anti_leakage_and_online_fork() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let mut scenario =
        CatalogManifest::load_scenario_from_toml_file(&repo_root.join("scenarios/joint_sandbox_demo.toml"))
            .unwrap();
    scenario.initial_entities.clear();

    let mut tokens = BTreeMap::new();
    tokens.insert(
        "white_dir".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::LOCAL_FULL,
        },
    );
    tokens.insert(
        "blue_analyst".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::try_from_bits(
                PermissionMask::OBSERVATION.bits()
                    | PermissionMask::CONTROL.bits()
                    | PermissionMask::ANALYSIS.bits(),
            )
            .unwrap(),
        },
    );
    tokens.insert(
        "blue_tactical".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::try_from_bits(
                PermissionMask::OBSERVATION.bits()
                    | PermissionMask::INTERACTION.bits()
                    | PermissionMask::CONTROL.bits(),
            )
            .unwrap(),
        },
    );

    let mut cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    cfg.simulation.fixed_dt_ms = 25;
    cfg.simulation.default_pause_on_start = false;
    cfg.replay.enable_rolling_buffer = true;
    cfg.replay.snapshot_interval_ticks = 10;
    cfg.replay.rolling_window_minutes = 5;
    cfg.auth = RoomAuthConfig {
        local_open_host: false,
        allow_anonymous_observer: false,
        tokens,
    };

    let server = OurServer::start_scenario(cfg, scenario).await.unwrap();
    let ready = server.ready_info().clone();

    let mut director = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        make_hello("white", "white_dir"),
    )
    .await
    .unwrap();
    let mut blue_analyst = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        make_hello("analyst", "blue_analyst"),
    )
    .await
    .unwrap();
    let mut blue_tactical = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        make_hello("tactical", "blue_tactical"),
    )
    .await
    .unwrap();

    for c in [&mut director, &mut blue_analyst, &mut blue_tactical] {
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

    // 1. Unauthorized `blue_tactical` (lacks `ANALYSIS`) MUST be rejected on ReplaySeek & ForkSession!
    blue_tactical
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ReplaySeek(
                pb::ReplaySeekReq {
                    enter_replay: true,
                    target_tick: 0,
                    replay_speed: 1.0,
                },
            )),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert!(
        server.telemetry().snapshot().rejected_unauthorized_cmds >= 1,
        "operator lacking ANALYSIS permission must be rejected on ReplaySeekReq"
    );

    // 2. Spawn Blue UAV #1 (C2 anchor, moving North) AND Red stealth UAV #2 far away (invisible to Blue).
    let blue_start = lla_to_ecef(LlaCoord::from_degrees(24.00, 121.00, 1_200.0).unwrap());
    let blue_north_wp = lla_to_ecef(LlaCoord::from_degrees(24.50, 121.00, 1_200.0).unwrap());
    let red_far_pos = lla_to_ecef(LlaCoord::from_degrees(27.00, 124.00, 1_200.0).unwrap());

    for (seq, faction, pos, anchor) in [
        (1u64, 1u32, blue_start, true),
        (2u64, 2u32, red_far_pos, true),
    ] {
        director
            .send_command(pb::CommandEnvelope {
                client_seq: seq,
                target_tick: 0,
                payload: Some(pb::command_envelope::Payload::DirectorCmd(
                    pb::DirectorInterventionCmd {
                        reason: "1.4a.2_setup".to_owned(),
                        intervention_kind: "spawn_entity".to_owned(),
                        params_json: serde_json::to_vec(&serde_json::json!({
                            "logical_id": "our:air/recon_uav",
                            "version": 1,
                            "faction_id": faction,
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

    // Wait for Blue UAV #1 to appear, record its early tick & position, then command it North at 60 m/s!
    let mut early_tick = None;
    let mut early_pos = None;
    let wait_spawn = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < wait_spawn && early_tick.is_none() {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(80), blue_analyst.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::SnapshotBatch(b)) = env.payload {
                if let Some(u1) = b.entities.iter().find(|e| e.track_or_entity_id == 1) {
                    let p = u1.est_transform.as_ref().unwrap().pos_ecef.as_ref().unwrap();
                    early_tick = Some(b.server_tick);
                    early_pos = Some([p.x, p.y, p.z]);
                }
            }
        }
    }
    let t_early = early_tick.expect("blue_analyst must observe initial Blue UAV #1");
    let p_early = early_pos.unwrap();

    blue_tactical
        .send_command(pb::CommandEnvelope {
            client_seq: 2,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::MissionTask(
                pb::MissionTaskCmd {
                    entity_ids: vec![1],
                    org_ids: Vec::new(),
                    task_verb: pb::TaskVerb::MoveWaypoints as i32,
                    target_posture: pb::PostureState::PostureCombat as i32,
                    waypoints_ecef: vec![pb::Vec3F64 {
                        x: blue_north_wp.x(),
                        y: blue_north_wp.y(),
                        z: blue_north_wp.z(),
                    }],
                    zone_radius_m: 300.0,
                    target_speed_mps: 60.0,
                    roe_policy: 0,
                    target_track_or_entity_id: 0,
                },
            )),
        })
        .await
        .unwrap();

    // Let Blue UAV #1 fly North for ~600 ms (~24 ticks at 25ms/tick -> ~35+ meters displacement).
    tokio::time::sleep(Duration::from_millis(650)).await;
    let live_tick_before_seek = server.telemetry().snapshot().current_tick;
    assert!(live_tick_before_seek >= t_early + 15);

    // 3. Blue Analyst seeks back to `t_early` (`replay_speed = 0.0` paused scrub), then plays at `16x`!
    blue_analyst
        .send_command(pb::CommandEnvelope {
            client_seq: 10,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ReplaySeek(
                pb::ReplaySeekReq {
                    enter_replay: true,
                    target_tick: t_early,
                    replay_speed: 0.0,
                },
            )),
        })
        .await
        .unwrap();

    let mut got_paused_replay_ack = false;
    let mut got_early_replay_snap = false;
    let mut leaked_red_or_director = false;
    let seek_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < seek_deadline
        && !(got_paused_replay_ack && got_early_replay_snap)
    {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(80), blue_analyst.recv_server_envelope()).await
        {
            match env.payload {
                Some(pb::server_envelope::Payload::ReplayStatus(st)) => {
                    if st.accepted && st.in_replay_mode && st.replay_tick == t_early {
                        got_paused_replay_ack = true;
                    }
                }
                Some(pb::server_envelope::Payload::SnapshotBatch(b)) if b.is_replay_frame => {
                    if b.entities.iter().any(|e| e.track_or_entity_id == 2) {
                        leaked_red_or_director = true;
                    }
                    if b.server_tick == t_early {
                        if let Some(u1) = b.entities.iter().find(|e| e.track_or_entity_id == 1) {
                            let p = u1.est_transform.as_ref().unwrap().pos_ecef.as_ref().unwrap();
                            let err = ((p.x - p_early[0]).powi(2)
                                + (p.y - p_early[1]).powi(2)
                                + (p.z - p_early[2]).powi(2))
                            .sqrt();
                            assert!(
                                err < 1e-3,
                                "reconstructed ReplayTime position at t_early must match original within < 1mm (got {err})"
                            );
                            got_early_replay_snap = true;
                        }
                    }
                }
                Some(pb::server_envelope::Payload::FactEvents(fb)) if fb.is_replay_stream => {
                    for pe in &fb.events {
                        if let Ok(fe) = fact_event_from_pb(pe) {
                            if matches!(fe.payload, FactPayload::DirectorAudit { .. }) {
                                leaked_red_or_director = true;
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }
    assert!(got_paused_replay_ack, "must receive ReplayStatusAck for t_early");
    assert!(got_early_replay_snap, "must receive is_replay_frame=true SnapshotBatch at t_early");
    assert!(
        !leaked_red_or_director,
        "ReplayTime MUST enforce AC-027 anti-leakage (zero Red ground-truth or DirectorAudit leakage to non-Director analyst)"
    );

    // 4. Issuing a live MissionTask while in ReplayTime MUST be rejected by causal safety guard!
    let rej_before = server.telemetry().snapshot().rejected_unauthorized_cmds;
    blue_analyst
        .send_command(pb::CommandEnvelope {
            client_seq: 11,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::MissionTask(
                pb::MissionTaskCmd {
                    entity_ids: vec![1],
                    org_ids: Vec::new(),
                    task_verb: pb::TaskVerb::ReturnToBase as i32,
                    target_posture: pb::PostureState::PostureTransit as i32,
                    waypoints_ecef: Vec::new(),
                    zone_radius_m: 100.0,
                    target_speed_mps: 30.0,
                    roe_policy: 0,
                    target_track_or_entity_id: 0,
                },
            )),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;
    assert!(
        server.telemetry().snapshot().rejected_unauthorized_cmds > rej_before,
        "live tactical commands sent while viewing historical ReplayTime must be rejected"
    );

    // 5. Switch ReplayTime to 16x fast-forward while live room stays at 1x!
    blue_analyst
        .send_command(pb::CommandEnvelope {
            client_seq: 12,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ReplaySeek(
                pb::ReplaySeekReq {
                    enter_replay: true,
                    target_tick: t_early,
                    replay_speed: 16.0,
                },
            )),
        })
        .await
        .unwrap();

    let mut max_replay_tick_seen = t_early;
    let ff_deadline = tokio::time::Instant::now() + Duration::from_millis(450);
    while tokio::time::Instant::now() < ff_deadline {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(60), blue_analyst.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::SnapshotBatch(b)) = env.payload {
                if b.is_replay_frame {
                    max_replay_tick_seen = max_replay_tick_seen.max(b.server_tick);
                }
            }
        }
    }
    assert!(
        max_replay_tick_seen >= t_early + 12,
        "16x ReplayTime must rapidly advance replay_tick (reached {max_replay_tick_seen} from {t_early})"
    );
    // Live host SimulationTime stayed 1.0x unpaused with low p99 tick duration (< 20 ms):
    let tel_after_16x = server.telemetry().snapshot();
    assert!((tel_after_16x.requested_speed - 1.0).abs() < 1e-4);
    assert!(!tel_after_16x.is_paused);
    assert!(
        tel_after_16x.sim_tick_duration_p99_ms < 20.0,
        "16x ReplayTime off-thread worker must not stall S_SIM (p99={:.3}ms)",
        tel_after_16x.sim_tick_duration_p99_ms
    );

    // 6. Online Fork (`AC-024`): spawn isolated Fork room at `t_early + 5`, connect a client to it,
    //    and verify exact starting tick, isolated pause state, and independent causal divergence!
    let fork_tick = t_early + 5;
    blue_analyst
        .send_command(pb::CommandEnvelope {
            client_seq: 13,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ForkSession(
                pb::ForkSessionReq {
                    checkpoint_tick: fork_tick,
                    new_session_name: "what-if-branch-1".to_owned(),
                },
            )),
        })
        .await
        .unwrap();

    let mut fork_ack_opt = None;
    let fork_deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    while tokio::time::Instant::now() < fork_deadline && fork_ack_opt.is_none() {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(80), blue_analyst.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::ForkAck(ack)) = env.payload {
                fork_ack_opt = Some(ack);
            }
        }
    }
    let fork_ack = fork_ack_opt.expect("must receive ForkSessionAck");
    assert!(fork_ack.accepted, "ForkSessionAck rejected: {}", fork_ack.reject_reason);
    assert_eq!(fork_ack.forked_tick, fork_tick);
    assert_eq!(fork_ack.state_hash.len(), 32);

    let fork_addr: SocketAddr = fork_ack.quic_addr.parse().unwrap();
    assert_ne!(fork_addr, ready.quic_addr);

    let mut forked_client = OurClient::connect_pinned(
        fork_addr,
        "localhost",
        &fork_ack.cert_sha256,
        make_hello("fork_director", "white_dir"),
    )
    .await
    .unwrap();
    assert_eq!(forked_client.welcome().current_tick, fork_tick);
    assert!(forked_client.welcome().is_paused);

    // Unpause forked room at 4x while parent room stays at 1x -> completely isolated clocks!
    forked_client
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::SetTimeScale(
                pb::SetTimeScaleCmd {
                    pause: false,
                    requested_speed: 4.0,
                },
            )),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(120)).await;
    assert!(
        (server.telemetry().snapshot().requested_speed - 1.0).abs() < 1e-4,
        "changing speed inside forked room MUST NOT affect parent room"
    );

    // 7. Catch-up Live (`enter_replay = false`): blue_analyst returns cleanly to live stream!
    blue_analyst
        .send_command(pb::CommandEnvelope {
            client_seq: 14,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ReplaySeek(
                pb::ReplaySeekReq {
                    enter_replay: false,
                    target_tick: 0,
                    replay_speed: 1.0,
                },
            )),
        })
        .await
        .unwrap();

    let mut caught_up_live = false;
    let catchup_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < catchup_deadline && !caught_up_live {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(80), blue_analyst.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::SnapshotBatch(b)) = env.payload {
                if !b.is_replay_frame && b.server_tick > live_tick_before_seek {
                    caught_up_live = true;
                }
            }
        }
    }
    assert!(caught_up_live, "Catch-up must immediately resume live is_replay_frame=false stream");

    server.shutdown().await;
}
