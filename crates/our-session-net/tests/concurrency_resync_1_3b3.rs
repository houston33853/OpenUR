//! Step `1.3b.3` verification (`ControlSlot` concurrency mutex, preemption/restore,
//! heartbeat/timeout & disconnect cleanup, and QUIC stream `Snapshot Resync` backpressure):
//! 1. Simultaneous multi-seat `AcquireLease` arbitration + `HumanRemote` preempting & restoring `SimulatedOperatorAI`.
//! 2. `LeaseHeartbeat` extension vs automatic `LeaseTimeout` fallback + immediate disconnect release.
//! 3. Slow QUIC stream consumer triggers `Snapshot Resync` (`stream_resync_count > 0`) without stalling healthy peers.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use tokio::time::timeout;

use our_schema::{CatalogManifest, CatalogRegistry, FactionId};
use our_sim_kernel::{ActiveControlMode, ControlFallbackReason, FactPayload};
use our_spatial::{lla_to_ecef, EcefPos, LlaCoord};

use our_session_net::tls::build_pinned_client_config;
use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{
    OurClient, OurServer, RoomAuthConfig, ServerConfig, TokenGrant,
};

fn load_starter_catalog() -> CatalogRegistry {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    CatalogManifest::load_registry_from_toml_file(&scenario_path).unwrap()
}

fn spawn_uav_cmd(seq: u64, pos: EcefPos) -> pb::CommandEnvelope {
    let params = serde_json::to_vec(&serde_json::json!({
        "logical_id": "our:air/recon_uav",
        "version": 1,
        "faction_id": 1,
        "pos_ecef": [pos.x(), pos.y(), pos.z()],
        "is_c2_anchor": true
    }))
    .unwrap();
    pb::CommandEnvelope {
        client_seq: seq,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::DirectorCmd(
            pb::DirectorInterventionCmd {
                reason: "1.3b.3 test spawn".to_owned(),
                intervention_kind: "spawn_entity".to_owned(),
                params_json: params,
            },
        )),
    }
}

fn test_server_config(lease_timeout_ticks: u64, stream_outbox_capacity: usize) -> ServerConfig {
    let mut tokens = BTreeMap::new();
    tokens.insert(
        "director_tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::LOCAL_FULL,
        },
    );
    for id in ["op_a", "op_b", "op_ai"] {
        tokens.insert(
            id.to_owned(),
            TokenGrant {
                faction_id: FactionId::new(1),
                permissions: PermissionMask::OPERATOR_DEFAULT,
            },
        );
    }

    let mut cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    cfg.simulation.fixed_dt_ms = 25;
    cfg.simulation.lease_timeout_ticks = lease_timeout_ticks;
    cfg.network.stream_outbox_capacity = stream_outbox_capacity;
    cfg.auth = RoomAuthConfig {
        local_open_host: false,
        allow_anonymous_observer: false,
        tokens,
    };
    cfg
}

fn human_hello(client_id: &str, token: &str) -> pb::ClientHello {
    pb::ClientHello {
        protocol_version: PROTOCOL_VERSION,
        client_id: client_id.to_owned(),
        auth_token: token.to_owned(),
        is_agent_client: false,
        agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
    }
}

fn ai_hello(client_id: &str, token: &str) -> pb::ClientHello {
    pb::ClientHello {
        protocol_version: PROTOCOL_VERSION,
        client_id: client_id.to_owned(),
        auth_token: token.to_owned(),
        is_agent_client: true,
        agent_role: pb::ActiveControlMode::ControlModeSimulatedOperatorAi as i32,
    }
}

async fn recv_next_lease_ack(client: &mut OurClient) -> pb::ControlLeaseAck {
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(250), client.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::LeaseAck(ack)) = env.payload {
                return ack;
            }
        }
    }
    panic!("never received ControlLeaseAck before deadline");
}

async fn wait_spawned_eid(director: &mut OurClient) -> u64 {
    for _ in 0..30 {
        let env = timeout(Duration::from_secs(3), director.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
            for ev in &batch.events {
                if let Ok(parsed) = fact_event_from_pb(ev) {
                    if let FactPayload::EntitySpawned { entity_id, .. } = parsed.payload {
                        return entity_id;
                    }
                }
            }
        }
    }
    panic!("never saw EntitySpawned");
}

#[tokio::test]
async fn same_tick_control_slot_contention_and_human_preempts_ai() {
    let server = OurServer::start(test_server_config(80, 256), load_starter_catalog())
        .await
        .unwrap();
    let ready = server.ready_info().clone();

    let mut director = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        human_hello("director", "director_tok"),
    )
    .await
    .unwrap();
    let mut op_a = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        human_hello("op_a", "op_a"),
    )
    .await
    .unwrap();
    let mut op_b = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        human_hello("op_b", "op_b"),
    )
    .await
    .unwrap();
    let mut op_ai = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        ai_hello("op_ai", "op_ai"),
    )
    .await
    .unwrap();

    let pos = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 1500.0).unwrap());
    director.send_command(spawn_uav_cmd(1, pos)).await.unwrap();
    let eid = wait_spawned_eid(&mut director).await;

    // 1. Concurrent HumanRemote AcquireLease requests -> strictly 1 granted, 1 SlotAlreadyLocked.
    let acquire_req = |seq| pb::CommandEnvelope {
        client_seq: seq,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::AcquireLease(
            pb::AcquireLeaseReq {
                entity_id: eid,
                slot_id: "flight_primary".to_owned(),
            },
        )),
    };
    let (r_a, r_b) = tokio::join!(op_a.send_command(acquire_req(1)), op_b.send_command(acquire_req(1)));
    r_a.unwrap();
    r_b.unwrap();

    let (ack_a, ack_b) = tokio::join!(recv_next_lease_ack(&mut op_a), recv_next_lease_ack(&mut op_b));
    assert_ne!(
        ack_a.granted, ack_b.granted,
        "concurrent HumanRemote competition must yield exactly 1 winner and 1 loser"
    );
    let (winner, winner_token, loser) = if ack_a.granted {
        (&mut op_a, ack_a.lease_token, &mut op_b)
    } else {
        (&mut op_b, ack_b.lease_token, &mut op_a)
    };

    // Release winner's lease so op_ai (SimulatedOperatorAI) can take control cleanly.
    winner
        .send_command(pb::CommandEnvelope {
            client_seq: 2,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ReleaseLease(
                pb::ReleaseLeaseReq {
                    entity_id: eid,
                    slot_id: "flight_primary".to_owned(),
                    lease_token: winner_token,
                },
            )),
        })
        .await
        .unwrap();

    // Wait briefly until release processed before op_ai acquires.
    tokio::time::sleep(Duration::from_millis(80)).await;
    op_ai.send_command(acquire_req(1)).await.unwrap();
    let ai_ack = recv_next_lease_ack(&mut op_ai).await;
    assert!(ai_ack.granted, "op_ai should acquire released slot");
    assert_eq!(
        ai_ack.active_mode,
        pb::ActiveControlMode::ControlModeSimulatedOperatorAi as i32
    );

    // 2. HumanRemote (`loser`) preempts SimulatedOperatorAI mid-flight.
    loser.send_command(acquire_req(2)).await.unwrap();
    let human_ack = recv_next_lease_ack(loser).await;
    assert!(human_ack.granted, "HumanRemote must preempt SimulatedOperatorAI");
    assert_eq!(
        human_ack.active_mode,
        pb::ActiveControlMode::ControlModeHumanRemote as i32
    );

    // Confirm op_ai's preempted token cannot inject ControlInput.
    op_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 2,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ControlInput(
                pb::ControlInput {
                    entity_id: eid,
                    slot_id: "flight_primary".to_owned(),
                    lease_token: ai_ack.lease_token,
                    desired_throttle: 0.7,
                    desired_yaw_rate: 0.0,
                    desired_pitch_or_climb: 0.0,
                    gimbal_yaw: 0.0,
                    gimbal_pitch: 0.0,
                    trigger_effector_mask: 0,
                    requested_posture: pb::PostureState::PostureUnspecified as i32,
                },
            )),
        })
        .await
        .unwrap();
    let mut saw_ai_rejected = false;
    for _ in 0..20 {
        let env = timeout(Duration::from_secs(2), op_ai.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
            if batch.events.iter().any(|e| e.event_type == "command_rejected") {
                saw_ai_rejected = true;
                break;
            }
        }
    }
    assert!(saw_ai_rejected, "preempted AI token must be rejected");

    // 3. Human releases lease -> standby SimulatedOperatorAI automatically restored with new token.
    loser
        .send_command(pb::CommandEnvelope {
            client_seq: 3,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ReleaseLease(
                pb::ReleaseLeaseReq {
                    entity_id: eid,
                    slot_id: "flight_primary".to_owned(),
                    lease_token: human_ack.lease_token,
                },
            )),
        })
        .await
        .unwrap();

    let mut saw_restored_ai = false;
    for _ in 0..30 {
        let env = timeout(Duration::from_secs(2), director.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
            for ev in &batch.events {
                if let Ok(parsed) = fact_event_from_pb(ev) {
                    if let FactPayload::ControlLeaseReleased {
                        new_mode,
                        restored_lease_token,
                        ..
                    } = parsed.payload
                    {
                        if new_mode == ActiveControlMode::SimulatedOperatorAI
                            && restored_lease_token.is_some()
                        {
                            saw_restored_ai = true;
                        }
                    }
                }
            }
        }
        if saw_restored_ai {
            break;
        }
    }
    assert!(saw_restored_ai, "releasing human lease must restore standby SimulatedOperatorAI");

    drop(op_ai);
    drop(op_b);
    drop(op_a);
    drop(director);
    server.shutdown().await;
}

#[tokio::test]
async fn lease_heartbeat_extends_and_timeout_or_disconnect_releases() {
    let server = OurServer::start(test_server_config(6, 256), load_starter_catalog())
        .await
        .unwrap();
    let ready = server.ready_info().clone();

    let mut director = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        human_hello("director", "director_tok"),
    )
    .await
    .unwrap();
    let mut op_a = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        human_hello("op_a", "op_a"),
    )
    .await
    .unwrap();
    let mut op_b = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        human_hello("op_b", "op_b"),
    )
    .await
    .unwrap();

    let pos = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 1500.0).unwrap());
    director.send_command(spawn_uav_cmd(1, pos)).await.unwrap();
    let eid = wait_spawned_eid(&mut director).await;

    op_a.send_command(pb::CommandEnvelope {
        client_seq: 1,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::AcquireLease(
            pb::AcquireLeaseReq {
                entity_id: eid,
                slot_id: "flight_primary".to_owned(),
            },
        )),
    })
    .await
    .unwrap();
    let ack_a = recv_next_lease_ack(&mut op_a).await;
    assert!(ack_a.granted);

    // Keep lease alive across >10 ticks (~300ms > 6*25ms=150ms timeout) via LeaseHeartbeat.
    for seq in 2..=6u64 {
        tokio::time::sleep(Duration::from_millis(65)).await;
        op_a.send_command(pb::CommandEnvelope {
            client_seq: seq,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::LeaseHeartbeat(
                pb::LeaseHeartbeatReq {
                    entity_id: eid,
                    slot_id: "flight_primary".to_owned(),
                    lease_token: ack_a.lease_token,
                },
            )),
        })
        .await
        .unwrap();
    }
    assert!(
        server.telemetry().snapshot().active_control_leases >= 1,
        "periodic LeaseHeartbeat must preserve lease past timeout window"
    );

    // Stop heartbeating and confirm Stage 3 automatic LeaseTimeout fallback.
    let mut saw_timeout_fallback = false;
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline && !saw_timeout_fallback {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(150), director.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for ev in &batch.events {
                    if let Ok(parsed) = fact_event_from_pb(ev) {
                        if let FactPayload::ControlLeaseFallback {
                            reason: ControlFallbackReason::LeaseTimeout,
                            fallback_mode: ActiveControlMode::OnboardAI,
                            ..
                        } = parsed.payload
                        {
                            saw_timeout_fallback = true;
                        }
                    }
                }
            }
        }
    }
    assert!(saw_timeout_fallback, "silent lease must expire with LeaseTimeout fallback");

    // Next, op_b acquires lease and abruptly disconnects -> immediate ClientDisconnected cleanup.
    op_b.send_command(pb::CommandEnvelope {
        client_seq: 1,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::AcquireLease(
            pb::AcquireLeaseReq {
                entity_id: eid,
                slot_id: "flight_primary".to_owned(),
            },
        )),
    })
    .await
    .unwrap();
    let ack_b = recv_next_lease_ack(&mut op_b).await;
    assert!(ack_b.granted);

    op_b.close();

    let mut saw_disconnect_release = false;
    let deadline2 = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline2 && !saw_disconnect_release {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(150), director.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for ev in &batch.events {
                    if let Ok(parsed) = fact_event_from_pb(ev) {
                        if let FactPayload::ControlLeaseReleased { released_token, .. } =
                            parsed.payload
                        {
                            if released_token == ack_b.lease_token {
                                saw_disconnect_release = true;
                            }
                        }
                    }
                }
            }
        }
    }
    assert!(
        saw_disconnect_release,
        "client disconnect must release active ControlLease immediately"
    );

    // op_a can re-acquire immediately with zero residual lock.
    op_a.send_command(pb::CommandEnvelope {
        client_seq: 10,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::AcquireLease(
            pb::AcquireLeaseReq {
                entity_id: eid,
                slot_id: "flight_primary".to_owned(),
            },
        )),
    })
    .await
    .unwrap();
    let reack = recv_next_lease_ack(&mut op_a).await;
    assert!(reack.granted, "slot must be clean for re-acquisition after peer disconnect");

    drop(op_a);
    drop(director);
    server.shutdown().await;
}

#[tokio::test]
async fn slow_client_triggers_snapshot_resync_without_stalling_healthy_client() {
    // Tight outbox capacity (4) ensures backpressure resets stale queue to Snapshot Resync.
    let server = OurServer::start(test_server_config(80, 4), load_starter_catalog())
        .await
        .unwrap();
    let ready = server.ready_info().clone();

    let mut director = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        human_hello("director", "director_tok"),
    )
    .await
    .unwrap();
    let mut healthy = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        human_hello("healthy", "op_a"),
    )
    .await
    .unwrap();

    // Configure stalled client with tight QUIC stream receive window (512 bytes) so pausing
    // reads induces authentic QUIC flow-control backpressure on server writer_task.
    let mut stalled_cfg = build_pinned_client_config(&ready.cert_sha256).unwrap();
    let mut transport = quinn::TransportConfig::default();
    transport.stream_receive_window(quinn::VarInt::from_u32(512));
    stalled_cfg.transport_config(Arc::new(transport));
    let mut stalled = OurClient::connect_with_config(
        ready.quic_addr,
        "localhost",
        stalled_cfg,
        human_hello("stalled", "op_b"),
    )
    .await
    .unwrap();

    let pos = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 1500.0).unwrap());
    director.send_command(spawn_uav_cmd(1, pos)).await.unwrap();
    let eid = wait_spawned_eid(&mut director).await;

    // Stall reading on `stalled` while healthy keeps consuming rapid EMCON burst events (~25 ticks).
    let mut healthy_events = 0usize;
    let mut latest_healthy_tick = 0u64;
    for seq in 2..=32u64 {
        let level = if seq % 2 == 0 {
            pb::EmconLevel::Alpha
        } else {
            pb::EmconLevel::Delta
        };
        director
            .send_command(pb::CommandEnvelope {
                client_seq: seq,
                target_tick: 0,
                payload: Some(pb::command_envelope::Payload::SetEmcon(
                    pb::SetEmconLevelCmd {
                        entity_id: eid,
                        emcon_level: level as i32,
                    },
                )),
            })
            .await
            .unwrap();
        tokio::time::sleep(Duration::from_millis(20)).await;
        while let Ok(Ok(Some(msg))) =
            timeout(Duration::from_millis(5), healthy.recv_server_envelope()).await
        {
            match msg.payload {
                Some(pb::server_envelope::Payload::FactEvents(b)) => {
                    healthy_events += b.events.len();
                    latest_healthy_tick = latest_healthy_tick.max(b.to_tick);
                }
                Some(pb::server_envelope::Payload::SnapshotBatch(s)) => {
                    latest_healthy_tick = latest_healthy_tick.max(s.server_tick);
                }
                _ => {}
            }
        }
    }
    tokio::time::sleep(Duration::from_millis(120)).await;
    while let Ok(Ok(Some(msg))) =
        timeout(Duration::from_millis(10), healthy.recv_server_envelope()).await
    {
        if let Some(pb::server_envelope::Payload::FactEvents(b)) = msg.payload {
            healthy_events += b.events.len();
            latest_healthy_tick = latest_healthy_tick.max(b.to_tick);
        }
    }

    assert!(healthy_events >= 10, "healthy client must remain unstalled ({healthy_events})");
    let snap_metrics = server.telemetry().snapshot();
    assert!(
        snap_metrics.stream_resync_count >= 1,
        "expected stream_resync_count >= 1 after slow-client overflow, got {:?}",
        snap_metrics
    );

    // Resume reading on `stalled`: verify baseline ObservedSnapshotBatch recovery arrives cleanly.
    let mut recovered_snapshot_tick = None;
    for _ in 0..40 {
        if let Ok(Ok(Some(msg))) =
            timeout(Duration::from_millis(150), stalled.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::SnapshotBatch(s)) = msg.payload {
                if !s.entities.is_empty() {
                    recovered_snapshot_tick = Some(
                        recovered_snapshot_tick.map_or(s.server_tick, |prev: u64| prev.max(s.server_tick)),
                    );
                    if s.server_tick >= latest_healthy_tick.saturating_sub(2) {
                        break;
                    }
                }
            }
        }
    }
    let rec_tick = recovered_snapshot_tick.expect("stalled client must recover with Snapshot Resync");
    assert!(
        rec_tick + 5 >= latest_healthy_tick,
        "resync snapshot ({rec_tick}) should catch up near current server tick ({latest_healthy_tick})"
    );

    drop(stalled);
    drop(healthy);
    drop(director);
    server.shutdown().await;
}
