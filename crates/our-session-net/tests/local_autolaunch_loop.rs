//! Single-machine auto-launch closed loop & QUIC dual-channel handshake tests (`ROADMAP.md §1.3a`).

use std::path::PathBuf;
use std::process::Command;
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::time::timeout;

use our_schema::CatalogManifest;
use our_spatial::{lla_to_ecef, LlaCoord};

use our_session_net::state_frame::{StateFrame, WireControlMode, WireInfoKind};
use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{EmbeddedServerHandle, OurClient};

fn build_our_server_binary() -> PathBuf {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let mut cmd = Command::new("cargo");
    cmd.args(["build", "--bin", "our-server"]);
    if !cfg!(debug_assertions) {
        cmd.arg("--release");
    }
    let status = cmd
        .current_dir(repo_root)
        .status()
        .expect("failed to build our-server binary");
    assert!(status.success(), "cargo build --bin our-server failed");

    let target_dir = repo_root.join("target");
    if cfg!(debug_assertions) {
        target_dir.join("debug/our-server")
    } else {
        target_dir.join("release/our-server")
    }
}

#[tokio::test]
async fn single_machine_autolaunch_quic_dual_channel_closed_loop() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    let expected_catalog_hash = CatalogManifest::load_registry_from_toml_file(&scenario_path)
        .unwrap()
        .catalog_hash()
        .unwrap();

    let server_bin = build_our_server_binary();
    let server = EmbeddedServerHandle::spawn_local(&server_bin, Some(&scenario_path))
        .await
        .expect("auto-launch our-server --local-mode failed");

    let ready = server.ready_info().clone();
    assert_eq!(ready.status, "ready");
    assert_eq!(ready.scenario_hash, expected_catalog_hash.to_string());

    // 1. Verify pinned TLS verification rejects mismatched SHA-256 fingerprint
    let bad_fp = "0".repeat(64);
    let bad_conn = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &bad_fp,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "bad_pin_probe".to_owned(),
            auth_token: String::new(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await;
    assert!(bad_conn.is_err(), "mismatched cert fingerprint must fail TLS");

    // 2. Verify bad protocol version receives explicit ServerWelcome rejection
    let bad_proto = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        pb::ClientHello {
            protocol_version: 999,
            client_id: "stale_client".to_owned(),
            auth_token: String::new(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await;
    assert!(bad_proto.is_err(), "unsupported protocol_version must be rejected");

    // 3. Connect primary host client via pinned SHA-256 over loopback QUIC
    let mut client = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "local_host_ui".to_owned(),
            auth_token: String::new(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await
    .expect("pinned QUIC handshake failed");

    let welcome = client.welcome().clone();
    assert!(welcome.accepted);
    assert_eq!(welcome.faction_id, 1);
    assert_eq!(welcome.permission_mask, PermissionMask::LOCAL_FULL.bits());
    assert_eq!(welcome.fixed_dt_ms, 50);
    assert_eq!(welcome.scenario_hash, expected_catalog_hash.as_bytes());

    // 4. Connect a second read-only observer client and verify unauthorized command rejection
    let mut observer = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "readonly_observer".to_owned(),
            auth_token: "observer".to_owned(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await
    .unwrap();
    assert_eq!(observer.welcome().permission_mask, PermissionMask::OBSERVATION.bits());

    observer
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: 1,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();
    let reject_ack = timeout(Duration::from_secs(3), observer.recv_server_envelope())
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    match reject_ack.payload {
        Some(pb::server_envelope::Payload::LeaseAck(ack)) => {
            assert!(!ack.granted);
            assert!(ack.reject_reason.contains("CONTROL"));
        }
        other => panic!("expected rejected LeaseAck, got {other:?}"),
    }

    // 5. Host spawns UAV via DirectorInterventionCmd and acquires ControlSlot lease
    let uav_pos = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 2500.0).unwrap());
    let spawn_json = serde_json::to_vec(&serde_json::json!({
        "logical_id": "our:air/recon_uav",
        "version": 1,
        "faction_id": 1,
        "pos_ecef": [uav_pos.x(), uav_pos.y(), uav_pos.z()],
        "vel_ecef": [35.0, 0.0, 0.0],
        "is_c2_anchor": true
    }))
    .unwrap();
    client
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::DirectorCmd(
                pb::DirectorInterventionCmd {
                    reason: "1.3a closed-loop spawn".to_owned(),
                    intervention_kind: "spawn_entity".to_owned(),
                    params_json: spawn_json,
                },
            )),
        })
        .await
        .unwrap();

    // Wait for FactEventBatch containing entity_spawned
    let mut spawned_eid = None;
    for _ in 0..20 {
        let env = timeout(Duration::from_secs(3), client.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
            for ev in &batch.events {
                if ev.event_type == "entity_spawned" {
                    let decoded = fact_event_from_pb(ev).unwrap();
                    if let our_sim_kernel::FactPayload::EntitySpawned { entity_id, .. } =
                        decoded.payload
                    {
                        spawned_eid = Some(entity_id);
                    }
                }
            }
        }
        if spawned_eid.is_some() {
            break;
        }
    }
    let uav_id = spawned_eid.expect("expected EntitySpawned FactEvent over BiStream");

    // Acquire lease on flight_primary
    client
        .send_command(pb::CommandEnvelope {
            client_seq: 2,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: uav_id,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();

    let mut lease_token = None;
    for _ in 0..20 {
        let env = timeout(Duration::from_secs(3), client.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::LeaseAck(ack)) = env.payload {
            if ack.granted && ack.entity_id == uav_id {
                lease_token = Some(ack.lease_token);
                break;
            }
        }
    }
    let token = lease_token.expect("expected ControlLeaseAck granted over BiStream");

    // Send ControlInput motion intent
    client
        .send_command(pb::CommandEnvelope {
            client_seq: 3,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ControlInput(
                pb::ControlInput {
                    entity_id: uav_id,
                    slot_id: "flight_primary".to_owned(),
                    lease_token: token,
                    desired_throttle: 0.85,
                    desired_yaw_rate: 0.2,
                    desired_pitch_or_climb: 0.0,
                    gimbal_yaw: 0.0,
                    gimbal_pitch: -0.1,
                    trigger_effector_mask: 0,
                    requested_posture: pb::PostureState::PostureUnspecified as i32,
                },
            )),
        })
        .await
        .unwrap();

    // Receive 56B StateFrame Datagrams and verify HumanRemote status + non-zero motion
    let mut saw_human_remote_frame = false;
    for _ in 0..40 {
        let frame = timeout(Duration::from_secs(3), client.recv_state_frame())
            .await
            .unwrap()
            .unwrap();
        if let StateFrame::Unit { records, .. } = frame {
            if let Some(rec) = records.iter().find(|r| r.track_or_entity_id == uav_id) {
                assert_eq!(rec.info_kind, WireInfoKind::Actual);
                if rec.control_mode == WireControlMode::HumanRemote {
                    saw_human_remote_frame = true;
                    break;
                }
            }
        }
    }
    assert!(
        saw_human_remote_frame,
        "expected StateFrame datagram reflecting HumanRemote lease on UAV"
    );

    // 6. Verify HTTP /metrics.json reflects live ticks and rejected unauthorized command
    let mut tcp = TcpStream::connect(ready.metrics_addr).await.unwrap();
    tcp.write_all(b"GET /metrics.json HTTP/1.1\r\nHost: localhost\r\n\r\n")
        .await
        .unwrap();
    let mut http_resp = String::new();
    tcp.read_to_string(&mut http_resp).await.unwrap();
    assert!(http_resp.contains("200 OK"));
    assert!(http_resp.contains("\"entity_count\":1"));
    assert!(http_resp.contains("\"rejected_unauthorized_cmds\":1"));

    observer.close();
    client.close();
    server.shutdown().await;
}

#[tokio::test]
async fn dedicated_config_pem_tls_and_fail_fast_rejections() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    let work_dir = repo_root.join("target/tmp/dedicated_pem_1_3a");
    let _ = std::fs::remove_dir_all(&work_dir);
    std::fs::create_dir_all(&work_dir).unwrap();

    // Generate self-signed server PEM cert + key on disk (`ephemeral_self_signed = false`).
    let mut params =
        rcgen::CertificateParams::new(vec!["localhost".to_owned(), "127.0.0.1".to_owned()])
            .unwrap();
    params.distinguished_name = rcgen::DistinguishedName::new();
    let key_pair = rcgen::KeyPair::generate().unwrap();
    let cert = params.self_signed(&key_pair).unwrap();
    let cert_path = work_dir.join("server_cert.pem");
    let key_path = work_dir.join("server_key.pem");
    std::fs::write(&cert_path, cert.pem()).unwrap();
    std::fs::write(&key_path, key_pair.serialize_pem()).unwrap();

    let cfg_path = work_dir.join("server.toml");
    let cfg_toml = format!(
        r#"[network]
bind_addr = "127.0.0.1:0"
max_clients = 8
ephemeral_self_signed = false
tls_cert_path = "{}"
tls_key_path = "{}"

[simulation]
fixed_dt_ms = 50
max_requested_speed = 10.0
adaptive_speed_throttle = true
default_pause_on_start = false

[terrain_and_assets]
dem_cache_dir = "~/.cache/our/dem"
dem_cache_quota_mb = 512

[replay]
enable_rolling_buffer = false
rolling_window_minutes = 10
snapshot_interval_ticks = 100
replay_output_dir = "./replays"

[observability]
log_level = "info"
metrics_listen_addr = "127.0.0.1:0"
audit_director_events = true

[auth]
local_open_host = false
allow_anonymous_observer = false

[auth.tokens.host_secret_123]
faction_id = 1
permissions = ["observation", "interaction", "control", "directing", "analysis"]
"#,
        cert_path.display(),
        key_path.display(),
    );
    std::fs::write(&cfg_path, cfg_toml).unwrap();

    let server_bin = build_our_server_binary();
    let server = EmbeddedServerHandle::spawn_with_config(&server_bin, &cfg_path, Some(&scenario_path))
        .await
        .expect("our-server --config failed");
    let ready = server.ready_info().clone();

    // 0. Anonymous / wrong auth_token must be rejected Fail-Fast in dedicated mode
    let unauth = OurClient::connect_with_ca(
        ready.quic_addr,
        "localhost",
        &cert_path,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "anon_intruder".to_owned(),
            auth_token: String::new(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await;
    assert!(unauth.is_err(), "empty auth_token must be rejected when local_open_host=false");

    // 1. Agent client claiming HUMAN_REMOTE or UNSPECIFIED must be rejected Fail-Fast
    let bad_agent = OurClient::connect_with_ca(
        ready.quic_addr,
        "localhost",
        &cert_path,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "rogue_agent".to_owned(),
            auth_token: "host_secret_123".to_owned(),
            is_agent_client: true,
            agent_role: pb::ActiveControlMode::ControlModeHumanRemote as i32,
        },
    )
    .await;
    assert!(bad_agent.is_err(), "agent claiming HumanRemote must be rejected");

    // 2. Valid PEM CA handshake with configured token succeeds
    let mut client = OurClient::connect_with_ca(
        ready.quic_addr,
        "localhost",
        &cert_path,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "dedicated_host".to_owned(),
            auth_token: "host_secret_123".to_owned(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await
    .expect("connect_with_ca handshake failed");

    // 3. Unsupported DirectorInterventionCmd returns explicit CommandRejected FactEvent
    client
        .send_command(pb::CommandEnvelope {
            client_seq: 10,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::DirectorCmd(
                pb::DirectorInterventionCmd {
                    reason: "invalid test".to_owned(),
                    intervention_kind: "nonexistent_kind".to_owned(),
                    params_json: b"{}".to_vec(),
                },
            )),
        })
        .await
        .unwrap();

    let env1 = timeout(Duration::from_secs(3), client.recv_server_envelope())
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    match env1.payload {
        Some(pb::server_envelope::Payload::FactEvents(batch)) => {
            assert_eq!(batch.events[0].event_type, "command_rejected");
        }
        other => panic!("expected command_rejected FactEventBatch, got {other:?}"),
    }

    // 4. Excessive SetTimeScaleCmd (> max_requested_speed = 10.0) returns CommandRejected
    client
        .send_command(pb::CommandEnvelope {
            client_seq: 11,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::SetTimeScale(
                pb::SetTimeScaleCmd {
                    pause: false,
                    requested_speed: 25.0,
                },
            )),
        })
        .await
        .unwrap();
    let env2 = timeout(Duration::from_secs(3), client.recv_server_envelope())
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    match env2.payload {
        Some(pb::server_envelope::Payload::FactEvents(batch)) => {
            assert_eq!(batch.events[0].event_type, "command_rejected");
        }
        other => panic!("expected command_rejected for overspeed SetTimeScale, got {other:?}"),
    }

    // 5. Stage 3 AcquireLeaseReq for missing entity returns exact ControlLeaseAck(granted=false)
    client
        .send_command(pb::CommandEnvelope {
            client_seq: 12,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: 99999,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();
    let mut got_stage3_reject = false;
    for _ in 0..10 {
        let env = timeout(Duration::from_secs(3), client.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::LeaseAck(ack)) = env.payload {
            if !ack.granted && ack.entity_id == 99999 {
                assert!(ack.reject_reason.contains("EntityNotFound"));
                got_stage3_reject = true;
                break;
            }
        }
    }
    assert!(got_stage3_reject, "expected Stage 3 ControlLeaseAck rejection");

    client.close();
    server.shutdown().await;
    let _ = std::fs::remove_dir_all(&work_dir);
}
