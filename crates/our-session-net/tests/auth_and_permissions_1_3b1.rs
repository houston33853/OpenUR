//! Step `1.3b.1` verification: 8-permission orthogonal enforcement, server-side ACL token
//! authentication, and cross-faction command isolation (`REQUIREMENTS.md §7.1`, `ROADMAP.md §1.3b`).

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::Duration;

use tokio::time::timeout;

use our_schema::{CatalogManifest, FactionId};
use our_spatial::{lla_to_ecef, LlaCoord};

use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{
    OurClient, OurServer, PermissionKind, RoomAuthConfig, ServerConfig, TokenGrant,
};

#[test]
fn eight_orthogonal_permissions_and_acl_validation() {
    let all_kinds = [
        PermissionKind::Observation,
        PermissionKind::Interaction,
        PermissionKind::Control,
        PermissionKind::Authoring,
        PermissionKind::Publishing,
        PermissionKind::Directing,
        PermissionKind::Analysis,
        PermissionKind::Administration,
    ];
    let mut combined = 0u32;
    for (idx, k) in all_kinds.iter().enumerate() {
        assert_eq!(k.to_mask().bits(), 1u32 << idx);
        combined |= k.to_mask().bits();
    }
    assert_eq!(combined, PermissionMask::ALL.bits());
    assert!(PermissionMask::try_from_bits(1 << 8).is_err());

    // Fail-Fast on ambiguous local_open_host + explicit tokens
    let mut bad_cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    bad_cfg.auth.tokens.insert(
        "tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::OBSERVATION,
        },
    );
    assert!(bad_cfg.validate().is_err());

    // Reject client-claimed "faction:2" string when not in server ACL
    let local_auth = RoomAuthConfig::local_single_player();
    assert!(local_auth.authenticate("faction:2").is_err());
}

#[tokio::test]
async fn server_acl_enforces_tokens_permissions_and_cross_faction_isolation() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    let catalog = CatalogManifest::load_registry_from_toml_file(&scenario_path).unwrap();

    let mut tokens = BTreeMap::new();
    tokens.insert(
        "director_tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::LOCAL_FULL,
        },
    );
    tokens.insert(
        "f1_ctrl_tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::OPERATOR_DEFAULT,
        },
    );
    tokens.insert(
        "f2_ctrl_tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(2),
            permissions: PermissionMask::OPERATOR_DEFAULT,
        },
    );

    let mut cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    cfg.auth = RoomAuthConfig {
        local_open_host: false,
        allow_anonymous_observer: false,
        tokens,
    };

    let server = OurServer::start(cfg, catalog).await.unwrap();
    let ready = server.ready_info().clone();

    // 1. Unknown token rejected
    let bad = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "spoof".to_owned(),
            auth_token: "faction:2".to_owned(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await;
    assert!(bad.is_err());

    // 2. Connect Faction 1 Director, Faction 1 Operator (no Directing), and Faction 2 Operator
    let mut director = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "director".to_owned(),
            auth_token: "director_tok".to_owned(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await
    .unwrap();

    let mut f1_op = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "f1_op".to_owned(),
            auth_token: "f1_ctrl_tok".to_owned(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await
    .unwrap();
    assert_eq!(f1_op.welcome().faction_id, 1);

    let mut f2_op = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "f2_op".to_owned(),
            auth_token: "f2_ctrl_tok".to_owned(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await
    .unwrap();
    assert_eq!(f2_op.welcome().faction_id, 2);

    // 3. Director spawns Faction 2 UAV (eid 1) and Faction 1 UAV (eid 2)
    let p2 = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 2000.0).unwrap());
    let p1 = lla_to_ecef(LlaCoord::from_degrees(24.1, 121.1, 2000.0).unwrap());
    for (seq, faction, p) in [(1u64, 2u32, p2), (2u64, 1u32, p1)] {
        let params = serde_json::to_vec(&serde_json::json!({
            "logical_id": "our:air/recon_uav",
            "version": 1,
            "faction_id": faction,
            "pos_ecef": [p.x(), p.y(), p.z()],
            "is_c2_anchor": true
        }))
        .unwrap();
        director
            .send_command(pb::CommandEnvelope {
                client_seq: seq,
                target_tick: 0,
                payload: Some(pb::command_envelope::Payload::DirectorCmd(
                    pb::DirectorInterventionCmd {
                        reason: "acl test".to_owned(),
                        intervention_kind: "spawn_entity".to_owned(),
                        params_json: params,
                    },
                )),
            })
            .await
            .unwrap();
    }

    let mut f2_uav_id = None;
    for _ in 0..20 {
        let env = timeout(Duration::from_secs(3), director.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
            for ev in &batch.events {
                if ev.event_type == "entity_spawned" {
                    let parsed = fact_event_from_pb(ev).unwrap();
                    if let our_sim_kernel::FactPayload::EntitySpawned {
                        entity_id,
                        faction_id,
                        ..
                    } = parsed.payload
                    {
                        if faction_id == FactionId::new(2) {
                            f2_uav_id = Some(entity_id);
                        }
                    }
                }
            }
        }
        if f2_uav_id.is_some() {
            break;
        }
    }
    let f2_eid = f2_uav_id.expect("expected Faction 2 UAV spawn");

    // 4. Faction 1 operator lacks DIRECTING permission -> SetTimeScale rejected
    f1_op
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::SetTimeScale(
                pb::SetTimeScaleCmd {
                    pause: true,
                    requested_speed: 1.0,
                },
            )),
        })
        .await
        .unwrap();
    let mut saw_directing_reject = false;
    for _ in 0..10 {
        let env = timeout(Duration::from_secs(3), f1_op.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
            if batch.events.iter().any(|e| e.event_type == "command_rejected") {
                saw_directing_reject = true;
                break;
            }
        }
    }
    assert!(saw_directing_reject, "OPERATOR_DEFAULT must not change time scale");

    // 5. Faction 1 operator attempting to hijack Faction 2 UAV's ControlSlot is rejected
    f1_op
        .send_command(pb::CommandEnvelope {
            client_seq: 2,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: f2_eid,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();
    let mut saw_cross_faction_reject = false;
    for _ in 0..10 {
        let env = timeout(Duration::from_secs(3), f1_op.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::LeaseAck(ack)) = env.payload {
            if !ack.granted && ack.entity_id == f2_eid {
                assert!(ack.reject_reason.contains("cross-faction"));
                saw_cross_faction_reject = true;
                break;
            }
        }
    }
    assert!(
        saw_cross_faction_reject,
        "Faction 1 must be blocked from acquiring Faction 2 ControlSlot"
    );

    // 6. Faction 2 operator acquires Faction 2 UAV's ControlSlot cleanly
    f2_op
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: f2_eid,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();
    let mut f2_granted = false;
    for _ in 0..15 {
        let env = timeout(Duration::from_secs(3), f2_op.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::LeaseAck(ack)) = env.payload {
            if ack.granted && ack.entity_id == f2_eid {
                f2_granted = true;
                break;
            }
        }
    }
    assert!(f2_granted, "Faction 2 operator should acquire own UAV lease");

    f2_op.close();
    f1_op.close();
    director.close();
    server.shutdown().await;
}
