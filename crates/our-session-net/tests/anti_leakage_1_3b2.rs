//! Step `1.3b.2` verification (`AC-027` Anti-Leakage Observation & Projection):
//! 1. Zero-`OBSERVATION` client receives zero `ObservedSnapshotBatch`, `FactEventBatch`, and `StateFrame`.
//! 2. Terrain-occluded opposing unit (`AnalyticalRidgeEnv`): zero leakage of enemy `EntityId`,
//!    `FactEvent`s, or raw ECEF coordinate bytes in operator's `ServerEnvelope` / `StateFrame` stream.
//! 3. Line-of-sight detected opposing unit: projected strictly via `TrackTable` (`Observed` +
//!    `ImpactZone` error ellipse + empty `asset_template_hash` + `track_id != truth_entity_id` +
//!    masked health/comms/control fields).
//! 4. `SubscriptionUpdate` `focus_region` spatial filtering & `SyncTier::Strategic` `Cluster` frames.
//! 5. Same-faction `lease_token` hijack rejected by `verify_command_authority`.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use prost::Message;
use tokio::time::timeout;

use our_schema::{CatalogManifest, CatalogRegistry, FactionId, OrgId};
use our_sim_kernel::FactPayload;
use our_spatial::{lla_to_ecef, AnalyticalRidgeEnv, EcefPos, LlaCoord};

use our_session_net::state_frame::{
    StateFrame, WireControlMode, WireInfoKind, WireLinkState,
};
use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{
    OurClient, OurServer, PermissionKind, RoomAuthConfig, ServerConfig, TokenGrant,
};

fn load_catalog_with_entity1_org() -> CatalogRegistry {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    let raw = std::fs::read_to_string(&scenario_path).unwrap();
    // Map EntityId 2 (Faction 1 UAV with IntegrityComponent) into OrgNode 110 -> 100 for Strategic tests.
    let patched = raw.replace("direct_members = [1001, 1002, 1003]", "direct_members = [2]");
    assert_ne!(raw, patched, "expected starter_catalog.toml org members placeholder");
    CatalogManifest::load_registry_from_toml_str(&patched).unwrap()
}

fn spawn_cmd(
    seq: u64,
    logical_id: &str,
    faction: u32,
    pos: EcefPos,
    is_c2_anchor: bool,
) -> pb::CommandEnvelope {
    let params = serde_json::to_vec(&serde_json::json!({
        "logical_id": logical_id,
        "version": 1,
        "faction_id": faction,
        "pos_ecef": [pos.x(), pos.y(), pos.z()],
        "is_c2_anchor": is_c2_anchor
    }))
    .unwrap();
    pb::CommandEnvelope {
        client_seq: seq,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::DirectorCmd(
            pb::DirectorInterventionCmd {
                reason: "ac027 test spawn".to_owned(),
                intervention_kind: "spawn_entity".to_owned(),
                params_json: params,
            },
        )),
    }
}

fn contains_f64_le_bytes(haystack: &[u8], val: f64) -> bool {
    let needle = val.to_le_bytes();
    haystack.windows(8).any(|w| w == needle)
}

fn test_server_config() -> ServerConfig {
    let mut tokens = BTreeMap::new();
    tokens.insert(
        "director_tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::LOCAL_FULL,
        },
    );
    tokens.insert(
        "f1_op_a".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::OPERATOR_DEFAULT,
        },
    );
    tokens.insert(
        "f1_op_b".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::OPERATOR_DEFAULT,
        },
    );
    tokens.insert(
        "no_obs_tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionKind::Interaction.to_mask(),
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
    cfg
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

#[tokio::test]
async fn ac027_occlusion_track_isolation_and_no_raw_byte_leakage() {
    let catalog = load_catalog_with_entity1_org();
    // E-W ridge along lat 24.0 deg, 3000m peak, half-width 10 km: completely occludes low UAV across ridge.
    let env = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(24.0, 121.0, 3000.0, 10_000.0, -200.0).unwrap(),
    );

    let server = OurServer::start_with_env(test_server_config(), catalog, env)
        .await
        .unwrap();
    let ready = server.ready_info().clone();

    let mut director = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("director", "director_tok"),
    )
    .await
    .unwrap();

    let mut f1_op = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("f1_op", "f1_op_a"),
    )
    .await
    .unwrap();

    let mut no_obs = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("no_obs", "no_obs_tok"),
    )
    .await
    .unwrap();

    // South of ridge: Faction 1 static EW radar (eid=1, member of OrgNode 110) + Faction 1 UAV (eid=2) + Faction 1 far unit (eid=3)
    let radar_pos = lla_to_ecef(LlaCoord::from_degrees(23.85, 121.0, 5.0).unwrap());
    let f1_uav_pos = lla_to_ecef(LlaCoord::from_degrees(23.86, 121.02, 400.0).unwrap());
    let f1_far_pos = lla_to_ecef(LlaCoord::from_degrees(35.0, 139.0, 400.0).unwrap());
    // North of 3000m ridge at low altitude (120m): occluded from Faction 1 EW radar and UAV.
    let occluded_enemy_pos = lla_to_ecef(LlaCoord::from_degrees(24.15, 121.0, 120.0).unwrap());

    for (seq, lid, faction, pos, is_anchor) in [
        (1, "our:ground/static_ew_radar", 1, radar_pos, false),
        (2, "our:air/recon_uav", 1, f1_uav_pos, true),
        (3, "our:air/recon_uav", 1, f1_far_pos, true),
        (4, "our:air/recon_uav", 2, occluded_enemy_pos, true),
    ] {
        director
            .send_command(spawn_cmd(seq, lid, faction, pos, is_anchor))
            .await
            .unwrap();
    }

    // Confirm director observes all 4 spawns (including Faction 2 eid=4).
    let mut occluded_enemy_eid = None;
    for _ in 0..30 {
        let env_msg = timeout(Duration::from_secs(3), director.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env_msg.payload {
            for ev in &batch.events {
                if let Ok(parsed) = fact_event_from_pb(ev) {
                    if let FactPayload::EntitySpawned {
                        entity_id,
                        faction_id,
                        ..
                    } = parsed.payload
                    {
                        if faction_id == FactionId::new(2) {
                            occluded_enemy_eid = Some(entity_id);
                        }
                    }
                }
            }
        }
        if occluded_enemy_eid.is_some() {
            break;
        }
    }
    let occluded_eid = occluded_enemy_eid.expect("director must observe Faction 2 spawn");
    assert_eq!(occluded_eid, 4);

    // Wait ~400ms (8 ticks) and capture everything sent to `f1_op` and `no_obs`.
    tokio::time::sleep(Duration::from_millis(400)).await;

    let mut f1_saw_own = false;
    while let Ok(Ok(Some(msg))) =
        timeout(Duration::from_millis(30), f1_op.recv_server_envelope()).await
    {
        let raw_bytes = msg.encode_to_vec();
        assert!(
            !contains_f64_le_bytes(&raw_bytes, occluded_enemy_pos.x())
                && !contains_f64_le_bytes(&raw_bytes, occluded_enemy_pos.y())
                && !contains_f64_le_bytes(&raw_bytes, occluded_enemy_pos.z()),
            "raw occluded enemy ECEF bytes leaked in operator ServerEnvelope"
        );
        match msg.payload {
            Some(pb::server_envelope::Payload::FactEvents(batch)) => {
                for ev in &batch.events {
                    let parsed = fact_event_from_pb(ev).unwrap();
                    match parsed.payload {
                        FactPayload::EntitySpawned {
                            entity_id,
                            faction_id,
                            ..
                        } => {
                            assert_eq!(faction_id, FactionId::new(1));
                            assert_ne!(entity_id, occluded_eid);
                        }
                        FactPayload::TrackDetected { .. } => {
                            panic!("occluded enemy must not trigger TrackDetected");
                        }
                        _ => {}
                    }
                }
            }
            Some(pb::server_envelope::Payload::SnapshotBatch(snap)) => {
                for e in &snap.entities {
                    assert_eq!(e.info_kind, pb::InfoKind::Actual as i32);
                    assert!(e.track_or_entity_id <= 3);
                    assert_ne!(e.track_or_entity_id, occluded_eid);
                    f1_saw_own = true;
                }
            }
            _ => {}
        }
    }
    assert!(f1_saw_own, "f1_op should observe its own faction entities");

    while let Ok(Ok(frame)) = timeout(Duration::from_millis(30), f1_op.recv_state_frame()).await {
        let raw = frame.to_bytes().unwrap();
        assert!(
            !contains_f64_le_bytes(&raw, occluded_enemy_pos.x())
                && !contains_f64_le_bytes(&raw, occluded_enemy_pos.y())
                && !contains_f64_le_bytes(&raw, occluded_enemy_pos.z()),
            "raw occluded enemy ECEF bytes leaked in operator StateFrame"
        );
        if let StateFrame::Unit { records, .. } = frame {
            for r in records {
                assert_ne!(r.track_or_entity_id, occluded_eid);
                assert_eq!(r.info_kind, WireInfoKind::Actual);
            }
        }
    }

    // Zero-OBSERVATION client receives zero ServerEnvelopes and zero StateFrames.
    assert!(
        timeout(Duration::from_millis(120), no_obs.recv_server_envelope())
            .await
            .is_err(),
        "client without OBSERVATION permission must not receive ServerEnvelopes"
    );
    assert!(
        timeout(Duration::from_millis(120), no_obs.recv_state_frame())
            .await
            .is_err(),
        "client without OBSERVATION permission must not receive StateFrames"
    );

    // 3. Now spawn a high-altitude Faction 2 UAV (eid=5, 8500m) clear above the 3000m ridge.
    let high_enemy_pos = lla_to_ecef(LlaCoord::from_degrees(24.15, 121.0, 8500.0).unwrap());
    director
        .send_command(spawn_cmd(5, "our:air/recon_uav", 2, high_enemy_pos, true))
        .await
        .unwrap();

    let mut detected_track_id = None;
    let mut saw_observed_snapshot = false;
    let deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    while tokio::time::Instant::now() < deadline && (!saw_observed_snapshot || detected_track_id.is_none()) {
        if let Ok(Ok(Some(msg))) =
            timeout(Duration::from_millis(200), f1_op.recv_server_envelope()).await
        {
            match msg.payload {
                Some(pb::server_envelope::Payload::FactEvents(batch)) => {
                    for ev in &batch.events {
                        let parsed = fact_event_from_pb(ev).unwrap();
                        if let FactPayload::EntitySpawned { faction_id, .. } = parsed.payload {
                            assert_eq!(faction_id, FactionId::new(1));
                        }
                        if let FactPayload::TrackDetected {
                            observer_faction,
                            track_id,
                            ..
                        } = parsed.payload
                        {
                            assert_eq!(observer_faction, FactionId::new(1));
                            // First Faction 1 track_id == 1 != truth EntityId 5.
                            assert_ne!(track_id, 5, "track_id must not equal truth_entity_id");
                            detected_track_id = Some(track_id);
                        }
                    }
                }
                Some(pb::server_envelope::Payload::SnapshotBatch(snap)) => {
                    for e in &snap.entities {
                        if e.info_kind == pb::InfoKind::Observed as i32 {
                            assert_ne!(e.track_or_entity_id, 5);
                            assert!(
                                e.asset_template_hash.is_empty(),
                                "Observed enemy must strip asset_template_hash"
                            );
                            let unc = e.pos_uncertainty.as_ref().expect("Observed track must carry ImpactZone");
                            assert!(unc.semi_major_m > 0.0);
                            let sym = e.symbol.as_ref().unwrap();
                            assert_eq!(sym.health_ratio, 0.0);
                            assert_eq!(sym.comms_state, pb::LinkState::Unspecified as i32);
                            assert_eq!(
                                sym.control_mode,
                                pb::ActiveControlMode::ControlModeUnspecified as i32
                            );
                            saw_observed_snapshot = true;
                        }
                    }
                }
                _ => {}
            }
        }
    }
    let track_id = detected_track_id.expect("expected TrackDetected for high enemy UAV");
    assert!(saw_observed_snapshot, "expected ObservedSnapshotBatch with enemy track");

    // Confirm StateFrame also carries the track with masked health/comms/control.
    let mut saw_observed_datagram = false;
    for _ in 0..40 {
        if let Ok(Ok(StateFrame::Unit { records, .. })) =
            timeout(Duration::from_millis(150), f1_op.recv_state_frame()).await
        {
            if let Some(rec) = records
                .iter()
                .find(|r| r.info_kind == WireInfoKind::Observed && r.track_or_entity_id == track_id)
            {
                assert_eq!(rec.health_u8, 0);
                assert_eq!(rec.link_state, WireLinkState::Unspecified);
                assert_eq!(rec.control_mode, WireControlMode::Unspecified);
                saw_observed_datagram = true;
                break;
            }
        }
    }
    assert!(saw_observed_datagram, "expected TrackTable contact in StateFrame datagram");

    // 4. Test SubscriptionUpdate focus_region filtering (exclude far unit eid=3 in Tokyo).
    f1_op
        .send_subscription(pb::SubscriptionUpdate {
            sync_tier: pb::SyncTier::Unit as i32,
            focus_region: Some(pb::BoundingSphereEcef {
                center: Some(pb::Vec3F64 {
                    x: radar_pos.x(),
                    y: radar_pos.y(),
                    z: radar_pos.z(),
                }),
                radius_m: 60_000.0,
                space_zone_id: 0,
            }),
            visible_layer_ids: Vec::new(),
            enable_coverage_merge: false,
            max_bandwidth_kbps: 0,
        })
        .await
        .unwrap();

    // Drain queued frames prior to subscription update applying cleanly.
    tokio::time::sleep(Duration::from_millis(150)).await;
    while timeout(Duration::from_millis(10), f1_op.recv_server_envelope())
        .await
        .is_ok()
    {}
    while timeout(Duration::from_millis(10), f1_op.recv_state_frame())
        .await
        .is_ok()
    {}

    let mut saw_filtered_frame = false;
    for _ in 0..20 {
        if let Ok(Ok(StateFrame::Unit { records, .. })) =
            timeout(Duration::from_millis(200), f1_op.recv_state_frame()).await
        {
            for r in &records {
                assert_ne!(
                    (r.info_kind, r.track_or_entity_id),
                    (WireInfoKind::Actual, 3),
                    "far unit eid=3 outside 60km focus_region must be filtered out"
                );
            }
            if records
                .iter()
                .any(|r| r.info_kind == WireInfoKind::Actual && r.track_or_entity_id == 1)
            {
                saw_filtered_frame = true;
                break;
            }
        }
    }
    assert!(saw_filtered_frame, "near unit eid=1 should remain inside focus_region");

    // 5. Switch to SyncTier::Strategic -> expect Cluster StateFrame for Faction 1 OrgNode 100/110.
    f1_op
        .send_subscription(pb::SubscriptionUpdate {
            sync_tier: pb::SyncTier::Strategic as i32,
            focus_region: None,
            visible_layer_ids: Vec::new(),
            enable_coverage_merge: false,
            max_bandwidth_kbps: 0,
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(100)).await;
    while timeout(Duration::from_millis(10), f1_op.recv_state_frame())
        .await
        .is_ok()
    {}

    let mut saw_cluster_frame = false;
    for _ in 0..25 {
        if let Ok(Ok(StateFrame::Cluster { records, .. })) =
            timeout(Duration::from_millis(200), f1_op.recv_state_frame()).await
        {
            if let Some(c) = records.iter().find(|c| {
                c.org_id == OrgId::try_new(110).unwrap() || c.org_id == OrgId::try_new(100).unwrap()
            }) {
                assert!(c.active_member_count >= 1);
                saw_cluster_frame = true;
                break;
            }
        }
    }
    assert!(saw_cluster_frame, "expected Cluster StateFrame in SyncTier::Strategic");

    drop(no_obs);
    drop(f1_op);
    drop(director);
    server.shutdown().await;
}

#[tokio::test]
async fn same_faction_lease_token_hijack_rejected() {
    let catalog = load_catalog_with_entity1_org();
    let server = OurServer::start(test_server_config(), catalog).await.unwrap();
    let ready = server.ready_info().clone();

    let mut director = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("director", "director_tok"),
    )
    .await
    .unwrap();
    let mut op_a = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("op_a", "f1_op_a"),
    )
    .await
    .unwrap();
    let mut op_b = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("op_b", "f1_op_b"),
    )
    .await
    .unwrap();

    let pos = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 1500.0).unwrap());
    director
        .send_command(spawn_cmd(1, "our:air/recon_uav", 1, pos, true))
        .await
        .unwrap();

    // op_a acquires lease on eid=1.
    op_a.send_command(pb::CommandEnvelope {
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

    let mut lease_token = None;
    for _ in 0..30 {
        let env = timeout(Duration::from_secs(3), op_a.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::LeaseAck(ack)) = env.payload {
            assert!(ack.granted, "op_a lease acquisition should succeed");
            lease_token = Some(ack.lease_token);
            break;
        }
    }
    let token = lease_token.expect("expected ControlLeaseAck for op_a");

    // Same-faction op_b attempts to forge op_a's lease_token for ReleaseLease + ControlSlotInput.
    op_b.send_command(pb::CommandEnvelope {
        client_seq: 1,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::ReleaseLease(
            pb::ReleaseLeaseReq {
                entity_id: 1,
                slot_id: "flight_primary".to_owned(),
                lease_token: token,
            },
        )),
    })
    .await
    .unwrap();

    let mut saw_hijack_reject = false;
    for _ in 0..20 {
        let env = timeout(Duration::from_secs(3), op_b.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
            if batch.events.iter().any(|e| e.event_type == "command_rejected") {
                saw_hijack_reject = true;
                break;
            }
        }
    }
    assert!(saw_hijack_reject, "same-faction lease_token hijack must be rejected");

    // op_a's own lease must still work for legitimate ReleaseLease.
    op_a.send_command(pb::CommandEnvelope {
        client_seq: 2,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::ReleaseLease(
            pb::ReleaseLeaseReq {
                entity_id: 1,
                slot_id: "flight_primary".to_owned(),
                lease_token: token,
            },
        )),
    })
    .await
    .unwrap();

    let mut saw_legit_release = false;
    for _ in 0..20 {
        let env = timeout(Duration::from_secs(3), op_a.recv_server_envelope())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
            if batch
                .events
                .iter()
                .any(|e| e.event_type == "control_lease_released")
            {
                saw_legit_release = true;
                break;
            }
        }
    }
    assert!(saw_legit_release, "legitimate holder op_a must still release lease");

    drop(op_b);
    drop(op_a);
    drop(director);
    server.shutdown().await;
}
