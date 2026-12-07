//! Step `1.3c.1` integration verification: server-side `CoverageMerge` projection (`PolygonBooleanUnion`)
//! over live QUIC `TacticalGraphicBatch`, `visible_layer_ids` filtering, and strict faction isolation.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::Duration;

use tokio::time::timeout;

use our_schema::{CatalogManifest, CatalogRegistry, FactionId};
use our_spatial::{
    has_self_intersections_2d, lla_to_ecef, EcefPos, LlaCoord, LocalEnuFrame,
};

use our_session_net::wire::{pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{OurClient, OurServer, RoomAuthConfig, ServerConfig, TokenGrant};

fn load_starter_catalog() -> CatalogRegistry {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    CatalogManifest::load_registry_from_toml_file(&scenario_path).unwrap()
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
                reason: "1.3c.1 coverage test".to_owned(),
                intervention_kind: "spawn_entity".to_owned(),
                params_json: params,
            },
        )),
    }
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
        "f1_op".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::OPERATOR_DEFAULT,
        },
    );
    tokens.insert(
        "f2_op".to_owned(),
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
    cfg
}

fn hello(id: &str, token: &str) -> pb::ClientHello {
    pb::ClientHello {
        protocol_version: PROTOCOL_VERSION,
        client_id: id.to_owned(),
        auth_token: token.to_owned(),
        is_agent_client: false,
        agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
    }
}

async fn next_tactical_batch_matching<F>(
    client: &mut OurClient,
    pred: F,
) -> pb::TacticalGraphicBatch
where
    F: Fn(&pb::TacticalGraphicBatch) -> bool,
{
    let deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    while tokio::time::Instant::now() < deadline {
        if let Ok(Ok(Some(msg))) =
            timeout(Duration::from_millis(200), client.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::TacticalGraphics(batch)) = msg.payload {
                if pred(&batch) {
                    return batch;
                }
            }
        }
    }
    panic!("did not receive matching TacticalGraphicBatch before deadline");
}

#[tokio::test]
async fn server_coverage_merge_enforces_layer_filter_and_faction_isolation() {
    let server = OurServer::start(test_server_config(), load_starter_catalog())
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
        hello("f1_op", "f1_op"),
    )
    .await
    .unwrap();
    let mut f2_op = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("f2_op", "f2_op"),
    )
    .await
    .unwrap();

    // Two overlapping Faction 1 EW radars (~110km apart vs 240km radar radius) -> 1 fused outer polygon!
    let r1 = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 10.0).unwrap());
    let r2 = lla_to_ecef(LlaCoord::from_degrees(25.0, 121.0, 10.0).unwrap());
    // One Faction 1 Recon UAV nearby (adds comms coverage).
    let u1 = lla_to_ecef(LlaCoord::from_degrees(24.5, 121.05, 1500.0).unwrap());
    // One Faction 2 Recon UAV far away in Okinawa (must NEVER leak into Faction 1's merged graphics).
    let f2_u = lla_to_ecef(LlaCoord::from_degrees(26.5, 127.8, 1500.0).unwrap());

    for (seq, lid, faction, pos, anchor) in [
        (1, "our:ground/static_ew_radar", 1, r1, false),
        (2, "our:ground/static_ew_radar", 1, r2, false),
        (3, "our:air/recon_uav", 1, u1, true),
        (4, "our:air/recon_uav", 2, f2_u, true),
    ] {
        director
            .send_command(spawn_cmd(seq, lid, faction, pos, anchor))
            .await
            .unwrap();
    }

    // Wait briefly for all 4 spawns to land cleanly before subscribing.
    tokio::time::sleep(Duration::from_millis(200)).await;

    // 1. Faction 1 subscribes with enable_coverage_merge=true AND layer filter `coverage:sensor` only.
    f1_op
        .send_subscription(pb::SubscriptionUpdate {
            sync_tier: pb::SyncTier::Operational as i32,
            focus_region: None,
            visible_layer_ids: vec!["coverage:sensor".to_owned()],
            enable_coverage_merge: true,
            max_bandwidth_kbps: 0,
        })
        .await
        .unwrap();

    let sensor_only = next_tactical_batch_matching(&mut f1_op, |b| {
        b.graphics
            .iter()
            .any(|g| g.layer_id == "coverage:sensor" && g.label.contains("3 sources"))
    })
    .await;
    assert_eq!(sensor_only.graphics.len(), 1);
    let sg = &sensor_only.graphics[0];
    assert_eq!(sg.kind, pb::GraphicKind::MergedCoverage as i32);
    assert_eq!(sg.affiliation, pb::Affiliation::Friendly as i32);
    // All 3 overlapping Faction 1 sensors fuse into 1 outer boundary with 0 self-intersections!
    assert_eq!(sg.outer_rings.len(), 1);

    let anchor_enu = LocalEnuFrame::from_ecef(r1).unwrap();
    let enu_rings: Vec<Vec<[f64; 2]>> = sg
        .outer_rings
        .iter()
        .map(|ring| {
            ring.points_ecef
                .iter()
                .map(|p| {
                    let e = anchor_enu.ecef_to_enu_f64(EcefPos::try_new(p.x, p.y, p.z).unwrap());
                    [e.x, e.y]
                })
                .collect()
        })
        .collect();
    assert!(!has_self_intersections_2d(&enu_rings));

    // Confirm none of the outer ring vertices leaked Faction 2's distant Okinawa position (~700 km East).
    for pt in &sg.outer_rings[0].points_ecef {
        let p = EcefPos::try_new(pt.x, pt.y, pt.z).unwrap();
        assert!(
            p.distance_m(f2_u) > 350_000.0,
            "Faction 1 merged sensor graphic must not include Faction 2 Okinawa unit"
        );
    }

    // 2. Faction 1 opens all layers -> receives both `coverage:sensor` and `coverage:comms`.
    f1_op
        .send_subscription(pb::SubscriptionUpdate {
            sync_tier: pb::SyncTier::Operational as i32,
            focus_region: None,
            visible_layer_ids: Vec::new(),
            enable_coverage_merge: true,
            max_bandwidth_kbps: 0,
        })
        .await
        .unwrap();

    let all_layers = next_tactical_batch_matching(&mut f1_op, |b| {
        b.graphics.iter().any(|g| g.layer_id == "coverage:comms")
            && b.graphics.iter().any(|g| g.layer_id == "coverage:sensor")
    })
    .await;
    assert_eq!(all_layers.graphics.len(), 2);

    // 3. Faction 2 enables CoverageMerge -> observes ONLY Faction 2's 1 sensor + 1 comms.
    f2_op
        .send_subscription(pb::SubscriptionUpdate {
            sync_tier: pb::SyncTier::Operational as i32,
            focus_region: None,
            visible_layer_ids: Vec::new(),
            enable_coverage_merge: true,
            max_bandwidth_kbps: 0,
        })
        .await
        .unwrap();

    let f2_batch = next_tactical_batch_matching(&mut f2_op, |b| !b.graphics.is_empty()).await;
    for g in &f2_batch.graphics {
        assert!(
            g.label.contains("1 sources"),
            "Faction 2 must only see its own 1 unit coverage, got {}",
            g.label
        );
    }

    drop(f2_op);
    drop(f1_op);
    drop(director);
    server.shutdown().await;
}
