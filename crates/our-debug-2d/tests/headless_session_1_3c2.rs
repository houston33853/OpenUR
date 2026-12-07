//! Step `1.3c.2` headless tests for `our-debug-2d` (`DebugSessionBridge` + `SandboxViewState`):
//! 1. Dual-channel QUIC session updates `ObservedEntity`, `StateFrame`, `TacticalGraphicBatch`, and `FactEvent`.
//! 2. Local `PresentationTime` freeze keeps `displayed()` snapshot immutable while background `C_NET`
//!    ingests new state updates, then `unfreeze_presentation()` immediately catches up to `live`.
//! 3. `drill_down_to_ecef` / `pop_bookmark` preserves `BookmarkStack` & Floating Origin ENU accuracy.
//! 4. `EntityKey` isolates own-faction `Actual` entities from `TrackTable` contacts with matching numeric IDs.

use std::path::PathBuf;
use std::time::Duration;

use our_schema::CatalogManifest;
use our_session_net::wire::pb;
use our_session_net::{OurServer, ServerConfig, StateFrame, UnitMotionRecord, WireControlMode, WireInfoKind, WireLinkState};
use our_sim_kernel::SyncTier;
use our_spatial::{lla_to_ecef, LlaCoord, SpaceZoneId};

use our_debug_2d::state::EntityKey;
use our_debug_2d::{ConnectMode, DebugSessionBridge, SandboxViewState};

fn load_starter_catalog() -> our_schema::CatalogRegistry {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    CatalogManifest::load_registry_from_toml_file(&scenario_path).unwrap()
}

#[tokio::test]
async fn headless_bridge_updates_freeze_catchup_bookmarks_and_coverage() {
    let cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    let server = OurServer::start(cfg, load_starter_catalog()).await.unwrap();
    let ready = server.ready_info().clone();

    let anchor = LlaCoord::from_degrees(24.0, 121.0, 0.0).unwrap();
    let mut bridge = DebugSessionBridge::connect(
        ConnectMode::RemotePinned {
            server_addr: ready.quic_addr,
            server_name: "localhost".to_owned(),
            cert_sha256_hex: ready.cert_sha256.clone(),
            auth_token: String::new(),
            client_id: "debug2d-headless-test".to_owned(),
        },
        anchor,
        300_000.0,
    )
    .await
    .unwrap();

    // 1. Spawn two overlapping Faction 1 UAVs through DebugSessionBridge.
    let p1 = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 1500.0).unwrap());
    let p2 = lla_to_ecef(LlaCoord::from_degrees(24.1, 121.0, 1500.0).unwrap());
    bridge
        .spawn_entity_director("our:air/recon_uav", 1, [p1.x(), p1.y(), p1.z()], true)
        .unwrap();
    bridge
        .spawn_entity_director("our:air/recon_uav", 1, [p2.x(), p2.y(), p2.z()], true)
        .unwrap();

    let deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    while tokio::time::Instant::now() < deadline {
        let ready_to_proceed = {
            let guard = bridge.state().read().unwrap();
            let d = guard.displayed();
            d.units.len() >= 2 && !d.graphics.is_empty() && !d.events.is_empty()
        };
        if ready_to_proceed {
            break;
        }
        tokio::time::sleep(Duration::from_millis(30)).await;
    }

    let pre_freeze_tick = {
        let guard = bridge.state().read().unwrap();
        let d = guard.displayed();
        assert_eq!(d.units.len(), 2, "expected 2 Faction 1 UAVs");
        assert!(
            !d.graphics.is_empty(),
            "expected merged CoverageMerge TacticalGraphics"
        );
        d.server_tick
    };

    // 2. Freeze local PresentationTime, then spawn a 3rd UAV while background C_NET keeps running.
    bridge.state().write().unwrap().freeze_presentation();
    let p3 = lla_to_ecef(LlaCoord::from_degrees(24.2, 121.1, 1500.0).unwrap());
    bridge
        .spawn_entity_director("our:air/recon_uav", 1, [p3.x(), p3.y(), p3.z()], true)
        .unwrap();

    let freeze_deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    while tokio::time::Instant::now() < freeze_deadline {
        let live_updated = {
            let guard = bridge.state().read().unwrap();
            guard.live.units.len() >= 3 && guard.live.server_tick > pre_freeze_tick
        };
        if live_updated {
            break;
        }
        tokio::time::sleep(Duration::from_millis(30)).await;
    }

    {
        let guard = bridge.state().read().unwrap();
        assert!(guard.is_presentation_frozen());
        // Displayed frozen snapshot stayed strictly at pre-freeze 2 units!
        assert_eq!(guard.displayed().units.len(), 2);
        assert_eq!(guard.displayed().server_tick, pre_freeze_tick);
        // Live background snapshot already ingested unit #3 and newer tick!
        assert_eq!(guard.live.units.len(), 3);
        assert!(guard.live.server_tick > pre_freeze_tick);
    }

    // 3. Unfreeze PresentationTime -> instantaneous catch-up to live 3 units.
    {
        let mut guard = bridge.state().write().unwrap();
        guard.unfreeze_presentation();
        assert!(!guard.is_presentation_frozen());
        assert_eq!(guard.displayed().units.len(), 3);
    }

    // 4. Drill-down onto UAV 1 -> pushes Bookmark & re-centers LocalEnuFrame within < 1 mm -> Pop restores.
    {
        let mut guard = bridge.state().write().unwrap();
        guard
            .drill_down_to_ecef("Strategic Overview".to_owned(), p1, SyncTier::Unit, 4_000.0)
            .unwrap();
        let en = guard.ecef_to_local_en(p1);
        assert!(en[0].hypot(en[1]) < 1e-3, "drill-down target must sit at local EN origin");
        assert_eq!(guard.active_tier, SyncTier::Unit);
        let restored = guard.pop_bookmark().expect("bookmark must pop");
        assert_eq!(restored.sync_tier, SyncTier::Tactical);
        assert_eq!(guard.active_tier, SyncTier::Tactical);
        assert!((guard.view_half_extent_m - 300_000.0).abs() < 1e-6);
    }

    // 5. Acquire & release ControlSlot lease through DebugSessionBridge.
    bridge.acquire_lease(1, "flight_primary").unwrap();
    let lease_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < lease_deadline {
        if bridge
            .state()
            .read()
            .unwrap()
            .live
            .active_leases
            .contains_key(&(1, "flight_primary".to_owned()))
        {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let token = *bridge
        .state()
        .read()
        .unwrap()
        .live
        .active_leases
        .get(&(1, "flight_primary".to_owned()))
        .expect("expected active lease token in SandboxSnapshot");

    bridge.release_lease(1, "flight_primary", token).unwrap();
    let rel_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < rel_deadline {
        if bridge.state().read().unwrap().live.active_leases.is_empty() {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    assert!(bridge.state().read().unwrap().live.active_leases.is_empty());

    bridge.shutdown();
    server.shutdown().await;
}

#[test]
fn sandbox_state_isolates_track_ids_from_own_entity_ids() {
    let anchor = LlaCoord::from_degrees(24.0, 121.0, 0.0).unwrap();
    let mut state = SandboxViewState::new(anchor, 50_000.0);

    let p_own = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 100.0).unwrap());
    let p_track = lla_to_ecef(LlaCoord::from_degrees(24.2, 121.2, 200.0).unwrap());

    let rec_own = UnitMotionRecord::try_new(
        1,
        p_own,
        [10.0, 0.0, 0.0],
        glam::Quat::IDENTITY,
        1.0,
        WireLinkState::Connected,
        WireControlMode::OnboardAI,
        WireInfoKind::Actual,
        SpaceZoneId::GLOBAL,
    )
    .unwrap();
    let rec_track = UnitMotionRecord::try_new(
        1,
        p_track,
        [-5.0, 0.0, 0.0],
        glam::Quat::IDENTITY,
        0.0,
        WireLinkState::Unspecified,
        WireControlMode::Unspecified,
        WireInfoKind::Observed,
        SpaceZoneId::GLOBAL,
    )
    .unwrap();

    state.apply_state_frame(StateFrame::Unit {
        is_replay_frame: false,
        tick: 5,
        frame_seq: 1,
        reserved_crc32: 0,
        records: vec![rec_own, rec_track],
    });

    assert_eq!(state.live.units.len(), 2);
    let own = &state.live.units[&EntityKey {
        is_track: false,
        id: 1,
    }];
    let trk = &state.live.units[&EntityKey {
        is_track: true,
        id: 1,
    }];
    assert_eq!(own.info_kind, pb::InfoKind::Actual as i32);
    assert_eq!(trk.info_kind, pb::InfoKind::Observed as i32);
    assert!(own.pos_ecef.distance_m(p_own) < 1e-6);
    assert!(trk.pos_ecef.distance_m(p_track) < 1e-6);
}
