#![forbid(unsafe_code)]

use std::path::PathBuf;
use std::time::Duration;

use eframe::egui::{Pos2, Rect, Vec2};
use our_debug_2d::state::EntityKey;
use our_debug_2d::symbology::{affiliation_color, control_mode_badge, echelon_marker};
use our_debug_2d::{CanvasProjection, ConnectMode, DebugSessionBridge, SandboxViewState};
use our_schema::CatalogManifest;
use our_session_net::wire::pb;
use our_session_net::{OurServer, ServerConfig};
use our_sim_kernel::SyncTier;
use our_spatial::{lla_to_ecef, LlaCoord};

fn load_starter_catalog() -> our_schema::CatalogRegistry {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    CatalogManifest::load_registry_from_toml_file(&scenario_path).unwrap()
}

#[test]
fn symbology_and_projection_ux_contracts() {
    // 1. CanvasProjection ENU <-> screen pixel invertibility.
    let rect = Rect::from_min_size(Pos2::new(100.0, 40.0), Vec2::new(800.0, 600.0));
    let proj = CanvasProjection::from_rect(rect, 30_000.0);
    let screen = proj.en_to_screen(12_500.0, -8_400.0);
    let [e_back, n_back] = proj.screen_to_en(screen);
    assert!((e_back - 12_500.0).abs() < 0.05, "east roundtrip err: {e_back}");
    assert!((n_back + 8_400.0).abs() < 0.05, "north roundtrip err: {n_back}");

    // 2. Affiliation color & Historical alpha fade.
    let friendly_live = affiliation_color(
        pb::Affiliation::Friendly as i32,
        pb::InfoKind::Actual as i32,
    );
    let friendly_hist = affiliation_color(
        pb::Affiliation::Friendly as i32,
        pb::InfoKind::Historical as i32,
    );
    let hostile_live = affiliation_color(
        pb::Affiliation::Hostile as i32,
        pb::InfoKind::Observed as i32,
    );
    assert_eq!(friendly_live.a(), 240);
    assert_eq!(friendly_hist.a(), 115);
    assert!(friendly_live.b() > friendly_live.r());
    assert!(hostile_live.r() > hostile_live.b());

    // 3. Echelon & control mode badges.
    assert_eq!(echelon_marker(pb::EchelonLevel::EchelonSquad as i32), "*");
    assert_eq!(echelon_marker(pb::EchelonLevel::EchelonDivision as i32), "XX");
    assert_eq!(
        control_mode_badge(pb::ActiveControlMode::ControlModeHumanRemote as i32).0,
        "HUMAN"
    );
    assert_eq!(
        control_mode_badge(pb::ActiveControlMode::ControlModeOnboardAi as i32).0,
        "ONBOARD"
    );

    // 4. High-speed direct takeover fallback guard (`UX §3.3`).
    let anchor = LlaCoord::from_degrees(24.0, 121.0, 0.0).unwrap();
    let mut state = SandboxViewState::new(anchor, 25_000.0);
    assert!(!state.takeover_requires_speed_fallback());
    state.live.actual_speed = 4.0;
    state.live.is_paused = false;
    assert!(state.takeover_requires_speed_fallback());
    state.live.is_paused = true;
    assert!(!state.takeover_requires_speed_fallback());

    // 5. Coverage layer toggles & global Strategic focus culling semantics.
    state.layer_sensor = false;
    state.layer_comms = false;
    state.layer_effectors = false;
    let none_sub = state.current_subscription();
    assert!(
        !none_sub.enable_coverage_merge,
        "unchecking all coverage layers must disable merge instead of sending empty=all"
    );

    state.layer_comms = true;
    let comms_sub = state.current_subscription();
    assert!(comms_sub.enable_coverage_merge);
    assert_eq!(comms_sub.visible_layer_ids, vec!["coverage:comms"]);

    state.active_tier = SyncTier::Strategic;
    state.view_half_extent_m = 3_800_000.0;
    let global_sub = state.current_subscription();
    assert!(
        global_sub.focus_region.is_none(),
        "Strategic global zoom must clear focus_region sphere"
    );
}

#[tokio::test]
async fn director_jamming_triggers_link_loss_fallback_and_auto_heartbeat_keeps_lease() {
    let mut cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    // 16 ticks * 50ms = 800ms lease timeout; pump sends LeaseHeartbeatReq every 500ms.
    cfg.simulation.lease_timeout_ticks = 16;

    let server = OurServer::start(cfg, load_starter_catalog()).await.unwrap();
    let ready = server.ready_info().clone();

    let anchor = LlaCoord::from_degrees(24.0, 121.0, 0.0).unwrap();
    let mut bridge = DebugSessionBridge::connect(
        ConnectMode::RemotePinned {
            server_addr: ready.quic_addr,
            server_name: "localhost".to_owned(),
            cert_sha256_hex: ready.cert_sha256,
            auth_token: String::new(),
            client_id: "ux-1-3c3".to_owned(),
        },
        anchor,
        30_000.0,
    )
    .await
    .unwrap();

    // Spawn anchor UAV (#1) and relay/non-anchor UAV (#2) within RF range.
    let p1 = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 1_500.0).unwrap());
    let p2 = lla_to_ecef(LlaCoord::from_degrees(24.01, 121.01, 1_500.0).unwrap());
    bridge
        .spawn_entity_director("our:air/recon_uav", 1, [p1.x(), p1.y(), p1.z()], true)
        .unwrap();
    bridge
        .spawn_entity_director("our:air/recon_uav", 1, [p2.x(), p2.y(), p2.z()], false)
        .unwrap();

    let key2 = EntityKey {
        is_track: false,
        id: 2,
    };
    let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    loop {
        if bridge
            .state()
            .read()
            .unwrap()
            .displayed()
            .units
            .contains_key(&key2)
        {
            break;
        }
        assert!(tokio::time::Instant::now() < deadline, "timed out waiting for UAV #2");
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    // Acquire lease on UAV #2 and sleep 1,350ms (> 800ms raw lease timeout) without manual beats.
    bridge.acquire_lease(2, "flight_primary").unwrap();
    let lease_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    loop {
        if bridge
            .state()
            .read()
            .unwrap()
            .live
            .active_leases
            .contains_key(&(2, "flight_primary".to_owned()))
        {
            break;
        }
        assert!(
            tokio::time::Instant::now() < lease_deadline,
            "timed out waiting for flight_primary lease ack"
        );
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    tokio::time::sleep(Duration::from_millis(1_350)).await;
    {
        let st = bridge.state().read().unwrap();
        assert!(
            st.live
                .active_leases
                .contains_key(&(2, "flight_primary".to_owned())),
            "500ms background LeaseHeartbeatReq must keep lease alive past 800ms timeout"
        );
        let u2 = st.live.units.get(&key2).expect("uav #2 must remain present");
        assert_eq!(
            u2.control_mode,
            pb::ActiveControlMode::ControlModeHumanRemote as i32,
            "human remote control must remain active while heartbeat holds lease"
        );
    }

    // Inject full EM jamming via Director -> severs comms -> triggers CommsLost -> OnboardAI fallback.
    bridge.set_jamming_director(2, 1.0).unwrap();
    let fallback_deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    loop {
        let ok = {
            let st = bridge.state().read().unwrap();
            let lost_comms = st
                .live
                .units
                .get(&key2)
                .is_some_and(|u| u.comms_state == pb::LinkState::Lost as i32);
            let onboard = st
                .live
                .units
                .get(&key2)
                .is_some_and(|u| u.control_mode == pb::ActiveControlMode::ControlModeOnboardAi as i32);
            let has_fallback_ev = st
                .live
                .events
                .iter()
                .any(|e| e.event_type == "control_lease_fallback");
            let cleared_lease = !st
                .live
                .active_leases
                .contains_key(&(2, "flight_primary".to_owned()));
            lost_comms && onboard && has_fallback_ev && cleared_lease
        };
        if ok {
            break;
        }
        assert!(
            tokio::time::Instant::now() < fallback_deadline,
            "timed out waiting for EM jamming link loss & OnboardAI fallback; state={:?}",
            bridge.state().read().unwrap().live.events
        );
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    bridge.shutdown();
    server.shutdown().await;
}
