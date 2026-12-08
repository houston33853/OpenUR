use std::net::SocketAddr;
use std::path::PathBuf;
use std::time::Duration;

use our_debug_2d::{ConnectMode, DebugSessionBridge, EntityKey};
use our_schema::CatalogManifest;
use our_session_net::wire::pb;
use our_session_net::{OurServer, ServerConfig};
use our_spatial::{lla_to_ecef, LlaCoord};

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn debug_2d_bridge_replay_timeline_chapters_catchup_and_fork_switch() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario =
        CatalogManifest::load_scenario_from_toml_file(&repo_root.join("scenarios/joint_sandbox_demo.toml"))
            .unwrap();

    let mut cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    cfg.simulation.fixed_dt_ms = 25;
    cfg.simulation.default_pause_on_start = false;
    cfg.replay.enable_rolling_buffer = true;
    cfg.replay.snapshot_interval_ticks = 10;

    let server = OurServer::start_scenario(cfg, scenario).await.unwrap();
    let ready = server.ready_info().clone();

    let anchor_lla = LlaCoord::from_degrees(24.45, 120.95, 0.0).unwrap();
    let mut bridge = DebugSessionBridge::connect(
        ConnectMode::RemotePinned {
            server_addr: ready.quic_addr,
            server_name: "localhost".to_owned(),
            cert_sha256_hex: ready.cert_sha256.clone(),
            auth_token: String::new(),
            client_id: "debug2d-replay-test".to_owned(),
        },
        anchor_lla,
        120_000.0,
    )
    .await
    .unwrap();

    // Wait for initial live battlefield entities & inject a Director jamming event to produce a chapter milestone:
    let deadline_init = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline_init {
        let count = bridge.state().read().unwrap().live.units.len();
        if count >= 2 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(40)).await;
    }

    let first_own_id = bridge
        .state()
        .read()
        .unwrap()
        .live
        .units
        .keys()
        .find(|k| !k.is_track)
        .map(|k| k.id)
        .expect("must have at least one own unit");

    let wp = lla_to_ecef(LlaCoord::from_degrees(24.85, 121.25, 1_500.0).unwrap());
    bridge
        .mission_task_waypoints(
            vec![first_own_id],
            pb::TaskVerb::MoveWaypoints,
            vec![[wp.x(), wp.y(), wp.z()]],
            500.0,
            55.0,
        )
        .unwrap();
    tokio::time::sleep(Duration::from_millis(150)).await;
    bridge.set_jamming_director(first_own_id, 1.0).unwrap();
    tokio::time::sleep(Duration::from_millis(450)).await;

    let (has_chapters, chapter_tick, live_tick_now) = {
        let st = bridge.state().read().unwrap();
        let ch_tick = st.chapters.front().map(|c| c.tick).unwrap_or(2);
        (!st.chapters.is_empty(), ch_tick, st.live.server_tick)
    };
    assert!(has_chapters, "director jamming / link loss must index chapter milestones");
    assert!(live_tick_now > chapter_tick);

    // Seek ReplayTime to `chapter_tick` (`0.0x` paused scrub):
    bridge.replay_seek(true, chapter_tick, 0.0).unwrap();
    let deadline_seek = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline_seek {
        let ok = {
            let st = bridge.state().read().unwrap();
            st.is_in_replay_mode() && st.displayed().server_tick == chapter_tick
        };
        if ok {
            break;
        }
        tokio::time::sleep(Duration::from_millis(30)).await;
    }
    {
        let st = bridge.state().read().unwrap();
        assert!(st.is_in_replay_mode());
        assert_eq!(st.displayed().server_tick, chapter_tick);
        assert!(st.displayed().units.contains_key(&EntityKey {
            is_track: false,
            id: first_own_id,
        }));
    }

    // Spawn an online Fork room at `chapter_tick` and switch a fresh DebugSessionBridge into it!
    bridge.fork_session(chapter_tick, "debug2d-fork").unwrap();
    let deadline_fork = tokio::time::Instant::now() + Duration::from_secs(4);
    let mut fork_info = None;
    while tokio::time::Instant::now() < deadline_fork && fork_info.is_none() {
        fork_info = bridge.state().read().unwrap().last_fork_notice.clone();
        if fork_info.is_none() {
            tokio::time::sleep(Duration::from_millis(40)).await;
        }
    }
    let fk = fork_info.expect("must receive ForkRoomNotice");
    assert!(fk.accepted, "fork failed: {}", fk.reject_reason);
    assert_eq!(fk.forked_tick, chapter_tick);

    let fork_addr: SocketAddr = fk.quic_addr.parse().unwrap();
    let mut fork_bridge = DebugSessionBridge::connect(
        ConnectMode::RemotePinned {
            server_addr: fork_addr,
            server_name: "localhost".to_owned(),
            cert_sha256_hex: fk.cert_sha256,
            auth_token: bridge.meta().auth_token.clone(),
            client_id: "debug2d-joined-fork".to_owned(),
        },
        anchor_lla,
        120_000.0,
    )
    .await
    .unwrap();
    {
        let fk_st = fork_bridge.state().read().unwrap();
        assert_eq!(fk_st.live.server_tick, chapter_tick);
        assert!(fk_st.live.is_paused);
    }

    // Catch-up parent bridge back to live stream:
    bridge.replay_seek(false, 0, 1.0).unwrap();
    let deadline_live = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline_live {
        if !bridge.state().read().unwrap().is_in_replay_mode() {
            break;
        }
        tokio::time::sleep(Duration::from_millis(30)).await;
    }
    assert!(!bridge.state().read().unwrap().is_in_replay_mode());

    fork_bridge.shutdown();
    bridge.shutdown();
    server.shutdown().await;
}
