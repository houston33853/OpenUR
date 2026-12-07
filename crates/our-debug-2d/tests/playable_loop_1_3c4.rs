#![forbid(unsafe_code)]

//! Step `1.3c.4` end-to-end 2D situational sandbox playable loop verification (`ROADMAP.md §1.3c`):
//! 1. Swarm Reconnaissance & multi-channel `CoverageMerge` union + `Strategic` Cluster LOD;
//! 2. `PresentationTime` read-only freeze + `>2x` high-speed `ControlSlot` takeover guard (`UX §3.3`)
//!    + manual `ControlInput`;
//! 3. Director `EM_JAMMING` link severing -> automatic `comms_link_changed(Lost)` &
//!    `control_lease_fallback` (`OnboardAI` takeover);
//! 4. Alert Drill-Down (bookmark push & `CanvasProjection` centering) -> Director jamming clear &
//!    relay recovery -> lease re-acquisition -> dual-channel combat (`EM_JAMMING` + `KINETIC_STRUCTURAL`)
//!    -> Release & Bookmark Return.

use std::path::PathBuf;
use std::time::Duration;

use eframe::egui::{Pos2, Rect, Vec2};
use our_debug_2d::state::EntityKey;
use our_debug_2d::{CanvasProjection, ConnectMode, DebugSessionBridge};
use our_schema::CatalogManifest;
use our_session_net::wire::pb;
use our_session_net::{OurServer, ServerConfig};
use our_sim_kernel::SyncTier;
use our_spatial::{lla_to_ecef, LlaCoord};

fn load_multi_channel_catalog() -> our_schema::CatalogRegistry {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    let base_toml = std::fs::read_to_string(&scenario_path).unwrap();

    // Map EntityId 1 & 2 into OrgNode 110 -> 100 so Strategic cluster aggregation activates too,
    // and add an armed multi-channel UAV template (`light_strike` + `ew_jammer_pod`).
    let patched = base_toml.replace(
        "direct_members = [1001, 1002, 1003]",
        "direct_members = [1, 2]",
    );
    assert_ne!(base_toml, patched, "expected starter_catalog.toml org placeholder");

    let extra_template = r#"
[[templates]]
logical_id = "our:air/strike_ew_uav"
version = 1

[templates.provenance]
kind = "FictionalParam"
source_citation = "OUR 1.3c.4 Multi-Channel Combat Test"
license_spdx = "GPL-3.0-only"

[templates.components.identity]
protected_status = "None"

[templates.components.transform]
default_space_zone = 0
bounding_radius_m = 4.5

[templates.components.kinematics]
domain = "Air"

[templates.components.kinematics.envelope]
min_speed_mps = 20.0
max_speed_mps = 72.0
max_accel_mps2 = 6.0
max_decel_mps2 = 8.0
max_climb_rate_mps = 10.0
max_yaw_rate_rps = 0.65
max_pitch_rate_rps = 0.5
max_ang_accel_rps2 = 1.4

[templates.components.integrity]
max_structural_hp = 100.0

[templates.components.integrity.resistance_profile.KINETIC_STRUCTURAL]
vulnerability_mult = 1.2
affected_subsystems = 17
subsystem_impair_threshold = 0.4

[templates.components.posture]
default_posture = "Combat"
deploy_transition_ticks = 0
stealth_signature_mult = 0.5
stealth_speed_mult = 0.8

[templates.components.signatures]
radar_cross_section_m2 = 0.35
electro_optical_ir_sig = 0.5
acoustic_sig = 0.35
em_passive_emission = 0.25

[templates.components.comms]
default_tdl_nets = ["tdl_swarm_mesh"]
default_emcon = "Delta"
is_relay_capable = true
max_relay_hops = 2
gnss_drift_rate_mps = 0.4
has_visual_terrain_matching = true

[[templates.components.comms.bearers]]
bearer_id = "uhf_los"
kind = "RadioRf"
max_range_m = 100000.0
max_bandwidth_bps = 5000000
requires_los = true

[[templates.components.sensors]]
slot_id = "eo_gimbal"
domain = "ElectroOpticalIr"
max_range_m = 40000.0
fov_rad = 6.2831855
min_detectable_sig = 0.1
active_emitter = false

[[templates.components.effectors]]
slot_id = "light_strike"
delivery = "DirectLine"
cooldown_ticks = 4

[[templates.components.effectors.channels]]
channel = "KINETIC_STRUCTURAL"
base_magnitude = 45.0
falloff = "Constant"

[templates.components.effectors.coverage]
min_range_m = 0.0
max_range_m = 15000.0
sector_fov_rad = 6.2831855

[[templates.components.effectors]]
slot_id = "ew_jammer_pod"
delivery = "DirectLine"
cooldown_ticks = 4

[[templates.components.effectors.channels]]
channel = "EM_JAMMING"
base_magnitude = 1.0
falloff = "Constant"

[templates.components.effectors.coverage]
min_range_m = 0.0
max_range_m = 20000.0
sector_fov_rad = 6.2831855

[[templates.components.control_slots]]
slot_id = "flight_primary"
fallback_bot_id = "bot_loiter_rtb"
default_onboard_ai_id = "ai_recon_orbit"
allow_remote_takeover = true

[templates.presentation_spec]
proxy_box_half_extents_m = [2.5, 4.0, 0.6]

[templates.presentation_spec.symbol]
pack_id = "app6_std"
domain = "Air"
default_echelon = "Individual"
function_code = "uav_strike"
"#;

    CatalogManifest::load_registry_from_toml_str(&format!("{patched}\n{extra_template}")).unwrap()
}

#[tokio::test]
async fn full_2d_playable_loop_recon_jam_drill_takeover_and_multichannel_strike() {
    let server = OurServer::start(
        ServerConfig::local_default(
            "127.0.0.1:0".parse().unwrap(),
            "127.0.0.1:0".parse().unwrap(),
        ),
        load_multi_channel_catalog(),
    )
    .await
    .unwrap();
    let ready = server.ready_info().clone();

    let anchor = LlaCoord::from_degrees(24.0, 121.0, 0.0).unwrap();
    let mut bridge = DebugSessionBridge::connect(
        ConnectMode::RemotePinned {
            server_addr: ready.quic_addr,
            server_name: "localhost".to_owned(),
            cert_sha256_hex: ready.cert_sha256,
            auth_token: String::new(),
            client_id: "playable-1-3c4".to_owned(),
        },
        anchor,
        35_000.0,
    )
    .await
    .unwrap();

    // --- Stage A: Director spawns friendly swarm + static radar + hostile targets, then Swarm Recon ---
    let f1_c2 = lla_to_ecef(LlaCoord::from_degrees(24.00, 121.00, 1_500.0).unwrap());
    let f1_strike = lla_to_ecef(LlaCoord::from_degrees(24.02, 121.02, 1_500.0).unwrap());
    let f1_radar = lla_to_ecef(LlaCoord::from_degrees(23.98, 120.98, 25.0).unwrap());
    let f2_hostile_a = lla_to_ecef(LlaCoord::from_degrees(24.05, 121.05, 1_500.0).unwrap());
    let f2_hostile_b = lla_to_ecef(LlaCoord::from_degrees(24.06, 121.06, 1_500.0).unwrap());

    // Entity #1 (C2 recon v1), #2 (multi-channel strike+EW relay), #3 (ground EW radar)
    bridge
        .spawn_entity_director_version(
            "our:air/recon_uav",
            Some(1),
            1,
            [f1_c2.x(), f1_c2.y(), f1_c2.z()],
            true,
        )
        .unwrap();
    bridge
        .spawn_entity_director_version(
            "our:air/strike_ew_uav",
            Some(1),
            1,
            [f1_strike.x(), f1_strike.y(), f1_strike.z()],
            false,
        )
        .unwrap();
    bridge
        .spawn_entity_director_version(
            "our:ground/static_ew_radar",
            Some(1),
            1,
            [f1_radar.x(), f1_radar.y(), f1_radar.z()],
            false,
        )
        .unwrap();
    // Entity #4 (hostile C2), #5 (hostile non-anchor UAV within ~5km of #2)
    bridge
        .spawn_entity_director_version(
            "our:air/recon_uav",
            Some(1),
            2,
            [f2_hostile_a.x(), f2_hostile_a.y(), f2_hostile_a.z()],
            true,
        )
        .unwrap();
    bridge
        .spawn_entity_director_version(
            "our:air/recon_uav",
            Some(1),
            2,
            [f2_hostile_b.x(), f2_hostile_b.y(), f2_hostile_b.z()],
            false,
        )
        .unwrap();

    // Wait for swarm recon tracks + merged multi-channel CoverageMerge polygons (`SENSOR`, `COMMS`,
    // `KINETIC_STRUCTURAL`, `EM_JAMMING`).
    let recon_wp = lla_to_ecef(LlaCoord::from_degrees(24.04, 121.04, 1_500.0).unwrap());
    let deadline_a = tokio::time::Instant::now() + Duration::from_secs(6);
    let key2 = EntityKey {
        is_track: false,
        id: 2,
    };
    loop {
        let ready_uav2 = bridge
            .state()
            .read()
            .unwrap()
            .live
            .units
            .contains_key(&key2);
        if ready_uav2 {
            break;
        }
        assert!(tokio::time::Instant::now() < deadline_a, "timed out waiting for UAV #2");
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    bridge
        .mission_task_waypoints(
            vec![1, 2],
            pb::TaskVerb::ReconZone,
            vec![[recon_wp.x(), recon_wp.y(), recon_wp.z()]],
            3_000.0,
            45.0,
        )
        .unwrap();

    let track_id = loop {
        {
            let st = bridge.state().read().unwrap();
            let channels: std::collections::BTreeSet<&str> =
                st.live.graphics.iter().map(|g| g.channel_id.as_str()).collect();
            let track = st
                .live
                .units
                .values()
                .find(|u| u.key.is_track)
                .map(|u| u.key.id);
            if let Some(tid) = track {
                if channels.contains("SENSOR")
                    && channels.contains("COMMS")
                    && channels.contains("KINETIC_STRUCTURAL")
                    && channels.contains("EM_JAMMING")
                    && st
                        .live
                        .events
                        .iter()
                        .any(|e| e.event_type == "mission_order_assigned")
                {
                    break tid;
                }
            }
        }
        assert!(
            tokio::time::Instant::now() < deadline_a,
            "timed out waiting for multi-channel CoverageMerge & hostile track detection"
        );
        tokio::time::sleep(Duration::from_millis(30)).await;
    };

    // Verify Strategic cluster view displays ORG 100 before zooming back to Tactical.
    {
        let mut st = bridge.state().write().unwrap();
        st.active_tier = SyncTier::Strategic;
        st.view_half_extent_m = 3_800_000.0;
    }
    bridge.sync_subscription_from_state().unwrap();
    let cluster_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    loop {
        if !bridge.state().read().unwrap().live.clusters.is_empty() {
            break;
        }
        assert!(
            tokio::time::Instant::now() < cluster_deadline,
            "expected Strategic cluster projection"
        );
        tokio::time::sleep(Duration::from_millis(25)).await;
    }
    {
        let mut st = bridge.state().write().unwrap();
        st.active_tier = SyncTier::Tactical;
        st.view_half_extent_m = 35_000.0;
    }
    bridge.sync_subscription_from_state().unwrap();

    // --- Stage B: PresentationTime freeze, >2x speed takeover guard, & direct manual stick ---
    let frozen_tick = {
        let mut st = bridge.state().write().unwrap();
        st.freeze_presentation();
        st.displayed().server_tick
    };
    bridge.set_time_scale(false, 4.0).unwrap();
    let speed_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    loop {
        {
            let st = bridge.state().read().unwrap();
            if (st.live.actual_speed - 4.0).abs() < 0.2
                && st.live.server_tick >= frozen_tick + 6
            {
                assert_eq!(
                    st.displayed().server_tick,
                    frozen_tick,
                    "frozen PresentationTime must stay immutable while live C_NET ticks ahead"
                );
                assert!(
                    st.takeover_requires_speed_fallback(),
                    "active speed 4.0x must trigger UX §3.3 direct-takeover fallback guard"
                );
                break;
            }
        }
        assert!(tokio::time::Instant::now() < speed_deadline, "timed out waiting for 4x freeze test");
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    // Unfreeze, trigger >2x emergency fallback to 1x, acquire lease, & send ControlInput stick cmd.
    bridge.state().write().unwrap().unfreeze_presentation();
    bridge.set_time_scale(false, 1.0).unwrap();
    bridge.acquire_lease(2, "flight_primary").unwrap();

    let lease_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    let lease_token = loop {
        if let Some(&tok) = bridge
            .state()
            .read()
            .unwrap()
            .live
            .active_leases
            .get(&(2, "flight_primary".to_owned()))
        {
            break tok;
        }
        assert!(tokio::time::Instant::now() < lease_deadline, "lease #2 grant timeout");
        tokio::time::sleep(Duration::from_millis(20)).await;
    };
    bridge
        .send_control_input(2, "flight_primary", lease_token, 0.85, 0.35, 2.0)
        .unwrap();

    // --- Stage C: Director injects EM_JAMMING -> Comms Lost -> Auto fallback to OnboardAI ---
    bridge.set_jamming_director(2, 1.0).unwrap();
    let jam_deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    loop {
        let ok = {
            let st = bridge.state().read().unwrap();
            let u2 = st.live.units.get(&key2);
            u2.is_some_and(|u| {
                u.comms_state == pb::LinkState::Lost as i32
                    && u.control_mode == pb::ActiveControlMode::ControlModeOnboardAi as i32
            }) && st
                .live
                .events
                .iter()
                .any(|e| e.event_type == "comms_link_changed")
                && st
                    .live
                    .events
                    .iter()
                    .any(|e| e.event_type == "control_lease_fallback")
                && !st
                    .live
                    .active_leases
                    .contains_key(&(2, "flight_primary".to_owned()))
        };
        if ok {
            break;
        }
        assert!(tokio::time::Instant::now() < jam_deadline, "timed out waiting for EM_JAMMING fallback");
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    // --- Stage D: Alert Drill-Down -> Clear Jamming & Relay Recovery -> Re-takeover ->
    //              Dual-Channel Strike (EM_JAMMING + KINETIC_STRUCTURAL) -> Release & Return ---
    {
        let mut st = bridge.state().write().unwrap();
        let fallback_ev = st
            .live
            .events
            .iter()
            .rev()
            .find(|e| e.is_alert && e.related_entity_id == Some(2))
            .expect("must have alert referencing entity #2")
            .clone();
        let pos2 = st.live.units.get(&key2).unwrap().pos_ecef;
        st.drill_down_to_ecef(
            format!("{} #2", fallback_ev.event_type),
            pos2,
            SyncTier::Unit,
            4_000.0,
        )
        .unwrap();
        st.selected_unit = Some(key2);
        assert_eq!(st.bookmark_stack.len(), 1);
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(800.0, 600.0));
        let proj = CanvasProjection::from_rect(rect, st.view_half_extent_m);
        let en = st.ecef_to_local_en(pos2);
        let px = proj.en_to_screen(en[0], en[1]);
        assert!((px.x - 400.0).abs() < 1.0 && (px.y - 300.0).abs() < 1.0);
    }
    bridge.sync_subscription_from_state().unwrap();

    // Clear jamming -> UAV #2 reconnects over UHF relay -> re-acquire flight_primary lease.
    bridge.set_jamming_director(2, 0.0).unwrap();
    let reconnect_deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    loop {
        let reconnected = bridge
            .state()
            .read()
            .unwrap()
            .live
            .units
            .get(&key2)
            .is_some_and(|u| u.comms_state != pb::LinkState::Lost as i32);
        if reconnected {
            break;
        }
        assert!(tokio::time::Instant::now() < reconnect_deadline, "UAV #2 relay recovery timeout");
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    bridge.acquire_lease(2, "flight_primary").unwrap();
    let lease2_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    let lease2 = loop {
        if let Some(&tok) = bridge
            .state()
            .read()
            .unwrap()
            .live
            .active_leases
            .get(&(2, "flight_primary".to_owned()))
        {
            break tok;
        }
        assert!(tokio::time::Instant::now() < lease2_deadline, "re-acquire lease #2 timeout");
        tokio::time::sleep(Duration::from_millis(20)).await;
    };

    // Dual-channel combat against hostile Track: trigger EW pod (EM_JAMMING) + Light Strike (KINETIC_STRUCTURAL).
    bridge
        .trigger_effector_track(2, "ew_jammer_pod", track_id)
        .unwrap();
    bridge
        .trigger_effector_track(2, "light_strike", track_id)
        .unwrap();

    let strike_deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    loop {
        let ok = {
            let st = bridge.state().read().unwrap();
            let triggered = st
                .live
                .events
                .iter()
                .filter(|e| e.event_type == "effector_triggered")
                .count();
            let damaged = st
                .live
                .events
                .iter()
                .any(|e| e.event_type == "entity_damaged");
            triggered >= 2 && damaged
        };
        if ok {
            break;
        }
        assert!(
            tokio::time::Instant::now() < strike_deadline,
            "timed out waiting for dual-channel EffectorTriggered + EntityDamaged; events={:?}",
            bridge.state().read().unwrap().live.events
        );
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    // Release lease & pop bookmark (Return step of Alert -> Drill-down -> Takeover -> Return).
    bridge.release_lease(2, "flight_primary", lease2).unwrap();
    {
        let mut st = bridge.state().write().unwrap();
        let popped = st.pop_bookmark();
        assert!(popped.is_some(), "expected saved drill-down bookmark");
        assert!(st.bookmark_stack.is_empty());
        assert_eq!(st.active_tier, SyncTier::Tactical);
    }
    bridge.sync_subscription_from_state().unwrap();

    bridge.shutdown();
    server.shutdown().await;
}
