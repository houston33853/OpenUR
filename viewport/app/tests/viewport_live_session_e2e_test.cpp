#include "cesium_tiles_bridge.hpp"
#include "dynamic_entity_layer.hpp"
#include "filament_context.hpp"
#include "planetary_globe_scene.hpp"
#include "quic_session_bridge.hpp"
#include "rmlui_filament_bridge.hpp"
#include "viewport_hud_controller.hpp"
#include "viewport_network_coordinator.hpp"
#include "viewport_session_state.hpp"
#include "wgs84_tileset_generator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace {

using namespace our::viewport;

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kRadToDeg = 180.0 / kPi;

void require_true(bool cond, const std::string& msg) {
    if (!cond) {
        throw std::runtime_error("ASSERTION FAILED: " + msg);
    }
}

struct ScopedTempDir {
    std::filesystem::path path;

    explicit ScopedTempDir(std::string_view prefix) {
        const auto base = std::filesystem::temp_directory_path();
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path = base / (std::string(prefix) + "_" + std::to_string(stamp));
        std::filesystem::create_directories(path);
    }

    ~ScopedTempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

double distance_3d(const double a[3], const double b[3]) noexcept {
    const double dx = a[0] - b[0];
    const double dy = a[1] - b[1];
    const double dz = a[2] - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

const PresentedUnitView* find_unit(const std::vector<PresentedUnitView>& units, EntityKey key) noexcept {
    for (const auto& u : units) {
        if (u.key == key) {
            return &u;
        }
    }
    return nullptr;
}

} // namespace

int main() {
    try {
        constexpr std::uint32_t kWidth = 1280;
        constexpr std::uint32_t kHeight = 800;

        const std::filesystem::path ws_root(OUR_WORKSPACE_ROOT_DIR);
        const std::filesystem::path scenario_path = ws_root / "scenarios" / "joint_sandbox_demo.toml";
        require_true(
            std::filesystem::is_regular_file(scenario_path),
            "Missing product scenario at " + scenario_path.string());
        const std::filesystem::path server_bin = resolve_local_server_binary({});
        const std::filesystem::path unit_assets_dir(OUR_DEFAULT_UNIT_ASSETS_DIR);
        require_true(
            std::filesystem::is_directory(unit_assets_dir),
            "Missing generated offline unit assets dir at " + unit_assets_dir.string());

        ScopedTempDir temp_root("our_viewport_live_e2e_2_1b3");
        const std::filesystem::path tileset_dir = temp_root.path / "earth_3dtiles";
        const auto gen_summary = tools::generate_wgs84_globe_tileset(tileset_dir);

        TilesetSourceConfig tileset_cfg{};
        tileset_cfg.url = gen_summary.file_url;
        tileset_cfg.maximum_screen_space_error = 16.0;

        auto ctx = FilamentContext::create_headless(kWidth, kHeight, BackendChoice::NativeDefault);
        PlanetaryGlobeScene globe(ctx, kWidth, kHeight, tileset_cfg, GraphicsQualityPreset::High);
        RmlUiFilamentBridge hud(ctx, nullptr, kWidth, kHeight, kWidth, kHeight);
        ViewportHudController hud_ctrl{};
        hud_ctrl.bind_to_bridge(hud, backend_display_name(ctx.active_backend()));

        // =====================================================================
        // Phase 1: `--local-mode` Single-Command Auto-Launch, `--faction` Fail-Fast,
        //          `ServerWelcome.initial_camera` Framing & Clean Subprocess Reap
        // =====================================================================
        {
            ViewportNetworkCoordinator bad_faction_coord{};
            ViewportNetworkConfig bad_cfg{};
            bad_cfg.local_mode = true;
            bad_cfg.server_bin_path = server_bin;
            bad_cfg.scenario_path = scenario_path;
            bad_cfg.expected_faction_id = 2U; // `--local-mode` assigns Faction 1 -> must Fail-Fast!
            bad_cfg.asset_base_url = unit_assets_dir.string();
            bad_cfg.asset_cache_dir = temp_root.path / "cache_bad_faction";

            bool faction_mismatch_rejected = false;
            try {
                bad_faction_coord.start_and_bind(bad_cfg, globe);
            } catch (const std::invalid_argument&) {
                faction_mismatch_rejected = true;
            }
            require_true(
                faction_mismatch_rejected && !bad_faction_coord.is_active() &&
                    globe.dynamic_entities().streaming_telemetry().cache_quota_bytes == 0U,
                "--faction mismatch against ServerWelcome.faction_id must Fail-Fast and detach any M5 streamer");

            // Invalid flag combination (`--connect` + `--scenario`) must also Fail-Fast cleanly.
            ViewportNetworkConfig invalid_combo_cfg{};
            invalid_combo_cfg.local_mode = false;
            invalid_combo_cfg.connect_endpoint = "127.0.0.1:7443";
            invalid_combo_cfg.scenario_path = scenario_path;
            bool invalid_combo_rejected = false;
            try {
                bad_faction_coord.start_and_bind(invalid_combo_cfg, globe);
            } catch (const std::invalid_argument&) {
                invalid_combo_rejected = true;
            }
            require_true(invalid_combo_rejected, "--connect combined with --scenario must Fail-Fast");

            ViewportNetworkCoordinator local_coord{};
            ViewportNetworkConfig local_cfg{};
            local_cfg.local_mode = true;
            local_cfg.server_bin_path = server_bin;
            local_cfg.scenario_path = scenario_path;
            local_cfg.expected_faction_id = 1U;
            local_cfg.asset_base_url = unit_assets_dir.string();
            local_cfg.asset_cache_dir = temp_root.path / "cache_local_mode";

            local_coord.start_and_bind(local_cfg, globe);
            require_true(
                local_coord.is_connected() && local_coord.assigned_faction_id() == 1U,
                "--local-mode coordinator failed to connect as Faction 1");
            require_true(
                local_coord.session_state().template_catalog_size() == 5U,
                "Expected 5 templates in ServerWelcome.template_catalog from joint_sandbox_demo.toml");

            const PlanetaryCameraState framed_cam = globe.camera_state();
            require_true(
                std::abs(framed_cam.target_latitude_rad * kRadToDeg - 24.02) < 0.05 &&
                    std::abs(framed_cam.target_longitude_rad * kRadToDeg - 121.02) < 0.05 &&
                    local_coord.current_sync_tier() == WireSyncTier::Tactical,
                "ServerWelcome.initial_camera must frame (24.02N, 121.02E) in SyncTier::Tactical");

            local_coord.shutdown(&globe);
            require_true(!local_coord.is_active(), "local_coord must return to Offline after shutdown");
        }

        // =====================================================================
        // Phase 2: Dedicated Room Dual-Client Consistency (`our-viewport` + Peer Seat),
        //          Dynamic UAV Motion, `A1 -> A2..A5` M5 PBR Upgrade & RmlUi Render
        // =====================================================================
        EmbeddedServerProcess room_server = EmbeddedServerProcess::spawn_local(server_bin, scenario_path);
        const ServerReadyBanner banner = room_server.ready_banner();
        require_true(room_server.is_running() && banner.quic_port > 0U, "Room our-server failed to start");

        ViewportNetworkCoordinator net_coord{};
        ViewportNetworkConfig connect_cfg{};
        connect_cfg.local_mode = false;
        connect_cfg.connect_endpoint = banner.host + ":" + std::to_string(banner.quic_port);
        connect_cfg.cert_sha256_hex = banner.cert_sha256_hex;
        connect_cfg.expected_faction_id = 1U;
        connect_cfg.asset_base_url = unit_assets_dir.string();
        connect_cfg.asset_cache_dir = temp_root.path / "cache_room_client_a";
        connect_cfg.asset_cache_quota_mb = 64U;
        net_coord.start_and_bind(connect_cfg, globe);

        // Connect Peer Seat B (`observer` token -> Faction 1 read-only observation seat) to the same room.
        QuicConnectOptions peer_opts{};
        peer_opts.host = banner.host;
        peer_opts.port = banner.quic_port;
        peer_opts.server_name = "localhost";
        peer_opts.cert_sha256_hex = banner.cert_sha256_hex;
        peer_opts.client_id = "peer-observer-seat-b";
        peer_opts.auth_token = "observer";
        auto peer_bridge = QuicSessionBridge::connect(peer_opts);
        ViewportSessionState peer_state{};
        peer_state.reset_from_welcome(peer_bridge->welcome());
        WireSubscriptionUpdate peer_sub{};
        peer_sub.sync_tier = WireSyncTier::Tactical;
        peer_bridge->send_subscription(peer_sub);

        const EntityKey recon_uav_key{.is_track = false, .id = 1U};
        std::optional<std::array<double, 3>> initial_uav1_ecef;

        const auto motion_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
        bool motion_and_dual_parity_verified = false;
        while (std::chrono::steady_clock::now() < motion_deadline) {
            net_coord.tick(globe, 1.0 / 60.0);
            peer_state.drain_and_advance(*peer_bridge, 1.0 / 60.0);
            (void)globe.tick_and_update(1.0f / 60.0f);

            const auto& units_a = net_coord.session_state().presented_units();
            const auto& units_b = peer_state.presented_units();
            if (const auto* u1 = find_unit(units_a, recon_uav_key); u1 != nullptr && !initial_uav1_ecef.has_value()) {
                initial_uav1_ecef = std::array<double, 3>{u1->pos_ecef[0], u1->pos_ecef[1], u1->pos_ecef[2]};
            }

            if (net_coord.session_state().simulation_tick() >= 14U &&
                peer_state.simulation_tick() >= 14U &&
                units_a.size() == 6U &&
                units_b.size() == 6U) {
                const auto* u1_a = find_unit(units_a, recon_uav_key);
                const auto* u1_b = find_unit(units_b, recon_uav_key);
                if (u1_a != nullptr && u1_b != nullptr && initial_uav1_ecef.has_value()) {
                    const double traveled_m = distance_3d(u1_a->pos_ecef, initial_uav1_ecef->data());
                    if (traveled_m > 8.0) {
                        motion_and_dual_parity_verified = true;
                        break;
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require_true(
            motion_and_dual_parity_verified,
            "Dual-client projected entity parity (6 tactical entities) or UAV airborne motion failed");

        const auto& sum_macro = net_coord.session_state().latest_ui_summary();
        require_true(
            sum_macro.active_unit_count == 4U &&
                sum_macro.active_track_count == 2U &&
                sum_macro.asset_streaming.a1_proxy_count == 6U &&
                sum_macro.asset_streaming.a2_a5_pbr_mesh_count == 0U,
            "At 101.25 km Tactical range, expected 4 own units + 2 tracks all on A1_ProxyBox");

        // Dive camera to `14 km` (`< 15 km` -> `SyncTier::Unit`, `< 50 km` -> `M5` PBR `.glb` upgrade!).
        PlanetaryCameraState cam = globe.camera_state();
        cam.range_m = 14000.0;
        cam.tilt_rad = 0.78;
        globe.set_camera_state(cam);

        const auto pbr_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
        while (std::chrono::steady_clock::now() < pbr_deadline) {
            net_coord.tick(globe, 1.0 / 60.0);
            (void)globe.tick_and_update(1.0f / 60.0f);
            const auto m5 = globe.dynamic_entities().streaming_telemetry();
            if (m5.a2_a5_pbr_mesh_count == 4U && m5.a1_proxy_count == 2U) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        const auto m5_upgraded = globe.dynamic_entities().streaming_telemetry();
        require_true(
            net_coord.current_sync_tier() == WireSyncTier::Unit &&
                m5_upgraded.a2_a5_pbr_mesh_count == 4U &&
                m5_upgraded.shared_gpu_mesh_count == 4U &&
                m5_upgraded.a1_proxy_count == 2U &&
                !m5_upgraded.ac030_degraded_alert_active &&
                m5_upgraded.cache_used_bytes > 50000U,
            "Expected 4 own-faction units upgraded to A2..A5 PBR .glb and 2 hostile tracks kept on A1 (AC-027)");

        // Exercise `[F]` live unit lock & continuous camera follow on flying Recon UAV #1!
        std::size_t focus_cursor = 0U;
        std::optional<EntityKey> tracked_key{};
        require_true(
            acquire_next_live_unit_focus(
                net_coord.session_state().presented_units(), focus_cursor, tracked_key, cam) &&
                tracked_key.has_value(),
            "acquire_next_live_unit_focus failed");
        const double locked_lon_t0 = cam.target_longitude_rad;
        const double locked_lat_t0 = cam.target_latitude_rad;
        globe.set_camera_state(cam);

        for (int step = 0; step < 18; ++step) {
            net_coord.tick(globe, 1.0 / 60.0);
            require_true(
                update_tracked_unit_camera_anchor(
                    net_coord.session_state().presented_units(), tracked_key, cam),
                "Tracked live unit unexpectedly lost during continuous follow");
            globe.set_camera_state(cam);
            globe.sync_session_entities(net_coord.session_state());
            (void)globe.tick_and_update(1.0f / 60.0f);
            std::this_thread::sleep_for(std::chrono::milliseconds(12));
        }
        if (tracked_key == recon_uav_key) {
            require_true(
                std::hypot(cam.target_longitude_rad - locked_lon_t0, cam.target_latitude_rad - locked_lat_t0) > 1.0e-7,
                "Continuous unit follow anchor failed to advance along flying Recon UAV trajectory");
        }

        // Pump `3D Tiles 1.1` globe until root + regional sunlit terrain tiles finish uploading to GPU.
        const auto tiles_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (std::chrono::steady_clock::now() < tiles_deadline) {
            const auto tstats = globe.tick_and_update(1.0f / 60.0f);
            (void)ctx.render_views({globe.view()});
            if (tstats.root_tile_available &&
                tstats.tiles_rendered > 0U &&
                tstats.load_progress_pct >= 99.9f &&
                tstats.worker_load_queue_length == 0U &&
                tstats.main_load_queue_length == 0U) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require_true(
            globe.last_tileset_stats().tiles_rendered > 0U,
            "Expected sunlit 3D Tiles 1.1 terrain tiles rendered under live UAV");

        // Disable temporal dithering so 3D vs 3D+HUD differential pixel checks are bit-exact.
        globe.view()->setDithering(filament::View::Dithering::NONE);
        for (int warm = 0; warm < 2; ++warm) {
            (void)globe.tick_and_update(1.0f / 60.0f);
            (void)ctx.render_views({globe.view()});
        }
        ctx.engine().flushAndWait();

        const CapturedFrameRgba8 scene_only =
            ctx.render_and_capture_rgba8({globe.view()}, kWidth, kHeight);
        std::size_t scene_lit_pixels = 0U;
        for (std::size_t o = 0U; o + 3U < scene_only.pixels.size(); o += 4U) {
            if (scene_only.pixels[o] > 20U || scene_only.pixels[o + 1U] > 20U || scene_only.pixels[o + 2U] > 28U) {
                ++scene_lit_pixels;
            }
        }
        require_true(
            scene_lit_pixels > 5000U,
            "3D offscreen capture (3D Tiles globe + upgraded PBR .glb UAV) lacked sunlit geometry pixels (lit=" +
                std::to_string(scene_lit_pixels) + ")");

        // Sync `ViewportHudController` and render composite `{globe.view(), hud.view()}` offscreen frame!
        hud_ctrl.sync_globe_telemetry(
            globe,
            cam,
            &net_coord,
            &net_coord.session_state().latest_ui_summary(),
            120.0f,
            8.33f,
            0.002,
            tracked_key);
        hud.update_and_render();
        const CapturedFrameRgba8 composite =
            ctx.render_and_capture_rgba8({globe.view(), hud.view()}, kWidth, kHeight);
        require_true(
            hud.draw_call_count() > 15U && composite.pixels.size() == scene_only.pixels.size(),
            "Expected active RmlUi HUD draw calls and full RGBA8 capture");

        std::size_t hud_overlay_diffs = 0U;
        for (std::uint32_t y = 14U; y < 560U; ++y) {
            for (std::uint32_t x = 14U; x < 470U; ++x) {
                const std::size_t o = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
                const int dr = std::abs(static_cast<int>(composite.pixels[o]) - static_cast<int>(scene_only.pixels[o]));
                const int dg =
                    std::abs(static_cast<int>(composite.pixels[o + 1U]) - static_cast<int>(scene_only.pixels[o + 1U]));
                const int db =
                    std::abs(static_cast<int>(composite.pixels[o + 2U]) - static_cast<int>(scene_only.pixels[o + 2U]));
                if (dr > 6 || dg > 6 || db > 6) {
                    ++hud_overlay_diffs;
                }
            }
        }
        std::size_t untouched_3d_corner_diffs = 0U;
        for (std::uint32_t y = 520U; y < 780U; ++y) {
            for (std::uint32_t x = 860U; x < 1260U; ++x) {
                const std::size_t o = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
                if (composite.pixels[o] != scene_only.pixels[o] ||
                    composite.pixels[o + 1U] != scene_only.pixels[o + 1U] ||
                    composite.pixels[o + 2U] != scene_only.pixels[o + 2U]) {
                    ++untouched_3d_corner_diffs;
                }
            }
        }
        require_true(
            hud_overlay_diffs > 20000U && untouched_3d_corner_diffs == 0U,
            "Composite RmlUi HUD overlay diff check failed (hud_diffs=" + std::to_string(hud_overlay_diffs) +
                ", corner_pollution=" + std::to_string(untouched_3d_corner_diffs) + ")");

        // =====================================================================
        // Phase 3: RmlUi HUD `SetTimeScale` (`4x` / `Pause` / `1x`) & Local `PresentationFreeze`
        // =====================================================================
        hud_ctrl.pending_net_cmd = 2; // Click `4x` in HUD
        require_true(hud_ctrl.consume_pending_net_cmd(net_coord, globe), "consume_pending_net_cmd(4x) failed");
        const auto speed_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
        while (std::chrono::steady_clock::now() < speed_deadline) {
            net_coord.tick(globe, 1.0 / 60.0);
            peer_state.drain_and_advance(*peer_bridge, 1.0 / 60.0);
            if (std::abs(net_coord.session_state().actual_speed() - 4.0f) < 0.05f &&
                std::abs(peer_state.actual_speed() - 4.0f) < 0.05f) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        hud_ctrl.sync_globe_telemetry(
            globe, cam, &net_coord, &net_coord.session_state().latest_ui_summary(), 120.0f, 8.33f, 0.0);
        require_true(
            hud_ctrl.speed_tag == 4 && std::abs(peer_state.actual_speed() - 4.0f) < 0.05f,
            "4x SetTimeScale failed to synchronize across both HUD and peer client");

        // Local read-only `PresentationFreeze` (`net_cmd(4)`): server `SimTick` advances while visual pose freezes!
        hud_ctrl.pending_net_cmd = 4;
        require_true(hud_ctrl.consume_pending_net_cmd(net_coord, globe), "consume_pending_net_cmd(freeze) failed");
        require_true(net_coord.session_state().presentation_frozen(), "PresentationTime must be frozen");

        const std::uint64_t sim_tick_at_freeze = net_coord.session_state().simulation_tick();
        const double pres_tick_at_freeze = net_coord.session_state().presentation_tick();
        const auto* u1_frozen_ptr = find_unit(net_coord.session_state().presented_units(), recon_uav_key);
        require_true(u1_frozen_ptr != nullptr, "Recon UAV #1 missing at freeze start");
        const double frozen_pos[3] = {
            u1_frozen_ptr->pos_ecef[0], u1_frozen_ptr->pos_ecef[1], u1_frozen_ptr->pos_ecef[2]};

        const auto freeze_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
        while (std::chrono::steady_clock::now() < freeze_deadline &&
               net_coord.session_state().simulation_tick() < sim_tick_at_freeze + 10U) {
            net_coord.tick(globe, 1.0 / 60.0);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        const auto* u1_still_frozen = find_unit(net_coord.session_state().presented_units(), recon_uav_key);
        require_true(
            net_coord.session_state().simulation_tick() >= sim_tick_at_freeze + 10U &&
                net_coord.session_state().presentation_tick() == pres_tick_at_freeze &&
                u1_still_frozen != nullptr &&
                distance_3d(u1_still_frozen->pos_ecef, frozen_pos) == 0.0,
            "PresentationFreeze must hold visual poses at 0.0 mm while background SimulationTime advances");

        // Unfreeze (`net_cmd(4)`) -> immediately catches up to live truth!
        hud_ctrl.pending_net_cmd = 4;
        (void)hud_ctrl.consume_pending_net_cmd(net_coord, globe);
        net_coord.tick(globe, 1.0 / 60.0);
        require_true(
            !net_coord.session_state().presentation_frozen() &&
                net_coord.session_state().presentation_tick() >= static_cast<double>(sim_tick_at_freeze + 8U),
            "Unfreezing PresentationTime failed to catch up to live SimulationTime");

        // Server pause (`net_cmd(0)`) roundtrip
        hud_ctrl.pending_net_cmd = 0;
        (void)hud_ctrl.consume_pending_net_cmd(net_coord, globe);
        const auto pause_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
        while (std::chrono::steady_clock::now() < pause_deadline && !net_coord.session_state().is_server_paused()) {
            net_coord.tick(globe, 1.0 / 60.0);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        hud_ctrl.sync_globe_telemetry(
            globe, cam, &net_coord, &net_coord.session_state().latest_ui_summary(), 120.0f, 8.33f, 0.0);
        require_true(hud_ctrl.server_paused, "Server Pause failed to reflect in ViewportHudController");

        // =====================================================================
        // Phase 4: Mid-Session Server Disconnect Alert (`DisconnectedAlert`) & Zero-Leak Teardown
        // =====================================================================
        peer_bridge->close();
        room_server.shutdown();

        const auto disc_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
        while (std::chrono::steady_clock::now() < disc_deadline && !net_coord.has_disconnect_alert()) {
            net_coord.tick(globe, 1.0 / 60.0);
            (void)globe.tick_and_update(1.0f / 60.0f);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require_true(
            net_coord.has_disconnect_alert() &&
                net_coord.phase() == ViewportConnectionPhase::DisconnectedAlert &&
                !net_coord.disconnect_reason().empty(),
            "Killing our-server must trigger Fail-Fast DisconnectedAlert in ViewportNetworkCoordinator");

        hud_ctrl.sync_globe_telemetry(
            globe, cam, &net_coord, &net_coord.session_state().latest_ui_summary(), 120.0f, 8.33f, 0.0);
        require_true(
            hud_ctrl.has_disconnect_alert && hud_ctrl.net_status_badge == "DISCONNECTED",
            "ViewportHudController must display DISCONNECTED alert banner on server loss");

        // Render frames while in DisconnectedAlert state to prove zero crash / graceful UI alert rendering.
        for (int f = 0; f < 3; ++f) {
            net_coord.tick(globe, 1.0 / 60.0);
            (void)globe.tick_and_update(1.0f / 60.0f);
            hud.update_and_render();
            (void)ctx.render_views({globe.view(), hud.view()});
        }

        net_coord.shutdown(&globe);
        require_true(
            !room_server.is_running() &&
                globe.dynamic_entities().shared_gpu_mesh_count() == 0U,
            "Teardown left running our-server subprocess or leaked shared GPU PBR meshes");

        std::cout << "[2.1b.3c] Verified --local-mode, dual-client parity (6 entities), A1->PBR .glb upgrade (4 own PBR + "
                     "2 AC-027 A1 tracks), 4x/Pause/PresentationFreeze HUD loop, DisconnectedAlert, and zero leaks.\n";
        std::cout << "[viewport_live_session_e2e_test] ALL 2.1b.3 E2E CHECKS PASSED.\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& ex) {
        std::cerr << "[viewport_live_session_e2e_test] FAILED: " << ex.what() << "\n";
        return EXIT_FAILURE;
    }
}
