#include "cesium_tiles_bridge.hpp"
#include "filament_context.hpp"
#include "native_window_sdl.hpp"
#include "pbr_showcase_scene.hpp"
#include "planetary_globe_scene.hpp"
#include "quality_preset.hpp"
#include "rmlui_filament_bridge.hpp"
#include "viewport_hud_controller.hpp"
#include "viewport_network_coordinator.hpp"

#include <SDL.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kOfflineUiRefreshIntervalSec = 1.0 / 12.0; // 12 Hz UI telemetry throttle (`REQUIREMENTS.md §6.1`)

enum class ActiveStage : std::uint8_t {
    PlanetaryGlobe = 0,
    InstancedField = 1,
    Calibration15 = 2,
};

struct CliOptions {
    std::filesystem::path argv0{};
    std::uint32_t width = 1280;
    std::uint32_t height = 800;
    std::uint32_t headless_frames = 0;
    std::uint32_t max_window_frames = 0;
    std::size_t instance_count = 10000;
    ActiveStage stage = ActiveStage::PlanetaryGlobe;
    our::viewport::GraphicsQualityPreset quality = our::viewport::GraphicsQualityPreset::High;
    our::viewport::BackendChoice backend = our::viewport::BackendChoice::NativeDefault;
    std::string tileset_url{};
    std::int64_t ion_asset_id = 0;
    std::string ion_token{};
    double max_sse = 16.0;
    bool animate_instances = true;
    bool benchmark_presets = false;
    std::filesystem::path dump_ppm_path{};
    our::viewport::ViewportNetworkConfig net{};
};

ActiveStage parse_stage(std::string_view raw) {
    if (raw == "globe") {
        return ActiveStage::PlanetaryGlobe;
    }
    if (raw == "instanced") {
        return ActiveStage::InstancedField;
    }
    if (raw == "calibration") {
        return ActiveStage::Calibration15;
    }
    throw std::invalid_argument(
        "invalid --scene value '" + std::string(raw) + "' (expected globe|instanced|calibration)");
}

std::string path_to_file_url(const std::filesystem::path& p) {
    const std::filesystem::path abs_p = std::filesystem::weakly_canonical(p);
    const std::string s = abs_p.generic_string();
    return (!s.empty() && s.front() == '/') ? ("file://" + s) : ("file:///" + s);
}

our::viewport::TilesetSourceConfig resolve_tileset_source(const CliOptions& opts) {
    our::viewport::TilesetSourceConfig cfg{};
    cfg.maximum_screen_space_error = opts.max_sse;
    if (opts.ion_asset_id > 0) {
        if (opts.ion_token.empty()) {
            throw std::invalid_argument("--ion-token is required when --ion-asset is specified");
        }
        cfg.ion_asset_id = opts.ion_asset_id;
        cfg.ion_access_token = opts.ion_token;
        return cfg;
    }
    if (!opts.tileset_url.empty()) {
        if (opts.tileset_url.starts_with("http://") ||
            opts.tileset_url.starts_with("https://") ||
            opts.tileset_url.starts_with("file://")) {
            cfg.url = opts.tileset_url;
        } else {
            cfg.url = path_to_file_url(std::filesystem::path(opts.tileset_url));
        }
        return cfg;
    }

#ifdef OUR_DEFAULT_TILESET_JSON
    const std::filesystem::path default_tileset(OUR_DEFAULT_TILESET_JSON);
    std::error_code ec;
    if (std::filesystem::is_regular_file(default_tileset, ec)) {
        cfg.url = path_to_file_url(default_tileset);
        return cfg;
    }
#endif
    throw std::invalid_argument(
        "no 3D Tiles source specified and default offline tileset missing; pass --tileset-url <url|path> or --ion-asset <id> --ion-token <token>");
}

CliOptions parse_cli(int argc, char** argv) {
    CliOptions opts;
    if (argc > 0 && argv != nullptr && argv[0] != nullptr) {
        opts.argv0 = std::filesystem::path(argv[0]);
    }
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        auto require_next = [&](const char* flag) -> std::string_view {
            if (i + 1 >= argc) {
                throw std::invalid_argument(std::string("missing value after ") + flag);
            }
            return std::string_view(argv[++i]);
        };

        if (arg == "--width") {
            opts.width = static_cast<std::uint32_t>(std::stoul(std::string(require_next("--width"))));
        } else if (arg == "--height") {
            opts.height = static_cast<std::uint32_t>(std::stoul(std::string(require_next("--height"))));
        } else if (arg == "--backend") {
            opts.backend = our::viewport::parse_backend_choice(require_next("--backend"));
        } else if (arg == "--scene") {
            opts.stage = parse_stage(require_next("--scene"));
        } else if (arg == "--tileset-url") {
            opts.tileset_url = std::string(require_next("--tileset-url"));
        } else if (arg == "--ion-asset") {
            opts.ion_asset_id = std::stoll(std::string(require_next("--ion-asset")));
        } else if (arg == "--ion-token") {
            opts.ion_token = std::string(require_next("--ion-token"));
        } else if (arg == "--max-sse") {
            opts.max_sse = std::stod(std::string(require_next("--max-sse")));
        } else if (arg == "--instances") {
            opts.instance_count = static_cast<std::size_t>(std::stoull(std::string(require_next("--instances"))));
        } else if (arg == "--quality") {
            opts.quality = our::viewport::parse_quality_preset(require_next("--quality"));
        } else if (arg == "--no-animate") {
            opts.animate_instances = false;
        } else if (arg == "--benchmark-presets") {
            opts.benchmark_presets = true;
        } else if (arg == "--headless-frames") {
            opts.headless_frames =
                static_cast<std::uint32_t>(std::stoul(std::string(require_next("--headless-frames"))));
        } else if (arg == "--max-frames") {
            opts.max_window_frames =
                static_cast<std::uint32_t>(std::stoul(std::string(require_next("--max-frames"))));
        } else if (arg == "--dump-ppm") {
            opts.dump_ppm_path = std::filesystem::path(require_next("--dump-ppm"));
        } else if (arg == "--local-mode") {
            opts.net.local_mode = true;
        } else if (arg == "--server-bin") {
            opts.net.server_bin_path = std::filesystem::path(require_next("--server-bin"));
        } else if (arg == "--scenario") {
            opts.net.scenario_path = std::filesystem::path(require_next("--scenario"));
        } else if (arg == "--connect") {
            opts.net.connect_endpoint = std::string(require_next("--connect"));
        } else if (arg == "--server-name") {
            opts.net.server_name = std::string(require_next("--server-name"));
        } else if (arg == "--cert-sha256") {
            opts.net.cert_sha256_hex = std::string(require_next("--cert-sha256"));
        } else if (arg == "--ca-pem") {
            opts.net.ca_pem_path = std::filesystem::path(require_next("--ca-pem"));
        } else if (arg == "--faction") {
            opts.net.expected_faction_id =
                static_cast<std::uint32_t>(std::stoul(std::string(require_next("--faction"))));
        } else if (arg == "--token") {
            opts.net.auth_token = std::string(require_next("--token"));
        } else if (arg == "--asset-base-url") {
            opts.net.asset_base_url = std::string(require_next("--asset-base-url"));
        } else if (arg == "--asset-cache-dir") {
            opts.net.asset_cache_dir = std::filesystem::path(require_next("--asset-cache-dir"));
        } else if (arg == "--asset-cache-quota-mb") {
            opts.net.asset_cache_quota_mb =
                static_cast<std::uint64_t>(std::stoull(std::string(require_next("--asset-cache-quota-mb"))));
        } else if (arg == "--help" || arg == "-h") {
            std::cout
                << "Usage: our-viewport [--width W] [--height H] [--backend default|metal|vulkan|opengl]\n"
                << "                    [--scene globe|instanced|calibration] [--quality low|medium|high|ultra]\n"
                << "                    [--tileset-url <url|path>] [--ion-asset <id> --ion-token <tok>] [--max-sse <px>]\n"
                << "                    [--local-mode [--server-bin <path>] [--scenario <path.toml>]]\n"
                << "                    [--connect <host:port> (--cert-sha256 <64-hex> | --ca-pem <path>) [--server-name <sni>]]\n"
                << "                    [--token <auth_token>] [--faction <id>]\n"
                << "                    [--asset-base-url <http(s)://...|file://...|dir>] [--asset-cache-dir <dir>] [--asset-cache-quota-mb <mb>]\n"
                << "                    [--instances N] [--no-animate] [--benchmark-presets]\n"
                << "                    [--headless-frames N] [--dump-ppm <file.ppm>] [--max-frames N]\n";
            std::exit(0);
        } else {
            throw std::invalid_argument("unknown CLI flag: " + std::string(arg));
        }
    }
    if (opts.width < 64 || opts.height < 64) {
        throw std::invalid_argument("viewport width and height must be >= 64");
    }
    if (opts.instance_count == 0) {
        throw std::invalid_argument("--instances must be >= 1");
    }
    if (opts.max_sse <= 0.0) {
        throw std::invalid_argument("--max-sse must be > 0");
    }
    if (opts.net.local_mode && !opts.net.connect_endpoint.empty()) {
        throw std::invalid_argument("--local-mode and --connect are mutually exclusive");
    }
    if (!opts.net.is_network_requested()) {
        if (!opts.net.server_bin_path.empty() || opts.net.scenario_path.has_value() ||
            !opts.net.cert_sha256_hex.empty() || !opts.net.ca_pem_path.empty() ||
            !opts.net.auth_token.empty() || opts.net.expected_faction_id.has_value()) {
            throw std::invalid_argument(
                "network session flags (--scenario/--server-bin/--cert-sha256/--ca-pem/--token/--faction) "
                "require --local-mode or --connect <host:port>");
        }
    } else {
        if (opts.stage != ActiveStage::PlanetaryGlobe) {
            throw std::invalid_argument("--local-mode / --connect requires --scene globe");
        }
        if (opts.net.local_mode && (!opts.net.cert_sha256_hex.empty() || !opts.net.ca_pem_path.empty())) {
            throw std::invalid_argument("--cert-sha256 / --ca-pem are only valid with --connect");
        }
        if (!opts.net.local_mode && (!opts.net.server_bin_path.empty() || opts.net.scenario_path.has_value())) {
            throw std::invalid_argument(
                "--server-bin / --scenario are only valid with --local-mode (remote --connect rooms load scenarios on our-server)");
        }
    }
    if (opts.net.asset_cache_quota_mb == 0U) {
        throw std::invalid_argument("--asset-cache-quota-mb must be >= 1");
    }
    return opts;
}

int run_preset_benchmark(const CliOptions& opts) {
    auto ctx = our::viewport::FilamentContext::create_headless(opts.width, opts.height, opts.backend);
    our::viewport::PbrShowcaseScene scene(
        ctx,
        opts.width,
        opts.height,
        our::viewport::SceneMode::InstancedField,
        opts.instance_count,
        our::viewport::GraphicsQualityPreset::Low);

    for (int i = 0; i < 6; ++i) {
        (void)ctx.render_views({scene.view()});
    }
    ctx.engine().flushAndWait();

    static constexpr std::array<our::viewport::GraphicsQualityPreset, 4> kOrder = {
        our::viewport::GraphicsQualityPreset::Low,
        our::viewport::GraphicsQualityPreset::Medium,
        our::viewport::GraphicsQualityPreset::High,
        our::viewport::GraphicsQualityPreset::Ultra,
    };

    std::cout << "=== OUR Filament Instanced PBR + CSM Quality Preset Benchmark ===\n"
              << "Resolution: " << opts.width << "x" << opts.height
              << " | Backend: " << our::viewport::backend_display_name(ctx.active_backend())
              << " | Instances: " << scene.total_instance_count()
              << " (" << scene.instanced_batch_count() << " GPU batches)\n";

    for (auto tier : kOrder) {
        const auto sw = scene.set_quality_preset(tier, true);
        constexpr int kBenchFrames = 90;
        std::vector<double> frame_ms;
        frame_ms.reserve(kBenchFrames);

        const auto wall_t0 = std::chrono::steady_clock::now();
        for (int f = 0; f < kBenchFrames; ++f) {
            if (opts.animate_instances) {
                scene.animate_instanced_batches(static_cast<float>(f) * 0.08f, 16);
            }
            const auto ft0 = std::chrono::steady_clock::now();
            (void)ctx.render_views({scene.view()});
            ctx.engine().flushAndWait();
            const auto ft1 = std::chrono::steady_clock::now();
            frame_ms.push_back(std::chrono::duration<double, std::milli>(ft1 - ft0).count());
        }
        const auto wall_t1 = std::chrono::steady_clock::now();
        const double total_sec = std::chrono::duration<double>(wall_t1 - wall_t0).count();
        const double avg_fps = static_cast<double>(kBenchFrames) / std::max(1.0e-6, total_sec);

        std::sort(frame_ms.begin(), frame_ms.end());
        const double p50 = frame_ms[frame_ms.size() / 2U];
        const double p95 = frame_ms[static_cast<std::size_t>(static_cast<double>(frame_ms.size() - 1U) * 0.95)];

        std::cout << std::fixed << std::setprecision(3)
                  << "  [" << std::setw(6) << our::viewport::quality_preset_name(tier) << "]"
                  << " cpu_switch=" << sw.cpu_apply_ms << " ms"
                  << " | first_frame_gpu=" << sw.first_frame_gpu_ms << " ms"
                  << " | steady p50=" << p50 << " ms, p95=" << p95 << " ms"
                  << " (" << std::setprecision(1) << avg_fps << " FPS)\n";
    }
    return 0;
}

int run_headless_globe(const CliOptions& opts) {
    const auto tileset_cfg = resolve_tileset_source(opts);
    auto ctx = our::viewport::FilamentContext::create_headless(opts.width, opts.height, opts.backend);
    our::viewport::PlanetaryGlobeScene globe(ctx, opts.width, opts.height, tileset_cfg, opts.quality);
    our::viewport::ViewportNetworkCoordinator net_coord{};
    if (opts.net.is_network_requested()) {
        net_coord.start_and_bind(opts.net, globe, opts.argv0);
    }

    our::viewport::RmlUiFilamentBridge hud(ctx, nullptr, opts.width, opts.height, opts.width, opts.height);

    auto cam = globe.camera_state();
    const auto sun = globe.sun_state();
    our::viewport::ViewportHudController model{};
    model.max_sse = static_cast<float>(globe.maximum_screen_space_error());
    model.sun_lon_deg = static_cast<float>(sun.subsolar_longitude_deg);
    model.sun_lat_deg = static_cast<float>(sun.subsolar_latitude_deg);
    model.sun_lux = sun.illuminance_lux;
    model.bind_to_bridge(hud, our::viewport::backend_display_name(ctx.active_backend()));

    const std::vector<filament::View*> views{globe.view(), hud.view()};
    for (std::uint32_t f = 0; f + 1U < opts.headless_frames; ++f) {
        if (net_coord.is_active()) {
            net_coord.tick(globe, 1.0 / 60.0);
        }
        const auto stats = globe.tick_and_update(1.0f / 60.0f);
        if (stats.tiles_rendered == 0 || stats.load_progress_pct < 100.0f || net_coord.is_active()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        our::viewport::ViewportUiSummary sum{};
        if (!net_coord.is_active() || net_coord.session_state().poll_throttled_ui_summary(sum)) {
            const auto* sum_ptr = net_coord.is_active() ? &net_coord.session_state().latest_ui_summary() : nullptr;
            model.sync_globe_telemetry(globe, cam, &net_coord, sum_ptr, 60.0f, 16.67f, 0.0);
        }
        hud.update_and_render();
        (void)ctx.render_views(views);
    }

    if (net_coord.is_active()) {
        net_coord.tick(globe, 1.0 / 60.0);
    }
    const auto final_stats = globe.tick_and_update(1.0f / 60.0f);
    const auto* final_sum = net_coord.is_active() ? &net_coord.session_state().latest_ui_summary() : nullptr;
    model.sync_globe_telemetry(globe, cam, &net_coord, final_sum, 60.0f, 16.67f, 0.0);
    hud.update_and_render();
    const auto captured = ctx.render_and_capture_rgba8(views, opts.width, opts.height);

    if (!opts.dump_ppm_path.empty()) {
        our::viewport::FilamentContext::write_ppm(captured, opts.dump_ppm_path);
    }
    std::cout << "Headless globe render complete (" << captured.width << "x" << captured.height
              << ", backend=" << our::viewport::backend_display_name(ctx.active_backend())
              << ", tiles_rendered=" << final_stats.tiles_rendered
              << ", visible_units=" << globe.dynamic_entities().visible_unit_count()
              << ", shared_pbr_meshes=" << globe.dynamic_entities().shared_gpu_mesh_count()
              << ", load_progress=" << std::fixed << std::setprecision(1) << final_stats.load_progress_pct << "%"
              << ", quality=" << our::viewport::quality_preset_name(globe.quality_preset())
              << ", rmlui_draws=" << hud.draw_call_count() << ")\n";
    net_coord.shutdown(&globe);
    return 0;
}

int run_headless_showcase(const CliOptions& opts) {
    const auto mode = (opts.stage == ActiveStage::Calibration15)
        ? our::viewport::SceneMode::Calibration15
        : our::viewport::SceneMode::InstancedField;
    auto ctx = our::viewport::FilamentContext::create_headless(opts.width, opts.height, opts.backend);
    our::viewport::PbrShowcaseScene scene(ctx, opts.width, opts.height, mode, opts.instance_count, opts.quality);
    our::viewport::RmlUiFilamentBridge hud(ctx, nullptr, opts.width, opts.height, opts.width, opts.height);

    const auto cam = our::viewport::OrbitCameraState::default_for_mode(mode);
    const our::viewport::SunLightState sun{};
    our::viewport::ViewportHudController model{};
    model.animate_instances = opts.animate_instances;
    model.showcase_sun_elev = sun.elevation_deg;
    model.showcase_sun_azim = sun.azimuth_deg;
    model.showcase_dist_m = static_cast<float>(cam.distance_m);
    model.bind_to_bridge(hud, our::viewport::backend_display_name(ctx.active_backend()));

    const std::vector<filament::View*> views{scene.view(), hud.view()};
    for (std::uint32_t f = 0; f + 1U < opts.headless_frames; ++f) {
        if (opts.animate_instances && scene.mode() == our::viewport::SceneMode::InstancedField) {
            scene.animate_instanced_batches(static_cast<float>(f) * 0.1f, 16);
        }
        model.sync_showcase_telemetry(scene, 60.0f, 16.67f, 0.0);
        hud.update_and_render();
        (void)ctx.render_views(views);
    }

    model.sync_showcase_telemetry(scene, 60.0f, 16.67f, 0.0);
    hud.update_and_render();
    const auto captured = ctx.render_and_capture_rgba8(views, opts.width, opts.height);

    if (!opts.dump_ppm_path.empty()) {
        our::viewport::FilamentContext::write_ppm(captured, opts.dump_ppm_path);
    }
    std::cout << "Headless render complete (" << captured.width << "x" << captured.height
              << ", backend=" << our::viewport::backend_display_name(ctx.active_backend())
              << ", instances=" << scene.total_instance_count()
              << ", quality=" << our::viewport::quality_preset_name(scene.quality_preset())
              << ", rmlui_draws=" << hud.draw_call_count() << ")\n";
    return 0;
}

int run_windowed_globe(const CliOptions& opts) {
    const auto tileset_cfg = resolve_tileset_source(opts);
    const std::string win_title = opts.net.is_network_requested()
        ? "OUR 3D Tactical Viewport (2.1b - QUIC Dual-Channel + WGS84 3D Tiles 1.1 + M5 PBR + RmlUi)"
        : "OUR 3D Viewport (2.1a.3 - WGS84 3D Tiles 1.1 + Filament PBR + RmlUi)";
    our::viewport::NativeWindowSdl window(win_title.c_str(), opts.width, opts.height);
    auto dims = window.query_dimensions();

    auto ctx = our::viewport::FilamentContext::create_windowed(window.native_swap_chain_handle(), opts.backend);
    our::viewport::PlanetaryGlobeScene globe(
        ctx,
        dims.drawable_width,
        dims.drawable_height,
        tileset_cfg,
        opts.quality);

    our::viewport::ViewportNetworkCoordinator net_coord{};
    if (opts.net.is_network_requested()) {
        net_coord.start_and_bind(opts.net, globe, opts.argv0);
    }

    our::viewport::RmlUiFilamentBridge hud(
        ctx,
        window.sdl_window(),
        dims.logical_width,
        dims.logical_height,
        dims.drawable_width,
        dims.drawable_height);

    auto cam = globe.camera_state();
    auto sun = globe.sun_state();
    our::viewport::ViewportHudController model{};
    model.max_sse = static_cast<float>(globe.maximum_screen_space_error());
    model.sun_lon_deg = static_cast<float>(sun.subsolar_longitude_deg);
    model.sun_lat_deg = static_cast<float>(sun.subsolar_latitude_deg);
    model.sun_lux = sun.illuminance_lux;
    model.bind_to_bridge(hud, our::viewport::backend_display_name(ctx.active_backend()));

    bool running = true;
    bool left_dragging = false;
    bool right_dragging = false;
    bool show_debug_hud = true;
    bool force_ui_refresh = true;
    double offline_ui_accum_sec = kOfflineUiRefreshIntervalSec;
    double last_switch_cpu_ms = 0.0;
    std::size_t unit_focus_cursor = 0U;
    std::optional<our::viewport::EntityKey> tracked_unit_key{};
    std::uint32_t frame_counter = 0;
    float smooth_dt = 1.0f / 60.0f;
    our::viewport::ViewportConnectionPhase prev_net_phase = net_coord.phase();
    auto prev_clock = std::chrono::steady_clock::now();

    auto reset_or_frame_scenario_camera = [&]() {
        tracked_unit_key.reset();
        if (net_coord.is_active() && net_coord.session_state().initial_camera().has_value()) {
            globe.apply_initial_camera_hint(*net_coord.session_state().initial_camera());
            cam = globe.camera_state();
        } else {
            cam = our::viewport::PlanetaryCameraState{};
            globe.set_camera_state(cam);
        }
    };

    while (running) {
        auto requested_preset = globe.quality_preset();
        bool cam_changed = false;

        SDL_Event ev{};
        while (SDL_PollEvent(&ev) != 0) {
            bool propagate = true;
            if (show_debug_hud) {
                propagate = hud.process_sdl_event(ev);
            }
            if (ev.type == SDL_QUIT) {
                running = false;
            } else if (ev.type == SDL_KEYDOWN) {
                const auto sym = ev.key.keysym.sym;
                if (sym == SDLK_ESCAPE) {
                    running = false;
                } else if (sym == SDLK_F12) {
                    show_debug_hud = !show_debug_hud;
                    if (!show_debug_hud) {
                        hud.clear_interaction_state();
                    } else {
                        force_ui_refresh = true;
                    }
                } else if (!(show_debug_hud && hud.wants_capture_keyboard())) {
                    if (sym == SDLK_1) requested_preset = our::viewport::GraphicsQualityPreset::Low;
                    else if (sym == SDLK_2) requested_preset = our::viewport::GraphicsQualityPreset::Medium;
                    else if (sym == SDLK_3) requested_preset = our::viewport::GraphicsQualityPreset::High;
                    else if (sym == SDLK_4) requested_preset = our::viewport::GraphicsQualityPreset::Ultra;
                    else if (sym == SDLK_r) {
                        reset_or_frame_scenario_camera();
                        force_ui_refresh = true;
                    } else if (sym == SDLK_f && net_coord.is_active()) {
                        if (our::viewport::acquire_next_live_unit_focus(
                                net_coord.session_state().presented_units(),
                                unit_focus_cursor,
                                tracked_unit_key,
                                cam)) {
                            cam_changed = true;
                            force_ui_refresh = true;
                        }
                    } else if (sym == SDLK_SPACE && net_coord.is_active()) {
                        net_coord.toggle_server_pause();
                        force_ui_refresh = true;
                    } else if (sym == SDLK_LEFTBRACKET && net_coord.is_active()) {
                        net_coord.cycle_server_speed(-1);
                        force_ui_refresh = true;
                    } else if (sym == SDLK_RIGHTBRACKET && net_coord.is_active()) {
                        net_coord.cycle_server_speed(+1);
                        force_ui_refresh = true;
                    } else if (sym == SDLK_p && net_coord.is_active()) {
                        net_coord.toggle_presentation_freeze();
                        force_ui_refresh = true;
                    }
                }
            } else if (ev.type == SDL_WINDOWEVENT &&
                       (ev.window.event == SDL_WINDOWEVENT_SIZE_CHANGED ||
                        ev.window.event == SDL_WINDOWEVENT_RESIZED)) {
                const auto next_dims = window.query_dimensions();
                if (next_dims.drawable_width != dims.drawable_width ||
                    next_dims.drawable_height != dims.drawable_height) {
                    ctx.engine().flushAndWait();
                    ctx.recreate_window_swap_chain(window.native_swap_chain_handle());
                }
                dims = next_dims;
                globe.resize(dims.drawable_width, dims.drawable_height);
                hud.resize(
                    dims.logical_width,
                    dims.logical_height,
                    dims.drawable_width,
                    dims.drawable_height);
                force_ui_refresh = true;
            } else if (ev.type == SDL_MOUSEBUTTONDOWN && propagate &&
                       !(show_debug_hud && hud.wants_capture_mouse())) {
                if (ev.button.button == SDL_BUTTON_LEFT) {
                    left_dragging = true;
                } else if (ev.button.button == SDL_BUTTON_RIGHT) {
                    right_dragging = true;
                }
            } else if (ev.type == SDL_MOUSEBUTTONUP) {
                if (ev.button.button == SDL_BUTTON_LEFT) {
                    left_dragging = false;
                } else if (ev.button.button == SDL_BUTTON_RIGHT) {
                    right_dragging = false;
                }
            } else if (ev.type == SDL_MOUSEMOTION && (left_dragging || right_dragging) &&
                       !(show_debug_hud && hud.wants_capture_mouse())) {
                const SDL_Keymod mods = SDL_GetModState();
                const bool tilt_mode = right_dragging || ((mods & KMOD_SHIFT) != 0);
                if (tilt_mode) {
                    // Orbiting heading/tilt keeps any active `tracked_unit_key` locked!
                    cam.heading_rad += static_cast<double>(ev.motion.xrel) * 0.005;
                    cam.tilt_rad = std::clamp(
                        cam.tilt_rad - static_cast<double>(ev.motion.yrel) * 0.004,
                        0.0,
                        1.32);
                } else {
                    // Free horizontal panning explicitly detaches live unit follow lock.
                    tracked_unit_key.reset();
                    const double alt_scale =
                        std::clamp(cam.range_m / our::viewport::kWgs84SemiMajorMeters, 1.0e-7, 1.35);
                    const double d_right = -static_cast<double>(ev.motion.xrel) * 0.0022 * alt_scale;
                    const double d_fwd = static_cast<double>(ev.motion.yrel) * 0.0022 * alt_scale;
                    const double ch = std::cos(cam.heading_rad);
                    const double sh = std::sin(cam.heading_rad);
                    const double d_east = d_right * ch + d_fwd * sh;
                    const double d_north = -d_right * sh + d_fwd * ch;
                    const double cos_lat = std::max(0.12, std::cos(cam.target_latitude_rad));

                    cam.target_longitude_rad += d_east / cos_lat;
                    cam.target_latitude_rad = std::clamp(cam.target_latitude_rad + d_north, -1.52, 1.52);
                }
                cam_changed = true;
            } else if (ev.type == SDL_MOUSEWHEEL && propagate &&
                       !(show_debug_hud && hud.wants_capture_mouse())) {
                cam.range_m = std::clamp(
                    cam.range_m * std::pow(0.86, static_cast<double>(ev.wheel.preciseY)),
                    4.0,
                    28000000.0);
                cam_changed = true;
            }
        }

        const auto now = std::chrono::steady_clock::now();
        const float dt = std::chrono::duration<float>(now - prev_clock).count();
        prev_clock = now;
        smooth_dt = smooth_dt * 0.90f + std::clamp(dt, 1.0e-4f, 0.25f) * 0.10f;
        offline_ui_accum_sec += static_cast<double>(std::clamp(dt, 0.0f, 0.25f));

        if (model.pending_quality >= 0 && model.pending_quality <= 3) {
            requested_preset = static_cast<our::viewport::GraphicsQualityPreset>(model.pending_quality);
            model.pending_quality = -1;
            force_ui_refresh = true;
        }
        if (model.consume_pending_net_cmd(net_coord, globe)) {
            force_ui_refresh = true;
        }
        if (model.pending_camera_preset >= 0) {
            if (model.pending_camera_preset == 0) {
                tracked_unit_key.reset();
                if (!net_coord.is_active()) {
                    cam = our::viewport::PlanetaryCameraState{};
                } else {
                    cam.target_altitude_m = 0.0;
                    cam.range_m = 16500000.0;
                    cam.heading_rad = 0.0;
                    cam.tilt_rad = 0.0;
                }
                cam_changed = true;
            } else if (model.pending_camera_preset == 1) {
                tracked_unit_key.reset();
                cam.target_altitude_m = 0.0;
                cam.range_m = 1500000.0;
                cam.tilt_rad = 0.42;
                cam_changed = true;
            } else if (model.pending_camera_preset == 2) {
                tracked_unit_key.reset();
                cam.target_altitude_m = 0.0;
                cam.range_m = 220000.0;
                cam.tilt_rad = 0.92;
                cam_changed = true;
            } else if (model.pending_camera_preset == 3) {
                reset_or_frame_scenario_camera();
            } else if (model.pending_camera_preset == 4) {
                tracked_unit_key.reset();
                if (net_coord.is_active() && net_coord.session_state().initial_camera().has_value()) {
                    const auto& hint = *net_coord.session_state().initial_camera();
                    cam.target_longitude_rad = hint.lon_deg * kDegToRad;
                    cam.target_latitude_rad = hint.lat_deg * kDegToRad;
                    cam.target_altitude_m = hint.alt_m;
                }
                cam.range_m = 18000.0;
                cam.tilt_rad = 0.78;
                cam_changed = true;
            } else if (model.pending_camera_preset == 5 && net_coord.is_active()) {
                if (our::viewport::acquire_next_live_unit_focus(
                        net_coord.session_state().presented_units(),
                        unit_focus_cursor,
                        tracked_unit_key,
                        cam)) {
                    cam_changed = true;
                }
            }
            model.pending_camera_preset = -1;
            force_ui_refresh = true;
        }

        if (std::abs(static_cast<double>(model.max_sse) - globe.maximum_screen_space_error()) > 0.05) {
            globe.set_maximum_screen_space_error(static_cast<double>(model.max_sse));
            force_ui_refresh = true;
        }
        if (std::abs(static_cast<double>(model.sun_lon_deg) - sun.subsolar_longitude_deg) > 0.05 ||
            std::abs(static_cast<double>(model.sun_lat_deg) - sun.subsolar_latitude_deg) > 0.05 ||
            std::abs(model.sun_lux - sun.illuminance_lux) > 50.0f) {
            sun.subsolar_longitude_deg = static_cast<double>(model.sun_lon_deg);
            sun.subsolar_latitude_deg = static_cast<double>(model.sun_lat_deg);
            sun.illuminance_lux = model.sun_lux;
            globe.set_sun_state(sun);
            force_ui_refresh = true;
        }

        if (cam_changed) {
            globe.set_camera_state(cam);
        }
        if (requested_preset != globe.quality_preset()) {
            const auto sw = globe.set_quality_preset(requested_preset, false);
            last_switch_cpu_ms = sw.cpu_apply_ms;
            force_ui_refresh = true;
        }

        if (net_coord.is_active()) {
            net_coord.tick(globe, static_cast<double>(std::clamp(dt, 0.0f, 0.25f)));
            if (tracked_unit_key.has_value()) {
                // Re-anchor camera onto the tracked unit's freshly interpolated `PresentationTime` pose
                // BEFORE `globe.tick_and_update(dt)` so both terrain tiles and entities share one `eye_ecef_`!
                if (our::viewport::update_tracked_unit_camera_anchor(
                        net_coord.session_state().presented_units(),
                        tracked_unit_key,
                        cam)) {
                    globe.set_camera_state(cam);
                    globe.sync_session_entities(net_coord.session_state());
                } else {
                    force_ui_refresh = true;
                }
            }
            if (net_coord.phase() != prev_net_phase) {
                prev_net_phase = net_coord.phase();
                force_ui_refresh = true;
            }
        }
        (void)globe.tick_and_update(dt);

        std::vector<filament::View*> active_views{globe.view()};
        if (show_debug_hud) {
            our::viewport::ViewportUiSummary polled_sum{};
            const bool net_due =
                net_coord.is_active() && net_coord.session_state().poll_throttled_ui_summary(polled_sum);
            const bool offline_due =
                !net_coord.is_active() && (offline_ui_accum_sec >= kOfflineUiRefreshIntervalSec);

            if (force_ui_refresh || net_due || offline_due) {
                const auto* sum_ptr =
                    net_coord.is_active() ? &net_coord.session_state().latest_ui_summary() : nullptr;
                model.sync_globe_telemetry(
                    globe,
                    cam,
                    &net_coord,
                    sum_ptr,
                    1.0f / std::max(1.0e-4f, smooth_dt),
                    smooth_dt * 1000.0f,
                    last_switch_cpu_ms,
                    tracked_unit_key);
                offline_ui_accum_sec = 0.0;
                force_ui_refresh = false;
            }
            hud.update_and_render();
            active_views.push_back(hud.view());
        }

        if (!opts.dump_ppm_path.empty() && opts.max_window_frames > 0 &&
            frame_counter + 1U == opts.max_window_frames) {
            const auto captured = ctx.render_and_capture_rgba8(
                active_views,
                dims.drawable_width,
                dims.drawable_height);
            our::viewport::FilamentContext::write_ppm(captured, opts.dump_ppm_path);
        } else {
            (void)ctx.render_views(active_views);
        }

        ++frame_counter;
        if (opts.max_window_frames > 0 && frame_counter >= opts.max_window_frames) {
            running = false;
        }
    }

    net_coord.shutdown(&globe);
    return 0;
}

int run_windowed_showcase(const CliOptions& opts) {
    const auto mode = (opts.stage == ActiveStage::Calibration15)
        ? our::viewport::SceneMode::Calibration15
        : our::viewport::SceneMode::InstancedField;
    our::viewport::NativeWindowSdl window(
        "OUR 3D Viewport (2.1a.3 - 10k Instanced PBR & CSM + RmlUi)",
        opts.width,
        opts.height);
    auto dims = window.query_dimensions();

    auto ctx = our::viewport::FilamentContext::create_windowed(window.native_swap_chain_handle(), opts.backend);
    our::viewport::PbrShowcaseScene scene(
        ctx,
        dims.drawable_width,
        dims.drawable_height,
        mode,
        opts.instance_count,
        opts.quality);
    our::viewport::RmlUiFilamentBridge hud(
        ctx,
        window.sdl_window(),
        dims.logical_width,
        dims.logical_height,
        dims.drawable_width,
        dims.drawable_height);

    auto cam = our::viewport::OrbitCameraState::default_for_mode(mode);
    our::viewport::SunLightState sun{};
    our::viewport::ViewportHudController model{};
    model.animate_instances = opts.animate_instances;
    model.showcase_sun_elev = sun.elevation_deg;
    model.showcase_sun_azim = sun.azimuth_deg;
    model.showcase_dist_m = static_cast<float>(cam.distance_m);
    model.bind_to_bridge(hud, our::viewport::backend_display_name(ctx.active_backend()));

    bool running = true;
    bool dragging = false;
    bool show_debug_hud = true;
    double last_switch_cpu_ms = 0.0;
    float sim_phase = 0.0f;
    std::uint32_t frame_counter = 0;
    float smooth_dt = 1.0f / 60.0f;
    auto prev_clock = std::chrono::steady_clock::now();

    while (running) {
        auto requested_preset = scene.quality_preset();
        SDL_Event ev{};
        while (SDL_PollEvent(&ev) != 0) {
            bool propagate = true;
            if (show_debug_hud) {
                propagate = hud.process_sdl_event(ev);
            }
            if (ev.type == SDL_QUIT) {
                running = false;
            } else if (ev.type == SDL_KEYDOWN) {
                const auto sym = ev.key.keysym.sym;
                if (sym == SDLK_ESCAPE) {
                    running = false;
                } else if (sym == SDLK_F12) {
                    show_debug_hud = !show_debug_hud;
                    if (!show_debug_hud) {
                        hud.clear_interaction_state();
                    }
                } else if (!(show_debug_hud && hud.wants_capture_keyboard())) {
                    if (sym == SDLK_1) requested_preset = our::viewport::GraphicsQualityPreset::Low;
                    else if (sym == SDLK_2) requested_preset = our::viewport::GraphicsQualityPreset::Medium;
                    else if (sym == SDLK_3) requested_preset = our::viewport::GraphicsQualityPreset::High;
                    else if (sym == SDLK_4) requested_preset = our::viewport::GraphicsQualityPreset::Ultra;
                }
            } else if (ev.type == SDL_WINDOWEVENT &&
                       (ev.window.event == SDL_WINDOWEVENT_SIZE_CHANGED ||
                        ev.window.event == SDL_WINDOWEVENT_RESIZED)) {
                const auto next_dims = window.query_dimensions();
                if (next_dims.drawable_width != dims.drawable_width ||
                    next_dims.drawable_height != dims.drawable_height) {
                    ctx.engine().flushAndWait();
                    ctx.recreate_window_swap_chain(window.native_swap_chain_handle());
                }
                dims = next_dims;
                scene.resize(dims.drawable_width, dims.drawable_height);
                hud.resize(
                    dims.logical_width,
                    dims.logical_height,
                    dims.drawable_width,
                    dims.drawable_height);
            } else if (ev.type == SDL_MOUSEBUTTONDOWN && ev.button.button == SDL_BUTTON_LEFT &&
                       propagate && !(show_debug_hud && hud.wants_capture_mouse())) {
                dragging = true;
            } else if (ev.type == SDL_MOUSEBUTTONUP && ev.button.button == SDL_BUTTON_LEFT) {
                dragging = false;
            } else if (ev.type == SDL_MOUSEMOTION && dragging &&
                       !(show_debug_hud && hud.wants_capture_mouse())) {
                cam.azimuth_rad -= static_cast<double>(ev.motion.xrel) * 0.006;
                cam.elevation_rad = std::clamp(
                    cam.elevation_rad + static_cast<double>(ev.motion.yrel) * 0.006,
                    0.05,
                    1.48);
                scene.update_camera(cam);
            } else if (ev.type == SDL_MOUSEWHEEL && propagate &&
                       !(show_debug_hud && hud.wants_capture_mouse())) {
                const double max_d = (scene.mode() == our::viewport::SceneMode::InstancedField) ? 280.0 : 60.0;
                cam.distance_m = std::clamp(
                    cam.distance_m * std::pow(0.90, static_cast<double>(ev.wheel.preciseY)),
                    3.5,
                    max_d);
                model.showcase_dist_m = static_cast<float>(cam.distance_m);
                scene.update_camera(cam);
            }
        }

        const auto now = std::chrono::steady_clock::now();
        const float dt = std::chrono::duration<float>(now - prev_clock).count();
        prev_clock = now;
        smooth_dt = smooth_dt * 0.90f + std::clamp(dt, 1.0e-4f, 0.25f) * 0.10f;

        if (model.pending_quality >= 0 && model.pending_quality <= 3) {
            requested_preset = static_cast<our::viewport::GraphicsQualityPreset>(model.pending_quality);
            model.pending_quality = -1;
        }
        if (std::abs(model.showcase_sun_elev - sun.elevation_deg) > 0.05f ||
            std::abs(model.showcase_sun_azim - sun.azimuth_deg) > 0.05f) {
            sun.elevation_deg = model.showcase_sun_elev;
            sun.azimuth_deg = model.showcase_sun_azim;
            scene.update_sun_light(sun);
        }
        if (std::abs(static_cast<double>(model.showcase_dist_m) - cam.distance_m) > 0.25) {
            cam.distance_m = static_cast<double>(model.showcase_dist_m);
        }

        if (model.animate_instances && scene.mode() == our::viewport::SceneMode::InstancedField) {
            sim_phase += dt * 2.2f;
            scene.animate_instanced_batches(sim_phase, 16);
        }

        if (requested_preset != scene.quality_preset()) {
            const auto sw = scene.set_quality_preset(requested_preset, false);
            last_switch_cpu_ms = sw.cpu_apply_ms;
        }
        scene.update_camera(cam);

        std::vector<filament::View*> active_views{scene.view()};
        if (show_debug_hud) {
            model.sync_showcase_telemetry(
                scene,
                1.0f / std::max(1.0e-4f, smooth_dt),
                smooth_dt * 1000.0f,
                last_switch_cpu_ms);
            hud.update_and_render();
            active_views.push_back(hud.view());
        }

        if (!opts.dump_ppm_path.empty() && opts.max_window_frames > 0 &&
            frame_counter + 1U == opts.max_window_frames) {
            const auto captured = ctx.render_and_capture_rgba8(
                active_views,
                dims.drawable_width,
                dims.drawable_height);
            our::viewport::FilamentContext::write_ppm(captured, opts.dump_ppm_path);
        } else {
            (void)ctx.render_views(active_views);
        }

        ++frame_counter;
        if (opts.max_window_frames > 0 && frame_counter >= opts.max_window_frames) {
            running = false;
        }
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    try {
        const CliOptions opts = parse_cli(argc, argv);
        if (opts.benchmark_presets) {
            return run_preset_benchmark(opts);
        }
        if (opts.headless_frames > 0) {
            return (opts.stage == ActiveStage::PlanetaryGlobe)
                ? run_headless_globe(opts)
                : run_headless_showcase(opts);
        }
        return (opts.stage == ActiveStage::PlanetaryGlobe)
            ? run_windowed_globe(opts)
            : run_windowed_showcase(opts);
    } catch (const std::exception& ex) {
        std::cerr << "our-viewport fatal error: " << ex.what() << '\n';
        return 1;
    }
}
