#include "cesium_tiles_bridge.hpp"
#include "filament_context.hpp"
#include "native_window_sdl.hpp"
#include "pbr_showcase_scene.hpp"
#include "planetary_globe_scene.hpp"
#include "quality_preset.hpp"
#include "rmlui_filament_bridge.hpp"

#include <RmlUi/Core/DataModelHandle.h>
#include <RmlUi/Core/Variant.h>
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
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

enum class ActiveStage : std::uint8_t {
    PlanetaryGlobe = 0,
    InstancedField = 1,
    Calibration15 = 2,
};

struct CliOptions {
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
            opts.headless_frames = static_cast<std::uint32_t>(std::stoul(std::string(require_next("--headless-frames"))));
        } else if (arg == "--max-frames") {
            opts.max_window_frames = static_cast<std::uint32_t>(std::stoul(std::string(require_next("--max-frames"))));
        } else if (arg == "--dump-ppm") {
            opts.dump_ppm_path = std::filesystem::path(require_next("--dump-ppm"));
        } else if (arg == "--help" || arg == "-h") {
            std::cout
                << "Usage: our-viewport [--width W] [--height H] [--backend default|metal|vulkan|opengl]\n"
                << "                    [--scene globe|instanced|calibration] [--quality low|medium|high|ultra]\n"
                << "                    [--tileset-url <url|path>] [--ion-asset <id> --ion-token <tok>] [--max-sse <px>]\n"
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
    return opts;
}

std::string fmt_fixed(double v, int precision) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(precision) << v;
    return ss.str();
}

/// Reactive RmlUi `DataModel` controller unifying Engine `F12` Diagnostics across both
/// Planetary Globe (`2.1a.2`) and Instanced CSM Showcase (`2.1a.1`) stages.
struct DiagnosticsModelController {
    Rml::DataModelHandle handle{};

    bool is_globe_mode = true;
    bool is_instanced_mode = false;
    bool has_load_error = false;
    int quality_index = 2;

    std::string backend_name = "Metal";
    std::string frame_summary = "16.7 ms | 60.0 FPS";
    std::string wgs84_summary = "-";
    std::string tiles_summary = "-";
    std::string stream_summary = "-";
    std::string instances_summary = "-";
    std::string pipeline_summary = "-";
    std::string load_error_text;

    float max_sse = 16.0f;
    float sun_lon_deg = 128.0f;
    float sun_lat_deg = 18.0f;
    float sun_lux = 115000.0f;

    bool animate_instances = true;
    float showcase_sun_elev = 38.0f;
    float showcase_sun_azim = -40.0f;
    float showcase_dist_m = 82.0f;

    std::string max_sse_text = "16.0";
    std::string sun_lon_text = "128";
    std::string sun_lat_text = "18.0";
    std::string sun_lux_text = "115k";
    std::string showcase_elev_text = "38";
    std::string showcase_azim_text = "-40";
    std::string showcase_dist_text = "82";

    int pending_quality = -1;
    int pending_camera_preset = -1;

    void bind_to_bridge(our::viewport::RmlUiFilamentBridge& hud, const std::string& active_backend) {
        backend_name = active_backend;
        auto ctor = hud.create_data_model("diagnostics");

        ctor.Bind("is_globe_mode", &is_globe_mode);
        ctor.Bind("is_instanced_mode", &is_instanced_mode);
        ctor.Bind("has_load_error", &has_load_error);
        ctor.Bind("quality_index", &quality_index);

        ctor.Bind("backend_name", &backend_name);
        ctor.Bind("frame_summary", &frame_summary);
        ctor.Bind("wgs84_summary", &wgs84_summary);
        ctor.Bind("tiles_summary", &tiles_summary);
        ctor.Bind("stream_summary", &stream_summary);
        ctor.Bind("instances_summary", &instances_summary);
        ctor.Bind("pipeline_summary", &pipeline_summary);
        ctor.Bind("load_error_text", &load_error_text);

        ctor.Bind("max_sse", &max_sse);
        ctor.Bind("sun_lon_deg", &sun_lon_deg);
        ctor.Bind("sun_lat_deg", &sun_lat_deg);
        ctor.Bind("sun_lux", &sun_lux);

        ctor.Bind("animate_instances", &animate_instances);
        ctor.Bind("showcase_sun_elev", &showcase_sun_elev);
        ctor.Bind("showcase_sun_azim", &showcase_sun_azim);
        ctor.Bind("showcase_dist_m", &showcase_dist_m);

        ctor.Bind("max_sse_text", &max_sse_text);
        ctor.Bind("sun_lon_text", &sun_lon_text);
        ctor.Bind("sun_lat_text", &sun_lat_text);
        ctor.Bind("sun_lux_text", &sun_lux_text);
        ctor.Bind("showcase_elev_text", &showcase_elev_text);
        ctor.Bind("showcase_azim_text", &showcase_azim_text);
        ctor.Bind("showcase_dist_text", &showcase_dist_text);

        ctor.BindEventCallback(
            "set_quality",
            [this](Rml::DataModelHandle /*h*/, Rml::Event& /*ev*/, const Rml::VariantList& args) {
                if (!args.empty()) {
                    pending_quality = args[0].Get<int>(2);
                }
            });

        ctor.BindEventCallback(
            "fly_preset",
            [this](Rml::DataModelHandle /*h*/, Rml::Event& /*ev*/, const Rml::VariantList& args) {
                if (!args.empty()) {
                    pending_camera_preset = args[0].Get<int>(0);
                }
            });

        handle = ctor.GetModelHandle();
        (void)hud.load_and_show_document("diagnostics.rml");
    }

    void sync_globe_telemetry(
        const our::viewport::PlanetaryGlobeScene& globe,
        const our::viewport::PlanetaryCameraState& cam,
        float smooth_fps,
        float smooth_ms,
        double last_switch_cpu_ms) {
        const auto& stats = globe.last_tileset_stats();
        const auto& qspec = our::viewport::get_quality_preset_spec(globe.quality_preset());

        is_globe_mode = true;
        is_instanced_mode = false;
        quality_index = static_cast<int>(globe.quality_preset());
        frame_summary = fmt_fixed(smooth_ms, 2) + " ms | " + fmt_fixed(smooth_fps, 1) + " FPS";
        wgs84_summary =
            fmt_fixed(cam.target_longitude_rad * kRadToDeg, 2) + " E, " +
            fmt_fixed(cam.target_latitude_rad * kRadToDeg, 2) + " N | " +
            fmt_fixed(globe.camera_ellipsoidal_height_m() / 1000.0, 1) + " km";
        tiles_summary =
            std::to_string(stats.tiles_rendered) + " 繪製 / " +
            std::to_string(stats.tiles_visited) + " 遍歷 / 深度 " +
            std::to_string(stats.max_depth_visited);
        stream_summary =
            fmt_fixed(stats.load_progress_pct, 0) + "% | 快取 " +
            std::to_string(stats.tiles_loaded_in_cache) + " (" +
            fmt_fixed(static_cast<double>(stats.total_data_bytes) / (1024.0 * 1024.0), 2) + " MB) | GPU " +
            std::to_string(globe.active_gpu_tile_count());
        pipeline_summary =
            "MSAA " + std::to_string(qspec.msaa_samples) + "x | SSE " +
            fmt_fixed(globe.maximum_screen_space_error(), 1) + " | 切換 " +
            fmt_fixed(last_switch_cpu_ms, 3) + " ms";

        has_load_error = (stats.load_error_count > 0);
        if (has_load_error) {
            load_error_text =
                "3D Tiles 載入異常 (" + std::to_string(stats.load_error_count) + "): " + stats.last_load_error;
        }

        max_sse_text = fmt_fixed(max_sse, 1);
        sun_lon_text = fmt_fixed(sun_lon_deg, 0);
        sun_lat_text = fmt_fixed(sun_lat_deg, 1);
        sun_lux_text = fmt_fixed(sun_lux / 1000.0f, 0) + "k";

        handle.DirtyAllVariables();
    }

    void sync_showcase_telemetry(
        const our::viewport::PbrShowcaseScene& scene,
        float smooth_fps,
        float smooth_ms,
        double last_switch_cpu_ms) {
        const auto& qspec = our::viewport::get_quality_preset_spec(scene.quality_preset());

        is_globe_mode = false;
        is_instanced_mode = (scene.mode() == our::viewport::SceneMode::InstancedField);
        has_load_error = false;
        quality_index = static_cast<int>(scene.quality_preset());
        frame_summary = fmt_fixed(smooth_ms, 2) + " ms | " + fmt_fixed(smooth_fps, 1) + " FPS";
        instances_summary =
            std::to_string(scene.total_instance_count()) + " 實例 (" +
            std::to_string(scene.instanced_batch_count()) + " GPU 批次, cap=" +
            std::to_string(scene.max_hw_auto_instances()) + ")";
        pipeline_summary =
            "CSM " + std::to_string(qspec.csm_cascades) + "x" +
            std::to_string(qspec.shadow_map_size) + " | MSAA " +
            std::to_string(qspec.msaa_samples) + "x | 切換 " +
            fmt_fixed(last_switch_cpu_ms, 3) + " ms";

        showcase_elev_text = fmt_fixed(showcase_sun_elev, 0);
        showcase_azim_text = fmt_fixed(showcase_sun_azim, 0);
        showcase_dist_text = fmt_fixed(showcase_dist_m, 0);

        handle.DirtyAllVariables();
    }
};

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
    our::viewport::RmlUiFilamentBridge hud(ctx, nullptr, opts.width, opts.height, opts.width, opts.height);

    auto cam = globe.camera_state();
    const auto sun = globe.sun_state();
    DiagnosticsModelController model{};
    model.max_sse = static_cast<float>(globe.maximum_screen_space_error());
    model.sun_lon_deg = static_cast<float>(sun.subsolar_longitude_deg);
    model.sun_lat_deg = static_cast<float>(sun.subsolar_latitude_deg);
    model.sun_lux = sun.illuminance_lux;
    model.bind_to_bridge(hud, our::viewport::backend_display_name(ctx.active_backend()));

    const std::vector<filament::View*> views{globe.view(), hud.view()};
    for (std::uint32_t f = 0; f + 1U < opts.headless_frames; ++f) {
        const auto stats = globe.tick_and_update(1.0f / 60.0f);
        if (stats.tiles_rendered == 0 || stats.load_progress_pct < 100.0f) {
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        model.sync_globe_telemetry(globe, cam, 60.0f, 16.67f, 0.0);
        hud.update_and_render();
        (void)ctx.render_views(views);
    }

    const auto final_stats = globe.tick_and_update(1.0f / 60.0f);
    model.sync_globe_telemetry(globe, cam, 60.0f, 16.67f, 0.0);
    hud.update_and_render();
    const auto captured = ctx.render_and_capture_rgba8(views, opts.width, opts.height);

    if (!opts.dump_ppm_path.empty()) {
        our::viewport::FilamentContext::write_ppm(captured, opts.dump_ppm_path);
    }
    std::cout << "Headless globe render complete (" << captured.width << "x" << captured.height
              << ", backend=" << our::viewport::backend_display_name(ctx.active_backend())
              << ", tiles_rendered=" << final_stats.tiles_rendered
              << ", load_progress=" << std::fixed << std::setprecision(1) << final_stats.load_progress_pct << "%"
              << ", quality=" << our::viewport::quality_preset_name(globe.quality_preset())
              << ", rmlui_draws=" << hud.draw_call_count() << ")\n";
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
    DiagnosticsModelController model{};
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
    our::viewport::NativeWindowSdl window(
        "OUR 3D Viewport (2.1a.3 - WGS84 3D Tiles 1.1 + Filament PBR + RmlUi)",
        opts.width,
        opts.height);
    auto dims = window.query_dimensions();

    auto ctx = our::viewport::FilamentContext::create_windowed(window.native_swap_chain_handle(), opts.backend);
    our::viewport::PlanetaryGlobeScene globe(
        ctx,
        dims.drawable_width,
        dims.drawable_height,
        tileset_cfg,
        opts.quality);
    our::viewport::RmlUiFilamentBridge hud(
        ctx,
        window.sdl_window(),
        dims.logical_width,
        dims.logical_height,
        dims.drawable_width,
        dims.drawable_height);

    auto cam = globe.camera_state();
    auto sun = globe.sun_state();
    DiagnosticsModelController model{};
    model.max_sse = static_cast<float>(globe.maximum_screen_space_error());
    model.sun_lon_deg = static_cast<float>(sun.subsolar_longitude_deg);
    model.sun_lat_deg = static_cast<float>(sun.subsolar_latitude_deg);
    model.sun_lux = sun.illuminance_lux;
    model.bind_to_bridge(hud, our::viewport::backend_display_name(ctx.active_backend()));

    bool running = true;
    bool left_dragging = false;
    bool right_dragging = false;
    bool show_debug_hud = true;
    double last_switch_cpu_ms = 0.0;
    std::uint32_t frame_counter = 0;
    float smooth_dt = 1.0f / 60.0f;
    auto prev_clock = std::chrono::steady_clock::now();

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
                    }
                } else if (!(show_debug_hud && hud.wants_capture_keyboard())) {
                    if (sym == SDLK_1) requested_preset = our::viewport::GraphicsQualityPreset::Low;
                    else if (sym == SDLK_2) requested_preset = our::viewport::GraphicsQualityPreset::Medium;
                    else if (sym == SDLK_3) requested_preset = our::viewport::GraphicsQualityPreset::High;
                    else if (sym == SDLK_4) requested_preset = our::viewport::GraphicsQualityPreset::Ultra;
                    else if (sym == SDLK_r) {
                        cam = our::viewport::PlanetaryCameraState{};
                        cam_changed = true;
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
                    cam.heading_rad += static_cast<double>(ev.motion.xrel) * 0.005;
                    cam.tilt_rad = std::clamp(
                        cam.tilt_rad - static_cast<double>(ev.motion.yrel) * 0.004,
                        0.0,
                        1.32);
                } else {
                    const double alt_scale =
                        std::clamp(cam.range_m / our::viewport::kWgs84SemiMajorMeters, 0.00008, 1.35);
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
                    250.0,
                    28000000.0);
                cam_changed = true;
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
        if (model.pending_camera_preset >= 0) {
            if (model.pending_camera_preset == 0) {
                cam = our::viewport::PlanetaryCameraState{};
            } else if (model.pending_camera_preset == 1) {
                cam.target_longitude_rad = 114.0 * kDegToRad;
                cam.target_latitude_rad = 24.0 * kDegToRad;
                cam.range_m = 1500000.0;
                cam.tilt_rad = 0.42;
            } else if (model.pending_camera_preset == 2) {
                cam.target_longitude_rad = 118.0 * kDegToRad;
                cam.target_latitude_rad = 25.0 * kDegToRad;
                cam.range_m = 260000.0;
                cam.tilt_rad = 0.92;
            }
            model.pending_camera_preset = -1;
            cam_changed = true;
        }

        if (std::abs(static_cast<double>(model.max_sse) - globe.maximum_screen_space_error()) > 0.05) {
            globe.set_maximum_screen_space_error(static_cast<double>(model.max_sse));
        }
        if (std::abs(static_cast<double>(model.sun_lon_deg) - sun.subsolar_longitude_deg) > 0.05 ||
            std::abs(static_cast<double>(model.sun_lat_deg) - sun.subsolar_latitude_deg) > 0.05 ||
            std::abs(model.sun_lux - sun.illuminance_lux) > 50.0f) {
            sun.subsolar_longitude_deg = static_cast<double>(model.sun_lon_deg);
            sun.subsolar_latitude_deg = static_cast<double>(model.sun_lat_deg);
            sun.illuminance_lux = model.sun_lux;
            globe.set_sun_state(sun);
        }

        if (cam_changed) {
            globe.set_camera_state(cam);
        }
        if (requested_preset != globe.quality_preset()) {
            const auto sw = globe.set_quality_preset(requested_preset, false);
            last_switch_cpu_ms = sw.cpu_apply_ms;
        }

        (void)globe.tick_and_update(dt);

        std::vector<filament::View*> active_views{globe.view()};
        if (show_debug_hud) {
            model.sync_globe_telemetry(
                globe,
                cam,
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
    DiagnosticsModelController model{};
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
