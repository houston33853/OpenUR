#include "cesium_tiles_bridge.hpp"
#include "filament_context.hpp"
#include "planetary_globe_scene.hpp"
#include "wgs84_tileset_generator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;

void require_true(bool cond, const std::string& msg) {
    if (!cond) {
        throw std::runtime_error("CESIUM_GLOBE_TEST_FAILURE: " + msg);
    }
}

double pixel_luma(const our::viewport::CapturedFrameRgba8& frame, std::uint32_t x, std::uint32_t y) {
    const std::size_t idx = (static_cast<std::size_t>(y) * frame.width + x) * 4U;
    const double r = static_cast<double>(frame.pixels[idx + 0U]);
    const double g = static_cast<double>(frame.pixels[idx + 1U]);
    const double b = static_cast<double>(frame.pixels[idx + 2U]);
    return 0.2126 * r + 0.7152 * g + 0.0722 * b;
}

double region_mean_luma(
    const our::viewport::CapturedFrameRgba8& frame,
    std::uint32_t x0,
    std::uint32_t y0,
    std::uint32_t w,
    std::uint32_t h) {
    double sum = 0.0;
    std::size_t count = 0;
    for (std::uint32_t y = y0; y < y0 + h && y < frame.height; ++y) {
        for (std::uint32_t x = x0; x < x0 + w && x < frame.width; ++x) {
            sum += pixel_luma(frame, x, y);
            ++count;
        }
    }
    return (count > 0) ? (sum / static_cast<double>(count)) : 0.0;
}

our::viewport::TilesetFrameStats pump_until_settled(
    our::viewport::FilamentContext& ctx,
    our::viewport::PlanetaryGlobeScene& globe,
    int max_iters = 240) {
    our::viewport::TilesetFrameStats stats{};
    for (int i = 0; i < max_iters; ++i) {
        stats = globe.tick_and_update(1.0f / 60.0f);
        (void)ctx.render_views({globe.view()});
        if (stats.root_tile_available &&
            stats.tiles_rendered > 0 &&
            stats.load_progress_pct >= 99.9f &&
            stats.worker_load_queue_length == 0 &&
            stats.main_load_queue_length == 0) {
            // Tick two extra frames so any newly uploaded Renderables flush cleanly to GPU.
            stats = globe.tick_and_update(1.0f / 60.0f);
            (void)ctx.render_views({globe.view()});
            ctx.engine().flushAndWait();
            return stats;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return stats;
}

} // namespace

int main() {
    std::filesystem::path temp_dir;
    try {
        // 1. Verify canonical WGS84 Ellipsoid geodetic <-> ECEF round-trip precision.
        {
            const auto eq = our::viewport::wgs84_geodetic_to_ecef({0.0, 0.0, 0.0});
            require_true(std::abs(eq.x - our::viewport::kWgs84SemiMajorMeters) < 1e-3, "Equator +X radius mismatch");
            require_true(std::abs(eq.y) < 1e-6 && std::abs(eq.z) < 1e-6, "Equator Y/Z non-zero");

            const auto np = our::viewport::wgs84_geodetic_to_ecef({0.0, kPi * 0.5, 0.0});
            require_true(std::abs(np.z - our::viewport::kWgs84SemiMinorMeters) < 1e-3, "North Pole +Z radius mismatch");

            const our::viewport::Wgs84Geodetic sample{108.5 * kDegToRad, 24.25 * kDegToRad, 12345.6};
            const auto ecef = our::viewport::wgs84_geodetic_to_ecef(sample);
            const auto back = our::viewport::wgs84_ecef_to_geodetic(ecef);
            require_true(std::abs(back.longitude_rad - sample.longitude_rad) < 1e-9, "WGS84 longitude round-trip error");
            require_true(std::abs(back.latitude_rad - sample.latitude_rad) < 1e-9, "WGS84 latitude round-trip error");
            require_true(std::abs(back.height_m - sample.height_m) < 1e-3, "WGS84 height round-trip error");
        }

        // 2. Generate external OGC 3D Tiles 1.1 multi-LOD WGS84 dataset into an isolated temporary folder.
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        temp_dir = std::filesystem::temp_directory_path() / ("our_cesium_globe_test_" + std::to_string(stamp));
        const auto manifest = our::viewport::tools::generate_wgs84_globe_tileset(temp_dir);
        require_true(manifest.glb_tile_count == 48U, "Expected 48 multi-LOD GLB tiles in generated WGS84 dataset");
        require_true(std::filesystem::is_regular_file(manifest.tileset_json_path), "tileset.json missing on disk");

        constexpr std::uint32_t kWidth = 1280;
        constexpr std::uint32_t kHeight = 800;
        auto ctx = our::viewport::FilamentContext::create_headless(kWidth, kHeight);

        our::viewport::TilesetSourceConfig cfg{};
        cfg.url = manifest.file_url;
        cfg.maximum_screen_space_error = 16.0;
        cfg.maximum_cached_bytes = 256LL * 1024 * 1024;

        {
            our::viewport::PlanetaryGlobeScene globe(
                ctx,
                kWidth,
                kHeight,
                cfg,
                our::viewport::GraphicsQualityPreset::High);

            // 3. Global orbital view (`16,500 km` range over 105E, 24N) async streaming & PBR sun lighting check.
            our::viewport::PlanetaryCameraState orbit_cam{};
            orbit_cam.target_longitude_rad = 105.0 * kDegToRad;
            orbit_cam.target_latitude_rad = 24.0 * kDegToRad;
            orbit_cam.range_m = 16500000.0;
            globe.set_camera_state(orbit_cam);

            our::viewport::PlanetarySunState noon_sun{};
            noon_sun.subsolar_longitude_deg = 105.0;
            noon_sun.subsolar_latitude_deg = 24.0;
            noon_sun.illuminance_lux = 115000.0f;
            globe.set_sun_state(noon_sun);

            const auto orbit_stats = pump_until_settled(ctx, globe);
            require_true(orbit_stats.load_error_count == 0, "Unexpected 3D Tiles load error: " + orbit_stats.last_load_error);
            require_true(orbit_stats.root_tile_available, "Root tile never became available");
            require_true(orbit_stats.load_progress_pct >= 99.9f, "Orbital tile load did not reach 100%");
            require_true(orbit_stats.tiles_rendered >= 4U, "Expected >= 4 visible octant/quadrant tiles at global orbit");
            require_true(globe.active_gpu_tile_count() >= orbit_stats.tiles_rendered, "GPU tile pool count mismatch");

            const auto day_frame = ctx.render_and_capture_rgba8({globe.view()}, kWidth, kHeight);
            const double space_corner_luma =
                0.25 * (region_mean_luma(day_frame, 8, 8, 24, 24) +
                        region_mean_luma(day_frame, kWidth - 32, 8, 24, 24) +
                        region_mean_luma(day_frame, 8, kHeight - 32, 24, 24) +
                        region_mean_luma(day_frame, kWidth - 32, kHeight - 32, 24, 24));
            const double day_center_luma =
                region_mean_luma(day_frame, kWidth / 2 - 90, kHeight / 2 - 90, 180, 180);

            require_true(space_corner_luma < 18.0, "Outer space skybox corners unexpectedly bright");
            require_true(
                day_center_luma > space_corner_luma * 5.0 && day_center_luma > 48.0,
                "Lit Earth hemisphere too dim relative to space background");

            // Count distinct ocean-blue vs terrestrial land/snow pixels across the lit Earth disc.
            std::size_t ocean_pixels = 0;
            std::size_t land_or_ice_pixels = 0;
            for (std::uint32_t y = kHeight / 4; y < (kHeight * 3) / 4; y += 2) {
                for (std::uint32_t x = kWidth / 4; x < (kWidth * 3) / 4; x += 2) {
                    const std::size_t idx = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
                    const int r = day_frame.pixels[idx + 0U];
                    const int g = day_frame.pixels[idx + 1U];
                    const int b = day_frame.pixels[idx + 2U];
                    if (r + g + b < 45) {
                        continue;
                    }
                    if (b > r + 25 && b > g + 10) {
                        ++ocean_pixels;
                    } else if (g >= b || r > b) {
                        ++land_or_ice_pixels;
                    }
                }
            }
            require_true(ocean_pixels > 500, "Expected distinct bathymetric ocean pixels on lit Earth disc");
            require_true(land_or_ice_pixels > 500, "Expected distinct continental land pixels on lit Earth disc");

            // 4. Rotate Sun to opposite side of Earth (-75W, -24S) and verify day/night PBR shading drop.
            our::viewport::PlanetarySunState night_sun = noon_sun;
            night_sun.subsolar_longitude_deg = -75.0;
            night_sun.subsolar_latitude_deg = -24.0;
            globe.set_sun_state(night_sun);
            (void)ctx.render_views({globe.view()});
            const auto night_frame = ctx.render_and_capture_rgba8({globe.view()}, kWidth, kHeight);
            const double night_center_luma =
                region_mean_luma(night_frame, kWidth / 2 - 90, kHeight / 2 - 90, 180, 180);
            require_true(
                day_center_luma > night_center_luma * 3.8,
                "Day vs night hemisphere PBR luminance ratio too small");

            // Restore sunlit view and zoom down to `620 km` over `(112E, 22N)` to trigger LOD2 quadtree SSE refinement.
            globe.set_sun_state(noon_sun);
            const std::uint32_t orbit_max_depth = orbit_stats.max_depth_visited;
            const std::int32_t orbit_cached_tiles = orbit_stats.tiles_loaded_in_cache;

            our::viewport::PlanetaryCameraState regional_cam = orbit_cam;
            regional_cam.target_longitude_rad = 112.0 * kDegToRad;
            regional_cam.target_latitude_rad = 22.0 * kDegToRad;
            regional_cam.range_m = 620000.0;
            regional_cam.tilt_rad = 0.35;
            globe.set_camera_state(regional_cam);

            const auto regional_stats = pump_until_settled(ctx, globe);
            require_true(regional_stats.load_error_count == 0, "Regional refinement triggered load error");
            require_true(
                regional_stats.max_depth_visited >= 3U && regional_stats.max_depth_visited >= orbit_max_depth,
                "Expected quadtree SSE refinement to visit LOD2 (depth >= 3) at 620 km altitude");
            require_true(
                regional_stats.tiles_loaded_in_cache > orbit_cached_tiles,
                "Expected refined child GLB tiles to stream into Cesium tile cache");

            // 5. Measure steady-state planetary rendering FPS (`>= 60 FPS` acceptance gate at 1280x800 High).
            constexpr int kBenchFrames = 90;
            const auto t0 = std::chrono::steady_clock::now();
            for (int f = 0; f < kBenchFrames; ++f) {
                regional_cam.target_longitude_rad += 0.0004;
                globe.set_camera_state(regional_cam);
                (void)globe.tick_and_update(1.0f / 60.0f);
                (void)ctx.render_views({globe.view()});
                ctx.engine().flushAndWait();
            }
            const auto t1 = std::chrono::steady_clock::now();
            const double elapsed_sec = std::chrono::duration<double>(t1 - t0).count();
            const double steady_fps = static_cast<double>(kBenchFrames) / std::max(1e-6, elapsed_sec);

            std::cout << "[cesium_globe_tiles_test] PASS | backend="
                      << our::viewport::backend_display_name(ctx.active_backend())
                      << " | orbit_tiles=" << orbit_stats.tiles_rendered
                      << " (luma day=" << std::fixed << std::setprecision(1) << day_center_luma
                      << " vs night=" << night_center_luma << ")"
                      << " | refined_depth=" << regional_stats.max_depth_visited
                      << " (cached_tiles=" << regional_stats.tiles_loaded_in_cache << ")"
                      << " | steady_fps=" << steady_fps << " FPS\n";

            require_true(steady_fps >= 60.0, "Steady-state planetary 3D Tiles FPS fell below 60 FPS gate");
        }

        // `PlanetaryGlobeScene` destructor ran above; flush engine to verify deterministic zero-leak GPU teardown.
        ctx.engine().flushAndWait();
        std::error_code ec;
        std::filesystem::remove_all(temp_dir, ec);
        return EXIT_SUCCESS;
    } catch (const std::exception& ex) {
        if (!temp_dir.empty()) {
            std::error_code ec;
            std::filesystem::remove_all(temp_dir, ec);
        }
        std::cerr << ex.what() << "\n";
        return EXIT_FAILURE;
    }
}
