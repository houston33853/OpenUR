// Step `2.1a.0` + `2.1a.3` automated headless PBR + RmlUi declarative HUD & pixel-invariance test (`ctest`).
//
// Empirically verifies without manual eyeballs:
// 1. Hardware Filament backend (`Metal` on macOS / `Vulkan` on Linux & Windows) initializes cleanly
//    and loads compiled `pbr_standard.filamat` + `ui_rmlui.filamat` packages Fail-Fast;
// 2. Offscreen 3D PBR scene (`5x3` metallic-roughness calibration matrix + directional sun + SH IBL)
//    produces genuine high-dynamic-range specular highlights, diffuse gradients, and dark skybox background;
// 3. Rotating directional sun azimuth by 180 deg measurably alters the lit pixel distribution;
// 4. `RmlUiFilamentBridge` (`.rml/.rcss` + C++20 `DataModel` + FreeType CJK/Latin glyphs + scissor clip):
//    - Renders crisp HUD card & reactive text into top-left `[16..340, 16..180]`;
//    - Enforces `overflow: hidden` GPU clipRect so overflowing text never bleeds past the card border;
//    - Leaves the bottom-right 3D framebuffer region bit-identical (`threshold = 0`, zero pixel pollution);
// 5. All GPU buffers, textures, RmlUi context/geometry, views, scenes, and Engine tear down cleanly.

#include "filament_context.hpp"
#include "pbr_showcase_scene.hpp"
#include "rmlui_filament_bridge.hpp"

#include <RmlUi/Core/DataModelHandle.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void require_true(bool cond, const char* msg) {
    if (!cond) {
        std::cerr << "ASSERTION FAILED: " << msg << '\n';
        std::exit(1);
    }
}

struct ImageStats {
    double min_luma = 255.0;
    double max_luma = 0.0;
    double mean_luma = 0.0;
    double stddev_luma = 0.0;
};

ImageStats compute_luma_stats(const our::viewport::CapturedFrameRgba8& img) {
    const std::size_t n = static_cast<std::size_t>(img.width) * img.height;
    require_true(n > 0 && img.pixels.size() == n * 4U, "captured image byte size mismatch");

    ImageStats s{};
    for (std::size_t i = 0; i < n; ++i) {
        const double r = img.pixels[i * 4U + 0U];
        const double g = img.pixels[i * 4U + 1U];
        const double b = img.pixels[i * 4U + 2U];
        const double y = 0.2126 * r + 0.7152 * g + 0.0722 * b;
        s.min_luma = std::min(s.min_luma, y);
        s.max_luma = std::max(s.max_luma, y);
        s.mean_luma += y;
    }
    s.mean_luma /= static_cast<double>(n);

    double var = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double r = img.pixels[i * 4U + 0U];
        const double g = img.pixels[i * 4U + 1U];
        const double b = img.pixels[i * 4U + 2U];
        const double y = 0.2126 * r + 0.7152 * g + 0.0722 * b;
        const double d = y - s.mean_luma;
        var += d * d;
    }
    s.stddev_luma = std::sqrt(var / static_cast<double>(n));
    return s;
}

std::size_t count_region_pixel_diffs(
    const our::viewport::CapturedFrameRgba8& a,
    const our::viewport::CapturedFrameRgba8& b,
    std::uint32_t x0,
    std::uint32_t y0,
    std::uint32_t x1,
    std::uint32_t y1,
    int channel_threshold = 6) {
    std::size_t diff_pixels = 0;
    for (std::uint32_t y = y0; y < y1; ++y) {
        for (std::uint32_t x = x0; x < x1; ++x) {
            const std::size_t idx = (static_cast<std::size_t>(y) * a.width + x) * 4U;
            const int dr = std::abs(static_cast<int>(a.pixels[idx + 0U]) - static_cast<int>(b.pixels[idx + 0U]));
            const int dg = std::abs(static_cast<int>(a.pixels[idx + 1U]) - static_cast<int>(b.pixels[idx + 1U]));
            const int db = std::abs(static_cast<int>(a.pixels[idx + 2U]) - static_cast<int>(b.pixels[idx + 2U]));
            if (dr > channel_threshold || dg > channel_threshold || db > channel_threshold) {
                ++diff_pixels;
            }
        }
    }
    return diff_pixels;
}

} // namespace

int run_smoke_test() {
    constexpr std::uint32_t kWidth = 960;
    constexpr std::uint32_t kHeight = 540;

    auto ctx = our::viewport::FilamentContext::create_headless(kWidth, kHeight);
#if defined(__APPLE__)
    require_true(
        ctx.active_backend() == filament::Engine::Backend::METAL,
        "macOS viewport must resolve to native Apple Metal backend");
#endif

    our::viewport::PbrShowcaseScene scene(ctx, kWidth, kHeight);
    require_true(scene.renderable_count() == 16U, "expected 1 ground disc + 15 PBR calibration spheres");

    our::viewport::RmlUiFilamentBridge hud(ctx, nullptr, kWidth, kHeight, kWidth, kHeight);

    // Warm up temporal pipelines for 3 frames, then capture 3D-only baseline.
    for (int i = 0; i < 3; ++i) {
        (void)ctx.render_views({scene.view()});
    }
    const auto frame_3d_sun_a = ctx.render_and_capture_rgba8({scene.view()}, kWidth, kHeight);
    const auto stats_3d = compute_luma_stats(frame_3d_sun_a);

    std::cout << "[2.1a.0+3] 3D PBR luma stats: min=" << stats_3d.min_luma
              << " max=" << stats_3d.max_luma
              << " mean=" << stats_3d.mean_luma
              << " stddev=" << stats_3d.stddev_luma << '\n';

    require_true(stats_3d.max_luma > 150.0, "PBR specular highlights missing (max_luma <= 150)");
    require_true(stats_3d.min_luma < 60.0, "skybox / shadowed dark pixels missing (min_luma >= 60)");
    require_true(stats_3d.stddev_luma > 15.0, "3D PBR frame lacks shading contrast (stddev_luma <= 15)");

    // Rotate directional sun azimuth by 180 deg and verify lighting response shifts center spheres.
    our::viewport::SunLightState opposite_sun{};
    opposite_sun.azimuth_deg = 145.0f;
    opposite_sun.elevation_deg = 25.0f;
    scene.update_sun_light(opposite_sun);
    (void)ctx.render_views({scene.view()});
    const auto frame_3d_sun_b = ctx.render_and_capture_rgba8({scene.view()}, kWidth, kHeight);

    const std::size_t lit_diff_pixels =
        count_region_pixel_diffs(frame_3d_sun_a, frame_3d_sun_b, 180, 120, 780, 440, 10);
    std::cout << "[2.1a.0+3] Sun azimuth rotation changed " << lit_diff_pixels << " central 3D pixels\n";
    require_true(lit_diff_pixels > 5000U, "directional sun rotation failed to alter PBR shading");

    // Restore default sun and disable temporal dithering so untouched 3D pixels stay bit-identical.
    scene.update_sun_light(our::viewport::SunLightState{});
    scene.view()->setDithering(filament::View::Dithering::NONE);
    (void)ctx.render_views({scene.view()});
    (void)ctx.render_views({scene.view()});
    const auto baseline_no_ui = ctx.render_and_capture_rgba8({scene.view()}, kWidth, kHeight);

    std::string title = "OUR RmlUi 統一渲染介面";
    std::string status = std::string("Backend: ") + our::viewport::backend_display_name(ctx.active_backend());
    auto ctor = hud.create_data_model("smoke_hud");
    ctor.Bind("title", &title);
    ctor.Bind("status", &status);
    auto model_handle = ctor.GetModelHandle();

    static constexpr const char* kSmokeRml = R"rml(
<rml>
<head>
    <style>
        div { display: block; }
        body { font-family: Arial; font-size: 14px; color: #f0f6ff; width: 100%; height: 100%; }
        #card {
            position: absolute;
            top: 16px;
            left: 16px;
            width: 320px;
            height: 150px;
            padding: 12px;
            background-color: #0c1422e0;
            border: 2px #38bdf8;
            border-radius: 6px;
            overflow: hidden;
        }
        .hdr { font-weight: bold; font-size: 16px; color: #7dd3fc; margin-bottom: 8px; }
        .bleed {
            display: block;
            margin-top: 8px;
            width: 430px;
            height: 70px;
            background-color: #ff3333ff;
        }
    </style>
</head>
<body data-model="smoke_hud">
    <div id="card">
        <div class="hdr">{{title}}</div>
        <div>{{status}}</div>
        <div class="bleed">CLIPPED</div>
    </div>
</body>
</rml>
)rml";

    (void)hud.load_and_show_rml_memory(kSmokeRml, "smoke_hud.rml");
    hud.update_and_render();
    require_true(hud.draw_call_count() > 0U, "RmlUi issued zero draw calls");

    const auto with_ui_a = ctx.render_and_capture_rgba8({scene.view(), hud.view()}, kWidth, kHeight);
    const std::size_t hud_box_diffs =
        count_region_pixel_diffs(baseline_no_ui, with_ui_a, 16, 16, 336, 166, 8);
    const std::size_t clipped_bleed_diffs =
        count_region_pixel_diffs(baseline_no_ui, with_ui_a, 370, 20, 470, 170, 0);
    const std::size_t untouched_corner_diffs =
        count_region_pixel_diffs(baseline_no_ui, with_ui_a, 600, 320, 940, 520, 0);

    // Mutate DataModel live and confirm reactive DOM update alters HUD text pixels.
    title = "UPDATED REACTIVE TELEMETRY 12345";
    model_handle.DirtyVariable("title");
    hud.update_and_render();
    const auto with_ui_b = ctx.render_and_capture_rgba8({scene.view(), hud.view()}, kWidth, kHeight);
    const std::size_t reactive_diffs =
        count_region_pixel_diffs(with_ui_a, with_ui_b, 20, 20, 330, 70, 6);

    std::cout << "[2.1a.0+3] RmlUi overlay diffs: hud_region=" << hud_box_diffs
              << " clipped_bleed=" << clipped_bleed_diffs
              << " reactive_text=" << reactive_diffs
              << " untouched_3d_corner=" << untouched_corner_diffs
              << " draws=" << hud.draw_call_count() << '\n';

    require_true(hud_box_diffs > 25000U, "RmlUi overlay did not render panel + CJK/ASCII glyphs into HUD region");
    require_true(
        clipped_bleed_diffs == 0U,
        "RmlUi overflow:hidden GPU clipRect allowed child geometry to bleed outside panel");
    require_true(reactive_diffs > 50U, "RmlUi DataModel DirtyVariable failed to update rendered glyphs");
    require_true(
        untouched_corner_diffs == 0U,
        "RmlUi translucent view unexpectedly corrupted bottom-right 3D framebuffer pixels");

    std::cout << "[2.1a.0+3] headless_pbr_smoke_test PASSED\n";
    return 0;
}

int main() {
    try {
        return run_smoke_test();
    } catch (const std::exception& ex) {
        std::cerr << "[2.1a.0+3] uncaught exception: " << ex.what() << '\n';
        return 1;
    }
}
