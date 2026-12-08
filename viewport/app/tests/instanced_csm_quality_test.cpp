// Step `2.1a.1` automated verification (`ROADMAP.md §2.1a.1`):
// 1. 10,000+ GPU hardware-instanced PBR shadow-casting meshes (`InstanceBuffer` batches <= `Engine::getMaxAutomaticInstances()`);
// 2. Directional sun Cascaded Shadow Maps (CSM `1..4` practical splits): verifies instanced meshes cast
//    measurable shadows onto the ground plane (`shadowingEnabled = true` vs `false`);
// 3. Dynamic per-frame `InstanceBuffer::setLocalTransforms` update measurably moves rendered instance pixels;
// 4. Live runtime hot-switching across `Low -> Medium -> High -> Ultra -> High -> Low` (`6` transitions)
//    completes with zero crashes, bounded switch latency, and valid rendered frames at every tier;
// 5. Steady-state Apple Silicon Metal throughput at `1280x800` with `10,000` PBR instances + 3-cascade High CSM
//    sustains `>= 60.0 FPS` (`mean_frame_ms <= 16.67 ms`).

#include "filament_context.hpp"
#include "pbr_showcase_scene.hpp"
#include "quality_preset.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

void require_true(bool cond, const char* msg) {
    if (!cond) {
        std::cerr << "ASSERTION FAILED: " << msg << '\n';
        std::exit(1);
    }
}

std::size_t count_pixel_diffs(
    const our::viewport::CapturedFrameRgba8& a,
    const our::viewport::CapturedFrameRgba8& b,
    int channel_threshold = 8) {
    require_true(a.width == b.width && a.height == b.height, "frame dimensions must match");
    const std::size_t n = static_cast<std::size_t>(a.width) * a.height;
    std::size_t diffs = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const int dr = std::abs(static_cast<int>(a.pixels[i * 4U + 0U]) - static_cast<int>(b.pixels[i * 4U + 0U]));
        const int dg = std::abs(static_cast<int>(a.pixels[i * 4U + 1U]) - static_cast<int>(b.pixels[i * 4U + 1U]));
        const int db = std::abs(static_cast<int>(a.pixels[i * 4U + 2U]) - static_cast<int>(b.pixels[i * 4U + 2U]));
        if (dr > channel_threshold || dg > channel_threshold || db > channel_threshold) {
            ++diffs;
        }
    }
    return diffs;
}

double compute_mean_luma(const our::viewport::CapturedFrameRgba8& img) {
    const std::size_t n = static_cast<std::size_t>(img.width) * img.height;
    double sum = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        sum += 0.2126 * img.pixels[i * 4U + 0U]
             + 0.7152 * img.pixels[i * 4U + 1U]
             + 0.0722 * img.pixels[i * 4U + 2U];
    }
    return sum / static_cast<double>(std::max<std::size_t>(1U, n));
}

int run_instanced_csm_test() {
    constexpr std::uint32_t kWidth = 1280;
    constexpr std::uint32_t kHeight = 800;
    constexpr std::size_t kTargetInstances = 10000;

    auto ctx = our::viewport::FilamentContext::create_headless(kWidth, kHeight);
    our::viewport::PbrShowcaseScene scene(
        ctx,
        kWidth,
        kHeight,
        our::viewport::SceneMode::InstancedField,
        kTargetInstances,
        our::viewport::GraphicsQualityPreset::High);

    require_true(scene.total_instance_count() == kTargetInstances, "expected exact 10,000 instances");
    require_true(scene.instanced_batch_count() > 0 && scene.instanced_batch_count() <= 300,
                 "10,000 instances must be batched into ~157 GPU InstanceBuffers (not 10,000 draw calls)");

    std::cout << "[2.1a.1] Instanced field initialized: instances=" << scene.total_instance_count()
              << " gpu_batches=" << scene.instanced_batch_count()
              << " hw_auto_cap=" << scene.max_hw_auto_instances() << '\n';

    // 1. Verify CSM shadows are physically cast by instanced meshes onto the scene (`shadows ON` vs `shadows OFF`).
    // Use low sun elevation (16 deg) so instanced spheres cast long crisp CSM shadows across the ground & neighbors.
    our::viewport::SunLightState low_sun{};
    low_sun.elevation_deg = 16.0f;
    low_sun.azimuth_deg = -55.0f;
    scene.update_sun_light(low_sun);

    for (int i = 0; i < 3; ++i) {
        (void)ctx.render_views({scene.view()});
    }
    const auto frame_csm_on = ctx.render_and_capture_rgba8({scene.view()}, kWidth, kHeight);

    scene.view()->setShadowingEnabled(false);
    (void)ctx.render_views({scene.view()});
    const auto frame_csm_off = ctx.render_and_capture_rgba8({scene.view()}, kWidth, kHeight);
    scene.view()->setShadowingEnabled(true);

    const std::size_t shadow_diff_pixels = count_pixel_diffs(frame_csm_on, frame_csm_off, 10);
    const double luma_csm_on = compute_mean_luma(frame_csm_on);
    const double luma_csm_off = compute_mean_luma(frame_csm_off);
    std::cout << "[2.1a.1] CSM verification: shadow_diff_pixels=" << shadow_diff_pixels
              << " mean_luma(CSM_ON)=" << luma_csm_on
              << " mean_luma(CSM_OFF)=" << luma_csm_off << '\n';
    require_true(shadow_diff_pixels > 15000U, "CSM shadows from 10,000 instanced meshes failed to affect framebuffer");
    require_true(luma_csm_on < luma_csm_off, "enabling CSM shadows must reduce mean scene luminance");

    // 2. Verify dynamic `InstanceBuffer::setLocalTransforms` updates move rendered instances on GPU.
    scene.animate_instanced_batches(1.57f, 24);
    (void)ctx.render_views({scene.view()});
    const auto frame_animated = ctx.render_and_capture_rgba8({scene.view()}, kWidth, kHeight);
    const std::size_t anim_diff_pixels = count_pixel_diffs(frame_csm_on, frame_animated, 10);
    std::cout << "[2.1a.1] Dynamic InstanceBuffer update changed " << anim_diff_pixels << " pixels\n";
    require_true(anim_diff_pixels > 5000U, "InstanceBuffer::setLocalTransforms failed to move instanced geometry");

    // 3. Hot-switch continuously across all 4 quality tiers (`Low -> Medium -> High -> Ultra -> High -> Low`).
    static constexpr std::array<our::viewport::GraphicsQualityPreset, 6> kSwitchSequence = {
        our::viewport::GraphicsQualityPreset::Low,
        our::viewport::GraphicsQualityPreset::Medium,
        our::viewport::GraphicsQualityPreset::High,
        our::viewport::GraphicsQualityPreset::Ultra,
        our::viewport::GraphicsQualityPreset::High,
        our::viewport::GraphicsQualityPreset::Low,
    };

    for (auto tier : kSwitchSequence) {
        const auto sw = scene.set_quality_preset(tier, true);
        const auto captured = ctx.render_and_capture_rgba8({scene.view()}, kWidth, kHeight);
        const double luma = compute_mean_luma(captured);
        std::cout << std::fixed << std::setprecision(3)
                  << "[2.1a.1] Hot-switch -> " << std::setw(6) << our::viewport::quality_preset_name(tier)
                  << " | cpu_apply=" << sw.cpu_apply_ms << " ms"
                  << " | first_frame_gpu=" << sw.first_frame_gpu_ms << " ms"
                  << " | mean_luma=" << luma << '\n';
        require_true(luma > 15.0 && luma < 220.0, "post-switch frame luminance out of valid range");
        require_true(sw.cpu_apply_ms < 25.0, "CPU quality preset hot-switch exceeded 25 ms budget");
    }

    // 4. Steady-state 10,000-instance + 3-cascade High CSM throughput benchmark (120 frames @ 1280x800).
    (void)scene.set_quality_preset(our::viewport::GraphicsQualityPreset::High, true);
    for (int warmup = 0; warmup < 8; ++warmup) {
        (void)ctx.render_views({scene.view()});
    }
    ctx.engine().flushAndWait();

    constexpr int kBenchFrames = 120;
    const auto bench_t0 = std::chrono::steady_clock::now();
    for (int f = 0; f < kBenchFrames; ++f) {
        scene.animate_instanced_batches(static_cast<float>(f) * 0.08f, 16);
        if (!ctx.render_views({scene.view()})) {
            ctx.engine().flushAndWait();
            (void)ctx.render_views({scene.view()});
        }
    }
    ctx.engine().flushAndWait();
    const auto bench_t1 = std::chrono::steady_clock::now();

    const double elapsed_sec = std::chrono::duration<double>(bench_t1 - bench_t0).count();
    const double steady_fps = static_cast<double>(kBenchFrames) / std::max(1.0e-6, elapsed_sec);
    const double mean_frame_ms = (elapsed_sec * 1000.0) / static_cast<double>(kBenchFrames);

    std::cout << std::fixed << std::setprecision(2)
              << "[2.1a.1] 10,000-instance + 3-cascade High CSM throughput (1280x800): "
              << steady_fps << " FPS (" << mean_frame_ms << " ms/frame)\n";
    require_true(steady_fps >= 60.0, "10,000-instance + CSM steady throughput fell below 60 FPS target");

    std::cout << "[2.1a.1] instanced_csm_quality_test PASSED\n";
    return 0;
}

} // namespace

int main() {
    try {
        return run_instanced_csm_test();
    } catch (const std::exception& ex) {
        std::cerr << "[2.1a.1] uncaught exception: " << ex.what() << '\n';
        return 1;
    }
}
