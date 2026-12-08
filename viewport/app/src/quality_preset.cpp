#include "quality_preset.hpp"

#include "filament_context.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <stdexcept>
#include <string>

#include <filament/LightManager.h>

namespace our::viewport {
namespace {

constexpr std::array<QualityPresetSpec, 4> kPresetSpecs = {{
    // Low: single shadow map (1024), R11G11B10F HDR, no AA/SSAO/Bloom for maximum integrated-GPU throughput.
    QualityPresetSpec{
        .preset = GraphicsQualityPreset::Low,
        .name = "Low",
        .shadowing_enabled = true,
        .csm_cascades = 1,
        .shadow_map_size = 1024,
        .screen_space_contact_shadows = false,
        .csm_practical_lambda = 0.55f,
        .hdr_buffer_quality = filament::QualityLevel::LOW,
        .fxaa_enabled = false,
        .msaa_samples = 1,
        .taa_enabled = false,
        .ssao_enabled = false,
        .ssao_use_gtao = false,
        .ssao_quality = filament::QualityLevel::LOW,
        .ssao_resolution_scale = 0.5f,
        .bloom_enabled = false,
        .bloom_quality = filament::QualityLevel::LOW,
        .bloom_strength = 0.0f,
        .dithering = filament::Dithering::NONE,
    },
    // Medium: 2-cascade CSM (1024), FXAA, lightweight Bloom.
    QualityPresetSpec{
        .preset = GraphicsQualityPreset::Medium,
        .name = "Medium",
        .shadowing_enabled = true,
        .csm_cascades = 2,
        .shadow_map_size = 1024,
        .screen_space_contact_shadows = false,
        .csm_practical_lambda = 0.60f,
        .hdr_buffer_quality = filament::QualityLevel::MEDIUM,
        .fxaa_enabled = true,
        .msaa_samples = 1,
        .taa_enabled = false,
        .ssao_enabled = false,
        .ssao_use_gtao = false,
        .ssao_quality = filament::QualityLevel::LOW,
        .ssao_resolution_scale = 0.5f,
        .bloom_enabled = true,
        .bloom_quality = filament::QualityLevel::LOW,
        .bloom_strength = 0.06f,
        .dithering = filament::Dithering::TEMPORAL,
    },
    // High: 3-cascade CSM (2048) + contact shadows, RGBA16F HDR, 2x MSAA + FXAA, half-res SAO, Medium Bloom.
    QualityPresetSpec{
        .preset = GraphicsQualityPreset::High,
        .name = "High",
        .shadowing_enabled = true,
        .csm_cascades = 3,
        .shadow_map_size = 2048,
        .screen_space_contact_shadows = true,
        .csm_practical_lambda = 0.62f,
        .hdr_buffer_quality = filament::QualityLevel::HIGH,
        .fxaa_enabled = true,
        .msaa_samples = 2,
        .taa_enabled = false,
        .ssao_enabled = true,
        .ssao_use_gtao = false,
        .ssao_quality = filament::QualityLevel::MEDIUM,
        .ssao_resolution_scale = 0.5f,
        .bloom_enabled = true,
        .bloom_quality = filament::QualityLevel::MEDIUM,
        .bloom_strength = 0.08f,
        .dithering = filament::Dithering::TEMPORAL,
    },
    // Ultra: 4-cascade CSM (2048) + contact shadows, RGBA16F HDR, 4x MSAA + TAA, full-res GTAO, High Bloom.
    QualityPresetSpec{
        .preset = GraphicsQualityPreset::Ultra,
        .name = "Ultra",
        .shadowing_enabled = true,
        .csm_cascades = 4,
        .shadow_map_size = 2048,
        .screen_space_contact_shadows = true,
        .csm_practical_lambda = 0.65f,
        .hdr_buffer_quality = filament::QualityLevel::ULTRA,
        .fxaa_enabled = false,
        .msaa_samples = 4,
        .taa_enabled = true,
        .ssao_enabled = true,
        .ssao_use_gtao = true,
        .ssao_quality = filament::QualityLevel::HIGH,
        .ssao_resolution_scale = 1.0f,
        .bloom_enabled = true,
        .bloom_quality = filament::QualityLevel::HIGH,
        .bloom_strength = 0.10f,
        .dithering = filament::Dithering::TEMPORAL,
    },
}};

} // namespace

GraphicsQualityPreset parse_quality_preset(std::string_view raw) {
    if (raw == "low" || raw == "Low") {
        return GraphicsQualityPreset::Low;
    }
    if (raw == "medium" || raw == "Medium") {
        return GraphicsQualityPreset::Medium;
    }
    if (raw == "high" || raw == "High") {
        return GraphicsQualityPreset::High;
    }
    if (raw == "ultra" || raw == "Ultra") {
        return GraphicsQualityPreset::Ultra;
    }
    throw std::invalid_argument(
        "invalid --quality preset '" + std::string(raw) + "' (expected low|medium|high|ultra)");
}

const QualityPresetSpec& get_quality_preset_spec(GraphicsQualityPreset preset) {
    const auto idx = static_cast<std::size_t>(preset);
    if (idx >= kPresetSpecs.size()) {
        throw std::out_of_range("invalid GraphicsQualityPreset enum value");
    }
    return kPresetSpecs[idx];
}

const char* quality_preset_name(GraphicsQualityPreset preset) {
    return get_quality_preset_spec(preset).name;
}

PresetSwitchMetrics apply_quality_preset(
    FilamentContext& ctx,
    filament::View& view,
    utils::Entity sun_light_entity,
    GraphicsQualityPreset preset,
    float camera_near_m,
    float camera_far_m,
    bool flush_and_measure_first_frame) {
    const auto& spec = get_quality_preset_spec(preset);
    const float safe_near = std::max(0.05f, camera_near_m);
    const float safe_far = std::max(safe_near + 10.0f, camera_far_m);

    const auto t0 = std::chrono::steady_clock::now();

    // 1. Reconfigure directional sun Cascaded Shadow Maps (CSM).
    auto& lm = ctx.engine().getLightManager();
    if (const auto light_inst = lm.getInstance(sun_light_entity); light_inst) {
        lm.setShadowCaster(light_inst, spec.shadowing_enabled);
        filament::LightManager::ShadowOptions shadow_opts{};
        shadow_opts.mapSize = spec.shadow_map_size;
        shadow_opts.shadowCascades = spec.csm_cascades;
        if (spec.csm_cascades > 1U) {
            filament::LightManager::ShadowCascades::computePracticalSplits(
                shadow_opts.cascadeSplitPositions,
                spec.csm_cascades,
                safe_near,
                safe_far,
                spec.csm_practical_lambda);
        }
        shadow_opts.shadowNearHint = std::max(1.0f, safe_near);
        shadow_opts.shadowFarHint = safe_far;
        shadow_opts.stable = true; // Prevent cascade shimmer during continuous orbital camera motion
        shadow_opts.screenSpaceContactShadows = spec.screen_space_contact_shadows;
        shadow_opts.stepCount = 8;
        shadow_opts.maxShadowDistance = 0.45f;
        lm.setShadowOptions(light_inst, shadow_opts);
    }

    // 2. Reconfigure View HDR buffer, ShadowType, Anti-Aliasing (FXAA / MSAA / TAA), SSAO, and Bloom.
    view.setShadowingEnabled(spec.shadowing_enabled);
    view.setShadowType(filament::ShadowType::PCF);

    filament::RenderQuality rq{};
    rq.hdrColorBuffer = spec.hdr_buffer_quality;
    view.setRenderQuality(rq);

    view.setAntiAliasing(
        spec.fxaa_enabled ? filament::View::AntiAliasing::FXAA : filament::View::AntiAliasing::NONE);

    filament::MultiSampleAntiAliasingOptions msaa{};
    msaa.enabled = spec.msaa_samples > 1U;
    msaa.sampleCount = spec.msaa_samples;
    msaa.customResolve = (preset == GraphicsQualityPreset::Ultra);
    view.setMultiSampleAntiAliasingOptions(msaa);

    filament::TemporalAntiAliasingOptions taa{};
    taa.enabled = spec.taa_enabled;
    taa.feedback = 0.12f;
    view.setTemporalAntiAliasingOptions(taa);

    filament::AmbientOcclusionOptions ao{};
    ao.enabled = spec.ssao_enabled;
    ao.aoType = spec.ssao_use_gtao
        ? filament::AmbientOcclusionOptions::AmbientOcclusionType::GTAO
        : filament::AmbientOcclusionOptions::AmbientOcclusionType::SAO;
    ao.quality = spec.ssao_quality;
    ao.lowPassFilter = spec.ssao_use_gtao ? filament::QualityLevel::HIGH : filament::QualityLevel::MEDIUM;
    ao.resolution = spec.ssao_resolution_scale;
    ao.radius = 0.55f;
    ao.intensity = 1.0f;
    view.setAmbientOcclusionOptions(ao);

    filament::BloomOptions bloom{};
    bloom.enabled = spec.bloom_enabled;
    bloom.quality = spec.bloom_quality;
    bloom.strength = spec.bloom_strength;
    view.setBloomOptions(bloom);

    view.setDithering(spec.dithering);

    const auto t1 = std::chrono::steady_clock::now();
    PresetSwitchMetrics metrics{};
    metrics.preset = preset;
    metrics.cpu_apply_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    if (flush_and_measure_first_frame) {
        ctx.engine().flushAndWait();
        const auto fg0 = std::chrono::steady_clock::now();
        // Force one complete GPU render pass under the newly applied pipeline settings.
        for (int attempt = 0; attempt < 20; ++attempt) {
            if (ctx.render_views({&view})) {
                break;
            }
            ctx.engine().flushAndWait();
        }
        ctx.engine().flushAndWait();
        const auto fg1 = std::chrono::steady_clock::now();
        metrics.first_frame_gpu_ms = std::chrono::duration<double, std::milli>(fg1 - fg0).count();
    }
    return metrics;
}

} // namespace our::viewport
