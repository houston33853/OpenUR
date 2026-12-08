#pragma once

// Declarative four-tier rendering quality presets (`Low / Medium / High / Ultra`) and
// hot-switch configurator for `filament::View` + directional sun Cascaded Shadow Maps (`2.1a.1`).

#include <cstdint>
#include <string_view>

#include <filament/Options.h>
#include <filament/View.h>
#include <utils/Entity.h>

namespace our::viewport {

class FilamentContext;

enum class GraphicsQualityPreset : std::uint8_t {
    Low = 0,
    Medium = 1,
    High = 2,
    Ultra = 3,
};

struct QualityPresetSpec {
    GraphicsQualityPreset preset = GraphicsQualityPreset::High;
    const char* name = "High";

    // Directional Sun Cascaded Shadow Maps (CSM)
    bool shadowing_enabled = true;
    std::uint8_t csm_cascades = 3;
    std::uint32_t shadow_map_size = 2048;
    bool screen_space_contact_shadows = true;
    float csm_practical_lambda = 0.62f;

    // HDR buffer & Anti-Aliasing
    filament::QualityLevel hdr_buffer_quality = filament::QualityLevel::HIGH;
    bool fxaa_enabled = true;
    std::uint8_t msaa_samples = 2;
    bool taa_enabled = false;

    // Post-processing & Ambient Occlusion
    bool ssao_enabled = true;
    bool ssao_use_gtao = false;
    filament::QualityLevel ssao_quality = filament::QualityLevel::MEDIUM;
    float ssao_resolution_scale = 0.5f;

    bool bloom_enabled = true;
    filament::QualityLevel bloom_quality = filament::QualityLevel::MEDIUM;
    float bloom_strength = 0.08f;

    filament::Dithering dithering = filament::Dithering::TEMPORAL;
};

struct PresetSwitchMetrics {
    GraphicsQualityPreset preset = GraphicsQualityPreset::High;
    /// Synchronous CPU time spent reconfiguring `LightManager` CSM + `View` pipeline options (`ms`).
    double cpu_apply_ms = 0.0;
    /// End-to-end GPU time (`render_views` + `engine.flushAndWait()`) for the first frame after hot-switch (`ms`),
    /// capturing any lazy pipeline/render-target reallocation triggered by the new quality tier.
    double first_frame_gpu_ms = 0.0;
};

/// Parse CLI preset string (`"low" | "medium" | "high" | "ultra"`), throwing `std::invalid_argument` on unknown values.
GraphicsQualityPreset parse_quality_preset(std::string_view raw);

/// Human-readable canonical tier name (`"Low" | "Medium" | "High" | "Ultra"`).
const char* quality_preset_name(GraphicsQualityPreset preset);

/// Return the immutable declarative specification for `preset` (Fail-Fast `std::out_of_range` on invalid enum value).
const QualityPresetSpec& get_quality_preset_spec(GraphicsQualityPreset preset);

/// Apply `preset` live to `view` and `sun_light_entity` without recreating `Engine`, `SwapChain`, or `Scene`.
/// Returns `cpu_apply_ms` (and `first_frame_gpu_ms` when `flush_and_measure_first_frame == true`).
PresetSwitchMetrics apply_quality_preset(
    FilamentContext& ctx,
    filament::View& view,
    utils::Entity sun_light_entity,
    GraphicsQualityPreset preset,
    float camera_near_m,
    float camera_far_m,
    bool flush_and_measure_first_frame = false);

} // namespace our::viewport
