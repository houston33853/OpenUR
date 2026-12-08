#pragma once

// Domain-neutral PBR showcase & 10,000+ GPU hardware-instanced CSM benchmark stage (`2.1a.0` / `2.1a.1`):
// - `SceneMode::Calibration15`: 5 x 3 metallic-roughness + clear-coat calibration spheres (`2.1a.0`);
// - `SceneMode::InstancedField`: N (`10,000+`) PBR shadow-casting meshes partitioned into spatially coherent
//   `InstanceBuffer` tile batches (`<= Engine::getMaxAutomaticInstances()`) with tight per-tile culling AABBs,
//   sun Cascaded Shadow Maps (CSM), and live `Low / Medium / High / Ultra` quality preset hot-switching.

#include "quality_preset.hpp"

#include <cstdint>
#include <vector>

#include <filament/Camera.h>
#include <filament/IndexBuffer.h>
#include <filament/IndirectLight.h>
#include <filament/InstanceBuffer.h>
#include <filament/Material.h>
#include <filament/MaterialInstance.h>
#include <filament/Scene.h>
#include <filament/Skybox.h>
#include <filament/VertexBuffer.h>
#include <filament/View.h>
#include <math/mat4.h>
#include <utils/Entity.h>

namespace our::viewport {

class FilamentContext;

enum class SceneMode : std::uint8_t {
    Calibration15 = 0,
    InstancedField = 1,
};

struct OrbitCameraState {
    double azimuth_rad = 0.42;
    double elevation_rad = 0.48;
    double distance_m = 13.5;
    double target_x = 0.0;
    double target_y = 0.4;
    double target_z = 0.0;
    double vertical_fov_deg = 45.0;
    double near_m = 0.2;
    double far_m = 500.0;

    static OrbitCameraState default_for_mode(SceneMode mode) noexcept;
};

struct SunLightState {
    float elevation_deg = 38.0f;
    float azimuth_deg = -40.0f;
    float illuminance_lux = 110000.0f;
    float color_temp_kelvin = 5800.0f;
};

class PbrShowcaseScene {
public:
    explicit PbrShowcaseScene(
        FilamentContext& ctx,
        std::uint32_t initial_width,
        std::uint32_t initial_height,
        SceneMode mode = SceneMode::Calibration15,
        std::size_t target_instance_count = 10000,
        GraphicsQualityPreset initial_quality = GraphicsQualityPreset::High);
    ~PbrShowcaseScene();

    PbrShowcaseScene(const PbrShowcaseScene&) = delete;
    PbrShowcaseScene& operator=(const PbrShowcaseScene&) = delete;

    void resize(std::uint32_t width, std::uint32_t height);
    void update_camera(const OrbitCameraState& cam);
    void update_sun_light(const SunLightState& sun);

    /// Switch `Low / Medium / High / Ultra` rendering preset at runtime without recreating `Engine` or `Scene`.
    PresetSwitchMetrics set_quality_preset(
        GraphicsQualityPreset preset,
        bool flush_and_measure_first_frame = false);

    /// Dynamically animate the first `max_batches_to_animate` `InstanceBuffer` batches (`setLocalTransforms`)
    /// to exercise live per-frame GPU instance buffer uploads.
    void animate_instanced_batches(float phase_rad, std::size_t max_batches_to_animate = 16);

    [[nodiscard]] filament::View* view() noexcept { return view_; }
    [[nodiscard]] utils::Entity sun_entity() const noexcept { return sun_entity_; }
    [[nodiscard]] SceneMode mode() const noexcept { return mode_; }
    [[nodiscard]] GraphicsQualityPreset quality_preset() const noexcept { return quality_preset_; }
    [[nodiscard]] std::size_t renderable_count() const noexcept { return renderable_entities_.size(); }
    [[nodiscard]] std::size_t total_instance_count() const noexcept { return total_instance_count_; }
    [[nodiscard]] std::size_t instanced_batch_count() const noexcept { return instance_batches_.size(); }
    [[nodiscard]] std::size_t max_hw_auto_instances() const noexcept { return max_hw_auto_instances_; }

private:
    struct InstancedTileBatch {
        utils::Entity entity{};
        filament::InstanceBuffer* instance_buffer = nullptr;
        std::vector<filament::math::mat4f> base_transforms;
        std::vector<filament::math::mat4f> scratch_transforms;
    };

    void build_sphere_mesh(std::uint32_t slices, std::uint32_t stacks, float radius);
    void build_ground_disc_mesh(std::uint32_t segments, float radius);
    void populate_calibration_grid();
    void populate_instanced_field(std::size_t target_count);

    FilamentContext& ctx_;
    SceneMode mode_ = SceneMode::Calibration15;
    GraphicsQualityPreset quality_preset_ = GraphicsQualityPreset::High;
    OrbitCameraState last_camera_{};

    filament::Scene* scene_ = nullptr;
    filament::View* view_ = nullptr;
    filament::Camera* camera_ = nullptr;
    utils::Entity camera_entity_{};
    utils::Entity sun_entity_{};
    filament::Skybox* skybox_ = nullptr;
    filament::IndirectLight* indirect_light_ = nullptr;

    filament::Material* pbr_material_ = nullptr;
    std::vector<filament::MaterialInstance*> material_instances_;

    filament::VertexBuffer* sphere_vb_ = nullptr;
    filament::IndexBuffer* sphere_ib_ = nullptr;
    std::size_t sphere_index_count_ = 0;

    filament::VertexBuffer* ground_vb_ = nullptr;
    filament::IndexBuffer* ground_ib_ = nullptr;
    std::size_t ground_index_count_ = 0;

    std::vector<utils::Entity> renderable_entities_;
    std::vector<InstancedTileBatch> instance_batches_;
    std::size_t total_instance_count_ = 0;
    std::size_t max_hw_auto_instances_ = 64;

    std::uint32_t viewport_w_ = 1;
    std::uint32_t viewport_h_ = 1;
};

} // namespace our::viewport
