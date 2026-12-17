#pragma once

// Planetary WGS84 `OGC 3D Tiles 1.1` PBR scene (`2.1a.2`):
// - Streams any local (`file://`) or remote (`https://` / Cesium ion) `3D Tiles 1.1` dataset through
//   the symbol-isolated `CesiumTilesetBridge` (`our_cesium_tiles`);
// - Packs Filament tangent frames (`SurfaceOrientation`) on Cesium's background worker thread pool
//   so `prepareInMainThread` performs zero CPU geometry loops;
// - Submits camera-relative double-precision (`f64`) ECEF transforms (`world_ecef - camera_eye_ecef`
//   prior to `mat4f` cast) with Filament's `Camera` anchored at `(0, 0, 0)`, eliminating planetary
//   float32 vertex jitter from `28,000 km` orbit down to near-surface terrain.

#include "cesium_tiles_bridge.hpp"
#include "dynamic_entity_layer.hpp"
#include "quality_preset.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_set>
#include <vector>

#include <filament/Camera.h>
#include <filament/IndirectLight.h>
#include <filament/Material.h>
#include <filament/Scene.h>
#include <filament/Skybox.h>
#include <filament/Texture.h>
#include <filament/View.h>
#include <utils/Entity.h>

namespace our::viewport {

class FilamentContext;

/// Geodetic ENU-anchored planetary camera state supporting seamless global orbit <-> regional/low-altitude zoom.
struct PlanetaryCameraState {
    /// Sub-anchor longitude/latitude on the WGS84 ellipsoid (default: 105 deg E, 24 deg N over East Asia / Western Pacific).
    double target_longitude_rad = 1.8325957145940461;
    double target_latitude_rad = 0.41887902047863906;
    /// Target anchor ellipsoidal altitude in meters (`0.0` = WGS84 surface; supports `-12 km` subsurface up to orbital altitude).
    double target_altitude_m = 0.0;
    /// Slant range (meters) from the target anchor along the tilted local ENU ray (`0.5 m .. 28,000,000 m`).
    double range_m = 16500000.0;
    /// Local heading (`0 = North`, `+pi/2 = East`).
    double heading_rad = 0.0;
    /// Tilt angle from nadir (`0 = straight down toward surface anchor`, up to `1.32 rad` / `~75.6 deg` horizon view).
    double tilt_rad = 0.0;
    double vertical_fov_deg = 45.0;
};

/// Sub-solar ECEF directional sun lighting parameters for planetary PBR illumination.
struct PlanetarySunState {
    double subsolar_longitude_deg = 128.0;
    double subsolar_latitude_deg = 18.0;
    float illuminance_lux = 115000.0f;
    float color_temp_kelvin = 5800.0f;
};

class PlanetaryGlobeScene {
public:
    PlanetaryGlobeScene(
        FilamentContext& ctx,
        std::uint32_t initial_width,
        std::uint32_t initial_height,
        const TilesetSourceConfig& tileset_config,
        GraphicsQualityPreset initial_quality = GraphicsQualityPreset::High);
    ~PlanetaryGlobeScene();

    PlanetaryGlobeScene(const PlanetaryGlobeScene&) = delete;
    PlanetaryGlobeScene& operator=(const PlanetaryGlobeScene&) = delete;

    void resize(std::uint32_t width, std::uint32_t height);
    void set_camera_state(const PlanetaryCameraState& camera_state);
    void apply_initial_camera_hint(const WireInitialCameraHint& hint, double tilt_rad = 0.65);
    void set_sun_state(const PlanetarySunState& sun_state);
    PresetSwitchMetrics set_quality_preset(
        GraphicsQualityPreset preset,
        bool flush_and_measure_first_frame = false);

    /// Single Canonical Entry synchronizing presented dynamic entities & clusters from `ViewportSessionState`
    /// against current `eye_ecef_` and writing back `M5` / `A0–A5` / `AC-030` telemetry.
    void sync_session_entities(ViewportSessionState& session_state);

    /// Tick async `3D Tiles 1.1` selection/loading and update camera-relative `TransformManager` matrices.
    TilesetFrameStats tick_and_update(float delta_time_sec);

    void set_maximum_screen_space_error(double max_sse) noexcept;
    [[nodiscard]] double maximum_screen_space_error() const noexcept;

    [[nodiscard]] filament::View* view() noexcept { return view_; }
    [[nodiscard]] const PlanetaryCameraState& camera_state() const noexcept { return camera_state_; }
    [[nodiscard]] const PlanetarySunState& sun_state() const noexcept { return sun_state_; }
    [[nodiscard]] GraphicsQualityPreset quality_preset() const noexcept { return quality_preset_; }
    [[nodiscard]] const TilesetFrameStats& last_tileset_stats() const noexcept { return last_stats_; }
    [[nodiscard]] EcefVec3 camera_eye_ecef() const noexcept { return eye_ecef_; }
    [[nodiscard]] double camera_ellipsoidal_height_m() const noexcept { return eye_height_m_; }
    [[nodiscard]] std::size_t active_gpu_tile_count() const noexcept { return active_gpu_tile_count_; }
    [[nodiscard]] std::size_t active_gpu_primitive_count() const noexcept { return active_gpu_primitive_count_; }
    [[nodiscard]] std::size_t active_scene_entity_count() const noexcept { return active_scene_tiles_.size(); }
    [[nodiscard]] DynamicEntityLayer& dynamic_entities() noexcept { return *dynamic_entities_; }
    [[nodiscard]] const DynamicEntityLayer& dynamic_entities() const noexcept { return *dynamic_entities_; }

private:
    struct GpuTileResource;

    GlobeViewFrustumEcef compute_camera_frustum_and_apply();
    static void* prepare_tile_on_worker(CpuDecodedTile&& decoded);
    void* upload_tile_on_main(void* worker_payload);
    void free_tile_resources(void* worker_payload, void* main_render_handle) noexcept;

    FilamentContext& ctx_;
    GraphicsQualityPreset quality_preset_ = GraphicsQualityPreset::High;
    PlanetaryCameraState camera_state_{};
    PlanetarySunState sun_state_{};

    EcefVec3 eye_ecef_{};
    double eye_height_m_ = 16500000.0;

    filament::Scene* scene_ = nullptr;
    filament::View* view_ = nullptr;
    filament::Camera* camera_ = nullptr;
    utils::Entity camera_entity_{};
    utils::Entity sun_entity_{};
    filament::Skybox* skybox_ = nullptr;
    filament::IndirectLight* indirect_light_ = nullptr;

    filament::Material* globe_material_ = nullptr;
    filament::Texture* fallback_white_texture_ = nullptr;

    std::unique_ptr<CesiumTilesetBridge> tileset_bridge_;
    std::unique_ptr<DynamicEntityLayer> dynamic_entities_;
    std::vector<VisibleTileEntry> scratch_visible_tiles_;
    std::unordered_set<GpuTileResource*> active_scene_tiles_;
    TilesetFrameStats last_stats_{};

    std::size_t active_gpu_tile_count_ = 0;
    std::size_t active_gpu_primitive_count_ = 0;

    std::uint32_t viewport_w_ = 1;
    std::uint32_t viewport_h_ = 1;
};

} // namespace our::viewport
