#include "planetary_globe_scene.hpp"

#include "filament_context.hpp"
#include "filament_mesh_packer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <filament/Box.h>
#include <filament/Color.h>
#include <filament/LightManager.h>
#include <filament/MaterialInstance.h>
#include <filament/RenderableManager.h>
#include <filament/TextureSampler.h>
#include <filament/TransformManager.h>
#include <filament/Viewport.h>
#include <math/mat4.h>
#include <utils/EntityManager.h>

namespace our::viewport {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;

EcefVec3 normalize_ecef(const EcefVec3& v, const EcefVec3& fallback) noexcept {
    const double len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    if (len <= 1e-12) {
        return fallback;
    }
    return EcefVec3{v.x / len, v.y / len, v.z / len};
}

EcefVec3 cross_ecef(const EcefVec3& a, const EcefVec3& b) noexcept {
    return EcefVec3{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

/// Column-major 4x4 `C = A * B` in IEEE-754 double precision.
void multiply_col_major_4x4_f64(const double a[16], const double b[16], double out[16]) noexcept {
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            out[col * 4 + row] =
                a[0 * 4 + row] * b[col * 4 + 0] +
                a[1 * 4 + row] * b[col * 4 + 1] +
                a[2 * 4 + row] * b[col * 4 + 2] +
                a[3 * 4 + row] * b[col * 4 + 3];
        }
    }
}

} // namespace

struct PlanetaryGlobeScene::GpuTileResource {
    struct PrimitiveSlot {
        utils::Entity entity{};
        filament::VertexBuffer* vb = nullptr;
        filament::IndexBuffer* ib = nullptr;
        filament::MaterialInstance* mi = nullptr;
        double primitive_to_tile_col_major[16] = {};
    };

    std::vector<filament::Texture*> textures;
    std::vector<PrimitiveSlot> primitives;
    bool in_scene = false;
};

PlanetaryGlobeScene::PlanetaryGlobeScene(
    FilamentContext& ctx,
    std::uint32_t initial_width,
    std::uint32_t initial_height,
    const TilesetSourceConfig& tileset_config,
    GraphicsQualityPreset initial_quality)
    : ctx_(ctx)
    , quality_preset_(initial_quality)
    , viewport_w_(std::max(1U, initial_width))
    , viewport_h_(std::max(1U, initial_height)) {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();

    scene_ = engine.createScene();
    view_ = engine.createView();
    camera_entity_ = em.create();
    camera_ = engine.createCamera(camera_entity_);

    // Sunny-16 outdoor/orbital physical camera exposure (f/16, 1/125s, ISO 100).
    camera_->setExposure(16.0f, 1.0f / 125.0f, 100.0f);

    // Deep orbital space background with physically rendered solar disc.
    skybox_ = filament::Skybox::Builder()
                  .color({0.004f, 0.008f, 0.020f, 1.0f})
                  .showSun(true)
                  .build(engine);
    scene_->setSkybox(skybox_);

    // Subtle cosmic / Earthshine ambient SH light so night-side continents remain faintly discernible
    // while preserving high contrast across the day/night terminator.
    static constexpr filament::math::float3 kOrbitalSh[9] = {
        {0.18f, 0.22f, 0.32f},
        {0.02f, 0.03f, 0.05f},
        {0.02f, 0.02f, 0.04f},
        {0.01f, 0.01f, 0.02f},
        {0.00f, 0.00f, 0.00f},
        {0.00f, 0.00f, 0.00f},
        {0.00f, 0.00f, 0.00f},
        {0.00f, 0.00f, 0.00f},
        {0.00f, 0.00f, 0.00f},
    };
    indirect_light_ = filament::IndirectLight::Builder()
                          .irradiance(3, kOrbitalSh)
                          .intensity(2400.0f)
                          .build(engine);
    scene_->setIndirectLight(indirect_light_);

    sun_entity_ = em.create();
    filament::LightManager::Builder(filament::LightManager::Type::SUN)
        .color(filament::Color::cct(sun_state_.color_temp_kelvin))
        .intensity(sun_state_.illuminance_lux)
        .sunAngularRadius(0.545f)
        .sunHaloSize(10.0f)
        .sunHaloFalloff(80.0f)
        .castShadows(false)
        .build(engine, sun_entity_);
    scene_->addEntity(sun_entity_);

    globe_material_ = ctx_.load_material("pbr_globe_tile.filamat");
    fallback_white_texture_ = create_srgb_rgba8_texture(
        engine,
        1,
        1,
        std::vector<std::uint8_t>{255U, 255U, 255U, 255U});

    view_->setScene(scene_);
    view_->setCamera(camera_);
    view_->setPostProcessingEnabled(true);
    set_quality_preset(quality_preset_, false);

    set_sun_state(sun_state_);
    resize(viewport_w_, viewport_h_);

    TileRendererCallbacks callbacks{
        .prepare_in_worker_thread = [](CpuDecodedTile&& decoded) -> void* {
            return PlanetaryGlobeScene::prepare_tile_on_worker(std::move(decoded));
        },
        .upload_in_main_thread = [this](void* worker_payload) -> void* {
            return this->upload_tile_on_main(worker_payload);
        },
        .free_resources = [this](void* worker_payload, void* main_render_handle) {
            this->free_tile_resources(worker_payload, main_render_handle);
        },
    };
    tileset_bridge_ = CesiumTilesetBridge::create(tileset_config, std::move(callbacks));
    dynamic_entities_ = std::make_unique<DynamicEntityLayer>(ctx_, *scene_);
}

PlanetaryGlobeScene::~PlanetaryGlobeScene() {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();

    // Destroy `DynamicEntityLayer` and `CesiumTilesetBridge` FIRST so all dynamic units and loaded/in-flight
    // tiles detach and release GPU buffers while `engine` and `scene_` are still alive.
    dynamic_entities_.reset();
    tileset_bridge_.reset();
    active_scene_tiles_.clear();

    engine.flushAndWait();

    if (view_ != nullptr) {
        view_->setCamera(nullptr);
        view_->setScene(nullptr);
    }

    if (!sun_entity_.isNull()) {
        if (scene_ != nullptr) {
            scene_->remove(sun_entity_);
        }
        engine.getLightManager().destroy(sun_entity_);
        em.destroy(sun_entity_);
    }

    if (fallback_white_texture_ != nullptr) {
        engine.destroy(fallback_white_texture_);
        fallback_white_texture_ = nullptr;
    }
    if (globe_material_ != nullptr) {
        engine.destroy(globe_material_);
        globe_material_ = nullptr;
    }
    if (indirect_light_ != nullptr) {
        engine.destroy(indirect_light_);
        indirect_light_ = nullptr;
    }
    if (skybox_ != nullptr) {
        engine.destroy(skybox_);
        skybox_ = nullptr;
    }
    if (camera_ != nullptr) {
        engine.destroyCameraComponent(camera_entity_);
        em.destroy(camera_entity_);
        camera_ = nullptr;
    }
    if (view_ != nullptr) {
        engine.destroy(view_);
        view_ = nullptr;
    }
    if (scene_ != nullptr) {
        engine.destroy(scene_);
        scene_ = nullptr;
    }
}

void PlanetaryGlobeScene::resize(std::uint32_t width, std::uint32_t height) {
    viewport_w_ = std::max(1U, width);
    viewport_h_ = std::max(1U, height);
    view_->setViewport({0, 0, viewport_w_, viewport_h_});
    (void)compute_camera_frustum_and_apply();
}

void PlanetaryGlobeScene::set_camera_state(const PlanetaryCameraState& camera_state) {
    camera_state_ = camera_state;
    camera_state_.target_longitude_rad = std::remainder(camera_state_.target_longitude_rad, 2.0 * kPi);
    camera_state_.target_latitude_rad = std::clamp(camera_state_.target_latitude_rad, -1.553343, 1.553343);
    camera_state_.target_altitude_m = std::clamp(camera_state_.target_altitude_m, -12000.0, 50000000.0);
    camera_state_.range_m = std::clamp(camera_state_.range_m, 0.5, 28000000.0);
    camera_state_.heading_rad = std::remainder(camera_state_.heading_rad, 2.0 * kPi);
    camera_state_.tilt_rad = std::clamp(camera_state_.tilt_rad, 0.0, 1.32);
    camera_state_.vertical_fov_deg = std::clamp(camera_state_.vertical_fov_deg, 15.0, 90.0);
    (void)compute_camera_frustum_and_apply();
}

void PlanetaryGlobeScene::apply_initial_camera_hint(const WireInitialCameraHint& hint, double tilt_rad) {
    PlanetaryCameraState cam = camera_state_;
    cam.target_longitude_rad = hint.lon_deg * kDegToRad;
    cam.target_latitude_rad = hint.lat_deg * kDegToRad;
    cam.target_altitude_m = hint.alt_m;
    // Frame the full `half_extent_m` sandbox volume cleanly inside the vertical FOV.
    cam.range_m = std::max(50.0, hint.half_extent_m * 2.25);
    cam.heading_rad = 0.0;
    cam.tilt_rad = tilt_rad;
    set_camera_state(cam);
}

void PlanetaryGlobeScene::sync_session_entities(ViewportSessionState& session_state) {
    if (dynamic_entities_) {
        dynamic_entities_->sync_from_views(
            session_state.presented_units(),
            session_state.presented_clusters(),
            eye_ecef_);
        session_state.update_asset_streaming_telemetry(dynamic_entities_->streaming_telemetry());
    }
}

void PlanetaryGlobeScene::set_sun_state(const PlanetarySunState& sun_state) {
    sun_state_ = sun_state;
    auto& lm = ctx_.engine().getLightManager();
    const auto inst = lm.getInstance(sun_entity_);
    if (!inst.isValid()) {
        return;
    }

    // Light rays travel FROM the sub-solar direction TOWARD Earth (`-subsolar_unit_ecef`).
    const double lon = sun_state_.subsolar_longitude_deg * kDegToRad;
    const double lat = sun_state_.subsolar_latitude_deg * kDegToRad;
    const double clat = std::cos(lat);
    const filament::math::float3 dir_to_earth{
        static_cast<float>(-clat * std::cos(lon)),
        static_cast<float>(-clat * std::sin(lon)),
        static_cast<float>(-std::sin(lat)),
    };
    lm.setDirection(inst, normalize(dir_to_earth));
    lm.setColor(inst, filament::Color::cct(sun_state_.color_temp_kelvin));
    lm.setIntensity(inst, sun_state_.illuminance_lux);
}

PresetSwitchMetrics PlanetaryGlobeScene::set_quality_preset(
    GraphicsQualityPreset preset,
    bool flush_and_measure_first_frame) {
    quality_preset_ = preset;
    auto metrics = apply_quality_preset(
        ctx_,
        *view_,
        sun_entity_,
        preset,
        2.0f,
        500.0f,
        false);
    // Planetary-scale tiles derive day/night terminator & relief shading from analytical PBR N-dot-L;
    // keep local 280 m CSM shadow pass disabled at orbital altitudes until tactical local units attach (`2.2`).
    const auto cpu_t0 = std::chrono::steady_clock::now();
    auto& lm = ctx_.engine().getLightManager();
    if (const auto inst = lm.getInstance(sun_entity_); inst.isValid()) {
        lm.setShadowCaster(inst, false);
    }
    view_->setShadowingEnabled(false);
    const auto cpu_t1 = std::chrono::steady_clock::now();
    metrics.cpu_apply_ms += std::chrono::duration<double, std::milli>(cpu_t1 - cpu_t0).count();

    if (flush_and_measure_first_frame) {
        const auto gpu_t0 = std::chrono::steady_clock::now();
        (void)ctx_.render_views({view_});
        ctx_.engine().flushAndWait();
        const auto gpu_t1 = std::chrono::steady_clock::now();
        metrics.first_frame_gpu_ms = std::chrono::duration<double, std::milli>(gpu_t1 - gpu_t0).count();
    }
    return metrics;
}

void PlanetaryGlobeScene::set_maximum_screen_space_error(double max_sse) noexcept {
    if (tileset_bridge_) {
        tileset_bridge_->set_maximum_screen_space_error(max_sse);
    }
}

double PlanetaryGlobeScene::maximum_screen_space_error() const noexcept {
    return tileset_bridge_ ? tileset_bridge_->maximum_screen_space_error() : 16.0;
}

GlobeViewFrustumEcef PlanetaryGlobeScene::compute_camera_frustum_and_apply() {
    const double lon = camera_state_.target_longitude_rad;
    const double lat = camera_state_.target_latitude_rad;

    const EcefVec3 anchor_ecef =
        wgs84_geodetic_to_ecef(Wgs84Geodetic{lon, lat, camera_state_.target_altitude_m});
    const EcefVec3 up = wgs84_geodetic_surface_normal(anchor_ecef);

    // Orthonormal local East-North-Up (`ENU`) basis at `(lon, lat)`.
    const EcefVec3 east{-std::sin(lon), std::cos(lon), 0.0};
    const EcefVec3 north = normalize_ecef(cross_ecef(up, east), EcefVec3{0.0, 0.0, 1.0});

    const double sh = std::sin(camera_state_.heading_rad);
    const double ch = std::cos(camera_state_.heading_rad);
    const EcefVec3 forward_horiz{
        sh * east.x + ch * north.x,
        sh * east.y + ch * north.y,
        sh * east.z + ch * north.z,
    };

    const double ct = std::cos(camera_state_.tilt_rad);
    const double st = std::sin(camera_state_.tilt_rad);
    const EcefVec3 offset_dir = normalize_ecef(
        EcefVec3{
            ct * up.x - st * forward_horiz.x,
            ct * up.y - st * forward_horiz.y,
            ct * up.z - st * forward_horiz.z,
        },
        up);

    EcefVec3 eye{
        anchor_ecef.x + camera_state_.range_m * offset_dir.x,
        anchor_ecef.y + camera_state_.range_m * offset_dir.y,
        anchor_ecef.z + camera_state_.range_m * offset_dir.z,
    };

    // Enforce minimum ellipsoidal height (`>= 80 m` for regional/orbital ranges `>= 250 m`; `>= 0.15 m`
    // for close-up tactical/unit ranges `< 250 m` over positive surface elevation) to prevent subsurface clip.
    Wgs84Geodetic eye_geo = wgs84_ecef_to_geodetic(eye);
    if (camera_state_.range_m >= 250.0 && camera_state_.target_altitude_m >= 0.0) {
        if (eye_geo.height_m < 80.0) {
            eye_geo.height_m = 80.0;
            eye = wgs84_geodetic_to_ecef(eye_geo);
        }
    } else if (camera_state_.target_altitude_m >= 0.0 && eye_geo.height_m < 0.15) {
        eye_geo.height_m = 0.15;
        eye = wgs84_geodetic_to_ecef(eye_geo);
    }
    eye_ecef_ = eye;
    eye_height_m_ = eye_geo.height_m;

    const EcefVec3 dir = normalize_ecef(
        EcefVec3{anchor_ecef.x - eye.x, anchor_ecef.y - eye.y, anchor_ecef.z - eye.z},
        EcefVec3{-up.x, -up.y, -up.z});

    // When looking nearly straight down (`tilt ~ 0`), align screen-up with `forward_horiz` (`North` at `heading = 0`);
    // when tilted toward the horizon, project local geodetic `up_at_eye` orthogonal to `dir`.
    const EcefVec3 up_at_eye = wgs84_geodetic_surface_normal(eye);
    const EcefVec3 ref_up = (camera_state_.tilt_rad < 1e-3) ? forward_horiz : up_at_eye;
    const EcefVec3 right = normalize_ecef(cross_ecef(dir, ref_up), east);
    const EcefVec3 cam_up = normalize_ecef(cross_ecef(right, dir), forward_horiz);

    // Floating-Origin Camera: anchor Filament's `Camera` at `(0, 0, 0)` looking along `dir` (`up = cam_up`),
    // and adapt `[near_m, far_m]` to ellipsoidal altitude so `far / near` stays crisp across all scales.
    const double aspect = static_cast<double>(viewport_w_) / static_cast<double>(viewport_h_);
    const double vfov_rad = camera_state_.vertical_fov_deg * kDegToRad;
    const double hfov_rad = 2.0 * std::atan(std::tan(vfov_rad * 0.5) * aspect);

    const double agl_floor_m = std::max(10.0, eye_height_m_ - 18000.0);
    const double near_from_alt = std::clamp(agl_floor_m * 0.12, 2.0, 250000.0);
    const double near_m = (camera_state_.range_m < 50.0)
        ? std::clamp(camera_state_.range_m * 0.08, 0.05, 2.0)
        : near_from_alt;
    const double horizon_m = std::sqrt(std::max(0.0, 2.0 * kWgs84SemiMajorMeters * eye_height_m_ + eye_height_m_ * eye_height_m_));
    const double raw_far_m = std::max(near_m * 500.0, horizon_m + kWgs84SemiMajorMeters * 1.35);
    // Keep `far_m / near_m <= 2.5e5` (`<< 1 / FLT_EPSILON = 8.38e6`) so Filament's `float32` SIMD
    // frustum-culling planes never suffer `-(far + near)/(far - near) -> -1.0f` catastrophic cancellation
    // at `0.5..50 m` tactical/unit close-up ranges (`30 km` far plane at `near_m = 0.12 m` still exceeds horizon).
    const double far_m = std::min(near_m * 250000.0, raw_far_m);

    camera_->setProjection(
        camera_state_.vertical_fov_deg,
        aspect,
        near_m,
        far_m,
        filament::Camera::Fov::VERTICAL);
    camera_->lookAt(
        filament::math::double3{0.0, 0.0, 0.0},
        filament::math::double3{dir.x, dir.y, dir.z},
        filament::math::double3{cam_up.x, cam_up.y, cam_up.z});

    return GlobeViewFrustumEcef{
        .eye_ecef = eye,
        .direction_ecef = dir,
        .up_ecef = cam_up,
        .viewport_width = viewport_w_,
        .viewport_height = viewport_h_,
        .horizontal_fov_rad = hfov_rad,
        .vertical_fov_rad = vfov_rad,
    };
}

void* PlanetaryGlobeScene::prepare_tile_on_worker(CpuDecodedTile&& decoded) {
    auto prepared = std::make_unique<WorkerPackedMeshBundle>(pack_decoded_tile_tangents(std::move(decoded)));
    if (prepared->primitives.empty()) {
        return nullptr;
    }
    return prepared.release();
}

void* PlanetaryGlobeScene::upload_tile_on_main(void* worker_payload) {
    std::unique_ptr<WorkerPackedMeshBundle> prepared(static_cast<WorkerPackedMeshBundle*>(worker_payload));
    if (!prepared || prepared->primitives.empty()) {
        return nullptr;
    }

    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();
    auto& tm = engine.getTransformManager();

    auto* gpu_tile = new GpuTileResource();
    gpu_tile->textures.reserve(prepared->images.size());
    for (auto& img : prepared->images) {
        if (img.width > 0 && img.height > 0 && img.pixels.size() == static_cast<std::size_t>(img.width) * img.height * 4U) {
            gpu_tile->textures.push_back(
                create_srgb_rgba8_texture(engine, img.width, img.height, std::move(img.pixels)));
        } else {
            gpu_tile->textures.push_back(nullptr);
        }
    }

    filament::TextureSampler tex_sampler(
        filament::TextureSampler::MinFilter::LINEAR_MIPMAP_LINEAR,
        filament::TextureSampler::MagFilter::LINEAR,
        filament::TextureSampler::WrapMode::CLAMP_TO_EDGE);
    tex_sampler.setAnisotropy(4.0f);

    gpu_tile->primitives.reserve(prepared->primitives.size());
    for (auto& prim : prepared->primitives) {
        const std::size_t icount = prim.indices.size();

        auto* vb = create_packed_vertex_buffer(engine, std::move(prim.vertices));
        auto* ib = create_packed_index_buffer(engine, std::move(prim.indices));

        auto* mi = globe_material_->createInstance();
        filament::Texture* bound_tex = fallback_white_texture_;
        if (prim.base_color_image_index >= 0 &&
            static_cast<std::size_t>(prim.base_color_image_index) < gpu_tile->textures.size() &&
            gpu_tile->textures[static_cast<std::size_t>(prim.base_color_image_index)] != nullptr) {
            bound_tex = gpu_tile->textures[static_cast<std::size_t>(prim.base_color_image_index)];
        }
        mi->setParameter("baseColorMap", bound_tex, tex_sampler);
        mi->setParameter("baseColorFactor", prim.base_color_factor);
        mi->setParameter("metallic", prim.metallic_factor);
        mi->setParameter("roughness", prim.roughness_factor);
        mi->setParameter("reflectance", 0.5f);
        if (prim.double_sided) {
            mi->setCullingMode(filament::backend::CullingMode::NONE);
        }

        const utils::Entity entity = em.create();
        tm.create(entity);
        filament::RenderableManager::Builder(1)
            .boundingBox(filament::Box{}.set(prim.aabb_min, prim.aabb_max))
            .material(0, mi)
            .geometry(
                0,
                filament::RenderableManager::PrimitiveType::TRIANGLES,
                vb,
                ib,
                0,
                icount)
            .culling(true)
            .castShadows(false)
            .receiveShadows(false)
            .build(engine, entity);

        GpuTileResource::PrimitiveSlot slot{};
        slot.entity = entity;
        slot.vb = vb;
        slot.ib = ib;
        slot.mi = mi;
        std::memcpy(slot.primitive_to_tile_col_major, prim.primitive_to_tile_col_major, sizeof(double) * 16U);
        gpu_tile->primitives.push_back(slot);
        ++active_gpu_primitive_count_;
    }

    ++active_gpu_tile_count_;
    return gpu_tile;
}

void PlanetaryGlobeScene::free_tile_resources(void* worker_payload, void* main_render_handle) noexcept {
    if (worker_payload != nullptr) {
        delete static_cast<WorkerPackedMeshBundle*>(worker_payload);
    }
    if (main_render_handle == nullptr) {
        return;
    }

    auto* gpu_tile = static_cast<GpuTileResource*>(main_render_handle);
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();

    if (gpu_tile->in_scene && scene_ != nullptr) {
        for (const auto& slot : gpu_tile->primitives) {
            scene_->remove(slot.entity);
        }
        gpu_tile->in_scene = false;
    }
    active_scene_tiles_.erase(gpu_tile);

    for (auto& slot : gpu_tile->primitives) {
        engine.destroy(slot.entity);
        em.destroy(slot.entity);
        if (slot.mi != nullptr) {
            engine.destroy(slot.mi);
        }
        if (slot.vb != nullptr) {
            engine.destroy(slot.vb);
        }
        if (slot.ib != nullptr) {
            engine.destroy(slot.ib);
        }
        if (active_gpu_primitive_count_ > 0) {
            --active_gpu_primitive_count_;
        }
    }
    for (auto* tex : gpu_tile->textures) {
        if (tex != nullptr) {
            engine.destroy(tex);
        }
    }

    if (active_gpu_tile_count_ > 0) {
        --active_gpu_tile_count_;
    }
    delete gpu_tile;
}

TilesetFrameStats PlanetaryGlobeScene::tick_and_update(float delta_time_sec) {
    const GlobeViewFrustumEcef frustum = compute_camera_frustum_and_apply();
    if (dynamic_entities_) {
        dynamic_entities_->rebase_to_camera_eye(eye_ecef_);
    }
    last_stats_ = tileset_bridge_->update_view_and_load(frustum, delta_time_sec, scratch_visible_tiles_);

    std::unordered_set<GpuTileResource*> desired_tiles;
    desired_tiles.reserve(scratch_visible_tiles_.size());

    auto& tm = ctx_.engine().getTransformManager();

    for (const VisibleTileEntry& entry : scratch_visible_tiles_) {
        auto* gpu_tile = static_cast<GpuTileResource*>(entry.main_render_handle);
        if (gpu_tile == nullptr) {
            continue;
        }
        desired_tiles.insert(gpu_tile);

        if (!gpu_tile->in_scene) {
            for (const auto& slot : gpu_tile->primitives) {
                scene_->addEntity(slot.entity);
            }
            gpu_tile->in_scene = true;
            active_scene_tiles_.insert(gpu_tile);
        }

        // Camera-relative double-precision (`f64`) transform submission:
        // `world_from_rebased = tile_to_ecef * primitive_to_tile`, then subtract `eye_ecef_`
        // in 64-bit IEEE-754 BEFORE casting down to `filament::math::mat4f`.
        for (const auto& slot : gpu_tile->primitives) {
            double world_f64[16];
            multiply_col_major_4x4_f64(entry.tile_to_ecef_col_major, slot.primitive_to_tile_col_major, world_f64);
            world_f64[12] -= eye_ecef_.x;
            world_f64[13] -= eye_ecef_.y;
            world_f64[14] -= eye_ecef_.z;

            filament::math::mat4f rel_f32;
            float* dst = &rel_f32[0][0];
            for (int k = 0; k < 16; ++k) {
                dst[k] = static_cast<float>(world_f64[k]);
            }
            const auto t_inst = tm.getInstance(slot.entity);
            if (t_inst.isValid()) {
                tm.setTransform(t_inst, rel_f32);
            }
        }
    }

    // Hide any cached tiles that were replaced by refined children or culled this frame.
    for (auto it = active_scene_tiles_.begin(); it != active_scene_tiles_.end();) {
        GpuTileResource* tile = *it;
        if (desired_tiles.find(tile) == desired_tiles.end()) {
            for (const auto& slot : tile->primitives) {
                scene_->remove(slot.entity);
            }
            tile->in_scene = false;
            it = active_scene_tiles_.erase(it);
        } else {
            ++it;
        }
    }

    return last_stats_;
}

} // namespace our::viewport
