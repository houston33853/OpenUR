#include "planetary_globe_scene.hpp"

#include "filament_context.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstring>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <backend/BufferDescriptor.h>
#include <backend/PixelBufferDescriptor.h>
#include <filament/Box.h>
#include <filament/Color.h>
#include <filament/IndexBuffer.h>
#include <filament/LightManager.h>
#include <filament/MaterialInstance.h>
#include <filament/RenderableManager.h>
#include <filament/TextureSampler.h>
#include <filament/TransformManager.h>
#include <filament/VertexBuffer.h>
#include <filament/Viewport.h>
#include <geometry/SurfaceOrientation.h>
#include <math/mat4.h>
#include <math/vec2.h>
#include <math/vec3.h>
#include <math/vec4.h>
#include <utils/EntityManager.h>

namespace our::viewport {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;

struct GlobeTileVertex {
    filament::math::float3 position;     // 12 bytes (offset 0)
    filament::math::short4 tangent_quat; //  8 bytes (offset 12)
    filament::math::float2 uv0;          //  8 bytes (offset 20)
    filament::math::ubyte4 color;        //  4 bytes (offset 28)
};
static_assert(sizeof(GlobeTileVertex) == 32, "GlobeTileVertex must be tightly packed to 32 bytes");

struct WorkerPreparedPrimitive {
    std::vector<GlobeTileVertex> vertices;
    std::vector<std::uint32_t> indices;
    filament::math::float3 aabb_min{0.0f};
    filament::math::float3 aabb_max{0.0f};
    double primitive_to_tile_col_major[16] = {};
    filament::math::float4 base_color_factor{1.0f};
    float metallic_factor = 0.0f;
    float roughness_factor = 0.85f;
    bool double_sided = false;
    std::int32_t base_color_image_index = -1;
};

struct WorkerPreparedTile {
    std::vector<CpuRgba8Image> images;
    std::vector<WorkerPreparedPrimitive> primitives;
};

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

void upload_tile_vertices_owned(
    filament::Engine& engine,
    filament::VertexBuffer* vb,
    std::vector<GlobeTileVertex>&& verts) {
    const std::size_t byte_size = verts.size() * sizeof(GlobeTileVertex);
    auto* heap_copy = new std::vector<GlobeTileVertex>(std::move(verts));
    vb->setBufferAt(
        engine,
        0,
        filament::backend::BufferDescriptor(
            heap_copy->data(),
            byte_size,
            [](void* /*buf*/, std::size_t /*size*/, void* user) {
                delete static_cast<std::vector<GlobeTileVertex>*>(user);
            },
            heap_copy));
}

void upload_tile_indices_owned(
    filament::Engine& engine,
    filament::IndexBuffer* ib,
    std::vector<std::uint32_t>&& indices) {
    const std::size_t byte_size = indices.size() * sizeof(std::uint32_t);
    auto* heap_copy = new std::vector<std::uint32_t>(std::move(indices));
    ib->setBuffer(
        engine,
        filament::backend::BufferDescriptor(
            heap_copy->data(),
            byte_size,
            [](void* /*buf*/, std::size_t /*size*/, void* user) {
                delete static_cast<std::vector<std::uint32_t>*>(user);
            },
            heap_copy));
}

filament::Texture* create_srgb_rgba8_texture(
    filament::Engine& engine,
    std::uint32_t width,
    std::uint32_t height,
    std::vector<std::uint8_t>&& pixels) {
    const std::uint32_t max_dim = std::max({1U, width, height});
    const auto mip_levels = static_cast<std::uint8_t>(std::bit_width(max_dim));
    auto* tex = filament::Texture::Builder()
                    .width(width)
                    .height(height)
                    .levels(mip_levels)
                    .sampler(filament::Texture::Sampler::SAMPLER_2D)
                    .format(filament::Texture::InternalFormat::SRGB8_A8)
                    .usage(
                        filament::Texture::Usage::DEFAULT |
                        filament::Texture::Usage::GEN_MIPMAPPABLE)
                    .build(engine);
    const std::size_t byte_size = pixels.size();
    auto* heap_pixels = new std::vector<std::uint8_t>(std::move(pixels));
    tex->setImage(
        engine,
        0,
        filament::backend::PixelBufferDescriptor(
            heap_pixels->data(),
            byte_size,
            filament::backend::PixelDataFormat::RGBA,
            filament::backend::PixelDataType::UBYTE,
            [](void* /*buf*/, std::size_t /*size*/, void* user) {
                delete static_cast<std::vector<std::uint8_t>*>(user);
            },
            heap_pixels));
    if (mip_levels > 1U) {
        tex->generateMipmaps(engine);
    }
    return tex;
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
    tileset_bridge_ = std::make_unique<CesiumTilesetBridge>(tileset_config, std::move(callbacks));
}

PlanetaryGlobeScene::~PlanetaryGlobeScene() {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();

    // Destroy `CesiumTilesetBridge` FIRST so all loaded/in-flight tiles fire `free_tile_resources`
    // while `engine`, `scene_`, `globe_material_`, and `fallback_white_texture_` are still alive.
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
    camera_state_.range_m = std::clamp(camera_state_.range_m, 250.0, 28000000.0);
    camera_state_.heading_rad = std::remainder(camera_state_.heading_rad, 2.0 * kPi);
    camera_state_.tilt_rad = std::clamp(camera_state_.tilt_rad, 0.0, 1.32);
    camera_state_.vertical_fov_deg = std::clamp(camera_state_.vertical_fov_deg, 15.0, 90.0);
    (void)compute_camera_frustum_and_apply();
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

    const EcefVec3 anchor_ecef = wgs84_geodetic_to_ecef(Wgs84Geodetic{lon, lat, 0.0});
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

    // Enforce minimum ellipsoidal height (`>= 80 m`) so high tilt angles at low range never clip sub-surface.
    Wgs84Geodetic eye_geo = wgs84_ecef_to_geodetic(eye);
    if (eye_geo.height_m < 80.0) {
        eye_geo.height_m = 80.0;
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
    const double near_m = std::clamp(agl_floor_m * 0.12, 2.0, 250000.0);
    const double horizon_m = std::sqrt(std::max(0.0, 2.0 * kWgs84SemiMajorMeters * eye_height_m_ + eye_height_m_ * eye_height_m_));
    const double far_m = std::max(near_m * 500.0, horizon_m + kWgs84SemiMajorMeters * 1.35);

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
    auto* prepared = new WorkerPreparedTile();
    prepared->images = std::move(decoded.images);
    prepared->primitives.reserve(decoded.primitives.size());

    for (auto& src : decoded.primitives) {
        const std::size_t vcount = src.positions_xyz.size() / 3U;
        const std::size_t tri_count = src.indices.size() / 3U;
        if (vcount == 0 || tri_count == 0) {
            continue;
        }

        const auto* pos_ptr = reinterpret_cast<const filament::math::float3*>(src.positions_xyz.data());
        const auto* norm_ptr = reinterpret_cast<const filament::math::float3*>(src.normals_xyz.data());
        const auto* uv_ptr = reinterpret_cast<const filament::math::float2*>(src.uvs_xy.data());
        const auto* tri_ptr = reinterpret_cast<const filament::math::uint3*>(src.indices.data());

        auto* orient = filament::geometry::SurfaceOrientation::Builder()
                           .vertexCount(vcount)
                           .positions(pos_ptr)
                           .normals(norm_ptr)
                           .uvs(uv_ptr)
                           .triangleCount(tri_count)
                           .triangles(tri_ptr)
                           .build();
        if (orient == nullptr) {
            continue;
        }
        std::vector<filament::math::short4> quats(vcount);
        orient->getQuats(quats.data(), vcount);
        delete orient;

        WorkerPreparedPrimitive dst{};
        dst.vertices.resize(vcount);
        for (std::size_t i = 0; i < vcount; ++i) {
            dst.vertices[i] = GlobeTileVertex{
                .position = pos_ptr[i],
                .tangent_quat = quats[i],
                .uv0 = uv_ptr[i],
                .color = filament::math::ubyte4{
                    src.colors_rgba8[i * 4U + 0U],
                    src.colors_rgba8[i * 4U + 1U],
                    src.colors_rgba8[i * 4U + 2U],
                    src.colors_rgba8[i * 4U + 3U],
                },
            };
        }
        dst.indices = std::move(src.indices);
        dst.aabb_min = filament::math::float3{src.local_aabb_min[0], src.local_aabb_min[1], src.local_aabb_min[2]};
        dst.aabb_max = filament::math::float3{src.local_aabb_max[0], src.local_aabb_max[1], src.local_aabb_max[2]};
        std::memcpy(dst.primitive_to_tile_col_major, src.primitive_to_tile_col_major, sizeof(double) * 16U);
        dst.base_color_factor = filament::math::float4{
            src.base_color_factor[0],
            src.base_color_factor[1],
            src.base_color_factor[2],
            src.base_color_factor[3],
        };
        dst.metallic_factor = src.metallic_factor;
        dst.roughness_factor = src.roughness_factor;
        dst.double_sided = src.double_sided;
        dst.base_color_image_index = src.base_color_image_index;

        prepared->primitives.push_back(std::move(dst));
    }

    if (prepared->primitives.empty()) {
        delete prepared;
        return nullptr;
    }
    return prepared;
}

void* PlanetaryGlobeScene::upload_tile_on_main(void* worker_payload) {
    std::unique_ptr<WorkerPreparedTile> prepared(static_cast<WorkerPreparedTile*>(worker_payload));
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
        const std::size_t vcount = prim.vertices.size();
        const std::size_t icount = prim.indices.size();

        auto* vb = filament::VertexBuffer::Builder()
                       .vertexCount(static_cast<std::uint32_t>(vcount))
                       .bufferCount(1)
                       .attribute(
                           filament::VertexAttribute::POSITION,
                           0,
                           filament::VertexBuffer::AttributeType::FLOAT3,
                           offsetof(GlobeTileVertex, position),
                           sizeof(GlobeTileVertex))
                       .attribute(
                           filament::VertexAttribute::TANGENTS,
                           0,
                           filament::VertexBuffer::AttributeType::SHORT4,
                           offsetof(GlobeTileVertex, tangent_quat),
                           sizeof(GlobeTileVertex))
                       .normalized(filament::VertexAttribute::TANGENTS)
                       .attribute(
                           filament::VertexAttribute::UV0,
                           0,
                           filament::VertexBuffer::AttributeType::FLOAT2,
                           offsetof(GlobeTileVertex, uv0),
                           sizeof(GlobeTileVertex))
                       .attribute(
                           filament::VertexAttribute::COLOR,
                           0,
                           filament::VertexBuffer::AttributeType::UBYTE4,
                           offsetof(GlobeTileVertex, color),
                           sizeof(GlobeTileVertex))
                       .normalized(filament::VertexAttribute::COLOR)
                       .build(engine);
        upload_tile_vertices_owned(engine, vb, std::move(prim.vertices));

        auto* ib = filament::IndexBuffer::Builder()
                       .indexCount(static_cast<std::uint32_t>(icount))
                       .bufferType(filament::IndexBuffer::IndexType::UINT)
                       .build(engine);
        upload_tile_indices_owned(engine, ib, std::move(prim.indices));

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
        delete static_cast<WorkerPreparedTile*>(worker_payload);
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
