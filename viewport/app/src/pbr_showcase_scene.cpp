#include "pbr_showcase_scene.hpp"

#include "filament_context.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <stdexcept>

#include <backend/BufferDescriptor.h>
#include <filament/Box.h>
#include <filament/Color.h>
#include <filament/Exposure.h>
#include <filament/LightManager.h>
#include <filament/RenderableManager.h>
#include <filament/TransformManager.h>
#include <filament/Viewport.h>
#include <geometry/SurfaceOrientation.h>
#include <math/mat4.h>
#include <math/quat.h>
#include <math/vec3.h>
#include <math/vec4.h>
#include <utils/EntityManager.h>

namespace our::viewport {
namespace {

struct PbrVertex {
    filament::math::float3 position;
    filament::math::short4 tangent_quat;
};

static_assert(sizeof(PbrVertex) == 20, "PbrVertex layout must be tightly 20 bytes");

void upload_vertices_owned(
    filament::Engine& engine,
    filament::VertexBuffer* vb,
    std::vector<PbrVertex>&& verts) {
    const std::size_t byte_size = verts.size() * sizeof(PbrVertex);
    auto* heap_copy = new std::vector<PbrVertex>(std::move(verts));
    vb->setBufferAt(
        engine,
        0,
        filament::backend::BufferDescriptor(
            heap_copy->data(),
            byte_size,
            [](void* /*buf*/, std::size_t /*size*/, void* user) {
                delete static_cast<std::vector<PbrVertex>*>(user);
            },
            heap_copy));
}

void upload_indices_owned(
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

std::vector<filament::math::short4> build_tangent_quats(
    const std::vector<filament::math::float3>& positions,
    const std::vector<filament::math::float3>& normals,
    const std::vector<filament::math::float2>& uvs,
    const std::vector<filament::math::uint3>& triangles) {
    auto* orient = filament::geometry::SurfaceOrientation::Builder()
                       .vertexCount(positions.size())
                       .normals(normals.data())
                       .positions(positions.data())
                       .uvs(uvs.data())
                       .triangleCount(triangles.size())
                       .triangles(triangles.data())
                       .build();
    if (orient == nullptr) {
        throw std::runtime_error("geometry::SurfaceOrientation::Builder::build returned nullptr");
    }
    std::vector<filament::math::short4> quats(positions.size());
    orient->getQuats(quats.data(), quats.size());
    delete orient;
    return quats;
}

} // namespace

OrbitCameraState OrbitCameraState::default_for_mode(SceneMode mode) noexcept {
    OrbitCameraState cam{};
    if (mode == SceneMode::InstancedField) {
        cam.azimuth_rad = 0.58;
        cam.elevation_rad = 0.44;
        cam.distance_m = 82.0;
        cam.target_x = 0.0;
        cam.target_y = 0.0;
        cam.target_z = 0.0;
        cam.vertical_fov_deg = 48.0;
        cam.near_m = 0.5;
        cam.far_m = 450.0;
    }
    return cam;
}

PbrShowcaseScene::PbrShowcaseScene(
    FilamentContext& ctx,
    std::uint32_t initial_width,
    std::uint32_t initial_height,
    SceneMode mode,
    std::size_t target_instance_count,
    GraphicsQualityPreset initial_quality)
    : ctx_(ctx)
    , mode_(mode)
    , quality_preset_(initial_quality)
    , last_camera_(OrbitCameraState::default_for_mode(mode))
    , viewport_w_(std::max(1U, initial_width))
    , viewport_h_(std::max(1U, initial_height)) {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();

    max_hw_auto_instances_ = std::max<std::size_t>(1U, engine.getMaxAutomaticInstances());

    scene_ = engine.createScene();
    view_ = engine.createView();
    camera_entity_ = em.create();
    camera_ = engine.createCamera(camera_entity_);

    // Physically plausible outdoor exposure (Sunny-16 baseline: f/16, 1/125s, ISO 100).
    camera_->setExposure(16.0f, 1.0f / 125.0f, 100.0f);

    skybox_ = filament::Skybox::Builder()
                  .color({0.035f, 0.065f, 0.135f, 1.0f})
                  .showSun(true)
                  .build(engine);
    scene_->setSkybox(skybox_);

    static constexpr filament::math::float3 kIrradianceSh[9] = {
        { 0.72f,  0.80f,  0.95f},
        { 0.28f,  0.35f,  0.50f},
        { 0.06f,  0.06f,  0.07f},
        { 0.05f,  0.05f,  0.04f},
        { 0.02f,  0.02f,  0.03f},
        { 0.03f,  0.04f,  0.05f},
        {-0.04f, -0.04f, -0.05f},
        { 0.01f,  0.01f,  0.01f},
        { 0.02f,  0.02f,  0.01f},
    };
    indirect_light_ = filament::IndirectLight::Builder()
                          .irradiance(3, kIrradianceSh)
                          .intensity(28000.0f)
                          .build(engine);
    scene_->setIndirectLight(indirect_light_);

    sun_entity_ = em.create();
    filament::LightManager::Builder(filament::LightManager::Type::SUN)
        .color(filament::Color::cct(5800.0f))
        .intensity(110000.0f)
        .direction({-0.45f, -0.74f, -0.50f})
        .castShadows(true)
        .sunAngularRadius(0.545f)
        .build(engine, sun_entity_);
    scene_->addEntity(sun_entity_);

    pbr_material_ = ctx_.load_material("pbr_standard.filamat");
    if (mode_ == SceneMode::Calibration15) {
        build_sphere_mesh(48, 32, 0.85f);
        build_ground_disc_mesh(72, 12.0f);
        populate_calibration_grid();
    } else {
        // 14 x 10 UV sphere = 140 triangles per instance -> 1.4M lit & shadowed triangles at 10,000 instances!
        build_sphere_mesh(14, 10, 0.55f);
        build_ground_disc_mesh(96, 175.0f);
        populate_instanced_field(std::max<std::size_t>(1U, target_instance_count));
    }

    view_->setScene(scene_);
    view_->setCamera(camera_);
    view_->setPostProcessingEnabled(true);

    resize(viewport_w_, viewport_h_);
    update_sun_light(SunLightState{});
    (void)set_quality_preset(quality_preset_, false);
}

PbrShowcaseScene::~PbrShowcaseScene() {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();

    engine.flushAndWait();

    // Dissociate Camera and Scene from View BEFORE destroying them (`View.h:194`).
    if (view_ != nullptr) {
        view_->setCamera(nullptr);
        view_->setScene(nullptr);
    }

    // Destroy Renderable entities BEFORE destroying their associated `InstanceBuffer`s (`RenderableManager.h:634`).
    for (auto entity : renderable_entities_) {
        scene_->remove(entity);
        engine.destroy(entity);
        em.destroy(entity);
    }
    renderable_entities_.clear();

    for (auto& batch : instance_batches_) {
        if (batch.instance_buffer != nullptr) {
            engine.destroy(batch.instance_buffer);
            batch.instance_buffer = nullptr;
        }
    }
    instance_batches_.clear();

    if (!sun_entity_.isNull()) {
        scene_->remove(sun_entity_);
        engine.destroy(sun_entity_);
        em.destroy(sun_entity_);
    }

    for (auto* mi : material_instances_) {
        engine.destroy(mi);
    }
    material_instances_.clear();

    if (pbr_material_ != nullptr) {
        engine.destroy(pbr_material_);
    }
    if (sphere_vb_ != nullptr) {
        engine.destroy(sphere_vb_);
    }
    if (sphere_ib_ != nullptr) {
        engine.destroy(sphere_ib_);
    }
    if (ground_vb_ != nullptr) {
        engine.destroy(ground_vb_);
    }
    if (ground_ib_ != nullptr) {
        engine.destroy(ground_ib_);
    }
    if (indirect_light_ != nullptr) {
        engine.destroy(indirect_light_);
    }
    if (skybox_ != nullptr) {
        engine.destroy(skybox_);
    }
    if (view_ != nullptr) {
        engine.destroy(view_);
    }
    if (scene_ != nullptr) {
        engine.destroy(scene_);
    }
    if (camera_ != nullptr) {
        engine.destroyCameraComponent(camera_entity_);
        em.destroy(camera_entity_);
    }
}

void PbrShowcaseScene::resize(std::uint32_t width, std::uint32_t height) {
    viewport_w_ = std::max(1U, width);
    viewport_h_ = std::max(1U, height);
    view_->setViewport({0, 0, viewport_w_, viewport_h_});
    // Single Canonical Entry: delegate projection update through `update_camera(last_camera_)`.
    update_camera(last_camera_);
}

void PbrShowcaseScene::update_camera(const OrbitCameraState& cam) {
    last_camera_ = cam;
    const double aspect = static_cast<double>(viewport_w_) / static_cast<double>(viewport_h_);
    camera_->setProjection(cam.vertical_fov_deg, aspect, cam.near_m, cam.far_m, filament::Camera::Fov::VERTICAL);

    const double cos_el = std::cos(cam.elevation_rad);
    const double eye_x = cam.target_x + cam.distance_m * cos_el * std::sin(cam.azimuth_rad);
    const double eye_y = cam.target_y + cam.distance_m * std::sin(cam.elevation_rad);
    const double eye_z = cam.target_z + cam.distance_m * cos_el * std::cos(cam.azimuth_rad);

    camera_->lookAt(
        filament::math::double3{eye_x, eye_y, eye_z},
        filament::math::double3{cam.target_x, cam.target_y, cam.target_z},
        filament::math::double3{0.0, 1.0, 0.0});
}

void PbrShowcaseScene::update_sun_light(const SunLightState& sun) {
    auto& lm = ctx_.engine().getLightManager();
    const auto inst = lm.getInstance(sun_entity_);
    if (!inst) {
        return;
    }
    constexpr float kDegToRad = static_cast<float>(std::numbers::pi / 180.0);
    const float el = sun.elevation_deg * kDegToRad;
    const float az = sun.azimuth_deg * kDegToRad;
    const filament::math::float3 dir = normalize(filament::math::float3{
        -std::cos(el) * std::sin(az),
        -std::sin(el),
        -std::cos(el) * std::cos(az),
    });
    lm.setDirection(inst, dir);
    lm.setIntensity(inst, sun.illuminance_lux);
    lm.setColor(inst, filament::Color::cct(sun.color_temp_kelvin));
}

PresetSwitchMetrics PbrShowcaseScene::set_quality_preset(
    GraphicsQualityPreset preset,
    bool flush_and_measure_first_frame) {
    quality_preset_ = preset;
    return apply_quality_preset(
        ctx_,
        *view_,
        sun_entity_,
        preset,
        static_cast<float>(last_camera_.near_m),
        static_cast<float>(last_camera_.far_m),
        flush_and_measure_first_frame);
}

void PbrShowcaseScene::animate_instanced_batches(float phase_rad, std::size_t max_batches_to_animate) {
    const std::size_t count = std::min(max_batches_to_animate, instance_batches_.size());
    for (std::size_t b = 0; b < count; ++b) {
        auto& batch = instance_batches_[b];
        const std::size_t n = batch.base_transforms.size();
        for (std::size_t i = 0; i < n; ++i) {
            filament::math::mat4f m = batch.base_transforms[i];
            const float wave = 1.15f * std::sin(phase_rad + static_cast<float>(b * 0.35 + i * 0.21));
            m[3].y += wave;
            batch.scratch_transforms[i] = m;
        }
        batch.instance_buffer->setLocalTransforms(batch.scratch_transforms.data(), n, 0);
    }
}

void PbrShowcaseScene::build_sphere_mesh(std::uint32_t slices, std::uint32_t stacks, float radius) {
    std::vector<filament::math::float3> positions;
    std::vector<filament::math::float3> normals;
    std::vector<filament::math::float2> uvs;
    std::vector<filament::math::uint3> tris;

    const std::size_t vert_count = static_cast<std::size_t>(stacks + 1U) * (slices + 1U);
    positions.reserve(vert_count);
    normals.reserve(vert_count);
    uvs.reserve(vert_count);

    constexpr float kPi = static_cast<float>(std::numbers::pi);
    for (std::uint32_t i = 0; i <= stacks; ++i) {
        const float v = static_cast<float>(i) / static_cast<float>(stacks);
        const float phi = v * kPi;
        const float sin_phi = std::sin(phi);
        const float cos_phi = std::cos(phi);
        for (std::uint32_t j = 0; j <= slices; ++j) {
            const float u = static_cast<float>(j) / static_cast<float>(slices);
            const float theta = u * 2.0f * kPi;
            const filament::math::float3 n{
                sin_phi * std::cos(theta),
                cos_phi,
                sin_phi * std::sin(theta),
            };
            positions.push_back(n * radius);
            normals.push_back(n);
            uvs.push_back({u, v});
        }
    }

    std::vector<std::uint32_t> indices;
    indices.reserve(static_cast<std::size_t>(stacks) * slices * 6U);
    for (std::uint32_t i = 0; i < stacks; ++i) {
        for (std::uint32_t j = 0; j < slices; ++j) {
            const std::uint32_t row1 = i * (slices + 1U);
            const std::uint32_t row2 = (i + 1U) * (slices + 1U);
            const std::uint32_t a = row1 + j;
            const std::uint32_t b = row2 + j;
            const std::uint32_t c = row2 + j + 1U;
            const std::uint32_t d = row1 + j + 1U;
            tris.push_back({a, c, b});
            tris.push_back({a, d, c});
            indices.insert(indices.end(), {a, c, b, a, d, c});
        }
    }

    const auto quats = build_tangent_quats(positions, normals, uvs, tris);
    std::vector<PbrVertex> verts(positions.size());
    for (std::size_t k = 0; k < positions.size(); ++k) {
        verts[k] = PbrVertex{positions[k], quats[k]};
    }

    auto& engine = ctx_.engine();
    sphere_vb_ = filament::VertexBuffer::Builder()
                     .vertexCount(static_cast<std::uint32_t>(verts.size()))
                     .bufferCount(1)
                     .attribute(
                         filament::VertexAttribute::POSITION,
                         0,
                         filament::VertexBuffer::AttributeType::FLOAT3,
                         offsetof(PbrVertex, position),
                         sizeof(PbrVertex))
                     .attribute(
                         filament::VertexAttribute::TANGENTS,
                         0,
                         filament::VertexBuffer::AttributeType::SHORT4,
                         offsetof(PbrVertex, tangent_quat),
                         sizeof(PbrVertex))
                     .normalized(filament::VertexAttribute::TANGENTS)
                     .build(engine);
    sphere_index_count_ = indices.size();
    sphere_ib_ = filament::IndexBuffer::Builder()
                     .indexCount(static_cast<std::uint32_t>(sphere_index_count_))
                     .bufferType(filament::IndexBuffer::IndexType::UINT)
                     .build(engine);

    upload_vertices_owned(engine, sphere_vb_, std::move(verts));
    upload_indices_owned(engine, sphere_ib_, std::move(indices));
}

void PbrShowcaseScene::build_ground_disc_mesh(std::uint32_t segments, float radius) {
    std::vector<filament::math::float3> positions;
    std::vector<filament::math::float3> normals;
    std::vector<filament::math::float2> uvs;
    std::vector<filament::math::uint3> tris;

    positions.push_back({0.0f, 0.0f, 0.0f});
    normals.push_back({0.0f, 1.0f, 0.0f});
    uvs.push_back({0.5f, 0.5f});

    constexpr float kTwoPi = static_cast<float>(2.0 * std::numbers::pi);
    for (std::uint32_t i = 0; i <= segments; ++i) {
        const float angle = (static_cast<float>(i) / static_cast<float>(segments)) * kTwoPi;
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        positions.push_back({radius * c, 0.0f, radius * s});
        normals.push_back({0.0f, 1.0f, 0.0f});
        uvs.push_back({0.5f + 0.5f * c, 0.5f + 0.5f * s});
    }

    std::vector<std::uint32_t> indices;
    indices.reserve(static_cast<std::size_t>(segments) * 3U);
    for (std::uint32_t i = 1; i <= segments; ++i) {
        tris.push_back({0U, i + 1U, i});
        indices.insert(indices.end(), {0U, i + 1U, i});
    }

    const auto quats = build_tangent_quats(positions, normals, uvs, tris);
    std::vector<PbrVertex> verts(positions.size());
    for (std::size_t k = 0; k < positions.size(); ++k) {
        verts[k] = PbrVertex{positions[k], quats[k]};
    }

    auto& engine = ctx_.engine();
    ground_vb_ = filament::VertexBuffer::Builder()
                     .vertexCount(static_cast<std::uint32_t>(verts.size()))
                     .bufferCount(1)
                     .attribute(
                         filament::VertexAttribute::POSITION,
                         0,
                         filament::VertexBuffer::AttributeType::FLOAT3,
                         offsetof(PbrVertex, position),
                         sizeof(PbrVertex))
                     .attribute(
                         filament::VertexAttribute::TANGENTS,
                         0,
                         filament::VertexBuffer::AttributeType::SHORT4,
                         offsetof(PbrVertex, tangent_quat),
                         sizeof(PbrVertex))
                     .normalized(filament::VertexAttribute::TANGENTS)
                     .build(engine);
    ground_index_count_ = indices.size();
    ground_ib_ = filament::IndexBuffer::Builder()
                     .indexCount(static_cast<std::uint32_t>(ground_index_count_))
                     .bufferType(filament::IndexBuffer::IndexType::UINT)
                     .build(engine);

    upload_vertices_owned(engine, ground_vb_, std::move(verts));
    upload_indices_owned(engine, ground_ib_, std::move(indices));
}

void PbrShowcaseScene::populate_calibration_grid() {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();
    auto& tm = engine.getTransformManager();

    auto* ground_mi = pbr_material_->createInstance();
    ground_mi->setParameter("baseColor", filament::RgbType::sRGB, filament::math::float3{0.22f, 0.25f, 0.29f});
    ground_mi->setParameter("metallic", 0.0f);
    ground_mi->setParameter("roughness", 0.78f);
    ground_mi->setParameter("reflectance", 0.45f);
    ground_mi->setParameter("clearCoat", 0.0f);
    ground_mi->setParameter("clearCoatRoughness", 0.5f);
    material_instances_.push_back(ground_mi);

    const utils::Entity ground_entity = em.create();
    filament::RenderableManager::Builder(1)
        .boundingBox(filament::Box{}.set({-12.0f, -0.05f, -12.0f}, {12.0f, 0.05f, 12.0f}))
        .material(0, ground_mi)
        .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES, ground_vb_, ground_ib_, 0, ground_index_count_)
        .culling(true)
        .receiveShadows(true)
        .castShadows(false)
        .build(engine, ground_entity);
    tm.create(ground_entity, {}, filament::math::mat4f::translation(filament::math::float3{0.0f, -0.90f, 0.0f}));
    scene_->addEntity(ground_entity);
    renderable_entities_.push_back(ground_entity);

    static constexpr float kRoughnessCols[5] = {0.08f, 0.26f, 0.48f, 0.72f, 0.94f};
    static constexpr float kMetallicRows[3] = {1.0f, 0.5f, 0.0f};
    static constexpr filament::math::float3 kRowAlbedoSrgb[3] = {
        {0.92f, 0.78f, 0.48f},
        {0.38f, 0.68f, 0.92f},
        {0.86f, 0.30f, 0.24f},
    };

    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 5; ++col) {
            auto* mi = pbr_material_->createInstance();
            mi->setParameter("baseColor", filament::RgbType::sRGB, kRowAlbedoSrgb[row]);
            mi->setParameter("metallic", kMetallicRows[row]);
            mi->setParameter("roughness", kRoughnessCols[col]);
            mi->setParameter("reflectance", 0.5f);
            mi->setParameter("clearCoat", row == 2 ? 0.65f : 0.0f);
            mi->setParameter("clearCoatRoughness", 0.12f);
            material_instances_.push_back(mi);

            const utils::Entity sphere = em.create();
            filament::RenderableManager::Builder(1)
                .boundingBox(filament::Box{}.set({-0.9f, -0.9f, -0.9f}, {0.9f, 0.9f, 0.9f}))
                .material(0, mi)
                .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES, sphere_vb_, sphere_ib_, 0, sphere_index_count_)
                .culling(true)
                .receiveShadows(true)
                .castShadows(true)
                .build(engine, sphere);

            const float x = (static_cast<float>(col) - 2.0f) * 2.15f;
            const float z = (static_cast<float>(row) - 1.0f) * 2.15f;
            tm.create(sphere, {}, filament::math::mat4f::translation(filament::math::float3{x, 0.0f, z}));
            scene_->addEntity(sphere);
            renderable_entities_.push_back(sphere);
        }
    }
    total_instance_count_ = 15U;
}

void PbrShowcaseScene::populate_instanced_field(std::size_t target_count) {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();
    auto& tm = engine.getTransformManager();

    // 1. Wide 350 m diameter shadow-receiving reference ground plane.
    auto* ground_mi = pbr_material_->createInstance();
    ground_mi->setParameter("baseColor", filament::RgbType::sRGB, filament::math::float3{0.28f, 0.31f, 0.35f});
    ground_mi->setParameter("metallic", 0.0f);
    ground_mi->setParameter("roughness", 0.82f);
    ground_mi->setParameter("reflectance", 0.40f);
    ground_mi->setParameter("clearCoat", 0.0f);
    ground_mi->setParameter("clearCoatRoughness", 0.5f);
    material_instances_.push_back(ground_mi);

    const utils::Entity ground_entity = em.create();
    filament::RenderableManager::Builder(1)
        .boundingBox(filament::Box{}.set({-180.0f, -0.1f, -180.0f}, {180.0f, 0.1f, 180.0f}))
        .material(0, ground_mi)
        .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES, ground_vb_, ground_ib_, 0, ground_index_count_)
        .culling(true)
        .receiveShadows(true)
        .castShadows(false)
        .build(engine, ground_entity);
    tm.create(ground_entity, {}, filament::math::mat4f::translation(filament::math::float3{0.0f, -1.2f, 0.0f}));
    scene_->addEntity(ground_entity);
    renderable_entities_.push_back(ground_entity);

    // 2. 4 distinct PBR material palettes rotated across spatially coherent tile batches.
    static constexpr filament::math::float3 kBatchAlbedos[4] = {
        {0.88f, 0.74f, 0.44f},
        {0.36f, 0.67f, 0.91f},
        {0.84f, 0.34f, 0.27f},
        {0.58f, 0.78f, 0.54f},
    };
    static constexpr float kBatchMetallic[4] = {0.90f, 0.55f, 0.05f, 0.25f};
    static constexpr float kBatchRoughness[4] = {0.22f, 0.32f, 0.26f, 0.48f};
    for (int p = 0; p < 4; ++p) {
        auto* mi = pbr_material_->createInstance();
        mi->setParameter("baseColor", filament::RgbType::sRGB, kBatchAlbedos[p]);
        mi->setParameter("metallic", kBatchMetallic[p]);
        mi->setParameter("roughness", kBatchRoughness[p]);
        mi->setParameter("reflectance", 0.5f);
        mi->setParameter("clearCoat", p == 2 ? 0.5f : 0.0f);
        mi->setParameter("clearCoatRoughness", 0.15f);
        material_instances_.push_back(mi);
    }

    // Arrange `target_count` instances in a square 2D grid (`cols x rows`) and group spatially into
    // `tile_side x tile_side` (`<= max_hw_auto_instances_`) local chunks so frustum & CSM cascade culling
    // can reject off-screen tiles cleanly!
    const auto grid_cols = static_cast<std::size_t>(std::ceil(std::sqrt(static_cast<double>(target_count))));
    const auto grid_rows = (target_count + grid_cols - 1U) / grid_cols;
    const auto tile_side = std::max<std::size_t>(
        1U,
        static_cast<std::size_t>(std::floor(std::sqrt(static_cast<double>(max_hw_auto_instances_)))));
    constexpr float kSpacingM = 2.25f;
    const float half_w = 0.5f * static_cast<float>(grid_cols - 1U) * kSpacingM;
    const float half_d = 0.5f * static_cast<float>(grid_rows - 1U) * kSpacingM;

    std::size_t emitted = 0;
    std::size_t batch_serial = 0;
    for (std::size_t tr = 0; tr < grid_rows && emitted < target_count; tr += tile_side) {
        for (std::size_t tc = 0; tc < grid_cols && emitted < target_count; tc += tile_side) {
            std::vector<filament::math::mat4f> transforms;
            transforms.reserve(max_hw_auto_instances_);

            filament::math::float3 bmin{
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max()};
            filament::math::float3 bmax{
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest()};

            for (std::size_t dr = 0; dr < tile_side && (tr + dr) < grid_rows && emitted < target_count; ++dr) {
                for (std::size_t dc = 0; dc < tile_side && (tc + dc) < grid_cols && emitted < target_count; ++dc) {
                    const std::size_t r = tr + dr;
                    const std::size_t c = tc + dc;
                    const float x = static_cast<float>(c) * kSpacingM - half_w;
                    const float z = static_cast<float>(r) * kSpacingM - half_d;
                    // Gentle elevation undulation so instances cast visible CSM shadows across neighbors and ground!
                    const float y = 0.45f + 0.85f * std::sin(0.08f * x) * std::cos(0.08f * z);

                    transforms.push_back(filament::math::mat4f::translation(filament::math::float3{x, y, z}));
                    bmin = min(bmin, filament::math::float3{x - 1.2f, y - 2.5f, z - 1.2f});
                    bmax = max(bmax, filament::math::float3{x + 1.2f, y + 2.5f, z + 1.2f});
                    ++emitted;
                }
            }

            if (transforms.empty()) {
                continue;
            }

            auto* inst_buf = filament::InstanceBuffer::Builder(transforms.size())
                                 .localTransforms(transforms.data())
                                 .build(engine);

            auto* batch_mi = material_instances_[1U + (batch_serial % 4U)];
            ++batch_serial;

            const utils::Entity batch_entity = em.create();
            filament::RenderableManager::Builder(1)
                .boundingBox(filament::Box{}.set(bmin, bmax))
                .material(0, batch_mi)
                .geometry(
                    0,
                    filament::RenderableManager::PrimitiveType::TRIANGLES,
                    sphere_vb_,
                    sphere_ib_,
                    0,
                    sphere_index_count_)
                .instances(transforms.size(), inst_buf)
                .culling(true)
                .receiveShadows(true)
                .castShadows(true)
                .build(engine, batch_entity);
            tm.create(batch_entity);
            scene_->addEntity(batch_entity);
            renderable_entities_.push_back(batch_entity);

            InstancedTileBatch batch{};
            batch.entity = batch_entity;
            batch.instance_buffer = inst_buf;
            batch.scratch_transforms = transforms;
            batch.base_transforms = std::move(transforms);
            instance_batches_.push_back(std::move(batch));
        }
    }
    total_instance_count_ = emitted;
}

} // namespace our::viewport
