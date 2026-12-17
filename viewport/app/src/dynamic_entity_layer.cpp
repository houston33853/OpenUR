#include "dynamic_entity_layer.hpp"

#include "filament_context.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>
#include <vector>

#include <filament/Box.h>
#include <filament/Engine.h>
#include <filament/RenderableManager.h>
#include <filament/TextureSampler.h>
#include <filament/TransformManager.h>
#include <geometry/SurfaceOrientation.h>
#include <math/vec2.h>
#include <math/vec3.h>
#include <utils/EntityManager.h>

namespace our::viewport {
namespace {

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

void copy_f64_mat_to_f32(const double src[16], filament::math::mat4f& dst) noexcept {
    float* p = &dst[0][0];
    for (int i = 0; i < 16; ++i) {
        p[i] = static_cast<float>(src[i]);
    }
}

double distance_ecef_m(const double pos_ecef[3], const EcefVec3& eye_ecef) noexcept {
    const double dx = pos_ecef[0] - eye_ecef.x;
    const double dy = pos_ecef[1] - eye_ecef.y;
    const double dz = pos_ecef[2] - eye_ecef.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

} // namespace

void compute_camera_relative_box_matrix(
    const double pos_ecef[3],
    const float ori_quat_xyzw[4],
    const float half_extents_flu_m[3],
    const EcefVec3& eye_ecef,
    filament::math::mat4f& out_rel_f32,
    double out_exact_rel_f64_col_major[16]) noexcept {
    double qx = static_cast<double>(ori_quat_xyzw[0]);
    double qy = static_cast<double>(ori_quat_xyzw[1]);
    double qz = static_cast<double>(ori_quat_xyzw[2]);
    double qw = static_cast<double>(ori_quat_xyzw[3]);
    const double n2 = qx * qx + qy * qy + qz * qz + qw * qw;
    if (std::isfinite(n2) && n2 > 1e-18) {
        const double inv = 1.0 / std::sqrt(n2);
        qx *= inv;
        qy *= inv;
        qz *= inv;
        qw *= inv;
    } else {
        qx = 0.0;
        qy = 0.0;
        qz = 0.0;
        qw = 1.0;
    }

    const double hx = std::max(0.05, static_cast<double>(half_extents_flu_m[0]));
    const double hy = std::max(0.05, static_cast<double>(half_extents_flu_m[1]));
    const double hz = std::max(0.05, static_cast<double>(half_extents_flu_m[2]));

    const double xx = qx * qx;
    const double yy = qy * qy;
    const double zz = qz * qz;
    const double xy = qx * qy;
    const double xz = qx * qz;
    const double yz = qy * qz;
    const double wx = qw * qx;
    const double wy = qw * qy;
    const double wz = qw * qz;

    // Column 0: FLU `+X` (Forward) scaled by `hx`
    out_exact_rel_f64_col_major[0] = (1.0 - 2.0 * (yy + zz)) * hx;
    out_exact_rel_f64_col_major[1] = (2.0 * (xy + wz)) * hx;
    out_exact_rel_f64_col_major[2] = (2.0 * (xz - wy)) * hx;
    out_exact_rel_f64_col_major[3] = 0.0;

    // Column 1: FLU `+Y` (Left) scaled by `hy`
    out_exact_rel_f64_col_major[4] = (2.0 * (xy - wz)) * hy;
    out_exact_rel_f64_col_major[5] = (1.0 - 2.0 * (xx + zz)) * hy;
    out_exact_rel_f64_col_major[6] = (2.0 * (yz + wx)) * hy;
    out_exact_rel_f64_col_major[7] = 0.0;

    // Column 2: FLU `+Z` (Up) scaled by `hz`
    out_exact_rel_f64_col_major[8] = (2.0 * (xz + wy)) * hz;
    out_exact_rel_f64_col_major[9] = (2.0 * (yz - wx)) * hz;
    out_exact_rel_f64_col_major[10] = (1.0 - 2.0 * (xx + yy)) * hz;
    out_exact_rel_f64_col_major[11] = 0.0;

    // Column 3: Camera-relative translation in double precision (`world_ecef - eye_ecef` BEFORE float32 cast!)
    out_exact_rel_f64_col_major[12] = pos_ecef[0] - eye_ecef.x;
    out_exact_rel_f64_col_major[13] = pos_ecef[1] - eye_ecef.y;
    out_exact_rel_f64_col_major[14] = pos_ecef[2] - eye_ecef.z;
    out_exact_rel_f64_col_major[15] = 1.0;

    copy_f64_mat_to_f32(out_exact_rel_f64_col_major, out_rel_f32);
}

DynamicEntityLayer::DynamicEntityLayer(FilamentContext& ctx, filament::Scene& scene)
    : ctx_(ctx)
    , scene_(scene) {
    init_shared_unit_cube_geometry();
    init_affiliation_materials();
}

DynamicEntityLayer::~DynamicEntityLayer() {
    for (auto& [key, slot] : unit_slots_) {
        (void)key;
        destroy_unit_slot(slot);
    }
    unit_slots_.clear();

    for (auto& [id, slot] : cluster_slots_) {
        (void)id;
        destroy_cluster_slot(slot);
    }
    cluster_slots_.clear();

    for (auto& [hash, res] : shared_gpu_meshes_) {
        (void)hash;
        destroy_gpu_mesh_resource(res);
    }
    shared_gpu_meshes_.clear();

    auto& engine = ctx_.engine();
    if (cluster_material_ != nullptr) {
        engine.destroy(cluster_material_);
        cluster_material_ = nullptr;
    }
    for (auto*& mi : affiliation_materials_) {
        if (mi != nullptr) {
            engine.destroy(mi);
            mi = nullptr;
        }
    }
    if (fallback_white_texture_ != nullptr) {
        engine.destroy(fallback_white_texture_);
        fallback_white_texture_ = nullptr;
    }
    if (unit_glb_material_ != nullptr) {
        engine.destroy(unit_glb_material_);
        unit_glb_material_ = nullptr;
    }
    if (pbr_material_ != nullptr) {
        engine.destroy(pbr_material_);
        pbr_material_ = nullptr;
    }
    if (cube_ib_ != nullptr) {
        engine.destroy(cube_ib_);
        cube_ib_ = nullptr;
    }
    if (cube_vb_ != nullptr) {
        engine.destroy(cube_vb_);
        cube_vb_ = nullptr;
    }
}

void DynamicEntityLayer::init_shared_unit_cube_geometry() {
    using filament::math::float2;
    using filament::math::float3;
    using filament::math::uint3;

    // Canonical `[-1, +1]^3` cube in FLU with 24 sharp-normal vertices (4 per face, CCW winding).
    const std::vector<float3> positions = {
        {+1, -1, -1}, {+1, +1, -1}, {+1, +1, +1}, {+1, -1, +1}, // +X Forward
        {-1, +1, -1}, {-1, -1, -1}, {-1, -1, +1}, {-1, +1, +1}, // -X Aft
        {+1, +1, -1}, {-1, +1, -1}, {-1, +1, +1}, {+1, +1, +1}, // +Y Left
        {-1, -1, -1}, {+1, -1, -1}, {+1, -1, +1}, {-1, -1, +1}, // -Y Right
        {-1, -1, +1}, {+1, -1, +1}, {+1, +1, +1}, {-1, +1, +1}, // +Z Up
        {-1, +1, -1}, {+1, +1, -1}, {+1, -1, -1}, {-1, -1, -1}, // -Z Down
    };

    const std::vector<float3> normals = {
        {+1, 0, 0}, {+1, 0, 0}, {+1, 0, 0}, {+1, 0, 0},
        {-1, 0, 0}, {-1, 0, 0}, {-1, 0, 0}, {-1, 0, 0},
        {0, +1, 0}, {0, +1, 0}, {0, +1, 0}, {0, +1, 0},
        {0, -1, 0}, {0, -1, 0}, {0, -1, 0}, {0, -1, 0},
        {0, 0, +1}, {0, 0, +1}, {0, 0, +1}, {0, 0, +1},
        {0, 0, -1}, {0, 0, -1}, {0, 0, -1}, {0, 0, -1},
    };

    std::vector<float2> uvs;
    std::vector<uint3> tris;
    std::vector<std::uint32_t> indices;
    uvs.reserve(24U);
    tris.reserve(12U);
    indices.reserve(36U);

    for (std::uint32_t face = 0; face < 6U; ++face) {
        const std::uint32_t base = face * 4U;
        uvs.push_back({0.0f, 0.0f});
        uvs.push_back({1.0f, 0.0f});
        uvs.push_back({1.0f, 1.0f});
        uvs.push_back({0.0f, 1.0f});

        tris.push_back({base + 0U, base + 1U, base + 2U});
        tris.push_back({base + 0U, base + 2U, base + 3U});
        indices.insert(indices.end(), {base + 0U, base + 1U, base + 2U, base + 0U, base + 2U, base + 3U});
    }

    auto* orient = filament::geometry::SurfaceOrientation::Builder()
                       .vertexCount(positions.size())
                       .positions(positions.data())
                       .normals(normals.data())
                       .uvs(uvs.data())
                       .triangleCount(tris.size())
                       .triangles(tris.data())
                       .build();
    if (orient == nullptr) {
        throw std::runtime_error("DynamicEntityLayer: SurfaceOrientation::Builder returned nullptr");
    }
    std::vector<filament::math::short4> quats(positions.size());
    orient->getQuats(quats.data(), quats.size());
    delete orient;

    std::vector<PackedPbrVertex> verts(positions.size());
    for (std::size_t i = 0U; i < positions.size(); ++i) {
        verts[i] = PackedPbrVertex{
            .position = positions[i],
            .tangent_quat = quats[i],
            .uv0 = uvs[i],
            .color = filament::math::ubyte4{255U, 255U, 255U, 255U},
        };
    }

    auto& engine = ctx_.engine();
    cube_vb_ = create_packed_vertex_buffer(engine, std::move(verts));
    cube_ib_ = create_packed_index_buffer(engine, std::move(indices));
}

void DynamicEntityLayer::init_affiliation_materials() {
    pbr_material_ = ctx_.load_material("pbr_standard.filamat");
    unit_glb_material_ = ctx_.load_material("pbr_globe_tile.filamat");
    fallback_white_texture_ = create_srgb_rgba8_texture(
        ctx_.engine(), 1U, 1U, std::vector<std::uint8_t>{255U, 255U, 255U, 255U});

    auto make_inst = [this](float r, float g, float b, float metallic, float roughness) {
        filament::MaterialInstance* mi = pbr_material_->createInstance();
        mi->setParameter("baseColor", filament::RgbType::sRGB, filament::math::float3{r, g, b});
        mi->setParameter("metallic", metallic);
        mi->setParameter("roughness", roughness);
        mi->setParameter("reflectance", 0.5f);
        mi->setParameter("clearCoat", 0.15f);
        mi->setParameter("clearCoatRoughness", 0.25f);
        return mi;
    };

    // High-contrast figure-ground tactical palette (`BRIEFING_AND_VISUAL_PEDAGOGY.md §1`, `APP-6`).
    affiliation_materials_[static_cast<std::size_t>(WireAffiliation::Unspecified)] =
        make_inst(0.68f, 0.72f, 0.78f, 0.15f, 0.45f);
    affiliation_materials_[static_cast<std::size_t>(WireAffiliation::Friendly)] =
        make_inst(0.16f, 0.72f, 0.98f, 0.20f, 0.35f);
    affiliation_materials_[static_cast<std::size_t>(WireAffiliation::Hostile)] =
        make_inst(0.96f, 0.22f, 0.22f, 0.20f, 0.35f);
    affiliation_materials_[static_cast<std::size_t>(WireAffiliation::Neutral)] =
        make_inst(0.22f, 0.84f, 0.46f, 0.15f, 0.42f);
    affiliation_materials_[static_cast<std::size_t>(WireAffiliation::Unknown)] =
        make_inst(0.96f, 0.80f, 0.20f, 0.15f, 0.42f);
    affiliation_materials_[static_cast<std::size_t>(WireAffiliation::Assumed)] =
        make_inst(0.96f, 0.50f, 0.16f, 0.18f, 0.38f);
    affiliation_materials_[static_cast<std::size_t>(WireAffiliation::Simulated)] =
        make_inst(0.68f, 0.42f, 0.96f, 0.20f, 0.38f);

    cluster_material_ = make_inst(0.28f, 0.82f, 1.00f, 0.10f, 0.55f);
}

filament::MaterialInstance* DynamicEntityLayer::material_for_affiliation(WireAffiliation aff) const noexcept {
    const auto idx = static_cast<std::size_t>(aff);
    if (idx < affiliation_materials_.size() && affiliation_materials_[idx] != nullptr) {
        return affiliation_materials_[idx];
    }
    return affiliation_materials_[0];
}

void DynamicEntityLayer::attach_unit_asset_streamer(std::shared_ptr<UnitAssetStreamBridge> bridge) {
    if (asset_streamer_.get() == bridge.get()) {
        return;
    }
    for (auto& [k, slot] : unit_slots_) {
        (void)k;
        cancel_slot_streaming(slot);
        detach_slot_pbr_mesh(slot);
        if (slot.lod_state == UnitAssetLodState::Streaming ||
            slot.lod_state == UnitAssetLodState::A2_A5_PbrMeshReady ||
            slot.lod_state == UnitAssetLodState::DegradedAlert) {
            slot.lod_state = UnitAssetLodState::A1_ProxyBox;
        }
    }
    degraded_alerts_.clear();
    asset_streamer_ = std::move(bridge);
    eye_rebase_dirty_ = true;
}

void DynamicEntityLayer::set_lod_policy(const AssetLodPolicyConfig& policy, const EcefVec3& current_eye_ecef) {
    lod_policy_.mesh_stream_max_distance_m = std::max(10.0, policy.mesh_stream_max_distance_m);
    lod_policy_.proxy_box_max_distance_m =
        std::max(lod_policy_.mesh_stream_max_distance_m, policy.proxy_box_max_distance_m);
    eye_rebase_dirty_ = true;
    rebase_to_camera_eye(current_eye_ecef);
}

void DynamicEntityLayer::retry_degraded_assets() {
    degraded_alerts_.clear();
    for (auto& [k, slot] : unit_slots_) {
        (void)k;
        if (slot.lod_state == UnitAssetLodState::DegradedAlert) {
            slot.lod_state = UnitAssetLodState::A1_ProxyBox;
        }
    }
    eye_rebase_dirty_ = true;
}

void DynamicEntityLayer::set_active_space_zone(
    std::uint32_t space_zone_id,
    const EcefVec3& current_eye_ecef) {
    active_space_zone_id_ = space_zone_id;
    eye_rebase_dirty_ = true;
    rebase_to_camera_eye(current_eye_ecef);
}

void DynamicEntityLayer::set_proxy_in_scene(UnitRenderSlot& slot, bool visible) {
    if (visible && !slot.proxy_in_scene) {
        scene_.addEntity(slot.proxy_entity);
        slot.proxy_in_scene = true;
    } else if (!visible && slot.proxy_in_scene) {
        scene_.remove(slot.proxy_entity);
        slot.proxy_in_scene = false;
    }
}

void DynamicEntityLayer::set_mesh_in_scene(UnitRenderSlot& slot, bool visible) {
    if (slot.mesh_entities.empty()) {
        slot.mesh_in_scene = false;
        return;
    }
    if (visible && !slot.mesh_in_scene) {
        for (const utils::Entity e : slot.mesh_entities) {
            scene_.addEntity(e);
        }
        slot.mesh_in_scene = true;
    } else if (!visible && slot.mesh_in_scene) {
        for (const utils::Entity e : slot.mesh_entities) {
            scene_.remove(e);
        }
        slot.mesh_in_scene = false;
    }
}

void DynamicEntityLayer::cancel_slot_streaming(UnitRenderSlot& slot) noexcept {
    if (slot.abort_token) {
        slot.abort_token->cancel();
        slot.abort_token.reset();
    }
    slot.pending_request_id = 0U;
}

void DynamicEntityLayer::attach_slot_pbr_mesh(
    UnitRenderSlot& slot,
    const Sha256Digest& hash,
    GpuUnitMeshResource& gpu_mesh) {
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();
    auto& tm = engine.getTransformManager();

    slot.mesh_entities.reserve(gpu_mesh.primitives.size());
    for (const auto& prim : gpu_mesh.primitives) {
        utils::Entity e = em.create();
        tm.create(e);

        const filament::Box bbox = filament::Box{}.set(
            filament::math::float3{prim.local_aabb_min[0], prim.local_aabb_min[1], prim.local_aabb_min[2]},
            filament::math::float3{prim.local_aabb_max[0], prim.local_aabb_max[1], prim.local_aabb_max[2]});

        filament::RenderableManager::Builder(1)
            .boundingBox(bbox)
            .geometry(
                0,
                filament::RenderableManager::PrimitiveType::TRIANGLES,
                prim.vb,
                prim.ib,
                0,
                prim.index_count)
            .material(0, prim.mi)
            .culling(true)
            .castShadows(true)
            .receiveShadows(true)
            .build(engine, e);

        slot.mesh_entities.push_back(e);
    }

    ++gpu_mesh.ref_count;
    slot.has_attached_mesh = true;
    slot.attached_mesh_hash = hash;
}

void DynamicEntityLayer::detach_slot_pbr_mesh(UnitRenderSlot& slot) noexcept {
    if (!slot.has_attached_mesh) {
        return;
    }
    set_mesh_in_scene(slot, false);
    auto& engine = ctx_.engine();
    auto& em = utils::EntityManager::get();
    for (utils::Entity e : slot.mesh_entities) {
        if (!e.isNull()) {
            engine.destroy(e);
            em.destroy(e);
        }
    }
    slot.mesh_entities.clear();

    const auto it = shared_gpu_meshes_.find(slot.attached_mesh_hash);
    if (it != shared_gpu_meshes_.end()) {
        if (it->second.ref_count > 1U) {
            --it->second.ref_count;
        } else {
            destroy_gpu_mesh_resource(it->second);
            shared_gpu_meshes_.erase(it);
        }
    }
    slot.has_attached_mesh = false;
    slot.attached_mesh_hash = Sha256Digest{};
}

void DynamicEntityLayer::destroy_gpu_mesh_resource(GpuUnitMeshResource& res) noexcept {
    auto& engine = ctx_.engine();
    for (auto& prim : res.primitives) {
        if (prim.mi != nullptr) {
            engine.destroy(prim.mi);
            prim.mi = nullptr;
        }
        if (prim.ib != nullptr) {
            engine.destroy(prim.ib);
            prim.ib = nullptr;
        }
        if (prim.vb != nullptr) {
            engine.destroy(prim.vb);
            prim.vb = nullptr;
        }
    }
    res.primitives.clear();
    for (filament::Texture*& tex : res.textures) {
        if (tex != nullptr) {
            engine.destroy(tex);
            tex = nullptr;
        }
    }
    res.textures.clear();
    res.ref_count = 0U;
}

bool DynamicEntityLayer::upload_shared_gpu_mesh(
    const Sha256Digest& hash,
    WorkerPackedMeshBundle& bundle) {
    if (shared_gpu_meshes_.find(hash) != shared_gpu_meshes_.end()) {
        return true;
    }
    if (bundle.primitives.empty()) {
        return false;
    }

    auto& engine = ctx_.engine();
    GpuUnitMeshResource gpu_res{};
    gpu_res.textures.reserve(bundle.images.size());
    for (auto& img : bundle.images) {
        if (img.width > 0U &&
            img.height > 0U &&
            img.pixels.size() == static_cast<std::size_t>(img.width) * img.height * 4U) {
            gpu_res.textures.push_back(
                create_srgb_rgba8_texture(engine, img.width, img.height, std::move(img.pixels)));
        } else {
            gpu_res.textures.push_back(nullptr);
        }
    }

    filament::TextureSampler tex_sampler(
        filament::TextureSampler::MinFilter::LINEAR_MIPMAP_LINEAR,
        filament::TextureSampler::MagFilter::LINEAR,
        filament::TextureSampler::WrapMode::CLAMP_TO_EDGE);
    tex_sampler.setAnisotropy(4.0f);

    gpu_res.primitives.reserve(bundle.primitives.size());
    for (auto& prim : bundle.primitives) {
        if (prim.vertices.empty() || prim.indices.empty()) {
            continue;
        }
        GpuUnitMeshResource::Primitive dst{};
        dst.index_count = static_cast<std::uint32_t>(prim.indices.size());
        dst.vb = create_packed_vertex_buffer(engine, std::move(prim.vertices));
        dst.ib = create_packed_index_buffer(engine, std::move(prim.indices));

        dst.mi = unit_glb_material_->createInstance();
        filament::Texture* bound_tex = fallback_white_texture_;
        if (prim.base_color_image_index >= 0 &&
            static_cast<std::size_t>(prim.base_color_image_index) < gpu_res.textures.size() &&
            gpu_res.textures[static_cast<std::size_t>(prim.base_color_image_index)] != nullptr) {
            bound_tex = gpu_res.textures[static_cast<std::size_t>(prim.base_color_image_index)];
        }
        dst.mi->setParameter("baseColorMap", bound_tex, tex_sampler);
        dst.mi->setParameter("baseColorFactor", prim.base_color_factor);
        dst.mi->setParameter("metallic", prim.metallic_factor);
        dst.mi->setParameter("roughness", prim.roughness_factor);
        dst.mi->setParameter("reflectance", 0.5f);
        if (prim.double_sided) {
            dst.mi->setCullingMode(filament::backend::CullingMode::NONE);
        }

        dst.local_aabb_min[0] = prim.aabb_min.x;
        dst.local_aabb_min[1] = prim.aabb_min.y;
        dst.local_aabb_min[2] = prim.aabb_min.z;
        dst.local_aabb_max[0] = prim.aabb_max.x;
        dst.local_aabb_max[1] = prim.aabb_max.y;
        dst.local_aabb_max[2] = prim.aabb_max.z;
        std::memcpy(dst.primitive_to_flu_col_major, prim.primitive_to_tile_col_major, sizeof(double) * 16U);

        gpu_res.primitives.push_back(dst);
    }

    if (gpu_res.primitives.empty()) {
        destroy_gpu_mesh_resource(gpu_res);
        return false;
    }
    shared_gpu_meshes_.emplace(hash, std::move(gpu_res));
    return true;
}

bool DynamicEntityLayer::process_asset_stream_completions(const EcefVec3& eye_ecef) {
    if (!asset_streamer_) {
        return false;
    }
    completed_scratch_.clear();
    if (asset_streamer_->drain_completed(completed_scratch_) == 0U) {
        return false;
    }

    bool any_slot_affected = false;
    for (UnitAssetLoadResult& r : completed_scratch_) {
        if (r.status == UnitAssetLoadStatus::Cancelled) {
            for (auto& [k, slot] : unit_slots_) {
                (void)k;
                if (slot.pending_request_id == r.request_id) {
                    slot.pending_request_id = 0U;
                    slot.abort_token.reset();
                }
            }
            continue;
        }

        any_slot_affected = true;

        if (r.status != UnitAssetLoadStatus::Ready) {
            degraded_alerts_[r.asset_hash] = DegradedAssetRecord{
                r.status,
                r.http_status_code,
                r.diagnostic.empty() ? "M5 asset stream failed" : r.diagnostic,
            };
            for (auto& [k, slot] : unit_slots_) {
                (void)k;
                if (slot.has_glb_asset_hash && slot.glb_asset_hash == r.asset_hash) {
                    cancel_slot_streaming(slot);
                    detach_slot_pbr_mesh(slot);
                    slot.lod_state = UnitAssetLodState::DegradedAlert;
                }
            }
            continue;
        }

        // Clear any prior pending tag on matching slots.
        bool any_slot_still_needs_mesh = false;
        for (auto& [k, slot] : unit_slots_) {
            (void)k;
            if (slot.pending_request_id == r.request_id) {
                slot.pending_request_id = 0U;
                slot.abort_token.reset();
            }
            if (!any_slot_still_needs_mesh &&
                slot.has_glb_asset_hash &&
                slot.glb_asset_hash == r.asset_hash &&
                slot.space_zone_id == active_space_zone_id_ &&
                slot.embarked_in_parent == 0U &&
                distance_ecef_m(slot.pos_ecef, eye_ecef) <= lod_policy_.mesh_stream_max_distance_m) {
                any_slot_still_needs_mesh = true;
            }
        }

        if (!any_slot_still_needs_mesh || shared_gpu_meshes_.find(r.asset_hash) != shared_gpu_meshes_.end()) {
            // Zero GPU upload waste if all requesting units jumped away or if mesh is already uploaded.
            continue;
        }

        bool uploaded_ok = false;
        if (r.prepared_payload) {
            auto bundle = std::static_pointer_cast<WorkerPackedMeshBundle>(r.prepared_payload);
            uploaded_ok = upload_shared_gpu_mesh(r.asset_hash, *bundle);
        } else if (r.decoded_unit.has_value()) {
            WorkerPackedMeshBundle packed = pack_decoded_tile_tangents(std::move(r.decoded_unit->mesh_payload));
            uploaded_ok = upload_shared_gpu_mesh(r.asset_hash, packed);
        }

        // Fail-Fast (`AC-030`): if a `.glb` parsed syntactically as `Ready` yet yielded zero renderable
        // triangle primitives, record a deterministic negative-cache alert instead of re-requesting every frame.
        if (!uploaded_ok) {
            degraded_alerts_[r.asset_hash] = DegradedAssetRecord{
                UnitAssetLoadStatus::DecodeError,
                r.http_status_code,
                "M5 unit GLB contains zero renderable triangle primitives",
            };
            for (auto& [k, slot] : unit_slots_) {
                (void)k;
                if (slot.has_glb_asset_hash && slot.glb_asset_hash == r.asset_hash) {
                    cancel_slot_streaming(slot);
                    detach_slot_pbr_mesh(slot);
                    slot.lod_state = UnitAssetLodState::DegradedAlert;
                }
            }
        }
    }
    completed_scratch_.clear();
    return any_slot_affected;
}

void DynamicEntityLayer::apply_unit_slot_transform_and_visibility(
    UnitRenderSlot& slot,
    const EcefVec3& eye_ecef) {
    const bool domain_visible =
        (slot.space_zone_id == active_space_zone_id_) && (slot.embarked_in_parent == 0U);
    if (!domain_visible) {
        cancel_slot_streaming(slot);
        detach_slot_pbr_mesh(slot);
        set_proxy_in_scene(slot, false);
        slot.lod_state = UnitAssetLodState::A0_SymbolOnly;
        return;
    }

    const double dist_m = distance_ecef_m(slot.pos_ecef, eye_ecef);
    if (dist_m > lod_policy_.proxy_box_max_distance_m) {
        cancel_slot_streaming(slot);
        detach_slot_pbr_mesh(slot);
        set_proxy_in_scene(slot, false);
        slot.lod_state = UnitAssetLodState::A0_SymbolOnly;
        return;
    }

    const bool wants_mesh =
        asset_streamer_ &&
        slot.has_glb_asset_hash &&
        !is_zero_sha256(slot.glb_asset_hash) &&
        (dist_m <= lod_policy_.mesh_stream_max_distance_m);

    if (wants_mesh) {
        if (degraded_alerts_.find(slot.glb_asset_hash) != degraded_alerts_.end()) {
            cancel_slot_streaming(slot);
            detach_slot_pbr_mesh(slot);
            set_proxy_in_scene(slot, true);
            slot.lod_state = UnitAssetLodState::DegradedAlert;
        } else if (const auto mesh_it = shared_gpu_meshes_.find(slot.glb_asset_hash);
                   mesh_it != shared_gpu_meshes_.end()) {
            // Seamlessly upgrade `A1` proxy -> shared PBR `.glb` (`A2..A5`), zero per-instance GPU buffers!
            cancel_slot_streaming(slot);
            set_proxy_in_scene(slot, false);
            if (slot.has_attached_mesh && slot.attached_mesh_hash != slot.glb_asset_hash) {
                detach_slot_pbr_mesh(slot);
            }
            if (!slot.has_attached_mesh) {
                attach_slot_pbr_mesh(slot, slot.glb_asset_hash, mesh_it->second);
            }
            set_mesh_in_scene(slot, true);
            slot.lod_state = UnitAssetLodState::A2_A5_PbrMeshReady;

            static constexpr float kUnitScale[3] = {1.0f, 1.0f, 1.0f};
            double unit_rel_unscaled_f64[16] = {};
            compute_camera_relative_box_matrix(
                slot.pos_ecef,
                slot.ori_quat_xyzw,
                kUnitScale,
                eye_ecef,
                slot.submitted_rel_f32,
                unit_rel_unscaled_f64);

            // Also keep `slot.exact_rel_col_major_f64` aligned with unscaled unit FLU root.
            std::memcpy(slot.exact_rel_col_major_f64, unit_rel_unscaled_f64, sizeof(double) * 16U);

            auto& tm = ctx_.engine().getTransformManager();
            const std::size_t n_prims =
                std::min(slot.mesh_entities.size(), mesh_it->second.primitives.size());
            for (std::size_t p = 0U; p < n_prims; ++p) {
                double prim_rel_f64[16] = {};
                multiply_col_major_4x4_f64(
                    unit_rel_unscaled_f64,
                    mesh_it->second.primitives[p].primitive_to_flu_col_major,
                    prim_rel_f64);
                filament::math::mat4f prim_rel_f32{};
                copy_f64_mat_to_f32(prim_rel_f64, prim_rel_f32);
                if (const auto ti = tm.getInstance(slot.mesh_entities[p]); ti.isValid()) {
                    tm.setTransform(ti, prim_rel_f32);
                }
            }
            return;
        } else {
            detach_slot_pbr_mesh(slot);
            set_proxy_in_scene(slot, true);
            if (!slot.abort_token) {
                slot.abort_token = std::make_shared<AssetAbortToken>();
                slot.pending_request_id =
                    asset_streamer_->request_asset(slot.glb_asset_hash, slot.abort_token);
            }
            slot.lod_state = UnitAssetLodState::Streaming;
        }
    } else {
        cancel_slot_streaming(slot);
        detach_slot_pbr_mesh(slot);
        set_proxy_in_scene(slot, true);
        slot.lod_state = UnitAssetLodState::A1_ProxyBox;
    }

    compute_camera_relative_box_matrix(
        slot.pos_ecef,
        slot.ori_quat_xyzw,
        slot.half_extents_flu_m,
        eye_ecef,
        slot.submitted_rel_f32,
        slot.exact_rel_col_major_f64);

    if (slot.proxy_in_scene) {
        auto& tm = ctx_.engine().getTransformManager();
        if (const auto ti = tm.getInstance(slot.proxy_entity); ti.isValid()) {
            tm.setTransform(ti, slot.submitted_rel_f32);
        }
    }
}

void DynamicEntityLayer::apply_cluster_slot_transform(
    ClusterRenderSlot& slot,
    const EcefVec3& eye_ecef) {
    const bool should_show = (active_space_zone_id_ == 0U);
    if (should_show && !slot.in_scene) {
        scene_.addEntity(slot.entity);
        slot.in_scene = true;
    } else if (!should_show && slot.in_scene) {
        scene_.remove(slot.entity);
        slot.in_scene = false;
    }
    if (!slot.in_scene) {
        return;
    }

    // Align cluster marker box Up axis (`+Z_FLU`) with local WGS84 surface normal.
    const EcefVec3 up = wgs84_geodetic_surface_normal(
        EcefVec3{slot.centroid_ecef[0], slot.centroid_ecef[1], slot.centroid_ecef[2]});
    const EcefVec3 ref = (std::abs(up.z) < 0.9) ? EcefVec3{0.0, 0.0, 1.0} : EcefVec3{1.0, 0.0, 0.0};
    EcefVec3 east{
        ref.y * up.z - ref.z * up.y,
        ref.z * up.x - ref.x * up.z,
        ref.x * up.y - ref.y * up.x,
    };
    const double elen = std::sqrt(east.x * east.x + east.y * east.y + east.z * east.z);
    if (elen > 1e-9) {
        east.x /= elen;
        east.y /= elen;
        east.z /= elen;
    }
    const EcefVec3 north{
        up.y * east.z - up.z * east.y,
        up.z * east.x - up.x * east.z,
        up.x * east.y - up.y * east.x,
    };

    const double hx = std::max(5.0, static_cast<double>(slot.half_extents_flu_m[0]));
    const double hy = std::max(5.0, static_cast<double>(slot.half_extents_flu_m[1]));
    const double hz = std::max(5.0, static_cast<double>(slot.half_extents_flu_m[2]));

    const double m64[16] = {
        north.x * hx, north.y * hx, north.z * hx, 0.0,
        -east.x * hy, -east.y * hy, -east.z * hy, 0.0,
        up.x * hz,    up.y * hz,    up.z * hz,    0.0,
        slot.centroid_ecef[0] - eye_ecef.x,
        slot.centroid_ecef[1] - eye_ecef.y,
        slot.centroid_ecef[2] - eye_ecef.z,
        1.0,
    };
    filament::math::mat4f rel_f32{};
    copy_f64_mat_to_f32(m64, rel_f32);
    auto& tm = ctx_.engine().getTransformManager();
    if (const auto ti = tm.getInstance(slot.entity); ti.isValid()) {
        tm.setTransform(ti, rel_f32);
    }
}

void DynamicEntityLayer::recount_visible_entities() noexcept {
    visible_unit_count_ = 0U;
    for (const auto& [k, s] : unit_slots_) {
        (void)k;
        if (s.proxy_in_scene || s.mesh_in_scene) {
            ++visible_unit_count_;
        }
    }
    visible_cluster_count_ = 0U;
    for (const auto& [k, s] : cluster_slots_) {
        (void)k;
        if (s.in_scene) {
            ++visible_cluster_count_;
        }
    }
}

void DynamicEntityLayer::sync_from_views(
    const std::vector<PresentedUnitView>& units,
    const std::vector<PresentedClusterView>& clusters,
    const EcefVec3& eye_ecef) {
    (void)process_asset_stream_completions(eye_ecef);

    auto& engine = ctx_.engine();
    auto& rm = engine.getRenderableManager();
    auto& tm = engine.getTransformManager();
    auto& em = utils::EntityManager::get();

    // `FIL-02`: always use `filament::Box{}.set(min, max)`, NEVER aggregate `{a, b}`!
    const filament::Box unit_box = filament::Box{}.set(
        filament::math::float3{-1.0f, -1.0f, -1.0f},
        filament::math::float3{+1.0f, +1.0f, +1.0f});

    std::set<EntityKey> active_unit_keys;
    for (const auto& u : units) {
        active_unit_keys.insert(u.key);
        auto it = unit_slots_.find(u.key);
        if (it == unit_slots_.end()) {
            UnitRenderSlot slot{};
            slot.proxy_entity = em.create();
            tm.create(slot.proxy_entity);
            slot.bound_affiliation = u.affiliation;

            filament::RenderableManager::Builder(1)
                .boundingBox(unit_box)
                .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES, cube_vb_, cube_ib_, 0, 36)
                .material(0, material_for_affiliation(u.affiliation))
                .culling(true)
                .castShadows(true)
                .receiveShadows(true)
                .build(engine, slot.proxy_entity);

            it = unit_slots_.emplace(u.key, std::move(slot)).first;
        } else if (it->second.bound_affiliation != u.affiliation) {
            it->second.bound_affiliation = u.affiliation;
            if (const auto ri = rm.getInstance(it->second.proxy_entity); ri.isValid()) {
                rm.setMaterialInstanceAt(ri, 0, material_for_affiliation(u.affiliation));
            }
        }

        UnitRenderSlot& slot = it->second;
        if (slot.has_glb_asset_hash != u.has_glb_asset_hash ||
            (u.has_glb_asset_hash && slot.glb_asset_hash != u.glb_asset_hash)) {
            cancel_slot_streaming(slot);
            detach_slot_pbr_mesh(slot);
            slot.has_glb_asset_hash = u.has_glb_asset_hash;
            slot.glb_asset_hash = u.glb_asset_hash;
            slot.lod_state = UnitAssetLodState::A1_ProxyBox;
        }

        slot.space_zone_id = u.space_zone_id;
        slot.embarked_in_parent = u.embarked_in_parent;
        std::memcpy(slot.pos_ecef, u.pos_ecef, sizeof(double) * 3U);
        std::memcpy(slot.ori_quat_xyzw, u.ori_quat_xyzw, sizeof(float) * 4U);
        std::memcpy(slot.half_extents_flu_m, u.proxy_box_half_extents_m, sizeof(float) * 3U);
        apply_unit_slot_transform_and_visibility(slot, eye_ecef);
    }

    for (auto it = unit_slots_.begin(); it != unit_slots_.end();) {
        if (active_unit_keys.find(it->first) == active_unit_keys.end()) {
            destroy_unit_slot(it->second);
            it = unit_slots_.erase(it);
        } else {
            ++it;
        }
    }

    std::set<std::uint64_t> active_cluster_ids;
    for (const auto& cl : clusters) {
        active_cluster_ids.insert(cl.org_id);
        auto it = cluster_slots_.find(cl.org_id);
        if (it == cluster_slots_.end()) {
            ClusterRenderSlot slot{};
            slot.entity = em.create();
            tm.create(slot.entity);

            filament::RenderableManager::Builder(1)
                .boundingBox(unit_box)
                .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES, cube_vb_, cube_ib_, 0, 36)
                .material(0, cluster_material_)
                .culling(true)
                .castShadows(false)
                .receiveShadows(true)
                .build(engine, slot.entity);

            it = cluster_slots_.emplace(cl.org_id, slot).first;
        }

        ClusterRenderSlot& slot = it->second;
        std::memcpy(slot.centroid_ecef, cl.centroid_ecef, sizeof(double) * 3U);
        const float r = std::clamp(cl.dispersion_radius_m * 0.25f, 15.0f, 2500.0f);
        slot.half_extents_flu_m[0] = r;
        slot.half_extents_flu_m[1] = r;
        slot.half_extents_flu_m[2] = std::max(8.0f, r * 0.25f);
        apply_cluster_slot_transform(slot, eye_ecef);
    }

    for (auto it = cluster_slots_.begin(); it != cluster_slots_.end();) {
        if (active_cluster_ids.find(it->first) == active_cluster_ids.end()) {
            destroy_cluster_slot(it->second);
            it = cluster_slots_.erase(it);
        } else {
            ++it;
        }
    }

    last_rebased_eye_ecef_ = eye_ecef;
    eye_rebase_dirty_ = false;
    recount_visible_entities();
}

void DynamicEntityLayer::rebase_to_camera_eye(const EcefVec3& eye_ecef) {
    const bool completions_changed = process_asset_stream_completions(eye_ecef);
    const bool eye_moved =
        eye_rebase_dirty_ ||
        (eye_ecef.x != last_rebased_eye_ecef_.x) ||
        (eye_ecef.y != last_rebased_eye_ecef_.y) ||
        (eye_ecef.z != last_rebased_eye_ecef_.z);
    if (!completions_changed && !eye_moved) {
        return;
    }
    for (auto& [key, slot] : unit_slots_) {
        (void)key;
        apply_unit_slot_transform_and_visibility(slot, eye_ecef);
    }
    for (auto& [id, slot] : cluster_slots_) {
        (void)id;
        apply_cluster_slot_transform(slot, eye_ecef);
    }
    last_rebased_eye_ecef_ = eye_ecef;
    eye_rebase_dirty_ = false;
    recount_visible_entities();
}

DynamicAssetTelemetrySummary DynamicEntityLayer::streaming_telemetry() const {
    DynamicAssetTelemetrySummary summary{};
    std::unordered_map<Sha256Digest, std::size_t, Sha256KeyHash> degraded_counts;

    for (const auto& [k, s] : unit_slots_) {
        (void)k;
        switch (s.lod_state) {
        case UnitAssetLodState::A0_SymbolOnly:
            ++summary.a0_symbol_only_count;
            break;
        case UnitAssetLodState::A1_ProxyBox:
            ++summary.a1_proxy_count;
            break;
        case UnitAssetLodState::Streaming:
            ++summary.streaming_count;
            break;
        case UnitAssetLodState::A2_A5_PbrMeshReady:
            ++summary.a2_a5_pbr_mesh_count;
            break;
        case UnitAssetLodState::DegradedAlert:
            ++summary.degraded_alert_unit_count;
            ++degraded_counts[s.glb_asset_hash];
            break;
        }
    }

    summary.shared_gpu_mesh_count = shared_gpu_meshes_.size();
    for (const auto& [h, m] : shared_gpu_meshes_) {
        (void)h;
        summary.total_gpu_mesh_ref_count += m.ref_count;
    }

    summary.degraded_unique_asset_count = degraded_alerts_.size();
    summary.ac030_degraded_alert_active = !degraded_alerts_.empty();
    summary.ac030_alerts.reserve(degraded_alerts_.size());
    for (const auto& [h, rec] : degraded_alerts_) {
        AssetDegradedAlert alert{};
        alert.glb_asset_hash = h;
        alert.glb_asset_hash_hex = sha256_to_hex(h);
        alert.http_status_code = rec.http_status_code;
        if (const auto cit = degraded_counts.find(h); cit != degraded_counts.end()) {
            alert.affected_unit_count = cit->second;
        }
        alert.reason = rec.reason;
        summary.ac030_alerts.push_back(std::move(alert));
    }
    std::sort(
        summary.ac030_alerts.begin(),
        summary.ac030_alerts.end(),
        [](const AssetDegradedAlert& a, const AssetDegradedAlert& b) {
            return a.glb_asset_hash_hex < b.glb_asset_hash_hex;
        });

    if (asset_streamer_) {
        const UnitAssetStreamStats ss = asset_streamer_->stats();
        summary.stream_aborts_completed = ss.aborts_completed;
        summary.cache_used_bytes = ss.cache_used_bytes;
        summary.cache_quota_bytes = ss.cache_quota_bytes;
        summary.cache_integrity_failures = ss.cache_integrity_failures;
    }
    return summary;
}

bool DynamicEntityLayer::query_submitted_unit_diag(
    EntityKey key,
    SubmittedEntityTransformDiag& out_diag) const noexcept {
    const auto it = unit_slots_.find(key);
    if (it == unit_slots_.end()) {
        return false;
    }
    const UnitRenderSlot& s = it->second;
    out_diag.key = key;
    std::memcpy(out_diag.world_pos_ecef, s.pos_ecef, sizeof(double) * 3U);
    std::memcpy(out_diag.ori_quat_xyzw, s.ori_quat_xyzw, sizeof(float) * 4U);
    std::memcpy(out_diag.half_extents_flu_m, s.half_extents_flu_m, sizeof(float) * 3U);
    std::memcpy(out_diag.exact_rel_col_major_f64, s.exact_rel_col_major_f64, sizeof(double) * 16U);
    out_diag.submitted_rel_f32 = s.submitted_rel_f32;
    out_diag.visible_in_scene = (s.proxy_in_scene || s.mesh_in_scene);
    out_diag.lod_state = s.lod_state;
    out_diag.attached_mesh_primitive_count = s.mesh_entities.size();
    out_diag.shared_mesh_ref_count = 0U;
    if (s.has_attached_mesh) {
        if (const auto mit = shared_gpu_meshes_.find(s.attached_mesh_hash); mit != shared_gpu_meshes_.end()) {
            out_diag.shared_mesh_ref_count = mit->second.ref_count;
        }
    }
    return true;
}

void DynamicEntityLayer::destroy_unit_slot(UnitRenderSlot& slot) noexcept {
    cancel_slot_streaming(slot);
    detach_slot_pbr_mesh(slot);
    set_proxy_in_scene(slot, false);
    if (!slot.proxy_entity.isNull()) {
        ctx_.engine().destroy(slot.proxy_entity);
        utils::EntityManager::get().destroy(slot.proxy_entity);
        slot.proxy_entity = {};
    }
}

void DynamicEntityLayer::destroy_cluster_slot(ClusterRenderSlot& slot) noexcept {
    if (slot.entity.isNull()) {
        return;
    }
    if (slot.in_scene) {
        scene_.remove(slot.entity);
        slot.in_scene = false;
    }
    ctx_.engine().destroy(slot.entity);
    utils::EntityManager::get().destroy(slot.entity);
    slot.entity = {};
}

} // namespace our::viewport
