#pragma once

// CPU `f64` Floating-Origin Dynamic Entity & Cluster Presentation Layer (`2.1b.1` + `2.1b.2c`):
// - Consumes pure read-only `PresentedUnitView` / `PresentedClusterView` snapshots from `ViewportSessionState`;
// - Implements the explicit `A0 -> A1 -> Streaming -> A2..A5 / DegradedAlert` lazy asset state machine:
//   * Instant `A1` geometric proxy boxes (`proxy_box_half_extents_m` in OpenUR FLU `+X Fwd, +Y Left, +Z Up`)
//     using shared unit-cube buffers + 7 high-contrast `Affiliation` PBR materials (zero network blocking);
//   * Asynchronous `M5` `.glb / KTX2` upgrade via `UnitAssetStreamBridge`, sharing a single ref-counted GPU
//     `VertexBuffer / IndexBuffer / Texture / MaterialInstance` bundle per `glb_asset_hash`;
//   * Automatic `AssetAbortToken` cancellation storms on trans-continental jumps, SpaceZone transitions,
//     embarkation, or entity removal;
//   * Deterministic Fail-Fast fallback to `A1` proxy + aggregated `AC-030` alerting on missing/corrupt models.
// - Submits camera-relative transforms computed in 64-bit IEEE-754 (`pos_ecef - eye_ecef`) prior to
//   `filament::math::mat4f` cast for `< 0.01 mm` surface precision (`|ECEF| ≈ 6,378,137 m`).

#include "cesium_tiles_bridge.hpp"
#include "filament_mesh_packer.hpp"
#include "sha256.hpp"
#include "unit_asset_stream_bridge.hpp"
#include "viewport_session_state.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <unordered_map>
#include <vector>

#include <filament/IndexBuffer.h>
#include <filament/Material.h>
#include <filament/MaterialInstance.h>
#include <filament/Scene.h>
#include <filament/Texture.h>
#include <filament/VertexBuffer.h>
#include <math/mat4.h>
#include <utils/Entity.h>

namespace our::viewport {

class FilamentContext;

/// Compute the 4x4 column-major camera-relative model matrix mapping a canonical `[-1, +1]^3` FLU unit box
/// (`half_extents_flu_m = [hx_F, hy_L, hz_U]`) rotated by `ori_quat_xyzw` and located at `pos_ecef` into
/// Filament's `(0, 0, 0)` floating-origin camera space (`pos_ecef - eye_ecef` evaluated in `f64` before `f32` cast).
void compute_camera_relative_box_matrix(
    const double pos_ecef[3],
    const float ori_quat_xyzw[4],
    const float half_extents_flu_m[3],
    const EcefVec3& eye_ecef,
    filament::math::mat4f& out_rel_f32,
    double out_exact_rel_f64_col_major[16]) noexcept;

/// Explicit distance thresholds controlling `A0 <-> A1 <-> Streaming <-> A2..A5` transitions.
struct AssetLodPolicyConfig {
    /// Units within `mesh_stream_max_distance_m` stream and upgrade from `A1` proxy to PBR `.glb` (`A2..A5`).
    double mesh_stream_max_distance_m = 50000.0;
    /// Units beyond `proxy_box_max_distance_m` detach 3D proxy geometry (`A0_SymbolOnly`).
    /// Defaults to planetary range (`50,000 km`) until `2.2b` 2D `our_app6_v1` symbol billboards render macro tiers.
    double proxy_box_max_distance_m = 50000000.0;
};

/// Diagnostic snapshot of one GPU-submitted entity transform & `A0–A5` state for verification tests.
struct SubmittedEntityTransformDiag {
    EntityKey key{};
    double world_pos_ecef[3] = {0.0, 0.0, 0.0};
    float ori_quat_xyzw[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    float half_extents_flu_m[3] = {1.0f, 1.0f, 1.0f};
    double exact_rel_col_major_f64[16] = {};
    filament::math::mat4f submitted_rel_f32{};
    bool visible_in_scene = false;
    UnitAssetLodState lod_state = UnitAssetLodState::A1_ProxyBox;
    std::size_t attached_mesh_primitive_count = 0U;
    std::size_t shared_mesh_ref_count = 0U;
};

class DynamicEntityLayer {
public:
    DynamicEntityLayer(FilamentContext& ctx, filament::Scene& scene);
    ~DynamicEntityLayer();

    DynamicEntityLayer(const DynamicEntityLayer&) = delete;
    DynamicEntityLayer& operator=(const DynamicEntityLayer&) = delete;

    /// Attach or replace the asynchronous `M5` unit `.glb` stream bridge (`UnitAssetStreamBridge`).
    /// Passing `nullptr` detaches streaming and cleanly returns all units to `A1` proxy boxes.
    void attach_unit_asset_streamer(std::shared_ptr<UnitAssetStreamBridge> bridge);

    /// Adjust `A0` / `A1` / `A2..A5` transition slant-range thresholds.
    void set_lod_policy(const AssetLodPolicyConfig& policy, const EcefVec3& current_eye_ecef);
    [[nodiscard]] const AssetLodPolicyConfig& lod_policy() const noexcept { return lod_policy_; }

    /// Clear accumulated `AC-030` negative cache alerts so degraded hashes may be re-requested on demand.
    void retry_degraded_assets();

    /// Switch active rendered `SpaceZoneId` (`0` = global open surface/air/sea/space; `>= 1` = isolated sub-zones).
    void set_active_space_zone(std::uint32_t space_zone_id, const EcefVec3& current_eye_ecef);
    [[nodiscard]] std::uint32_t active_space_zone() const noexcept { return active_space_zone_id_; }

    /// Synchronize GPU `Renderable`s, drain finished `M5` `.glb` upgrades, enforce `A0–A5` transitions,
    /// and update `f64 -> f32` camera-relative `TransformManager` matrices.
    void sync_from_views(
        const std::vector<PresentedUnitView>& units,
        const std::vector<PresentedClusterView>& clusters,
        const EcefVec3& eye_ecef);

    /// Drain ready `M5` models and re-evaluate `A0–A5` states + `f64 -> f32` transforms when `eye_ecef` moves.
    void rebase_to_camera_eye(const EcefVec3& eye_ecef);

    [[nodiscard]] std::size_t tracked_unit_renderable_count() const noexcept { return unit_slots_.size(); }
    [[nodiscard]] std::size_t visible_unit_count() const noexcept { return visible_unit_count_; }
    [[nodiscard]] std::size_t visible_cluster_count() const noexcept { return visible_cluster_count_; }
    [[nodiscard]] std::size_t shared_gpu_mesh_count() const noexcept { return shared_gpu_meshes_.size(); }
    [[nodiscard]] DynamicAssetTelemetrySummary streaming_telemetry() const;

    /// Query exact `f64` vs `mat4f` transform and `A0–A5` LOD state for `key`.
    [[nodiscard]] bool query_submitted_unit_diag(
        EntityKey key,
        SubmittedEntityTransformDiag& out_diag) const noexcept;

private:
    struct Sha256KeyHash {
        [[nodiscard]] std::size_t operator()(const Sha256Digest& d) const noexcept {
            std::size_t h = 0U;
            std::memcpy(&h, d.data(), sizeof(std::size_t));
            return h;
        }
    };

    struct GpuUnitMeshResource {
        struct Primitive {
            filament::VertexBuffer* vb = nullptr;
            filament::IndexBuffer* ib = nullptr;
            filament::MaterialInstance* mi = nullptr;
            std::uint32_t index_count = 0U;
            float local_aabb_min[3] = {0.0f, 0.0f, 0.0f};
            float local_aabb_max[3] = {0.0f, 0.0f, 0.0f};
            double primitive_to_flu_col_major[16] = {};
        };

        std::size_t ref_count = 0U;
        std::vector<filament::Texture*> textures;
        std::vector<Primitive> primitives;
    };

    struct DegradedAssetRecord {
        UnitAssetLoadStatus status = UnitAssetLoadStatus::HttpError;
        std::uint32_t http_status_code = 0U;
        std::string reason;
    };

    struct UnitRenderSlot {
        utils::Entity proxy_entity{};
        bool proxy_in_scene = false;
        WireAffiliation bound_affiliation = WireAffiliation::Unspecified;
        std::uint32_t space_zone_id = 0U;
        std::uint64_t embarked_in_parent = 0U;
        double pos_ecef[3] = {0.0, 0.0, 0.0};
        float ori_quat_xyzw[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        float half_extents_flu_m[3] = {1.0f, 1.0f, 1.0f};
        double exact_rel_col_major_f64[16] = {};
        filament::math::mat4f submitted_rel_f32{};

        bool has_glb_asset_hash = false;
        Sha256Digest glb_asset_hash{};
        UnitAssetLodState lod_state = UnitAssetLodState::A1_ProxyBox;
        std::uint64_t pending_request_id = 0U;
        std::shared_ptr<AssetAbortToken> abort_token;

        bool has_attached_mesh = false;
        Sha256Digest attached_mesh_hash{};
        std::vector<utils::Entity> mesh_entities;
        bool mesh_in_scene = false;
    };

    struct ClusterRenderSlot {
        utils::Entity entity{};
        bool in_scene = false;
        double centroid_ecef[3] = {0.0, 0.0, 0.0};
        float half_extents_flu_m[3] = {25.0f, 25.0f, 12.0f};
    };

    void init_shared_unit_cube_geometry();
    void init_affiliation_materials();
    [[nodiscard]] filament::MaterialInstance* material_for_affiliation(WireAffiliation aff) const noexcept;

    void set_proxy_in_scene(UnitRenderSlot& slot, bool visible);
    void set_mesh_in_scene(UnitRenderSlot& slot, bool visible);
    void cancel_slot_streaming(UnitRenderSlot& slot) noexcept;
    void attach_slot_pbr_mesh(UnitRenderSlot& slot, const Sha256Digest& hash, GpuUnitMeshResource& gpu_mesh);
    void detach_slot_pbr_mesh(UnitRenderSlot& slot) noexcept;
    [[nodiscard]] bool upload_shared_gpu_mesh(const Sha256Digest& hash, WorkerPackedMeshBundle& bundle);
    void destroy_gpu_mesh_resource(GpuUnitMeshResource& res) noexcept;
    [[nodiscard]] bool process_asset_stream_completions(const EcefVec3& eye_ecef);
    void apply_unit_slot_transform_and_visibility(UnitRenderSlot& slot, const EcefVec3& eye_ecef);
    void apply_cluster_slot_transform(ClusterRenderSlot& slot, const EcefVec3& eye_ecef);
    void recount_visible_entities() noexcept;
    void destroy_unit_slot(UnitRenderSlot& slot) noexcept;
    void destroy_cluster_slot(ClusterRenderSlot& slot) noexcept;

    FilamentContext& ctx_;
    filament::Scene& scene_;
    std::uint32_t active_space_zone_id_ = 0U;
    AssetLodPolicyConfig lod_policy_{};

    filament::VertexBuffer* cube_vb_ = nullptr;
    filament::IndexBuffer* cube_ib_ = nullptr;
    filament::Material* pbr_material_ = nullptr;
    filament::Material* unit_glb_material_ = nullptr;
    filament::Texture* fallback_white_texture_ = nullptr;
    std::array<filament::MaterialInstance*, 7> affiliation_materials_{};
    filament::MaterialInstance* cluster_material_ = nullptr;

    std::shared_ptr<UnitAssetStreamBridge> asset_streamer_;
    std::vector<UnitAssetLoadResult> completed_scratch_;
    std::unordered_map<Sha256Digest, GpuUnitMeshResource, Sha256KeyHash> shared_gpu_meshes_;
    std::unordered_map<Sha256Digest, DegradedAssetRecord, Sha256KeyHash> degraded_alerts_;

    std::map<EntityKey, UnitRenderSlot> unit_slots_;
    std::map<std::uint64_t, ClusterRenderSlot> cluster_slots_;
    bool eye_rebase_dirty_ = true;
    EcefVec3 last_rebased_eye_ecef_{};
    std::size_t visible_unit_count_ = 0U;
    std::size_t visible_cluster_count_ = 0U;
};

} // namespace our::viewport
