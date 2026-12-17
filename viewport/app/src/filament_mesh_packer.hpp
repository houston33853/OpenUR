#pragma once

// Shared Google Filament worker-thread `SurfaceOrientation` tangent packer and GPU buffer/texture
// uploader (`2.1a.2` / `2.1b.2b` DRY canonical helper).
//
// Architectural Invariants (`ROADMAP.md §2.1a.2, §2.1b.2b`, `~/.gemini/GEMINI.md`):
// - `pack_decoded_tile_tangents()` runs strictly on background worker threads and touches zero Filament GPU objects.
// - Reused identically by `PlanetaryGlobeScene` (`3D Tiles 1.1` terrain) and `M5` dynamic `.glb` unit meshes
//   (`UnitAssetStreamBridge` + `DynamicEntityLayer`) with zero duplicated `SurfaceOrientation` / `VertexBuffer` code.

#include "cesium_tiles_bridge.hpp"

#include <cstdint>
#include <vector>

#include <filament/Engine.h>
#include <filament/IndexBuffer.h>
#include <filament/Texture.h>
#include <filament/VertexBuffer.h>
#include <math/vec2.h>
#include <math/vec3.h>
#include <math/vec4.h>

namespace our::viewport {

struct PackedPbrVertex {
    filament::math::float3 position;     // 12 bytes (offset 0)
    filament::math::short4 tangent_quat; //  8 bytes (offset 12)
    filament::math::float2 uv0;          //  8 bytes (offset 20)
    filament::math::ubyte4 color;        //  4 bytes (offset 28)
};
static_assert(sizeof(PackedPbrVertex) == 32, "PackedPbrVertex must be tightly packed to 32 bytes");

struct WorkerPackedPrimitive {
    std::vector<PackedPbrVertex> vertices;
    std::vector<std::uint32_t> indices;
    filament::math::float3 aabb_min{0.0f};
    filament::math::float3 aabb_max{0.0f};
    double primitive_to_tile_col_major[16] = {};
    filament::math::float4 base_color_factor{1.0f};
    float metallic_factor = 0.0f;
    float roughness_factor = 0.85f;
    bool double_sided = false;
    std::int32_t base_color_image_index = -1;
    std::string node_name;
};

struct WorkerPackedMeshBundle {
    std::vector<CpuRgba8Image> images;
    std::vector<WorkerPackedPrimitive> primitives;
};

/// Pack Filament `SurfaceOrientation` tangent quaternions on a worker thread (zero GPU calls).
[[nodiscard]] WorkerPackedMeshBundle pack_decoded_tile_tangents(CpuDecodedTile&& decoded);

/// Build a Filament `VertexBuffer` for `PackedPbrVertex` layout and upload vertex ownership asynchronously.
[[nodiscard]] filament::VertexBuffer* create_packed_vertex_buffer(
    filament::Engine& engine,
    std::vector<PackedPbrVertex>&& vertices);

/// Build a `UINT` Filament `IndexBuffer` and upload index ownership asynchronously.
[[nodiscard]] filament::IndexBuffer* create_packed_index_buffer(
    filament::Engine& engine,
    std::vector<std::uint32_t>&& indices);

/// Upload a decoded RGBA8 image as a mipmapped `SRGB8_A8` Filament `Texture`.
[[nodiscard]] filament::Texture* create_srgb_rgba8_texture(
    filament::Engine& engine,
    std::uint32_t width,
    std::uint32_t height,
    std::vector<std::uint8_t>&& pixels);

} // namespace our::viewport
