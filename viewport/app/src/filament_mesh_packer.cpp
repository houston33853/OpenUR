#include "filament_mesh_packer.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstring>
#include <utility>

#include <backend/BufferDescriptor.h>
#include <backend/PixelBufferDescriptor.h>
#include <geometry/SurfaceOrientation.h>

namespace our::viewport {

WorkerPackedMeshBundle pack_decoded_tile_tangents(CpuDecodedTile&& decoded) {
    WorkerPackedMeshBundle prepared;
    prepared.images = std::move(decoded.images);
    prepared.primitives.reserve(decoded.primitives.size());

    for (auto& src : decoded.primitives) {
        const std::size_t vcount = src.positions_xyz.size() / 3U;
        const std::size_t tri_count = src.indices.size() / 3U;
        if (vcount == 0U || tri_count == 0U) {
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

        WorkerPackedPrimitive dst{};
        dst.vertices.resize(vcount);
        for (std::size_t i = 0U; i < vcount; ++i) {
            dst.vertices[i] = PackedPbrVertex{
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
        dst.node_name = std::move(src.node_name);

        prepared.primitives.push_back(std::move(dst));
    }

    return prepared;
}

filament::VertexBuffer* create_packed_vertex_buffer(
    filament::Engine& engine,
    std::vector<PackedPbrVertex>&& vertices) {
    const std::size_t vcount = vertices.size();
    auto* vb = filament::VertexBuffer::Builder()
                   .vertexCount(static_cast<std::uint32_t>(vcount))
                   .bufferCount(1)
                   .attribute(
                       filament::VertexAttribute::POSITION,
                       0,
                       filament::VertexBuffer::AttributeType::FLOAT3,
                       offsetof(PackedPbrVertex, position),
                       sizeof(PackedPbrVertex))
                   .attribute(
                       filament::VertexAttribute::TANGENTS,
                       0,
                       filament::VertexBuffer::AttributeType::SHORT4,
                       offsetof(PackedPbrVertex, tangent_quat),
                       sizeof(PackedPbrVertex))
                   .normalized(filament::VertexAttribute::TANGENTS)
                   .attribute(
                       filament::VertexAttribute::UV0,
                       0,
                       filament::VertexBuffer::AttributeType::FLOAT2,
                       offsetof(PackedPbrVertex, uv0),
                       sizeof(PackedPbrVertex))
                   .attribute(
                       filament::VertexAttribute::COLOR,
                       0,
                       filament::VertexBuffer::AttributeType::UBYTE4,
                       offsetof(PackedPbrVertex, color),
                       sizeof(PackedPbrVertex))
                   .normalized(filament::VertexAttribute::COLOR)
                   .build(engine);

    const std::size_t byte_size = vcount * sizeof(PackedPbrVertex);
    auto* heap_copy = new std::vector<PackedPbrVertex>(std::move(vertices));
    vb->setBufferAt(
        engine,
        0,
        filament::backend::BufferDescriptor(
            heap_copy->data(),
            byte_size,
            [](void* /*buf*/, std::size_t /*size*/, void* user) {
                delete static_cast<std::vector<PackedPbrVertex>*>(user);
            },
            heap_copy));
    return vb;
}

filament::IndexBuffer* create_packed_index_buffer(
    filament::Engine& engine,
    std::vector<std::uint32_t>&& indices) {
    const std::size_t icount = indices.size();
    auto* ib = filament::IndexBuffer::Builder()
                   .indexCount(static_cast<std::uint32_t>(icount))
                   .bufferType(filament::IndexBuffer::IndexType::UINT)
                   .build(engine);

    const std::size_t byte_size = icount * sizeof(std::uint32_t);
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
    return ib;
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

} // namespace our::viewport
