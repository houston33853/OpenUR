#define OUR_CESIUM_BRIDGE_EXPORTS 1

#include "cesium_tiles_bridge.hpp"

#include <Cesium3DTilesSelection/IPrepareRendererResources.h>
#include <Cesium3DTilesSelection/Tile.h>
#include <Cesium3DTilesSelection/TileContent.h>
#include <Cesium3DTilesSelection/Tileset.h>
#include <Cesium3DTilesSelection/TilesetExternals.h>
#include <Cesium3DTilesSelection/TilesetLoadFailureDetails.h>
#include <Cesium3DTilesSelection/TilesetOptions.h>
#include <Cesium3DTilesSelection/ViewState.h>
#include <Cesium3DTilesSelection/ViewUpdateResult.h>
#include <CesiumAsync/AsyncSystem.h>
#include <CesiumAsync/ITaskProcessor.h>
#include <CesiumCurl/CurlAssetAccessor.h>
#include <CesiumGeospatial/Cartographic.h>
#include <CesiumGeospatial/Ellipsoid.h>
#include <CesiumGltf/AccessorView.h>
#include <CesiumGltf/ExtensionKhrMaterialsUnlit.h>
#include <CesiumGltf/ExtensionKhrTextureBasisu.h>
#include <CesiumGltf/ExtensionTextureWebp.h>
#include <CesiumGltf/Image.h>
#include <CesiumGltf/Material.h>
#include <CesiumGltf/MeshPrimitive.h>
#include <CesiumGltf/Model.h>
#include <CesiumGltf/Texture.h>
#include <CesiumGltfContent/GltfUtilities.h>
#include <CesiumGltfConverters/registerAllConverterTypes.h>
#include <CesiumGltfReader/GltfReader.h>
#include <CesiumImage/ImageAsset.h>
#include <CesiumUtility/CreditSystem.h>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <unordered_map>

namespace our::viewport {
namespace {

void ensure_gltf_converters_registered() {
    static std::once_flag s_register_converters_once;
    std::call_once(s_register_converters_once, []() {
        CesiumGltfConverters::registerAllConverterTypes();
    });
}

/// Proper orthogonal rotation $R_{\text{gltf}\to\text{FLU}}$ (`COMBAT_UNITS_AND_3D_ASSETS.md §4.1`, $\det = +1$):
/// `x_F = z_gltf`, `y_L = x_gltf`, `z_U = y_gltf`.
glm::dmat4 make_gltf_to_flu_matrix() noexcept {
    // Column-major `glm::dmat4`: col0 = image(x_gltf)=(0,1,0,0), col1 = image(y_gltf)=(0,0,1,0), col2 = image(z_gltf)=(1,0,0,0).
    return glm::dmat4(
        glm::dvec4(0.0, 1.0, 0.0, 0.0),
        glm::dvec4(0.0, 0.0, 1.0, 0.0),
        glm::dvec4(1.0, 0.0, 0.0, 0.0),
        glm::dvec4(0.0, 0.0, 0.0, 1.0));
}

/// Fixed-size worker thread pool implementing `CesiumAsync::ITaskProcessor` without per-task thread creation.
class WorkerThreadPool final : public CesiumAsync::ITaskProcessor {
public:
    explicit WorkerThreadPool(std::uint32_t thread_count) {
        const std::uint32_t count = std::max<std::uint32_t>(1U, thread_count);
        workers_.reserve(count);
        for (std::uint32_t i = 0; i < count; ++i) {
            workers_.emplace_back([this]() { worker_loop(); });
        }
    }

    ~WorkerThreadPool() override {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        cv_.notify_all();
        for (auto& t : workers_) {
            if (t.joinable()) {
                t.join();
            }
        }
    }

    void startTask(std::function<void()> f) override {
        if (!f) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopping_) {
                return;
            }
            queue_.push_back(std::move(f));
        }
        cv_.notify_one();
    }

private:
    void worker_loop() {
        for (;;) {
            std::function<void()> task;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this]() { return stopping_ || !queue_.empty(); });
                if (stopping_ && queue_.empty()) {
                    return;
                }
                task = std::move(queue_.front());
                queue_.pop_front();
            }
            task();
        }
    }

    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<std::function<void()>> queue_;
    std::vector<std::thread> workers_;
    bool stopping_ = false;
};

template <typename T>
float component_to_float(T v, bool normalized) noexcept {
    if constexpr (std::is_floating_point_v<T>) {
        return static_cast<float>(v);
    } else if constexpr (std::is_signed_v<T>) {
        if (!normalized) {
            return static_cast<float>(v);
        }
        constexpr double denom = static_cast<double>(std::numeric_limits<T>::max());
        return static_cast<float>(std::max(-1.0, static_cast<double>(v) / denom));
    } else {
        if (!normalized) {
            return static_cast<float>(v);
        }
        constexpr double denom = static_cast<double>(std::numeric_limits<T>::max());
        return static_cast<float>(static_cast<double>(v) / denom);
    }
}

std::uint8_t float_to_unorm8(float v) noexcept {
    const float clamped = std::clamp(v, 0.0f, 1.0f);
    return static_cast<std::uint8_t>(std::lround(clamped * 255.0f));
}

bool extract_indices_as_triangles(
    const CesiumGltf::Model& model,
    const CesiumGltf::MeshPrimitive& primitive,
    std::size_t vertex_count,
    std::vector<std::uint32_t>& out_triangles) {
    std::vector<std::uint32_t> raw_indices;
    if (primitive.indices >= 0) {
        const CesiumGltf::Accessor* acc = CesiumGltf::Model::getSafe(&model.accessors, primitive.indices);
        if (acc == nullptr) {
            return false;
        }
        CesiumGltf::createAccessorView(model, *acc, [&raw_indices](const auto& view) {
            if (view.status() != CesiumGltf::AccessorViewStatus::Valid) {
                return;
            }
            using Elem = typename std::decay_t<decltype(view)>::value_type;
            if constexpr (std::is_same_v<Elem, CesiumGltf::AccessorTypes::SCALAR<std::uint8_t>> ||
                          std::is_same_v<Elem, CesiumGltf::AccessorTypes::SCALAR<std::uint16_t>> ||
                          std::is_same_v<Elem, CesiumGltf::AccessorTypes::SCALAR<std::uint32_t>>) {
                raw_indices.resize(static_cast<std::size_t>(view.size()));
                for (int64_t i = 0; i < view.size(); ++i) {
                    raw_indices[static_cast<std::size_t>(i)] = static_cast<std::uint32_t>(view[i].value[0]);
                }
            }
        });
    } else {
        raw_indices.resize(vertex_count);
        for (std::size_t i = 0; i < vertex_count; ++i) {
            raw_indices[i] = static_cast<std::uint32_t>(i);
        }
    }

    if (raw_indices.size() < 3) {
        return false;
    }

    out_triangles.clear();
    if (primitive.mode == CesiumGltf::MeshPrimitive::Mode::TRIANGLES) {
        const std::size_t tri_count = raw_indices.size() / 3;
        out_triangles.reserve(tri_count * 3);
        for (std::size_t t = 0; t < tri_count; ++t) {
            const std::uint32_t i0 = raw_indices[t * 3 + 0];
            const std::uint32_t i1 = raw_indices[t * 3 + 1];
            const std::uint32_t i2 = raw_indices[t * 3 + 2];
            if (i0 < vertex_count && i1 < vertex_count && i2 < vertex_count) {
                out_triangles.push_back(i0);
                out_triangles.push_back(i1);
                out_triangles.push_back(i2);
            }
        }
    } else if (primitive.mode == CesiumGltf::MeshPrimitive::Mode::TRIANGLE_STRIP) {
        out_triangles.reserve((raw_indices.size() - 2) * 3);
        for (std::size_t t = 0; t + 2 < raw_indices.size(); ++t) {
            const std::uint32_t i0 = (t % 2 == 0) ? raw_indices[t + 0] : raw_indices[t + 1];
            const std::uint32_t i1 = (t % 2 == 0) ? raw_indices[t + 1] : raw_indices[t + 0];
            const std::uint32_t i2 = raw_indices[t + 2];
            if (i0 != i1 && i1 != i2 && i0 != i2 &&
                i0 < vertex_count && i1 < vertex_count && i2 < vertex_count) {
                out_triangles.push_back(i0);
                out_triangles.push_back(i1);
                out_triangles.push_back(i2);
            }
        }
    } else if (primitive.mode == CesiumGltf::MeshPrimitive::Mode::TRIANGLE_FAN) {
        out_triangles.reserve((raw_indices.size() - 2) * 3);
        const std::uint32_t center = raw_indices[0];
        for (std::size_t t = 1; t + 1 < raw_indices.size(); ++t) {
            const std::uint32_t i1 = raw_indices[t];
            const std::uint32_t i2 = raw_indices[t + 1];
            if (center < vertex_count && i1 < vertex_count && i2 < vertex_count) {
                out_triangles.push_back(center);
                out_triangles.push_back(i1);
                out_triangles.push_back(i2);
            }
        }
    } else {
        return false;
    }

    return !out_triangles.empty();
}

bool read_vec3_attribute(
    const CesiumGltf::Model& model,
    std::int32_t accessor_index,
    std::vector<glm::dvec3>& out_values) {
    const CesiumGltf::Accessor* acc = CesiumGltf::Model::getSafe(&model.accessors, accessor_index);
    if (acc == nullptr) {
        return false;
    }
    const bool normalized = acc->normalized;
    bool ok = false;
    CesiumGltf::createAccessorView(model, *acc, [&](const auto& view) {
        if (view.status() != CesiumGltf::AccessorViewStatus::Valid) {
            return;
        }
        using Elem = typename std::decay_t<decltype(view)>::value_type;
        if constexpr (
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC3<float>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC3<double>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC3<std::int8_t>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC3<std::uint8_t>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC3<std::int16_t>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC3<std::uint16_t>>) {
            out_values.resize(static_cast<std::size_t>(view.size()));
            for (int64_t i = 0; i < view.size(); ++i) {
                const auto& elem = view[i].value;
                out_values[static_cast<std::size_t>(i)] = glm::dvec3(
                    static_cast<double>(component_to_float(elem[0], normalized)),
                    static_cast<double>(component_to_float(elem[1], normalized)),
                    static_cast<double>(component_to_float(elem[2], normalized)));
            }
            ok = true;
        }
    });
    return ok;
}

bool read_vec2_attribute(
    const CesiumGltf::Model& model,
    std::int32_t accessor_index,
    std::vector<float>& out_uvs_xy) {
    const CesiumGltf::Accessor* acc = CesiumGltf::Model::getSafe(&model.accessors, accessor_index);
    if (acc == nullptr) {
        return false;
    }
    const bool normalized = acc->normalized;
    bool ok = false;
    CesiumGltf::createAccessorView(model, *acc, [&](const auto& view) {
        if (view.status() != CesiumGltf::AccessorViewStatus::Valid) {
            return;
        }
        using Elem = typename std::decay_t<decltype(view)>::value_type;
        if constexpr (
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC2<float>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC2<double>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC2<std::int8_t>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC2<std::uint8_t>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC2<std::int16_t>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC2<std::uint16_t>>) {
            out_uvs_xy.resize(static_cast<std::size_t>(view.size()) * 2U);
            for (int64_t i = 0; i < view.size(); ++i) {
                const auto& elem = view[i].value;
                out_uvs_xy[static_cast<std::size_t>(i) * 2U + 0U] = component_to_float(elem[0], normalized);
                out_uvs_xy[static_cast<std::size_t>(i) * 2U + 1U] = component_to_float(elem[1], normalized);
            }
            ok = true;
        }
    });
    return ok;
}

bool read_color_rgba8_attribute(
    const CesiumGltf::Model& model,
    std::int32_t accessor_index,
    std::vector<std::uint8_t>& out_rgba8) {
    const CesiumGltf::Accessor* acc = CesiumGltf::Model::getSafe(&model.accessors, accessor_index);
    if (acc == nullptr) {
        return false;
    }
    const bool normalized = acc->normalized || acc->componentType != CesiumGltf::Accessor::ComponentType::FLOAT;
    bool ok = false;
    CesiumGltf::createAccessorView(model, *acc, [&](const auto& view) {
        if (view.status() != CesiumGltf::AccessorViewStatus::Valid) {
            return;
        }
        using Elem = typename std::decay_t<decltype(view)>::value_type;
        if constexpr (
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC3<float>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC3<std::uint8_t>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC3<std::uint16_t>>) {
            out_rgba8.resize(static_cast<std::size_t>(view.size()) * 4U);
            for (int64_t i = 0; i < view.size(); ++i) {
                const auto& c = view[i].value;
                out_rgba8[static_cast<std::size_t>(i) * 4U + 0U] = float_to_unorm8(component_to_float(c[0], normalized));
                out_rgba8[static_cast<std::size_t>(i) * 4U + 1U] = float_to_unorm8(component_to_float(c[1], normalized));
                out_rgba8[static_cast<std::size_t>(i) * 4U + 2U] = float_to_unorm8(component_to_float(c[2], normalized));
                out_rgba8[static_cast<std::size_t>(i) * 4U + 3U] = 255U;
            }
            ok = true;
        } else if constexpr (
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC4<float>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC4<std::uint8_t>> ||
            std::is_same_v<Elem, CesiumGltf::AccessorTypes::VEC4<std::uint16_t>>) {
            out_rgba8.resize(static_cast<std::size_t>(view.size()) * 4U);
            for (int64_t i = 0; i < view.size(); ++i) {
                const auto& c = view[i].value;
                out_rgba8[static_cast<std::size_t>(i) * 4U + 0U] = float_to_unorm8(component_to_float(c[0], normalized));
                out_rgba8[static_cast<std::size_t>(i) * 4U + 1U] = float_to_unorm8(component_to_float(c[1], normalized));
                out_rgba8[static_cast<std::size_t>(i) * 4U + 2U] = float_to_unorm8(component_to_float(c[2], normalized));
                out_rgba8[static_cast<std::size_t>(i) * 4U + 3U] = float_to_unorm8(component_to_float(c[3], normalized));
            }
            ok = true;
        }
    });
    return ok;
}

std::int32_t decode_or_reuse_gltf_image(
    const CesiumGltf::Model& model,
    std::int32_t gltf_image_index,
    std::unordered_map<std::int32_t, std::int32_t>& image_remap,
    std::vector<CpuRgba8Image>& out_images) {
    if (gltf_image_index < 0) {
        return -1;
    }
    const auto found = image_remap.find(gltf_image_index);
    if (found != image_remap.end()) {
        return found->second;
    }

    const CesiumGltf::Image* gltf_img = CesiumGltf::Model::getSafe(&model.images, gltf_image_index);
    if (gltf_img == nullptr || gltf_img->pAsset == nullptr) {
        return -1;
    }
    const CesiumImage::ImageAsset& asset = *gltf_img->pAsset;
    if (asset.width <= 0 || asset.height <= 0 ||
        asset.compressedPixelFormat != CesiumImage::GpuCompressedPixelFormat::NONE ||
        asset.bytesPerChannel != 1 || asset.channels < 1 || asset.channels > 4) {
        return -1;
    }

    const std::size_t pixel_count =
        static_cast<std::size_t>(asset.width) * static_cast<std::size_t>(asset.height);
    const std::size_t src_bytes_needed = pixel_count * static_cast<std::size_t>(asset.channels);
    if (asset.pixelData.size() < src_bytes_needed) {
        return -1;
    }

    CpuRgba8Image rgba{};
    rgba.width = static_cast<std::uint32_t>(asset.width);
    rgba.height = static_cast<std::uint32_t>(asset.height);
    rgba.pixels.resize(pixel_count * 4U);

    const auto* src = reinterpret_cast<const std::uint8_t*>(asset.pixelData.data());
    if (asset.channels == 4) {
        std::memcpy(rgba.pixels.data(), src, pixel_count * 4U);
    } else if (asset.channels == 3) {
        for (std::size_t p = 0; p < pixel_count; ++p) {
            rgba.pixels[p * 4U + 0U] = src[p * 3U + 0U];
            rgba.pixels[p * 4U + 1U] = src[p * 3U + 1U];
            rgba.pixels[p * 4U + 2U] = src[p * 3U + 2U];
            rgba.pixels[p * 4U + 3U] = 255U;
        }
    } else if (asset.channels == 2) {
        for (std::size_t p = 0; p < pixel_count; ++p) {
            const std::uint8_t g = src[p * 2U + 0U];
            rgba.pixels[p * 4U + 0U] = g;
            rgba.pixels[p * 4U + 1U] = g;
            rgba.pixels[p * 4U + 2U] = g;
            rgba.pixels[p * 4U + 3U] = src[p * 2U + 1U];
        }
    } else {
        for (std::size_t p = 0; p < pixel_count; ++p) {
            const std::uint8_t g = src[p];
            rgba.pixels[p * 4U + 0U] = g;
            rgba.pixels[p * 4U + 1U] = g;
            rgba.pixels[p * 4U + 2U] = g;
            rgba.pixels[p * 4U + 3U] = 255U;
        }
    }

    const auto new_idx = static_cast<std::int32_t>(out_images.size());
    out_images.push_back(std::move(rgba));
    image_remap.emplace(gltf_image_index, new_idx);
    return new_idx;
}

CpuDecodedTile decode_gltf_model_with_root_transform(
    CesiumGltf::Model& model,
    const glm::dmat4& model_to_target,
    glm::dvec3* out_gltf_min,
    glm::dvec3* out_gltf_max,
    glm::dvec3* out_target_min,
    glm::dvec3* out_target_max) {
    // Ensure every triangle primitive has smooth vertex normals before packing tangent frames.
    model.generateMissingNormalsSmooth();

    if (out_gltf_min != nullptr) {
        *out_gltf_min = glm::dvec3(std::numeric_limits<double>::max());
    }
    if (out_gltf_max != nullptr) {
        *out_gltf_max = glm::dvec3(std::numeric_limits<double>::lowest());
    }
    if (out_target_min != nullptr) {
        *out_target_min = glm::dvec3(std::numeric_limits<double>::max());
    }
    if (out_target_max != nullptr) {
        *out_target_max = glm::dvec3(std::numeric_limits<double>::lowest());
    }

    CpuDecodedTile decoded{};
    std::unordered_map<std::int32_t, std::int32_t> image_remap;

    model.forEachPrimitiveInScene(
        -1,
        [&](const CesiumGltf::Model& gltf,
            const CesiumGltf::Node& node,
            const CesiumGltf::Mesh& /*mesh*/,
            const CesiumGltf::MeshPrimitive& primitive,
            const glm::dmat4& node_transform) {
            const auto pos_it = primitive.attributes.find("POSITION");
            if (pos_it == primitive.attributes.end()) {
                return;
            }

            std::vector<glm::dvec3> raw_positions;
            if (!read_vec3_attribute(gltf, pos_it->second, raw_positions) || raw_positions.empty()) {
                return;
            }
            const std::size_t vcount = raw_positions.size();

            CpuDecodedPrimitive out_prim{};
            out_prim.node_name = node.name;
            if (!extract_indices_as_triangles(gltf, primitive, vcount, out_prim.indices)) {
                return;
            }

            // Rebase vertex positions around the primitive's double-precision local centroid so both
            // GPU float32 vertices and camera-relative model matrices retain sub-millimeter precision.
            glm::dvec3 dmin(std::numeric_limits<double>::max());
            glm::dvec3 dmax(std::numeric_limits<double>::lowest());
            const glm::dmat4 prim_to_target = model_to_target * node_transform;
            for (const glm::dvec3& p : raw_positions) {
                dmin = glm::min(dmin, p);
                dmax = glm::max(dmax, p);
                if (out_gltf_min != nullptr && out_gltf_max != nullptr) {
                    const glm::dvec3 p_gltf = glm::dvec3(node_transform * glm::dvec4(p, 1.0));
                    *out_gltf_min = glm::min(*out_gltf_min, p_gltf);
                    *out_gltf_max = glm::max(*out_gltf_max, p_gltf);
                }
                if (out_target_min != nullptr && out_target_max != nullptr) {
                    const glm::dvec3 p_target = glm::dvec3(prim_to_target * glm::dvec4(p, 1.0));
                    *out_target_min = glm::min(*out_target_min, p_target);
                    *out_target_max = glm::max(*out_target_max, p_target);
                }
            }
            const glm::dvec3 local_centroid = 0.5 * (dmin + dmax);

            out_prim.positions_xyz.resize(vcount * 3U);
            float fmin[3] = {
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max()};
            float fmax[3] = {
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest()};

            for (std::size_t i = 0; i < vcount; ++i) {
                const glm::dvec3 rel = raw_positions[i] - local_centroid;
                const auto rx = static_cast<float>(rel.x);
                const auto ry = static_cast<float>(rel.y);
                const auto rz = static_cast<float>(rel.z);
                out_prim.positions_xyz[i * 3U + 0U] = rx;
                out_prim.positions_xyz[i * 3U + 1U] = ry;
                out_prim.positions_xyz[i * 3U + 2U] = rz;
                fmin[0] = std::min(fmin[0], rx);
                fmin[1] = std::min(fmin[1], ry);
                fmin[2] = std::min(fmin[2], rz);
                fmax[0] = std::max(fmax[0], rx);
                fmax[1] = std::max(fmax[1], ry);
                fmax[2] = std::max(fmax[2], rz);
            }
            // Guard against zero-thickness planar AABBs getting culled at grazing angles.
            for (int axis = 0; axis < 3; ++axis) {
                out_prim.local_aabb_min[axis] = fmin[axis] - 0.05f;
                out_prim.local_aabb_max[axis] = fmax[axis] + 0.05f;
            }

            std::vector<glm::dvec3> raw_normals;
            const auto norm_it = primitive.attributes.find("NORMAL");
            const bool has_normals =
                (norm_it != primitive.attributes.end()) &&
                read_vec3_attribute(gltf, norm_it->second, raw_normals) &&
                (raw_normals.size() == vcount);

            out_prim.normals_xyz.resize(vcount * 3U);
            for (std::size_t i = 0; i < vcount; ++i) {
                glm::dvec3 n = has_normals ? raw_normals[i] : glm::dvec3(0.0, 1.0, 0.0);
                const double len = glm::length(n);
                if (len > 1e-9) {
                    n /= len;
                } else {
                    n = glm::dvec3(0.0, 1.0, 0.0);
                }
                out_prim.normals_xyz[i * 3U + 0U] = static_cast<float>(n.x);
                out_prim.normals_xyz[i * 3U + 1U] = static_cast<float>(n.y);
                out_prim.normals_xyz[i * 3U + 2U] = static_cast<float>(n.z);
            }

            const auto uv_it = primitive.attributes.find("TEXCOORD_0");
            if (uv_it == primitive.attributes.end() ||
                !read_vec2_attribute(gltf, uv_it->second, out_prim.uvs_xy) ||
                out_prim.uvs_xy.size() != vcount * 2U) {
                out_prim.uvs_xy.assign(vcount * 2U, 0.0f);
            }

            const auto col_it = primitive.attributes.find("COLOR_0");
            if (col_it == primitive.attributes.end() ||
                !read_color_rgba8_attribute(gltf, col_it->second, out_prim.colors_rgba8) ||
                out_prim.colors_rgba8.size() != vcount * 4U) {
                out_prim.colors_rgba8.assign(vcount * 4U, 255U);
            }

            const glm::dmat4 rebased_to_target =
                model_to_target * node_transform * glm::translate(glm::dmat4(1.0), local_centroid);
            std::memcpy(
                out_prim.primitive_to_tile_col_major,
                glm::value_ptr(rebased_to_target),
                sizeof(double) * 16U);

            const CesiumGltf::Material* mat = CesiumGltf::Model::getSafe(&gltf.materials, primitive.material);
            if (mat != nullptr) {
                out_prim.double_sided = mat->doubleSided;
                const bool is_unlit_ext =
                    (mat->getExtension<CesiumGltf::ExtensionKhrMaterialsUnlit>() != nullptr);
                if (mat->pbrMetallicRoughness.has_value()) {
                    const auto& pbr = *mat->pbrMetallicRoughness;
                    for (std::size_t c = 0; c < 4U && c < pbr.baseColorFactor.size(); ++c) {
                        out_prim.base_color_factor[c] = static_cast<float>(pbr.baseColorFactor[c]);
                    }
                    if (is_unlit_ext) {
                        // Photogrammetry 3D Tiles frequently attach `KHR_materials_unlit` while leaving
                        // glTF's schema default `metallicFactor = 1.0`, which would zero out PBR diffuse albedo.
                        out_prim.metallic_factor = 0.0f;
                        out_prim.roughness_factor = 0.90f;
                    } else {
                        out_prim.metallic_factor = std::clamp(static_cast<float>(pbr.metallicFactor), 0.0f, 1.0f);
                        out_prim.roughness_factor = std::clamp(static_cast<float>(pbr.roughnessFactor), 0.045f, 1.0f);
                    }

                    if (pbr.baseColorTexture.has_value()) {
                        const CesiumGltf::Texture* tex =
                            CesiumGltf::Model::getSafe(&gltf.textures, pbr.baseColorTexture->index);
                        if (tex != nullptr) {
                            std::int32_t img_idx = tex->source;
                            if (img_idx < 0) {
                                if (const auto* basisu =
                                        tex->getExtension<CesiumGltf::ExtensionKhrTextureBasisu>()) {
                                    img_idx = basisu->source;
                                } else if (const auto* webp =
                                               tex->getExtension<CesiumGltf::ExtensionTextureWebp>()) {
                                    img_idx = webp->source;
                                }
                            }
                            out_prim.base_color_image_index =
                                decode_or_reuse_gltf_image(gltf, img_idx, image_remap, decoded.images);
                        }
                    }
                }
            }

            decoded.primitives.push_back(std::move(out_prim));
        });

    return decoded;
}

CpuDecodedTile decode_gltf_model_on_worker(CesiumGltf::Model& model) {
    glm::dmat4 model_to_tile(1.0);
    model_to_tile = CesiumGltfContent::GltfUtilities::applyRtcCenter(model, model_to_tile);
    model_to_tile = CesiumGltfContent::GltfUtilities::applyGltfUpAxisTransform(model, model_to_tile);
    return decode_gltf_model_with_root_transform(
        model,
        model_to_tile,
        nullptr,
        nullptr,
        nullptr,
        nullptr);
}

class CallbackPrepareRendererResources final
    : public Cesium3DTilesSelection::IPrepareRendererResources {
public:
    explicit CallbackPrepareRendererResources(TileRendererCallbacks callbacks)
        : callbacks_(std::move(callbacks)) {}

    CesiumAsync::Future<Cesium3DTilesSelection::TileLoadResultAndRenderResources>
    prepareInLoadThread(
        const CesiumAsync::AsyncSystem& asyncSystem,
        Cesium3DTilesSelection::TileLoadResult&& tileLoadResult,
        const glm::dmat4& /*transform*/,
        const std::any& /*rendererOptions*/) override {
        void* worker_payload = nullptr;
        if (tileLoadResult.state == Cesium3DTilesSelection::TileLoadResultState::Success) {
            if (auto* model = std::get_if<CesiumGltf::Model>(&tileLoadResult.contentKind)) {
                CpuDecodedTile decoded = decode_gltf_model_on_worker(*model);
                if (!decoded.primitives.empty() && callbacks_.prepare_in_worker_thread) {
                    worker_payload = callbacks_.prepare_in_worker_thread(std::move(decoded));
                }
            }
        }
        return asyncSystem.createResolvedFuture(
            Cesium3DTilesSelection::TileLoadResultAndRenderResources{
                std::move(tileLoadResult),
                worker_payload,
            });
    }

    void* prepareInMainThread(
        Cesium3DTilesSelection::Tile& /*tile*/,
        void* pLoadThreadResult) override {
        if (pLoadThreadResult == nullptr) {
            return nullptr;
        }
        if (!callbacks_.upload_in_main_thread) {
            if (callbacks_.free_resources) {
                callbacks_.free_resources(pLoadThreadResult, nullptr);
            }
            return nullptr;
        }
        return callbacks_.upload_in_main_thread(pLoadThreadResult);
    }

    void free(
        Cesium3DTilesSelection::Tile& /*tile*/,
        void* pLoadThreadResult,
        void* pMainThreadResult) noexcept override {
        if ((pLoadThreadResult != nullptr || pMainThreadResult != nullptr) &&
            callbacks_.free_resources) {
            callbacks_.free_resources(pLoadThreadResult, pMainThreadResult);
        }
    }

    void attachRasterInMainThread(
        const Cesium3DTilesSelection::Tile& /*tile*/,
        std::int32_t /*overlayTextureCoordinateID*/,
        const CesiumRasterOverlays::RasterOverlayTile& /*rasterTile*/,
        void* /*pMainThreadRendererResources*/,
        const glm::dvec2& /*translation*/,
        const glm::dvec2& /*scale*/) override {}

    void detachRasterInMainThread(
        const Cesium3DTilesSelection::Tile& /*tile*/,
        std::int32_t /*overlayTextureCoordinateID*/,
        const CesiumRasterOverlays::RasterOverlayTile& /*rasterTile*/,
        void* /*pMainThreadRendererResources*/) noexcept override {}

    void* prepareRasterInLoadThread(
        CesiumImage::ImageAsset& /*image*/,
        const std::any& /*rendererOptions*/) override {
        return nullptr;
    }

    void* prepareRasterInMainThread(
        CesiumRasterOverlays::RasterOverlayTile& /*rasterTile*/,
        void* /*pLoadThreadResult*/) override {
        return nullptr;
    }

    void freeRaster(
        const CesiumRasterOverlays::RasterOverlayTile& /*rasterTile*/,
        void* /*pLoadThreadResult*/,
        void* /*pMainThreadResult*/) noexcept override {}

private:
    TileRendererCallbacks callbacks_;
};

std::string detect_ca_bundle_file() {
    if (const char* env_curl_ca = std::getenv("CURL_CA_BUNDLE");
        env_curl_ca != nullptr && env_curl_ca[0] != '\0') {
        std::error_code ec;
        if (std::filesystem::is_regular_file(env_curl_ca, ec)) {
            return env_curl_ca;
        }
    }
    if (const char* env_ssl_file = std::getenv("SSL_CERT_FILE");
        env_ssl_file != nullptr && env_ssl_file[0] != '\0') {
        std::error_code ec;
        if (std::filesystem::is_regular_file(env_ssl_file, ec)) {
            return env_ssl_file;
        }
    }
#if defined(__APPLE__)
    {
        std::error_code ec;
        if (std::filesystem::is_regular_file("/etc/ssl/cert.pem", ec)) {
            return "/etc/ssl/cert.pem";
        }
    }
#endif
    return {};
}

} // namespace

EcefVec3 wgs84_geodetic_to_ecef(const Wgs84Geodetic& geodetic) noexcept {
    const glm::dvec3 p = CesiumGeospatial::Ellipsoid::WGS84.cartographicToCartesian(
        CesiumGeospatial::Cartographic(
            geodetic.longitude_rad,
            geodetic.latitude_rad,
            geodetic.height_m));
    return EcefVec3{p.x, p.y, p.z};
}

Wgs84Geodetic wgs84_ecef_to_geodetic(const EcefVec3& ecef) noexcept {
    const auto carto = CesiumGeospatial::Ellipsoid::WGS84.cartesianToCartographic(
        glm::dvec3(ecef.x, ecef.y, ecef.z));
    if (!carto.has_value()) {
        return Wgs84Geodetic{0.0, 0.0, -kWgs84SemiMajorMeters};
    }
    return Wgs84Geodetic{carto->longitude, carto->latitude, carto->height};
}

EcefVec3 wgs84_geodetic_surface_normal(const EcefVec3& ecef) noexcept {
    const glm::dvec3 n = CesiumGeospatial::Ellipsoid::WGS84.geodeticSurfaceNormal(
        glm::dvec3(ecef.x, ecef.y, ecef.z));
    return EcefVec3{n.x, n.y, n.z};
}

struct CesiumTilesetBridge::Impl {
    std::shared_ptr<WorkerThreadPool> task_processor;
    CesiumAsync::AsyncSystem async_system;
    std::shared_ptr<CesiumCurl::CurlAssetAccessor> asset_accessor;
    std::shared_ptr<CallbackPrepareRendererResources> prepare_resources;
    std::shared_ptr<CesiumUtility::CreditSystem> credit_system;
    std::unique_ptr<Cesium3DTilesSelection::Tileset> tileset;

    std::mutex error_mutex;
    std::uint32_t load_error_count = 0;
    std::string last_load_error;

    explicit Impl(const TilesetSourceConfig& config, TileRendererCallbacks&& callbacks)
        : task_processor(std::make_shared<WorkerThreadPool>(config.worker_thread_count))
        , async_system(task_processor) {
        ensure_gltf_converters_registered();

        if (config.ion_asset_id <= 0 && config.url.empty()) {
            throw std::invalid_argument(
                "CesiumTilesetBridge requires either a non-empty TilesetSourceConfig::url or ion_asset_id > 0");
        }

        CesiumCurl::CurlAssetAccessorOptions curl_opts{};
        curl_opts.userAgent = "OUR-Viewport/0.1 (CesiumNative/0.67.0)";
        curl_opts.certificateFile = detect_ca_bundle_file();
        asset_accessor = std::make_shared<CesiumCurl::CurlAssetAccessor>(curl_opts);

        prepare_resources = std::make_shared<CallbackPrepareRendererResources>(std::move(callbacks));
        credit_system = std::make_shared<CesiumUtility::CreditSystem>();

        Cesium3DTilesSelection::TilesetExternals externals{
            .pAssetAccessor = asset_accessor,
            .pPrepareRendererResources = prepare_resources,
            .asyncSystem = async_system,
            .pCreditSystem = credit_system,
        };

        Cesium3DTilesSelection::TilesetOptions opts{};
        opts.maximumScreenSpaceError = config.maximum_screen_space_error;
        opts.maximumSimultaneousTileLoads = config.maximum_simultaneous_tile_loads;
        opts.maximumCachedBytes = config.maximum_cached_bytes;
        opts.forbidHoles = config.forbid_holes;
        opts.preloadAncestors = config.preload_ancestors;
        opts.preloadSiblings = config.preload_siblings;
        opts.enableOcclusionCulling = false;
        opts.delayRefinementForOcclusion = false;
        opts.loadErrorCallback = [this](const Cesium3DTilesSelection::TilesetLoadFailureDetails& details) {
            std::lock_guard<std::mutex> lock(error_mutex);
            ++load_error_count;
            last_load_error = details.message;
        };

        if (config.ion_asset_id > 0) {
            tileset = std::make_unique<Cesium3DTilesSelection::Tileset>(
                externals,
                config.ion_asset_id,
                config.ion_access_token,
                opts,
                config.ion_endpoint_url);
        } else {
            tileset = std::make_unique<Cesium3DTilesSelection::Tileset>(
                externals,
                config.url,
                opts);
        }
    }

    ~Impl() {
        if (tileset) {
            // Drain any in-flight tile loads before destroying `Tileset` so `IPrepareRendererResources::free`
            // runs deterministically on the main thread while the Filament `Engine` is still alive.
            tileset->waitForAllLoadsToComplete(5000.0);
            auto destruction_done = tileset->getAsyncDestructionCompleteEvent();
            tileset.reset();
            while (!destruction_done.isReady()) {
                asset_accessor->tick();
                async_system.dispatchMainThreadTasks();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            async_system.dispatchMainThreadTasks();
        }
    }
};

CesiumTilesetBridge::CesiumTilesetBridge(std::unique_ptr<Impl> impl) noexcept
    : impl_(std::move(impl)) {}

AbiStatus CesiumTilesetBridge::create_abi(
    const TilesetSourceConfig& config,
    TileRendererCallbacks callbacks,
    std::unique_ptr<CesiumTilesetBridge>& out_bridge,
    std::string& out_error) noexcept {
    // `Impl` construction validates `TilesetSourceConfig` and may throw (`FIL-03`): translate inside this dylib.
    return run_abi_boundary(out_error, [&]() {
        auto impl = std::make_unique<Impl>(config, std::move(callbacks));
        out_bridge.reset(new CesiumTilesetBridge(std::move(impl)));
    });
}

CesiumTilesetBridge::~CesiumTilesetBridge() = default;

TilesetFrameStats CesiumTilesetBridge::update_view_and_load(
    const GlobeViewFrustumEcef& view,
    float delta_time_sec,
    std::vector<VisibleTileEntry>& out_visible_tiles) {
    impl_->asset_accessor->tick();
    impl_->async_system.dispatchMainThreadTasks();

    const Cesium3DTilesSelection::ViewState view_state(
        glm::dvec3(view.eye_ecef.x, view.eye_ecef.y, view.eye_ecef.z),
        glm::dvec3(view.direction_ecef.x, view.direction_ecef.y, view.direction_ecef.z),
        glm::dvec3(view.up_ecef.x, view.up_ecef.y, view.up_ecef.z),
        glm::dvec2(
            static_cast<double>(std::max<std::uint32_t>(1U, view.viewport_width)),
            static_cast<double>(std::max<std::uint32_t>(1U, view.viewport_height))),
        view.horizontal_fov_rad,
        view.vertical_fov_rad,
        CesiumGeospatial::Ellipsoid::WGS84);

    const std::vector<Cesium3DTilesSelection::ViewState> frustums{view_state};
    const Cesium3DTilesSelection::ViewUpdateResult& update_result =
        impl_->tileset->updateViewGroup(
            impl_->tileset->getDefaultViewGroup(),
            frustums,
            delta_time_sec);
    impl_->tileset->loadTiles();

    out_visible_tiles.clear();
    out_visible_tiles.reserve(update_result.tilesToRenderThisFrame.size());

    for (std::size_t i = 0; i < update_result.tilesToRenderThisFrame.size(); ++i) {
        const auto& tile_ptr = update_result.tilesToRenderThisFrame[i];
        if (!tile_ptr) {
            continue;
        }
        const Cesium3DTilesSelection::TileRenderContent* render_content =
            tile_ptr->getContent().getRenderContent();
        if (render_content == nullptr) {
            continue;
        }
        void* handle = render_content->getRenderResources();
        if (handle == nullptr) {
            continue;
        }

        VisibleTileEntry entry{};
        entry.main_render_handle = handle;
        std::memcpy(
            entry.tile_to_ecef_col_major,
            glm::value_ptr(tile_ptr->getTransform()),
            sizeof(double) * 16U);
        if (i < update_result.tileScreenSpaceErrorThisFrame.size()) {
            entry.screen_space_error = update_result.tileScreenSpaceErrorThisFrame[i];
        }
        out_visible_tiles.push_back(entry);
    }

    TilesetFrameStats stats{};
    stats.tiles_rendered = static_cast<std::uint32_t>(out_visible_tiles.size());
    stats.tiles_visited = update_result.tilesVisited;
    stats.tiles_culled = update_result.tilesCulled;
    stats.tiles_kicked = update_result.tilesKicked;
    stats.max_depth_visited = update_result.maxDepthVisited;
    stats.worker_load_queue_length = update_result.workerThreadTileLoadQueueLength;
    stats.main_load_queue_length = update_result.mainThreadTileLoadQueueLength;
    stats.tiles_loaded_in_cache = impl_->tileset->getNumberOfTilesLoaded();
    stats.total_data_bytes = impl_->tileset->getTotalDataBytes();
    stats.load_progress_pct = impl_->tileset->computeLoadProgress();
    stats.root_tile_available = (impl_->tileset->getRootTile() != nullptr);
    {
        std::lock_guard<std::mutex> lock(impl_->error_mutex);
        stats.load_error_count = impl_->load_error_count;
        stats.last_load_error = impl_->last_load_error;
    }
    return stats;
}

void CesiumTilesetBridge::set_maximum_screen_space_error(double max_sse) noexcept {
    impl_->tileset->getOptions().maximumScreenSpaceError = std::max(0.5, max_sse);
}

double CesiumTilesetBridge::maximum_screen_space_error() const noexcept {
    return impl_->tileset->getOptions().maximumScreenSpaceError;
}

AbiStatus decode_unit_glb_bytes_abi(
    const std::uint8_t* data,
    std::size_t size,
    CpuDecodedUnitGlb& out_unit,
    std::string& out_error) noexcept {
    return run_abi_boundary(out_error, [&]() {
        if (data == nullptr || size < 20U) {
            throw std::invalid_argument("decode_unit_glb_bytes requires a non-empty binary GLB buffer (>= 20 bytes)");
        }
        // Validate standard glTF 2.0 binary magic (`glTF` = 0x46546C67 LE, version 2) Fail-Fast.
        std::uint32_t magic = 0U;
        std::uint32_t version = 0U;
        std::memcpy(&magic, data, sizeof(std::uint32_t));
        std::memcpy(&version, data + 4U, sizeof(std::uint32_t));
        if (magic != 0x46546C67U || version != 2U) {
            throw std::runtime_error("decode_unit_glb_bytes rejected invalid GLB header magic or non-2.0 version");
        }

        ensure_gltf_converters_registered();

        CesiumGltfReader::GltfReader reader;
        CesiumGltfReader::GltfReaderOptions opts{};
        opts.decodeDataUrls = true;
        opts.decodeEmbeddedImages = true;
        opts.resolveExternalImages = false;
        opts.decodeDraco = true;
        opts.decodeMeshOptData = true;
        opts.dequantizeMeshData = true;
        opts.applyTextureTransform = true;

        const std::span<const std::byte> byte_span(reinterpret_cast<const std::byte*>(data), size);
        CesiumGltfReader::GltfReaderResult read_res = reader.readGltf(byte_span, opts);
        if (!read_res.errors.empty() || !read_res.model.has_value()) {
            std::string joined = "CesiumGltfReader failed to parse unit GLB:";
            for (const std::string& e : read_res.errors) {
                joined += " ";
                joined += e;
            }
            throw std::runtime_error(joined);
        }

        CesiumGltf::Model& model = *read_res.model;
        glm::dvec3 gltf_min{};
        glm::dvec3 gltf_max{};
        glm::dvec3 flu_min{};
        glm::dvec3 flu_max{};

        CpuDecodedUnitGlb decoded{};
        decoded.mesh_payload = decode_gltf_model_with_root_transform(
            model,
            make_gltf_to_flu_matrix(),
            &gltf_min,
            &gltf_max,
            &flu_min,
            &flu_max);
        if (decoded.mesh_payload.primitives.empty()) {
            throw std::runtime_error("Unit GLB contains zero renderable triangle primitives");
        }

        for (int axis = 0; axis < 3; ++axis) {
            decoded.gltf_aabb_min[axis] = static_cast<float>(gltf_min[axis]);
            decoded.gltf_aabb_max[axis] = static_cast<float>(gltf_max[axis]);
            decoded.flu_aabb_min[axis] = static_cast<float>(flu_min[axis]);
            decoded.flu_aabb_max[axis] = static_cast<float>(flu_max[axis]);
            decoded.flu_half_extents_m[axis] =
                static_cast<float>(0.5 * (flu_max[axis] - flu_min[axis]));
        }

        std::uint64_t tri_sum = 0U;
        for (const CpuDecodedPrimitive& prim : decoded.mesh_payload.primitives) {
            tri_sum += prim.indices.size() / 3U;
        }
        decoded.total_triangle_count = static_cast<std::uint32_t>(tri_sum);

        decoded.node_names.reserve(model.nodes.size());
        for (const CesiumGltf::Node& node : model.nodes) {
            if (!node.name.empty()) {
                decoded.node_names.push_back(node.name);
            }
        }
        decoded.reader_warnings = std::move(read_res.warnings);
        out_unit = std::move(decoded);
    });
}

} // namespace our::viewport
