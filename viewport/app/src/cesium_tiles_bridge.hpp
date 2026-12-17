#pragma once

// Symbol-isolated C++20 boundary for `Cesium Native v0.67.0` (`OGC 3D Tiles 1.1` streaming,
// WGS84 ellipsoid math, and worker-thread glTF mesh/image decoding).
//
// Architectural Invariant (`2.1a.2`):
// - Zero `Cesium*`, `glm`, `spdlog`, `absl`, `draco`, or `Filament` headers leak across this header.
// - Compiled into `our_cesium_tiles` (`SHARED`, `-fvisibility=hidden`) so Cesium Native's static
//   vcpkg dependencies (`abseil`, `zstd`, `draco`, `ktx`, `s2geometry`, `openssl`, `curl`) have
//   zero ODR or duplicate-symbol collisions with Google Filament's static libraries.
// - Zero C++ exceptions cross this boundary (`FIL-03`): construction goes through the `noexcept`
//   `create_abi` factory and is re-thrown by the inline `create` wrapper in the caller's TU.

#include "abi_status.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#if defined(_WIN32)
    #if defined(OUR_CESIUM_BRIDGE_EXPORTS)
        #define OUR_CESIUM_BRIDGE_API __declspec(dllexport)
    #else
        #define OUR_CESIUM_BRIDGE_API __declspec(dllimport)
    #endif
#else
    #define OUR_CESIUM_BRIDGE_API __attribute__((visibility("default")))
#endif

namespace our::viewport {

/// Geodetic coordinates on the WGS84 reference ellipsoid (`EPSG:4979`).
struct Wgs84Geodetic {
    double longitude_rad = 0.0;
    double latitude_rad = 0.0;
    double height_m = 0.0;
};

/// Earth-Centered, Earth-Fixed (`ECEF`, `EPSG:4978`) Cartesian coordinates in meters (`+Z` North Pole, `+X` 0 deg lon/lat).
struct EcefVec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

/// WGS84 semi-major equatorial radius (`6,378,137.0 m`) and semi-minor polar radius (`6,356,752.3142451793 m`).
inline constexpr double kWgs84SemiMajorMeters = 6378137.0;
inline constexpr double kWgs84SemiMinorMeters = 6356752.3142451793;

/// Canonical WGS84 geodetic <-> ECEF conversions backed by `CesiumGeospatial::Ellipsoid::WGS84`.
OUR_CESIUM_BRIDGE_API EcefVec3 wgs84_geodetic_to_ecef(const Wgs84Geodetic& geodetic) noexcept;
OUR_CESIUM_BRIDGE_API Wgs84Geodetic wgs84_ecef_to_geodetic(const EcefVec3& ecef) noexcept;
OUR_CESIUM_BRIDGE_API EcefVec3 wgs84_geodetic_surface_normal(const EcefVec3& ecef) noexcept;

/// Top-to-bottom 4-channel RGBA8 sRGB texture decoded on a background load thread.
struct CpuRgba8Image {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<std::uint8_t> pixels;
};

/// Single triangle-list glTF primitive decoded on a background worker thread, with vertex positions
/// rebased around the primitive's local f64 centroid for jitter-free float32 GPU rendering.
struct CpuDecodedPrimitive {
    std::vector<float> positions_xyz;
    std::vector<float> normals_xyz;
    std::vector<float> uvs_xy;
    std::vector<std::uint8_t> colors_rgba8;
    std::vector<std::uint32_t> indices;

    float local_aabb_min[3] = {0.0f, 0.0f, 0.0f};
    float local_aabb_max[3] = {0.0f, 0.0f, 0.0f};

    /// Column-major 4x4 matrix mapping rebased local vertices into the owning `Tile`'s coordinate frame
    /// (incorporating `CESIUM_RTC`, `gltfUpAxis`, glTF `nodeTransform`, and `translate(local_centroid)`).
    double primitive_to_tile_col_major[16] = {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    };

    float base_color_factor[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    float metallic_factor = 0.0f;
    float roughness_factor = 0.85f;
    bool double_sided = false;
    /// Index into `CpuDecodedTile::images`, or `-1` when untextured.
    std::int32_t base_color_image_index = -1;
    /// Optional owning glTF node name (populated for articulated combat units: `rotor_*`, `turret_yaw`, `gimbal_*`).
    std::string node_name;
};

/// All decoded images and triangle primitives belonging to a single `3D Tiles` glTF payload.
struct CpuDecodedTile {
    std::vector<CpuRgba8Image> images;
    std::vector<CpuDecodedPrimitive> primitives;
};

/// Decoded standalone `M5` unit `.glb` payload (`COMBAT_UNITS_AND_3D_ASSETS.md §4`), parsed via
/// vanilla `CesiumGltfReader` inside `our_cesium_tiles` and mapped into OpenUR `FLU` (`+X` Forward,
/// `+Y` Left, `+Z` Up) via the proper rotation $R_{\text{gltf}\to\text{FLU}}$ ($\det = +1$).
struct CpuDecodedUnitGlb {
    /// Primitives & textures whose `primitive_to_tile_col_major` maps rebased local vertices directly into FLU meters.
    CpuDecodedTile mesh_payload;

    /// Exact vertex union AABB in raw glTF scene coordinates (`+Y` Up, `+Z` Forward, `+X` Left).
    float gltf_aabb_min[3] = {0.0f, 0.0f, 0.0f};
    float gltf_aabb_max[3] = {0.0f, 0.0f, 0.0f};

    /// Exact vertex union AABB and half-extents in OpenUR FLU body meters (`[hx_F, hy_L, hz_U]`).
    float flu_aabb_min[3] = {0.0f, 0.0f, 0.0f};
    float flu_aabb_max[3] = {0.0f, 0.0f, 0.0f};
    float flu_half_extents_m[3] = {0.0f, 0.0f, 0.0f};

    std::uint32_t total_triangle_count = 0;
    std::vector<std::string> node_names;
    std::vector<std::string> reader_warnings;
};

/// Parse and decode a binary `.glb` unit asset buffer using `CesiumGltfReader` (`FIL-03` `noexcept` ABI boundary).
OUR_CESIUM_BRIDGE_API AbiStatus decode_unit_glb_bytes_abi(
    const std::uint8_t* data,
    std::size_t size,
    CpuDecodedUnitGlb& out_unit,
    std::string& out_error) noexcept;

/// Inline C++ wrapper throwing `std::invalid_argument` / `std::runtime_error` in the caller's TU (`FIL-03`).
inline CpuDecodedUnitGlb decode_unit_glb_bytes(const std::uint8_t* data, std::size_t size) {
    CpuDecodedUnitGlb out;
    std::string err;
    throw_if_abi_error(decode_unit_glb_bytes_abi(data, size, out, err), err);
    return out;
}

/// Dependency-inverted renderer resource lifecycle hooks driven by `Cesium3DTilesSelection::IPrepareRendererResources`.
struct TileRendererCallbacks {
    /// Invoked on a background worker thread (`prepareInLoadThread`). May pack renderer vertex layouts
    /// (e.g. tangent quaternions) without touching main-thread GPU objects.
    std::function<void*(CpuDecodedTile&&)> prepare_in_worker_thread;

    /// Invoked on the main render thread (`prepareInMainThread`). Must consume & delete `worker_payload`
    /// and return an opaque `main_render_handle` owning the GPU buffers/textures/entities.
    std::function<void*(void* worker_payload)> upload_in_main_thread;

    /// Invoked on the main render thread (`free`) when Cesium unloads a tile or destroys the `Tileset`.
    /// Exactly one of `worker_payload` (unloaded before main-thread upload) or `main_render_handle` is non-null.
    std::function<void(void* worker_payload, void* main_render_handle)> free_resources;
};

/// External `OGC 3D Tiles 1.1` source configuration (`file://`, `https://`, or Cesium ion asset).
struct TilesetSourceConfig {
    std::string url;
    std::int64_t ion_asset_id = 0;
    std::string ion_access_token;
    std::string ion_endpoint_url = "https://api.cesium.com/";

    double maximum_screen_space_error = 16.0;
    std::uint32_t maximum_simultaneous_tile_loads = 20;
    std::int64_t maximum_cached_bytes = 512LL * 1024 * 1024;
    bool forbid_holes = false;
    bool preload_ancestors = true;
    bool preload_siblings = true;
    std::uint32_t worker_thread_count = 4;
};

/// Double-precision ECEF view frustum state passed to `CesiumTilesetBridge::update_view_and_load` each frame.
struct GlobeViewFrustumEcef {
    EcefVec3 eye_ecef{};
    EcefVec3 direction_ecef{};
    EcefVec3 up_ecef{};
    std::uint32_t viewport_width = 1280;
    std::uint32_t viewport_height = 800;
    double horizontal_fov_rad = 1.0471975511965976;
    double vertical_fov_rad = 0.7853981633974483;
};

/// Selected tile returned for rendering in the current frame.
struct VisibleTileEntry {
    void* main_render_handle = nullptr;
    /// Column-major 4x4 `Tile::getTransform()` mapping tile coordinates into double-precision ECEF meters.
    double tile_to_ecef_col_major[16] = {};
    double screen_space_error = 0.0;
};

/// Per-frame `Cesium3DTilesSelection::Tileset` diagnostic telemetry.
struct TilesetFrameStats {
    std::uint32_t tiles_rendered = 0;
    std::uint32_t tiles_visited = 0;
    std::uint32_t tiles_culled = 0;
    std::uint32_t tiles_kicked = 0;
    std::uint32_t max_depth_visited = 0;
    std::int32_t worker_load_queue_length = 0;
    std::int32_t main_load_queue_length = 0;
    std::int32_t tiles_loaded_in_cache = 0;
    std::int64_t total_data_bytes = 0;
    float load_progress_pct = 0.0f;
    bool root_tile_available = false;
    std::uint32_t load_error_count = 0;
    std::string last_load_error;
};

/// RAII PIMPL facade over `Cesium3DTilesSelection::Tileset`, `CesiumAsync::AsyncSystem`, and `CesiumCurl::CurlAssetAccessor`.
class OUR_CESIUM_BRIDGE_API CesiumTilesetBridge {
public:
    /// Construct a tileset bridge; throws `std::invalid_argument` / `std::runtime_error` in the caller's TU.
    static std::unique_ptr<CesiumTilesetBridge> create(
        const TilesetSourceConfig& config,
        TileRendererCallbacks callbacks) {
        std::unique_ptr<CesiumTilesetBridge> out;
        std::string err;
        throw_if_abi_error(create_abi(config, std::move(callbacks), out, err), err);
        return out;
    }

    static AbiStatus create_abi(
        const TilesetSourceConfig& config,
        TileRendererCallbacks callbacks,
        std::unique_ptr<CesiumTilesetBridge>& out_bridge,
        std::string& out_error) noexcept;

    ~CesiumTilesetBridge();

    CesiumTilesetBridge(const CesiumTilesetBridge&) = delete;
    CesiumTilesetBridge& operator=(const CesiumTilesetBridge&) = delete;

    /// Dispatch main-thread async continuations, evaluate frustum/SSE tile selection, trigger async tile loads,
    /// and populate `out_visible_tiles` with ready GPU handles for the current frame.
    TilesetFrameStats update_view_and_load(
        const GlobeViewFrustumEcef& view,
        float delta_time_sec,
        std::vector<VisibleTileEntry>& out_visible_tiles);

    void set_maximum_screen_space_error(double max_sse) noexcept;
    [[nodiscard]] double maximum_screen_space_error() const noexcept;

private:
    struct Impl;
    explicit CesiumTilesetBridge(std::unique_ptr<Impl> impl) noexcept;

    std::unique_ptr<Impl> impl_;
};

} // namespace our::viewport
