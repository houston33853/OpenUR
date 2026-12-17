#define OUR_WGS84_GEN_EXPORTS 1

#include "wgs84_tileset_generator.hpp"

#include <CesiumGeospatial/Cartographic.h>
#include <CesiumGeospatial/Ellipsoid.h>
#include <CesiumGltf/Accessor.h>
#include <CesiumGltf/Buffer.h>
#include <CesiumGltf/BufferView.h>
#include <CesiumGltf/Image.h>
#include <CesiumGltf/Material.h>
#include <CesiumGltf/MaterialPBRMetallicRoughness.h>
#include <CesiumGltf/Mesh.h>
#include <CesiumGltf/MeshPrimitive.h>
#include <CesiumGltf/Model.h>
#include <CesiumGltf/Node.h>
#include <CesiumGltf/Sampler.h>
#include <CesiumGltf/Scene.h>
#include <CesiumGltf/Texture.h>
#include <CesiumGltf/TextureInfo.h>
#include <CesiumGltfWriter/GltfWriter.h>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include <glm/geometric.hpp>
#include <glm/vec3.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace our::viewport::tools {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;

double hash_3d(int ix, int iy, int iz) noexcept {
    std::uint32_t h =
        static_cast<std::uint32_t>(ix) * 374761393U +
        static_cast<std::uint32_t>(iy) * 668265263U +
        static_cast<std::uint32_t>(iz) * 2147483647U;
    h = (h ^ (h >> 13U)) * 1274126177U;
    h ^= (h >> 16U);
    return static_cast<double>(h & 0x00FFFFFFU) / static_cast<double>(0x00FFFFFFU);
}

double smooth_noise_3d(double x, double y, double z) noexcept {
    const int ix = static_cast<int>(std::floor(x));
    const int iy = static_cast<int>(std::floor(y));
    const int iz = static_cast<int>(std::floor(z));
    const double fx = x - static_cast<double>(ix);
    const double fy = y - static_cast<double>(iy);
    const double fz = z - static_cast<double>(iz);
    const double ux = fx * fx * (3.0 - 2.0 * fx);
    const double uy = fy * fy * (3.0 - 2.0 * fy);
    const double uz = fz * fz * (3.0 - 2.0 * fz);

    auto c = [&](int dx, int dy, int dz) { return hash_3d(ix + dx, iy + dy, iz + dz); };
    const double c00 = c(0, 0, 0) * (1.0 - ux) + c(1, 0, 0) * ux;
    const double c10 = c(0, 1, 0) * (1.0 - ux) + c(1, 1, 0) * ux;
    const double c01 = c(0, 0, 1) * (1.0 - ux) + c(1, 0, 1) * ux;
    const double c11 = c(0, 1, 1) * (1.0 - ux) + c(1, 1, 1) * ux;
    const double c0 = c00 * (1.0 - uy) + c10 * uy;
    const double c1 = c01 * (1.0 - uy) + c11 * uy;
    return c0 * (1.0 - uz) + c1 * uz;
}

double fbm_sphere(const glm::dvec3& unit_dir, double base_freq, int octaves) noexcept {
    double sum = 0.0;
    double amp = 0.5;
    double freq = base_freq;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * (2.0 * smooth_noise_3d(unit_dir.x * freq, unit_dir.y * freq, unit_dir.z * freq) - 1.0);
        freq *= 2.07;
        amp *= 0.5;
    }
    return sum;
}

double gaussian_lobe(double lon_deg, double lat_deg, double c_lon, double c_lat, double s_lon, double s_lat) noexcept {
    double dlon = lon_deg - c_lon;
    if (dlon > 180.0) {
        dlon -= 360.0;
    } else if (dlon < -180.0) {
        dlon += 360.0;
    }
    const double dlat = lat_deg - c_lat;
    const double q = (dlon * dlon) / (s_lon * s_lon) + (dlat * dlat) / (s_lat * s_lat);
    return (q > 12.0) ? 0.0 : std::exp(-0.5 * q);
}

/// Deterministic hypsometric elevation field (meters above/below mean sea level) matching major terrestrial continents.
double sample_planetary_elevation_m(double lon_rad, double lat_rad) noexcept {
    const double lon_deg = lon_rad / kDegToRad;
    const double lat_deg = lat_rad / kDegToRad;

    const double clat = std::cos(lat_rad);
    const glm::dvec3 dir(clat * std::cos(lon_rad), clat * std::sin(lon_rad), std::sin(lat_rad));

    double macro = -0.46;
    // Eurasia & Tibetan plateau
    macro += 0.92 * gaussian_lobe(lon_deg, lat_deg, 82.0, 50.0, 46.0, 18.0);
    macro += 0.85 * gaussian_lobe(lon_deg, lat_deg, 24.0, 51.0, 22.0, 12.0);
    macro += 1.08 * gaussian_lobe(lon_deg, lat_deg, 92.0, 33.0, 19.0, 10.0);
    macro += 0.65 * gaussian_lobe(lon_deg, lat_deg, 106.0, 24.0, 14.0, 11.0);
    // Africa & Arabia
    macro += 0.95 * gaussian_lobe(lon_deg, lat_deg, 20.0, 6.0, 17.0, 21.0);
    macro += 0.72 * gaussian_lobe(lon_deg, lat_deg, 46.0, 23.0, 10.0, 9.0);
    // North & South America + Cordillera
    macro += 0.94 * gaussian_lobe(lon_deg, lat_deg, -100.0, 46.0, 24.0, 16.0);
    macro += 0.78 * gaussian_lobe(lon_deg, lat_deg, -112.0, 38.0, 9.0, 14.0);
    macro += 0.92 * gaussian_lobe(lon_deg, lat_deg, -60.0, -16.0, 14.0, 22.0);
    macro += 0.82 * gaussian_lobe(lon_deg, lat_deg, -70.0, -24.0, 4.5, 20.0);
    // Australia & Maritime Southeast Asia
    macro += 0.86 * gaussian_lobe(lon_deg, lat_deg, 134.0, -25.0, 15.0, 10.0);
    macro += 0.44 * gaussian_lobe(lon_deg, lat_deg, 115.0, -2.0, 14.0, 7.0);
    // Greenland & Antarctica
    macro += 0.88 * gaussian_lobe(lon_deg, lat_deg, -42.0, 73.0, 14.0, 7.5);
    if (lat_deg < -66.0) {
        macro += 1.05 * std::clamp((-66.0 - lat_deg) / 14.0, 0.0, 1.2);
    }

    const double ridge = 1.0 - std::abs(fbm_sphere(dir, 9.5, 4));
    const double detail =
        0.34 * fbm_sphere(dir, 3.8, 5) +
        0.22 * (ridge * ridge - 0.35) +
        0.14 * fbm_sphere(dir, 19.0, 3);
    const double h = macro + detail;
    if (h < 0.0) {
        return std::clamp(h * 4800.0, -5500.0, -5.0);
    }
    // Non-linear mountain ridge amplification on land
    return std::pow(h, 1.45) * (2750.0 + 950.0 * ridge * ridge);
}

std::array<std::uint8_t, 4> sample_planetary_albedo_srgb(double lon_rad, double lat_rad, int lod_level) noexcept {
    const double elev_m = sample_planetary_elevation_m(lon_rad, lat_rad);
    const double lat_deg = lat_rad / kDegToRad;
    const double lon_deg = lon_rad / kDegToRad;
    const double abs_lat = std::abs(lat_deg);

    const double clat = std::cos(lat_rad);
    const glm::dvec3 dir(clat * std::cos(lon_rad), clat * std::sin(lon_rad), std::sin(lat_rad));
    const double micro = fbm_sphere(dir, (lod_level >= 2) ? 48.0 : 24.0, 3);

    double r = 0.0;
    double g = 0.0;
    double b = 0.0;

    if (abs_lat > 77.0 + 3.5 * micro && elev_m > -600.0) {
        // Polar ice sheet / sea ice
        r = 228.0;
        g = 236.0;
        b = 246.0;
    } else if (elev_m < 0.0) {
        // Bathymetric ocean gradient (abyssal navy -> coastal turquoise)
        const double t = std::clamp((elev_m + 4800.0) / 4800.0, 0.0, 1.0);
        const double shelf = std::pow(t, 2.4);
        r = 10.0 + 26.0 * shelf;
        g = 34.0 + 82.0 * shelf;
        b = 82.0 + 84.0 * shelf;
    } else {
        // Terrestrial biome + hypsometric relief
        const double aridity = std::clamp(
            std::exp(-std::pow((abs_lat - 24.0) / 10.5, 2.0)) * (0.65 + 0.55 * micro),
            0.0,
            1.0);

        if (elev_m < 900.0) {
            const double t = elev_m / 900.0;
            const double veg_r = 38.0 + 38.0 * t;
            const double veg_g = 104.0 + 26.0 * (1.0 - t);
            const double veg_b = 44.0 + 14.0 * t;

            const double desert_r = 186.0 + 18.0 * micro;
            const double desert_g = 154.0 + 14.0 * micro;
            const double desert_b = 102.0 + 10.0 * micro;

            r = veg_r * (1.0 - aridity) + desert_r * aridity;
            g = veg_g * (1.0 - aridity) + desert_g * aridity;
            b = veg_b * (1.0 - aridity) + desert_b * aridity;
        } else if (elev_m < 2800.0) {
            const double t = (elev_m - 900.0) / 1900.0;
            r = 96.0 + 58.0 * t;
            g = 106.0 + 34.0 * t;
            b = 68.0 + 56.0 * t;
        } else {
            // High alpine snowline
            const double t = std::clamp((elev_m - 2800.0) / 1400.0, 0.0, 1.0);
            r = 154.0 + 84.0 * t;
            g = 140.0 + 98.0 * t;
            b = 124.0 + 120.0 * t;
        }
    }

    // Subtle 15-degree geodetic graticule lines for unmistakable orientation & LOD visual clarity
    const double grid_step = 15.0;
    const double d_lon_grid = std::abs(lon_deg - std::round(lon_deg / grid_step) * grid_step);
    const double d_lat_grid = std::abs(lat_deg - std::round(lat_deg / grid_step) * grid_step);
    const double line_width_deg = (lod_level == 0) ? 0.42 : ((lod_level == 1) ? 0.24 : 0.14);
    if (d_lon_grid < line_width_deg || d_lat_grid < line_width_deg) {
        const bool major_axis = (std::abs(lat_deg) < line_width_deg * 1.4) || (std::abs(lon_deg) < line_width_deg * 1.4);
        const double blend = major_axis ? 0.22 : 0.10;
        r = r * (1.0 - blend) + 210.0 * blend;
        g = g * (1.0 - blend) + 225.0 * blend;
        b = b * (1.0 - blend) + 245.0 * blend;
    }

    return {
        static_cast<std::uint8_t>(std::clamp(std::lround(r), 0L, 255L)),
        static_cast<std::uint8_t>(std::clamp(std::lround(g), 0L, 255L)),
        static_cast<std::uint8_t>(std::clamp(std::lround(b), 0L, 255L)),
        255U,
    };
}

/// Convert ECEF Z-up (`+X` Prime Meridian, `+Y` 90E, `+Z` North Pole) to glTF 2.0 Y-up (`Z_UP_TO_Y_UP`).
glm::dvec3 ecef_to_gltf_yup(const glm::dvec3& ecef) noexcept {
    return glm::dvec3(ecef.x, ecef.z, -ecef.y);
}

void pad_buffer_to_4_bytes(std::vector<std::byte>& buf) {
    while ((buf.size() % 4U) != 0U) {
        buf.push_back(std::byte{0});
    }
}

struct TileRegionSpec {
    std::string filename;
    double west_rad = 0.0;
    double south_rad = 0.0;
    double east_rad = 0.0;
    double north_rad = 0.0;
    double geometric_error = 0.0;
    int lod_level = 0;
    int grid_segments = 24;
    int tex_resolution = 128;
    std::vector<TileRegionSpec> children;
};

void write_region_tile_glb(const TileRegionSpec& spec, const std::filesystem::path& glb_path) {
    const auto& wgs84 = CesiumGeospatial::Ellipsoid::WGS84;
    const int segs = spec.grid_segments;
    const int cols = segs + 1;
    const int rows = segs + 1;

    // 1. Sample 1:1 true WGS84 `0 m` ellipsoid surface ECEF positions (`grid_ecef`, strictly aligned with
    //    `our-sim-kernel` geodetic ground/air altitudes so tactical units at `alt_m >= 0` are never buried)
    //    plus analytical relief-displaced positions (`relief_ecef`) used exclusively for PBR bump normals.
    std::vector<glm::dvec3> grid_ecef(static_cast<std::size_t>(cols * rows));
    std::vector<glm::dvec3> relief_ecef(static_cast<std::size_t>(cols * rows));
    std::vector<glm::vec2> grid_uv(static_cast<std::size_t>(cols * rows));

    glm::dvec3 center_ecef(0.0);
    for (int r = 0; r < rows; ++r) {
        const double v = static_cast<double>(r) / static_cast<double>(segs);
        // `v = 0` is North (`top` row 0 of PNG), `v = 1` is South (`bottom` row H-1 of PNG).
        const double lat = spec.north_rad * (1.0 - v) + spec.south_rad * v;
        for (int c = 0; c < cols; ++c) {
            const double u = static_cast<double>(c) / static_cast<double>(segs);
            const double lon = spec.west_rad * (1.0 - u) + spec.east_rad * u;
            const double elev_m = sample_planetary_elevation_m(lon, lat);
            const double disp_m = (elev_m > 0.0) ? (elev_m * 5.0) : 0.0;
            const glm::dvec3 pos_ecef =
                wgs84.cartographicToCartesian(CesiumGeospatial::Cartographic(lon, lat, 0.0));
            const glm::dvec3 bump_ecef =
                wgs84.cartographicToCartesian(CesiumGeospatial::Cartographic(lon, lat, disp_m));
            const auto idx = static_cast<std::size_t>(r * cols + c);
            grid_ecef[idx] = pos_ecef;
            relief_ecef[idx] = bump_ecef;
            grid_uv[idx] = glm::vec2(static_cast<float>(u), static_cast<float>(v));
            center_ecef += pos_ecef;
        }
    }
    center_ecef /= static_cast<double>(grid_ecef.size());

    // 2. Compute smooth finite-difference relief bump normals in ECEF so terrain ridges catch realistic sunlight.
    std::vector<glm::dvec3> grid_norm_ecef(grid_ecef.size());
    for (int r = 0; r < rows; ++r) {
        const int r_prev = std::max(0, r - 1);
        const int r_next = std::min(rows - 1, r + 1);
        for (int c = 0; c < cols; ++c) {
            const int c_prev = std::max(0, c - 1);
            const int c_next = std::min(cols - 1, c + 1);
            const glm::dvec3 d_east =
                relief_ecef[static_cast<std::size_t>(r * cols + c_next)] -
                relief_ecef[static_cast<std::size_t>(r * cols + c_prev)];
            const glm::dvec3 d_south =
                relief_ecef[static_cast<std::size_t>(r_next * cols + c)] -
                relief_ecef[static_cast<std::size_t>(r_prev * cols + c)];
            // `South x East = +Outward`
            glm::dvec3 n = glm::cross(d_south, d_east);
            const double len = glm::length(n);
            if (len > 1e-6) {
                n /= len;
            } else {
                n = wgs84.geodeticSurfaceNormal(grid_ecef[static_cast<std::size_t>(r * cols + c)]);
            }
            grid_norm_ecef[static_cast<std::size_t>(r * cols + c)] = n;
        }
    }

    // 3. Assemble main surface vertices + 4 CCW perimeter skirts to eliminate inter-LOD cracks.
    std::vector<glm::dvec3> all_pos_ecef = grid_ecef;
    std::vector<glm::dvec3> all_norm_ecef = grid_norm_ecef;
    std::vector<glm::vec2> all_uv = grid_uv;
    std::vector<std::uint16_t> indices;
    indices.reserve(static_cast<std::size_t>(segs * segs * 6 + segs * 4 * 6));

    for (int r = 0; r < segs; ++r) {
        for (int c = 0; c < segs; ++c) {
            const auto i00 = static_cast<std::uint16_t>(r * cols + c);
            const auto i10 = static_cast<std::uint16_t>(r * cols + (c + 1));
            const auto i01 = static_cast<std::uint16_t>((r + 1) * cols + c);
            const auto i11 = static_cast<std::uint16_t>((r + 1) * cols + (c + 1));
            // CCW outward winding (`South x East = +Up`)
            indices.push_back(i00);
            indices.push_back(i01);
            indices.push_back(i10);

            indices.push_back(i10);
            indices.push_back(i01);
            indices.push_back(i11);
        }
    }

    const double span_rad = std::max(spec.east_rad - spec.west_rad, spec.north_rad - spec.south_rad);
    const double skirt_depth_m = std::max(1500.0, span_rad * 55000.0);

    auto append_skirt_chain = [&](const std::vector<int>& ccw_border_indices) {
        const auto base_drop = static_cast<std::uint16_t>(all_pos_ecef.size());
        for (int src_idx : ccw_border_indices) {
            const auto idx = static_cast<std::size_t>(src_idx);
            const glm::dvec3 up = wgs84.geodeticSurfaceNormal(grid_ecef[idx]);
            all_pos_ecef.push_back(grid_ecef[idx] - up * skirt_depth_m);
            all_norm_ecef.push_back(grid_norm_ecef[idx]);
            all_uv.push_back(grid_uv[idx]);
        }
        for (std::size_t i = 0; i + 1 < ccw_border_indices.size(); ++i) {
            const auto a = static_cast<std::uint16_t>(ccw_border_indices[i]);
            const auto b = static_cast<std::uint16_t>(ccw_border_indices[i + 1]);
            const auto a_drop = static_cast<std::uint16_t>(base_drop + i);
            const auto b_drop = static_cast<std::uint16_t>(base_drop + i + 1U);
            indices.push_back(a);
            indices.push_back(a_drop);
            indices.push_back(b);

            indices.push_back(b);
            indices.push_back(a_drop);
            indices.push_back(b_drop);
        }
    };

    // West edge (North -> South), South edge (West -> East), East edge (South -> North), North edge (East -> West)
    std::vector<int> west_chain(static_cast<std::size_t>(rows));
    std::vector<int> south_chain(static_cast<std::size_t>(cols));
    std::vector<int> east_chain(static_cast<std::size_t>(rows));
    std::vector<int> north_chain(static_cast<std::size_t>(cols));
    for (int r = 0; r < rows; ++r) {
        west_chain[static_cast<std::size_t>(r)] = r * cols;
        east_chain[static_cast<std::size_t>(r)] = (rows - 1 - r) * cols + (cols - 1);
    }
    for (int c = 0; c < cols; ++c) {
        south_chain[static_cast<std::size_t>(c)] = (rows - 1) * cols + c;
        north_chain[static_cast<std::size_t>(c)] = (cols - 1 - c);
    }
    append_skirt_chain(west_chain);
    append_skirt_chain(south_chain);
    append_skirt_chain(east_chain);
    append_skirt_chain(north_chain);

    // 4. Convert vertices & normals into local glTF Y-up coordinates centered at `center_gltf`.
    const glm::dvec3 center_gltf = ecef_to_gltf_yup(center_ecef);
    const std::size_t vcount = all_pos_ecef.size();

    std::vector<float> pos_f32(vcount * 3U);
    std::vector<float> norm_f32(vcount * 3U);
    std::vector<float> uv_f32(vcount * 2U);

    float pos_min[3] = {
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max()};
    float pos_max[3] = {
        std::numeric_limits<float>::lowest(),
        std::numeric_limits<float>::lowest(),
        std::numeric_limits<float>::lowest()};

    for (std::size_t i = 0; i < vcount; ++i) {
        const glm::dvec3 rel_gltf = ecef_to_gltf_yup(all_pos_ecef[i] - center_ecef);
        const glm::dvec3 n_gltf = glm::normalize(ecef_to_gltf_yup(all_norm_ecef[i]));
        const auto px = static_cast<float>(rel_gltf.x);
        const auto py = static_cast<float>(rel_gltf.y);
        const auto pz = static_cast<float>(rel_gltf.z);
        pos_f32[i * 3U + 0U] = px;
        pos_f32[i * 3U + 1U] = py;
        pos_f32[i * 3U + 2U] = pz;
        pos_min[0] = std::min(pos_min[0], px);
        pos_min[1] = std::min(pos_min[1], py);
        pos_min[2] = std::min(pos_min[2], pz);
        pos_max[0] = std::max(pos_max[0], px);
        pos_max[1] = std::max(pos_max[1], py);
        pos_max[2] = std::max(pos_max[2], pz);

        norm_f32[i * 3U + 0U] = static_cast<float>(n_gltf.x);
        norm_f32[i * 3U + 1U] = static_cast<float>(n_gltf.y);
        norm_f32[i * 3U + 2U] = static_cast<float>(n_gltf.z);

        uv_f32[i * 2U + 0U] = all_uv[i].x;
        uv_f32[i * 2U + 1U] = all_uv[i].y;
    }

    // 5. Rasterize RGBA8 sRGB planetary albedo texture and encode to PNG in memory.
    const int tex_w = spec.tex_resolution;
    const int tex_h = spec.tex_resolution;
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(tex_w * tex_h * 4));
    for (int y = 0; y < tex_h; ++y) {
        const double v = (static_cast<double>(y) + 0.5) / static_cast<double>(tex_h);
        const double lat = spec.north_rad * (1.0 - v) + spec.south_rad * v;
        for (int x = 0; x < tex_w; ++x) {
            const double u = (static_cast<double>(x) + 0.5) / static_cast<double>(tex_w);
            const double lon = spec.west_rad * (1.0 - u) + spec.east_rad * u;
            const auto px = sample_planetary_albedo_srgb(lon, lat, spec.lod_level);
            const auto base = static_cast<std::size_t>((y * tex_w + x) * 4);
            rgba[base + 0U] = px[0];
            rgba[base + 1U] = px[1];
            rgba[base + 2U] = px[2];
            rgba[base + 3U] = px[3];
        }
    }

    std::vector<std::byte> png_bytes;
    png_bytes.reserve(static_cast<std::size_t>(tex_w * tex_h));
    stbi_write_png_to_func(
        [](void* context, void* data, int size) {
            if (size <= 0) {
                return;
            }
            auto* out = static_cast<std::vector<std::byte>*>(context);
            const auto* bytes = static_cast<const std::byte*>(data);
            out->insert(out->end(), bytes, bytes + size);
        },
        &png_bytes,
        tex_w,
        tex_h,
        4,
        rgba.data(),
        tex_w * 4);
    if (png_bytes.empty()) {
        throw std::runtime_error("stbi_write_png_to_func produced empty PNG payload");
    }

    // 6. Pack single binary GLB chunk + `CesiumGltf::Model` and write standard `.glb`.
    std::vector<std::byte> bin_chunk;
    auto append_raw = [&](const void* ptr, std::size_t byte_len) -> CesiumGltf::BufferView {
        pad_buffer_to_4_bytes(bin_chunk);
        const auto offset = static_cast<int64_t>(bin_chunk.size());
        const auto* src = static_cast<const std::byte*>(ptr);
        bin_chunk.insert(bin_chunk.end(), src, src + byte_len);

        CesiumGltf::BufferView bv{};
        bv.buffer = 0;
        bv.byteOffset = offset;
        bv.byteLength = static_cast<int64_t>(byte_len);
        return bv;
    };

    CesiumGltf::Model model{};
    model.asset.version = "2.0";
    model.asset.generator = "OUR-WGS84-3DTiles1.1-Generator";

    CesiumGltf::BufferView bv_pos = append_raw(pos_f32.data(), pos_f32.size() * sizeof(float));
    bv_pos.target = CesiumGltf::BufferView::Target::ARRAY_BUFFER;
    CesiumGltf::BufferView bv_norm = append_raw(norm_f32.data(), norm_f32.size() * sizeof(float));
    bv_norm.target = CesiumGltf::BufferView::Target::ARRAY_BUFFER;
    CesiumGltf::BufferView bv_uv = append_raw(uv_f32.data(), uv_f32.size() * sizeof(float));
    bv_uv.target = CesiumGltf::BufferView::Target::ARRAY_BUFFER;
    CesiumGltf::BufferView bv_idx = append_raw(indices.data(), indices.size() * sizeof(std::uint16_t));
    bv_idx.target = CesiumGltf::BufferView::Target::ELEMENT_ARRAY_BUFFER;
    CesiumGltf::BufferView bv_png = append_raw(png_bytes.data(), png_bytes.size());
    pad_buffer_to_4_bytes(bin_chunk);

    CesiumGltf::Buffer glb_buffer{};
    glb_buffer.byteLength = static_cast<int64_t>(bin_chunk.size());
    model.buffers.push_back(std::move(glb_buffer));

    model.bufferViews.push_back(std::move(bv_pos));  // 0
    model.bufferViews.push_back(std::move(bv_norm)); // 1
    model.bufferViews.push_back(std::move(bv_uv));   // 2
    model.bufferViews.push_back(std::move(bv_idx));  // 3
    model.bufferViews.push_back(std::move(bv_png));  // 4

    CesiumGltf::Accessor acc_pos{};
    acc_pos.bufferView = 0;
    acc_pos.componentType = CesiumGltf::Accessor::ComponentType::FLOAT;
    acc_pos.count = static_cast<int64_t>(vcount);
    acc_pos.type = CesiumGltf::Accessor::Type::VEC3;
    acc_pos.min = {pos_min[0], pos_min[1], pos_min[2]};
    acc_pos.max = {pos_max[0], pos_max[1], pos_max[2]};
    model.accessors.push_back(std::move(acc_pos)); // 0

    CesiumGltf::Accessor acc_norm{};
    acc_norm.bufferView = 1;
    acc_norm.componentType = CesiumGltf::Accessor::ComponentType::FLOAT;
    acc_norm.count = static_cast<int64_t>(vcount);
    acc_norm.type = CesiumGltf::Accessor::Type::VEC3;
    model.accessors.push_back(std::move(acc_norm)); // 1

    CesiumGltf::Accessor acc_uv{};
    acc_uv.bufferView = 2;
    acc_uv.componentType = CesiumGltf::Accessor::ComponentType::FLOAT;
    acc_uv.count = static_cast<int64_t>(vcount);
    acc_uv.type = CesiumGltf::Accessor::Type::VEC2;
    model.accessors.push_back(std::move(acc_uv)); // 2

    CesiumGltf::Accessor acc_idx{};
    acc_idx.bufferView = 3;
    acc_idx.componentType = CesiumGltf::Accessor::ComponentType::UNSIGNED_SHORT;
    acc_idx.count = static_cast<int64_t>(indices.size());
    acc_idx.type = CesiumGltf::Accessor::Type::SCALAR;
    model.accessors.push_back(std::move(acc_idx)); // 3

    CesiumGltf::Image img{};
    img.bufferView = 4;
    img.mimeType = CesiumGltf::Image::MimeType::image_png;
    model.images.push_back(std::move(img));

    CesiumGltf::Sampler sampler{};
    sampler.magFilter = CesiumGltf::Sampler::MagFilter::LINEAR;
    sampler.minFilter = CesiumGltf::Sampler::MinFilter::LINEAR;
    sampler.wrapS = CesiumGltf::Sampler::WrapS::CLAMP_TO_EDGE;
    sampler.wrapT = CesiumGltf::Sampler::WrapT::CLAMP_TO_EDGE;
    model.samplers.push_back(std::move(sampler));

    CesiumGltf::Texture tex{};
    tex.sampler = 0;
    tex.source = 0;
    model.textures.push_back(std::move(tex));

    CesiumGltf::MaterialPBRMetallicRoughness pbr{};
    pbr.baseColorFactor = {1.0, 1.0, 1.0, 1.0};
    pbr.metallicFactor = 0.02;
    pbr.roughnessFactor = 0.58;
    CesiumGltf::TextureInfo base_tex_info{};
    base_tex_info.index = 0;
    pbr.baseColorTexture = base_tex_info;

    CesiumGltf::Material mat{};
    mat.pbrMetallicRoughness = std::move(pbr);
    mat.doubleSided = false;
    model.materials.push_back(std::move(mat));

    CesiumGltf::MeshPrimitive prim{};
    prim.attributes["POSITION"] = 0;
    prim.attributes["NORMAL"] = 1;
    prim.attributes["TEXCOORD_0"] = 2;
    prim.indices = 3;
    prim.material = 0;
    prim.mode = CesiumGltf::MeshPrimitive::Mode::TRIANGLES;

    CesiumGltf::Mesh mesh{};
    mesh.primitives.push_back(std::move(prim));
    model.meshes.push_back(std::move(mesh));

    CesiumGltf::Node node{};
    node.mesh = 0;
    node.translation = {center_gltf.x, center_gltf.y, center_gltf.z};
    model.nodes.push_back(std::move(node));

    CesiumGltf::Scene scene{};
    scene.nodes = {0};
    model.scenes.push_back(std::move(scene));
    model.scene = 0;

    CesiumGltfWriter::GltfWriter writer{};
    CesiumGltfWriter::GltfWriterResult written = writer.writeGlb(
        model,
        std::span<const std::byte>(bin_chunk.data(), bin_chunk.size()));
    if (!written.errors.empty() || written.gltfBytes.empty()) {
        std::string msg = "GltfWriter::writeGlb failed:";
        for (const auto& e : written.errors) {
            msg += " " + e;
        }
        throw std::runtime_error(msg);
    }

    std::ofstream ofs(glb_path, std::ios::binary | std::ios::trunc);
    if (!ofs) {
        throw std::runtime_error("Failed to open output GLB path: " + glb_path.string());
    }
    ofs.write(
        reinterpret_cast<const char*>(written.gltfBytes.data()),
        static_cast<std::streamsize>(written.gltfBytes.size()));
}

void write_tile_json_recursive(
    std::ostringstream& json,
    const TileRegionSpec& spec,
    const std::filesystem::path& out_dir,
    std::uint32_t& glb_counter,
    int indent_spaces) {
    write_region_tile_glb(spec, out_dir / spec.filename);
    ++glb_counter;

    const std::string ind(static_cast<std::size_t>(indent_spaces), ' ');
    json << ind << "{\n";
    json << ind << "  \"boundingVolume\": { \"region\": ["
         << std::setprecision(12)
         << spec.west_rad << ", " << spec.south_rad << ", "
         << spec.east_rad << ", " << spec.north_rad << ", -30000.0, 35000.0] },\n";
    json << ind << "  \"geometricError\": " << spec.geometric_error << ",\n";
    json << ind << "  \"refine\": \"REPLACE\",\n";
    json << ind << "  \"content\": { \"uri\": \"" << spec.filename << "\" }";
    if (!spec.children.empty()) {
        json << ",\n" << ind << "  \"children\": [\n";
        for (std::size_t i = 0; i < spec.children.size(); ++i) {
            write_tile_json_recursive(json, spec.children[i], out_dir, glb_counter, indent_spaces + 4);
            if (i + 1 < spec.children.size()) {
                json << ",";
            }
            json << "\n";
        }
        json << ind << "  ]\n";
    } else {
        json << "\n";
    }
    json << ind << "}";
}

} // namespace

GeneratedTilesetManifest generate_wgs84_globe_tileset(const std::filesystem::path& output_dir) {
    std::filesystem::create_directories(output_dir);
    const std::filesystem::path abs_dir = std::filesystem::weakly_canonical(output_dir);

    std::vector<TileRegionSpec> lod0_octants;
    lod0_octants.reserve(8);

    // 8 LOD0 octants (90 deg lon x 90 deg lat), each subdividing into 4 LOD1 quadrants (45 deg x 45 deg),
    // with LOD2 high-detail regional tiles (22.5 deg x 22.5 deg) over Europe/Mediterranean & East Asia/Western Pacific.
    for (int lat_band = 0; lat_band < 2; ++lat_band) {
        const double s0 = -kPi * 0.5 + static_cast<double>(lat_band) * (kPi * 0.5);
        const double n0 = s0 + (kPi * 0.5);
        for (int lon_band = 0; lon_band < 4; ++lon_band) {
            const double w0 = -kPi + static_cast<double>(lon_band) * (kPi * 0.5);
            const double e0 = w0 + (kPi * 0.5);

            TileRegionSpec oct{};
            oct.filename = "lod0_r" + std::to_string(lat_band) + "_c" + std::to_string(lon_band) + ".glb";
            oct.west_rad = w0;
            oct.south_rad = s0;
            oct.east_rad = e0;
            oct.north_rad = n0;
            oct.geometric_error = 340000.0;
            oct.lod_level = 0;
            oct.grid_segments = 24;
            oct.tex_resolution = 128;

            const double mid_lon0 = 0.5 * (w0 + e0);
            const double mid_lat0 = 0.5 * (s0 + n0);

            for (int qy = 0; qy < 2; ++qy) {
                for (int qx = 0; qx < 2; ++qx) {
                    const double w1 = (qx == 0) ? w0 : mid_lon0;
                    const double e1 = (qx == 0) ? mid_lon0 : e0;
                    const double s1 = (qy == 0) ? s0 : mid_lat0;
                    const double n1 = (qy == 0) ? mid_lat0 : n0;

                    const bool refine_to_lod2 =
                        (lat_band == 1) &&
                        ((lon_band == 2 && qx == 0 && qy == 0) ||  // [0..45E, 0..45N] Europe / Med / North Africa
                         (lon_band == 3 && qx == 0 && qy == 0));   // [90..135E, 0..45N] East Asia / Western Pacific

                    TileRegionSpec quad{};
                    quad.filename =
                        "lod1_r" + std::to_string(lat_band * 2 + qy) +
                        "_c" + std::to_string(lon_band * 2 + qx) + ".glb";
                    quad.west_rad = w1;
                    quad.south_rad = s1;
                    quad.east_rad = e1;
                    quad.north_rad = n1;
                    quad.geometric_error = refine_to_lod2 ? 95000.0 : 0.0;
                    quad.lod_level = 1;
                    quad.grid_segments = 24;
                    quad.tex_resolution = 128;

                    if (refine_to_lod2) {
                        const double mid_lon1 = 0.5 * (w1 + e1);
                        const double mid_lat1 = 0.5 * (s1 + n1);
                        for (int sy = 0; sy < 2; ++sy) {
                            for (int sx = 0; sx < 2; ++sx) {
                                TileRegionSpec leaf{};
                                leaf.filename =
                                    "lod2_b" + std::to_string(lon_band) +
                                    "_" + std::to_string(sy) + "_" + std::to_string(sx) + ".glb";
                                leaf.west_rad = (sx == 0) ? w1 : mid_lon1;
                                leaf.east_rad = (sx == 0) ? mid_lon1 : e1;
                                leaf.south_rad = (sy == 0) ? s1 : mid_lat1;
                                leaf.north_rad = (sy == 0) ? mid_lat1 : n1;
                                leaf.geometric_error = 0.0;
                                leaf.lod_level = 2;
                                leaf.grid_segments = 32;
                                leaf.tex_resolution = 256;
                                quad.children.push_back(std::move(leaf));
                            }
                        }
                    }

                    oct.children.push_back(std::move(quad));
                }
            }

            lod0_octants.push_back(std::move(oct));
        }
    }

    std::uint32_t glb_count = 0;
    std::ostringstream json;
    json << "{\n"
         << "  \"asset\": {\n"
         << "    \"version\": \"1.1\"\n"
         << "  },\n"
         << "  \"geometricError\": 1400000.0,\n"
         << "  \"root\": {\n"
         << "    \"boundingVolume\": {\n"
         << "      \"region\": [" << std::setprecision(12)
         << -kPi << ", " << -kPi * 0.5 << ", " << kPi << ", " << kPi * 0.5
         << ", -30000.0, 35000.0]\n"
         << "    },\n"
         << "    \"geometricError\": 1400000.0,\n"
         << "    \"refine\": \"REPLACE\",\n"
         << "    \"children\": [\n";

    for (std::size_t i = 0; i < lod0_octants.size(); ++i) {
        write_tile_json_recursive(json, lod0_octants[i], abs_dir, glb_count, 6);
        if (i + 1 < lod0_octants.size()) {
            json << ",";
        }
        json << "\n";
    }

    json << "    ]\n"
         << "  }\n"
         << "}\n";

    const std::filesystem::path tileset_json = abs_dir / "tileset.json";
    {
        std::ofstream ofs(tileset_json, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            throw std::runtime_error("Failed to write tileset.json at " + tileset_json.string());
        }
        const std::string content = json.str();
        ofs.write(content.data(), static_cast<std::streamsize>(content.size()));
    }

    std::string path_str = tileset_json.generic_string();
    std::string file_url = (!path_str.empty() && path_str.front() == '/')
        ? ("file://" + path_str)
        : ("file:///" + path_str);

    return GeneratedTilesetManifest{
        .tileset_json_path = tileset_json,
        .file_url = std::move(file_url),
        .glb_tile_count = glb_count,
    };
}

} // namespace our::viewport::tools
