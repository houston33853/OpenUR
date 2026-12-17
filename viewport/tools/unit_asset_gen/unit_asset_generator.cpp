#define OUR_UNIT_ASSET_GEN_EXPORTS 1

#include "unit_asset_generator.hpp"

#include <CesiumGltf/Accessor.h>
#include <CesiumGltf/Buffer.h>
#include <CesiumGltf/BufferView.h>
#include <CesiumGltf/ExtensionKhrTextureBasisu.h>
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

#include <ktx.h>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include <glm/geometric.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numbers>
#include <span>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace our::viewport::tools {
namespace {

enum class AtlasTile : std::uint8_t {
    Primary = 0, // top-left quadrant: primary hull coat + subtle panel seams
    Accent = 1,  // top-right quadrant: accent trim / wings / canister coat
    Dark = 2,    // bottom-left quadrant: dark sensor glass / tires / exhaust / solar cells
    Emblem = 3,  // bottom-right quadrant: tactical marking or IHL Red Cross emblem
};

glm::vec2 tile_uv(AtlasTile tile, float local_u, float local_v) noexcept {
    const float u_clamped = std::clamp(local_u, 0.06f, 0.94f);
    const float v_clamped = std::clamp(local_v, 0.06f, 0.94f);
    const float ox = (tile == AtlasTile::Accent || tile == AtlasTile::Emblem) ? 0.5f : 0.0f;
    const float oy = (tile == AtlasTile::Dark || tile == AtlasTile::Emblem) ? 0.5f : 0.0f;
    return glm::vec2(ox + 0.5f * u_clamped, oy + 0.5f * v_clamped);
}

/// Map OpenUR FLU (`x_F` Forward, `y_L` Left, `z_U` Up) -> standard glTF 2.0 (`x` Left, `y` Up, `z` Forward).
/// Even axis permutation (`det = +1`): preserves right-handedness, cross products, and CCW triangle winding.
glm::dvec3 flu_to_gltf(const glm::dvec3& flu) noexcept {
    return glm::dvec3(flu.y, flu.z, flu.x);
}

struct FluTri {
    glm::dvec3 v[3];
    glm::vec2 uv[3];
};

struct RawNodePart {
    std::string name;
    int parent_index = -1;
    /// Hinge/mount origin in normalized world FLU coordinates.
    glm::dvec3 world_pivot_flu{0.0, 0.0, 0.0};
    /// Triangles expressed relative to `world_pivot_flu` (empty for pure calibration nodes like `cam_mount_*`).
    std::vector<FluTri> local_tris;
};

void append_quad_ccw(
    std::vector<FluTri>& out,
    const glm::dvec3& p0,
    const glm::dvec3& p1,
    const glm::dvec3& p2,
    const glm::dvec3& p3,
    AtlasTile tile) {
    out.push_back(FluTri{
        {p0, p1, p2},
        {tile_uv(tile, 0.0f, 0.0f), tile_uv(tile, 1.0f, 0.0f), tile_uv(tile, 1.0f, 1.0f)},
    });
    out.push_back(FluTri{
        {p0, p2, p3},
        {tile_uv(tile, 0.0f, 0.0f), tile_uv(tile, 1.0f, 1.0f), tile_uv(tile, 0.0f, 1.0f)},
    });
}

/// Closed axis-aligned box in local FLU coordinates `[c - h, c + h]`.
void add_flu_box(
    std::vector<FluTri>& out,
    const glm::dvec3& c,
    const glm::dvec3& h,
    AtlasTile main_tile,
    AtlasTile top_tile = AtlasTile::Primary,
    bool override_top = false) {
    const double x0 = c.x - h.x;
    const double x1 = c.x + h.x;
    const double y0 = c.y - h.y;
    const double y1 = c.y + h.y;
    const double z0 = c.z - h.z;
    const double z1 = c.z + h.z;

    const AtlasTile roof = override_top ? top_tile : main_tile;
    // +X (Forward)
    append_quad_ccw(out, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}, main_tile);
    // -X (Aft)
    append_quad_ccw(out, {x0, y1, z0}, {x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, main_tile);
    // +Y (Left)
    append_quad_ccw(out, {x1, y1, z0}, {x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, main_tile);
    // -Y (Right)
    append_quad_ccw(out, {x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}, main_tile);
    // +Z (Up)
    append_quad_ccw(out, {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}, roof);
    // -Z (Down)
    append_quad_ccw(out, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}, {x0, y0, z0}, main_tile);
}

/// Closed lofted rectangular frustum along FLU `X` (e.g. tapered fuselage, swept wing, hull section).
void add_flu_loft_x(
    std::vector<FluTri>& out,
    double x_aft,
    const glm::dvec2& yz_center_aft,
    const glm::dvec2& yz_half_aft,
    double x_fwd,
    const glm::dvec2& yz_center_fwd,
    const glm::dvec2& yz_half_fwd,
    AtlasTile tile) {
    // 4 corners at aft (`x_aft`) and 4 corners at fwd (`x_fwd`) ordered CCW around `+X` (`(-y,-z)->(+y,-z)->(+y,+z)->(-y,+z)`).
    const std::array<glm::dvec3, 4> a = {{
        {x_aft, yz_center_aft.x - yz_half_aft.x, yz_center_aft.y - yz_half_aft.y},
        {x_aft, yz_center_aft.x + yz_half_aft.x, yz_center_aft.y - yz_half_aft.y},
        {x_aft, yz_center_aft.x + yz_half_aft.x, yz_center_aft.y + yz_half_aft.y},
        {x_aft, yz_center_aft.x - yz_half_aft.x, yz_center_aft.y + yz_half_aft.y},
    }};
    const std::array<glm::dvec3, 4> f = {{
        {x_fwd, yz_center_fwd.x - yz_half_fwd.x, yz_center_fwd.y - yz_half_fwd.y},
        {x_fwd, yz_center_fwd.x + yz_half_fwd.x, yz_center_fwd.y - yz_half_fwd.y},
        {x_fwd, yz_center_fwd.x + yz_half_fwd.x, yz_center_fwd.y + yz_half_fwd.y},
        {x_fwd, yz_center_fwd.x - yz_half_fwd.x, yz_center_fwd.y + yz_half_fwd.y},
    }};

    for (std::size_t i = 0; i < 4U; ++i) {
        const std::size_t j = (i + 1U) % 4U;
        append_quad_ccw(out, a[i], f[i], f[j], a[j], tile);
    }
    // Forward cap (+X)
    append_quad_ccw(out, f[0], f[1], f[2], f[3], tile);
    // Aft cap (-X)
    append_quad_ccw(out, a[1], a[0], a[3], a[2], tile);
}

/// Swept wing/fin lofted along FLU `Y` (`y_root -> y_tip`).
void add_flu_swept_wing(
    std::vector<FluTri>& out,
    double y_root,
    double x_center_root,
    double z_center_root,
    double half_chord_root,
    double half_thick_root,
    double y_tip,
    double x_center_tip,
    double z_center_tip,
    double half_chord_tip,
    double half_thick_tip,
    AtlasTile tile) {
    const double y0 = std::min(y_root, y_tip);
    const double y1 = std::max(y_root, y_tip);
    const bool root_is_y0 = (y_root <= y_tip);

    const double xc0 = root_is_y0 ? x_center_root : x_center_tip;
    const double zc0 = root_is_y0 ? z_center_root : z_center_tip;
    const double hc0 = root_is_y0 ? half_chord_root : half_chord_tip;
    const double ht0 = root_is_y0 ? half_thick_root : half_thick_tip;

    const double xc1 = root_is_y0 ? x_center_tip : x_center_root;
    const double zc1 = root_is_y0 ? z_center_tip : z_center_root;
    const double hc1 = root_is_y0 ? half_chord_tip : half_chord_root;
    const double ht1 = root_is_y0 ? half_thick_tip : half_thick_root;

    // Corners around `+Y`: `(+x,-z) -> (-x,-z) -> (-x,+z) -> (+x,+z)`
    const std::array<glm::dvec3, 4> c0 = {{
        {xc0 + hc0, y0, zc0 - ht0},
        {xc0 - hc0, y0, zc0 - ht0},
        {xc0 - hc0, y0, zc0 + ht0},
        {xc0 + hc0, y0, zc0 + ht0},
    }};
    const std::array<glm::dvec3, 4> c1 = {{
        {xc1 + hc1, y1, zc1 - ht1},
        {xc1 - hc1, y1, zc1 - ht1},
        {xc1 - hc1, y1, zc1 + ht1},
        {xc1 + hc1, y1, zc1 + ht1},
    }};

    for (std::size_t i = 0; i < 4U; ++i) {
        const std::size_t j = (i + 1U) % 4U;
        append_quad_ccw(out, c0[i], c1[i], c1[j], c0[j], tile);
    }
    append_quad_ccw(out, c1[0], c1[1], c1[2], c1[3], tile);
    append_quad_ccw(out, c0[1], c0[0], c0[3], c0[2], tile);
}

/// Octagonal prism/frustum along FLU `X` (torpedo hull, missile canister, EO pod, satellite bus).
void add_flu_octagon_x(
    std::vector<FluTri>& out,
    double x_aft,
    const glm::dvec2& yz_aft,
    double r_y_aft,
    double r_z_aft,
    double x_fwd,
    const glm::dvec2& yz_fwd,
    double r_y_fwd,
    double r_z_fwd,
    AtlasTile tile) {
    constexpr int kSides = 8;
    std::array<glm::dvec3, kSides> ring_a{};
    std::array<glm::dvec3, kSides> ring_f{};
    for (int i = 0; i < kSides; ++i) {
        const double ang = (static_cast<double>(i) + 0.5) * (2.0 * std::numbers::pi_v<double> / kSides);
        const double cy = std::cos(ang);
        const double sz = std::sin(ang);
        ring_a[static_cast<std::size_t>(i)] = {x_aft, yz_aft.x + r_y_aft * cy, yz_aft.y + r_z_aft * sz};
        ring_f[static_cast<std::size_t>(i)] = {x_fwd, yz_fwd.x + r_y_fwd * cy, yz_fwd.y + r_z_fwd * sz};
    }

    const glm::dvec3 center_a{x_aft, yz_aft.x, yz_aft.y};
    const glm::dvec3 center_f{x_fwd, yz_fwd.x, yz_fwd.y};
    for (std::size_t i = 0; i < static_cast<std::size_t>(kSides); ++i) {
        const std::size_t j = (i + 1U) % static_cast<std::size_t>(kSides);
        append_quad_ccw(out, ring_a[i], ring_f[i], ring_f[j], ring_a[j], tile);
        // Forward cap (+X)
        out.push_back(FluTri{
            {center_f, ring_f[i], ring_f[j]},
            {tile_uv(tile, 0.5f, 0.5f), tile_uv(tile, 0.9f, 0.2f), tile_uv(tile, 0.9f, 0.8f)},
        });
        // Aft cap (-X)
        out.push_back(FluTri{
            {center_a, ring_a[j], ring_a[i]},
            {tile_uv(tile, 0.5f, 0.5f), tile_uv(tile, 0.1f, 0.8f), tile_uv(tile, 0.1f, 0.2f)},
        });
    }
}

std::vector<RawNodePart> assemble_archetype_parts(UnitGlbArchetype archetype) {
    std::vector<RawNodePart> nodes;

    switch (archetype) {
    case UnitGlbArchetype::FixedWingUav: {
        RawNodePart root{"airframe_root", -1, {0.0, 0.0, 0.0}, {}};
        // Nose -> mid fuselage -> tail boom
        add_flu_loft_x(root.local_tris, 0.35, {0.0, 0.0}, {0.16, 0.28}, 1.00, {0.0, -0.05}, {0.04, 0.07}, AtlasTile::Primary);
        add_flu_loft_x(root.local_tris, -0.45, {0.0, 0.02}, {0.17, 0.30}, 0.35, {0.0, 0.0}, {0.16, 0.28}, AtlasTile::Primary);
        add_flu_loft_x(root.local_tris, -0.92, {0.0, 0.06}, {0.09, 0.16}, -0.45, {0.0, 0.02}, {0.17, 0.30}, AtlasTile::Primary);
        // Dorsal sensor hump
        add_flu_loft_x(root.local_tris, -0.15, {0.0, 0.34}, {0.11, 0.12}, 0.48, {0.0, 0.22}, {0.08, 0.08}, AtlasTile::Dark);
        // Swept main wings (left +Y, right -Y)
        add_flu_swept_wing(root.local_tris, 0.15, 0.02, 0.05, 0.24, 0.06, 1.00, -0.22, 0.10, 0.10, 0.03, AtlasTile::Accent);
        add_flu_swept_wing(root.local_tris, -0.15, 0.02, 0.05, 0.24, 0.06, -1.00, -0.22, 0.10, 0.10, 0.03, AtlasTile::Accent);
        // V-tail empennage reaching top envelope
        add_flu_swept_wing(root.local_tris, 0.06, -0.80, 0.16, 0.14, 0.04, 0.38, -0.92, 1.00, 0.08, 0.03, AtlasTile::Accent);
        add_flu_swept_wing(root.local_tris, -0.06, -0.80, 0.16, 0.14, 0.04, -0.38, -0.92, 1.00, 0.08, 0.03, AtlasTile::Accent);
        nodes.push_back(std::move(root));

        // Rear pusher propeller centered on its rotation axle!
        RawNodePart prop{"prop_rear", 0, {-0.96, 0.0, 0.06}, {}};
        add_flu_box(prop.local_tris, {0.0, 0.0, 0.0}, {0.04, 0.26, 0.04}, AtlasTile::Dark);
        add_flu_box(prop.local_tris, {0.0, 0.0, 0.0}, {0.04, 0.04, 0.56}, AtlasTile::Dark);
        nodes.push_back(std::move(prop));

        // Ventral EO/IR gimbal yaw -> pitch reaching bottom envelope `-1.0`
        RawNodePart g_yaw{"gimbal_yaw", 0, {0.42, 0.0, -0.34}, {}};
        add_flu_box(g_yaw.local_tris, {0.0, 0.0, -0.12}, {0.10, 0.09, 0.14}, AtlasTile::Accent);
        nodes.push_back(std::move(g_yaw));

        RawNodePart g_pitch{"gimbal_pitch", 2, {0.42, 0.0, -0.68}, {}};
        add_flu_octagon_x(g_pitch.local_tris, -0.11, {0.0, 0.0}, 0.09, 0.32, 0.11, {0.0, 0.0}, 0.08, 0.30, AtlasTile::Dark);
        nodes.push_back(std::move(g_pitch));

        RawNodePart cam{"cam_mount_eo_nose", 0, {0.88, 0.0, -0.18}, {}};
        nodes.push_back(std::move(cam));
        break;
    }

    case UnitGlbArchetype::LoiteringMunition: {
        RawNodePart root{"airframe_root", -1, {0.0, 0.0, 0.0}, {}};
        add_flu_octagon_x(root.local_tris, -0.88, {0.0, 0.0}, 0.15, 0.26, 0.72, {0.0, 0.0}, 0.16, 0.28, AtlasTile::Primary);
        // Tandem X-wings / cruciform fins
        add_flu_swept_wing(root.local_tris, 0.12, 0.12, 0.08, 0.15, 0.04, 1.00, 0.02, 0.65, 0.09, 0.03, AtlasTile::Accent);
        add_flu_swept_wing(root.local_tris, -0.12, 0.12, 0.08, 0.15, 0.04, -1.00, 0.02, 0.65, 0.09, 0.03, AtlasTile::Accent);
        add_flu_swept_wing(root.local_tris, 0.12, 0.12, -0.08, 0.15, 0.04, 0.92, 0.02, -1.00, 0.09, 0.03, AtlasTile::Accent);
        add_flu_swept_wing(root.local_tris, -0.12, 0.12, -0.08, 0.15, 0.04, -0.92, 0.02, -1.00, 0.09, 0.03, AtlasTile::Accent);
        add_flu_box(root.local_tris, {-0.75, 0.0, 0.55}, {0.12, 0.04, 0.45}, AtlasTile::Accent);
        nodes.push_back(std::move(root));

        RawNodePart prop{"prop_rear", 0, {-0.95, 0.0, 0.0}, {}};
        add_flu_box(prop.local_tris, {0.0, 0.0, 0.0}, {0.05, 0.34, 0.05}, AtlasTile::Dark);
        add_flu_box(prop.local_tris, {0.0, 0.0, 0.0}, {0.05, 0.05, 0.52}, AtlasTile::Dark);
        nodes.push_back(std::move(prop));

        RawNodePart g_yaw{"gimbal_yaw", 0, {0.78, 0.0, 0.0}, {}};
        add_flu_box(g_yaw.local_tris, {0.0, 0.0, 0.0}, {0.06, 0.12, 0.18}, AtlasTile::Accent);
        nodes.push_back(std::move(g_yaw));

        RawNodePart g_pitch{"gimbal_pitch", 2, {0.88, 0.0, 0.0}, {}};
        add_flu_octagon_x(g_pitch.local_tris, -0.04, {0.0, 0.0}, 0.11, 0.20, 0.12, {0.0, 0.0}, 0.06, 0.11, AtlasTile::Dark);
        nodes.push_back(std::move(g_pitch));
        break;
    }

    case UnitGlbArchetype::MobileSamLauncher: {
        RawNodePart root{"tel_chassis_root", -1, {0.0, 0.0, 0.0}, {}};
        // Lower wheel/axle bogies touching ground (-1.0 in normalized Z -> mapped to 0.0)
        for (double wx : {-0.72, -0.26, 0.26, 0.72}) {
            add_flu_box(root.local_tris, {wx, 0.84, -0.76}, {0.16, 0.16, 0.24}, AtlasTile::Dark);
            add_flu_box(root.local_tris, {wx, -0.84, -0.76}, {0.16, 0.16, 0.24}, AtlasTile::Dark);
        }
        // Main 8x8 TEL frame + armored forward cab
        add_flu_box(root.local_tris, {0.0, 0.0, -0.46}, {0.96, 0.88, 0.18}, AtlasTile::Primary);
        add_flu_loft_x(root.local_tris, 0.42, {0.0, -0.02}, {0.86, 0.28}, 1.00, {0.0, -0.06}, {0.80, 0.24}, AtlasTile::Primary);
        add_flu_box(root.local_tris, {0.88, 0.0, 0.10}, {0.10, 0.68, 0.10}, AtlasTile::Dark);
        nodes.push_back(std::move(root));

        RawNodePart turret{"turret_yaw", 0, {-0.26, 0.0, -0.18}, {}};
        add_flu_box(turret.local_tris, {0.0, 0.0, 0.12}, {0.36, 0.56, 0.14}, AtlasTile::Accent);
        nodes.push_back(std::move(turret));

        // Quad inclined SAM launch canisters reaching top envelope `+1.0`
        RawNodePart canisters{"gun_pitch", 1, {-0.34, 0.0, 0.16}, {}};
        for (double cy : {-0.52, -0.18, 0.18, 0.52}) {
            add_flu_loft_x(
                canisters.local_tris,
                -0.66,
                {cy, -0.10},
                {0.14, 0.16},
                0.56,
                {cy, 0.68},
                {0.14, 0.16},
                AtlasTile::Emblem);
        }
        nodes.push_back(std::move(canisters));
        break;
    }

    case UnitGlbArchetype::GroundRadarSite: {
        RawNodePart root{"radar_shelter_root", -1, {0.0, 0.0, 0.0}, {}};
        // Outrigger stabilizer pad (`[-1..+1]` X & Y, touching ground `-1.0`)
        add_flu_box(root.local_tris, {0.0, 0.0, -0.88}, {1.00, 1.00, 0.12}, AtlasTile::Dark);
        // Shelter cabin + tapered lattice mast
        add_flu_box(root.local_tris, {0.0, 0.0, -0.52}, {0.62, 0.54, 0.24}, AtlasTile::Primary);
        add_flu_loft_x(root.local_tris, -0.22, {0.0, 0.02}, {0.22, 0.30}, 0.22, {0.0, 0.02}, {0.22, 0.30}, AtlasTile::Accent);
        nodes.push_back(std::move(root));

        // Rotating phased-array radar panel at mast top (`rotor_radar_array`)
        RawNodePart array_rotor{"rotor_radar_array", 0, {0.0, 0.0, 0.54}, {}};
        add_flu_box(array_rotor.local_tris, {0.06, 0.0, 0.0}, {0.14, 0.78, 0.36}, AtlasTile::Accent);
        add_flu_box(array_rotor.local_tris, {0.22, 0.0, 0.02}, {0.04, 0.72, 0.30}, AtlasTile::Emblem);
        add_flu_box(array_rotor.local_tris, {0.08, 0.0, 0.41}, {0.08, 0.52, 0.05}, AtlasTile::Dark);
        nodes.push_back(std::move(array_rotor));
        break;
    }

    case UnitGlbArchetype::SurfaceVessel: {
        RawNodePart root{"hull_root", -1, {0.0, 0.0, 0.0}, {}};
        // Chined naval hull from transom (-1.0) to sharp bow (+1.0), waterline at bottom (-1.0)
        add_flu_loft_x(root.local_tris, -1.00, {0.0, -0.58}, {0.86, 0.42}, 0.35, {0.0, -0.54}, {1.00, 0.46}, AtlasTile::Primary);
        add_flu_loft_x(root.local_tris, 0.35, {0.0, -0.54}, {1.00, 0.46}, 1.00, {0.0, -0.44}, {0.10, 0.52}, AtlasTile::Primary);
        // Stealth superstructure & integrated mast
        add_flu_loft_x(root.local_tris, -0.36, {0.0, 0.16}, {0.58, 0.26}, 0.24, {0.0, 0.14}, {0.46, 0.24}, AtlasTile::Accent);
        add_flu_box(root.local_tris, {0.20, 0.0, 0.24}, {0.08, 0.40, 0.10}, AtlasTile::Dark);
        add_flu_box(root.local_tris, {-0.10, 0.0, 0.62}, {0.12, 0.12, 0.24}, AtlasTile::Accent);
        nodes.push_back(std::move(root));

        RawNodePart turret{"turret_yaw", 0, {0.52, 0.0, 0.02}, {}};
        add_flu_box(turret.local_tris, {0.0, 0.0, 0.08}, {0.14, 0.18, 0.10}, AtlasTile::Accent);
        nodes.push_back(std::move(turret));

        RawNodePart barrel{"gun_pitch", 1, {0.64, 0.0, 0.12}, {}};
        add_flu_box(barrel.local_tris, {0.14, 0.0, 0.02}, {0.16, 0.04, 0.04}, AtlasTile::Dark);
        nodes.push_back(std::move(barrel));

        RawNodePart radar{"rotor_mast_radar", 0, {-0.10, 0.0, 0.92}, {}};
        add_flu_box(radar.local_tris, {0.0, 0.0, 0.0}, {0.06, 0.36, 0.08}, AtlasTile::Emblem);
        nodes.push_back(std::move(radar));
        break;
    }

    case UnitGlbArchetype::SubsurfaceUuv: {
        RawNodePart root{"pressure_hull_root", -1, {0.0, 0.0, 0.0}, {}};
        add_flu_octagon_x(root.local_tris, -0.78, {0.0, -0.08}, 0.56, 0.56, 0.65, {0.0, -0.08}, 0.62, 0.58, AtlasTile::Primary);
        add_flu_octagon_x(root.local_tris, 0.65, {0.0, -0.08}, 0.62, 0.58, 1.00, {0.0, -0.08}, 0.18, 0.18, AtlasTile::Dark);
        // Dorsal sail & cruciform stern planes
        add_flu_box(root.local_tris, {0.12, 0.0, 0.72}, {0.22, 0.16, 0.28}, AtlasTile::Accent);
        add_flu_box(root.local_tris, {-0.76, 0.0, -0.08}, {0.12, 1.00, 0.06}, AtlasTile::Accent);
        add_flu_box(root.local_tris, {-0.76, 0.0, -0.18}, {0.12, 0.06, 0.82}, AtlasTile::Accent);
        nodes.push_back(std::move(root));

        RawNodePart prop{"prop_stern", 0, {-0.94, 0.0, -0.08}, {}};
        add_flu_box(prop.local_tris, {0.0, 0.0, 0.0}, {0.06, 0.48, 0.08}, AtlasTile::Emblem);
        add_flu_box(prop.local_tris, {0.0, 0.0, 0.0}, {0.06, 0.08, 0.48}, AtlasTile::Emblem);
        nodes.push_back(std::move(prop));
        break;
    }

    case UnitGlbArchetype::OrbitalSatellite: {
        RawNodePart root{"bus_root", -1, {0.0, 0.0, 0.0}, {}};
        add_flu_octagon_x(root.local_tris, -0.82, {0.0, 0.12}, 0.24, 0.72, 0.82, {0.0, 0.12}, 0.24, 0.72, AtlasTile::Primary);
        add_flu_box(root.local_tris, {0.91, 0.0, 0.18}, {0.09, 0.16, 0.82}, AtlasTile::Emblem);
        // Twin solar array wings along +/-Y
        add_flu_box(root.local_tris, {0.0, 0.64, 0.12}, {0.42, 0.36, 0.04}, AtlasTile::Dark);
        add_flu_box(root.local_tris, {0.0, -0.64, 0.12}, {0.42, 0.36, 0.04}, AtlasTile::Dark);
        nodes.push_back(std::move(root));

        RawNodePart g_yaw{"gimbal_yaw", 0, {0.10, 0.0, -0.66}, {}};
        add_flu_box(g_yaw.local_tris, {0.0, 0.0, 0.0}, {0.18, 0.16, 0.12}, AtlasTile::Accent);
        nodes.push_back(std::move(g_yaw));

        RawNodePart g_pitch{"gimbal_pitch", 1, {0.10, 0.0, -0.86}, {}};
        add_flu_box(g_pitch.local_tris, {0.0, 0.0, 0.0}, {0.26, 0.18, 0.14}, AtlasTile::Dark);
        nodes.push_back(std::move(g_pitch));
        break;
    }

    case UnitGlbArchetype::CivilianFacility: {
        RawNodePart root{"facility_compound_root", -1, {0.0, 0.0, 0.0}, {}};
        // Podium terrace touching ground (-1.0)
        add_flu_box(root.local_tris, {0.0, 0.0, -0.84}, {1.00, 1.00, 0.16}, AtlasTile::Accent);
        // Main multi-story medical block + cross wing + rooftop IHL Red Cross helipad slab
        add_flu_box(root.local_tris, {0.0, 0.0, -0.06}, {0.82, 0.42, 0.64}, AtlasTile::Primary, AtlasTile::Emblem, true);
        add_flu_box(root.local_tris, {-0.08, 0.0, -0.18}, {0.34, 0.86, 0.52}, AtlasTile::Primary, AtlasTile::Primary, true);
        add_flu_box(root.local_tris, {0.18, 0.0, 0.79}, {0.32, 0.32, 0.21}, AtlasTile::Primary, AtlasTile::Emblem, true);
        nodes.push_back(std::move(root));
        break;
    }
    }

    return nodes;
}

/// Rasterize a deterministic 64x64 4-quadrant RGBA8 sRGB PBR texture atlas and encode as PNG or BasisU KTX2.
std::vector<std::byte> build_pbr_atlas_image(const UnitGlbBuildSpec& spec) {
    constexpr int kTexSize = 64;
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(kTexSize * kTexSize * 4), 255U);

    auto set_px = [&](int x, int y, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
        const auto idx = static_cast<std::size_t>((y * kTexSize + x) * 4);
        rgba[idx + 0U] = r;
        rgba[idx + 1U] = g;
        rgba[idx + 2U] = b;
        rgba[idx + 3U] = 255U;
    };

    const bool is_medical_ihl = (spec.archetype == UnitGlbArchetype::CivilianFacility);

    for (int y = 0; y < kTexSize; ++y) {
        for (int x = 0; x < kTexSize; ++x) {
            const bool right_half = (x >= kTexSize / 2);
            const bool bottom_half = (y >= kTexSize / 2);
            const int lx = x % (kTexSize / 2);
            const int ly = y % (kTexSize / 2);
            const bool border = (lx == 1 || lx == 30 || ly == 1 || ly == 30);

            if (!right_half && !bottom_half) {
                // Primary quadrant + panel seam border
                const int delta = border ? -18 : ((lx % 8 == 0) ? -7 : 0);
                set_px(
                    x,
                    y,
                    static_cast<std::uint8_t>(std::clamp(static_cast<int>(spec.primary_srgb[0]) + delta, 0, 255)),
                    static_cast<std::uint8_t>(std::clamp(static_cast<int>(spec.primary_srgb[1]) + delta, 0, 255)),
                    static_cast<std::uint8_t>(std::clamp(static_cast<int>(spec.primary_srgb[2]) + delta, 0, 255)));
            } else if (right_half && !bottom_half) {
                // Accent quadrant
                const int delta = border ? -14 : 0;
                set_px(
                    x,
                    y,
                    static_cast<std::uint8_t>(std::clamp(static_cast<int>(spec.accent_srgb[0]) + delta, 0, 255)),
                    static_cast<std::uint8_t>(std::clamp(static_cast<int>(spec.accent_srgb[1]) + delta, 0, 255)),
                    static_cast<std::uint8_t>(std::clamp(static_cast<int>(spec.accent_srgb[2]) + delta, 0, 255)));
            } else if (!right_half && bottom_half) {
                // Dark optical/solar/tire quadrant
                const bool grid = ((lx % 6 == 0) || (ly % 6 == 0));
                set_px(x, y, grid ? 38U : 24U, grid ? 48U : 30U, grid ? 62U : 38U);
            } else {
                // Emblem quadrant: crisp Red Cross on white for IHL medical facilities, or high-vis tactical stripe
                if (is_medical_ihl) {
                    const bool in_v = (lx >= 12 && lx <= 19 && ly >= 5 && ly <= 26);
                    const bool in_h = (ly >= 12 && ly <= 19 && lx >= 5 && lx <= 26);
                    if (in_v || in_h) {
                        set_px(x, y, 214U, 28U, 28U);
                    } else {
                        set_px(x, y, 244U, 246U, 248U);
                    }
                } else {
                    const bool stripe = (((lx + ly) / 5) % 2 == 0);
                    if (stripe) {
                        set_px(
                            x,
                            y,
                            static_cast<std::uint8_t>(std::min(255, static_cast<int>(spec.primary_srgb[0]) + 34)),
                            static_cast<std::uint8_t>(std::min(255, static_cast<int>(spec.primary_srgb[1]) + 34)),
                            static_cast<std::uint8_t>(std::min(255, static_cast<int>(spec.primary_srgb[2]) + 34)));
                    } else {
                        set_px(x, y, spec.accent_srgb[0], spec.accent_srgb[1], spec.accent_srgb[2]);
                    }
                }
            }
        }
    }

    if (spec.texture_format == UnitGlbTextureFormat::Ktx2BasisU) {
        ktxTextureCreateInfo ci{};
        ci.vkFormat = 43U; // VK_FORMAT_R8G8B8A8_SRGB
        ci.baseWidth = static_cast<ktx_uint32_t>(kTexSize);
        ci.baseHeight = static_cast<ktx_uint32_t>(kTexSize);
        ci.baseDepth = 1U;
        ci.numDimensions = 2U;
        ci.numLevels = 1U;
        ci.numLayers = 1U;
        ci.numFaces = 1U;
        ci.isArray = KTX_FALSE;
        ci.generateMipmaps = KTX_FALSE;

        ktxTexture2* ktx_tex = nullptr;
        if (ktxTexture2_Create(&ci, KTX_TEXTURE_CREATE_ALLOC_STORAGE, &ktx_tex) != KTX_SUCCESS || ktx_tex == nullptr) {
            throw std::runtime_error("ktxTexture2_Create failed for unit PBR atlas");
        }
        struct KtxGuard {
            ktxTexture2* ptr;
            ~KtxGuard() {
                if (ptr != nullptr) {
                    ktxTexture_Destroy(ktxTexture(ptr));
                }
            }
        } guard{ktx_tex};

        if (ktxTexture_SetImageFromMemory(
                ktxTexture(ktx_tex), 0U, 0U, 0U, rgba.data(), rgba.size()) != KTX_SUCCESS) {
            throw std::runtime_error("ktxTexture_SetImageFromMemory failed");
        }

        ktxBasisParams bp{};
        bp.structSize = sizeof(ktxBasisParams);
        bp.uastc = KTX_TRUE;
        bp.threadCount = 1U;
        if (ktxTexture2_CompressBasisEx(ktx_tex, &bp) != KTX_SUCCESS) {
            throw std::runtime_error("ktxTexture2_CompressBasisEx failed for unit KTX2 atlas");
        }

        ktx_uint8_t* raw_mem = nullptr;
        ktx_size_t raw_size = 0U;
        if (ktxTexture_WriteToMemory(ktxTexture(ktx_tex), &raw_mem, &raw_size) != KTX_SUCCESS ||
            raw_mem == nullptr || raw_size == 0U) {
            throw std::runtime_error("ktxTexture_WriteToMemory failed for unit KTX2 atlas");
        }
        std::vector<std::byte> ktx_bytes(raw_size);
        std::memcpy(ktx_bytes.data(), raw_mem, raw_size);
        std::free(raw_mem);
        return ktx_bytes;
    }

    std::vector<std::byte> png_bytes;
    png_bytes.reserve(4096U);
    stbi_write_png_to_func(
        [](void* context, void* data, int size) {
            if (size <= 0) {
                return;
            }
            auto* out = static_cast<std::vector<std::byte>*>(context);
            const auto* src = static_cast<const std::byte*>(data);
            out->insert(out->end(), src, src + size);
        },
        &png_bytes,
        kTexSize,
        kTexSize,
        4,
        rgba.data(),
        kTexSize * 4);
    if (png_bytes.empty()) {
        throw std::runtime_error("stbi_write_png_to_func produced empty unit PBR atlas PNG");
    }
    return png_bytes;
}

void pad_to_4_bytes(std::vector<std::byte>& buf) {
    while ((buf.size() % 4U) != 0U) {
        buf.push_back(std::byte{0});
    }
}

std::vector<std::uint8_t> build_unit_glb_internal(const UnitGlbBuildSpec& spec) {
    for (int axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(spec.target_flu_half_extents_m[axis]) || spec.target_flu_half_extents_m[axis] <= 0.01f) {
            throw std::invalid_argument(
                "UnitGlbBuildSpec.target_flu_half_extents_m must be finite and > 0.01 m on all 3 FLU axes");
        }
    }

    std::vector<RawNodePart> parts = assemble_archetype_parts(spec.archetype);
    if (parts.empty() || parts[0].local_tris.empty()) {
        throw std::runtime_error("Archetype produced empty root geometry");
    }

    // 1. Compute exact union AABB in normalized world FLU coordinates across all mesh nodes.
    glm::dvec3 raw_min(std::numeric_limits<double>::max());
    glm::dvec3 raw_max(std::numeric_limits<double>::lowest());
    for (const RawNodePart& part : parts) {
        for (const FluTri& tri : part.local_tris) {
            for (const glm::dvec3& v : tri.v) {
                const glm::dvec3 p_world = part.world_pivot_flu + v;
                raw_min = glm::min(raw_min, p_world);
                raw_max = glm::max(raw_max, p_world);
            }
        }
    }

    const double hx = static_cast<double>(spec.target_flu_half_extents_m[0]);
    const double hy = static_cast<double>(spec.target_flu_half_extents_m[1]);
    const double hz = static_cast<double>(spec.target_flu_half_extents_m[2]);

    const glm::dvec3 target_min(
        -hx,
        -hy,
        (spec.pivot_mode == UnitGlbPivotMode::GroundContact) ? 0.0 : -hz);
    const glm::dvec3 target_max(
        +hx,
        +hy,
        (spec.pivot_mode == UnitGlbPivotMode::GroundContact) ? (2.0 * hz) : +hz);

    const glm::dvec3 raw_span = glm::max(raw_max - raw_min, glm::dvec3(1e-6));
    const glm::dvec3 scale = (target_max - target_min) / raw_span;
    const glm::dvec3 offset = target_min - raw_min * scale;

    auto map_world_flu = [&](const glm::dvec3& norm_world_flu) -> glm::dvec3 {
        return norm_world_flu * scale + offset;
    };

    // 2. Pack binary glTF 2.0 model (`+Y` Up, `+Z` Forward, `+X` Left).
    CesiumGltf::Model model{};
    model.asset.version = "2.0";
    model.asset.generator = "OUR-UnitAssetGenerator-v1";

    std::vector<std::byte> bin_chunk;
    auto append_view = [&](const void* ptr, std::size_t byte_len, std::optional<int32_t> target) -> int32_t {
        pad_to_4_bytes(bin_chunk);
        const auto byte_offset = static_cast<int64_t>(bin_chunk.size());
        const auto* src = static_cast<const std::byte*>(ptr);
        bin_chunk.insert(bin_chunk.end(), src, src + byte_len);

        CesiumGltf::BufferView bv{};
        bv.buffer = 0;
        bv.byteOffset = byte_offset;
        bv.byteLength = static_cast<int64_t>(byte_len);
        bv.target = target;
        const auto view_idx = static_cast<int32_t>(model.bufferViews.size());
        model.bufferViews.push_back(std::move(bv));
        return view_idx;
    };

    const std::vector<std::byte> img_bytes = build_pbr_atlas_image(spec);
    const int32_t img_view_idx = append_view(img_bytes.data(), img_bytes.size(), std::nullopt);

    CesiumGltf::Image img{};
    img.bufferView = img_view_idx;
    if (spec.texture_format == UnitGlbTextureFormat::Ktx2BasisU) {
        img.mimeType = "image/ktx2";
        model.extensionsUsed.push_back(CesiumGltf::ExtensionKhrTextureBasisu::ExtensionName);
        model.extensionsRequired.push_back(CesiumGltf::ExtensionKhrTextureBasisu::ExtensionName);
    } else {
        img.mimeType = CesiumGltf::Image::MimeType::image_png;
    }
    model.images.push_back(std::move(img));

    CesiumGltf::Sampler sampler{};
    sampler.magFilter = CesiumGltf::Sampler::MagFilter::LINEAR;
    sampler.minFilter = CesiumGltf::Sampler::MinFilter::LINEAR;
    sampler.wrapS = CesiumGltf::Sampler::WrapS::CLAMP_TO_EDGE;
    sampler.wrapT = CesiumGltf::Sampler::WrapT::CLAMP_TO_EDGE;
    model.samplers.push_back(std::move(sampler));

    CesiumGltf::Texture tex{};
    tex.sampler = 0;
    if (spec.texture_format == UnitGlbTextureFormat::Ktx2BasisU) {
        auto& basisu = tex.addExtension<CesiumGltf::ExtensionKhrTextureBasisu>();
        basisu.source = 0;
    } else {
        tex.source = 0;
    }
    model.textures.push_back(std::move(tex));

    CesiumGltf::MaterialPBRMetallicRoughness pbr{};
    pbr.baseColorFactor = {1.0, 1.0, 1.0, 1.0};
    pbr.metallicFactor = std::clamp(static_cast<double>(spec.metallic_factor), 0.0, 1.0);
    pbr.roughnessFactor = std::clamp(static_cast<double>(spec.roughness_factor), 0.05, 1.0);
    CesiumGltf::TextureInfo base_tex_info{};
    base_tex_info.index = 0;
    pbr.baseColorTexture = base_tex_info;

    CesiumGltf::Material mat{};
    mat.name = spec.slug.empty() ? "our_unit_pbr" : (spec.slug + "_pbr");
    mat.pbrMetallicRoughness = std::move(pbr);
    mat.doubleSided = false;
    model.materials.push_back(std::move(mat));

    // Precompute each node's world pivot in mapped meters (`root` stays at `(0,0,0)` so unit origin is exact).
    std::vector<glm::dvec3> node_world_origin_flu(parts.size(), glm::dvec3(0.0));
    for (std::size_t i = 0; i < parts.size(); ++i) {
        if (i == 0U) {
            node_world_origin_flu[i] = glm::dvec3(0.0, 0.0, 0.0);
        } else {
            node_world_origin_flu[i] = map_world_flu(parts[i].world_pivot_flu);
        }
    }

    model.nodes.resize(parts.size());
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const RawNodePart& part = parts[i];
        CesiumGltf::Node& gltf_node = model.nodes[i];
        gltf_node.name = part.name;

        if (part.parent_index >= 0) {
            const auto p_idx = static_cast<std::size_t>(part.parent_index);
            const glm::dvec3 rel_flu = node_world_origin_flu[i] - node_world_origin_flu[p_idx];
            const glm::dvec3 rel_gltf = flu_to_gltf(rel_flu);
            gltf_node.translation = {rel_gltf.x, rel_gltf.y, rel_gltf.z};
            model.nodes[p_idx].children.push_back(static_cast<int32_t>(i));
        }

        if (part.local_tris.empty()) {
            continue;
        }

        const std::size_t vcount = part.local_tris.size() * 3U;
        std::vector<float> pos_f32(vcount * 3U);
        std::vector<float> norm_f32(vcount * 3U);
        std::vector<float> uv_f32(vcount * 2U);
        std::vector<std::uint16_t> idx_u16(vcount);

        float pmin[3] = {
            std::numeric_limits<float>::max(),
            std::numeric_limits<float>::max(),
            std::numeric_limits<float>::max()};
        float pmax[3] = {
            std::numeric_limits<float>::lowest(),
            std::numeric_limits<float>::lowest(),
            std::numeric_limits<float>::lowest()};

        for (std::size_t t = 0; t < part.local_tris.size(); ++t) {
            const FluTri& tri = part.local_tris[t];
            glm::dvec3 gltf_pts[3];
            for (int k = 0; k < 3; ++k) {
                const glm::dvec3 world_flu = map_world_flu(part.world_pivot_flu + tri.v[k]);
                const glm::dvec3 local_flu = world_flu - node_world_origin_flu[i];
                gltf_pts[k] = flu_to_gltf(local_flu);
            }

            glm::dvec3 n_gltf = glm::cross(gltf_pts[1] - gltf_pts[0], gltf_pts[2] - gltf_pts[0]);
            const double n_len = glm::length(n_gltf);
            n_gltf = (n_len > 1e-12) ? (n_gltf / n_len) : glm::dvec3(0.0, 1.0, 0.0);

            for (std::size_t k = 0; k < 3U; ++k) {
                const std::size_t vi = t * 3U + k;
                const auto px = static_cast<float>(gltf_pts[k].x);
                const auto py = static_cast<float>(gltf_pts[k].y);
                const auto pz = static_cast<float>(gltf_pts[k].z);

                pos_f32[vi * 3U + 0U] = px;
                pos_f32[vi * 3U + 1U] = py;
                pos_f32[vi * 3U + 2U] = pz;
                pmin[0] = std::min(pmin[0], px);
                pmin[1] = std::min(pmin[1], py);
                pmin[2] = std::min(pmin[2], pz);
                pmax[0] = std::max(pmax[0], px);
                pmax[1] = std::max(pmax[1], py);
                pmax[2] = std::max(pmax[2], pz);

                norm_f32[vi * 3U + 0U] = static_cast<float>(n_gltf.x);
                norm_f32[vi * 3U + 1U] = static_cast<float>(n_gltf.y);
                norm_f32[vi * 3U + 2U] = static_cast<float>(n_gltf.z);

                uv_f32[vi * 2U + 0U] = tri.uv[k].x;
                uv_f32[vi * 2U + 1U] = tri.uv[k].y;

                idx_u16[vi] = static_cast<std::uint16_t>(vi);
            }
        }

        const int32_t bv_pos = append_view(
            pos_f32.data(), pos_f32.size() * sizeof(float), CesiumGltf::BufferView::Target::ARRAY_BUFFER);
        const int32_t bv_norm = append_view(
            norm_f32.data(), norm_f32.size() * sizeof(float), CesiumGltf::BufferView::Target::ARRAY_BUFFER);
        const int32_t bv_uv = append_view(
            uv_f32.data(), uv_f32.size() * sizeof(float), CesiumGltf::BufferView::Target::ARRAY_BUFFER);
        const int32_t bv_idx = append_view(
            idx_u16.data(), idx_u16.size() * sizeof(std::uint16_t), CesiumGltf::BufferView::Target::ELEMENT_ARRAY_BUFFER);

        const auto acc_pos_idx = static_cast<int32_t>(model.accessors.size());
        CesiumGltf::Accessor acc_pos{};
        acc_pos.bufferView = bv_pos;
        acc_pos.componentType = CesiumGltf::Accessor::ComponentType::FLOAT;
        acc_pos.count = static_cast<int64_t>(vcount);
        acc_pos.type = CesiumGltf::Accessor::Type::VEC3;
        acc_pos.min = {pmin[0], pmin[1], pmin[2]};
        acc_pos.max = {pmax[0], pmax[1], pmax[2]};
        model.accessors.push_back(std::move(acc_pos));

        const auto acc_norm_idx = static_cast<int32_t>(model.accessors.size());
        CesiumGltf::Accessor acc_norm{};
        acc_norm.bufferView = bv_norm;
        acc_norm.componentType = CesiumGltf::Accessor::ComponentType::FLOAT;
        acc_norm.count = static_cast<int64_t>(vcount);
        acc_norm.type = CesiumGltf::Accessor::Type::VEC3;
        model.accessors.push_back(std::move(acc_norm));

        const auto acc_uv_idx = static_cast<int32_t>(model.accessors.size());
        CesiumGltf::Accessor acc_uv{};
        acc_uv.bufferView = bv_uv;
        acc_uv.componentType = CesiumGltf::Accessor::ComponentType::FLOAT;
        acc_uv.count = static_cast<int64_t>(vcount);
        acc_uv.type = CesiumGltf::Accessor::Type::VEC2;
        model.accessors.push_back(std::move(acc_uv));

        const auto acc_idx_idx = static_cast<int32_t>(model.accessors.size());
        CesiumGltf::Accessor acc_idx{};
        acc_idx.bufferView = bv_idx;
        acc_idx.componentType = CesiumGltf::Accessor::ComponentType::UNSIGNED_SHORT;
        acc_idx.count = static_cast<int64_t>(idx_u16.size());
        acc_idx.type = CesiumGltf::Accessor::Type::SCALAR;
        model.accessors.push_back(std::move(acc_idx));

        CesiumGltf::MeshPrimitive prim{};
        prim.attributes["POSITION"] = acc_pos_idx;
        prim.attributes["NORMAL"] = acc_norm_idx;
        prim.attributes["TEXCOORD_0"] = acc_uv_idx;
        prim.indices = acc_idx_idx;
        prim.material = 0;
        prim.mode = CesiumGltf::MeshPrimitive::Mode::TRIANGLES;

        CesiumGltf::Mesh mesh{};
        mesh.name = part.name + "_mesh";
        mesh.primitives.push_back(std::move(prim));
        const auto mesh_idx = static_cast<int32_t>(model.meshes.size());
        model.meshes.push_back(std::move(mesh));
        gltf_node.mesh = mesh_idx;
    }

    pad_to_4_bytes(bin_chunk);
    CesiumGltf::Buffer glb_buf{};
    glb_buf.byteLength = static_cast<int64_t>(bin_chunk.size());
    model.buffers.push_back(std::move(glb_buf));

    CesiumGltf::Scene scene{};
    scene.name = spec.slug.empty() ? "unit_scene" : spec.slug;
    scene.nodes = {0};
    model.scenes.push_back(std::move(scene));
    model.scene = 0;

    CesiumGltfWriter::GltfWriter writer{};
    CesiumGltfWriter::GltfWriterResult written = writer.writeGlb(
        model,
        std::span<const std::byte>(bin_chunk.data(), bin_chunk.size()));
    if (!written.errors.empty() || written.gltfBytes.empty()) {
        std::string msg = "GltfWriter::writeGlb failed:";
        for (const std::string& e : written.errors) {
            msg += " " + e;
        }
        throw std::runtime_error(msg);
    }

    std::vector<std::uint8_t> out(written.gltfBytes.size());
    std::memcpy(out.data(), written.gltfBytes.data(), written.gltfBytes.size());
    return out;
}

std::vector<UnitGlbBuildSpec> make_default_reference_specs() {
    return {
        // 1–5: Exact `proxy_box_half_extents_m` & domains from `scenarios/joint_sandbox_demo.toml`
        UnitGlbBuildSpec{
            "air_recon_uav_v1",
            "our:air/recon_uav",
            UnitGlbArchetype::FixedWingUav,
            UnitGlbPivotMode::CenterOfMass,
            {2.4f, 3.8f, 0.6f},
            {126, 138, 150},
            {78, 92, 108},
            0.22f,
            0.48f,
        },
        UnitGlbBuildSpec{
            "air_strike_ew_uav_v1",
            "our:air/strike_ew_uav",
            UnitGlbArchetype::FixedWingUav,
            UnitGlbPivotMode::CenterOfMass,
            {2.6f, 4.2f, 0.7f},
            {96, 106, 118},
            {58, 68, 82},
            0.28f,
            0.44f,
        },
        UnitGlbBuildSpec{
            "ground_air_defense_sam_v1",
            "our:ground/air_defense_sam",
            UnitGlbArchetype::MobileSamLauncher,
            UnitGlbPivotMode::GroundContact,
            {6.0f, 3.2f, 4.0f},
            {94, 104, 82},
            {68, 78, 60},
            0.20f,
            0.62f,
        },
        UnitGlbBuildSpec{
            "ground_static_ew_radar_v1",
            "our:ground/static_ew_radar",
            UnitGlbArchetype::GroundRadarSite,
            UnitGlbPivotMode::GroundContact,
            {8.0f, 8.0f, 12.0f},
            {112, 118, 104},
            {142, 148, 136},
            0.34f,
            0.50f,
        },
        UnitGlbBuildSpec{
            "civilian_district_hospital_v1",
            "our:civilian/district_hospital",
            UnitGlbArchetype::CivilianFacility,
            UnitGlbPivotMode::GroundContact,
            {45.0f, 30.0f, 16.0f},
            {226, 230, 234},
            {172, 180, 188},
            0.06f,
            0.74f,
        },
        // 6–9: Multi-domain open-reference units (`COMBAT_UNITS_AND_3D_ASSETS.md §1`)
        UnitGlbBuildSpec{
            "air_loitering_munition_v1",
            "our:air/loitering_munition",
            UnitGlbArchetype::LoiteringMunition,
            UnitGlbPivotMode::CenterOfMass,
            {1.1f, 1.3f, 0.28f},
            {108, 114, 120},
            {72, 78, 84},
            0.24f,
            0.50f,
        },
        UnitGlbBuildSpec{
            "surface_strike_usv_v1",
            "our:surface/strike_usv",
            UnitGlbArchetype::SurfaceVessel,
            UnitGlbPivotMode::GroundContact,
            {7.5f, 2.1f, 2.4f},
            {114, 126, 138},
            {74, 88, 102},
            0.26f,
            0.46f,
        },
        UnitGlbBuildSpec{
            "subsurface_recon_uuv_v1",
            "our:subsurface/recon_uuv",
            UnitGlbArchetype::SubsurfaceUuv,
            UnitGlbPivotMode::CenterOfMass,
            {3.4f, 0.75f, 0.75f},
            {52, 62, 74},
            {186, 142, 44},
            0.32f,
            0.42f,
        },
        UnitGlbBuildSpec{
            "space_leo_isr_sat_v1",
            "our:space/leo_isr_sat",
            UnitGlbArchetype::OrbitalSatellite,
            UnitGlbPivotMode::CenterOfMass,
            {1.8f, 4.6f, 1.4f},
            {196, 168, 88},
            {150, 158, 168},
            0.65f,
            0.32f,
        },
    };
}

} // namespace

AbiStatus build_unit_glb_bytes_abi(
    const UnitGlbBuildSpec& spec,
    std::vector<std::uint8_t>& out_glb_bytes,
    std::string& out_error) noexcept {
    return run_abi_boundary(out_error, [&]() {
        out_glb_bytes = build_unit_glb_internal(spec);
    });
}

AbiStatus default_reference_unit_asset_specs_abi(
    std::vector<UnitGlbBuildSpec>& out_specs,
    std::string& out_error) noexcept {
    return run_abi_boundary(out_error, [&]() {
        out_specs = make_default_reference_specs();
    });
}

AbiStatus generate_unit_asset_pack_abi(
    const std::string& output_dir_utf8,
    const std::vector<UnitGlbBuildSpec>& specs,
    GeneratedUnitAssetPackManifest& out_manifest,
    std::string& out_error) noexcept {
    return run_abi_boundary(out_error, [&]() {
        if (output_dir_utf8.empty()) {
            throw std::invalid_argument("generate_unit_asset_pack requires a non-empty output directory");
        }
        if (specs.empty()) {
            throw std::invalid_argument("generate_unit_asset_pack requires at least one UnitGlbBuildSpec");
        }

        const std::filesystem::path out_dir(output_dir_utf8);
        std::filesystem::create_directories(out_dir);

        GeneratedUnitAssetPackManifest manifest{};
        manifest.output_dir = std::filesystem::weakly_canonical(out_dir);
        manifest.manifest_sha256_path = manifest.output_dir / "manifest.sha256";
        manifest.catalog_index_toml_path = manifest.output_dir / "catalog_index.toml";
        manifest.assets.reserve(specs.size());

        std::ostringstream sha_lines;
        std::ostringstream toml_lines;
        toml_lines << "# Auto-generated by `our-gen-unit-assets` (`COMBAT_UNITS_AND_3D_ASSETS.md §4`)\n";
        toml_lines << "schema_version = 1\n\n";

        for (const UnitGlbBuildSpec& spec : specs) {
            if (spec.slug.empty()) {
                throw std::invalid_argument("UnitGlbBuildSpec.slug must not be empty");
            }
            const std::vector<std::uint8_t> glb_bytes = build_unit_glb_internal(spec);
            const Sha256Digest digest = compute_sha256(glb_bytes);
            const std::string hex = sha256_to_hex(digest);
            const std::string filename = hex + ".glb";
            const std::filesystem::path final_path = manifest.output_dir / filename;
            const std::filesystem::path tmp_path = manifest.output_dir / (filename + ".tmp");

            {
                std::ofstream ofs(tmp_path, std::ios::binary | std::ios::trunc);
                if (!ofs) {
                    throw std::runtime_error("Failed to open temporary GLB path: " + tmp_path.string());
                }
                ofs.write(
                    reinterpret_cast<const char*>(glb_bytes.data()),
                    static_cast<std::streamsize>(glb_bytes.size()));
                ofs.flush();
                if (!ofs) {
                    throw std::runtime_error("Failed writing temporary GLB bytes: " + tmp_path.string());
                }
            }
            std::filesystem::rename(tmp_path, final_path);

            // Standard `shasum -a 256 -c` / `sha256sum -c` two-space format.
            sha_lines << hex << "  " << filename << "\n";

            toml_lines << "[[unit_assets]]\n";
            toml_lines << "slug = \"" << spec.slug << "\"\n";
            toml_lines << "logical_id = \"" << spec.logical_id << "\"\n";
            toml_lines << "glb_asset_hash = \"" << hex << "\"\n";
            toml_lines << "file = \"" << filename << "\"\n";
            toml_lines << "byte_size = " << glb_bytes.size() << "\n";
            toml_lines << "pivot_mode = \""
                       << ((spec.pivot_mode == UnitGlbPivotMode::GroundContact) ? "GroundContact" : "CenterOfMass")
                       << "\"\n";
            toml_lines << std::fixed << std::setprecision(3)
                       << "proxy_box_half_extents_m = ["
                       << spec.target_flu_half_extents_m[0] << ", "
                       << spec.target_flu_half_extents_m[1] << ", "
                       << spec.target_flu_half_extents_m[2] << "]\n\n";

            GeneratedUnitAssetEntry entry{};
            entry.slug = spec.slug;
            entry.logical_id = spec.logical_id;
            entry.sha256 = digest;
            entry.sha256_hex = hex;
            entry.glb_path = final_path;
            entry.byte_size = static_cast<std::uint64_t>(glb_bytes.size());
            entry.target_flu_half_extents_m[0] = spec.target_flu_half_extents_m[0];
            entry.target_flu_half_extents_m[1] = spec.target_flu_half_extents_m[1];
            entry.target_flu_half_extents_m[2] = spec.target_flu_half_extents_m[2];
            entry.pivot_mode = spec.pivot_mode;
            manifest.assets.push_back(std::move(entry));
        }

        auto write_text_atomic = [&](const std::filesystem::path& target, const std::string& content) {
            const std::filesystem::path tmp = target.string() + ".tmp";
            {
                std::ofstream ofs(tmp, std::ios::binary | std::ios::trunc);
                if (!ofs) {
                    throw std::runtime_error("Failed to open manifest output file: " + tmp.string());
                }
                ofs.write(content.data(), static_cast<std::streamsize>(content.size()));
                ofs.flush();
                if (!ofs) {
                    throw std::runtime_error("Failed to write manifest output file: " + tmp.string());
                }
            }
            std::filesystem::rename(tmp, target);
        };

        write_text_atomic(manifest.manifest_sha256_path, sha_lines.str());
        write_text_atomic(manifest.catalog_index_toml_path, toml_lines.str());
        out_manifest = std::move(manifest);
    });
}

} // namespace our::viewport::tools
