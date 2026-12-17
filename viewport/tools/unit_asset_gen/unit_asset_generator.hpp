#pragma once

// Standalone offline PBR `glTF 2.0` (`.glb`) tactical unit asset generator (`2.1b.2a`).
//
// Architectural Invariants (`COMBAT_UNITS_AND_3D_ASSETS.md §4`, `~/.gemini/GEMINI.md`):
// - Physically isolated from `our_viewport_core` and `our-viewport` product runtime so zero synthetic
//   or test mesh geometry ever exists inside product rendering code (`app/src/`).
// - Emits standard binary `.glb` (`glTF 2.0`, `+Y` Up, `+Z` Forward, `+X` Left, `1 unit = 1 meter`)
//   with embedded RGBA8 PNG PBR Metallic-Roughness textures, hierarchical articulated performance
//   nodes (`rotor_*`, `prop_*`, `turret_yaw`, `gun_pitch`, `gimbal_yaw`, `gimbal_pitch`, `cam_mount_*`),
//   and outer bounding boxes aligned within `< 1%` (`<= ±10%` contract) of `proxy_box_half_extents_m`.
// - Cross-dylib ABI is strictly `noexcept` via `AbiStatus` (`FIL-03`).

#include "abi_status.hpp"
#include "sha256.hpp"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#if defined(_WIN32)
    #if defined(OUR_UNIT_ASSET_GEN_EXPORTS)
        #define OUR_UNIT_ASSET_GEN_API __declspec(dllexport)
    #else
        #define OUR_UNIT_ASSET_GEN_API __declspec(dllimport)
    #endif
#else
    #define OUR_UNIT_ASSET_GEN_API __attribute__((visibility("default")))
#endif

namespace our::viewport::tools {

enum class UnitGlbArchetype : std::uint8_t {
    FixedWingUav = 0,
    LoiteringMunition = 1,
    MobileSamLauncher = 2,
    GroundRadarSite = 3,
    SurfaceVessel = 4,
    SubsurfaceUuv = 5,
    OrbitalSatellite = 6,
    CivilianFacility = 7,
};

/// Vertical origin convention (`COMBAT_UNITS_AND_3D_ASSETS.md §4.2`):
/// - `CenterOfMass`: geometric center `[0, 0, 0]` (Air / Subsurface / Space).
/// - `GroundContact`: bottom contact/waterline plane at `y_gltf = 0.0` (`z_flu = 0.0`, Ground / Surface).
enum class UnitGlbPivotMode : std::uint8_t {
    CenterOfMass = 0,
    GroundContact = 1,
};

/// Embedded PBR atlas image encoding inside `.glb`.
enum class UnitGlbTextureFormat : std::uint8_t {
    PngRgba8 = 0,
    Ktx2BasisU = 1,
};

struct UnitGlbBuildSpec {
    std::string slug;
    std::string logical_id;
    UnitGlbArchetype archetype = UnitGlbArchetype::FixedWingUav;
    UnitGlbPivotMode pivot_mode = UnitGlbPivotMode::CenterOfMass;

    /// Target half-extents in OpenUR FLU body meters (`[hx_forward, hy_left, hz_up]`).
    float target_flu_half_extents_m[3] = {2.0f, 2.0f, 0.8f};

    std::uint8_t primary_srgb[3] = {118, 130, 142};
    std::uint8_t accent_srgb[3] = {64, 76, 88};
    float metallic_factor = 0.25f;
    float roughness_factor = 0.52f;
    UnitGlbTextureFormat texture_format = UnitGlbTextureFormat::PngRgba8;
};

struct GeneratedUnitAssetEntry {
    std::string slug;
    std::string logical_id;
    Sha256Digest sha256{};
    std::string sha256_hex;
    std::filesystem::path glb_path;
    std::uint64_t byte_size = 0;
    float target_flu_half_extents_m[3] = {0.0f, 0.0f, 0.0f};
    UnitGlbPivotMode pivot_mode = UnitGlbPivotMode::CenterOfMass;
};

struct GeneratedUnitAssetPackManifest {
    std::filesystem::path output_dir;
    std::filesystem::path manifest_sha256_path;
    std::filesystem::path catalog_index_toml_path;
    std::vector<GeneratedUnitAssetEntry> assets;
};

/// Build a single binary `.glb` payload in memory from declarative `spec` (`FIL-03` `noexcept` boundary).
OUR_UNIT_ASSET_GEN_API AbiStatus build_unit_glb_bytes_abi(
    const UnitGlbBuildSpec& spec,
    std::vector<std::uint8_t>& out_glb_bytes,
    std::string& out_error) noexcept;

/// Return the canonical multi-domain open-reference unit build specs (`scenarios/joint_sandbox_demo.toml`
/// + Air/Ground/Surface/Subsurface/Space/Civilian reference silhouettes).
OUR_UNIT_ASSET_GEN_API AbiStatus default_reference_unit_asset_specs_abi(
    std::vector<UnitGlbBuildSpec>& out_specs,
    std::string& out_error) noexcept;

/// Generate a content-addressed `.glb` asset directory (`<sha256_hex>.glb` + `manifest.sha256` + `catalog_index.toml`).
OUR_UNIT_ASSET_GEN_API AbiStatus generate_unit_asset_pack_abi(
    const std::string& output_dir_utf8,
    const std::vector<UnitGlbBuildSpec>& specs,
    GeneratedUnitAssetPackManifest& out_manifest,
    std::string& out_error) noexcept;

inline std::vector<std::uint8_t> build_unit_glb_bytes(const UnitGlbBuildSpec& spec) {
    std::vector<std::uint8_t> bytes;
    std::string err;
    throw_if_abi_error(build_unit_glb_bytes_abi(spec, bytes, err), err);
    return bytes;
}

inline std::vector<UnitGlbBuildSpec> default_reference_unit_asset_specs() {
    std::vector<UnitGlbBuildSpec> specs;
    std::string err;
    throw_if_abi_error(default_reference_unit_asset_specs_abi(specs, err), err);
    return specs;
}

inline GeneratedUnitAssetPackManifest generate_unit_asset_pack(
    const std::filesystem::path& output_dir,
    const std::vector<UnitGlbBuildSpec>& specs) {
    GeneratedUnitAssetPackManifest manifest;
    std::string err;
    throw_if_abi_error(generate_unit_asset_pack_abi(output_dir.string(), specs, manifest, err), err);
    return manifest;
}

inline GeneratedUnitAssetPackManifest generate_default_reference_unit_assets(
    const std::filesystem::path& output_dir) {
    return generate_unit_asset_pack(output_dir, default_reference_unit_asset_specs());
}

} // namespace our::viewport::tools
