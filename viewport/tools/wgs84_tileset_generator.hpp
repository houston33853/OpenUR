#pragma once

// Standalone offline OGC `3D Tiles 1.1` WGS84 planetary dataset generator (`2.1a.2`).
// Kept strictly outside `our_viewport_core` / `our_cesium_tiles` product runtime so offline
// previews and automated tests consume genuine external `tileset.json` + `.glb` assets with
// zero synthetic test-data intrusion into product rendering code.

#include <cstdint>
#include <filesystem>
#include <string>

#if defined(_WIN32)
    #if defined(OUR_WGS84_GEN_EXPORTS)
        #define OUR_WGS84_GEN_API __declspec(dllexport)
    #else
        #define OUR_WGS84_GEN_API __declspec(dllimport)
    #endif
#else
    #define OUR_WGS84_GEN_API __attribute__((visibility("default")))
#endif

namespace our::viewport::tools {

struct GeneratedTilesetManifest {
    std::filesystem::path tileset_json_path;
    std::string file_url;
    std::uint32_t glb_tile_count = 0;
};

/// Generate a multi-LOD (`LOD0` octants -> `LOD1` quadrants -> `LOD2` regional tiles) OGC `3D Tiles 1.1`
/// WGS84 ellipsoid dataset (`tileset.json` + binary `.glb` meshes with embedded PNG PBR baseColor textures
/// and inter-LOD terrain skirts) into `output_dir`.
OUR_WGS84_GEN_API GeneratedTilesetManifest generate_wgs84_globe_tileset(const std::filesystem::path& output_dir);

} // namespace our::viewport::tools
