#include "wgs84_tileset_generator.hpp"

#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
    try {
        std::filesystem::path output_dir = "offline_earth_3dtiles";
        for (int i = 1; i < argc; ++i) {
            const std::string_view arg(argv[i]);
            if (arg == "--output-dir" && i + 1 < argc) {
                output_dir = argv[++i];
            } else if (arg == "--help" || arg == "-h") {
                std::cout << "Usage: our-gen-wgs84-tileset [--output-dir <dir>]\n";
                return EXIT_SUCCESS;
            } else {
                std::cerr << "Unknown argument: " << arg << "\n";
                return EXIT_FAILURE;
            }
        }

        const auto manifest = our::viewport::tools::generate_wgs84_globe_tileset(output_dir);
        std::cout << "[our-gen-wgs84-tileset] Wrote OGC 3D Tiles 1.1 dataset ("
                  << manifest.glb_tile_count << " GLB tiles) -> " << manifest.file_url << "\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& ex) {
        std::cerr << "[our-gen-wgs84-tileset] FATAL: " << ex.what() << "\n";
        return EXIT_FAILURE;
    }
}
