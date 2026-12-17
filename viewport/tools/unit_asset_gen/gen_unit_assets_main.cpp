#include "unit_asset_generator.hpp"

#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
    try {
        std::filesystem::path output_dir = "offline_unit_assets";
        for (int i = 1; i < argc; ++i) {
            const std::string_view arg(argv[i]);
            if (arg == "--output-dir" && i + 1 < argc) {
                output_dir = argv[++i];
            } else if (arg == "--help" || arg == "-h") {
                std::cout << "Usage: our-gen-unit-assets [--output-dir <dir>]\n";
                return EXIT_SUCCESS;
            } else {
                std::cerr << "Unknown argument: " << arg << "\n";
                return EXIT_FAILURE;
            }
        }

        const auto manifest = our::viewport::tools::generate_default_reference_unit_assets(output_dir);
        std::cout << "[our-gen-unit-assets] Wrote " << manifest.assets.size()
                  << " content-addressed PBR .glb unit assets -> " << manifest.output_dir.string()
                  << " (manifest: " << manifest.manifest_sha256_path.filename().string() << ")\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& ex) {
        std::cerr << "[our-gen-unit-assets] FATAL: " << ex.what() << "\n";
        return EXIT_FAILURE;
    }
}
