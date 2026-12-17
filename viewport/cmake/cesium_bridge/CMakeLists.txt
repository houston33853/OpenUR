# Scoped CMake subdirectory for `Cesium Native v0.67.0` consumers (`2.1a.2`).
# Keeps `CMAKE_PREFIX_PATH` (vcpkg + cesium-native imported targets) strictly isolated
# to this directory scope so vcpkg headers/targets never leak into Google Filament targets.

set(OUR_VIEWPORT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(OUR_CESIUM_INSTALL_DIR "${OUR_VIEWPORT_ROOT}/build/_cesium/install")
set(OUR_CESIUM_VCPKG_COMMIT "56bb2411609227288b70117ead2c47585ba07713")

if(APPLE)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm64|aarch64)$")
        set(OUR_CESIUM_TRIPLET "arm64-osx")
    else()
        set(OUR_CESIUM_TRIPLET "x64-osx")
    endif()
elseif(UNIX)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm64|aarch64)$")
        set(OUR_CESIUM_TRIPLET "arm64-linux")
    else()
        set(OUR_CESIUM_TRIPLET "x64-linux")
    endif()
elseif(WIN32)
    set(OUR_CESIUM_TRIPLET "x64-windows-static-md")
else()
    message(FATAL_ERROR "Unsupported host platform for Cesium Native bridge")
endif()

if(NOT EXISTS "${OUR_CESIUM_INSTALL_DIR}/lib/libCesium3DTilesSelection.a" AND NOT WIN32)
    message(STATUS "Bootstrapping vanilla Cesium Native v0.67.0 prefix via bootstrap_cesium_native.sh...")
    execute_process(
        COMMAND "${OUR_VIEWPORT_ROOT}/cmake/bootstrap_cesium_native.sh"
        RESULT_VARIABLE _cesium_boot_rc
    )
    if(NOT _cesium_boot_rc EQUAL 0)
        message(FATAL_ERROR "bootstrap_cesium_native.sh failed with exit code ${_cesium_boot_rc}")
    endif()
endif()

set(OUR_CESIUM_VCPKG_INSTALLED "${OUR_VIEWPORT_ROOT}/build/_ezvcpkg/${OUR_CESIUM_VCPKG_COMMIT}/installed/${OUR_CESIUM_TRIPLET}")

list(PREPEND CMAKE_PREFIX_PATH
    "${OUR_CESIUM_INSTALL_DIR}"
    "${OUR_CESIUM_VCPKG_INSTALLED}"
    "${OUR_CESIUM_VCPKG_INSTALLED}/share/s2"
    "${OUR_CESIUM_VCPKG_INSTALLED}/share"
)

find_package(cesium-native CONFIG REQUIRED)

# 1. Production Symbol-Isolated Shared Bridge (`our_cesium_tiles`)
add_library(our_cesium_tiles SHARED
    "${OUR_VIEWPORT_ROOT}/app/src/cesium_tiles_bridge.cpp"
    "${OUR_VIEWPORT_ROOT}/app/src/disk_asset_lru_cache.cpp"
    "${OUR_VIEWPORT_ROOT}/app/src/unit_asset_stream_bridge.cpp"
)
set_target_properties(our_cesium_tiles PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    C_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON
)
target_include_directories(our_cesium_tiles
    PUBLIC
        "${OUR_VIEWPORT_ROOT}/app/src"
    SYSTEM PRIVATE
        "${OUR_CESIUM_INSTALL_DIR}/include"
        "${OUR_CESIUM_VCPKG_INSTALLED}/include"
)
target_link_libraries(our_cesium_tiles PRIVATE
    Cesium3DTilesSelection
    CesiumCurl
    CURL::libcurl
)
if(APPLE)
    target_link_options(our_cesium_tiles PRIVATE
        "-Wl,-dead_strip"
        "-Wl,-exported_symbol,__ZN3our8viewport*"
        "-Wl,-exported_symbol,__ZNK3our8viewport*"
    )
elseif(UNIX)
    target_link_options(our_cesium_tiles PRIVATE "-Wl,--exclude-libs,ALL" "-Wl,--gc-sections")
endif()
our_enable_strict_warnings(our_cesium_tiles)

# 2. Standalone Offline WGS84 `OGC 3D Tiles 1.1` Asset Generator Shared Library & CLI Tool
#    (Zero linkage into `our_viewport_core` or `our-viewport` product runtime!)
add_library(our_wgs84_tileset_gen SHARED
    "${OUR_VIEWPORT_ROOT}/tools/wgs84_tileset_generator.cpp"
)
set_target_properties(our_wgs84_tileset_gen PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    C_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON
)
target_include_directories(our_wgs84_tileset_gen
    PUBLIC "${OUR_VIEWPORT_ROOT}/tools"
    SYSTEM PRIVATE "${OUR_CESIUM_INSTALL_DIR}/include" "${OUR_CESIUM_VCPKG_INSTALLED}/include"
)
target_link_libraries(our_wgs84_tileset_gen PRIVATE
    CesiumGeospatial
    CesiumGltfWriter
)
if(APPLE)
    target_link_options(our_wgs84_tileset_gen PRIVATE
        "-Wl,-dead_strip"
        "-Wl,-exported_symbol,__ZN3our8viewport*"
        "-Wl,-exported_symbol,__ZNK3our8viewport*"
    )
elseif(UNIX)
    target_link_options(our_wgs84_tileset_gen PRIVATE "-Wl,--exclude-libs,ALL" "-Wl,--gc-sections")
endif()
our_enable_strict_warnings(our_wgs84_tileset_gen)

add_executable(our-gen-wgs84-tileset
    "${OUR_VIEWPORT_ROOT}/tools/gen_wgs84_tileset_main.cpp"
)
target_link_libraries(our-gen-wgs84-tileset PRIVATE our_wgs84_tileset_gen)
our_enable_strict_warnings(our-gen-wgs84-tileset)

# 3. Standalone Offline PBR `glTF 2.0` (`.glb`) Tactical Unit Asset Generator (`2.1b.2a`)
#    (Physically outside `our_viewport_core` / `our-viewport` product runtime so zero synthetic
#    unit meshes exist inside product rendering code; exports strictly `noexcept` `FIL-03` symbols.)
add_library(our_unit_asset_gen SHARED
    "${OUR_VIEWPORT_ROOT}/tools/unit_asset_gen/unit_asset_generator.cpp"
)
set_target_properties(our_unit_asset_gen PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    C_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON
)
target_include_directories(our_unit_asset_gen
    PUBLIC
        "${OUR_VIEWPORT_ROOT}/tools/unit_asset_gen"
        "${OUR_VIEWPORT_ROOT}/app/src"
    SYSTEM PRIVATE
        "${OUR_CESIUM_INSTALL_DIR}/include"
        "${OUR_CESIUM_VCPKG_INSTALLED}/include"
)
target_link_libraries(our_unit_asset_gen PRIVATE
    CesiumGltfWriter
)
if(APPLE)
    target_link_options(our_unit_asset_gen PRIVATE
        "-Wl,-dead_strip"
        "-Wl,-exported_symbol,__ZN3our8viewport*"
        "-Wl,-exported_symbol,__ZNK3our8viewport*"
    )
elseif(UNIX)
    target_link_options(our_unit_asset_gen PRIVATE "-Wl,--exclude-libs,ALL" "-Wl,--gc-sections")
endif()
our_enable_strict_warnings(our_unit_asset_gen)

add_executable(our-gen-unit-assets
    "${OUR_VIEWPORT_ROOT}/tools/unit_asset_gen/gen_unit_assets_main.cpp"
)
target_link_libraries(our-gen-unit-assets PRIVATE our_unit_asset_gen)
our_enable_strict_warnings(our-gen-unit-assets)
