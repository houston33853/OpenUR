cmake_minimum_required(VERSION 3.25)

project(
    our_viewport
    VERSION 0.1.0
    DESCRIPTION "M6: OUR C++20 3D Planetary & Tactical Presentation Viewport (Google Filament + Cesium Native + RmlUi)"
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)
enable_testing()

# Share downloaded third-party SDK archives across debug/release builds under viewport/build/_deps
# so switching presets never re-downloads Filament, FreeType, or RmlUi.
set(FETCHCONTENT_BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/build/_deps" CACHE PATH "Shared FetchContent cache")

# ------------------------------------------------------------------------------
# 1. Official Prebuilt Google Filament v1.81.1 SDK (Apache-2.0, SHA-256 pinned)
# ------------------------------------------------------------------------------
set(OUR_FILAMENT_VERSION "v1.81.1")

if(APPLE)
    set(OUR_FILAMENT_URL "https://github.com/google/filament/releases/download/${OUR_FILAMENT_VERSION}/filament-${OUR_FILAMENT_VERSION}-mac.tgz")
    set(OUR_FILAMENT_SHA256 "606a4f45570df34953a808c19bbe865fd55f12b29acc83e4ec8a7c57222ba2e6")
    set(OUR_FILAMENT_LIB_SUBDIR "lib/${CMAKE_SYSTEM_PROCESSOR}")
elseif(UNIX)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
        set(OUR_FILAMENT_URL "https://github.com/google/filament/releases/download/${OUR_FILAMENT_VERSION}/filament-${OUR_FILAMENT_VERSION}-arm-linux.tgz")
        set(OUR_FILAMENT_SHA256 "f0dcfb894d41a0f35e5ca8f7c3b06c8106260755a3cfcfd7011d04c1698f9c52")
        set(OUR_FILAMENT_LIB_SUBDIR "lib/aarch64")
    else()
        set(OUR_FILAMENT_URL "https://github.com/google/filament/releases/download/${OUR_FILAMENT_VERSION}/filament-${OUR_FILAMENT_VERSION}-linux.tgz")
        set(OUR_FILAMENT_SHA256 "1ef1d493f43a992d7d3540dbc1974f50df8d17359850f12393e96d1ad4cefc1e")
        set(OUR_FILAMENT_LIB_SUBDIR "lib/x86_64")
    endif()
elseif(WIN32)
    set(OUR_FILAMENT_URL "https://github.com/google/filament/releases/download/${OUR_FILAMENT_VERSION}/filament-${OUR_FILAMENT_VERSION}-windows.tgz")
    set(OUR_FILAMENT_SHA256 "2de96a60bf21ef348e300494a330b11dfb3d24c160140839bce9db6d926d720b")
    if(CMAKE_BUILD_TYPE STREQUAL "Debug")
        set(OUR_FILAMENT_LIB_SUBDIR "lib/x86_64/mdd")
    else()
        set(OUR_FILAMENT_LIB_SUBDIR "lib/x86_64/md")
    endif()
else()
    message(FATAL_ERROR "Unsupported target OS for Google Filament SDK")
endif()

FetchContent_Declare(
    filament_sdk
    URL "${OUR_FILAMENT_URL}"
    URL_HASH "SHA256=${OUR_FILAMENT_SHA256}"
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(filament_sdk)

set(OUR_FILAMENT_ROOT "${filament_sdk_SOURCE_DIR}")
set(OUR_FILAMENT_INC_DIR "${OUR_FILAMENT_ROOT}/include")
set(OUR_FILAMENT_LIB_DIR "${OUR_FILAMENT_ROOT}/${OUR_FILAMENT_LIB_SUBDIR}")
if(WIN32)
    set(OUR_MATC_EXECUTABLE "${OUR_FILAMENT_ROOT}/bin/matc.exe")
else()
    set(OUR_MATC_EXECUTABLE "${OUR_FILAMENT_ROOT}/bin/matc")
endif()

if(NOT EXISTS "${OUR_MATC_EXECUTABLE}")
    message(FATAL_ERROR "Filament matc compiler missing at ${OUR_MATC_EXECUTABLE}")
endif()
if(NOT IS_DIRECTORY "${OUR_FILAMENT_LIB_DIR}")
    message(FATAL_ERROR "Filament library directory missing at ${OUR_FILAMENT_LIB_DIR} (arch=${CMAKE_SYSTEM_PROCESSOR})")
endif()

add_library(our_filament_sdk INTERFACE)
target_include_directories(our_filament_sdk SYSTEM INTERFACE "${OUR_FILAMENT_INC_DIR}")

set(OUR_FILAMENT_STATIC_NAMES
    filament
    backend
    bluegl
    bluevk
    filabridge
    filaflat
    utils
    geometry
    smol-v
    ibl
    abseil
    zstd
)
if(WIN32 AND CMAKE_BUILD_TYPE STREQUAL "Debug")
    list(APPEND OUR_FILAMENT_STATIC_NAMES matdbg)
endif()

foreach(lib_name IN LISTS OUR_FILAMENT_STATIC_NAMES)
    if(WIN32)
        set(lib_file "${OUR_FILAMENT_LIB_DIR}/${lib_name}.lib")
    else()
        set(lib_file "${OUR_FILAMENT_LIB_DIR}/lib${lib_name}.a")
    endif()
    if(NOT EXISTS "${lib_file}")
        message(FATAL_ERROR "Required Filament static archive missing: ${lib_file}")
    endif()
    target_link_libraries(our_filament_sdk INTERFACE "${lib_file}")
endforeach()

if(APPLE)
    target_link_libraries(our_filament_sdk INTERFACE
        "-framework Cocoa"
        "-framework Metal"
        "-framework CoreVideo"
        "-framework QuartzCore"
        "-framework IOKit"
    )
elseif(UNIX)
    find_package(Threads REQUIRED)
    target_link_libraries(our_filament_sdk INTERFACE Threads::Threads ${CMAKE_DL_LIBS})
elseif(WIN32)
    target_link_libraries(our_filament_sdk INTERFACE gdi32 user32 opengl32 shlwapi)
endif()

# ------------------------------------------------------------------------------
# 2. Vanilla FreeType 2.13.3 + RmlUi 6.2 (MIT, SHA-256 pinned, zero upstream modifications)
# ------------------------------------------------------------------------------
set(BUILD_SHARED_LIBS OFF CACHE BOOL "Static-link FreeType and RmlUi into viewport" FORCE)

set(FT_DISABLE_ZLIB ON CACHE BOOL "" FORCE)
set(FT_DISABLE_BZIP2 ON CACHE BOOL "" FORCE)
set(FT_DISABLE_PNG ON CACHE BOOL "" FORCE)
set(FT_DISABLE_HARFBUZZ ON CACHE BOOL "" FORCE)
set(FT_DISABLE_BROTLI ON CACHE BOOL "" FORCE)

FetchContent_Declare(
    freetype_src
    URL "https://download.savannah.gnu.org/releases/freetype/freetype-2.13.3.tar.gz"
    URL_HASH "SHA256=5c3a8e78f7b24c20b25b54ee575d6daa40007a5f4eea2845861c3409b3021747"
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(freetype_src)
if(NOT TARGET Freetype::Freetype)
    add_library(Freetype::Freetype ALIAS freetype)
endif()
set(FREETYPE_INCLUDE_DIRS "${freetype_src_SOURCE_DIR}/include" CACHE PATH "" FORCE)
set(FREETYPE_LIBRARY freetype CACHE STRING "" FORCE)
set(FREETYPE_FOUND TRUE CACHE BOOL "" FORCE)

set(RMLUI_SAMPLES OFF CACHE BOOL "" FORCE)
set(RMLUI_FONT_ENGINE "freetype" CACHE STRING "" FORCE)
set(RMLUI_COMPILER_OPTIONS OFF CACHE BOOL "" FORCE)
set(RMLUI_WARNINGS_AS_ERRORS OFF CACHE BOOL "" FORCE)
set(RMLUI_PRECOMPILED_HEADERS OFF CACHE BOOL "" FORCE)
set(RMLUI_MATRIX_ROW_MAJOR OFF CACHE BOOL "" FORCE)
set(RMLUI_THIRDPARTY_CONTAINERS ON CACHE BOOL "" FORCE)

FetchContent_Declare(
    rmlui_src
    URL "https://github.com/mikke89/RmlUi/archive/refs/tags/6.2.tar.gz"
    URL_HASH "SHA256=814c3ff7b9666280338d8f0dda85979f5daf028d01c85fc8975431d1e2fd8e8b"
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(rmlui_src)

foreach(_ext_target IN ITEMS freetype rmlui_core rmlui_debugger)
    if(TARGET ${_ext_target})
        if(MSVC)
            target_compile_options(${_ext_target} PRIVATE /W0)
        else()
            target_compile_options(${_ext_target} PRIVATE -w)
        endif()
    endif()
endforeach()

# ------------------------------------------------------------------------------
# 3. SDL2 Native Windowing Discovery (Metal / Vulkan native surface creation)
# ------------------------------------------------------------------------------
find_package(SDL2 CONFIG QUIET)
if(TARGET SDL2::SDL2)
    set(OUR_SDL2_TARGET SDL2::SDL2)
else()
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(OUR_SDL2 REQUIRED IMPORTED_TARGET sdl2)
    set(OUR_SDL2_TARGET PkgConfig::OUR_SDL2)
endif()

# Compile vanilla upstream RmlUi SDL2 platform adapter directly (zero upstream patches).
add_library(our_rmlui_platform_sdl STATIC
    "${rmlui_src_SOURCE_DIR}/Backends/RmlUi_Platform_SDL.cpp"
)
target_include_directories(our_rmlui_platform_sdl SYSTEM PUBLIC
    "${rmlui_src_SOURCE_DIR}/Backends"
)
target_compile_definitions(our_rmlui_platform_sdl PUBLIC
    RMLUI_STATIC_LIB
    RMLUI_SDL_VERSION_MAJOR=2
)
target_link_libraries(our_rmlui_platform_sdl PUBLIC
    rmlui_core
    ${OUR_SDL2_TARGET}
)
if(MSVC)
    target_compile_options(our_rmlui_platform_sdl PRIVATE /W0)
else()
    target_compile_options(our_rmlui_platform_sdl PRIVATE -w)
endif()

# ------------------------------------------------------------------------------
# 4. Build-Time Filament Material Compilation (.mat -> .filamat via matc)
# ------------------------------------------------------------------------------
set(OUR_COMPILED_MATERIAL_DIR "${CMAKE_CURRENT_BINARY_DIR}/materials")
file(MAKE_DIRECTORY "${OUR_COMPILED_MATERIAL_DIR}")

function(our_compile_material MAT_SRC_REL OUT_VAR)
    get_filename_component(mat_name "${MAT_SRC_REL}" NAME_WE)
    set(src_path "${CMAKE_CURRENT_SOURCE_DIR}/${MAT_SRC_REL}")
    set(out_path "${OUR_COMPILED_MATERIAL_DIR}/${mat_name}.filamat")
    add_custom_command(
        OUTPUT "${out_path}"
        COMMAND "${OUR_MATC_EXECUTABLE}"
            --platform all
            --api vulkan
            --api metal
            --api opengl
            -o "${out_path}"
            "${src_path}"
        DEPENDS "${src_path}"
        COMMENT "Compiling cross-platform Filament material ${mat_name}.mat -> ${mat_name}.filamat (Vulkan + Metal + OpenGL)"
        VERBATIM
    )
    set(${OUT_VAR} "${out_path}" PARENT_SCOPE)
endfunction()

our_compile_material("app/materials/pbr_standard.mat" OUR_MAT_PBR_STANDARD)
our_compile_material("app/materials/pbr_globe_tile.mat" OUR_MAT_PBR_GLOBE_TILE)
our_compile_material("app/materials/ui_rmlui.mat" OUR_MAT_UI_RMLUI)

add_custom_target(our_viewport_materials DEPENDS
    "${OUR_MAT_PBR_STANDARD}"
    "${OUR_MAT_PBR_GLOBE_TILE}"
    "${OUR_MAT_UI_RMLUI}"
)

# ------------------------------------------------------------------------------
# 5. Core Viewport Library + Cesium 3D Tiles 1.1 Bridge + Executable + CTests
# ------------------------------------------------------------------------------
function(our_enable_strict_warnings TARGET_NAME)
    if(MSVC)
        target_compile_options(${TARGET_NAME} PRIVATE /W4 /WX /permissive-)
    else()
        target_compile_options(${TARGET_NAME} PRIVATE
            -Wall
            -Wextra
            -Wpedantic
            -Werror=return-type
            -Werror=unused-result
            -Wno-gnu-zero-variadic-macro-arguments
        )
    endif()
endfunction()

add_subdirectory(cmake/cesium_bridge)
add_subdirectory(cmake/quic_bridge)

set(OUR_OFFLINE_EARTH_DIR "${CMAKE_CURRENT_BINARY_DIR}/offline_earth_3dtiles")
set(OUR_OFFLINE_EARTH_TILESET_JSON "${OUR_OFFLINE_EARTH_DIR}/tileset.json")
add_custom_command(
    OUTPUT "${OUR_OFFLINE_EARTH_TILESET_JSON}"
    COMMAND our-gen-wgs84-tileset --output-dir "${OUR_OFFLINE_EARTH_DIR}"
    DEPENDS our-gen-wgs84-tileset
    COMMENT "Generating default offline WGS84 OGC 3D Tiles 1.1 planetary dataset -> ${OUR_OFFLINE_EARTH_TILESET_JSON}"
    VERBATIM
)
add_custom_target(our_default_offline_earth_tileset DEPENDS "${OUR_OFFLINE_EARTH_TILESET_JSON}")

set(OUR_OFFLINE_UNIT_ASSETS_DIR "${CMAKE_CURRENT_BINARY_DIR}/offline_unit_assets")
set(OUR_OFFLINE_UNIT_ASSETS_MANIFEST "${OUR_OFFLINE_UNIT_ASSETS_DIR}/manifest.sha256")
add_custom_command(
    OUTPUT "${OUR_OFFLINE_UNIT_ASSETS_MANIFEST}"
    COMMAND our-gen-unit-assets --output-dir "${OUR_OFFLINE_UNIT_ASSETS_DIR}"
    DEPENDS our-gen-unit-assets
    COMMENT "Generating default offline content-addressed PBR .glb unit asset pack -> ${OUR_OFFLINE_UNIT_ASSETS_MANIFEST}"
    VERBATIM
)
add_custom_target(our_default_offline_unit_assets DEPENDS "${OUR_OFFLINE_UNIT_ASSETS_MANIFEST}")

add_library(our_viewport_core STATIC
    app/src/filament_context.cpp
    app/src/filament_mesh_packer.cpp
    app/src/quality_preset.cpp
    app/src/pbr_showcase_scene.cpp
    app/src/planetary_globe_scene.cpp
    app/src/dynamic_entity_layer.cpp
    app/src/viewport_session_state.cpp
    app/src/viewport_network_coordinator.cpp
    app/src/viewport_hud_controller.cpp
    app/src/rmlui_filament_bridge.cpp
    app/src/native_window_sdl.cpp
)
add_dependencies(our_viewport_core our_viewport_materials)
target_include_directories(our_viewport_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/app/src")
target_compile_definitions(our_viewport_core PUBLIC
    RMLUI_STATIC_LIB
    RMLUI_SDL_VERSION_MAJOR=2
    OUR_WORKSPACE_ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/.."
    OUR_DEFAULT_MATERIAL_DIR="${OUR_COMPILED_MATERIAL_DIR}"
    OUR_DEFAULT_UI_DIR="${CMAKE_CURRENT_SOURCE_DIR}/app/ui"
    OUR_DEFAULT_TILESET_JSON="${OUR_OFFLINE_EARTH_TILESET_JSON}"
    OUR_DEFAULT_UNIT_ASSETS_DIR="${OUR_OFFLINE_UNIT_ASSETS_DIR}"
    OUR_DEFAULT_ASSET_CACHE_DIR="${CMAKE_CURRENT_BINARY_DIR}/m5_unit_asset_cache"
)
target_link_libraries(our_viewport_core PUBLIC
    our_filament_sdk
    our_cesium_tiles
    our_quic_net
    rmlui_core
    rmlui_debugger
    our_rmlui_platform_sdl
    ${OUR_SDL2_TARGET}
)
our_enable_strict_warnings(our_viewport_core)

add_executable(our-viewport app/src/main.cpp)
add_dependencies(our-viewport our_default_offline_earth_tileset our_default_offline_unit_assets)
target_link_libraries(our-viewport PRIVATE our_viewport_core)
our_enable_strict_warnings(our-viewport)

add_executable(our_viewport_headless_pbr_test app/tests/headless_pbr_smoke_test.cpp)
target_link_libraries(our_viewport_headless_pbr_test PRIVATE our_viewport_core)
our_enable_strict_warnings(our_viewport_headless_pbr_test)

add_test(
    NAME headless_pbr_smoke_test
    COMMAND our_viewport_headless_pbr_test
)

add_executable(our_viewport_instanced_csm_test app/tests/instanced_csm_quality_test.cpp)
target_link_libraries(our_viewport_instanced_csm_test PRIVATE our_viewport_core)
our_enable_strict_warnings(our_viewport_instanced_csm_test)

add_test(
    NAME instanced_csm_quality_test
    COMMAND our_viewport_instanced_csm_test
)

add_executable(our_viewport_cesium_globe_test app/tests/cesium_globe_tiles_test.cpp)
target_link_libraries(our_viewport_cesium_globe_test PRIVATE
    our_viewport_core
    our_wgs84_tileset_gen
)
our_enable_strict_warnings(our_viewport_cesium_globe_test)

add_test(
    NAME cesium_globe_tiles_test
    COMMAND our_viewport_cesium_globe_test
)

add_executable(our_viewport_quic_bridge_test app/tests/quic_dual_channel_bridge_test.cpp)
target_link_libraries(our_viewport_quic_bridge_test PRIVATE our_viewport_core)
target_compile_definitions(our_viewport_quic_bridge_test PRIVATE
    OUR_QUIC_NET_LIB_PATH="$<TARGET_FILE:our_quic_net>"
)
our_enable_strict_warnings(our_viewport_quic_bridge_test)

add_test(
    NAME quic_dual_channel_bridge_test
    COMMAND our_viewport_quic_bridge_test
)

add_executable(our_viewport_floating_origin_test app/tests/floating_origin_viewport_test.cpp)
target_link_libraries(our_viewport_floating_origin_test PRIVATE
    our_viewport_core
    our_wgs84_tileset_gen
)
our_enable_strict_warnings(our_viewport_floating_origin_test)

add_test(
    NAME floating_origin_viewport_test
    COMMAND our_viewport_floating_origin_test
)

add_executable(our_viewport_unit_asset_cache_test app/tests/unit_asset_cache_lru_test.cpp)
target_link_libraries(our_viewport_unit_asset_cache_test PRIVATE
    our_viewport_core
    our_unit_asset_gen
)
target_compile_definitions(our_viewport_unit_asset_cache_test PRIVATE
    OUR_CESIUM_TILES_LIB_PATH="$<TARGET_FILE:our_cesium_tiles>"
    OUR_UNIT_ASSET_GEN_LIB_PATH="$<TARGET_FILE:our_unit_asset_gen>"
)
our_enable_strict_warnings(our_viewport_unit_asset_cache_test)

add_test(
    NAME unit_asset_cache_lru_test
    COMMAND our_viewport_unit_asset_cache_test
)

add_executable(our_viewport_m5_range_stream_test app/tests/m5_http_range_stream_test.cpp)
target_link_libraries(our_viewport_m5_range_stream_test PRIVATE
    our_viewport_core
    our_unit_asset_gen
)
target_compile_definitions(our_viewport_m5_range_stream_test PRIVATE
    OUR_CESIUM_TILES_LIB_PATH="$<TARGET_FILE:our_cesium_tiles>"
)
our_enable_strict_warnings(our_viewport_m5_range_stream_test)

add_test(
    NAME m5_http_range_stream_test
    COMMAND our_viewport_m5_range_stream_test
)

add_executable(our_viewport_m5_lod_chaos_test app/tests/m5_asset_lod_chaos_test.cpp)
target_link_libraries(our_viewport_m5_lod_chaos_test PRIVATE
    our_viewport_core
    our_unit_asset_gen
    our_wgs84_tileset_gen
)
our_enable_strict_warnings(our_viewport_m5_lod_chaos_test)

add_test(
    NAME m5_asset_lod_chaos_test
    COMMAND our_viewport_m5_lod_chaos_test
)

add_executable(our_viewport_live_e2e_test app/tests/viewport_live_session_e2e_test.cpp)
add_dependencies(our_viewport_live_e2e_test our_default_offline_unit_assets)
target_link_libraries(our_viewport_live_e2e_test PRIVATE
    our_viewport_core
    our_wgs84_tileset_gen
)
our_enable_strict_warnings(our_viewport_live_e2e_test)

add_test(
    NAME viewport_live_session_e2e_test
    COMMAND our_viewport_live_e2e_test
)
