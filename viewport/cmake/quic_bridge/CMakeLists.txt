# Scoped CMake subdirectory for `our_quic_net` (`2.1b.0`):
# Encapsulates `libngtcp2` + `libngtcp2_crypto_ossl` + `OpenSSL 3` + `libprotobuf` (`Abseil`)
# inside a symbol-isolated `SHARED` library with an explicit linker export allowlist
# (`our::viewport::*`), preventing any Abseil / OpenSSL / Protobuf symbol or header leakage
# into Google Filament (`our_viewport_core`) or `our_cesium_tiles`.

set(OUR_VIEWPORT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(OUR_REPO_ROOT "${OUR_VIEWPORT_ROOT}/..")
set(OUR_PROTO_DIR "${OUR_REPO_ROOT}/proto")
set(OUR_PROTO_FILE "${OUR_PROTO_DIR}/our_protocol.proto")

if(NOT EXISTS "${OUR_PROTO_FILE}")
    message(FATAL_ERROR "Canonical wire protocol schema missing at ${OUR_PROTO_FILE}")
endif()

find_program(OUR_PROTOC_EXECUTABLE NAMES protoc REQUIRED)
find_package(PkgConfig REQUIRED)

# On macOS Homebrew, `libngtcp2_crypto_ossl` links against `openssl@3` (keg-only) while a newer
# `openssl@4` formula may occupy default pkg-config paths. Prepend `openssl@3` pkgconfig directory
# within this directory scope so headers and dylibs match `libngtcp2_crypto_ossl` 100%.
set(_OUR_SAVED_PKG_CONFIG_PATH "$ENV{PKG_CONFIG_PATH}")
if(APPLE)
    foreach(_ossl3_prefix IN ITEMS "/opt/homebrew/opt/openssl@3" "/usr/local/opt/openssl@3")
        if(IS_DIRECTORY "${_ossl3_prefix}/lib/pkgconfig")
            if(_OUR_SAVED_PKG_CONFIG_PATH)
                set(ENV{PKG_CONFIG_PATH} "${_ossl3_prefix}/lib/pkgconfig:${_OUR_SAVED_PKG_CONFIG_PATH}")
            else()
                set(ENV{PKG_CONFIG_PATH} "${_ossl3_prefix}/lib/pkgconfig")
            endif()
            break()
        endif()
    endforeach()
endif()

pkg_check_modules(OUR_PROTOBUF REQUIRED IMPORTED_TARGET protobuf)
pkg_check_modules(OUR_NGTCP2 REQUIRED IMPORTED_TARGET libngtcp2)
pkg_check_modules(OUR_NGTCP2_OSSL REQUIRED IMPORTED_TARGET libngtcp2_crypto_ossl)
pkg_check_modules(OUR_OPENSSL3 REQUIRED IMPORTED_TARGET "openssl>=3.0" "openssl<4.0")

set(ENV{PKG_CONFIG_PATH} "${_OUR_SAVED_PKG_CONFIG_PATH}")

# 1. Build-time Protobuf C++ code generation (`our_protocol.proto` -> `our_protocol.pb.{h,cc}`)
set(OUR_PROTO_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated_proto")
file(MAKE_DIRECTORY "${OUR_PROTO_GEN_DIR}")
set(OUR_PROTO_GEN_H "${OUR_PROTO_GEN_DIR}/our_protocol.pb.h")
set(OUR_PROTO_GEN_CC "${OUR_PROTO_GEN_DIR}/our_protocol.pb.cc")

add_custom_command(
    OUTPUT "${OUR_PROTO_GEN_H}" "${OUR_PROTO_GEN_CC}"
    COMMAND "${OUR_PROTOC_EXECUTABLE}"
        -I "${OUR_PROTO_DIR}"
        "--cpp_out=${OUR_PROTO_GEN_DIR}"
        "${OUR_PROTO_FILE}"
    DEPENDS "${OUR_PROTO_FILE}"
    COMMENT "Generating C++20 Protobuf wire codecs from proto/our_protocol.proto"
    VERBATIM
)

add_library(our_wire_proto_obj OBJECT "${OUR_PROTO_GEN_CC}")
set_target_properties(our_wire_proto_obj PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    C_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON
)
target_include_directories(our_wire_proto_obj SYSTEM PRIVATE "${OUR_PROTO_GEN_DIR}")
target_link_libraries(our_wire_proto_obj PRIVATE PkgConfig::OUR_PROTOBUF)
if(MSVC)
    target_compile_options(our_wire_proto_obj PRIVATE /W0)
else()
    target_compile_options(our_wire_proto_obj PRIVATE -w)
endif()

# 2. Symbol-Isolated Dual-Channel QUIC Session Shared Library (`our_quic_net`)
add_library(our_quic_net SHARED
    "${OUR_VIEWPORT_ROOT}/app/src/quic_session_bridge.cpp"
    $<TARGET_OBJECTS:our_wire_proto_obj>
)
set_target_properties(our_quic_net PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    C_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON
)
target_include_directories(our_quic_net PUBLIC
    "${OUR_VIEWPORT_ROOT}/app/src"
)
target_include_directories(our_quic_net SYSTEM PRIVATE
    "${OUR_PROTO_GEN_DIR}"
)
target_link_libraries(our_quic_net PRIVATE
    PkgConfig::OUR_NGTCP2_OSSL
    PkgConfig::OUR_NGTCP2
    PkgConfig::OUR_OPENSSL3
    PkgConfig::OUR_PROTOBUF
)
if(UNIX AND NOT APPLE)
    find_package(Threads REQUIRED)
    target_link_libraries(our_quic_net PRIVATE Threads::Threads)
endif()

if(APPLE)
    target_link_options(our_quic_net PRIVATE
        "-Wl,-dead_strip"
        "-Wl,-exported_symbol,__ZN3our8viewport*"
        "-Wl,-exported_symbol,__ZNK3our8viewport*"
    )
elseif(UNIX)
    target_link_options(our_quic_net PRIVATE "-Wl,--exclude-libs,ALL" "-Wl,--gc-sections")
endif()

our_enable_strict_warnings(our_quic_net)
