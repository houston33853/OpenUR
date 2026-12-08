#!/usr/bin/env bash
# Idempotent bootstrapper for vanilla Cesium Native v0.67.0 (Apache-2.0).
# Builds Cesium Native + its exact pinned vcpkg dependencies with -fPIC and hidden
# symbol visibility into viewport/build/_cesium/install so our_cesium_tiles can
# encapsulate Cesium Native inside a symbol-isolated shared library without any
# Abseil/Zstd/Draco/STB ODR collision against Google Filament.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VIEWPORT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

CESIUM_TAG="v0.67.0"
VCPKG_COMMIT="56bb2411609227288b70117ead2c47585ba07713"

CESIUM_ROOT="${VIEWPORT_DIR}/build/_cesium"
CESIUM_SRC="${CESIUM_ROOT}/cesium-native"
CESIUM_BUILD="${CESIUM_ROOT}/build-rel"
CESIUM_INSTALL="${CESIUM_ROOT}/install"
VCPKG_DIR="${VIEWPORT_DIR}/build/_ezvcpkg/${VCPKG_COMMIT}"

if [[ "${1:-}" != "--force" && -f "${CESIUM_INSTALL}/lib/libCesium3DTilesSelection.a" ]]; then
    echo "[bootstrap_cesium_native] Cached Cesium Native ${CESIUM_TAG} already present at ${CESIUM_INSTALL}"
    exit 0
fi

UNAME_S="$(uname -s)"
UNAME_M="$(uname -m)"
case "${UNAME_S}-${UNAME_M}" in
    Darwin-arm64)   TRIPLET="arm64-osx" ;;
    Darwin-x86_64)  TRIPLET="x64-osx" ;;
    Linux-x86_64)   TRIPLET="x64-linux" ;;
    Linux-aarch64|Linux-arm64) TRIPLET="arm64-linux" ;;
    *)
        echo "[bootstrap_cesium_native] Unsupported host ${UNAME_S}-${UNAME_M}" >&2
        exit 1
        ;;
esac

mkdir -p "${CESIUM_ROOT}" "${VIEWPORT_DIR}/build/_ezvcpkg"

# 1. Clone vanilla CesiumGS/cesium-native at pinned tag if not already cached
if [[ ! -f "${CESIUM_SRC}/CMakeLists.txt" ]]; then
    echo "[bootstrap_cesium_native] Cloning CesiumGS/cesium-native ${CESIUM_TAG}..."
    git clone --depth 1 --branch "${CESIUM_TAG}" --recurse-submodules --shallow-submodules \
        https://github.com/CesiumGS/cesium-native.git "${CESIUM_SRC}"
fi

# 2. Fetch & bootstrap exact pinned microsoft/vcpkg commit required by cesium-native v0.67.0
if [[ ! -x "${VCPKG_DIR}/vcpkg" ]]; then
    echo "[bootstrap_cesium_native] Bootstrapping microsoft/vcpkg @ ${VCPKG_COMMIT}..."
    mkdir -p "${VCPKG_DIR}"
    if [[ ! -f "${VCPKG_DIR}/bootstrap-vcpkg.sh" ]]; then
        git -C "${VCPKG_DIR}" init -q
        git -C "${VCPKG_DIR}" remote add origin https://github.com/microsoft/vcpkg.git 2>/dev/null || true
        git -C "${VCPKG_DIR}" fetch --depth 1 origin "${VCPKG_COMMIT}"
        git -C "${VCPKG_DIR}" checkout -q FETCH_HEAD
    fi
    "${VCPKG_DIR}/bootstrap-vcpkg.sh" -disableMetrics
fi

# Route vcpkg downloads through system curl when available so proxy & custom CA bundles
# (CURL_CA_BUNDLE / SSL_CERT_FILE) work identically across developer & CI environments.
if [[ -x "/usr/bin/curl" ]]; then
    export X_VCPKG_ASSET_SOURCES="x-script,/usr/bin/curl -fsSL -o {dst} {url};x-block-origin"
elif command -v curl >/dev/null 2>&1; then
    CURL_BIN="$(command -v curl)"
    export X_VCPKG_ASSET_SOURCES="x-script,${CURL_BIN} -fsSL -o {dst} {url};x-block-origin"
fi
export VCPKG_KEEP_ENV_VARS="CURL_CA_BUNDLE;SSL_CERT_FILE;GIT_SSL_CAINFO;HTTP_PROXY;HTTPS_PROXY;http_proxy;https_proxy"

OVERLAY_PORTS="${CESIUM_SRC}/extern/vcpkg/ports"
OVERLAY_TRIPLETS="${SCRIPT_DIR}/vcpkg-triplets"

PACKAGES=(
    asyncplusplus expected-lite fmt glm rapidjson spdlog stb ada-url
    abseil draco "ktx[core]" modp-base64 meshoptimizer openssl s2geometry
    sqlite3 tinyxml2 libwebp zlib-ng picosha2 earcut-hpp libmorton zstd
    blend2d asmjit curl libjpeg-turbo "cpp-httplib[core]" doctest
)

echo "[bootstrap_cesium_native] Installing vcpkg dependencies (${TRIPLET}, release-only, -fPIC, hidden visibility)..."
"${VCPKG_DIR}/vcpkg" install \
    --triplet "${TRIPLET}" \
    --overlay-ports="${OVERLAY_PORTS}" \
    --overlay-triplets="${OVERLAY_TRIPLETS}" \
    --clean-buildtrees-after-build \
    "${PACKAGES[@]}"

# Prefer vcpkg's acquired ninja if ninja is not already on PATH
NINJA_TOOL="$(find "${VCPKG_DIR}/downloads/tools" -name ninja -type f 2>/dev/null | head -n 1 || true)"
CMAKE_GENERATOR_ARGS=()
if command -v ninja >/dev/null 2>&1; then
    CMAKE_GENERATOR_ARGS=(-G Ninja)
elif [[ -n "${NINJA_TOOL}" && -x "${NINJA_TOOL}" ]]; then
    CMAKE_GENERATOR_ARGS=(-G Ninja "-DCMAKE_MAKE_PROGRAM=${NINJA_TOOL}")
fi

echo "[bootstrap_cesium_native] Configuring vanilla Cesium Native ${CESIUM_TAG}..."
if [[ -f "${CESIUM_BUILD}/CMakeCache.txt" ]]; then
    rm -rf "${CESIUM_BUILD}/CMakeCache.txt" "${CESIUM_BUILD}/CMakeFiles"
fi
cmake -S "${CESIUM_SRC}" -B "${CESIUM_BUILD}" \
    "${CMAKE_GENERATOR_ARGS[@]}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${CESIUM_INSTALL}" \
    -DCESIUM_USE_EZVCPKG=OFF \
    -DVCPKG_MANIFEST_MODE=OFF \
    -DCMAKE_TOOLCHAIN_FILE="${VCPKG_DIR}/scripts/buildsystems/vcpkg.cmake" \
    -DVCPKG_TARGET_TRIPLET="${TRIPLET}" \
    -DVCPKG_OVERLAY_PORTS="${OVERLAY_PORTS}" \
    -DVCPKG_OVERLAY_TRIPLETS="${OVERLAY_TRIPLETS}" \
    -DEZVCPKG_PACKAGES_DIR="${VCPKG_DIR}/packages" \
    -DEZVCPKG_DIR="${VCPKG_DIR}/installed/${TRIPLET}" \
    -DCESIUM_TESTS_ENABLED=OFF \
    -DCESIUM_DISABLE_SPZ=ON \
    -DCESIUM_ENABLE_CLANG_TIDY=OFF \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DCMAKE_C_VISIBILITY_PRESET=hidden \
    -DCMAKE_CXX_VISIBILITY_PRESET=hidden \
    -DCMAKE_VISIBILITY_INLINES_HIDDEN=ON

echo "[bootstrap_cesium_native] Building & installing Cesium Native ${CESIUM_TAG}..."
cmake --build "${CESIUM_BUILD}" --parallel
cmake --install "${CESIUM_BUILD}"

echo "[bootstrap_cesium_native] Done -> ${CESIUM_INSTALL}"
