#pragma once

// Symbol-isolated asynchronous `M5` unit `.glb / KTX2` asset streaming bridge (`2.1b.2b`).
//
// Architectural Invariants (`ROADMAP.md §2.1b.2b`, `DYNAMIC_ARCHITECTURE.md §3.3, §4.3`, `FIL-03`):
// - Lives inside `our_cesium_tiles` (`SHARED`, `-fvisibility=hidden`, allowlisted exports) so
//   `libcurl`, `CesiumGltfReader`, `libktx`, `openssl`, and worker threading never leak symbols into
//   Google Filament's static archives.
// - Cross-dylib boundary exports zero C++ exceptions (`FIL-03`): `create_abi(...) noexcept` + inline `create(...)`.
// - Performs zero blocking HTTP I/O, zero SHA-256 verification, zero glTF/KTX2 decompression, and
//   zero `SurfaceOrientation` tangent packing on the main render thread.
// - Deduplicates N concurrent requests for the same `glb_asset_hash` into ONE network transfer
//   (Single-Flight), cancels in-flight HTTP transfers in `< 50 ms` via `curl_multi_wakeup` when all
//   subscribers assert `AssetAbortToken`, and streams HTTP `206` `Range` chunks atomically through
//   `DiskAssetLruCache`.

#include "abi_status.hpp"
#include "cesium_tiles_bridge.hpp"
#include "disk_asset_lru_cache.hpp"
#include "sha256.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace our::viewport {

/// Thread-safe cooperative cancellation token for `M5` asset requests (`DYNAMIC_ARCHITECTURE.md §4.3`).
class OUR_CESIUM_BRIDGE_API AssetAbortToken final {
public:
    AssetAbortToken() = default;
    ~AssetAbortToken() = default;

    AssetAbortToken(const AssetAbortToken&) = delete;
    AssetAbortToken& operator=(const AssetAbortToken&) = delete;

    /// Trigger immediate cancellation and wake any attached in-flight `libcurl` multi-handle.
    void cancel() noexcept;

    [[nodiscard]] bool is_cancelled() const noexcept {
        return cancelled_.load(std::memory_order_acquire);
    }

private:
    friend class UnitAssetStreamBridge;

    void add_wake_callback(std::uint64_t id, std::function<void()> cb);
    void remove_wake_callback(std::uint64_t id) noexcept;

    std::atomic<bool> cancelled_{false};
    std::mutex mutex_;
    std::vector<std::pair<std::uint64_t, std::function<void()>>> wake_callbacks_;
};

/// Dependency-inverted worker-thread packer hook (e.g. Filament `SurfaceOrientation` packing)
/// invoked strictly on background worker threads before `UnitAssetLoadResult` reaches main thread.
using UnitAssetWorkerPrepareFn = std::function<std::shared_ptr<void>(CpuDecodedUnitGlb&&)>;

struct UnitAssetStreamConfig {
    /// Content-addressed registry root (`http://...`, `https://...`, or `file:///...`), resolving
    /// asset `<hash>` to `<base_url>/<64-hex-sha256>.glb`.
    std::string base_url;
    std::shared_ptr<DiskAssetLruCache> disk_cache;
    std::uint32_t worker_thread_count = 4U;
    std::uint32_t range_chunk_bytes = 65536U;
    std::uint32_t request_timeout_ms = 15000U;
    std::string user_agent = "OUR-Viewport/0.1 (M5-Range-Stream)";
    std::string ca_bundle_path;
    UnitAssetWorkerPrepareFn prepare_in_worker_thread;
};

enum class UnitAssetLoadStatus : std::uint8_t {
    Ready = 0,
    Cancelled = 1,
    InvalidZeroHash = 2,
    HttpError = 3,
    IntegrityFailure = 4,
    DecodeError = 5,
    CacheError = 6,
};

struct UnitAssetSummaryMeta {
    float gltf_aabb_min[3] = {0.0f, 0.0f, 0.0f};
    float gltf_aabb_max[3] = {0.0f, 0.0f, 0.0f};
    float flu_aabb_min[3] = {0.0f, 0.0f, 0.0f};
    float flu_aabb_max[3] = {0.0f, 0.0f, 0.0f};
    float flu_half_extents_m[3] = {0.0f, 0.0f, 0.0f};
    std::uint32_t total_triangle_count = 0U;
    std::vector<std::string> node_names;
};

struct UnitAssetLoadResult {
    std::uint64_t request_id = 0U;
    Sha256Digest asset_hash{};
    UnitAssetLoadStatus status = UnitAssetLoadStatus::HttpError;
    bool loaded_from_disk_cache = false;
    std::uint32_t http_status_code = 0U;
    std::uint64_t bytes_transferred = 0U;
    std::string diagnostic;

    UnitAssetSummaryMeta meta{};
    /// Populated when `status == Ready` and `prepare_in_worker_thread` is unset.
    std::optional<CpuDecodedUnitGlb> decoded_unit;
    /// Populated when `status == Ready` and `prepare_in_worker_thread` is provided.
    std::shared_ptr<void> prepared_payload;
};

struct UnitAssetStreamStats {
    std::uint64_t requests_submitted = 0U;
    std::uint64_t single_flight_coalesced = 0U;
    std::uint64_t cache_hits = 0U;
    std::uint64_t http_downloads_started = 0U;
    std::uint64_t http_range_chunks_fetched = 0U;
    std::uint64_t file_fetches_started = 0U;
    std::uint64_t aborts_completed = 0U;
    std::uint64_t http_errors = 0U;
    std::uint64_t integrity_failures = 0U;
    std::uint64_t decode_errors = 0U;
    std::uint64_t completed_ready = 0U;
    std::size_t inflight_job_count = 0U;
    std::size_t pending_completion_count = 0U;
    std::uint64_t cache_used_bytes = 0U;
    std::uint64_t cache_quota_bytes = 0U;
    std::uint64_t cache_integrity_failures = 0U;
};

/// Asynchronous M5 unit asset fetcher/decoder bridging `libcurl` HTTP Range, `DiskAssetLruCache`,
/// single-flight deduplication, `AssetAbortToken`, and `CesiumGltfReader` on worker threads.
class OUR_CESIUM_BRIDGE_API UnitAssetStreamBridge final {
public:
    static std::unique_ptr<UnitAssetStreamBridge> create(UnitAssetStreamConfig config) {
        std::unique_ptr<UnitAssetStreamBridge> out;
        std::string err;
        throw_if_abi_error(create_abi(std::move(config), out, err), err);
        return out;
    }

    static AbiStatus create_abi(
        UnitAssetStreamConfig config,
        std::unique_ptr<UnitAssetStreamBridge>& out_bridge,
        std::string& out_error) noexcept;

    ~UnitAssetStreamBridge();

    UnitAssetStreamBridge(const UnitAssetStreamBridge&) = delete;
    UnitAssetStreamBridge& operator=(const UnitAssetStreamBridge&) = delete;

    /// Enqueue an asynchronous unit asset load for `asset_hash` (never blocks caller thread).
    /// Concurrent calls sharing `asset_hash` coalesce onto the single in-flight worker job.
    [[nodiscard]] std::uint64_t request_asset(
        const Sha256Digest& asset_hash,
        std::shared_ptr<AssetAbortToken> abort_token = nullptr) noexcept;

    /// Drain all finished/cancelled results for main-thread consumption without blocking.
    std::size_t drain_completed(std::vector<UnitAssetLoadResult>& out_results) noexcept;

    [[nodiscard]] UnitAssetStreamStats stats() const noexcept;

private:
    struct Impl;
    explicit UnitAssetStreamBridge(std::shared_ptr<Impl> impl) noexcept;

    std::shared_ptr<Impl> impl_;
};

} // namespace our::viewport
