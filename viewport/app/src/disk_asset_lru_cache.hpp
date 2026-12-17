#pragma once

// Content-addressed (`SHA-256`), quota-enforced disk LRU cache for `M5` 3D unit `.glb` assets (`2.1b.2a`).
//
// Architectural Invariants (`OPERATIONS_AND_CONFIG.md §4.1`, `ROADMAP.md 2.1b.2a`, `AC-030`):
// 1. Physical isolation from server `.ourdem` terrain DEM caches: Fail-Fast rejects any directory
//    ending in `.ourdem` or containing `.ourdem` terrain tiles.
// 2. Write-path integrity & atomicity: streams bytes into `staging/<hash>.<seq>.tmp` while enforcing
//    `written_bytes <= quota_bytes` and computing full FIPS 180-4 SHA-256; mismatches or aborts delete
//    the temp file immediately before any `rename` into `blobs/<hash>.glb`.
// 3. Strict quota enforcement: evicts least-recently-used (`LRU`) blobs *before* atomic commit so
//    total bytes on disk never exceed `quota_bytes`.
// 4. Read-path tamper guard: every `get()` re-verifies full SHA-256 over disk bytes; even a 1-bit
//    flip triggers immediate file eviction, `integrity_failures` increment (`AC-030`), and Fail-Fast
//    `CacheGetStatus::IntegrityFailure` with zero corrupt bytes returned.

#include "abi_status.hpp"
#include "sha256.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <list>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

#if defined(_WIN32)
    #if defined(OUR_CESIUM_BRIDGE_EXPORTS)
        #define OUR_CESIUM_BRIDGE_API __declspec(dllexport)
    #else
        #define OUR_CESIUM_BRIDGE_API __declspec(dllimport)
    #endif
#else
    #define OUR_CESIUM_BRIDGE_API __attribute__((visibility("default")))
#endif

namespace our::viewport {

struct DiskAssetCacheConfig {
    std::filesystem::path cache_dir;
    std::uint64_t quota_bytes = 512ULL * 1024ULL * 1024ULL; // Default 512 MiB
};

enum class CachePutStatus : std::uint8_t {
    Stored = 0,
    InvalidZeroHash = 1,
    EmptyPayload = 2,
    ExceedsQuota = 3,
    IntegrityFailure = 4,
    IoError = 5,
};

struct CachePutResult {
    CachePutStatus status = CachePutStatus::IoError;
    std::uint64_t stored_bytes = 0;
    std::uint64_t evicted_entries = 0;
    std::string diagnostic;

    [[nodiscard]] constexpr bool ok() const noexcept { return status == CachePutStatus::Stored; }
};

enum class CacheGetStatus : std::uint8_t {
    Hit = 0,
    Miss = 1,
    InvalidZeroHash = 2,
    IntegrityFailure = 3,
    IoError = 4,
};

struct CacheGetResult {
    CacheGetStatus status = CacheGetStatus::Miss;
    std::vector<std::uint8_t> bytes;
    std::string diagnostic;

    [[nodiscard]] constexpr bool hit() const noexcept { return status == CacheGetStatus::Hit; }
};

struct DiskAssetCacheStats {
    std::uint64_t quota_bytes = 0;
    std::uint64_t used_bytes = 0;
    std::size_t entry_count = 0;
    std::uint64_t hits = 0;
    std::uint64_t misses = 0;
    std::uint64_t puts = 0;
    std::uint64_t evictions = 0;
    std::uint64_t integrity_failures = 0;
    std::uint64_t oversize_rejections = 0;
};

class OUR_CESIUM_BRIDGE_API DiskAssetLruCache {
public:
    /// Streaming RAII staging writer used by both single-buffer `put()` and `2.1b.2b` chunked `HTTP Range` downloads.
    /// Automatically deletes uncommitted staging files on destruction or cancellation.
    class OUR_CESIUM_BRIDGE_API StagingTransaction {
    public:
        StagingTransaction(StagingTransaction&& other) noexcept;
        StagingTransaction& operator=(StagingTransaction&&) = delete;
        StagingTransaction(const StagingTransaction&) = delete;
        StagingTransaction& operator=(const StagingTransaction&) = delete;
        ~StagingTransaction();

        /// Append a byte chunk to the staging file and incremental SHA-256 state.
        /// Immediately aborts and deletes the staging file if cumulative size exceeds `quota_bytes`.
        bool write_chunk(const void* data, std::size_t byte_len);

        /// Verify full SHA-256 against `expected_hash`, evict LRU entries if required, and atomically rename into `blobs/`.
        [[nodiscard]] CachePutResult commit();

        /// Explicitly abort and remove any temporary staging file.
        void abort() noexcept;

    private:
        friend class DiskAssetLruCache;

        StagingTransaction(
            DiskAssetLruCache* owner,
            const Sha256Digest& expected_hash,
            std::filesystem::path staging_path,
            CachePutStatus pre_error,
            std::string pre_diagnostic);

        bool fail_and_discard(CachePutStatus status, std::string msg);

        DiskAssetLruCache* owner_ = nullptr;
        Sha256Digest expected_hash_{};
        std::filesystem::path staging_path_;
        std::ofstream stream_;
        Sha256Hasher hasher_{};
        std::uint64_t written_bytes_ = 0;
        CachePutStatus pre_error_ = CachePutStatus::Stored;
        std::string pre_diagnostic_;
        bool finalized_ = false;
    };

    /// Open or recover an M5 LRU disk cache (`FIL-03` `noexcept` ABI factory); throws in caller's TU on invalid path/quota.
    static std::shared_ptr<DiskAssetLruCache> create(const DiskAssetCacheConfig& config) {
        std::shared_ptr<DiskAssetLruCache> out;
        std::string err;
        throw_if_abi_error(create_abi(config, out, err), err);
        return out;
    }

    static AbiStatus create_abi(
        const DiskAssetCacheConfig& config,
        std::shared_ptr<DiskAssetLruCache>& out_cache,
        std::string& out_error) noexcept;

    explicit DiskAssetLruCache(const DiskAssetCacheConfig& config);

    DiskAssetLruCache(const DiskAssetLruCache&) = delete;
    DiskAssetLruCache& operator=(const DiskAssetLruCache&) = delete;

    /// Begin a streaming staging transaction for `expected_hash`.
    [[nodiscard]] StagingTransaction begin_write(const Sha256Digest& expected_hash);

    /// Single-shot canonical write (`begin_write` -> `write_chunk` -> `commit`).
    [[nodiscard]] CachePutResult put(
        const Sha256Digest& expected_hash,
        std::span<const std::uint8_t> bytes);

    /// Read and SHA-256-verify a cached `.glb` asset; promotes hit to MRU or Fail-Fast evicts tampered files.
    [[nodiscard]] CacheGetResult get(const Sha256Digest& expected_hash);

    /// Metadata-only membership check (does not touch LRU order or skip `get()`'s SHA-256 verification).
    [[nodiscard]] bool contains_index_entry(const Sha256Digest& hash) const noexcept;

    /// Canonical on-disk blob path (`<cache_dir>/blobs/<64-hex-sha256>.glb`).
    [[nodiscard]] std::filesystem::path blob_path_for(const Sha256Digest& hash) const;

    [[nodiscard]] const std::filesystem::path& cache_dir() const noexcept { return cache_dir_; }
    [[nodiscard]] std::uint64_t quota_bytes() const noexcept { return quota_bytes_; }
    [[nodiscard]] DiskAssetCacheStats stats() const noexcept;

    /// Sum actual bytes of all regular files currently on disk under `blobs/` and `staging/`.
    [[nodiscard]] std::uint64_t measure_actual_disk_bytes() const;

private:
    struct Sha256KeyHash {
        [[nodiscard]] std::size_t operator()(const Sha256Digest& d) const noexcept {
            std::size_t h = 0U;
            std::memcpy(&h, d.data(), sizeof(std::size_t));
            return h;
        }
    };

    struct CacheEntry {
        std::uint64_t size_bytes = 0;
        std::list<Sha256Digest>::iterator lru_it;
    };

    using EntryMap = std::unordered_map<Sha256Digest, CacheEntry, Sha256KeyHash>;

    CacheGetResult evict_corrupt_locked(
        EntryMap::iterator it,
        const std::filesystem::path& blob_path,
        std::string diagnostic);
    CachePutResult finalize_verified_staging(
        const Sha256Digest& expected_hash,
        const std::filesystem::path& staging_path,
        std::uint64_t byte_size);
    void record_early_put_failure(CachePutStatus status) noexcept;
    void initialize_and_recover_directory();

    std::filesystem::path cache_dir_;
    std::filesystem::path blobs_dir_;
    std::filesystem::path staging_dir_;
    std::uint64_t quota_bytes_ = 0;
    std::atomic<std::uint64_t> staging_seq_{0};

    mutable std::mutex mutex_;
    /// Front = Most Recently Used (`MRU`), Back = Least Recently Used (`LRU`).
    std::list<Sha256Digest> lru_list_;
    EntryMap entries_;
    std::uint64_t used_bytes_ = 0;

    std::uint64_t hits_ = 0;
    std::uint64_t misses_ = 0;
    std::uint64_t puts_ = 0;
    std::uint64_t evictions_ = 0;
    std::uint64_t integrity_failures_ = 0;
    std::uint64_t oversize_rejections_ = 0;
};

} // namespace our::viewport
