#define OUR_CESIUM_BRIDGE_EXPORTS 1

#include "disk_asset_lru_cache.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace our::viewport {
namespace {

bool path_has_ourdem_segment(const std::filesystem::path& p) {
    for (const auto& part : p) {
        const std::string s = part.string();
        if (s == ".ourdem" || (s.size() >= 7U && s.rfind(".ourdem") == s.size() - 7U)) {
            return true;
        }
    }
    return false;
}

bool is_strict_lowercase_hex_64(std::string_view sv) noexcept {
    if (sv.size() != 64U) {
        return false;
    }
    for (const char ch : sv) {
        const bool ok = (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f');
        if (!ok) {
            return false;
        }
    }
    return true;
}

} // namespace

DiskAssetLruCache::StagingTransaction::StagingTransaction(
    DiskAssetLruCache* owner,
    const Sha256Digest& expected_hash,
    std::filesystem::path staging_path,
    CachePutStatus pre_error,
    std::string pre_diagnostic)
    : owner_(owner),
      expected_hash_(expected_hash),
      staging_path_(std::move(staging_path)),
      pre_error_(pre_error),
      pre_diagnostic_(std::move(pre_diagnostic)) {
    if (pre_error_ == CachePutStatus::Stored && !staging_path_.empty()) {
        stream_.open(staging_path_, std::ios::binary | std::ios::trunc);
        if (!stream_.is_open()) {
            pre_error_ = CachePutStatus::IoError;
            pre_diagnostic_ = "Failed to create staging file: " + staging_path_.string();
        }
    }
}

DiskAssetLruCache::StagingTransaction::StagingTransaction(StagingTransaction&& other) noexcept
    : owner_(other.owner_),
      expected_hash_(other.expected_hash_),
      staging_path_(std::move(other.staging_path_)),
      stream_(std::move(other.stream_)),
      hasher_(other.hasher_),
      written_bytes_(other.written_bytes_),
      pre_error_(other.pre_error_),
      pre_diagnostic_(std::move(other.pre_diagnostic_)),
      finalized_(other.finalized_) {
    other.owner_ = nullptr;
    other.staging_path_.clear();
    other.finalized_ = true;
}

DiskAssetLruCache::StagingTransaction::~StagingTransaction() {
    abort();
}

void DiskAssetLruCache::StagingTransaction::abort() noexcept {
    if (stream_.is_open()) {
        stream_.close();
    }
    if (!finalized_ && !staging_path_.empty()) {
        std::error_code ec;
        std::filesystem::remove(staging_path_, ec);
    }
    finalized_ = true;
}

bool DiskAssetLruCache::StagingTransaction::fail_and_discard(CachePutStatus status, std::string msg) {
    pre_error_ = status;
    pre_diagnostic_ = std::move(msg);
    if (stream_.is_open()) {
        stream_.close();
    }
    if (!staging_path_.empty()) {
        std::error_code ec;
        std::filesystem::remove(staging_path_, ec);
    }
    return false;
}

bool DiskAssetLruCache::StagingTransaction::write_chunk(const void* data, std::size_t byte_len) {
    if (finalized_ || pre_error_ != CachePutStatus::Stored || owner_ == nullptr) {
        return false;
    }
    if (byte_len == 0U) {
        return true;
    }
    if (data == nullptr) {
        return fail_and_discard(CachePutStatus::IoError, "Null buffer passed to StagingTransaction::write_chunk");
    }

    const auto chunk_u64 = static_cast<std::uint64_t>(byte_len);
    if (chunk_u64 > owner_->quota_bytes_ || written_bytes_ > owner_->quota_bytes_ - chunk_u64) {
        return fail_and_discard(
            CachePutStatus::ExceedsQuota,
            "Single asset payload exceeds DiskAssetLruCache quota_bytes");
    }

    stream_.write(static_cast<const char*>(data), static_cast<std::streamsize>(byte_len));
    if (!stream_) {
        return fail_and_discard(
            CachePutStatus::IoError,
            "Disk write error on staging file: " + staging_path_.string());
    }

    hasher_.update(data, byte_len);
    written_bytes_ += chunk_u64;
    return true;
}

CachePutResult DiskAssetLruCache::StagingTransaction::commit() {
    if (finalized_ || owner_ == nullptr) {
        return CachePutResult{
            CachePutStatus::IoError,
            0U,
            0U,
            "StagingTransaction::commit called on already-finalized transaction",
        };
    }
    finalized_ = true;

    if (pre_error_ != CachePutStatus::Stored) {
        if (stream_.is_open()) {
            stream_.close();
        }
        if (!staging_path_.empty()) {
            std::error_code ec;
            std::filesystem::remove(staging_path_, ec);
        }
        owner_->record_early_put_failure(pre_error_);
        return CachePutResult{pre_error_, 0U, 0U, pre_diagnostic_};
    }

    if (written_bytes_ == 0U) {
        if (stream_.is_open()) {
            stream_.close();
        }
        std::error_code ec;
        std::filesystem::remove(staging_path_, ec);
        return CachePutResult{CachePutStatus::EmptyPayload, 0U, 0U, "Empty .glb asset payload rejected"};
    }

    stream_.flush();
    const bool flush_ok = static_cast<bool>(stream_);
    stream_.close();
    if (!flush_ok) {
        std::error_code ec;
        std::filesystem::remove(staging_path_, ec);
        return CachePutResult{
            CachePutStatus::IoError,
            0U,
            0U,
            "Failed to flush staging asset file: " + staging_path_.string(),
        };
    }

    const Sha256Digest actual_digest = hasher_.finalize();
    if (actual_digest != expected_hash_) {
        std::error_code ec;
        std::filesystem::remove(staging_path_, ec);
        owner_->record_early_put_failure(CachePutStatus::IntegrityFailure);
        return CachePutResult{
            CachePutStatus::IntegrityFailure,
            0U,
            0U,
            "SHA-256 verification failed before cache commit (expected " +
                sha256_to_hex(expected_hash_) + ", actual " + sha256_to_hex(actual_digest) + ")",
        };
    }

    return owner_->finalize_verified_staging(expected_hash_, staging_path_, written_bytes_);
}

AbiStatus DiskAssetLruCache::create_abi(
    const DiskAssetCacheConfig& config,
    std::shared_ptr<DiskAssetLruCache>& out_cache,
    std::string& out_error) noexcept {
    return run_abi_boundary(out_error, [&]() {
        out_cache = std::make_shared<DiskAssetLruCache>(config);
    });
}

DiskAssetLruCache::DiskAssetLruCache(const DiskAssetCacheConfig& config)
    : cache_dir_(config.cache_dir),
      quota_bytes_(config.quota_bytes) {
    if (cache_dir_.empty()) {
        throw std::invalid_argument("DiskAssetLruCache requires a non-empty cache_dir");
    }
    if (quota_bytes_ == 0U) {
        throw std::invalid_argument("DiskAssetLruCache requires quota_bytes > 0");
    }
    if (path_has_ourdem_segment(cache_dir_)) {
        throw std::invalid_argument(
            "DiskAssetLruCache cache_dir must be physically separate from server .ourdem DEM cache: " +
            cache_dir_.string());
    }

    std::filesystem::create_directories(cache_dir_);
    cache_dir_ = std::filesystem::weakly_canonical(cache_dir_);
    blobs_dir_ = cache_dir_ / "blobs";
    staging_dir_ = cache_dir_ / "staging";

    initialize_and_recover_directory();
}

void DiskAssetLruCache::initialize_and_recover_directory() {
    // 1. Fail-Fast check that root `cache_dir_` contains no `.ourdem` terrain DEM artifacts.
    for (const auto& entry : std::filesystem::directory_iterator(cache_dir_)) {
        if (entry.path().extension() == ".ourdem") {
            throw std::runtime_error(
                "DiskAssetLruCache detected .ourdem terrain file inside asset cache directory (physical separation violation): " +
                entry.path().string());
        }
    }

    std::filesystem::create_directories(blobs_dir_);
    std::filesystem::create_directories(staging_dir_);

    // 2. Purge any orphaned temporary files left in `staging/` by prior interrupted runs.
    for (const auto& entry : std::filesystem::directory_iterator(staging_dir_)) {
        std::error_code ec;
        std::filesystem::remove_all(entry.path(), ec);
    }

    // 3. Index existing `blobs/*.glb` entries, rejecting `.ourdem` pollution and removing malformed/oversize files.
    struct DiscoveredBlob {
        Sha256Digest digest{};
        std::uint64_t size_bytes = 0;
        std::filesystem::file_time_type mtime{};
    };
    std::vector<DiscoveredBlob> discovered;

    for (const auto& entry : std::filesystem::directory_iterator(blobs_dir_)) {
        const std::filesystem::path& p = entry.path();
        if (p.extension() == ".ourdem") {
            throw std::runtime_error(
                "DiskAssetLruCache detected .ourdem terrain file inside blobs directory: " + p.string());
        }

        std::error_code ec;
        if (!entry.is_regular_file(ec)) {
            std::filesystem::remove_all(p, ec);
            continue;
        }

        const std::string stem = p.stem().string();
        Sha256Digest parsed{};
        if (p.extension() != ".glb" ||
            !is_strict_lowercase_hex_64(stem) ||
            !try_parse_sha256_hex(stem, parsed) ||
            is_zero_sha256(parsed)) {
            std::filesystem::remove(p, ec);
            continue;
        }

        const std::uint64_t fsize = entry.file_size(ec);
        if (ec || fsize == 0U || fsize > quota_bytes_) {
            std::filesystem::remove(p, ec);
            continue;
        }

        const auto mtime = entry.last_write_time(ec);
        discovered.push_back(DiscoveredBlob{parsed, fsize, ec ? std::filesystem::file_time_type{} : mtime});
    }

    // Sort oldest -> newest so inserting at front leaves newest at MRU (`front`) and oldest at LRU (`back`).
    std::sort(discovered.begin(), discovered.end(), [](const DiscoveredBlob& a, const DiscoveredBlob& b) {
        if (a.mtime != b.mtime) {
            return a.mtime < b.mtime;
        }
        return a.digest < b.digest;
    });

    for (const DiscoveredBlob& item : discovered) {
        lru_list_.push_front(item.digest);
        entries_.emplace(item.digest, CacheEntry{item.size_bytes, lru_list_.begin()});
        used_bytes_ += item.size_bytes;
    }

    // Enforce `used_bytes_ <= quota_bytes_` immediately if quota shrunk since a previous run.
    while (used_bytes_ > quota_bytes_ && !lru_list_.empty()) {
        const Sha256Digest victim = lru_list_.back();
        const auto it = entries_.find(victim);
        if (it != entries_.end()) {
            std::error_code ec;
            std::filesystem::remove(blob_path_for(victim), ec);
            used_bytes_ -= it->second.size_bytes;
            entries_.erase(it);
            ++evictions_;
        }
        lru_list_.pop_back();
    }
}

DiskAssetLruCache::StagingTransaction DiskAssetLruCache::begin_write(const Sha256Digest& expected_hash) {
    if (is_zero_sha256(expected_hash)) {
        return StagingTransaction(
            this,
            expected_hash,
            {},
            CachePutStatus::InvalidZeroHash,
            "All-zero SHA-256 glb_asset_hash is forbidden (ZeroContentHash)");
    }

    const std::uint64_t seq = staging_seq_.fetch_add(1U, std::memory_order_relaxed);
    const std::string tmp_name = sha256_to_hex(expected_hash) + "." + std::to_string(seq) + ".tmp";
    return StagingTransaction(
        this,
        expected_hash,
        staging_dir_ / tmp_name,
        CachePutStatus::Stored,
        {});
}

CachePutResult DiskAssetLruCache::put(
    const Sha256Digest& expected_hash,
    std::span<const std::uint8_t> bytes) {
    StagingTransaction tx = begin_write(expected_hash);
    if (!bytes.empty()) {
        (void)tx.write_chunk(bytes.data(), bytes.size());
    }
    return tx.commit();
}

void DiskAssetLruCache::record_early_put_failure(CachePutStatus status) noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    if (status == CachePutStatus::IntegrityFailure) {
        ++integrity_failures_;
    } else if (status == CachePutStatus::ExceedsQuota) {
        ++oversize_rejections_;
    }
}

CachePutResult DiskAssetLruCache::finalize_verified_staging(
    const Sha256Digest& expected_hash,
    const std::filesystem::path& staging_path,
    std::uint64_t byte_size) {
    std::lock_guard<std::mutex> lock(mutex_);

    const auto existing_it = entries_.find(expected_hash);
    const std::uint64_t existing_credit =
        (existing_it != entries_.end()) ? existing_it->second.size_bytes : 0U;

    // Evict least-recently-used (`back`) entries *before* atomic rename so disk occupancy never exceeds `quota_bytes_`.
    std::uint64_t evicted_now = 0U;
    while ((used_bytes_ - existing_credit) + byte_size > quota_bytes_ && !lru_list_.empty()) {
        const Sha256Digest victim = lru_list_.back();
        if (victim == expected_hash) {
            // If `expected_hash` itself is at `back`, promote it temporarily so we don't double-count `existing_credit`.
            lru_list_.splice(lru_list_.begin(), lru_list_, existing_it->second.lru_it);
            continue;
        }
        const auto vit = entries_.find(victim);
        if (vit != entries_.end()) {
            std::error_code ec;
            std::filesystem::remove(blob_path_for(victim), ec);
            used_bytes_ -= vit->second.size_bytes;
            entries_.erase(vit);
            ++evictions_;
            ++evicted_now;
        }
        lru_list_.pop_back();
    }

    if ((used_bytes_ - existing_credit) + byte_size > quota_bytes_) {
        std::error_code ec;
        std::filesystem::remove(staging_path, ec);
        ++oversize_rejections_;
        return CachePutResult{
            CachePutStatus::ExceedsQuota,
            0U,
            evicted_now,
            "Insufficient cache quota after LRU eviction",
        };
    }

    const std::filesystem::path final_path = blob_path_for(expected_hash);
    std::error_code rename_ec;
#if defined(_WIN32)
    if (std::filesystem::exists(final_path)) {
        std::error_code rm_ec;
        std::filesystem::remove(final_path, rm_ec);
    }
#endif
    std::filesystem::rename(staging_path, final_path, rename_ec);
    if (rename_ec) {
        std::error_code rm_ec;
        std::filesystem::remove(staging_path, rm_ec);
        return CachePutResult{
            CachePutStatus::IoError,
            0U,
            evicted_now,
            "Atomic rename into blobs/ failed: " + rename_ec.message(),
        };
    }

    if (existing_it != entries_.end()) {
        used_bytes_ = (used_bytes_ - existing_it->second.size_bytes) + byte_size;
        existing_it->second.size_bytes = byte_size;
        lru_list_.splice(lru_list_.begin(), lru_list_, existing_it->second.lru_it);
    } else {
        lru_list_.push_front(expected_hash);
        entries_.emplace(expected_hash, CacheEntry{byte_size, lru_list_.begin()});
        used_bytes_ += byte_size;
    }

    ++puts_;
    return CachePutResult{CachePutStatus::Stored, byte_size, evicted_now, {}};
}

CacheGetResult DiskAssetLruCache::evict_corrupt_locked(
    EntryMap::iterator it,
    const std::filesystem::path& blob_path,
    std::string diagnostic) {
    std::error_code ec;
    std::filesystem::remove(blob_path, ec);
    used_bytes_ -= it->second.size_bytes;
    lru_list_.erase(it->second.lru_it);
    entries_.erase(it);
    ++integrity_failures_;
    return CacheGetResult{CacheGetStatus::IntegrityFailure, {}, std::move(diagnostic)};
}

CacheGetResult DiskAssetLruCache::get(const Sha256Digest& expected_hash) {
    if (is_zero_sha256(expected_hash)) {
        return CacheGetResult{
            CacheGetStatus::InvalidZeroHash,
            {},
            "All-zero SHA-256 glb_asset_hash is forbidden (ZeroContentHash)",
        };
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = entries_.find(expected_hash);
    if (it == entries_.end()) {
        ++misses_;
        return CacheGetResult{CacheGetStatus::Miss, {}, {}};
    }

    const std::filesystem::path blob_path = blob_path_for(expected_hash);
    std::ifstream ifs(blob_path, std::ios::binary);
    if (!ifs.is_open()) {
        return evict_corrupt_locked(
            it,
            blob_path,
            "Cached blob missing or unreadable on disk: " + blob_path.string());
    }

    std::vector<std::uint8_t> payload;
    payload.reserve(static_cast<std::size_t>(it->second.size_bytes));
    Sha256Hasher hasher;

    std::array<char, 65536> chunk{};
    while (ifs) {
        ifs.read(chunk.data(), static_cast<std::streamsize>(chunk.size()));
        const std::streamsize got = ifs.gcount();
        if (got > 0) {
            const auto* u8 = reinterpret_cast<const std::uint8_t*>(chunk.data());
            payload.insert(payload.end(), u8, u8 + got);
            hasher.update(u8, static_cast<std::size_t>(got));
        }
    }

    if (ifs.bad() || payload.empty()) {
        ifs.close();
        return evict_corrupt_locked(
            it,
            blob_path,
            "I/O failure or truncated 0-byte blob during cache read: " + blob_path.string());
    }
    ifs.close();

    const Sha256Digest actual_digest = hasher.finalize();
    if (actual_digest != expected_hash) {
        return evict_corrupt_locked(
            it,
            blob_path,
            "Disk tamper / corruption detected on cached .glb (expected " +
                sha256_to_hex(expected_hash) + ", actual " + sha256_to_hex(actual_digest) + ")");
    }

    // Verified clean hit: update tracked size if needed and promote to MRU (`front`).
    if (it->second.size_bytes != payload.size()) {
        used_bytes_ = (used_bytes_ - it->second.size_bytes) + static_cast<std::uint64_t>(payload.size());
        it->second.size_bytes = static_cast<std::uint64_t>(payload.size());
    }
    lru_list_.splice(lru_list_.begin(), lru_list_, it->second.lru_it);
    ++hits_;
    return CacheGetResult{CacheGetStatus::Hit, std::move(payload), {}};
}

bool DiskAssetLruCache::contains_index_entry(const Sha256Digest& hash) const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return entries_.find(hash) != entries_.end();
}

std::filesystem::path DiskAssetLruCache::blob_path_for(const Sha256Digest& hash) const {
    return blobs_dir_ / (sha256_to_hex(hash) + ".glb");
}

DiskAssetCacheStats DiskAssetLruCache::stats() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    DiskAssetCacheStats s{};
    s.quota_bytes = quota_bytes_;
    s.used_bytes = used_bytes_;
    s.entry_count = entries_.size();
    s.hits = hits_;
    s.misses = misses_;
    s.puts = puts_;
    s.evictions = evictions_;
    s.integrity_failures = integrity_failures_;
    s.oversize_rejections = oversize_rejections_;
    return s;
}

std::uint64_t DiskAssetLruCache::measure_actual_disk_bytes() const {
    std::uint64_t sum = 0U;
    for (const std::filesystem::path* dir : {&blobs_dir_, &staging_dir_}) {
        std::error_code ec;
        if (!std::filesystem::exists(*dir, ec)) {
            continue;
        }
        for (const auto& entry : std::filesystem::recursive_directory_iterator(*dir, ec)) {
            std::error_code fec;
            if (entry.is_regular_file(fec)) {
                const std::uint64_t sz = entry.file_size(fec);
                if (!fec) {
                    sum += sz;
                }
            }
        }
    }
    return sum;
}

} // namespace our::viewport
