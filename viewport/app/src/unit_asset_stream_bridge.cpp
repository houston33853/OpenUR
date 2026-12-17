#define OUR_CESIUM_BRIDGE_EXPORTS 1

#include "unit_asset_stream_bridge.hpp"

#include <curl/curl.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <unordered_map>

namespace our::viewport {
namespace {

struct Sha256DigestHash {
    [[nodiscard]] std::size_t operator()(const Sha256Digest& d) const noexcept {
        std::size_t h = 0U;
        std::memcpy(&h, d.data(), sizeof(std::size_t));
        return h;
    }
};

/// Dedicated fixed-size worker thread pool for `M5` unit downloads and glTF/KTX2 decoding.
class M5WorkerPool final {
public:
    explicit M5WorkerPool(std::uint32_t thread_count) {
        const std::uint32_t count = std::max<std::uint32_t>(1U, thread_count);
        workers_.reserve(count);
        for (std::uint32_t i = 0U; i < count; ++i) {
            workers_.emplace_back([this]() { run_loop(); });
        }
    }

    ~M5WorkerPool() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        cv_.notify_all();
        for (std::thread& t : workers_) {
            if (t.joinable()) {
                t.join();
            }
        }
    }

    void enqueue(std::function<void()> fn) {
        if (!fn) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopping_) {
                return;
            }
            queue_.push_back(std::move(fn));
        }
        cv_.notify_one();
    }

private:
    void run_loop() {
        for (;;) {
            std::function<void()> fn;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this]() { return stopping_ || !queue_.empty(); });
                if (stopping_ && queue_.empty()) {
                    return;
                }
                fn = std::move(queue_.front());
                queue_.pop_front();
            }
            fn();
        }
    }

    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<std::function<void()>> queue_;
    std::vector<std::thread> workers_;
    bool stopping_ = false;
};

std::string detect_default_ca_bundle() {
    for (const char* env_name : {"CURL_CA_BUNDLE", "SSL_CERT_FILE"}) {
        if (const char* val = std::getenv(env_name); val != nullptr && val[0] != '\0') {
            std::error_code ec;
            if (std::filesystem::is_regular_file(val, ec)) {
                return val;
            }
        }
    }
    static constexpr const char* kCandidates[] = {
        "/etc/ssl/cert.pem",
        "/etc/ssl/certs/ca-certificates.crt",
        "/etc/pki/tls/certs/ca-bundle.crt",
        "/etc/ssl/ca-bundle.pem",
    };
    for (const char* cand : kCandidates) {
        std::error_code ec;
        if (std::filesystem::is_regular_file(cand, ec)) {
            return cand;
        }
    }
    return {};
}

std::string trim_trailing_slash(std::string s) {
    while (!s.empty() && s.back() == '/') {
        s.pop_back();
    }
    return s;
}

bool starts_with_ci(std::string_view hay, std::string_view prefix) noexcept {
    if (hay.size() < prefix.size()) {
        return false;
    }
    for (std::size_t i = 0U; i < prefix.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(hay[i])) !=
            std::tolower(static_cast<unsigned char>(prefix[i]))) {
            return false;
        }
    }
    return true;
}

struct ParsedContentRange {
    bool valid = false;
    std::uint64_t start = 0U;
    std::uint64_t end = 0U;
    std::optional<std::uint64_t> total_bytes;
};

/// Parse HTTP `Content-Range: bytes <start>-<end>/<total|*>` header line case-insensitively.
ParsedContentRange parse_content_range_header(std::string_view line) noexcept {
    ParsedContentRange out{};
    static constexpr std::string_view kHeaderPrefix = "content-range:";
    if (!starts_with_ci(line, kHeaderPrefix)) {
        return out;
    }
    line.remove_prefix(kHeaderPrefix.size());
    while (!line.empty() && (line.front() == ' ' || line.front() == '\t')) {
        line.remove_prefix(1U);
    }
    static constexpr std::string_view kBytesPrefix = "bytes";
    if (!starts_with_ci(line, kBytesPrefix)) {
        return out;
    }
    line.remove_prefix(kBytesPrefix.size());
    while (!line.empty() && (line.front() == ' ' || line.front() == '\t')) {
        line.remove_prefix(1U);
    }

    auto parse_u64 = [](std::string_view& sv, std::uint64_t& val) noexcept -> bool {
        if (sv.empty() || !std::isdigit(static_cast<unsigned char>(sv.front()))) {
            return false;
        }
        std::uint64_t acc = 0U;
        while (!sv.empty() && std::isdigit(static_cast<unsigned char>(sv.front()))) {
            const auto d = static_cast<std::uint64_t>(sv.front() - '0');
            if (acc > (std::numeric_limits<std::uint64_t>::max() - d) / 10ULL) {
                return false;
            }
            acc = acc * 10ULL + d;
            sv.remove_prefix(1U);
        }
        val = acc;
        return true;
    };

    if (!parse_u64(line, out.start) || line.empty() || line.front() != '-') {
        return out;
    }
    line.remove_prefix(1U);
    if (!parse_u64(line, out.end) || out.end < out.start || line.empty() || line.front() != '/') {
        return out;
    }
    line.remove_prefix(1U);

    if (!line.empty() && line.front() == '*') {
        out.valid = true;
        return out;
    }
    std::uint64_t total = 0U;
    if (!parse_u64(line, total) || total <= out.end) {
        return out;
    }
    out.total_bytes = total;
    out.valid = true;
    return out;
}

std::filesystem::path decode_file_uri_to_path(std::string_view uri) {
    uri.remove_prefix(7U); // strip "file://"
    std::string raw;
    raw.reserve(uri.size());
    for (std::size_t i = 0U; i < uri.size(); ++i) {
        if (uri[i] == '%' && i + 2U < uri.size()) {
            auto hex_val = [](char c, int& out) noexcept -> bool {
                if (c >= '0' && c <= '9') {
                    out = c - '0';
                    return true;
                }
                if (c >= 'a' && c <= 'f') {
                    out = c - 'a' + 10;
                    return true;
                }
                if (c >= 'A' && c <= 'F') {
                    out = c - 'A' + 10;
                    return true;
                }
                return false;
            };
            int hi = 0;
            int lo = 0;
            if (hex_val(uri[i + 1U], hi) && hex_val(uri[i + 2U], lo)) {
                raw.push_back(static_cast<char>((hi << 4) | lo));
                i += 2U;
                continue;
            }
        }
        raw.push_back(uri[i]);
    }
    return std::filesystem::path(raw);
}

UnitAssetSummaryMeta extract_unit_summary_meta(const CpuDecodedUnitGlb& decoded) {
    UnitAssetSummaryMeta m{};
    std::memcpy(m.gltf_aabb_min, decoded.gltf_aabb_min, sizeof(m.gltf_aabb_min));
    std::memcpy(m.gltf_aabb_max, decoded.gltf_aabb_max, sizeof(m.gltf_aabb_max));
    std::memcpy(m.flu_aabb_min, decoded.flu_aabb_min, sizeof(m.flu_aabb_min));
    std::memcpy(m.flu_aabb_max, decoded.flu_aabb_max, sizeof(m.flu_aabb_max));
    std::memcpy(m.flu_half_extents_m, decoded.flu_half_extents_m, sizeof(m.flu_half_extents_m));
    m.total_triangle_count = decoded.total_triangle_count;
    m.node_names = decoded.node_names;
    return m;
}

} // namespace

void AssetAbortToken::cancel() noexcept {
    cancelled_.store(true, std::memory_order_release);
    std::vector<std::pair<std::uint64_t, std::function<void()>>> callbacks_copy;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        callbacks_copy.swap(wake_callbacks_);
    }
    for (auto& [id, cb] : callbacks_copy) {
        (void)id;
        if (cb) {
            cb();
        }
    }
}

void AssetAbortToken::add_wake_callback(std::uint64_t id, std::function<void()> cb) {
    bool invoke_now = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (cancelled_.load(std::memory_order_acquire)) {
            invoke_now = true;
        } else {
            wake_callbacks_.emplace_back(id, std::move(cb));
        }
    }
    if (invoke_now && cb) {
        cb();
    }
}

void AssetAbortToken::remove_wake_callback(std::uint64_t id) noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    wake_callbacks_.erase(
        std::remove_if(
            wake_callbacks_.begin(),
            wake_callbacks_.end(),
            [id](const auto& item) { return item.first == id; }),
        wake_callbacks_.end());
}

struct UnitAssetStreamBridge::Impl {
    struct Subscriber {
        std::uint64_t request_id = 0U;
        std::shared_ptr<AssetAbortToken> token;
        bool delivered = false;
    };

    struct InFlightJob {
        Sha256Digest hash{};
        std::mutex sub_mutex;
        std::vector<Subscriber> subscribers;
        std::atomic<bool> abort_job{false};
        std::atomic<bool> finished{false};

        std::mutex multi_mutex;
        CURLM* active_multi = nullptr;
    };

    explicit Impl(UnitAssetStreamConfig cfg)
        : config(std::move(cfg)),
          worker_pool(std::make_unique<M5WorkerPool>(config.worker_thread_count)) {
        config.base_url = trim_trailing_slash(std::move(config.base_url));
        if (config.ca_bundle_path.empty()) {
            config.ca_bundle_path = detect_default_ca_bundle();
        }
        config.range_chunk_bytes = std::max<std::uint32_t>(4096U, config.range_chunk_bytes);
        curl_global_init(CURL_GLOBAL_DEFAULT);
    }

    ~Impl() {
        shutting_down.store(true, std::memory_order_release);
        // Wake and abort every in-flight transfer before joining worker pool so destructor never stalls.
        std::vector<std::shared_ptr<InFlightJob>> jobs;
        {
            std::lock_guard<std::mutex> lock(jobs_mutex);
            jobs.reserve(inflight_jobs.size());
            for (const auto& [k, v] : inflight_jobs) {
                (void)k;
                jobs.push_back(v);
            }
        }
        for (const auto& job : jobs) {
            job->abort_job.store(true, std::memory_order_release);
            std::lock_guard<std::mutex> mlock(job->multi_mutex);
            if (job->active_multi != nullptr) {
                curl_multi_wakeup(job->active_multi);
            }
        }
        worker_pool.reset();
        curl_global_cleanup();
    }

    void push_completion(UnitAssetLoadResult&& res) {
        std::lock_guard<std::mutex> lock(completed_mutex);
        completed_queue.push_back(std::move(res));
    }

    void handle_subscriber_abort(const std::shared_ptr<InFlightJob>& job, std::uint64_t req_id) {
        bool should_emit_cancelled = false;
        bool should_abort_job = false;
        {
            std::lock_guard<std::mutex> slock(job->sub_mutex);
            if (!job->finished.load(std::memory_order_acquire)) {
                std::size_t remaining_active = 0U;
                for (Subscriber& sub : job->subscribers) {
                    if (sub.request_id == req_id && !sub.delivered) {
                        sub.delivered = true;
                        should_emit_cancelled = true;
                    } else if (!sub.delivered) {
                        if (sub.token && sub.token->is_cancelled()) {
                            sub.delivered = true;
                            UnitAssetLoadResult extra{};
                            extra.request_id = sub.request_id;
                            extra.asset_hash = job->hash;
                            extra.status = UnitAssetLoadStatus::Cancelled;
                            extra.diagnostic = "Cancelled via AssetAbortToken";
                            push_completion(std::move(extra));
                            aborts_completed.fetch_add(1U, std::memory_order_relaxed);
                        } else {
                            ++remaining_active;
                        }
                    }
                }
                if (remaining_active == 0U) {
                    should_abort_job = true;
                }
            }
        }

        if (should_emit_cancelled) {
            aborts_completed.fetch_add(1U, std::memory_order_relaxed);
            UnitAssetLoadResult res{};
            res.request_id = req_id;
            res.asset_hash = job->hash;
            res.status = UnitAssetLoadStatus::Cancelled;
            res.diagnostic = "Cancelled via AssetAbortToken";
            push_completion(std::move(res));
        }

        if (should_abort_job) {
            job->abort_job.store(true, std::memory_order_release);
            std::lock_guard<std::mutex> mlock(job->multi_mutex);
            if (job->active_multi != nullptr) {
                curl_multi_wakeup(job->active_multi);
            }
        }
    }

    struct FetchOutcome {
        UnitAssetLoadStatus status = UnitAssetLoadStatus::HttpError;
        std::uint32_t http_status = 0U;
        std::uint64_t bytes = 0U;
        std::string diagnostic;
    };

    FetchOutcome fetch_file_into_cache(
        const std::shared_ptr<InFlightJob>& job,
        const std::string& file_url) {
        file_fetches_started.fetch_add(1U, std::memory_order_relaxed);
        const std::filesystem::path src_path = decode_file_uri_to_path(file_url);
        std::ifstream ifs(src_path, std::ios::binary);
        if (!ifs.is_open()) {
            http_errors.fetch_add(1U, std::memory_order_relaxed);
            return FetchOutcome{
                UnitAssetLoadStatus::HttpError,
                404U,
                0U,
                "Local unit asset file missing: " + src_path.string(),
            };
        }

        DiskAssetLruCache::StagingTransaction tx = config.disk_cache->begin_write(job->hash);
        std::vector<std::uint8_t> buf(config.range_chunk_bytes);
        std::uint64_t total_read = 0U;
        while (ifs) {
            if (shutting_down.load(std::memory_order_acquire) || job->abort_job.load(std::memory_order_acquire)) {
                tx.abort();
                return FetchOutcome{UnitAssetLoadStatus::Cancelled, 0U, total_read, "Aborted during local file read"};
            }
            ifs.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
            const std::streamsize got = ifs.gcount();
            if (got > 0) {
                if (!tx.write_chunk(buf.data(), static_cast<std::size_t>(got))) {
                    const CachePutResult fail = tx.commit();
                    return FetchOutcome{
                        (fail.status == CachePutStatus::IntegrityFailure)
                            ? UnitAssetLoadStatus::IntegrityFailure
                            : UnitAssetLoadStatus::CacheError,
                        200U,
                        total_read,
                        fail.diagnostic,
                    };
                }
                total_read += static_cast<std::uint64_t>(got);
            }
        }

        const CachePutResult put = tx.commit();
        if (!put.ok()) {
            if (put.status == CachePutStatus::IntegrityFailure) {
                integrity_failures.fetch_add(1U, std::memory_order_relaxed);
                return FetchOutcome{UnitAssetLoadStatus::IntegrityFailure, 200U, total_read, put.diagnostic};
            }
            return FetchOutcome{UnitAssetLoadStatus::CacheError, 200U, total_read, put.diagnostic};
        }
        return FetchOutcome{UnitAssetLoadStatus::Ready, 200U, put.stored_bytes, {}};
    }

    FetchOutcome fetch_http_range_into_cache(
        const std::shared_ptr<InFlightJob>& job,
        const std::string& url) {
        http_downloads_started.fetch_add(1U, std::memory_order_relaxed);

        CURLM* multi = curl_multi_init();
        CURL* easy = curl_easy_init();
        if (multi == nullptr || easy == nullptr) {
            if (easy != nullptr) {
                curl_easy_cleanup(easy);
            }
            if (multi != nullptr) {
                curl_multi_cleanup(multi);
            }
            http_errors.fetch_add(1U, std::memory_order_relaxed);
            return FetchOutcome{UnitAssetLoadStatus::HttpError, 0U, 0U, "Failed to allocate libcurl handles"};
        }

        struct CleanupGuard {
            InFlightJob* j;
            CURLM* m;
            CURL* e;
            ~CleanupGuard() {
                {
                    std::lock_guard<std::mutex> mlock(j->multi_mutex);
                    j->active_multi = nullptr;
                }
                curl_multi_remove_handle(m, e);
                curl_easy_cleanup(e);
                curl_multi_cleanup(m);
            }
        } cleanup{job.get(), multi, easy};

        {
            std::lock_guard<std::mutex> mlock(job->multi_mutex);
            job->active_multi = multi;
        }

        DiskAssetLruCache::StagingTransaction tx = config.disk_cache->begin_write(job->hash);
        const std::uint64_t quota = config.disk_cache->quota_bytes();
        const std::uint64_t chunk_sz = config.range_chunk_bytes;

        struct SegmentState {
            InFlightJob* job = nullptr;
            DiskAssetLruCache::StagingTransaction* tx = nullptr;
            std::uint64_t segment_bytes = 0U;
            std::uint32_t header_http_status = 0U;
            bool write_failed = false;
            ParsedContentRange content_range{};
            std::atomic<bool>* shutting_down = nullptr;
        };

        auto write_cb = +[](char* ptr, std::size_t size, std::size_t nmemb, void* userdata) -> std::size_t {
            auto* st = static_cast<SegmentState*>(userdata);
            const std::size_t total = size * nmemb;
            if (st->shutting_down->load(std::memory_order_acquire) ||
                st->job->abort_job.load(std::memory_order_acquire)) {
                return 0U;
            }
            // Discard non-2xx HTTP error response bodies before touching staging disk I/O.
            if (st->header_http_status >= 400U) {
                return total;
            }
            if (!st->tx->write_chunk(ptr, total)) {
                st->write_failed = true;
                return 0U;
            }
            st->segment_bytes += static_cast<std::uint64_t>(total);
            return total;
        };

        auto header_cb = +[](char* buffer, std::size_t size, std::size_t nitems, void* userdata) -> std::size_t {
            auto* st = static_cast<SegmentState*>(userdata);
            const std::size_t total = size * nitems;
            std::string_view sv(buffer, total);
            while (!sv.empty() && (sv.back() == '\r' || sv.back() == '\n')) {
                sv.remove_suffix(1U);
            }
            if (starts_with_ci(sv, "HTTP/")) {
                const std::size_t sp = sv.find(' ');
                if (sp != std::string_view::npos && sp + 4U <= sv.size()) {
                    const std::string_view code_sv = sv.substr(sp + 1U, 3U);
                    if (std::isdigit(static_cast<unsigned char>(code_sv[0])) &&
                        std::isdigit(static_cast<unsigned char>(code_sv[1])) &&
                        std::isdigit(static_cast<unsigned char>(code_sv[2]))) {
                        st->header_http_status = static_cast<std::uint32_t>(
                            (code_sv[0] - '0') * 100 + (code_sv[1] - '0') * 10 + (code_sv[2] - '0'));
                        st->content_range = {};
                    }
                }
            }
            if (const ParsedContentRange parsed = parse_content_range_header(sv); parsed.valid) {
                st->content_range = parsed;
            }
            return total;
        };

        std::uint64_t offset = 0U;
        std::optional<std::uint64_t> total_expected;
        std::uint32_t last_http_code = 0U;
        bool transfer_done = false;

        while (!transfer_done) {
            if (shutting_down.load(std::memory_order_acquire) || job->abort_job.load(std::memory_order_acquire)) {
                tx.abort();
                return FetchOutcome{UnitAssetLoadStatus::Cancelled, last_http_code, offset, "Cancelled before HTTP Range request"};
            }

            const std::uint64_t req_end = offset + chunk_sz - 1ULL;
            const std::string range_str = std::to_string(offset) + "-" + std::to_string(req_end);

            SegmentState seg{};
            seg.job = job.get();
            seg.tx = &tx;
            seg.shutting_down = &shutting_down;

            curl_easy_reset(easy);
            curl_easy_setopt(easy, CURLOPT_URL, url.c_str());
            curl_easy_setopt(easy, CURLOPT_RANGE, range_str.c_str());
            curl_easy_setopt(easy, CURLOPT_USERAGENT, config.user_agent.c_str());
            curl_easy_setopt(easy, CURLOPT_FOLLOWLOCATION, 1L);
            curl_easy_setopt(easy, CURLOPT_MAXREDIRS, 3L);
            curl_easy_setopt(easy, CURLOPT_NOSIGNAL, 1L);
            curl_easy_setopt(easy, CURLOPT_CONNECTTIMEOUT_MS, static_cast<long>(config.request_timeout_ms));
            curl_easy_setopt(easy, CURLOPT_TIMEOUT_MS, static_cast<long>(config.request_timeout_ms));
            curl_easy_setopt(easy, CURLOPT_WRITEFUNCTION, write_cb);
            curl_easy_setopt(easy, CURLOPT_WRITEDATA, &seg);
            curl_easy_setopt(easy, CURLOPT_HEADERFUNCTION, header_cb);
            curl_easy_setopt(easy, CURLOPT_HEADERDATA, &seg);
            if (!config.ca_bundle_path.empty()) {
                curl_easy_setopt(easy, CURLOPT_CAINFO, config.ca_bundle_path.c_str());
            }

            curl_multi_add_handle(multi, easy);

            int still_running = 1;
            CURLcode easy_rc = CURLE_OK;
            while (still_running > 0) {
                if (shutting_down.load(std::memory_order_acquire) || job->abort_job.load(std::memory_order_acquire)) {
                    curl_multi_remove_handle(multi, easy);
                    tx.abort();
                    return FetchOutcome{
                        UnitAssetLoadStatus::Cancelled,
                        last_http_code,
                        offset,
                        "Cancelled in-flight HTTP Range transfer",
                    };
                }

                const CURLMcode mrc = curl_multi_perform(multi, &still_running);
                if (mrc != CURLM_OK) {
                    curl_multi_remove_handle(multi, easy);
                    tx.abort();
                    http_errors.fetch_add(1U, std::memory_order_relaxed);
                    return FetchOutcome{
                        UnitAssetLoadStatus::HttpError,
                        last_http_code,
                        offset,
                        std::string("curl_multi_perform error: ") + curl_multi_strerror(mrc),
                    };
                }

                int msgs_left = 0;
                while (CURLMsg* msg = curl_multi_info_read(multi, &msgs_left)) {
                    if (msg->msg == CURLMSG_DONE && msg->easy_handle == easy) {
                        easy_rc = msg->data.result;
                    }
                }

                if (still_running > 0) {
                    curl_multi_poll(multi, nullptr, 0, 200, nullptr);
                }
            }

            long resp_code = 0L;
            curl_easy_getinfo(easy, CURLINFO_RESPONSE_CODE, &resp_code);
            last_http_code = static_cast<std::uint32_t>(std::max<long>(0L, resp_code));
            curl_multi_remove_handle(multi, easy);

            if (shutting_down.load(std::memory_order_acquire) || job->abort_job.load(std::memory_order_acquire)) {
                tx.abort();
                return FetchOutcome{UnitAssetLoadStatus::Cancelled, last_http_code, offset, "Cancelled during HTTP Range chunk"};
            }

            if (seg.write_failed) {
                const CachePutResult fail = tx.commit();
                return FetchOutcome{
                    (fail.status == CachePutStatus::IntegrityFailure)
                        ? UnitAssetLoadStatus::IntegrityFailure
                        : UnitAssetLoadStatus::CacheError,
                    last_http_code,
                    offset,
                    fail.diagnostic,
                };
            }

            if (easy_rc != CURLE_OK) {
                tx.abort();
                http_errors.fetch_add(1U, std::memory_order_relaxed);
                return FetchOutcome{
                    UnitAssetLoadStatus::HttpError,
                    last_http_code,
                    offset,
                    std::string("libcurl transfer failed: ") + curl_easy_strerror(easy_rc),
                };
            }

            if (last_http_code == 206U) {
                http_range_chunks_fetched.fetch_add(1U, std::memory_order_relaxed);
                if (seg.content_range.valid) {
                    if (seg.content_range.start != offset) {
                        tx.abort();
                        http_errors.fetch_add(1U, std::memory_order_relaxed);
                        return FetchOutcome{
                            UnitAssetLoadStatus::HttpError,
                            206U,
                            offset,
                            "Server Content-Range offset mismatch (expected " + std::to_string(offset) +
                                ", got " + std::to_string(seg.content_range.start) + ")",
                        };
                    }
                    if (seg.content_range.total_bytes.has_value()) {
                        total_expected = seg.content_range.total_bytes;
                        if (*total_expected > quota) {
                            tx.abort();
                            return FetchOutcome{
                                UnitAssetLoadStatus::CacheError,
                                206U,
                                offset,
                                "Remote asset Content-Range total exceeds DiskAssetLruCache quota_bytes",
                            };
                        }
                    }
                }
                if (seg.segment_bytes == 0U) {
                    tx.abort();
                    http_errors.fetch_add(1U, std::memory_order_relaxed);
                    return FetchOutcome{
                        UnitAssetLoadStatus::HttpError,
                        206U,
                        offset,
                        "HTTP 206 returned empty Range body unexpectedly",
                    };
                }
                offset += seg.segment_bytes;
                if (total_expected.has_value()) {
                    if (offset >= *total_expected) {
                        transfer_done = true;
                    }
                } else if (seg.segment_bytes < chunk_sz) {
                    transfer_done = true;
                }
            } else if (last_http_code == 200U && offset == 0U) {
                // Origin ignored Range header and sent the full object cleanly in one response.
                offset = seg.segment_bytes;
                transfer_done = true;
            } else {
                tx.abort();
                http_errors.fetch_add(1U, std::memory_order_relaxed);
                return FetchOutcome{
                    UnitAssetLoadStatus::HttpError,
                    last_http_code,
                    offset,
                    "Unexpected HTTP status code " + std::to_string(last_http_code) + " for Range request",
                };
            }
        }

        const CachePutResult put = tx.commit();
        if (!put.ok()) {
            if (put.status == CachePutStatus::IntegrityFailure) {
                integrity_failures.fetch_add(1U, std::memory_order_relaxed);
                return FetchOutcome{UnitAssetLoadStatus::IntegrityFailure, last_http_code, offset, put.diagnostic};
            }
            return FetchOutcome{UnitAssetLoadStatus::CacheError, last_http_code, offset, put.diagnostic};
        }
        return FetchOutcome{UnitAssetLoadStatus::Ready, last_http_code, put.stored_bytes, {}};
    }

    void run_asset_job(const std::shared_ptr<InFlightJob>& job) {
        auto complete_all = [&](
                                UnitAssetLoadStatus status,
                                bool from_cache,
                                std::uint32_t http_code,
                                std::uint64_t bytes_tx,
                                std::string diag,
                                UnitAssetSummaryMeta meta,
                                std::optional<CpuDecodedUnitGlb> cpu_unit,
                                std::shared_ptr<void> prepared_payload) {
            std::vector<Subscriber> remaining;
            {
                std::lock_guard<std::mutex> jlock(jobs_mutex);
                const auto it = inflight_jobs.find(job->hash);
                if (it != inflight_jobs.end() && it->second.get() == job.get()) {
                    inflight_jobs.erase(it);
                }
                std::lock_guard<std::mutex> slock(job->sub_mutex);
                job->finished.store(true, std::memory_order_release);
                for (Subscriber& sub : job->subscribers) {
                    if (!sub.delivered) {
                        sub.delivered = true;
                        remaining.push_back(std::move(sub));
                    }
                }
                job->subscribers.clear();
            }

            const std::size_t rem_count = remaining.size();
            for (std::size_t idx = 0U; idx < rem_count; ++idx) {
                Subscriber& sub = remaining[idx];
                if (sub.token) {
                    sub.token->remove_wake_callback(sub.request_id);
                }

                const bool sub_cancelled = (sub.token && sub.token->is_cancelled());
                UnitAssetLoadResult r{};
                r.request_id = sub.request_id;
                r.asset_hash = job->hash;
                if (sub_cancelled || status == UnitAssetLoadStatus::Cancelled) {
                    r.status = UnitAssetLoadStatus::Cancelled;
                    r.diagnostic = diag.empty() ? "Cancelled via AssetAbortToken" : diag;
                    aborts_completed.fetch_add(1U, std::memory_order_relaxed);
                } else {
                    r.status = status;
                    r.loaded_from_disk_cache = from_cache;
                    r.http_status_code = http_code;
                    r.bytes_transferred = bytes_tx;
                    r.diagnostic = diag;
                    r.meta = meta;
                    r.prepared_payload = prepared_payload;
                    if (cpu_unit.has_value()) {
                        if (idx + 1U == rem_count) {
                            r.decoded_unit = std::move(cpu_unit);
                        } else {
                            r.decoded_unit = *cpu_unit;
                        }
                    }
                    if (status == UnitAssetLoadStatus::Ready) {
                        completed_ready.fetch_add(1U, std::memory_order_relaxed);
                    }
                }
                push_completion(std::move(r));
            }
        };

        if (shutting_down.load(std::memory_order_acquire) || job->abort_job.load(std::memory_order_acquire)) {
            complete_all(
                UnitAssetLoadStatus::Cancelled,
                false,
                0U,
                0U,
                "Cancelled before worker execution",
                {},
                std::nullopt,
                nullptr);
            return;
        }

        // 1. Check SHA-256-verified disk cache first (zero network traffic on hit).
        bool from_cache = false;
        std::uint32_t http_code = 0U;
        std::uint64_t bytes_tx = 0U;

        CacheGetResult cached = config.disk_cache->get(job->hash);
        if (cached.hit()) {
            from_cache = true;
            bytes_tx = cached.bytes.size();
            cache_hits.fetch_add(1U, std::memory_order_relaxed);
        } else {
            // 2. Fetch over `HTTP Range` or `file://` into `DiskAssetLruCache`.
            const std::string hex = sha256_to_hex(job->hash);
            const std::string url = config.base_url + "/" + hex + ".glb";
            FetchOutcome fetched{};
            if (url.rfind("file://", 0U) == 0U) {
                fetched = fetch_file_into_cache(job, url);
            } else {
                fetched = fetch_http_range_into_cache(job, url);
            }

            if (fetched.status != UnitAssetLoadStatus::Ready) {
                complete_all(
                    fetched.status,
                    false,
                    fetched.http_status,
                    fetched.bytes,
                    std::move(fetched.diagnostic),
                    {},
                    std::nullopt,
                    nullptr);
                return;
            }

            http_code = fetched.http_status;
            bytes_tx = fetched.bytes;

            cached = config.disk_cache->get(job->hash);
            if (!cached.hit()) {
                integrity_failures.fetch_add(1U, std::memory_order_relaxed);
                complete_all(
                    UnitAssetLoadStatus::IntegrityFailure,
                    false,
                    http_code,
                    bytes_tx,
                    cached.diagnostic.empty() ? "Post-commit disk read SHA-256 failed" : cached.diagnostic,
                    {},
                    std::nullopt,
                    nullptr);
                return;
            }
        }

        if (shutting_down.load(std::memory_order_acquire) || job->abort_job.load(std::memory_order_acquire)) {
            complete_all(
                UnitAssetLoadStatus::Cancelled,
                from_cache,
                http_code,
                bytes_tx,
                "Cancelled before worker glTF decode",
                {},
                std::nullopt,
                nullptr);
            return;
        }

        // 3. Decode binary `.glb / KTX2` cleanly via `CesiumGltfReader` on worker thread.
        CpuDecodedUnitGlb decoded{};
        std::string decode_err;
        if (decode_unit_glb_bytes_abi(cached.bytes.data(), cached.bytes.size(), decoded, decode_err) != AbiStatus::Ok) {
            decode_errors.fetch_add(1U, std::memory_order_relaxed);
            complete_all(
                UnitAssetLoadStatus::DecodeError,
                from_cache,
                http_code,
                bytes_tx,
                std::move(decode_err),
                {},
                std::nullopt,
                nullptr);
            return;
        }

        UnitAssetSummaryMeta meta = extract_unit_summary_meta(decoded);

        // 4. Optional dependency-inverted worker preparation (e.g. Filament `SurfaceOrientation` packing).
        std::shared_ptr<void> prepared_payload;
        std::optional<CpuDecodedUnitGlb> raw_decoded;
        if (config.prepare_in_worker_thread) {
            prepared_payload = config.prepare_in_worker_thread(std::move(decoded));
            if (!prepared_payload) {
                decode_errors.fetch_add(1U, std::memory_order_relaxed);
                complete_all(
                    UnitAssetLoadStatus::DecodeError,
                    from_cache,
                    http_code,
                    bytes_tx,
                    "Worker mesh preparer returned null payload",
                    meta,
                    std::nullopt,
                    nullptr);
                return;
            }
        } else {
            raw_decoded = std::move(decoded);
        }

        complete_all(
            UnitAssetLoadStatus::Ready,
            from_cache,
            http_code,
            bytes_tx,
            {},
            std::move(meta),
            std::move(raw_decoded),
            std::move(prepared_payload));
    }

    UnitAssetStreamConfig config;
    std::unique_ptr<M5WorkerPool> worker_pool;
    std::atomic<bool> shutting_down{false};
    std::atomic<std::uint64_t> next_request_id{1U};

    mutable std::mutex jobs_mutex;
    std::unordered_map<Sha256Digest, std::shared_ptr<InFlightJob>, Sha256DigestHash> inflight_jobs;

    mutable std::mutex completed_mutex;
    std::vector<UnitAssetLoadResult> completed_queue;

    std::atomic<std::uint64_t> requests_submitted{0U};
    std::atomic<std::uint64_t> single_flight_coalesced{0U};
    std::atomic<std::uint64_t> cache_hits{0U};
    std::atomic<std::uint64_t> http_downloads_started{0U};
    std::atomic<std::uint64_t> http_range_chunks_fetched{0U};
    std::atomic<std::uint64_t> file_fetches_started{0U};
    std::atomic<std::uint64_t> aborts_completed{0U};
    std::atomic<std::uint64_t> http_errors{0U};
    std::atomic<std::uint64_t> integrity_failures{0U};
    std::atomic<std::uint64_t> decode_errors{0U};
    std::atomic<std::uint64_t> completed_ready{0U};
};

AbiStatus UnitAssetStreamBridge::create_abi(
    UnitAssetStreamConfig config,
    std::unique_ptr<UnitAssetStreamBridge>& out_bridge,
    std::string& out_error) noexcept {
    return run_abi_boundary(out_error, [&]() {
        if (!config.disk_cache) {
            throw std::invalid_argument("UnitAssetStreamBridge requires a non-null disk_cache");
        }
        if (config.base_url.empty()) {
            throw std::invalid_argument("UnitAssetStreamBridge requires a non-empty base_url");
        }
        const bool supported_scheme =
            (config.base_url.rfind("http://", 0U) == 0U) ||
            (config.base_url.rfind("https://", 0U) == 0U) ||
            (config.base_url.rfind("file://", 0U) == 0U);
        if (!supported_scheme) {
            throw std::invalid_argument(
                "UnitAssetStreamBridge base_url must use http://, https://, or file:// scheme: " + config.base_url);
        }
        auto impl = std::make_shared<Impl>(std::move(config));
        out_bridge = std::unique_ptr<UnitAssetStreamBridge>(new UnitAssetStreamBridge(std::move(impl)));
    });
}

UnitAssetStreamBridge::UnitAssetStreamBridge(std::shared_ptr<Impl> impl) noexcept
    : impl_(std::move(impl)) {}

UnitAssetStreamBridge::~UnitAssetStreamBridge() = default;

std::uint64_t UnitAssetStreamBridge::request_asset(
    const Sha256Digest& asset_hash,
    std::shared_ptr<AssetAbortToken> abort_token) noexcept {
    const std::uint64_t req_id = impl_->next_request_id.fetch_add(1U, std::memory_order_relaxed);
    impl_->requests_submitted.fetch_add(1U, std::memory_order_relaxed);

    if (is_zero_sha256(asset_hash)) {
        UnitAssetLoadResult r{};
        r.request_id = req_id;
        r.asset_hash = asset_hash;
        r.status = UnitAssetLoadStatus::InvalidZeroHash;
        r.diagnostic = "All-zero SHA-256 glb_asset_hash rejected Fail-Fast";
        impl_->push_completion(std::move(r));
        return req_id;
    }

    if (abort_token && abort_token->is_cancelled()) {
        impl_->aborts_completed.fetch_add(1U, std::memory_order_relaxed);
        UnitAssetLoadResult r{};
        r.request_id = req_id;
        r.asset_hash = asset_hash;
        r.status = UnitAssetLoadStatus::Cancelled;
        r.diagnostic = "Already cancelled prior to request submission";
        impl_->push_completion(std::move(r));
        return req_id;
    }

    std::shared_ptr<Impl::InFlightJob> job_to_launch;
    {
        std::lock_guard<std::mutex> jlock(impl_->jobs_mutex);
        auto it = impl_->inflight_jobs.find(asset_hash);
        if (it == impl_->inflight_jobs.end()) {
            job_to_launch = std::make_shared<Impl::InFlightJob>();
            job_to_launch->hash = asset_hash;
            impl_->inflight_jobs.emplace(asset_hash, job_to_launch);
            it = impl_->inflight_jobs.find(asset_hash);
        } else {
            impl_->single_flight_coalesced.fetch_add(1U, std::memory_order_relaxed);
        }

        const std::shared_ptr<Impl::InFlightJob>& job = it->second;
        {
            std::lock_guard<std::mutex> slock(job->sub_mutex);
            job->subscribers.push_back(Impl::Subscriber{req_id, abort_token, false});
        }

        if (abort_token) {
            std::weak_ptr<Impl> weak_impl = impl_;
            std::weak_ptr<Impl::InFlightJob> weak_job = job;
            abort_token->add_wake_callback(req_id, [weak_impl, weak_job, req_id]() {
                if (auto locked_impl = weak_impl.lock()) {
                    if (auto locked_job = weak_job.lock()) {
                        locked_impl->handle_subscriber_abort(locked_job, req_id);
                    }
                }
            });
        }
    }

    if (job_to_launch) {
        Impl* raw_impl = impl_.get();
        impl_->worker_pool->enqueue([raw_impl, job_to_launch]() {
            raw_impl->run_asset_job(job_to_launch);
        });
    }

    return req_id;
}

std::size_t UnitAssetStreamBridge::drain_completed(std::vector<UnitAssetLoadResult>& out_results) noexcept {
    std::lock_guard<std::mutex> lock(impl_->completed_mutex);
    const std::size_t n = impl_->completed_queue.size();
    if (n == 0U) {
        return 0U;
    }
    out_results.reserve(out_results.size() + n);
    for (UnitAssetLoadResult& r : impl_->completed_queue) {
        out_results.push_back(std::move(r));
    }
    impl_->completed_queue.clear();
    return n;
}

UnitAssetStreamStats UnitAssetStreamBridge::stats() const noexcept {
    UnitAssetStreamStats s{};
    s.requests_submitted = impl_->requests_submitted.load(std::memory_order_relaxed);
    s.single_flight_coalesced = impl_->single_flight_coalesced.load(std::memory_order_relaxed);
    s.cache_hits = impl_->cache_hits.load(std::memory_order_relaxed);
    s.http_downloads_started = impl_->http_downloads_started.load(std::memory_order_relaxed);
    s.http_range_chunks_fetched = impl_->http_range_chunks_fetched.load(std::memory_order_relaxed);
    s.file_fetches_started = impl_->file_fetches_started.load(std::memory_order_relaxed);
    s.aborts_completed = impl_->aborts_completed.load(std::memory_order_relaxed);
    s.http_errors = impl_->http_errors.load(std::memory_order_relaxed);
    s.integrity_failures = impl_->integrity_failures.load(std::memory_order_relaxed);
    s.decode_errors = impl_->decode_errors.load(std::memory_order_relaxed);
    s.completed_ready = impl_->completed_ready.load(std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> jlock(impl_->jobs_mutex);
        s.inflight_job_count = impl_->inflight_jobs.size();
    }
    {
        std::lock_guard<std::mutex> clock(impl_->completed_mutex);
        s.pending_completion_count = impl_->completed_queue.size();
    }
    if (impl_->config.disk_cache) {
        const DiskAssetCacheStats cs = impl_->config.disk_cache->stats();
        s.cache_used_bytes = cs.used_bytes;
        s.cache_quota_bytes = cs.quota_bytes;
        s.cache_integrity_failures = cs.integrity_failures;
    }
    return s;
}

} // namespace our::viewport
