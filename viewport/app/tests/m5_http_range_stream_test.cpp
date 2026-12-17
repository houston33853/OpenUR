#include "disk_asset_lru_cache.hpp"
#include "filament_mesh_packer.hpp"
#include "sha256.hpp"
#include "unit_asset_generator.hpp"
#include "unit_asset_stream_bridge.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <vector>

#if defined(_WIN32)
    #include <winsock2.h>
    #include <ws2tcpip.h>
#else
    #include <arpa/inet.h>
    #include <csignal>
    #include <netinet/in.h>
    #include <poll.h>
    #include <sys/socket.h>
    #include <unistd.h>
#endif

namespace {

using namespace our::viewport;
using namespace our::viewport::tools;

void require_true(bool cond, const std::string& msg) {
    if (!cond) {
        throw std::runtime_error("ASSERTION FAILED: " + msg);
    }
}

struct ScopedTempDir {
    std::filesystem::path path;

    explicit ScopedTempDir(std::string_view prefix) {
        const auto base = std::filesystem::temp_directory_path();
#if !defined(_WIN32)
        const auto pid = static_cast<unsigned long>(::getpid());
#else
        const unsigned long pid = 1UL;
#endif
        path = base / (std::string(prefix) + "_" + std::to_string(pid));
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
        std::filesystem::create_directories(path);
    }

    ~ScopedTempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

#if !defined(_WIN32)
/// Minimal multi-threaded HTTP/1.1 (`206 Partial Content`, `404`, `500`, throttled/tarpitted routes) test server.
class LocalHttpRangeTestServer final {
public:
    struct RouteBehavior {
        std::vector<std::uint8_t> body;
        std::uint32_t forced_status = 0U; // 0 = normal 200/206 serving, 404/500 = error
        std::uint32_t per_request_delay_ms = 0U;
        std::uint32_t tarpit_before_body_ms = 0U;
        std::atomic<std::uint64_t> request_count{0U};
        std::atomic<std::uint64_t> range_206_count{0U};
        std::atomic<std::uint64_t> first_byte_offset_requests{0U};
    };

    LocalHttpRangeTestServer() {
        std::signal(SIGPIPE, SIG_IGN);
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        require_true(listen_fd_ >= 0, "Failed to create test HTTP server socket");

        int opt = 1;
        ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0; // ephemeral loopback port
        require_true(
            ::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0,
            "Failed to bind local HTTP range test server");
        require_true(::listen(listen_fd_, 64) == 0, "Failed to listen on local HTTP range test server");

        socklen_t len = sizeof(addr);
        require_true(
            ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len) == 0,
            "getsockname failed on local HTTP range test server");
        port_ = ntohs(addr.sin_port);

        accept_thread_ = std::thread([this]() { accept_loop(); });
    }

    ~LocalHttpRangeTestServer() {
        stopping_.store(true, std::memory_order_release);
        if (listen_fd_ >= 0) {
            ::shutdown(listen_fd_, SHUT_RDWR);
            ::close(listen_fd_);
            listen_fd_ = -1;
        }
        if (accept_thread_.joinable()) {
            accept_thread_.join();
        }
        std::vector<std::thread> workers;
        {
            std::lock_guard<std::mutex> lock(workers_mutex_);
            workers.swap(conn_threads_);
        }
        for (std::thread& t : workers) {
            if (t.joinable()) {
                t.join();
            }
        }
    }

    std::string base_url() const {
        return "http://127.0.0.1:" + std::to_string(port_) + "/v1";
    }

    std::shared_ptr<RouteBehavior> register_blob(const Sha256Digest& hash, std::vector<std::uint8_t> bytes) {
        auto route = std::make_shared<RouteBehavior>();
        route->body = std::move(bytes);
        std::lock_guard<std::mutex> lock(routes_mutex_);
        routes_.emplace("/v1/" + sha256_to_hex(hash) + ".glb", route);
        return route;
    }

    std::shared_ptr<RouteBehavior> register_error(const Sha256Digest& hash, std::uint32_t http_code) {
        auto route = std::make_shared<RouteBehavior>();
        route->forced_status = http_code;
        std::lock_guard<std::mutex> lock(routes_mutex_);
        routes_.emplace("/v1/" + sha256_to_hex(hash) + ".glb", route);
        return route;
    }

private:
    void accept_loop() {
        while (!stopping_.load(std::memory_order_acquire)) {
            pollfd pfd{};
            pfd.fd = listen_fd_;
            pfd.events = POLLIN;
            const int prc = ::poll(&pfd, 1, 20);
            if (prc <= 0) {
                continue;
            }
            sockaddr_in peer{};
            socklen_t plen = sizeof(peer);
            const int client_fd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&peer), &plen);
            if (client_fd < 0) {
                continue;
            }
#if defined(SO_NOSIGPIPE)
            int one = 1;
            ::setsockopt(client_fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
            std::lock_guard<std::mutex> lock(workers_mutex_);
            conn_threads_.emplace_back([this, client_fd]() { handle_connection(client_fd); });
        }
    }

    static bool send_all(int fd, const void* data, std::size_t len) {
        const auto* ptr = static_cast<const char*>(data);
        std::size_t sent = 0U;
        int flags = 0;
#if defined(MSG_NOSIGNAL)
        flags |= MSG_NOSIGNAL;
#endif
        while (sent < len) {
            const ssize_t n = ::send(fd, ptr + sent, len - sent, flags);
            if (n <= 0) {
                return false;
            }
            sent += static_cast<std::size_t>(n);
        }
        return true;
    }

    void sleep_interruptible(std::uint32_t ms) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
        while (!stopping_.load(std::memory_order_acquire) && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    void handle_connection(int fd) {
        struct FdCloser {
            int f;
            ~FdCloser() {
                if (f >= 0) {
                    ::shutdown(f, SHUT_RDWR);
                    ::close(f);
                }
            }
        } closer{fd};

        std::string req_buf;
        req_buf.reserve(1024U);
        char tmp[1024];

        // Support HTTP/1.1 Keep-Alive across sequential Range chunk requests!
        while (!stopping_.load(std::memory_order_acquire)) {
            std::size_t hdr_end = req_buf.find("\r\n\r\n");
            while (hdr_end == std::string::npos) {
                pollfd pfd{};
                pfd.fd = fd;
                pfd.events = POLLIN;
                const int prc = ::poll(&pfd, 1, 50);
                if (prc < 0) {
                    return;
                }
                if (prc == 0) {
                    if (stopping_.load(std::memory_order_acquire)) {
                        return;
                    }
                    continue;
                }
                const ssize_t got = ::recv(fd, tmp, sizeof(tmp), 0);
                if (got <= 0) {
                    return;
                }
                req_buf.append(tmp, static_cast<std::size_t>(got));
                hdr_end = req_buf.find("\r\n\r\n");
            }

            const std::string request = req_buf.substr(0U, hdr_end + 4U);
            req_buf.erase(0U, hdr_end + 4U);

            const std::size_t line_end = request.find("\r\n");
            const std::string request_line = request.substr(0U, line_end);
            const std::size_t sp1 = request_line.find(' ');
            const std::size_t sp2 = (sp1 == std::string::npos) ? std::string::npos : request_line.find(' ', sp1 + 1U);
            if (sp1 == std::string::npos || sp2 == std::string::npos) {
                const std::string bad = "HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
                send_all(fd, bad.data(), bad.size());
                return;
            }
            const std::string path = request_line.substr(sp1 + 1U, sp2 - sp1 - 1U);

            std::shared_ptr<RouteBehavior> route;
            {
                std::lock_guard<std::mutex> lock(routes_mutex_);
                if (const auto it = routes_.find(path); it != routes_.end()) {
                    route = it->second;
                }
            }
            if (!route) {
                const std::string resp =
                    "HTTP/1.1 404 Not Found\r\nContent-Length: 9\r\nConnection: keep-alive\r\n\r\nNot Found";
                if (!send_all(fd, resp.data(), resp.size())) {
                    return;
                }
                continue;
            }

            route->request_count.fetch_add(1U, std::memory_order_relaxed);

            // Parse optional `Range: bytes=start-end` case-insensitively.
            std::optional<std::pair<std::uint64_t, std::uint64_t>> byte_range;
            {
                std::size_t pos = line_end + 2U;
                while (pos < hdr_end) {
                    const std::size_t next = request.find("\r\n", pos);
                    const std::string_view line(request.data() + pos, next - pos);
                    std::string lower;
                    lower.reserve(line.size());
                    for (char ch : line) {
                        lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
                    }
                    if (lower.rfind("range:", 0U) == 0U) {
                        const std::size_t eq = lower.find("bytes=");
                        if (eq != std::string::npos) {
                            const std::string spec = lower.substr(eq + 6U);
                            const std::size_t dash = spec.find('-');
                            if (dash != std::string::npos && dash > 0U) {
                                const auto start = std::stoull(spec.substr(0U, dash));
                                const std::string end_s = spec.substr(dash + 1U);
                                const std::uint64_t end =
                                    end_s.empty() ? std::numeric_limits<std::uint64_t>::max() : std::stoull(end_s);
                                byte_range = std::make_pair(start, end);
                                if (start == 0U) {
                                    route->first_byte_offset_requests.fetch_add(1U, std::memory_order_relaxed);
                                }
                            }
                        }
                    }
                    pos = next + 2U;
                }
            }

            if (route->tarpit_before_body_ms > 0U) {
                sleep_interruptible(route->tarpit_before_body_ms);
            } else if (route->per_request_delay_ms > 0U) {
                sleep_interruptible(route->per_request_delay_ms);
            }
            if (stopping_.load(std::memory_order_acquire)) {
                return;
            }

            if (route->forced_status != 0U) {
                const std::string msg = "Err";
                const std::string hdr =
                    "HTTP/1.1 " + std::to_string(route->forced_status) + " Error\r\n" +
                    "Content-Length: " + std::to_string(msg.size()) + "\r\nConnection: keep-alive\r\n\r\n" + msg;
                if (!send_all(fd, hdr.data(), hdr.size())) {
                    return;
                }
                continue;
            }

            const std::uint64_t total_len = route->body.size();
            if (byte_range.has_value()) {
                const std::uint64_t s = byte_range->first;
                const std::uint64_t e = std::min<std::uint64_t>(byte_range->second, total_len - 1U);
                if (s >= total_len || e < s) {
                    const std::string hdr =
                        "HTTP/1.1 416 Range Not Satisfiable\r\nContent-Range: bytes */" +
                        std::to_string(total_len) + "\r\nContent-Length: 0\r\n\r\n";
                    if (!send_all(fd, hdr.data(), hdr.size())) {
                        return;
                    }
                    continue;
                }
                route->range_206_count.fetch_add(1U, std::memory_order_relaxed);
                const std::size_t slice_len = static_cast<std::size_t>(e - s + 1U);
                const std::string hdr =
                    "HTTP/1.1 206 Partial Content\r\n"
                    "Accept-Ranges: bytes\r\n"
                    "Content-Type: model/gltf-binary\r\n"
                    "Content-Range: bytes " + std::to_string(s) + "-" + std::to_string(e) + "/" +
                    std::to_string(total_len) + "\r\n"
                    "Content-Length: " + std::to_string(slice_len) + "\r\n"
                    "Connection: keep-alive\r\n\r\n";
                if (!send_all(fd, hdr.data(), hdr.size()) ||
                    !send_all(fd, route->body.data() + s, slice_len)) {
                    return;
                }
            } else {
                const std::string hdr =
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: model/gltf-binary\r\n"
                    "Content-Length: " + std::to_string(total_len) + "\r\n"
                    "Connection: keep-alive\r\n\r\n";
                if (!send_all(fd, hdr.data(), hdr.size()) ||
                    !send_all(fd, route->body.data(), total_len)) {
                    return;
                }
            }
        }
    }

    int listen_fd_ = -1;
    std::uint16_t port_ = 0U;
    std::atomic<bool> stopping_{false};
    std::thread accept_thread_;

    std::mutex routes_mutex_;
    std::unordered_map<std::string, std::shared_ptr<RouteBehavior>> routes_;

    std::mutex workers_mutex_;
    std::vector<std::thread> conn_threads_;
};
#endif

std::vector<UnitAssetLoadResult> wait_for_requests(
    UnitAssetStreamBridge& bridge,
    std::size_t expected_count,
    std::uint32_t timeout_ms = 8000U) {
    std::vector<UnitAssetLoadResult> collected;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (collected.size() < expected_count) {
        bridge.drain_completed(collected);
        if (collected.size() >= expected_count) {
            break;
        }
        require_true(
            std::chrono::steady_clock::now() < deadline,
            "Timed out waiting for UnitAssetStreamBridge completions (" +
                std::to_string(collected.size()) + "/" + std::to_string(expected_count) + ")");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return collected;
}

void verify_worker_packed_surface_orientation(const UnitAssetLoadResult& res) {
    require_true(res.prepared_payload != nullptr, "Worker prepare hook must populate prepared_payload");
    const auto bundle = std::static_pointer_cast<const WorkerPackedMeshBundle>(res.prepared_payload);
    require_true(!bundle->primitives.empty(), "WorkerPackedMeshBundle must contain primitives");
    require_true(bundle->images.size() == 1U, "Expected 1 decoded RGBA8 image");
    require_true(
        bundle->images[0].width == 64U && bundle->images[0].height == 64U &&
            bundle->images[0].pixels.size() == 64U * 64U * 4U,
        "Decoded RGBA8 image dimensions mismatch");

    // Verify Filament `SurfaceOrientation` tangent quaternions were genuinely packed off-main-thread.
    bool has_nonzero_quat = false;
    for (const PackedPbrVertex& v : bundle->primitives[0].vertices) {
        if (v.tangent_quat.x != 0 || v.tangent_quat.y != 0 || v.tangent_quat.z != 0 || v.tangent_quat.w != 0) {
            has_nonzero_quat = true;
            break;
        }
    }
    require_true(has_nonzero_quat, "SurfaceOrientation tangent quaternions must be non-zero");
}

#if defined(__APPLE__)
void test_macos_dylib_symbol_isolation() {
    const std::string cmd = std::string("nm -gU \"") + OUR_CESIUM_TILES_LIB_PATH + "\"";
    FILE* pipe = ::popen(cmd.c_str(), "r");
    require_true(pipe != nullptr, "Failed to run nm -gU on our_cesium_tiles");
    char line[1024];
    std::size_t exported_count = 0U;
    while (std::fgets(line, sizeof(line), pipe) != nullptr) {
        const std::string s(line);
        if (s.find(" T ") != std::string::npos || s.find(" S ") != std::string::npos) {
            require_true(
                s.find("__ZN3our8viewport") != std::string::npos ||
                    s.find("__ZNK3our8viewport") != std::string::npos,
                "Third-party symbol leaked out of our_cesium_tiles: " + s);
            ++exported_count;
        }
    }
    const int rc = ::pclose(pipe);
    require_true(rc == 0 && exported_count > 0U, "nm -gU check failed for our_cesium_tiles");
    std::cout << "[2.1b.2b] Exit Criterion (3): nm -gU confirmed zero third-party exports across "
              << exported_count << " allowlisted our_cesium_tiles symbols\n";
}
#endif

} // namespace

int main() {
    try {
        ScopedTempDir temp("our_m5_range_stream_2_1b_2b");

        // Build test specs via offline asset generator (`our_unit_asset_gen`), including genuine `KTX2 BasisU`!
        std::vector<UnitGlbBuildSpec> specs = default_reference_unit_asset_specs();
        require_true(specs.size() >= 6U, "Expected reference unit specs");
        // Upgrade asset[0] to genuine `KTX2 (KHR_texture_basisu)` UASTC to prove KTX2 decoding end-to-end!
        specs[0].texture_format = UnitGlbTextureFormat::Ktx2BasisU;

        const GeneratedUnitAssetPackManifest pack =
            generate_unit_asset_pack(temp.path / "origin_repo", specs);
        require_true(pack.assets.size() == specs.size(), "Generated asset count mismatch");

        auto read_bytes = [](const std::filesystem::path& p) {
            std::FILE* f = std::fopen(p.string().c_str(), "rb");
            require_true(f != nullptr, "Failed to open generated GLB");
            std::fseek(f, 0, SEEK_END);
            const auto sz = static_cast<std::size_t>(std::ftell(f));
            std::fseek(f, 0, SEEK_SET);
            std::vector<std::uint8_t> out(sz);
            if (sz > 0U) {
                require_true(std::fread(out.data(), 1U, sz, f) == sz, "Failed reading GLB");
            }
            std::fclose(f);
            return out;
        };

        std::vector<std::vector<std::uint8_t>> raw_glbs(pack.assets.size());
        for (std::size_t i = 0U; i < pack.assets.size(); ++i) {
            raw_glbs[i] = read_bytes(pack.assets[i].glb_path);
        }

        const std::thread::id main_thread_id = std::this_thread::get_id();
        std::atomic<std::uint32_t> worker_pack_invocations{0U};
        std::atomic<bool> packed_on_worker_only{true};

        auto worker_preparer = [&](CpuDecodedUnitGlb&& unit) -> std::shared_ptr<void> {
            if (std::this_thread::get_id() == main_thread_id) {
                packed_on_worker_only.store(false, std::memory_order_release);
            }
            worker_pack_invocations.fetch_add(1U, std::memory_order_relaxed);
            return std::make_shared<WorkerPackedMeshBundle>(
                pack_decoded_tile_tangents(std::move(unit.mesh_payload)));
        };

#if !defined(_WIN32)
        LocalHttpRangeTestServer server;
        auto route_ktx2 = server.register_blob(pack.assets[0].sha256, raw_glbs[0]);
        auto route_uav100 = server.register_blob(pack.assets[1].sha256, raw_glbs[1]);
        route_uav100->per_request_delay_ms = 8U;
        auto route_tarpit = server.register_blob(pack.assets[2].sha256, raw_glbs[2]);
        route_tarpit->tarpit_before_body_ms = 2500U;
        auto route_partial_abort = server.register_blob(pack.assets[3].sha256, raw_glbs[3]);
        route_partial_abort->per_request_delay_ms = 30U;

        // Fault routes: 404, 500, and 1-bit wire corruption under asset[4]'s true SHA-256!
        const Sha256Digest missing_hash = compute_sha256("missing_asset_404", 17U);
        const Sha256Digest error_500_hash = compute_sha256("server_error_500", 16U);
        (void)server.register_error(missing_hash, 404U);
        (void)server.register_error(error_500_hash, 500U);

        std::vector<std::uint8_t> tampered_wire = raw_glbs[4];
        tampered_wire[tampered_wire.size() / 2U] ^= 0x01U;
        auto route_tampered = server.register_blob(pack.assets[4].sha256, std::move(tampered_wire));

        const std::uint64_t quota_bytes = 512ULL * 1024ULL;
        auto cache = DiskAssetLruCache::create({temp.path / "client_asset_cache", quota_bytes});

        UnitAssetStreamConfig cfg{};
        cfg.base_url = server.base_url();
        cfg.disk_cache = cache;
        cfg.worker_thread_count = 4U;
        cfg.range_chunk_bytes = 4096U; // Force multi-chunk HTTP `206 Partial Content` streaming!
        cfg.request_timeout_ms = 10000U;
        cfg.prepare_in_worker_thread = worker_preparer;

        auto bridge = UnitAssetStreamBridge::create(cfg);

        // ------------------------------------------------------------------
        // Test A: Segmented HTTP `206` Range + real KTX2 BasisU transcoding + SurfaceOrientation packing
        // ------------------------------------------------------------------
        {
            const std::uint64_t id_ktx2 = bridge->request_asset(pack.assets[0].sha256);
            const auto results = wait_for_requests(*bridge, 1U);
            require_true(results.size() == 1U && results[0].request_id == id_ktx2, "Missing KTX2 result");
            require_true(
                results[0].status == UnitAssetLoadStatus::Ready &&
                    results[0].http_status_code == 206U &&
                    !results[0].loaded_from_disk_cache,
                "Expected Ready via HTTP 206 Range for KTX2 unit asset");
            require_true(
                route_ktx2->range_206_count.load() >= 4U,
                "Expected >= 4 HTTP 206 Range chunks for 4 KiB chunked KTX2 GLB");
            require_true(packed_on_worker_only.load(), "Worker preparer ran on main thread unexpectedly");
            verify_worker_packed_surface_orientation(results[0]);

            // Repeat request -> must hit `DiskAssetLruCache` with ZERO HTTP requests!
            const std::uint64_t reqs_before = route_ktx2->request_count.load();
            (void)bridge->request_asset(pack.assets[0].sha256);
            const auto cached_res = wait_for_requests(*bridge, 1U);
            require_true(
                cached_res[0].status == UnitAssetLoadStatus::Ready &&
                    cached_res[0].loaded_from_disk_cache &&
                    route_ktx2->request_count.load() == reqs_before,
                "Second fetch must hit SHA-256 disk cache with 0 HTTP requests");
            verify_worker_packed_surface_orientation(cached_res[0]);
            std::cout << "[2.1b.2b] Verified HTTP 206 Range streaming (" << route_ktx2->range_206_count.load()
                      << " chunks) + KTX2 BasisU decode + worker SurfaceOrientation tangent packing\n";
        }

        // ------------------------------------------------------------------
        // Test B: Exit Criterion ① — 100 concurrent same-hash requests coalesce into ONE HTTP download!
        // ------------------------------------------------------------------
        {
            const std::uint32_t workers_before = worker_pack_invocations.load();
            constexpr std::size_t kBurst = 100U;
            std::vector<std::uint64_t> ids(kBurst, 0U);

            // Blast 100 requests from 8 concurrent threads simultaneously to stress single-flight races!
            std::vector<std::thread> callers;
            for (std::size_t t = 0U; t < 8U; ++t) {
                callers.emplace_back([&, t]() {
                    for (std::size_t i = t; i < kBurst; i += 8U) {
                        ids[i] = bridge->request_asset(pack.assets[1].sha256);
                    }
                });
            }
            for (std::thread& th : callers) {
                th.join();
            }

            const auto results = wait_for_requests(*bridge, kBurst);
            require_true(results.size() == kBurst, "Expected all 100 coalesced subscribers to complete");
            for (const UnitAssetLoadResult& r : results) {
                require_true(r.status == UnitAssetLoadStatus::Ready, "Coalesced request failed");
                verify_worker_packed_surface_orientation(r);
            }

            require_true(
                route_uav100->first_byte_offset_requests.load() == 1U,
                "100 concurrent requests MUST initiate exactly 1 HTTP Range download (offset=0 count = " +
                    std::to_string(route_uav100->first_byte_offset_requests.load()) + ")");
            require_true(
                worker_pack_invocations.load() == workers_before + 1U,
                "100 concurrent requests should decode & pack SurfaceOrientation only ONCE");
            std::cout << "[2.1b.2b] Exit Criterion (1): 100 concurrent requests triggered exactly 1 HTTP download "
                         "& 1 glTF+SurfaceOrientation decode ("
                      << route_uav100->range_206_count.load() << " chunks)\n";
        }

        // ------------------------------------------------------------------
        // Test C: Exit Criterion ② — `AssetAbortToken` aborts slow 2.5s tarpit HTTP request in < 50 ms!
        // ------------------------------------------------------------------
        {
            auto abort_tok = std::make_shared<AssetAbortToken>();
            (void)bridge->request_asset(pack.assets[2].sha256, abort_tok);

            // Wait briefly so worker picks up the job and enters libcurl `curl_multi_poll` inside the 2.5s tarpit.
            std::this_thread::sleep_for(std::chrono::milliseconds(20));

            const auto t_cancel = std::chrono::steady_clock::now();
            abort_tok->cancel();
            const auto results = wait_for_requests(*bridge, 1U, 1000U);
            const auto abort_ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                                      std::chrono::steady_clock::now() - t_cancel)
                                      .count();

            require_true(
                results.size() == 1U && results[0].status == UnitAssetLoadStatus::Cancelled,
                "Slow request must return Cancelled after AbortToken");
            require_true(
                abort_ms < 50.0,
                "AbortToken cancellation exceeded 50 ms threshold (" + std::to_string(abort_ms) + " ms)");
            require_true(
                !cache->contains_index_entry(pack.assets[2].sha256),
                "Aborted download must never enter DiskAssetLruCache");

            // Give worker a moment to finish unwinding curl handle and clean staging .tmp
            const auto cleanup_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
            while (bridge->stats().inflight_job_count > 0U && std::chrono::steady_clock::now() < cleanup_deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            require_true(bridge->stats().inflight_job_count == 0U, "Aborted job stayed in inflight table");

            // Also verify partial subscriber cancellation: cancel A (< 50 ms) while subscriber B still completes!
            auto tok_a = std::make_shared<AssetAbortToken>();
            auto tok_b = std::make_shared<AssetAbortToken>();
            const std::uint64_t req_a = bridge->request_asset(pack.assets[3].sha256, tok_a);
            const std::uint64_t req_b = bridge->request_asset(pack.assets[3].sha256, tok_b);
            std::this_thread::sleep_for(std::chrono::milliseconds(15));

            const auto t_sub_cancel = std::chrono::steady_clock::now();
            tok_a->cancel();
            const auto res_a = wait_for_requests(*bridge, 1U, 1000U);
            const auto sub_abort_ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                                          std::chrono::steady_clock::now() - t_sub_cancel)
                                          .count();
            require_true(
                res_a[0].request_id == req_a && res_a[0].status == UnitAssetLoadStatus::Cancelled &&
                    sub_abort_ms < 50.0,
                "Cancelled subscriber A must finish Cancelled < 50 ms even while B continues");

            const auto res_b = wait_for_requests(*bridge, 1U, 5000U);
            require_true(
                res_b[0].request_id == req_b && res_b[0].status == UnitAssetLoadStatus::Ready,
                "Non-cancelled subscriber B must still finish Ready cleanly");

            std::cout << "[2.1b.2b] Exit Criterion (2): Tarpitted slow HTTP transfer aborted in "
                      << abort_ms << " ms (< 50 ms); partial subscriber abort in "
                      << sub_abort_ms << " ms without disturbing peer subscriber\n";
        }

        // ------------------------------------------------------------------
        // Test D: Fail-Fast 404, 500, and 1-bit wire tamper injection
        // ------------------------------------------------------------------
        {
            const std::uint64_t disk_before = cache->measure_actual_disk_bytes();

            const std::uint64_t id_404 = bridge->request_asset(missing_hash);
            const std::uint64_t id_500 = bridge->request_asset(error_500_hash);
            const std::uint64_t id_tamper = bridge->request_asset(pack.assets[4].sha256);
            const auto err_res = wait_for_requests(*bridge, 3U);

            auto find_res = [&](std::uint64_t id) -> const UnitAssetLoadResult& {
                for (const auto& r : err_res) {
                    if (r.request_id == id) {
                        return r;
                    }
                }
                throw std::runtime_error("Missing expected request result id");
            };

            require_true(
                find_res(id_404).status == UnitAssetLoadStatus::HttpError && find_res(id_404).http_status_code == 404U,
                "404 error must fail fast with HttpError(404)");
            require_true(
                find_res(id_500).status == UnitAssetLoadStatus::HttpError && find_res(id_500).http_status_code == 500U,
                "500 error must fail fast with HttpError(500)");
            require_true(
                find_res(id_tamper).status == UnitAssetLoadStatus::IntegrityFailure &&
                    !cache->contains_index_entry(pack.assets[4].sha256),
                "1-bit HTTP wire tamper must fail fast with IntegrityFailure and zero disk commit");
            require_true(
                cache->measure_actual_disk_bytes() == disk_before &&
                    cache->measure_actual_disk_bytes() == cache->stats().used_bytes,
                "Failed HTTP/tampered transfers leaked bytes or desynced disk accounting");
            (void)route_tampered;
        }
#endif

        // ------------------------------------------------------------------
        // Test E: Local `file://` content-addressed repository streaming
        // ------------------------------------------------------------------
        {
            auto file_cache = DiskAssetLruCache::create({temp.path / "file_scheme_cache", 256ULL * 1024ULL});
            UnitAssetStreamConfig file_cfg{};
            file_cfg.base_url = "file://" + (temp.path / "origin_repo").string();
            file_cfg.disk_cache = file_cache;
            file_cfg.range_chunk_bytes = 4096U;
            file_cfg.prepare_in_worker_thread = worker_preparer;

            auto file_bridge = UnitAssetStreamBridge::create(file_cfg);
            const std::uint64_t fid = file_bridge->request_asset(pack.assets[5].sha256);
            const auto fres = wait_for_requests(*file_bridge, 1U);
            require_true(
                fres[0].request_id == fid && fres[0].status == UnitAssetLoadStatus::Ready,
                "file:// local repository asset stream failed");
            verify_worker_packed_surface_orientation(fres[0]);
            require_true(
                file_cache->stats().used_bytes == file_cache->measure_actual_disk_bytes() &&
                    file_cache->contains_index_entry(pack.assets[5].sha256),
                "file:// fetch failed to populate DiskAssetLruCache");
        }

        // ------------------------------------------------------------------
        // Test F: Exit Criterion ③ — Symbol Isolation (`nm -gU` on macOS) & ABI boundary check
        // ------------------------------------------------------------------
        {
            std::unique_ptr<UnitAssetStreamBridge> bad;
            std::string err;
            const AbiStatus st = UnitAssetStreamBridge::create_abi(UnitAssetStreamConfig{}, bad, err);
            require_true(st == AbiStatus::InvalidArgument && !bad && !err.empty(), "Invalid config must fail via AbiStatus");
        }
#if defined(__APPLE__)
        test_macos_dylib_symbol_isolation();
#endif

        std::cout << "[m5_http_range_stream_test] ALL 2.1b.2b CHECKS PASSED.\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& ex) {
        std::cerr << "[m5_http_range_stream_test] FAILED: " << ex.what() << "\n";
        return EXIT_FAILURE;
    }
}
