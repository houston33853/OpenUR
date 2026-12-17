#include "cesium_tiles_bridge.hpp"
#include "disk_asset_lru_cache.hpp"
#include "dynamic_entity_layer.hpp"
#include "filament_context.hpp"
#include "filament_mesh_packer.hpp"
#include "planetary_globe_scene.hpp"
#include "sha256.hpp"
#include "unit_asset_generator.hpp"
#include "unit_asset_stream_bridge.hpp"
#include "viewport_network_coordinator.hpp"
#include "viewport_session_state.hpp"
#include "wgs84_tileset_generator.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <numbers>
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

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;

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

#if defined(_WIN32)
std::string path_to_file_url(const std::filesystem::path& p) {
    const std::string s = std::filesystem::weakly_canonical(p).generic_string();
    return (!s.empty() && s.front() == '/') ? ("file://" + s) : ("file:///" + s);
}
#endif

std::vector<std::uint8_t> read_file_bytes(const std::filesystem::path& p) {
    std::ifstream ifs(p, std::ios::binary | std::ios::ate);
    require_true(ifs.is_open(), "Failed to open file: " + p.string());
    const auto sz = static_cast<std::size_t>(ifs.tellg());
    ifs.seekg(0, std::ios::beg);
    std::vector<std::uint8_t> buf(sz);
    if (sz > 0U) {
        ifs.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(sz));
    }
    return buf;
}

/// Compute local ENU -> ECEF rotation quaternion (`[x, y, z, w]`) mapping OpenUR FLU (`+X Fwd=North`,
/// `+Y Left=West`, `+Z Up=EllipsoidalNormal`) at `(lon_rad, lat_rad)`.
std::array<float, 4> enu_flu_north_quat(double lon_rad, double lat_rad) noexcept {
    const double sl = std::sin(lon_rad);
    const double cl = std::cos(lon_rad);
    const double sp = std::sin(lat_rad);
    const double cp = std::cos(lat_rad);

    // FLU axes expressed in ECEF:
    // +X_F = North = (-sin(lat)*cos(lon), -sin(lat)*sin(lon), cos(lat))
    // +Y_L = West  = (sin(lon), -cos(lon), 0)
    // +Z_U = Up    = (cos(lat)*cos(lon), cos(lat)*sin(lon), sin(lat))
    const double m00 = -sp * cl, m01 = sl,  m02 = cp * cl;
    const double m10 = -sp * sl, m11 = -cl, m12 = cp * sl;
    const double m20 = cp,       m21 = 0.0, m22 = sp;

    const double trace = m00 + m11 + m22;
    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
    if (trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        qw = 0.25 * s;
        qx = (m21 - m12) / s;
        qy = (m02 - m20) / s;
        qz = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
        qw = (m21 - m12) / s;
        qx = 0.25 * s;
        qy = (m01 + m10) / s;
        qz = (m02 + m20) / s;
    } else if (m11 > m22) {
        const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
        qw = (m02 - m20) / s;
        qx = (m01 + m10) / s;
        qy = 0.25 * s;
        qz = (m12 + m21) / s;
    } else {
        const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
        qw = (m10 - m01) / s;
        qx = (m02 + m20) / s;
        qy = (m12 + m21) / s;
        qz = 0.25 * s;
    }
    return {static_cast<float>(qx), static_cast<float>(qy), static_cast<float>(qz), static_cast<float>(qw)};
}

#if !defined(_WIN32)
class ThrottledChaosAssetServer final {
public:
    struct Route {
        std::vector<std::uint8_t> body;
        std::uint32_t http_error_code = 0U;
        std::uint32_t chunk_delay_ms = 25U;
    };

    ThrottledChaosAssetServer() {
        std::signal(SIGPIPE, SIG_IGN);
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        require_true(listen_fd_ >= 0, "Failed to create chaos asset server socket");
        int opt = 1;
        ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        require_true(::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0, "bind failed");
        require_true(::listen(listen_fd_, 128) == 0, "listen failed");
        socklen_t len = sizeof(addr);
        require_true(::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len) == 0, "getsockname failed");
        port_ = ntohs(addr.sin_port);
        accept_thread_ = std::thread([this]() { accept_loop(); });
    }

    ~ThrottledChaosAssetServer() {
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

    void add_blob(const Sha256Digest& hash, std::vector<std::uint8_t> bytes, std::uint32_t delay_ms) {
        auto r = std::make_shared<Route>();
        r->body = std::move(bytes);
        r->chunk_delay_ms = delay_ms;
        std::lock_guard<std::mutex> lock(routes_mutex_);
        routes_.emplace("/v1/" + sha256_to_hex(hash) + ".glb", r);
    }

    void add_error(const Sha256Digest& hash, std::uint32_t http_code, std::uint32_t delay_ms) {
        auto r = std::make_shared<Route>();
        r->http_error_code = http_code;
        r->chunk_delay_ms = delay_ms;
        std::lock_guard<std::mutex> lock(routes_mutex_);
        routes_.emplace("/v1/" + sha256_to_hex(hash) + ".glb", r);
    }

    std::uint64_t total_http_requests() const noexcept {
        return total_requests_.load(std::memory_order_relaxed);
    }

private:
    void accept_loop() {
        while (!stopping_.load(std::memory_order_acquire)) {
            pollfd pfd{listen_fd_, POLLIN, 0};
            if (::poll(&pfd, 1, 20) <= 0) {
                continue;
            }
            sockaddr_in peer{};
            socklen_t plen = sizeof(peer);
            const int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&peer), &plen);
            if (cfd >= 0) {
#if defined(SO_NOSIGPIPE)
                int one = 1;
                ::setsockopt(cfd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
                std::lock_guard<std::mutex> lock(workers_mutex_);
                conn_threads_.emplace_back([this, cfd]() { handle_conn(cfd); });
            }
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

    void handle_conn(int fd) {
        struct Closer {
            int f;
            ~Closer() {
                ::shutdown(f, SHUT_RDWR);
                ::close(f);
            }
        } closer{fd};

        std::string req_buf;
        char tmp[1024];
        while (!stopping_.load(std::memory_order_acquire)) {
            std::size_t hdr_end = req_buf.find("\r\n\r\n");
            while (hdr_end == std::string::npos) {
                pollfd pfd{fd, POLLIN, 0};
                const int rc = ::poll(&pfd, 1, 40);
                if (rc < 0) {
                    return;
                }
                if (rc == 0) {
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
            total_requests_.fetch_add(1U, std::memory_order_relaxed);

            const std::size_t line_end = request.find("\r\n");
            const std::string req_line = request.substr(0U, line_end);
            const std::size_t sp1 = req_line.find(' ');
            const std::size_t sp2 = (sp1 == std::string::npos) ? std::string::npos : req_line.find(' ', sp1 + 1U);
            if (sp1 == std::string::npos || sp2 == std::string::npos) {
                return;
            }
            const std::string path = req_line.substr(sp1 + 1U, sp2 - sp1 - 1U);

            std::shared_ptr<Route> route;
            {
                std::lock_guard<std::mutex> lock(routes_mutex_);
                if (const auto it = routes_.find(path); it != routes_.end()) {
                    route = it->second;
                }
            }
            if (!route) {
                const std::string r404 =
                    "HTTP/1.1 404 Not Found\r\nContent-Length: 9\r\nConnection: keep-alive\r\n\r\nNot Found";
                if (!send_all(fd, r404.data(), r404.size())) {
                    return;
                }
                continue;
            }

            if (route->chunk_delay_ms > 0U) {
                const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(route->chunk_delay_ms);
                while (!stopping_.load(std::memory_order_acquire) && std::chrono::steady_clock::now() < until) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(4));
                }
            }
            if (stopping_.load(std::memory_order_acquire)) {
                return;
            }

            if (route->http_error_code != 0U) {
                const std::string hdr =
                    "HTTP/1.1 " + std::to_string(route->http_error_code) + " Error\r\n"
                    "Content-Length: 5\r\nConnection: keep-alive\r\n\r\nError";
                if (!send_all(fd, hdr.data(), hdr.size())) {
                    return;
                }
                continue;
            }

            std::optional<std::pair<std::uint64_t, std::uint64_t>> range;
            std::size_t pos = line_end + 2U;
            while (pos < hdr_end) {
                const std::size_t next = request.find("\r\n", pos);
                std::string lower(request.substr(pos, next - pos));
                for (char& ch : lower) {
                    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                }
                if (lower.rfind("range:", 0U) == 0U) {
                    const std::size_t eq = lower.find("bytes=");
                    if (eq != std::string::npos) {
                        const std::string spec = lower.substr(eq + 6U);
                        const std::size_t dash = spec.find('-');
                        if (dash != std::string::npos && dash > 0U) {
                            const auto s = std::stoull(spec.substr(0U, dash));
                            const std::string es = spec.substr(dash + 1U);
                            const auto e = es.empty() ? std::numeric_limits<std::uint64_t>::max() : std::stoull(es);
                            range = std::make_pair(s, e);
                        }
                    }
                }
                pos = next + 2U;
            }

            const std::uint64_t total_len = route->body.size();
            if (range.has_value()) {
                const std::uint64_t s = range->first;
                const std::uint64_t e = std::min<std::uint64_t>(range->second, total_len - 1U);
                const std::size_t slice = static_cast<std::size_t>(e - s + 1U);
                const std::string hdr =
                    "HTTP/1.1 206 Partial Content\r\n"
                    "Content-Range: bytes " + std::to_string(s) + "-" + std::to_string(e) + "/" +
                    std::to_string(total_len) + "\r\n"
                    "Content-Length: " + std::to_string(slice) + "\r\n"
                    "Connection: keep-alive\r\n\r\n";
                if (!send_all(fd, hdr.data(), hdr.size()) || !send_all(fd, route->body.data() + s, slice)) {
                    return;
                }
            } else {
                const std::string hdr =
                    "HTTP/1.1 200 OK\r\nContent-Length: " + std::to_string(total_len) +
                    "\r\nConnection: keep-alive\r\n\r\n";
                if (!send_all(fd, hdr.data(), hdr.size()) || !send_all(fd, route->body.data(), total_len)) {
                    return;
                }
            }
        }
    }

    int listen_fd_ = -1;
    std::uint16_t port_ = 0U;
    std::atomic<bool> stopping_{false};
    std::atomic<std::uint64_t> total_requests_{0U};
    std::thread accept_thread_;
    std::mutex routes_mutex_;
    std::unordered_map<std::string, std::shared_ptr<Route>> routes_;
    std::mutex workers_mutex_;
    std::vector<std::thread> conn_threads_;
};
#endif

} // namespace

int main() {
    try {
        ScopedTempDir temp("our_m5_lod_chaos_2_1b_2c");

        // 1. Generate external WGS84 globe tileset & 6 multi-domain reference unit `.glb` assets.
        const GeneratedTilesetManifest earth = generate_wgs84_globe_tileset(temp.path / "earth_3dtiles");
        std::vector<UnitGlbBuildSpec> unit_specs = default_reference_unit_asset_specs();
        require_true(unit_specs.size() >= 6U, "Expected >= 6 unit specs");
        unit_specs[0].texture_format = UnitGlbTextureFormat::Ktx2BasisU;
        const GeneratedUnitAssetPackManifest pack = generate_unit_asset_pack(temp.path / "unit_repo", unit_specs);

        // Read valid healthy `.glb` bytes (`asset[0]` = KTX2 UAV, `asset[2]` = SAM, `asset[3]` = Radar, `asset[4]` = Hospital).
        const std::vector<std::uint8_t> uav_glb = read_file_bytes(pack.assets[0].glb_path);
        const std::vector<std::uint8_t> sam_glb = read_file_bytes(pack.assets[2].glb_path);
        const std::vector<std::uint8_t> radar_glb = read_file_bytes(pack.assets[3].glb_path);

        // Adversarial hashes (`50%` missing/corrupt ratio):
        const Sha256Digest missing_404_hash = compute_sha256("missing_model_404", 17U);
        const Sha256Digest corrupt_wire_hash = pack.assets[4].sha256;
        std::vector<std::uint8_t> corrupted_hospital = read_file_bytes(pack.assets[4].glb_path);
        corrupted_hospital[corrupted_hospital.size() / 2U] ^= 0x01U; // Flip 1 bit on the wire!

#if !defined(_WIN32)
        ThrottledChaosAssetServer server;
        // Continent A healthy (2 distinct valid `.glb`s) + broken (`missing_404` & `corrupt_wire`).
        server.add_blob(pack.assets[0].sha256, uav_glb, 20U);
        server.add_blob(pack.assets[2].sha256, sam_glb, 20U);
        server.add_error(missing_404_hash, 404U, 15U);
        server.add_blob(corrupt_wire_hash, corrupted_hospital, 15U);
        // Continent B healthy (radar `.glb`).
        server.add_blob(pack.assets[3].sha256, radar_glb, 25U);

        // Tight disk cache quota (`58 KiB`): holds at most 2 `.glb` blobs (`~21 KB` each), forcing continuous
        // LRU evictions during cross-continent jumps without EVER exceeding `quota_bytes`!
        const std::uint64_t tight_quota_bytes = 58ULL * 1024ULL;
        auto cache = DiskAssetLruCache::create({temp.path / "client_asset_cache", tight_quota_bytes});

        UnitAssetStreamConfig stream_cfg{};
        stream_cfg.base_url = server.base_url();
        stream_cfg.disk_cache = cache;
        stream_cfg.worker_thread_count = 4U;
        stream_cfg.range_chunk_bytes = 4096U;
        stream_cfg.prepare_in_worker_thread = [](CpuDecodedUnitGlb&& unit) -> std::shared_ptr<void> {
            return std::make_shared<WorkerPackedMeshBundle>(
                pack_decoded_tile_tangents(std::move(unit.mesh_payload)));
        };
        auto streamer = UnitAssetStreamBridge::create(stream_cfg);
#else
        const std::uint64_t tight_quota_bytes = 256ULL * 1024ULL;
        auto cache = DiskAssetLruCache::create({temp.path / "client_asset_cache", tight_quota_bytes});
        UnitAssetStreamConfig stream_cfg{};
        stream_cfg.base_url = path_to_file_url(temp.path / "unit_repo");
        stream_cfg.disk_cache = cache;
        stream_cfg.prepare_in_worker_thread = [](CpuDecodedUnitGlb&& unit) -> std::shared_ptr<void> {
            return std::make_shared<WorkerPackedMeshBundle>(
                pack_decoded_tile_tangents(std::move(unit.mesh_payload)));
        };
        auto streamer = UnitAssetStreamBridge::create(stream_cfg);
#endif

        // 2. Construct headless Google Filament scene + attach `UnitAssetStreamBridge` to `DynamicEntityLayer`.
        constexpr std::uint32_t kW = 640;
        constexpr std::uint32_t kH = 400;
        auto ctx = FilamentContext::create_headless(kW, kH, BackendChoice::NativeDefault);

        TilesetSourceConfig globe_cfg{};
        globe_cfg.url = earth.file_url;
        globe_cfg.maximum_screen_space_error = 16.0;
        PlanetaryGlobeScene globe(ctx, kW, kH, globe_cfg, GraphicsQualityPreset::High);
        globe.dynamic_entities().attach_unit_asset_streamer(std::move(streamer));
        globe.dynamic_entities().set_lod_policy(
            AssetLodPolicyConfig{
                .mesh_stream_max_distance_m = 50000.0,
                .proxy_box_max_distance_m = 250000.0,
            },
            globe.camera_eye_ecef());

        // 3. Build multi-continent test views (16 Continent A units: 8 healthy + 8 missing/corrupt; 4 Continent B units).
        const double asia_lon = 121.0 * kDegToRad;
        const double asia_lat = 24.0 * kDegToRad;
        const double europe_lon = 13.40 * kDegToRad;
        const double europe_lat = 52.52 * kDegToRad;

        auto make_unit = [&](
                             std::uint64_t id,
                             double lon_deg,
                             double lat_deg,
                             double alt_m,
                             WireAffiliation aff,
                             const float half_ext[3],
                             const Sha256Digest& glb_hash) {
            PresentedUnitView u{};
            u.key = EntityKey{false, id};
            u.space_zone_id = 0U;
            const double lon = lon_deg * kDegToRad;
            const double lat = lat_deg * kDegToRad;
            const EcefVec3 ecef = wgs84_geodetic_to_ecef(Wgs84Geodetic{lon, lat, alt_m});
            u.pos_ecef[0] = ecef.x;
            u.pos_ecef[1] = ecef.y;
            u.pos_ecef[2] = ecef.z;
            const auto q = enu_flu_north_quat(lon, lat);
            std::memcpy(u.ori_quat_xyzw, q.data(), sizeof(float) * 4U);
            std::memcpy(u.proxy_box_half_extents_m, half_ext, sizeof(float) * 3U);
            u.affiliation = aff;
            u.template_known = true;
            u.has_glb_asset_hash = true;
            u.glb_asset_hash = glb_hash;
            return u;
        };

        std::vector<PresentedUnitView> views;
        std::vector<PresentedClusterView> empty_clusters;

        // Continent A: 4x UAV (`pack[0]` KTX2), 4x SAM (`pack[2]` PNG), 4x 404 (`missing_404`), 4x Wire-Tampered (`corrupt_wire`).
        for (int i = 0; i < 4; ++i) {
            views.push_back(make_unit(
                static_cast<std::uint64_t>(100 + i),
                121.0 + i * 0.00018,
                24.0,
                40.0,
                WireAffiliation::Friendly,
                pack.assets[0].target_flu_half_extents_m,
                pack.assets[0].sha256));
        }
        for (int i = 0; i < 4; ++i) {
            views.push_back(make_unit(
                static_cast<std::uint64_t>(200 + i),
                121.0 + i * 0.00025,
                24.00025,
                0.0,
                WireAffiliation::Friendly,
                pack.assets[2].target_flu_half_extents_m,
                pack.assets[2].sha256));
        }
        for (int i = 0; i < 4; ++i) {
            views.push_back(make_unit(
                static_cast<std::uint64_t>(300 + i),
                121.0 + i * 0.00020,
                23.99975,
                35.0,
                WireAffiliation::Hostile,
                pack.assets[1].target_flu_half_extents_m,
                missing_404_hash));
        }
        for (int i = 0; i < 4; ++i) {
            views.push_back(make_unit(
                static_cast<std::uint64_t>(400 + i),
                121.0 + i * 0.00030,
                23.99950,
                0.0,
                WireAffiliation::Neutral,
                pack.assets[4].target_flu_half_extents_m,
                corrupt_wire_hash));
        }
        // Continent B: 4x Radar (`pack[3]` PNG) in Europe
        for (int i = 0; i < 4; ++i) {
            views.push_back(make_unit(
                static_cast<std::uint64_t>(500 + i),
                13.40 + i * 0.00030,
                52.52,
                0.0,
                WireAffiliation::Friendly,
                pack.assets[3].target_flu_half_extents_m,
                pack.assets[3].sha256));
        }

        // Initial camera in East Asia sync
        PlanetaryCameraState asia_cam{};
        asia_cam.target_longitude_rad = asia_lon;
        asia_cam.target_latitude_rad = asia_lat;
        asia_cam.target_altitude_m = 40.0;
        asia_cam.range_m = 16.0;
        asia_cam.tilt_rad = 0.85;
        globe.set_camera_state(asia_cam);
        (void)globe.tick_and_update(1.0f / 60.0f);
        globe.dynamic_entities().sync_from_views(views, empty_clusters, globe.camera_eye_ecef());

        // ------------------------------------------------------------------
        // Phase 1: 100x High-Frequency Trans-Continental Jump Cancellation Storm
        // ------------------------------------------------------------------
        PlanetaryCameraState europe_cam = asia_cam;
        europe_cam.target_longitude_rad = europe_lon;
        europe_cam.target_latitude_rad = europe_lat;
        europe_cam.target_altitude_m = 0.0;
        europe_cam.range_m = 35.0;

        PlanetaryCameraState orbit_cam = asia_cam;
        orbit_cam.range_m = 12000000.0;
        orbit_cam.tilt_rad = 0.0;

        double worst_main_tick_ms = 0.0;
        for (int jump = 0; jump < 100; ++jump) {
            const int mode = jump % 3;
            globe.set_camera_state(mode == 0 ? asia_cam : (mode == 1 ? orbit_cam : europe_cam));
            const auto t0 = std::chrono::steady_clock::now();
            (void)globe.tick_and_update(1.0f / 60.0f);
            const double dt_ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                                     std::chrono::steady_clock::now() - t0)
                                     .count();
            worst_main_tick_ms = std::max(worst_main_tick_ms, dt_ms);

            const std::uint64_t disk_now = cache->measure_actual_disk_bytes();
            require_true(
                disk_now <= tight_quota_bytes,
                "Disk cache exceeded quota_bytes during 100x chaos jumps (" +
                    std::to_string(disk_now) + " > " + std::to_string(tight_quota_bytes) + ")");
            std::this_thread::sleep_for(std::chrono::milliseconds(4));
        }

        const auto post_storm_telem = globe.dynamic_entities().streaming_telemetry();
        require_true(
            worst_main_tick_ms < 25.0,
            "Main thread stalled during 100x trans-continental chaos storm (max frame = " +
                std::to_string(worst_main_tick_ms) + " ms)");
        require_true(
            post_storm_telem.stream_aborts_completed > 0U,
            "Expected AbortToken cancellation storm to abort leaving M5 requests during 100x jumps");
        std::cout << "[2.1b.2c] Phase 1 (100x Cross-Continent Jump Storm): max main tick = "
                  << worst_main_tick_ms << " ms (< 25 ms), aborts = "
                  << post_storm_telem.stream_aborts_completed
                  << ", disk <= " << cache->measure_actual_disk_bytes() << "/" << tight_quota_bytes << " B\n";

        // ------------------------------------------------------------------
        // Phase 2: Settle at East Asia -> verify A1 -> A2..A5 Upgrade, Ref-Count GPU Sharing,
        //          100% Degraded A1 + AC-030 Alert Aggregation, and Offscreen Filament Render!
        // ------------------------------------------------------------------
        globe.set_camera_state(asia_cam);
        globe.dynamic_entities().retry_degraded_assets();
        const auto settle_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(8000);
        DynamicAssetTelemetrySummary settled{};
        for (;;) {
            (void)globe.tick_and_update(1.0f / 60.0f);
            settled = globe.dynamic_entities().streaming_telemetry();
            require_true(
                cache->measure_actual_disk_bytes() <= tight_quota_bytes,
                "Disk cache exceeded tight quota during settlement");
            if (settled.a2_a5_pbr_mesh_count == 8U && settled.degraded_alert_unit_count == 8U) {
                break;
            }
            require_true(
                std::chrono::steady_clock::now() < settle_deadline,
                "Timed out settling A2..A5 / DegradedAlert states (pbr=" +
                    std::to_string(settled.a2_a5_pbr_mesh_count) +
                    ", degraded=" + std::to_string(settled.degraded_alert_unit_count) +
                    ", streaming=" + std::to_string(settled.streaming_count) + ")");
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        // Verify shared GPU VertexBuffer/IndexBuffer/Texture ref-counting (`8` PBR units share ONLY `2` GPU meshes!).
        require_true(
            settled.shared_gpu_mesh_count == 2U,
            "Expected exactly 2 shared GPU meshes for 8 healthy units (uav + sam), got " +
                std::to_string(settled.shared_gpu_mesh_count));
        require_true(
            settled.total_gpu_mesh_ref_count == 8U,
            "Expected total shared GPU mesh ref_count == 8 across 4 UAV + 4 SAM instances");

        // Verify Continent B's 4 European units remain safely in `A0_SymbolOnly` (`a0 == 4`).
        require_true(settled.a0_symbol_only_count == 4U, "Expected 4 distant Europe units in A0_SymbolOnly");

        // Verify `AC-030` aggregated alert diagnostics (`2` unique failing hashes affecting `4 + 4 = 8` units).
        require_true(settled.ac030_degraded_alert_active, "Expected AC-030 degraded alert flag active");
        require_true(
            settled.degraded_unique_asset_count == 2U && settled.ac030_alerts.size() == 2U,
            "Expected 2 unique AC-030 alert entries (404 + wire tamper)");

        // Verify forwarding into `ViewportSessionState::ViewportUiSummary` (`AC-030` HUD bridge readiness).
        ViewportSessionState session;
        session.update_asset_streaming_telemetry(settled);
        ViewportUiSummary ui_sum{};
        require_true(session.poll_throttled_ui_summary(ui_sum), "Expected immediate AC-030 UI dirty flag");
        require_true(
            ui_sum.asset_streaming.ac030_degraded_alert_active &&
                ui_sum.asset_streaming.degraded_unique_asset_count == 2U,
            "ViewportUiSummary failed to carry AC-030 telemetry");

        // Inspect per-entity diag: UAV#100 must report A2..A5 with 4 UAV primitives (`airframe + prop + gimbal*2`) & ref_count=4.
        SubmittedEntityTransformDiag diag_uav{};
        require_true(
            globe.dynamic_entities().query_submitted_unit_diag(EntityKey{false, 100U}, diag_uav),
            "Missing diag for UAV#100");
        require_true(
            diag_uav.lod_state == UnitAssetLodState::A2_A5_PbrMeshReady &&
                diag_uav.visible_in_scene &&
                diag_uav.attached_mesh_primitive_count == 4U &&
                diag_uav.shared_mesh_ref_count == 4U,
            "UAV#100 diag mismatch after A2..A5 upgrade");

        SubmittedEntityTransformDiag diag_missing{};
        require_true(
            globe.dynamic_entities().query_submitted_unit_diag(EntityKey{false, 300U}, diag_missing),
            "Missing diag for missing#300");
        require_true(
            diag_missing.lod_state == UnitAssetLodState::DegradedAlert &&
                diag_missing.visible_in_scene &&
                diag_missing.attached_mesh_primitive_count == 0U,
            "Degraded unit#300 must remain cleanly visible on A1 proxy box");

        // Render offscreen frame with real upgraded PBR `.glb` + degraded `A1` proxy box in Filament!
        CapturedFrameRgba8 frame{};
        for (int f = 0; f < 4; ++f) {
            (void)globe.tick_and_update(1.0f / 60.0f);
            frame = ctx.render_and_capture_rgba8({globe.view()}, kW, kH);
        }
        std::size_t non_bg_pixels = 0U;
        for (std::size_t i = 0U; i < frame.pixels.size(); i += 4U) {
            if (frame.pixels[i + 0U] > 28U || frame.pixels[i + 1U] > 28U || frame.pixels[i + 2U] > 35U) {
                ++non_bg_pixels;
            }
        }
        require_true(
            non_bg_pixels > 500U,
            "Expected visible rendered geometry for close-up PBR .glb + A1 proxies (pixels=" +
                std::to_string(non_bg_pixels) + ")");

        // ------------------------------------------------------------------
        // Phase 3: Zoom-out Downgrade (`A2..A5 -> A0`) & Teardown Zero GPU Leak Verification
        // ------------------------------------------------------------------
        globe.set_camera_state(orbit_cam);
        (void)globe.tick_and_update(1.0f / 60.0f);
        const auto orbit_telem = globe.dynamic_entities().streaming_telemetry();
        require_true(
            orbit_telem.a0_symbol_only_count == 20U &&
                orbit_telem.shared_gpu_mesh_count == 0U &&
                orbit_telem.total_gpu_mesh_ref_count == 0U,
            "All units must downgrade to A0_SymbolOnly and release GPU mesh ref-counts at orbital range");

        // Zoom back in -> fast cache hit upgrade cleanly restores `8` PBR units (`2` shared GPU meshes).
        globe.set_camera_state(asia_cam);
        const auto re_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(4000);
        while (globe.dynamic_entities().streaming_telemetry().a2_a5_pbr_mesh_count < 8U) {
            (void)globe.tick_and_update(1.0f / 60.0f);
            require_true(std::chrono::steady_clock::now() < re_deadline, "Re-entry A2..A5 upgrade timed out");
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }

        // Destroy all entities & detach streamer cleanly (`0` GPU leaks).
        globe.dynamic_entities().sync_from_views({}, empty_clusters, globe.camera_eye_ecef());
        require_true(
            globe.dynamic_entities().tracked_unit_renderable_count() == 0U &&
                globe.dynamic_entities().shared_gpu_mesh_count() == 0U,
            "DynamicEntityLayer leaked entity slots or GPU meshes on view clear");

        // Verify empty-mesh GLB syntactic header (`0` primitives) triggers Fail-Fast `AC-030` DegradedAlert
        // once without infinite re-requesting every frame (`2.1b.2c` audit regression check).
        const std::string kEmptySceneJson = "{\"asset\":{\"version\":\"2.0\"},\"scenes\":[{\"nodes\":[]}],\"scene\":0}";
        std::vector<std::uint8_t> empty_glb(12U + 8U + kEmptySceneJson.size(), 0x20U);
        const std::uint32_t glb_magic = 0x46546C67U;
        const std::uint32_t glb_ver = 2U;
        const std::uint32_t padded_json_len = static_cast<std::uint32_t>((kEmptySceneJson.size() + 3U) & ~3ULL);
        empty_glb.resize(12U + 8U + padded_json_len, 0x20U);
        const std::uint32_t total_glb_len = static_cast<std::uint32_t>(empty_glb.size());
        const std::uint32_t json_chunk_type = 0x4E4F534AU;
        std::memcpy(empty_glb.data() + 0U, &glb_magic, 4U);
        std::memcpy(empty_glb.data() + 4U, &glb_ver, 4U);
        std::memcpy(empty_glb.data() + 8U, &total_glb_len, 4U);
        std::memcpy(empty_glb.data() + 12U, &padded_json_len, 4U);
        std::memcpy(empty_glb.data() + 16U, &json_chunk_type, 4U);
        std::memcpy(empty_glb.data() + 20U, kEmptySceneJson.data(), kEmptySceneJson.size());

        const Sha256Digest empty_glb_hash = compute_sha256(empty_glb.data(), empty_glb.size());
        server.add_blob(empty_glb_hash, empty_glb, 0U);

        PresentedUnitView empty_mesh_unit{};
        empty_mesh_unit.key = EntityKey{.is_track = false, .id = 999U};
        const EcefVec3 asia_pt = wgs84_geodetic_to_ecef(Wgs84Geodetic{
            .longitude_rad = 121.0 * kDegToRad,
            .latitude_rad = 24.0 * kDegToRad,
            .height_m = 100.0,
        });
        empty_mesh_unit.pos_ecef[0] = asia_pt.x;
        empty_mesh_unit.pos_ecef[1] = asia_pt.y;
        empty_mesh_unit.pos_ecef[2] = asia_pt.z;
        empty_mesh_unit.affiliation = WireAffiliation::Friendly;
        empty_mesh_unit.has_glb_asset_hash = true;
        empty_mesh_unit.glb_asset_hash = empty_glb_hash;

        globe.dynamic_entities().retry_degraded_assets();
        const auto empty_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
        while (globe.dynamic_entities().streaming_telemetry().degraded_alert_unit_count < 1U) {
            globe.dynamic_entities().sync_from_views({empty_mesh_unit}, empty_clusters, globe.camera_eye_ecef());
            require_true(std::chrono::steady_clock::now() < empty_deadline, "Empty-primitive GLB AC-030 alert timed out");
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        const std::uint64_t reqs_after_degrade = server.total_http_requests();
        for (int f = 0; f < 10; ++f) {
            globe.dynamic_entities().sync_from_views({empty_mesh_unit}, empty_clusters, globe.camera_eye_ecef());
        }
        require_true(
            server.total_http_requests() == reqs_after_degrade,
            "Empty-primitive GLB must stay latched in DegradedAlert without re-requesting every frame");
        globe.dynamic_entities().sync_from_views({}, empty_clusters, globe.camera_eye_ecef());

        // Verify `ViewportNetworkCoordinator` tier selection & endpoint Fail-Fast parser (`2.1b.3a`).
        require_true(
            select_sync_tier_for_camera(16500000.0, 16500000.0) == WireSyncTier::Strategic &&
                select_sync_tier_for_camera(200000.0, 150000.0) == WireSyncTier::Operational &&
                select_sync_tier_for_camera(101250.0, 80000.0) == WireSyncTier::Tactical &&
                select_sync_tier_for_camera(8000.0, 6000.0) == WireSyncTier::Unit,
            "select_sync_tier_for_camera must map orbital/regional/tactical/close-in ranges deterministically");
        {
            std::string h;
            std::uint16_t p = 0U;
            parse_host_port_endpoint("127.0.0.1:7443", h, p);
            require_true(h == "127.0.0.1" && p == 7443U, "IPv4 host:port parse mismatch");
            parse_host_port_endpoint("[::1]:9443", h, p);
            require_true(h == "::1" && p == 9443U, "IPv6 [host]:port parse mismatch");
            bool rejected_bad = false;
            try {
                parse_host_port_endpoint("127.0.0.1:99999", h, p);
            } catch (const std::invalid_argument&) {
                rejected_bad = true;
            }
            require_true(rejected_bad, "Out-of-range port 99999 must fail fast");
        }

        std::cout << "[2.1b.2c] Verified A0–A5 state machine, 8-to-2 shared GPU ref-counting, 100% degraded A1 + "
                     "AC-030 alerts (unique=" << settled.degraded_unique_asset_count
                  << "), offscreen PBR render (" << non_bg_pixels << " px), and clean zero-leak teardown\n";
        std::cout << "[m5_asset_lod_chaos_test] ALL 2.1b.2c CHECKS PASSED.\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& ex) {
        std::cerr << "[m5_asset_lod_chaos_test] FAILED: " << ex.what() << "\n";
        return EXIT_FAILURE;
    }
}
