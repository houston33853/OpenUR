#include "viewport_network_coordinator.hpp"

#include "cesium_tiles_bridge.hpp"
#include "filament_mesh_packer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <system_error>
#include <vector>

namespace our::viewport {
namespace {

constexpr double kSubscriptionMinIntervalSec = 0.25; // Max 4 Hz AOI subscription updates during smooth pan/zoom

std::string normalize_asset_base_url_or_default(const std::string& raw_url) {
    auto to_file_url = [](const std::filesystem::path& p) -> std::string {
        const std::filesystem::path abs_p = std::filesystem::weakly_canonical(p);
        const std::string s = abs_p.generic_string();
        return (!s.empty() && s.front() == '/') ? ("file://" + s) : ("file:///" + s);
    };

    if (!raw_url.empty()) {
        if (raw_url.starts_with("http://") ||
            raw_url.starts_with("https://") ||
            raw_url.starts_with("file://")) {
            return raw_url;
        }
        std::error_code ec;
        const std::filesystem::path local_dir(raw_url);
        if (!std::filesystem::is_directory(local_dir, ec)) {
            throw std::invalid_argument(
                "--asset-base-url local path does not exist or is not a directory: '" + raw_url + "'");
        }
        return to_file_url(local_dir);
    }

#ifdef OUR_DEFAULT_UNIT_ASSETS_DIR
    std::error_code ec;
    const std::filesystem::path default_dir(OUR_DEFAULT_UNIT_ASSETS_DIR);
    if (std::filesystem::is_directory(default_dir, ec)) {
        return to_file_url(default_dir);
    }
#endif
    return {};
}

std::filesystem::path resolve_asset_cache_dir_or_default(const std::filesystem::path& raw_dir) {
    if (!raw_dir.empty()) {
        return raw_dir;
    }
#ifdef OUR_DEFAULT_ASSET_CACHE_DIR
    return std::filesystem::path(OUR_DEFAULT_ASSET_CACHE_DIR);
#else
    return std::filesystem::temp_directory_path() / "openur_m5_unit_asset_cache";
#endif
}

double distance_ecef(const EcefVec3& a, const EcefVec3& b) noexcept {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::shared_ptr<void> pack_unit_mesh_on_worker(CpuDecodedUnitGlb&& decoded) {
    WorkerPackedMeshBundle packed = pack_decoded_tile_tangents(std::move(decoded.mesh_payload));
    return std::make_shared<WorkerPackedMeshBundle>(std::move(packed));
}

} // namespace

std::string_view connection_phase_label(ViewportConnectionPhase phase) noexcept {
    switch (phase) {
        case ViewportConnectionPhase::Offline:
            return "OFFLINE";
        case ViewportConnectionPhase::Connected:
            return "LIVE QUIC";
        case ViewportConnectionPhase::DisconnectedAlert:
            return "DISCONNECTED";
    }
    return "OFFLINE";
}

std::string_view sync_tier_label(WireSyncTier tier) noexcept {
    switch (tier) {
        case WireSyncTier::Strategic:
            return "Strategic";
        case WireSyncTier::Operational:
            return "Operational";
        case WireSyncTier::Tactical:
            return "Tactical";
        case WireSyncTier::Unit:
            return "Unit";
        case WireSyncTier::Unspecified:
            break;
    }
    return "Unspecified";
}

WireSyncTier select_sync_tier_for_camera(
    double camera_range_m,
    double camera_ellipsoidal_height_m) noexcept {
    const double effective_scale_m = std::max(camera_range_m, camera_ellipsoidal_height_m);
    if (effective_scale_m > 450000.0) {
        return WireSyncTier::Strategic;
    }
    if (effective_scale_m > 120000.0) {
        return WireSyncTier::Operational;
    }
    if (effective_scale_m > 15000.0) {
        return WireSyncTier::Tactical;
    }
    return WireSyncTier::Unit;
}

void parse_host_port_endpoint(
    std::string_view endpoint,
    std::string& out_host,
    std::uint16_t& out_port) {
    if (endpoint.empty()) {
        throw std::invalid_argument("--connect endpoint must not be empty (expected <host>:<port>)");
    }

    std::string_view host_part;
    std::string_view port_part;
    if (endpoint.front() == '[') {
        const std::size_t close_bracket = endpoint.find(']');
        if (close_bracket == std::string_view::npos ||
            close_bracket + 2U > endpoint.size() ||
            endpoint[close_bracket + 1U] != ':') {
            throw std::invalid_argument(
                "invalid IPv6 --connect endpoint '" + std::string(endpoint) + "' (expected [<ipv6>]:<port>)");
        }
        host_part = endpoint.substr(1U, close_bracket - 1U);
        port_part = endpoint.substr(close_bracket + 2U);
    } else {
        const std::size_t colon = endpoint.rfind(':');
        if (colon == std::string_view::npos || colon == 0U || colon + 1U >= endpoint.size()) {
            throw std::invalid_argument(
                "invalid --connect endpoint '" + std::string(endpoint) + "' (expected <host>:<port>)");
        }
        host_part = endpoint.substr(0U, colon);
        port_part = endpoint.substr(colon + 1U);
    }

    if (host_part.empty()) {
        throw std::invalid_argument("--connect host must not be empty");
    }
    unsigned long port_ul = 0UL;
    std::size_t parsed_chars = 0U;
    try {
        const std::string port_str(port_part);
        port_ul = std::stoul(port_str, &parsed_chars, 10);
        if (parsed_chars != port_str.size()) {
            throw std::invalid_argument("trailing characters in port");
        }
    } catch (const std::exception&) {
        throw std::invalid_argument(
            "invalid TCP/UDP port '" + std::string(port_part) + "' in --connect endpoint");
    }
    if (port_ul == 0UL || port_ul > 65535UL) {
        throw std::invalid_argument("--connect port must be in 1..65535");
    }

    out_host = std::string(host_part);
    out_port = static_cast<std::uint16_t>(port_ul);
}

std::filesystem::path resolve_local_server_binary(
    const std::filesystem::path& explicit_server_bin,
    const std::filesystem::path& argv0_hint) {
    std::error_code ec;
    if (!explicit_server_bin.empty()) {
        if (!std::filesystem::is_regular_file(explicit_server_bin, ec)) {
            throw std::invalid_argument(
                "--server-bin binary not found at '" + explicit_server_bin.string() + "'");
        }
        return std::filesystem::weakly_canonical(explicit_server_bin);
    }

#if defined(_WIN32)
    constexpr const char* kBinName = "our-server.exe";
#else
    constexpr const char* kBinName = "our-server";
#endif

    std::vector<std::filesystem::path> packaged_candidates;
    if (!argv0_hint.empty()) {
        const std::filesystem::path exe_dir = std::filesystem::weakly_canonical(argv0_hint, ec).parent_path();
        if (!exe_dir.empty()) {
            packaged_candidates.push_back(exe_dir / kBinName);
        }
    }
    packaged_candidates.push_back(std::filesystem::current_path(ec) / kBinName);
    for (const auto& cand : packaged_candidates) {
        if (std::filesystem::is_regular_file(cand, ec)) {
            return std::filesystem::weakly_canonical(cand);
        }
    }

#ifdef OUR_WORKSPACE_ROOT_DIR
    const std::filesystem::path ws_root(OUR_WORKSPACE_ROOT_DIR);
    const std::array<std::filesystem::path, 2> ws_candidates = {
        ws_root / "target" / "release" / kBinName,
        ws_root / "target" / "debug" / kBinName,
    };
    std::filesystem::path newest_ws_bin{};
    std::filesystem::file_time_type newest_mtime{};
    bool found_ws_bin = false;
    for (const auto& cand : ws_candidates) {
        if (std::filesystem::is_regular_file(cand, ec)) {
            const auto mtime = std::filesystem::last_write_time(cand, ec);
            if (!found_ws_bin || (!ec && mtime > newest_mtime)) {
                newest_ws_bin = cand;
                newest_mtime = mtime;
                found_ws_bin = true;
            }
        }
    }
    if (found_ws_bin) {
        return std::filesystem::weakly_canonical(newest_ws_bin);
    }
#endif

    throw std::runtime_error(
        "could not locate headless `our-server` binary for --local-mode; build it with "
        "`cargo build -p our-session-net --bin our-server` or pass `--server-bin <path>`");
}

ViewportNetworkCoordinator::~ViewportNetworkCoordinator() {
    shutdown(nullptr);
}

void ViewportNetworkCoordinator::start_and_bind(
    const ViewportNetworkConfig& config,
    PlanetaryGlobeScene& globe_scene,
    const std::filesystem::path& argv0_hint) {
    shutdown(&globe_scene);

    if (!config.is_network_requested()) {
        if (!config.server_bin_path.empty() || config.scenario_path.has_value() ||
            !config.cert_sha256_hex.empty() || !config.ca_pem_path.empty() ||
            !config.auth_token.empty() || config.expected_faction_id.has_value()) {
            throw std::invalid_argument(
                "network session flags (--scenario/--server-bin/--cert-sha256/--ca-pem/--token/--faction) "
                "require either --local-mode or --connect <host:port>");
        }
        return;
    }
    if (config.local_mode && !config.connect_endpoint.empty()) {
        throw std::invalid_argument("--local-mode and --connect are mutually exclusive");
    }
    if (config.local_mode && (!config.cert_sha256_hex.empty() || !config.ca_pem_path.empty())) {
        throw std::invalid_argument(
            "--cert-sha256 / --ca-pem are only valid with --connect (--local-mode pins the ephemeral child certificate automatically)");
    }
    if (!config.local_mode && (!config.server_bin_path.empty() || config.scenario_path.has_value())) {
        throw std::invalid_argument(
            "--server-bin / --scenario are only valid with --local-mode (remote --connect rooms govern scenario & templates on our-server)");
    }
    if (config.asset_cache_quota_mb == 0U) {
        throw std::invalid_argument("--asset-cache-quota-mb must be >= 1");
    }

    // RAII rollback guard guarantees zero lingering QUIC threads, child `our-server`, or `M5` worker threads
    // remain attached to `globe_scene` if any initialization step fails fast.
    bool committed = false;
    struct RollbackGuard {
        ViewportNetworkCoordinator* self = nullptr;
        PlanetaryGlobeScene* globe = nullptr;
        bool* ok = nullptr;
        ~RollbackGuard() {
            if (!(*ok)) {
                self->shutdown(globe);
            }
        }
    } guard{this, &globe_scene, &committed};

    // 1. Connect dual-channel QUIC session (`--local-mode` or `--connect` sharing canonical handshake).
    if (config.local_mode) {
        const std::filesystem::path server_bin =
            resolve_local_server_binary(config.server_bin_path, argv0_hint);
        quic_bridge_ = QuicSessionBridge::connect_local_autolaunch(
            server_bin,
            config.scenario_path,
            config.client_id.empty() ? "our-viewport-local" : config.client_id,
            config.auth_token);
        if (const auto banner = quic_bridge_->local_server_banner(); banner.has_value()) {
            endpoint_summary_ = "local " + banner->host + ":" + std::to_string(banner->quic_port);
        } else {
            endpoint_summary_ = "local 127.0.0.1";
        }
    } else {
        const bool has_pin = !config.cert_sha256_hex.empty();
        const bool has_ca = !config.ca_pem_path.empty();
        if (has_pin == has_ca) {
            throw std::invalid_argument(
                "--connect requires exactly one TLS 1.3 verification root: `--cert-sha256 <64-hex>` or `--ca-pem <path>`");
        }
        std::string host;
        std::uint16_t port = 0U;
        parse_host_port_endpoint(config.connect_endpoint, host, port);

        QuicConnectOptions opts{};
        opts.host = host;
        opts.port = port;
        opts.server_name = config.server_name.empty() ? host : config.server_name;
        opts.cert_sha256_hex = config.cert_sha256_hex;
        opts.ca_pem_path = config.ca_pem_path;
        opts.client_id = config.client_id.empty() ? "our-viewport" : config.client_id;
        opts.auth_token = config.auth_token;
        quic_bridge_ = QuicSessionBridge::connect(opts);
        endpoint_summary_ = host + ":" + std::to_string(port);
    }

    // 2. Validate authoritative `ServerWelcome` & `--faction` before spinning up `M5` worker threads.
    const WireServerWelcome& welcome = quic_bridge_->welcome();
    if (config.expected_faction_id.has_value() && welcome.faction_id != *config.expected_faction_id) {
        throw std::invalid_argument(
            "ServerWelcome assigned faction_id=" + std::to_string(welcome.faction_id) +
            " (governed server-side by --token), which does not match requested --faction " +
            std::to_string(*config.expected_faction_id));
    }
    assigned_session_id_ = welcome.assigned_session_id;
    assigned_faction_id_ = welcome.faction_id;
    session_state_.reset_from_welcome(welcome);

    // 3. Initialize isolated `M5` content-addressed disk cache & async `UnitAssetStreamBridge`.
    resolved_asset_base_url_ = normalize_asset_base_url_or_default(config.asset_base_url);
    if (!resolved_asset_base_url_.empty()) {
        DiskAssetCacheConfig cache_cfg{};
        cache_cfg.cache_dir = resolve_asset_cache_dir_or_default(config.asset_cache_dir);
        cache_cfg.quota_bytes = config.asset_cache_quota_mb * 1024ULL * 1024ULL;
        asset_cache_ = DiskAssetLruCache::create(cache_cfg);

        UnitAssetStreamConfig stream_cfg{};
        stream_cfg.base_url = resolved_asset_base_url_;
        stream_cfg.disk_cache = asset_cache_;
        stream_cfg.prepare_in_worker_thread = &pack_unit_mesh_on_worker;
        asset_streamer_ = std::shared_ptr<UnitAssetStreamBridge>(
            UnitAssetStreamBridge::create(std::move(stream_cfg)));
        globe_scene.dynamic_entities().attach_unit_asset_streamer(asset_streamer_);
    }

    if (config.apply_welcome_initial_camera && session_state_.initial_camera().has_value()) {
        globe_scene.apply_initial_camera_hint(*session_state_.initial_camera());
    }

    phase_ = ViewportConnectionPhase::Connected;
    disconnect_reason_.clear();
    subscription_initialized_ = false;
    sec_since_last_sub_send_ = kSubscriptionMinIntervalSec;

    // 4. Send initial `WireSubscriptionUpdate` matching the framed camera tier & AOI sphere.
    maybe_send_camera_subscription(globe_scene, true);
    globe_scene.sync_session_entities(session_state_);
    committed = true;
}

void ViewportNetworkCoordinator::maybe_send_camera_subscription(
    const PlanetaryGlobeScene& globe_scene,
    bool force_immediate) noexcept {
    if (!quic_bridge_ || phase_ != ViewportConnectionPhase::Connected) {
        return;
    }

    const PlanetaryCameraState& cam = globe_scene.camera_state();
    const WireSyncTier desired_tier =
        select_sync_tier_for_camera(cam.range_m, globe_scene.camera_ellipsoidal_height_m());
    const std::uint32_t zone_id = globe_scene.dynamic_entities().active_space_zone();
    const EcefVec3 focus_center = wgs84_geodetic_to_ecef(Wgs84Geodetic{
        .longitude_rad = cam.target_longitude_rad,
        .latitude_rad = cam.target_latitude_rad,
        .height_m = cam.target_altitude_m,
    });
    const double focus_radius_m = std::max(150000.0, cam.range_m * 3.0);

    const bool tier_or_zone_changed =
        !subscription_initialized_ ||
        (desired_tier != last_sent_tier_) ||
        (zone_id != last_sent_space_zone_);

    bool aoi_shifted = false;
    if (desired_tier != WireSyncTier::Strategic) {
        const double center_delta = distance_ecef(focus_center, last_sent_focus_center_);
        const double radius_delta = std::abs(focus_radius_m - last_sent_focus_radius_m_);
        aoi_shifted =
            (center_delta > std::max(10000.0, last_sent_focus_radius_m_ * 0.15)) ||
            (radius_delta > std::max(10000.0, last_sent_focus_radius_m_ * 0.25));
    }

    if (!force_immediate && !tier_or_zone_changed) {
        if (!aoi_shifted || sec_since_last_sub_send_ < kSubscriptionMinIntervalSec) {
            return;
        }
    }

    WireSubscriptionUpdate sub{};
    sub.sync_tier = desired_tier;
    sub.enable_coverage_merge = true;
    if (desired_tier != WireSyncTier::Strategic) {
        WireBoundingSphereEcef sphere{};
        sphere.center_ecef[0] = focus_center.x;
        sphere.center_ecef[1] = focus_center.y;
        sphere.center_ecef[2] = focus_center.z;
        sphere.radius_m = focus_radius_m;
        sphere.space_zone_id = zone_id;
        sub.focus_region = sphere;
    }
    quic_bridge_->send_subscription(sub);

    subscription_initialized_ = true;
    last_sent_tier_ = desired_tier;
    last_sent_focus_center_ = focus_center;
    last_sent_focus_radius_m_ = focus_radius_m;
    last_sent_space_zone_ = zone_id;
    sec_since_last_sub_send_ = 0.0;
}

void ViewportNetworkCoordinator::tick(PlanetaryGlobeScene& globe_scene, double dt_real_sec) {
    if (phase_ == ViewportConnectionPhase::Offline || !quic_bridge_) {
        return;
    }

    const double clamped_dt = std::max(0.0, dt_real_sec);
    sec_since_last_sub_send_ += clamped_dt;

    // Always drain any queued messages/frames before inspecting disconnect state so final batches aren't lost.
    session_state_.drain_and_advance(*quic_bridge_, clamped_dt);

    if (phase_ == ViewportConnectionPhase::Connected && !quic_bridge_->is_connected()) {
        phase_ = ViewportConnectionPhase::DisconnectedAlert;
        const QuicSessionTelemetry tel = quic_bridge_->telemetry();
        disconnect_reason_ = tel.last_error.empty()
            ? ("QUIC link closed (" + endpoint_summary_ + ")")
            : tel.last_error;
    }

    if (phase_ == ViewportConnectionPhase::Connected) {
        maybe_send_camera_subscription(globe_scene, false);
    }

    globe_scene.sync_session_entities(session_state_);
}

void ViewportNetworkCoordinator::shutdown(PlanetaryGlobeScene* globe_scene) noexcept {
    if (globe_scene != nullptr) {
        globe_scene->dynamic_entities().attach_unit_asset_streamer(nullptr);
    }
    asset_streamer_.reset();
    asset_cache_.reset();
    if (quic_bridge_) {
        quic_bridge_->close();
        quic_bridge_.reset();
    }
    phase_ = ViewportConnectionPhase::Offline;
    disconnect_reason_.clear();
    endpoint_summary_.clear();
    resolved_asset_base_url_.clear();
    subscription_initialized_ = false;
}

void ViewportNetworkCoordinator::set_server_time_scale(bool pause, float requested_speed) noexcept {
    if (quic_bridge_ && phase_ == ViewportConnectionPhase::Connected) {
        const float clamped_speed = std::clamp(requested_speed, 0.25f, 64.0f);
        (void)quic_bridge_->send_set_time_scale(pause, clamped_speed);
    }
}

void ViewportNetworkCoordinator::toggle_server_pause() noexcept {
    if (quic_bridge_ && phase_ == ViewportConnectionPhase::Connected) {
        const bool next_pause = !session_state_.is_server_paused();
        const float speed = std::max(0.25f, session_state_.actual_speed());
        (void)quic_bridge_->send_set_time_scale(next_pause, speed);
    }
}

void ViewportNetworkCoordinator::cycle_server_speed(int direction) noexcept {
    if (!quic_bridge_ || phase_ != ViewportConnectionPhase::Connected) {
        return;
    }
    static constexpr std::array<float, 5> kSpeedSteps = {0.5f, 1.0f, 2.0f, 4.0f, 16.0f};
    const float cur = session_state_.actual_speed();
    std::size_t best_idx = 1U;
    float best_diff = 1e9f;
    for (std::size_t i = 0U; i < kSpeedSteps.size(); ++i) {
        const float d = std::abs(kSpeedSteps[i] - cur);
        if (d < best_diff) {
            best_diff = d;
            best_idx = i;
        }
    }
    if (direction > 0 && best_idx + 1U < kSpeedSteps.size()) {
        ++best_idx;
    } else if (direction < 0 && best_idx > 0U) {
        --best_idx;
    }
    (void)quic_bridge_->send_set_time_scale(false, kSpeedSteps[best_idx]);
}

void ViewportNetworkCoordinator::set_presentation_frozen(bool frozen) {
    session_state_.set_presentation_frozen(frozen);
}

void ViewportNetworkCoordinator::toggle_presentation_freeze() {
    session_state_.set_presentation_frozen(!session_state_.presentation_frozen());
}

void ViewportNetworkCoordinator::retry_degraded_assets(PlanetaryGlobeScene& globe_scene) {
    globe_scene.dynamic_entities().retry_degraded_assets();
    globe_scene.sync_session_entities(session_state_);
}

QuicSessionTelemetry ViewportNetworkCoordinator::quic_telemetry() const noexcept {
    if (!quic_bridge_) {
        return QuicSessionTelemetry{};
    }
    return quic_bridge_->telemetry();
}

} // namespace our::viewport
