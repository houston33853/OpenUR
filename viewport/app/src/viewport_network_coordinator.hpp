#pragma once

// Networked Session & M5 Asset Streaming Mediator (`2.1b.3a`):
// - Unifies single-machine `--local-mode` (`our-server` auto-launch + SHA-256 TLS 1.3 cert pinning)
//   and dedicated remote room `--connect` (`--cert-sha256` or `--ca-pem`) behind a single canonical
//   non-UI coordinator shared by `our-viewport` and headless E2E CTests;
// - Bridges `QuicSessionBridge` (`C_NET`), `ViewportSessionState` (four-clock presentation state),
//   `DiskAssetLruCache` + `UnitAssetStreamBridge` (`M5` async `.glb / KTX2` Range streamer with
//   worker-thread `SurfaceOrientation` tangent packing), and `PlanetaryGlobeScene`;
// - Evaluates camera altitude/slant-range to drive throttled `WireSubscriptionUpdate` (`Strategic /
//   Operational / Tactical / Unit` + ECEF AOI bounding sphere);
// - Surfaces deterministic Fail-Fast disconnect alerts (`DisconnectedAlert`) without silent reconnects
//   or world-authority mutation.

#include "disk_asset_lru_cache.hpp"
#include "planetary_globe_scene.hpp"
#include "quic_session_bridge.hpp"
#include "unit_asset_stream_bridge.hpp"
#include "viewport_session_state.hpp"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace our::viewport {

enum class ViewportConnectionPhase : std::uint8_t {
    Offline = 0,
    Connected = 1,
    DisconnectedAlert = 2,
};

[[nodiscard]] std::string_view connection_phase_label(ViewportConnectionPhase phase) noexcept;
[[nodiscard]] std::string_view sync_tier_label(WireSyncTier tier) noexcept;

/// Compute the canonical `WireSyncTier` from camera slant range & ellipsoidal height (`DYNAMIC_ARCHITECTURE.md §3.3`).
/// - `> 450 km` -> `Strategic` (`ClusterMotionRecord` organizational echelons, global view)
/// - `> 120 km` -> `Operational`
/// - `> 15 km`  -> `Tactical` (frames `90 km` regional theaters with individual `A1` tactical units)
/// - `<= 15 km` -> `Unit` (close-in `A2..A5` PBR `.glb` geometry & articulated parts)
[[nodiscard]] WireSyncTier select_sync_tier_for_camera(
    double camera_range_m,
    double camera_ellipsoidal_height_m) noexcept;

struct ViewportNetworkConfig {
    bool local_mode = false;
    std::filesystem::path server_bin_path{};
    std::optional<std::filesystem::path> scenario_path{};

    std::string connect_endpoint{}; // `<host>:<port>` or `[<ipv6>]:<port>`
    std::string server_name = "localhost";
    std::string cert_sha256_hex{};
    std::filesystem::path ca_pem_path{};
    std::string auth_token{};
    std::optional<std::uint32_t> expected_faction_id{};
    std::string client_id = "our-viewport";

    std::string asset_base_url{};
    std::filesystem::path asset_cache_dir{};
    std::uint64_t asset_cache_quota_mb = 256U;
    bool apply_welcome_initial_camera = true;

    [[nodiscard]] bool is_network_requested() const noexcept {
        return local_mode || !connect_endpoint.empty();
    }
};

/// Parse `<host>:<port>` or `[<ipv6>]:<port>` Fail-Fast (`throws std::invalid_argument` on malformed input).
void parse_host_port_endpoint(
    std::string_view endpoint,
    std::string& out_host,
    std::uint16_t& out_port);

/// Locate sibling or workspace `our-server` binary Fail-Fast when `--server-bin` is omitted in `--local-mode`.
[[nodiscard]] std::filesystem::path resolve_local_server_binary(
    const std::filesystem::path& explicit_server_bin,
    const std::filesystem::path& argv0_hint = {});

class ViewportNetworkCoordinator {
public:
    ViewportNetworkCoordinator() = default;
    ~ViewportNetworkCoordinator();

    ViewportNetworkCoordinator(const ViewportNetworkCoordinator&) = delete;
    ViewportNetworkCoordinator& operator=(const ViewportNetworkCoordinator&) = delete;

    /// Establish QUIC dual-channel session, initialize `ViewportSessionState` from `ServerWelcome`,
    /// bind `M5` `UnitAssetStreamBridge` onto `globe_scene.dynamic_entities()`, apply optional
    /// `initial_camera`, and dispatch the initial `WireSubscriptionUpdate`.
    /// Throws `std::exception` Fail-Fast if configuration, binary, TLS pin, or handshake fails.
    void start_and_bind(
        const ViewportNetworkConfig& config,
        PlanetaryGlobeScene& globe_scene,
        const std::filesystem::path& argv0_hint = {});

    /// Drain inbound QUIC `Stream` + `56B StateFrame` messages, detect peer/transport disconnects
    /// Fail-Fast (`DisconnectedAlert`), update `PresentationTime` poses, refresh throttled camera AOI
    /// `WireSubscriptionUpdate`, and synchronize `globe_scene` dynamic entities & `M5` asset telemetry.
    void tick(PlanetaryGlobeScene& globe_scene, double dt_real_sec);

    /// Cleanly detach `M5` streamer from `globe_scene`, close QUIC session, and reap local `our-server`.
    void shutdown(PlanetaryGlobeScene* globe_scene = nullptr) noexcept;

    // --- Interactive Non-Authoritative Uplink & View Controls ---
    void set_server_time_scale(bool pause, float requested_speed) noexcept;
    void toggle_server_pause() noexcept;
    void cycle_server_speed(int direction) noexcept;
    void set_presentation_frozen(bool frozen);
    void toggle_presentation_freeze();
    void retry_degraded_assets(PlanetaryGlobeScene& globe_scene);

    // --- Observability & State Accessors ---
    [[nodiscard]] ViewportConnectionPhase phase() const noexcept { return phase_; }
    [[nodiscard]] bool is_active() const noexcept { return phase_ != ViewportConnectionPhase::Offline; }
    [[nodiscard]] bool is_connected() const noexcept { return phase_ == ViewportConnectionPhase::Connected; }
    [[nodiscard]] bool has_disconnect_alert() const noexcept {
        return phase_ == ViewportConnectionPhase::DisconnectedAlert;
    }
    [[nodiscard]] const std::string& disconnect_reason() const noexcept { return disconnect_reason_; }
    [[nodiscard]] const std::string& endpoint_summary() const noexcept { return endpoint_summary_; }
    [[nodiscard]] const std::string& resolved_asset_base_url() const noexcept { return resolved_asset_base_url_; }
    [[nodiscard]] WireSyncTier current_sync_tier() const noexcept { return last_sent_tier_; }
    [[nodiscard]] std::uint32_t assigned_faction_id() const noexcept { return assigned_faction_id_; }
    [[nodiscard]] std::uint64_t assigned_session_id() const noexcept { return assigned_session_id_; }
    [[nodiscard]] QuicSessionTelemetry quic_telemetry() const noexcept;

    [[nodiscard]] ViewportSessionState& session_state() noexcept { return session_state_; }
    [[nodiscard]] const ViewportSessionState& session_state() const noexcept { return session_state_; }

private:
    void maybe_send_camera_subscription(const PlanetaryGlobeScene& globe_scene, bool force_immediate) noexcept;

    ViewportConnectionPhase phase_ = ViewportConnectionPhase::Offline;
    std::unique_ptr<QuicSessionBridge> quic_bridge_;
    std::shared_ptr<DiskAssetLruCache> asset_cache_;
    std::shared_ptr<UnitAssetStreamBridge> asset_streamer_;
    ViewportSessionState session_state_{};

    std::uint64_t assigned_session_id_ = 0U;
    std::uint32_t assigned_faction_id_ = 0U;
    std::string endpoint_summary_;
    std::string resolved_asset_base_url_;
    std::string disconnect_reason_;

    bool subscription_initialized_ = false;
    WireSyncTier last_sent_tier_ = WireSyncTier::Tactical;
    EcefVec3 last_sent_focus_center_{};
    double last_sent_focus_radius_m_ = 0.0;
    std::uint32_t last_sent_space_zone_ = 0U;
    double sec_since_last_sub_send_ = 0.0;
};

} // namespace our::viewport
