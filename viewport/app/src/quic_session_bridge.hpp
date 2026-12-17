#pragma once

// Symbol-isolated C++20 QUIC dual-channel client bridge (`our_quic_net`, `2.1b.0`):
// - Reliable ordered control/event plane over QUIC Bidirectional `Stream` (`u32 LE` + Protobuf);
// - High-frequency motion plane over QUIC Unreliable `Datagram` (`24B Header + N * 56B StateFrame`);
// - Single-machine `our-server --local-mode` child process auto-launcher with SHA-256 TLS 1.3
//   certificate fingerprint pinning (shared Single Canonical Entry with remote room connections).
//
// Architectural Invariant:
// - Zero `ngtcp2`, `openssl`, `google::protobuf`, `absl`, or `Filament` headers cross this boundary.
// - Zero C++ exceptions cross this boundary (`FIL-03`): every exported entry is `noexcept`; fallible
//   factories return `AbiStatus` and are re-thrown by inline wrappers in the caller's TU.

#include "abi_status.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#if defined(_WIN32)
    #if defined(OUR_QUIC_NET_EXPORTS)
        #define OUR_QUIC_NET_API __declspec(dllexport)
    #else
        #define OUR_QUIC_NET_API __declspec(dllimport)
    #endif
#else
    #define OUR_QUIC_NET_API __attribute__((visibility("default")))
#endif

namespace our::viewport {

/// Wire protocol version matching `our_session_net::wire::PROTOCOL_VERSION`.
inline constexpr std::uint32_t kWireProtocolVersion = 1U;

/// Magic header `b"OURS"` (`[0x4F, 0x55, 0x52, 0x53]` -> little-endian `0x5352554F`).
inline constexpr std::uint32_t kStateFrameMagicLe = 0x5352554FU;
inline constexpr std::size_t kMaxDatagramRecords = 20U;
inline constexpr std::size_t kMaxDatagramBytes = 1200U;

// ============================================================================
// 1. Fixed Little-Endian `StateFrame` POD Layouts (`proto/README.md §2–§3`)
// ============================================================================

struct StateFrameHeader {
    std::uint32_t magic = kStateFrameMagicLe;
    std::uint16_t flags = 0;        // bit 0: 0=Unit, 1=Cluster; bit 1: is_replay_frame
    std::uint16_t record_count = 0; // <= 20
    std::uint64_t tick = 0;
    std::uint32_t frame_seq = 0;
    std::uint32_t reserved_crc32 = 0;
};

struct UnitMotionRecord {
    std::uint64_t track_or_entity_id = 0;
    double pos_x_ecef = 0.0;
    double pos_y_ecef = 0.0;
    double pos_z_ecef = 0.0;
    float vel_x = 0.0f;
    float vel_y = 0.0f;
    float vel_z = 0.0f;
    std::int16_t ori_quat_i16[4] = {0, 0, 0, 32767};
    std::uint32_t packed_status = 0;
};

struct ClusterMotionRecord {
    std::uint64_t org_id = 0;
    double centroid_x_ecef = 0.0;
    double centroid_y_ecef = 0.0;
    double centroid_z_ecef = 0.0;
    float mean_vel_x = 0.0f;
    float mean_vel_y = 0.0f;
    float mean_vel_z = 0.0f;
    float dispersion_radius_m = 0.0f;
    std::uint32_t active_member_count = 0;
    std::uint32_t packed_summary = 0;
};

static_assert(sizeof(StateFrameHeader) == 24, "StateFrameHeader must be exactly 24 bytes");
static_assert(offsetof(StateFrameHeader, magic) == 0);
static_assert(offsetof(StateFrameHeader, flags) == 4);
static_assert(offsetof(StateFrameHeader, record_count) == 6);
static_assert(offsetof(StateFrameHeader, tick) == 8);
static_assert(offsetof(StateFrameHeader, frame_seq) == 16);
static_assert(offsetof(StateFrameHeader, reserved_crc32) == 20);

static_assert(sizeof(UnitMotionRecord) == 56, "UnitMotionRecord must be exactly 56 bytes");
static_assert(offsetof(UnitMotionRecord, track_or_entity_id) == 0);
static_assert(offsetof(UnitMotionRecord, pos_x_ecef) == 8);
static_assert(offsetof(UnitMotionRecord, pos_y_ecef) == 16);
static_assert(offsetof(UnitMotionRecord, pos_z_ecef) == 24);
static_assert(offsetof(UnitMotionRecord, vel_x) == 32);
static_assert(offsetof(UnitMotionRecord, vel_y) == 36);
static_assert(offsetof(UnitMotionRecord, vel_z) == 40);
static_assert(offsetof(UnitMotionRecord, ori_quat_i16) == 44);
static_assert(offsetof(UnitMotionRecord, packed_status) == 52);

static_assert(sizeof(ClusterMotionRecord) == 56, "ClusterMotionRecord must be exactly 56 bytes");
static_assert(offsetof(ClusterMotionRecord, org_id) == 0);
static_assert(offsetof(ClusterMotionRecord, centroid_x_ecef) == 8);
static_assert(offsetof(ClusterMotionRecord, centroid_y_ecef) == 16);
static_assert(offsetof(ClusterMotionRecord, centroid_z_ecef) == 24);
static_assert(offsetof(ClusterMotionRecord, mean_vel_x) == 32);
static_assert(offsetof(ClusterMotionRecord, mean_vel_y) == 36);
static_assert(offsetof(ClusterMotionRecord, mean_vel_z) == 40);
static_assert(offsetof(ClusterMotionRecord, dispersion_radius_m) == 44);
static_assert(offsetof(ClusterMotionRecord, active_member_count) == 48);
static_assert(offsetof(ClusterMotionRecord, packed_summary) == 52);

/// Decoded `StateFrame` datagram batch emitted by `C_NET` to `C_RENDER`.
struct WireStateFrame {
    bool is_cluster = false;
    bool is_replay_frame = false;
    std::uint64_t tick = 0;
    std::uint32_t frame_seq = 0;
    std::vector<UnitMotionRecord> units;
    std::vector<ClusterMotionRecord> clusters;
};

OUR_QUIC_NET_API AbiStatus decode_state_frame_bytes_abi(
    const std::uint8_t* data,
    std::size_t len,
    WireStateFrame& out_frame,
    std::string& out_error) noexcept;

/// Parse and validate a raw `StateFrame` datagram payload Fail-Fast (throws `std::runtime_error` on malformed bytes).
inline WireStateFrame decode_state_frame_bytes(const std::uint8_t* data, std::size_t len) {
    WireStateFrame out{};
    std::string err;
    throw_if_abi_error(decode_state_frame_bytes_abi(data, len, out, err), err);
    return out;
}

// ============================================================================
// 2. Wire Protocol Enums & Pure C++20 Value Envelopes (`proto/our_protocol.proto`)
// ============================================================================

enum class WireSyncTier : std::uint8_t {
    Unspecified = 0,
    Strategic = 1,
    Operational = 2,
    Tactical = 3,
    Unit = 4,
};

enum class WireControlMode : std::uint8_t {
    Unspecified = 0,
    ScriptedBot = 1,
    OnboardAi = 2,
    SimulatedOperatorAi = 3,
    HumanRemote = 4,
};

enum class WireLinkState : std::uint8_t {
    Unspecified = 0,
    Connected = 1,
    Degraded = 2,
    Lost = 3,
};

enum class WireInfoKind : std::uint8_t {
    Unspecified = 0,
    Actual = 1,
    Observed = 2,
    Reported = 3,
    Estimated = 4,
    Historical = 5,
    Annotation = 6,
};

enum class WireProvenanceKind : std::uint8_t {
    Unspecified = 0,
    RealData = 1,
    FictionalParam = 2,
    ModelPredicted = 3,
};

enum class WireAffiliation : std::uint8_t {
    Unspecified = 0,
    Friendly = 1,
    Hostile = 2,
    Neutral = 3,
    Unknown = 4,
    Assumed = 5,
    Simulated = 6,
};

enum class WireBattleDimension : std::uint8_t {
    Unspecified = 0,
    Air = 1,
    Ground = 2,
    Surface = 3,
    Subsurface = 4,
    Space = 5,
    CyberInfo = 6,
};

enum class WireEchelonLevel : std::uint8_t {
    Unspecified = 0,
    Individual = 1,
    Squad = 2,
    Platoon = 3,
    Company = 4,
    Battalion = 5,
    Regiment = 6,
    Brigade = 7,
    Division = 8,
    Corps = 9,
    Theater = 10,
};

enum class WirePostureState : std::uint8_t {
    Unspecified = 0,
    Transit = 1,
    Combat = 2,
    Stealth = 3,
    Deploying = 4,
};

enum class WireGraphicKind : std::uint8_t {
    Unspecified = 0,
    MergedCoverage = 1,
    Trajectory = 2,
    PhaseLine = 3,
    C2Link = 4,
    ZonePolygon = 5,
    Annotation = 6,
};

struct WireInitialCameraHint {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_m = 0.0;
    double half_extent_m = 45000.0;
};

struct WireCameraMountMeta {
    std::string mount_id;
    float offset_body_flu_m[3] = {0.0f, 0.0f, 0.0f};
    float default_yaw_rad = 0.0f;
    float default_pitch_rad = 0.0f;
    float fov_vertical_rad = 0.78539816f;
};

struct WireTemplatePresentationMeta {
    std::array<std::uint8_t, 32> template_hash{};
    std::string logical_id;
    std::uint32_t version = 1;
    WireProvenanceKind provenance = WireProvenanceKind::Unspecified;
    std::string symbol_pack_id;
    WireBattleDimension domain = WireBattleDimension::Unspecified;
    WireEchelonLevel default_echelon = WireEchelonLevel::Individual;
    std::string function_code;
    float proxy_box_half_extents_m[3] = {1.0f, 1.0f, 1.0f};
    bool has_glb_asset_hash = false;
    std::array<std::uint8_t, 32> glb_asset_hash{};
    std::vector<WireCameraMountMeta> camera_mounts;
    std::string audio_profile_id;
};

struct WireServerWelcome {
    bool accepted = false;
    std::string reject_reason;
    std::uint64_t assigned_session_id = 0;
    std::uint32_t faction_id = 0;
    std::uint32_t permission_mask = 0;
    std::array<std::uint8_t, 32> scenario_hash{};
    std::uint64_t fixed_dt_ms = 50;
    std::uint64_t current_tick = 0;
    float actual_speed = 1.0f;
    bool is_paused = false;
    std::optional<WireInitialCameraHint> initial_camera;
    std::vector<WireTemplatePresentationMeta> template_catalog;
};

struct WireImpactZone {
    double center_ecef[3] = {0.0, 0.0, 0.0};
    float semi_major_m = 0.0f;
    float semi_minor_m = 0.0f;
    float orientation_rad = 0.0f;
};

struct WireSymbolSpec {
    std::string pack_id;
    WireAffiliation affiliation = WireAffiliation::Unspecified;
    WireBattleDimension domain = WireBattleDimension::Unspecified;
    WireEchelonLevel echelon = WireEchelonLevel::Unspecified;
    std::string function_code;
    float health_ratio = 1.0f;
    WireLinkState comms_state = WireLinkState::Unspecified;
    WireControlMode control_mode = WireControlMode::Unspecified;
    WireInfoKind info_certainty = WireInfoKind::Unspecified;
};

struct WireObservedEntity {
    std::uint64_t track_or_entity_id = 0;
    WireInfoKind info_kind = WireInfoKind::Unspecified;
    WireProvenanceKind provenance = WireProvenanceKind::Unspecified;
    std::uint64_t observed_tick = 0;
    float confidence = 1.0f;
    std::uint32_t space_zone_id = 0;
    double pos_ecef[3] = {0.0, 0.0, 0.0};
    float ori_quat_xyzw[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    double vel_ecef[3] = {0.0, 0.0, 0.0};
    std::optional<WireImpactZone> pos_uncertainty;
    WireSymbolSpec symbol{};
    std::array<std::uint8_t, 32> asset_template_hash{};
    WirePostureState posture = WirePostureState::Unspecified;
    std::uint64_t embarked_in_parent = 0;
};

struct WireObservedSnapshotBatch {
    std::uint64_t server_tick = 0;
    bool is_replay_frame = false;
    std::vector<WireObservedEntity> entities;
};

struct WireFactEvent {
    std::uint64_t tick = 0;
    std::uint64_t seq_in_tick = 0;
    WireSyncTier min_tier = WireSyncTier::Unspecified;
    std::string source_kind;
    std::string event_type;
    std::string payload_json;
};

struct WireFactEventBatch {
    std::uint64_t from_tick = 0;
    std::uint64_t to_tick = 0;
    bool is_replay_stream = false;
    std::vector<WireFactEvent> events;
};

struct WireControlLeaseAck {
    bool granted = false;
    std::uint64_t entity_id = 0;
    std::string slot_id;
    std::uint64_t lease_token = 0;
    WireControlMode active_mode = WireControlMode::Unspecified;
    std::string reject_reason;
};

struct WireEcefPoint {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct WireTacticalGraphic {
    std::uint64_t graphic_id = 0;
    std::string layer_id;
    WireGraphicKind kind = WireGraphicKind::Unspecified;
    WireAffiliation affiliation = WireAffiliation::Unspecified;
    WireInfoKind info_kind = WireInfoKind::Unspecified;
    std::string channel_id;
    std::vector<std::vector<WireEcefPoint>> outer_rings;
    std::vector<std::vector<WireEcefPoint>> hole_rings;
    std::string label;
    std::uint64_t expire_tick = 0;
};

struct WireTacticalGraphicBatch {
    std::uint64_t server_tick = 0;
    bool replace_layer = false;
    std::vector<WireTacticalGraphic> graphics;
    std::vector<std::uint64_t> removed_graphic_ids;
};

struct WireTimeScaleSync {
    std::uint64_t server_tick = 0;
    float requested_speed = 1.0f;
    float actual_speed = 1.0f;
    bool is_paused = false;
};

struct WireReplayStatusAck {
    bool accepted = false;
    std::string reject_reason;
    bool in_replay_mode = false;
    std::uint64_t replay_tick = 0;
    float replay_speed = 1.0f;
    std::uint64_t earliest_available_tick = 0;
    std::uint64_t latest_available_tick = 0;
};

struct WireForkSessionAck {
    bool accepted = false;
    std::string reject_reason;
    std::string session_name;
    std::uint64_t forked_tick = 0;
    std::string quic_addr;
    std::string cert_sha256;
    std::vector<std::uint8_t> state_hash;
};

using WireServerMessage = std::variant<
    WireObservedSnapshotBatch,
    WireFactEventBatch,
    WireControlLeaseAck,
    WireTacticalGraphicBatch,
    WireTimeScaleSync,
    WireReplayStatusAck,
    WireForkSessionAck>;

struct WireBoundingSphereEcef {
    double center_ecef[3] = {0.0, 0.0, 0.0};
    double radius_m = 100000.0;
    std::uint32_t space_zone_id = 0;
};

struct WireSubscriptionUpdate {
    WireSyncTier sync_tier = WireSyncTier::Tactical;
    std::optional<WireBoundingSphereEcef> focus_region;
    std::vector<std::string> visible_layer_ids;
    bool enable_coverage_merge = true;
    std::uint32_t max_bandwidth_kbps = 0;
};

struct WireControlInput {
    std::uint64_t entity_id = 0;
    std::string slot_id;
    std::uint64_t lease_token = 0;
    float desired_throttle = 0.0f;
    float desired_yaw_rate = 0.0f;
    float desired_pitch_or_climb = 0.0f;
    float gimbal_yaw = 0.0f;
    float gimbal_pitch = 0.0f;
    std::uint32_t trigger_effector_mask = 0;
    WirePostureState requested_posture = WirePostureState::Unspecified;
};

// ============================================================================
// 3. Local `our-server --local-mode` Child Process Auto-Launcher (`OPERATIONS_AND_CONFIG.md §1.1`)
// ============================================================================

struct ServerReadyBanner {
    std::string host;
    std::uint16_t quic_port = 0;
    std::string metrics_addr;
    std::string cert_sha256_hex; // 64-char SHA-256 hex digest of server's ephemeral TLS 1.3 leaf cert
    std::string scenario_hash_hex;
};

/// RAII child-process owner for single-machine `our-server --local-mode`.
/// Guarantees deterministic `SIGTERM -> waitpid -> SIGKILL` cleanup on destruction.
class OUR_QUIC_NET_API EmbeddedServerProcess {
public:
    static EmbeddedServerProcess spawn_local(
        const std::filesystem::path& server_bin_path,
        const std::optional<std::filesystem::path>& scenario_path = std::nullopt) {
        std::unique_ptr<EmbeddedServerProcess> out;
        std::string err;
        throw_if_abi_error(spawn_local_abi(server_bin_path, scenario_path, out, err), err);
        return std::move(*out);
    }

    static AbiStatus spawn_local_abi(
        const std::filesystem::path& server_bin_path,
        const std::optional<std::filesystem::path>& scenario_path,
        std::unique_ptr<EmbeddedServerProcess>& out_proc,
        std::string& out_error) noexcept;

    ~EmbeddedServerProcess();

    EmbeddedServerProcess(const EmbeddedServerProcess&) = delete;
    EmbeddedServerProcess& operator=(const EmbeddedServerProcess&) = delete;
    EmbeddedServerProcess(EmbeddedServerProcess&& other) noexcept;
    EmbeddedServerProcess& operator=(EmbeddedServerProcess&& other) noexcept;

    [[nodiscard]] const ServerReadyBanner& ready_banner() const noexcept { return banner_; }
    [[nodiscard]] bool is_running() const noexcept;

    /// Explicitly terminate and reap the `our-server` child process.
    void shutdown() noexcept;

private:
    struct Impl;
    EmbeddedServerProcess(std::unique_ptr<Impl> impl, ServerReadyBanner banner) noexcept;

    std::unique_ptr<Impl> impl_;
    ServerReadyBanner banner_{};
};

// ============================================================================
// 4. Asynchronous Dual-Channel QUIC Client Bridge (`C_NET` thread <-> `C_RENDER`)
// ============================================================================

struct QuicConnectOptions {
    std::string host = "127.0.0.1";
    std::uint16_t port = 7443;
    std::string server_name = "localhost";
    /// Exactly ONE of `cert_sha256_hex` (64-char lowercase/uppercase hex) or `ca_pem_path` is required.
    /// Insecure unverified TLS connections are strictly forbidden (Fail-Fast).
    std::string cert_sha256_hex;
    std::filesystem::path ca_pem_path;
    std::string client_id = "our-viewport";
    std::string auth_token;
    std::uint32_t protocol_version_override = kWireProtocolVersion;
    std::uint32_t handshake_timeout_ms = 8000;
};

struct QuicSessionTelemetry {
    bool connected = false;
    std::uint64_t stream_messages_received = 0;
    std::uint64_t datagrams_received = 0;
    std::uint64_t stale_datagrams_dropped = 0;
    std::uint64_t ring_overflow_datagrams_dropped = 0;
    std::uint64_t commands_sent = 0;
    std::string last_error;
};

/// Non-blocking dual-channel QUIC client owning an isolated `C_NET` background I/O thread.
class OUR_QUIC_NET_API QuicSessionBridge {
public:
    /// Connect to a remote or already-running `our-server` using pinned SHA-256 or CA PEM verification.
    /// Blocks only until `ClientHello <-> ServerWelcome` completes or throws Fail-Fast.
    static std::unique_ptr<QuicSessionBridge> connect(const QuicConnectOptions& options) {
        std::unique_ptr<QuicSessionBridge> out;
        std::string err;
        throw_if_abi_error(connect_abi(options, out, err), err);
        return out;
    }

    /// Auto-launch a local `our-server --local-mode` child process and connect over pinned loopback QUIC
    /// via the exact same canonical QUIC handshake & dual-channel pipeline as `connect()`.
    static std::unique_ptr<QuicSessionBridge> connect_local_autolaunch(
        const std::filesystem::path& server_bin_path,
        const std::optional<std::filesystem::path>& scenario_path = std::nullopt,
        std::string client_id = "our-viewport-local",
        std::string auth_token = {}) {
        std::unique_ptr<QuicSessionBridge> out;
        std::string err;
        throw_if_abi_error(
            connect_local_autolaunch_abi(
                server_bin_path, scenario_path, std::move(client_id), std::move(auth_token), out, err),
            err);
        return out;
    }

    static AbiStatus connect_abi(
        const QuicConnectOptions& options,
        std::unique_ptr<QuicSessionBridge>& out_bridge,
        std::string& out_error) noexcept;

    static AbiStatus connect_local_autolaunch_abi(
        const std::filesystem::path& server_bin_path,
        const std::optional<std::filesystem::path>& scenario_path,
        std::string client_id,
        std::string auth_token,
        std::unique_ptr<QuicSessionBridge>& out_bridge,
        std::string& out_error) noexcept;

    ~QuicSessionBridge();

    QuicSessionBridge(const QuicSessionBridge&) = delete;
    QuicSessionBridge& operator=(const QuicSessionBridge&) = delete;

    [[nodiscard]] const WireServerWelcome& welcome() const noexcept;
    [[nodiscard]] std::optional<ServerReadyBanner> local_server_banner() const noexcept;
    [[nodiscard]] QuicSessionTelemetry telemetry() const noexcept;
    [[nodiscard]] bool is_connected() const noexcept;

    /// Drain all pending reliable-stream messages and `StateFrame` datagrams in O(1) swap without blocking `C_RENDER`.
    void drain_inbound(
        std::vector<WireServerMessage>& out_stream_messages,
        std::vector<WireStateFrame>& out_state_frames) noexcept;

    // --- Non-blocking Uplink Methods (`C_RENDER -> C_NET` control stream) ---
    // All `noexcept` (`FIL-03`). A ClientEnvelope that cannot be framed (> 16 MiB) is a fatal contract
    // violation: the session is torn down Fail-Fast and the reason surfaces via `is_connected() == false`
    // and `telemetry().last_error` (no silent drop while the session keeps running).
    void send_subscription(const WireSubscriptionUpdate& sub) noexcept;
    std::uint64_t send_set_time_scale(bool pause, float requested_speed, std::uint64_t target_tick = 0) noexcept;
    std::uint64_t send_acquire_lease(std::uint64_t entity_id, std::string_view slot_id) noexcept;
    std::uint64_t send_release_lease(std::uint64_t entity_id, std::string_view slot_id, std::uint64_t lease_token) noexcept;
    std::uint64_t send_lease_heartbeat(std::uint64_t entity_id, std::string_view slot_id, std::uint64_t lease_token) noexcept;
    std::uint64_t send_control_input(const WireControlInput& input, std::uint64_t target_tick = 0) noexcept;
    std::uint64_t send_replay_seek(bool enter_replay, std::uint64_t target_tick, float replay_speed) noexcept;
    std::uint64_t send_fork_session(std::uint64_t checkpoint_tick, std::string_view new_session_name) noexcept;

    /// Cleanly send QUIC `CONNECTION_CLOSE`, join `C_NET` thread, and terminate any owned local `our-server`.
    void close() noexcept;

private:
    struct Impl;
    explicit QuicSessionBridge(std::unique_ptr<Impl> impl) noexcept;

    std::unique_ptr<Impl> impl_;
};

} // namespace our::viewport
