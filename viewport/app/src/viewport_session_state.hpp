#pragma once

// Renderer-independent C++20 presentation state & four-clock decoupler (`2.1b.1`):
// - Zero world authority: read-only consumer of `QuicSessionBridge` (`ServerWelcome`,
//   `ObservedSnapshotBatch`, `56B StateFrame`, `FactEventBatch`, `TacticalGraphicBatch`,
//   `TimeScaleSync`, `ReplayStatusAck`);
// - Strictly separates the four clocks & update frequencies (`REQUIREMENTS.md §6.1`):
//   1. `RealTime`: high-refresh wall clock (`60–600+ Hz` render loop);
//   2. `SimulationTime`: authoritative `20 Hz` (`fixed_dt_ms`) server live tick;
//   3. `PresentationTime`: C0-continuous interpolated/bounded-extrapolated visual clock supporting
//      local read-only freeze (`set_presentation_frozen`) without stalling background `C_NET` ingest;
//   4. `ReplayTime`: isolated historical replay table (`is_replay_frame` / `is_replay_stream`) that
//      never mutates or pollutes live state, plus `12 Hz`-throttled UI telemetry snapshots.
// - Enforces `EntityKey { is_track, id }` isolation (`Lesson 15` / `AC-027`) so own-faction
//   `EntityId (1..N)` and per-faction `TrackId (1..N)` never collide.

#include "quic_session_bridge.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace our::viewport {

/// Composite presentation entity key preventing numerical collision between own-faction `EntityId`
/// (`Actual` / `Reported`) and per-faction `TrackTable` `TrackId` (`Observed` / `Estimated` / `Historical`).
struct EntityKey {
    bool is_track = false;
    std::uint64_t id = 0;

    [[nodiscard]] static constexpr EntityKey from_wire(WireInfoKind info_kind, std::uint64_t raw_id) noexcept {
        return EntityKey{
            .is_track = (info_kind != WireInfoKind::Actual && info_kind != WireInfoKind::Reported),
            .id = raw_id,
        };
    }

    [[nodiscard]] constexpr bool operator==(const EntityKey& other) const noexcept = default;
    [[nodiscard]] constexpr auto operator<=>(const EntityKey& other) const noexcept = default;
};

/// Unpacked `UnitMotionRecord.packed_status` bitfields (`proto/README.md §2.2`).
struct UnpackedUnitStatus {
    float health_ratio = 1.0f;
    WireLinkState link_state = WireLinkState::Unspecified;
    WireControlMode control_mode = WireControlMode::Unspecified;
    WireInfoKind info_kind = WireInfoKind::Unspecified;
    std::uint32_t space_zone_id = 0;
};

/// Unpacked `ClusterMotionRecord.packed_summary` bitfields (`proto/README.md §2.3`).
struct UnpackedClusterSummary {
    float avg_health_ratio = 1.0f;
    WireEchelonLevel echelon = WireEchelonLevel::Unspecified;
    WireInfoKind info_kind = WireInfoKind::Unspecified;
};

[[nodiscard]] UnpackedUnitStatus unpack_unit_status(std::uint32_t packed_status);
[[nodiscard]] UnpackedClusterSummary unpack_cluster_summary(std::uint32_t packed_summary);
[[nodiscard]] std::array<float, 4> unpack_quat_i16_xyzw(const std::int16_t q_i16[4]) noexcept;

/// Smoothly interpolated/presented read-only state for one entity or track contact at `PresentationTime`.
struct PresentedUnitView {
    EntityKey key{};
    std::uint32_t space_zone_id = 0;
    double pos_ecef[3] = {0.0, 0.0, 0.0};
    float vel_mps[3] = {0.0f, 0.0f, 0.0f};
    float ori_quat_xyzw[4] = {0.0f, 0.0f, 0.0f, 1.0f}; // Rotates OpenUR FLU (+X Fwd, +Y Left, +Z Up) -> ECEF

    WireAffiliation affiliation = WireAffiliation::Unspecified;
    WireBattleDimension domain = WireBattleDimension::Unspecified;
    WireEchelonLevel echelon = WireEchelonLevel::Individual;
    WireInfoKind info_kind = WireInfoKind::Unspecified;
    WireProvenanceKind provenance = WireProvenanceKind::Unspecified;
    WireLinkState comms_state = WireLinkState::Unspecified;
    WireControlMode control_mode = WireControlMode::Unspecified;
    WirePostureState posture = WirePostureState::Unspecified;

    std::string function_code;
    float health_ratio = 1.0f;
    float confidence = 1.0f;
    std::uint64_t embarked_in_parent = 0;
    std::uint64_t authoritative_tick = 0;

    /// Resolved `A1` geometric proxy half-extents in FLU meters (`[hx_forward, hy_left, hz_up]`).
    float proxy_box_half_extents_m[3] = {1.5f, 1.0f, 0.75f};
    bool template_known = false;
    bool has_glb_asset_hash = false;
    std::array<std::uint8_t, 32> asset_template_hash{};
    std::array<std::uint8_t, 32> glb_asset_hash{};
    std::optional<WireImpactZone> pos_uncertainty;
};

/// Presented strategic/operational organizational cluster marker.
struct PresentedClusterView {
    std::uint64_t org_id = 0;
    double centroid_ecef[3] = {0.0, 0.0, 0.0};
    float mean_vel_mps[3] = {0.0f, 0.0f, 0.0f};
    float dispersion_radius_m = 50.0f;
    std::uint32_t active_member_count = 0;
    float avg_health_ratio = 1.0f;
    WireEchelonLevel echelon = WireEchelonLevel::Unspecified;
    WireInfoKind info_kind = WireInfoKind::Unspecified;
    std::uint64_t authoritative_tick = 0;
};

/// Explicit `A0–A5` lazy presentation state per tactical unit (`DOMAIN_AND_DATA_MODEL.md`, `DYNAMIC_ARCHITECTURE.md §3.3`).
enum class UnitAssetLodState : std::uint8_t {
    A0_SymbolOnly = 0,
    A1_ProxyBox = 1,
    Streaming = 2,
    A2_A5_PbrMeshReady = 3,
    DegradedAlert = 4,
};

/// `AC-030` aggregated missing/corrupt `M5` unit asset alert entry (`REQUIREMENTS.md §3.2.6`).
struct AssetDegradedAlert {
    std::array<std::uint8_t, 32> glb_asset_hash{};
    std::string glb_asset_hash_hex;
    std::uint32_t http_status_code = 0U;
    std::size_t affected_unit_count = 0U;
    std::string reason;
};

/// Read-only `M5` asset streaming & `A0–A5` LOD breakdown surfaced to `ViewportUiSummary` (`AC-025`, `AC-030`).
struct DynamicAssetTelemetrySummary {
    std::size_t a0_symbol_only_count = 0U;
    std::size_t a1_proxy_count = 0U;
    std::size_t streaming_count = 0U;
    std::size_t a2_a5_pbr_mesh_count = 0U;
    std::size_t degraded_alert_unit_count = 0U;
    std::size_t degraded_unique_asset_count = 0U;
    std::size_t shared_gpu_mesh_count = 0U;
    std::size_t total_gpu_mesh_ref_count = 0U;
    std::uint64_t cache_used_bytes = 0U;
    std::uint64_t cache_quota_bytes = 0U;
    std::uint64_t cache_integrity_failures = 0U;
    std::uint64_t stream_aborts_completed = 0U;
    bool ac030_degraded_alert_active = false;
    std::vector<AssetDegradedAlert> ac030_alerts;
};

/// Low-frequency (`~12 Hz` throttled) summary snapshot consumed by declarative `RmlUi DataModel` bindings.
struct ViewportUiSummary {
    std::uint64_t summary_generation = 0;
    double real_time_elapsed_sec = 0.0;
    std::uint64_t simulation_tick = 0;
    double presentation_tick = 0.0;
    std::uint64_t replay_tick = 0;
    float actual_speed = 1.0f;
    bool server_paused = false;
    bool presentation_frozen = false;
    bool in_replay_mode = false;
    std::size_t active_unit_count = 0;
    std::size_t active_track_count = 0;
    std::size_t active_cluster_count = 0;
    std::size_t unknown_template_count = 0;
    std::size_t fact_event_count = 0;
    std::size_t tactical_graphic_count = 0;
    DynamicAssetTelemetrySummary asset_streaming{};
};

class ViewportSessionState {
public:
    static constexpr double kDefaultUiRefreshIntervalSec = 1.0 / 12.0; // 12 Hz UI telemetry throttle
    static constexpr std::size_t kMaxRetainedFactEvents = 256U;
    /// Prune `Strategic/Operational` cluster markers not refreshed within `40` ticks (`2.0 s` at `20 Hz`)
    /// so zooming into `L_Tactical` / `L_Unit` never leaves stale cluster volumes floating in the 3D scene.
    static constexpr std::uint64_t kClusterStaleExpireTicks = 40U;

    explicit ViewportSessionState(double ui_refresh_interval_sec = kDefaultUiRefreshIntervalSec);

    /// Initialize session constants, `initial_camera`, and `template_hash -> TemplatePresentationMeta`
    /// index from `ServerWelcome` (Single Canonical Entry shared by `--local-mode` and `--connect`).
    void reset_from_welcome(const WireServerWelcome& welcome);

    /// Ingest one batch of reliable stream messages and unreliable `StateFrame` datagrams drained
    /// from `QuicSessionBridge::drain_inbound` (safe to call while `presentation_frozen() == true`).
    void ingest_network_batch(
        const std::vector<WireServerMessage>& stream_messages,
        const std::vector<WireStateFrame>& state_frames);

    /// Drain directly from a live `QuicSessionBridge` and advance `RealTime` + `PresentationTime` in one step.
    void drain_and_advance(QuicSessionBridge& bridge, double dt_real_sec);

    /// Advance `RealTime` (`dt_real_sec >= 0`), evaluate C0-continuous `PresentationTime` poses
    /// (unless `presentation_frozen()`), and refresh the throttled UI summary when due.
    void advance_clocks(double dt_real_sec);

    /// Toggle local read-only `PresentationTime` freeze (`REQUIREMENTS.md §6.2`, `DYNAMIC_ARCHITECTURE.md §4.2`).
    /// Background network ingestion continues uninterrupted; unfreezing smoothly catches up to live truth.
    void set_presentation_frozen(bool frozen);
    [[nodiscard]] bool presentation_frozen() const noexcept { return presentation_frozen_; }

    // --- Four-Clock Accessors ---
    [[nodiscard]] double real_time_elapsed_sec() const noexcept { return real_time_sec_; }
    [[nodiscard]] std::uint64_t fixed_dt_ms() const noexcept { return fixed_dt_ms_; }
    [[nodiscard]] std::uint64_t simulation_tick() const noexcept { return live_latest_tick_; }
    [[nodiscard]] double presentation_tick() const noexcept { return presented_tick_; }
    [[nodiscard]] std::uint64_t replay_tick() const noexcept { return replay_latest_tick_; }
    [[nodiscard]] float actual_speed() const noexcept { return actual_speed_; }
    [[nodiscard]] bool is_server_paused() const noexcept { return server_paused_; }
    [[nodiscard]] bool in_replay_mode() const noexcept { return in_replay_mode_; }

    // --- Catalog & Initial Camera Metadata ---
    [[nodiscard]] const std::optional<WireInitialCameraHint>& initial_camera() const noexcept {
        return initial_camera_;
    }
    [[nodiscard]] const WireTemplatePresentationMeta* find_template(
        const std::array<std::uint8_t, 32>& template_hash) const noexcept;
    [[nodiscard]] std::size_t template_catalog_size() const noexcept { return templates_by_hash_.size(); }

    // --- Active Presented Scene Entities (Live vs Replay isolated, Freeze-respecting) ---
    [[nodiscard]] const std::vector<PresentedUnitView>& presented_units() const noexcept {
        return presented_units_;
    }
    [[nodiscard]] const std::vector<PresentedClusterView>& presented_clusters() const noexcept {
        return presented_clusters_;
    }
    [[nodiscard]] const std::deque<WireFactEvent>& recent_live_events() const noexcept {
        return live_events_;
    }
    [[nodiscard]] const std::deque<WireFactEvent>& recent_replay_events() const noexcept {
        return replay_events_;
    }
    [[nodiscard]] const std::map<std::uint64_t, WireTacticalGraphic>& tactical_graphics() const noexcept {
        return live_graphics_;
    }

    /// Record latest renderer `M5` / `A0–A5` / `AC-030` summary for unified `RmlUi DataModel` readout.
    void update_asset_streaming_telemetry(DynamicAssetTelemetrySummary summary) noexcept;

    /// Returns `true` and populates `out_summary` ONLY when the `~12 Hz` UI refresh cadence fires
    /// (or an immediate mode change occurred), avoiding per-frame RmlUi DataModel churn at `120–600 FPS`.
    bool poll_throttled_ui_summary(ViewportUiSummary& out_summary) noexcept;
    [[nodiscard]] const ViewportUiSummary& latest_ui_summary() const noexcept { return cached_ui_summary_; }

private:
    struct TrackedUnitTrack {
        EntityKey key{};
        std::uint32_t space_zone_id = 0;

        // Authoritative sample history & C0-continuous visual interpolation segment
        bool has_pose = false;
        std::uint64_t auth_tick = 0;
        double auth_pos_ecef[3] = {0.0, 0.0, 0.0};
        float auth_vel_mps[3] = {0.0f, 0.0f, 0.0f};
        float auth_ori_xyzw[4] = {0.0f, 0.0f, 0.0f, 1.0f};

        double seg_start_tick = 0.0;
        double seg_end_tick = 0.0;
        double seg_start_pos_ecef[3] = {0.0, 0.0, 0.0};
        float seg_start_ori_xyzw[4] = {0.0f, 0.0f, 0.0f, 1.0f};

        double visual_pos_ecef[3] = {0.0, 0.0, 0.0};
        float visual_ori_xyzw[4] = {0.0f, 0.0f, 0.0f, 1.0f};

        // Metadata populated by reliable `ObservedSnapshotBatch` (and incrementally updated by `StateFrame`)
        bool has_snapshot_meta = false;
        WireAffiliation affiliation = WireAffiliation::Unspecified;
        WireBattleDimension domain = WireBattleDimension::Unspecified;
        WireEchelonLevel echelon = WireEchelonLevel::Individual;
        WireInfoKind info_kind = WireInfoKind::Unspecified;
        WireProvenanceKind provenance = WireProvenanceKind::Unspecified;
        WireLinkState comms_state = WireLinkState::Unspecified;
        WireControlMode control_mode = WireControlMode::Unspecified;
        WirePostureState posture = WirePostureState::Unspecified;
        std::string function_code;
        float health_ratio = 1.0f;
        float confidence = 1.0f;
        std::uint64_t embarked_in_parent = 0;
        std::array<std::uint8_t, 32> asset_template_hash{};
        std::optional<WireImpactZone> pos_uncertainty;
    };

    struct TimelineStore {
        bool initialized_clock = false;
        std::uint64_t first_tick = 0;
        std::uint64_t latest_tick = 0;
        double sec_since_latest_tick = 0.0;
        double playhead_tick = 0.0;
        std::map<EntityKey, TrackedUnitTrack> units;
        std::map<std::uint64_t, PresentedClusterView> clusters;
    };

    static void apply_pose_sample(
        TrackedUnitTrack& tr,
        double current_playhead_tick,
        std::uint64_t sample_tick,
        const double pos_ecef[3],
        const float vel_mps[3],
        const float ori_xyzw[4]) noexcept;
    static void prune_stale_clusters(TimelineStore& store) noexcept;
    void ingest_snapshot_into(TimelineStore& store, const WireObservedSnapshotBatch& batch);
    void ingest_state_frame_into(TimelineStore& store, const WireStateFrame& frame);
    static void evaluate_unit_at_tick(
        TrackedUnitTrack& track,
        double eval_tick,
        double fixed_dt_sec);
    void rebuild_presented_views(TimelineStore& active_store, double fixed_dt_sec);
    void refresh_ui_summary_now() noexcept;

    double ui_refresh_interval_sec_ = kDefaultUiRefreshIntervalSec;
    double real_time_sec_ = 0.0;
    double next_ui_refresh_sec_ = 0.0;
    bool ui_dirty_immediate_ = true;
    bool ui_summary_unread_ = true;

    std::uint64_t fixed_dt_ms_ = 50;
    float actual_speed_ = 1.0f;
    bool server_paused_ = false;
    bool presentation_frozen_ = false;
    bool in_replay_mode_ = false;
    float replay_speed_ = 1.0f;

    std::uint64_t live_latest_tick_ = 0;
    std::uint64_t replay_latest_tick_ = 0;
    double presented_tick_ = 0.0;

    std::optional<WireInitialCameraHint> initial_camera_;
    std::map<std::array<std::uint8_t, 32>, WireTemplatePresentationMeta> templates_by_hash_;

    TimelineStore live_store_{};
    TimelineStore replay_store_{};

    std::deque<WireFactEvent> live_events_;
    std::deque<WireFactEvent> replay_events_;
    std::map<std::uint64_t, WireTacticalGraphic> live_graphics_;

    std::vector<WireServerMessage> scratch_stream_msgs_;
    std::vector<WireStateFrame> scratch_state_frames_;

    std::vector<PresentedUnitView> presented_units_;
    std::vector<PresentedClusterView> presented_clusters_;
    DynamicAssetTelemetrySummary asset_telemetry_{};
    ViewportUiSummary cached_ui_summary_{};
};

} // namespace our::viewport
