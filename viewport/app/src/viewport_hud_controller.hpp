#pragma once

// Canonical RmlUi Declarative HUD `DataModel` Controller (`2.1a.3` + `2.1b.3`):
// - Single Canonical Entry binding `viewport/app/ui/diagnostics.rml` across `our-viewport`
//   (windowed & headless modes) and automated E2E CTests (`viewport_live_session_e2e_test`);
// - Strictly decouples `12 Hz` UI telemetry updates from `60–600+ Hz` `RealTime` 3D rendering,
//   with zero-frame-lag immediate updates on `AC-030` asset alerts, QUIC disconnect alerts,
//   or interactive user controls;
// - Provides stateless live-unit camera framing & continuous follow helpers (`[F]` / `單位特寫`)
//   driven purely by authoritative `PresentedUnitView` ECEF telemetry (zero hardcoded coordinates).

#include "pbr_showcase_scene.hpp"
#include "planetary_globe_scene.hpp"
#include "rmlui_filament_bridge.hpp"
#include "viewport_network_coordinator.hpp"

#include <RmlUi/Core/DataModelHandle.h>

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace our::viewport {

/// Cycle to the next live `PresentedUnitView`, lock `out_tracked_key`, and frame `io_cam` at close-in
/// tactical PBR inspection range (`28..450 m` scaled by unit `proxy_box_half_extents_m`).
[[nodiscard]] bool acquire_next_live_unit_focus(
    const std::vector<PresentedUnitView>& units,
    std::size_t& io_cursor,
    std::optional<EntityKey>& out_tracked_key,
    PlanetaryCameraState& io_cam) noexcept;

/// Keep `io_cam`'s geodetic target anchor locked onto `tracked_key`'s live `PresentationTime` ECEF position
/// while allowing free user orbit (`heading_rad / tilt_rad`) and zoom (`range_m`).
/// Returns `false` (and clears `io_tracked_key`) if the unit despawned or left the AOI.
[[nodiscard]] bool update_tracked_unit_camera_anchor(
    const std::vector<PresentedUnitView>& units,
    std::optional<EntityKey>& io_tracked_key,
    PlanetaryCameraState& io_cam) noexcept;

struct ViewportHudController {
    Rml::DataModelHandle handle{};

    std::string hud_title = "OUR 引擎診斷 [F12]";
    std::string footer_hint = "左鍵漫遊 | 右鍵/Shift俯仰 | 滾輪縮放 | R 復位 | F12 面板";

    bool is_globe_mode = true;
    bool is_instanced_mode = false;
    bool is_network_mode = false;
    bool is_net_connected = false;
    bool has_disconnect_alert = false;
    bool has_ac030_alert = false;
    bool has_load_error = false;
    bool server_paused = false;
    bool presentation_frozen = false;
    int speed_tag = 1;
    int quality_index = 2;

    std::string backend_name = "Metal";
    std::string frame_summary = "16.7 ms | 60.0 FPS";
    std::string net_status_badge = "OFFLINE";
    std::string net_session_meta = "-";
    std::string disconnect_alert_text;
    std::string clock_summary = "-";
    std::string entity_summary = "-";
    std::string m5_lod_summary = "-";
    std::string m5_cache_summary = "-";
    std::string ac030_alert_text;
    std::string pause_btn_text = "暫停 [Space]";
    std::string freeze_btn_text = "凍結 [P]";

    std::string wgs84_summary = "-";
    std::string tiles_summary = "-";
    std::string stream_summary = "-";
    std::string instances_summary = "-";
    std::string pipeline_summary = "-";
    std::string load_error_text;

    float max_sse = 16.0f;
    float sun_lon_deg = 128.0f;
    float sun_lat_deg = 18.0f;
    float sun_lux = 115000.0f;

    bool animate_instances = true;
    float showcase_sun_elev = 38.0f;
    float showcase_sun_azim = -40.0f;
    float showcase_dist_m = 82.0f;

    std::string max_sse_text = "16.0";
    std::string sun_lon_text = "128";
    std::string sun_lat_text = "18.0";
    std::string sun_lux_text = "115k";
    std::string showcase_elev_text = "38";
    std::string showcase_azim_text = "-40";
    std::string showcase_dist_text = "82";

    int pending_quality = -1;
    int pending_camera_preset = -1;
    int pending_net_cmd = -1;

    /// Bind all reactive `diagnostics` variables & event callbacks and load `diagnostics.rml`.
    void bind_to_bridge(RmlUiFilamentBridge& hud, const std::string& active_backend);

    /// Apply any queued `net_cmd` (`0=pause/resume`, `1=1x`, `2=4x`, `3=16x`, `4=freeze`, `5=retry AC-030`)
    /// onto `net_coord` and `globe`. Returns `true` if a command was dispatched.
    bool consume_pending_net_cmd(ViewportNetworkCoordinator& net_coord, PlanetaryGlobeScene& globe);

    /// Synchronize 3D globe + optional QUIC / four-clock / `M5` streaming telemetry into the `RmlUi DataModel`.
    void sync_globe_telemetry(
        const PlanetaryGlobeScene& globe,
        const PlanetaryCameraState& cam,
        const ViewportNetworkCoordinator* net_coord,
        const ViewportUiSummary* ui_sum,
        float smooth_fps,
        float smooth_ms,
        double last_switch_cpu_ms,
        std::optional<EntityKey> tracked_unit = std::nullopt);

    /// Synchronize `2.1a.1` Instanced CSM / Calibration showcase telemetry into the `RmlUi DataModel`.
    void sync_showcase_telemetry(
        const PbrShowcaseScene& scene,
        float smooth_fps,
        float smooth_ms,
        double last_switch_cpu_ms);
};

} // namespace our::viewport
