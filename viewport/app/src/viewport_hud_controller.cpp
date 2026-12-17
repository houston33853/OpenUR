#include "viewport_hud_controller.hpp"

#include "cesium_tiles_bridge.hpp"
#include "quality_preset.hpp"

#include <RmlUi/Core/Variant.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numbers>
#include <sstream>

namespace our::viewport {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kRadToDeg = 180.0 / kPi;

std::string fmt_fixed(double v, int precision) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(precision) << v;
    return ss.str();
}

std::string fmt_distance_compact(double meters) {
    if (std::abs(meters) >= 1000.0) {
        return fmt_fixed(meters / 1000.0, 1) + " km";
    }
    return fmt_fixed(meters, 0) + " m";
}

} // namespace

bool acquire_next_live_unit_focus(
    const std::vector<PresentedUnitView>& units,
    std::size_t& io_cursor,
    std::optional<EntityKey>& out_tracked_key,
    PlanetaryCameraState& io_cam) noexcept {
    if (units.empty()) {
        out_tracked_key.reset();
        return false;
    }
    const std::size_t idx = io_cursor % units.size();
    io_cursor = (idx + 1U) % units.size();
    const PresentedUnitView& u = units[idx];

    const Wgs84Geodetic geo = wgs84_ecef_to_geodetic(
        EcefVec3{u.pos_ecef[0], u.pos_ecef[1], u.pos_ecef[2]});
    const double max_half = std::max(
        {static_cast<double>(u.proxy_box_half_extents_m[0]),
         static_cast<double>(u.proxy_box_half_extents_m[1]),
         static_cast<double>(u.proxy_box_half_extents_m[2])});

    out_tracked_key = u.key;
    io_cam.target_longitude_rad = geo.longitude_rad;
    io_cam.target_latitude_rad = geo.latitude_rad;
    io_cam.target_altitude_m = geo.height_m;
    io_cam.range_m = std::clamp(max_half * 6.5, 28.0, 450.0);
    io_cam.tilt_rad = 0.88;
    return true;
}

bool update_tracked_unit_camera_anchor(
    const std::vector<PresentedUnitView>& units,
    std::optional<EntityKey>& io_tracked_key,
    PlanetaryCameraState& io_cam) noexcept {
    if (!io_tracked_key.has_value()) {
        return false;
    }
    for (const PresentedUnitView& u : units) {
        if (u.key == *io_tracked_key) {
            const Wgs84Geodetic geo = wgs84_ecef_to_geodetic(
                EcefVec3{u.pos_ecef[0], u.pos_ecef[1], u.pos_ecef[2]});
            io_cam.target_longitude_rad = geo.longitude_rad;
            io_cam.target_latitude_rad = geo.latitude_rad;
            io_cam.target_altitude_m = geo.height_m;
            return true;
        }
    }
    io_tracked_key.reset();
    return false;
}

void ViewportHudController::bind_to_bridge(
    RmlUiFilamentBridge& hud,
    const std::string& active_backend) {
    backend_name = active_backend;
    auto ctor = hud.create_data_model("diagnostics");

    ctor.Bind("hud_title", &hud_title);
    ctor.Bind("footer_hint", &footer_hint);
    ctor.Bind("is_globe_mode", &is_globe_mode);
    ctor.Bind("is_instanced_mode", &is_instanced_mode);
    ctor.Bind("is_network_mode", &is_network_mode);
    ctor.Bind("is_net_connected", &is_net_connected);
    ctor.Bind("has_disconnect_alert", &has_disconnect_alert);
    ctor.Bind("has_ac030_alert", &has_ac030_alert);
    ctor.Bind("has_load_error", &has_load_error);
    ctor.Bind("server_paused", &server_paused);
    ctor.Bind("presentation_frozen", &presentation_frozen);
    ctor.Bind("speed_tag", &speed_tag);
    ctor.Bind("quality_index", &quality_index);

    ctor.Bind("backend_name", &backend_name);
    ctor.Bind("frame_summary", &frame_summary);
    ctor.Bind("net_status_badge", &net_status_badge);
    ctor.Bind("net_session_meta", &net_session_meta);
    ctor.Bind("disconnect_alert_text", &disconnect_alert_text);
    ctor.Bind("clock_summary", &clock_summary);
    ctor.Bind("entity_summary", &entity_summary);
    ctor.Bind("m5_lod_summary", &m5_lod_summary);
    ctor.Bind("m5_cache_summary", &m5_cache_summary);
    ctor.Bind("ac030_alert_text", &ac030_alert_text);
    ctor.Bind("pause_btn_text", &pause_btn_text);
    ctor.Bind("freeze_btn_text", &freeze_btn_text);

    ctor.Bind("wgs84_summary", &wgs84_summary);
    ctor.Bind("tiles_summary", &tiles_summary);
    ctor.Bind("stream_summary", &stream_summary);
    ctor.Bind("instances_summary", &instances_summary);
    ctor.Bind("pipeline_summary", &pipeline_summary);
    ctor.Bind("load_error_text", &load_error_text);

    ctor.Bind("max_sse", &max_sse);
    ctor.Bind("sun_lon_deg", &sun_lon_deg);
    ctor.Bind("sun_lat_deg", &sun_lat_deg);
    ctor.Bind("sun_lux", &sun_lux);

    ctor.Bind("animate_instances", &animate_instances);
    ctor.Bind("showcase_sun_elev", &showcase_sun_elev);
    ctor.Bind("showcase_sun_azim", &showcase_sun_azim);
    ctor.Bind("showcase_dist_m", &showcase_dist_m);

    ctor.Bind("max_sse_text", &max_sse_text);
    ctor.Bind("sun_lon_text", &sun_lon_text);
    ctor.Bind("sun_lat_text", &sun_lat_text);
    ctor.Bind("sun_lux_text", &sun_lux_text);
    ctor.Bind("showcase_elev_text", &showcase_elev_text);
    ctor.Bind("showcase_azim_text", &showcase_azim_text);
    ctor.Bind("showcase_dist_text", &showcase_dist_text);

    ctor.BindEventCallback(
        "set_quality",
        [this](Rml::DataModelHandle /*h*/, Rml::Event& /*ev*/, const Rml::VariantList& args) {
            if (!args.empty()) {
                pending_quality = args[0].Get<int>(2);
            }
        });

    ctor.BindEventCallback(
        "fly_preset",
        [this](Rml::DataModelHandle /*h*/, Rml::Event& /*ev*/, const Rml::VariantList& args) {
            if (!args.empty()) {
                pending_camera_preset = args[0].Get<int>(0);
            }
        });

    ctor.BindEventCallback(
        "net_cmd",
        [this](Rml::DataModelHandle /*h*/, Rml::Event& /*ev*/, const Rml::VariantList& args) {
            if (!args.empty()) {
                pending_net_cmd = args[0].Get<int>(-1);
            }
        });

    handle = ctor.GetModelHandle();
    (void)hud.load_and_show_document("diagnostics.rml");
}

bool ViewportHudController::consume_pending_net_cmd(
    ViewportNetworkCoordinator& net_coord,
    PlanetaryGlobeScene& globe) {
    if (pending_net_cmd < 0) {
        return false;
    }
    const int cmd = pending_net_cmd;
    pending_net_cmd = -1;
    if (!net_coord.is_active()) {
        return false;
    }
    switch (cmd) {
        case 0:
            net_coord.toggle_server_pause();
            return true;
        case 1:
            net_coord.set_server_time_scale(false, 1.0f);
            return true;
        case 2:
            net_coord.set_server_time_scale(false, 4.0f);
            return true;
        case 3:
            net_coord.set_server_time_scale(false, 16.0f);
            return true;
        case 4:
            net_coord.toggle_presentation_freeze();
            return true;
        case 5:
            net_coord.retry_degraded_assets(globe);
            return true;
        default:
            return false;
    }
}

void ViewportHudController::sync_globe_telemetry(
    const PlanetaryGlobeScene& globe,
    const PlanetaryCameraState& cam,
    const ViewportNetworkCoordinator* net_coord,
    const ViewportUiSummary* ui_sum,
    float smooth_fps,
    float smooth_ms,
    double last_switch_cpu_ms,
    std::optional<EntityKey> tracked_unit) {
    const auto& stats = globe.last_tileset_stats();
    const auto& qspec = get_quality_preset_spec(globe.quality_preset());

    is_globe_mode = true;
    is_instanced_mode = false;
    quality_index = static_cast<int>(globe.quality_preset());
    frame_summary = fmt_fixed(smooth_ms, 2) + " ms | " + fmt_fixed(smooth_fps, 1) + " FPS";

    std::string lock_prefix;
    if (tracked_unit.has_value()) {
        lock_prefix = (tracked_unit->is_track ? "[跟隨航跡 #" : "[跟隨單位 #") +
                      std::to_string(tracked_unit->id) + "] ";
    }
    wgs84_summary =
        lock_prefix +
        fmt_fixed(cam.target_longitude_rad * kRadToDeg, 3) + " E, " +
        fmt_fixed(cam.target_latitude_rad * kRadToDeg, 3) + " N | 距 " +
        fmt_distance_compact(cam.range_m) + " (高 " +
        fmt_distance_compact(globe.camera_ellipsoidal_height_m()) + ")";
    tiles_summary =
        std::to_string(stats.tiles_rendered) + " 繪製 / " +
        std::to_string(stats.tiles_visited) + " 遍歷 / 深度 " +
        std::to_string(stats.max_depth_visited);
    stream_summary =
        fmt_fixed(stats.load_progress_pct, 0) + "% | 快取 " +
        std::to_string(stats.tiles_loaded_in_cache) + " (" +
        fmt_fixed(static_cast<double>(stats.total_data_bytes) / (1024.0 * 1024.0), 2) + " MB) | GPU " +
        std::to_string(globe.active_gpu_tile_count());
    pipeline_summary =
        "MSAA " + std::to_string(qspec.msaa_samples) + "x | SSE " +
        fmt_fixed(globe.maximum_screen_space_error(), 1) + " | 切換 " +
        fmt_fixed(last_switch_cpu_ms, 3) + " ms";

    if (net_coord != nullptr && net_coord->is_active() && ui_sum != nullptr) {
        is_network_mode = true;
        hud_title = "OUR 3D 態勢視口 [F12]";
        footer_hint = "漫遊/俯仰/滾輪 | Space 暫停 | [/] 倍速 | P 凍結 | F 單位跟隨 | R 想定全覽";

        is_net_connected = net_coord->is_connected();
        has_disconnect_alert = net_coord->has_disconnect_alert();
        disconnect_alert_text = net_coord->disconnect_reason();
        net_status_badge = std::string(connection_phase_label(net_coord->phase()));
        net_session_meta =
            net_coord->endpoint_summary() + " · 陣營 F" +
            std::to_string(net_coord->assigned_faction_id()) + " · " +
            std::string(sync_tier_label(net_coord->current_sync_tier()));

        server_paused = ui_sum->server_paused;
        presentation_frozen = ui_sum->presentation_frozen;
        pause_btn_text = server_paused ? "繼續 [Space]" : "暫停 [Space]";
        freeze_btn_text = presentation_frozen ? "解凍 [P]" : "凍結 [P]";

        if (!server_paused && std::abs(ui_sum->actual_speed - 1.0f) < 0.05f) {
            speed_tag = 1;
        } else if (!server_paused && std::abs(ui_sum->actual_speed - 4.0f) < 0.1f) {
            speed_tag = 4;
        } else if (!server_paused && std::abs(ui_sum->actual_speed - 16.0f) < 0.2f) {
            speed_tag = 16;
        } else {
            speed_tag = 0;
        }

        std::string mode_tag = server_paused ? "PAUSED" : (fmt_fixed(ui_sum->actual_speed, 1) + "x");
        if (presentation_frozen) {
            mode_tag += " · FROZEN";
        }
        if (ui_sum->in_replay_mode) {
            mode_tag += " · REPLAY T" + std::to_string(ui_sum->replay_tick);
        }
        clock_summary =
            "Sim T" + std::to_string(ui_sum->simulation_tick) + " | Pres " +
            fmt_fixed(ui_sum->presentation_tick, 1) + " | " + mode_tag;
        entity_summary =
            "己方 " + std::to_string(ui_sum->active_unit_count) + " · 接觸 " +
            std::to_string(ui_sum->active_track_count) + " · 聚合 " +
            std::to_string(ui_sum->active_cluster_count) + " · 事件 " +
            std::to_string(ui_sum->fact_event_count);

        const auto& m5 = ui_sum->asset_streaming;
        m5_lod_summary =
            "A0:" + std::to_string(m5.a0_symbol_only_count) +
            " · A1:" + std::to_string(m5.a1_proxy_count) +
            " · 流送:" + std::to_string(m5.streaming_count) +
            " · PBR:" + std::to_string(m5.a2_a5_pbr_mesh_count) +
            " (共享GPU:" + std::to_string(m5.shared_gpu_mesh_count) + ")";

        const auto qtel = net_coord->quic_telemetry();
        const double used_mb = static_cast<double>(m5.cache_used_bytes) / (1024.0 * 1024.0);
        const double quota_mb = static_cast<double>(m5.cache_quota_bytes) / (1024.0 * 1024.0);
        m5_cache_summary =
            fmt_fixed(used_mb, 2) + "/" + fmt_fixed(quota_mb, 0) + " MB | QUIC Dgram " +
            std::to_string(qtel.datagrams_received) + " · Stream " +
            std::to_string(qtel.stream_messages_received);

        has_ac030_alert = m5.ac030_degraded_alert_active;
        if (has_ac030_alert) {
            std::string detail =
                std::to_string(m5.degraded_alert_unit_count) + " 單位降級 A1 (" +
                std::to_string(m5.degraded_unique_asset_count) + " 資產異常";
            if (!m5.ac030_alerts.empty() && !m5.ac030_alerts.front().glb_asset_hash_hex.empty()) {
                detail += " " + m5.ac030_alerts.front().glb_asset_hash_hex.substr(0, 8) + "..";
            }
            detail += ")";
            ac030_alert_text = std::move(detail);
        } else {
            ac030_alert_text.clear();
        }
    } else {
        is_network_mode = false;
        is_net_connected = false;
        has_disconnect_alert = false;
        has_ac030_alert = false;
        hud_title = "OUR 引擎診斷 [F12]";
        footer_hint = "左鍵漫遊 | 右鍵/Shift+左鍵俯仰 | 滾輪縮放 | R 復位 | F12 面板";
    }

    has_load_error = (stats.load_error_count > 0);
    if (has_load_error) {
        load_error_text =
            "3D Tiles 載入異常 (" + std::to_string(stats.load_error_count) + "): " + stats.last_load_error;
    }

    max_sse_text = fmt_fixed(max_sse, 1);
    sun_lon_text = fmt_fixed(sun_lon_deg, 0);
    sun_lat_text = fmt_fixed(sun_lat_deg, 1);
    sun_lux_text = fmt_fixed(sun_lux / 1000.0f, 0) + "k";

    handle.DirtyAllVariables();
}

void ViewportHudController::sync_showcase_telemetry(
    const PbrShowcaseScene& scene,
    float smooth_fps,
    float smooth_ms,
    double last_switch_cpu_ms) {
    const auto& qspec = get_quality_preset_spec(scene.quality_preset());

    is_globe_mode = false;
    is_network_mode = false;
    is_instanced_mode = (scene.mode() == SceneMode::InstancedField);
    has_load_error = false;
    has_disconnect_alert = false;
    has_ac030_alert = false;
    hud_title = "OUR 引擎診斷 [F12]";
    footer_hint = "左鍵環繞 | 滾輪縮放 | 1-4 畫質熱切換 | F12 面板";

    quality_index = static_cast<int>(scene.quality_preset());
    frame_summary = fmt_fixed(smooth_ms, 2) + " ms | " + fmt_fixed(smooth_fps, 1) + " FPS";
    instances_summary =
        std::to_string(scene.total_instance_count()) + " 實例 (" +
        std::to_string(scene.instanced_batch_count()) + " GPU 批次, cap=" +
        std::to_string(scene.max_hw_auto_instances()) + ")";
    pipeline_summary =
        "CSM " + std::to_string(qspec.csm_cascades) + "x" +
        std::to_string(qspec.shadow_map_size) + " | MSAA " +
        std::to_string(qspec.msaa_samples) + "x | 切換 " +
        fmt_fixed(last_switch_cpu_ms, 3) + " ms";

    showcase_elev_text = fmt_fixed(showcase_sun_elev, 0);
    showcase_azim_text = fmt_fixed(showcase_sun_azim, 0);
    showcase_dist_text = fmt_fixed(showcase_dist_m, 0);

    handle.DirtyAllVariables();
}

} // namespace our::viewport
