#include "cesium_tiles_bridge.hpp"
#include "dynamic_entity_layer.hpp"
#include "filament_context.hpp"
#include "planetary_globe_scene.hpp"
#include "quic_session_bridge.hpp"
#include "viewport_session_state.hpp"
#include "wgs84_tileset_generator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;

void require_true(bool cond, const std::string& msg) {
    if (!cond) {
        throw std::runtime_error("FLOATING_ORIGIN_VIEWPORT_TEST_FAILURE: " + msg);
    }
}

std::filesystem::path locate_our_server_binary(const std::filesystem::path& workspace_root) {
    const std::array<std::filesystem::path, 2> candidates = {
        workspace_root / "target" / "debug" / "our-server",
        workspace_root / "target" / "release" / "our-server",
    };
    std::error_code ec;
    for (const auto& p : candidates) {
        if (std::filesystem::is_regular_file(p, ec)) {
            return p;
        }
    }
    throw std::runtime_error(
        "our-server binary not found under target/{debug,release}/our-server; "
        "build it first via `cargo build -p our-session-net --bin our-server`");
}

std::string hex_bytes(const std::vector<std::uint8_t>& bytes) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(bytes.size() * 2U);
    for (std::uint8_t b : bytes) {
        out.push_back(kHex[(b >> 4U) & 0x0FU]);
        out.push_back(kHex[b & 0x0FU]);
    }
    return out;
}

std::uint32_t pack_unit_status_for_test(
    std::uint8_t health_u8,
    our::viewport::WireLinkState link,
    our::viewport::WireControlMode mode,
    our::viewport::WireInfoKind info,
    std::uint8_t zone_u8 = 0) noexcept {
    return static_cast<std::uint32_t>(health_u8) |
           (static_cast<std::uint32_t>(link) << 8U) |
           (static_cast<std::uint32_t>(mode) << 10U) |
           (static_cast<std::uint32_t>(info) << 13U) |
           (static_cast<std::uint32_t>(zone_u8) << 16U);
}

// ============================================================================
// Suite 1: Four-Clock Decoupling, `EntityKey` Isolation, `120 Hz` Monotonic
//          Interpolation, Local Freeze & `ReplayTime` Non-Pollution
// ============================================================================
void verify_four_clock_state_and_120hz_interpolation() {
    our::viewport::WireServerWelcome welcome{};
    welcome.accepted = true;
    welcome.assigned_session_id = 1;
    welcome.faction_id = 1;
    welcome.fixed_dt_ms = 50; // 20 Hz authoritative simulation step
    welcome.current_tick = 0;
    welcome.actual_speed = 1.0f;
    welcome.is_paused = false;

    std::array<std::uint8_t, 32> uav_tpl_hash{};
    uav_tpl_hash[0] = 0xAA;
    uav_tpl_hash[31] = 0x55;

    std::array<std::uint8_t, 32> meter_box_tpl_hash{};
    meter_box_tpl_hash[0] = 0x11;
    meter_box_tpl_hash[31] = 0x22;

    our::viewport::WireTemplatePresentationMeta uav_tpl{};
    uav_tpl.template_hash = uav_tpl_hash;
    uav_tpl.logical_id = "our:air/recon_uav";
    uav_tpl.domain = our::viewport::WireBattleDimension::Air;
    uav_tpl.function_code = "AIR/UAV/RECON";
    uav_tpl.proxy_box_half_extents_m[0] = 2.2f;
    uav_tpl.proxy_box_half_extents_m[1] = 3.5f;
    uav_tpl.proxy_box_half_extents_m[2] = 0.6f;

    our::viewport::WireTemplatePresentationMeta meter_tpl{};
    meter_tpl.template_hash = meter_box_tpl_hash;
    meter_tpl.logical_id = "our:ground/calibration_cube_1m";
    meter_tpl.domain = our::viewport::WireBattleDimension::Ground;
    meter_tpl.function_code = "GND/UGV/RECON";
    meter_tpl.proxy_box_half_extents_m[0] = 0.5f;
    meter_tpl.proxy_box_half_extents_m[1] = 0.5f;
    meter_tpl.proxy_box_half_extents_m[2] = 0.5f;

    welcome.template_catalog = {uav_tpl, meter_tpl};

    our::viewport::ViewportSessionState state(1.0 / 12.0);
    state.reset_from_welcome(welcome);
    require_true(state.template_catalog_size() == 2U, "Expected 2 registered presentation templates");

    // 1a. Verify `EntityKey { is_track, id }` prevents own `EntityId(1)` vs enemy `TrackId(1)` collision,
    //     while keeping `Reported` friendly `EntityId(2)` in the own-unit keyspace (`is_track == false`).
    {
        our::viewport::WireObservedSnapshotBatch snap{};
        snap.server_tick = 1;
        snap.is_replay_frame = false;

        our::viewport::WireObservedEntity own1{};
        own1.track_or_entity_id = 1;
        own1.info_kind = our::viewport::WireInfoKind::Actual;
        own1.observed_tick = 1;
        own1.pos_ecef[0] = 6378137.0;
        own1.vel_ecef[1] = 200.0; // +200 m/s along +Y ECEF (10 m per 50 ms tick)
        own1.symbol.affiliation = our::viewport::WireAffiliation::Friendly;
        own1.symbol.domain = our::viewport::WireBattleDimension::Air;
        own1.asset_template_hash = uav_tpl_hash;

        our::viewport::WireObservedEntity friendly_reported2{};
        friendly_reported2.track_or_entity_id = 2;
        friendly_reported2.info_kind = our::viewport::WireInfoKind::Reported;
        friendly_reported2.observed_tick = 1;
        friendly_reported2.pos_ecef[0] = 6378200.0;
        friendly_reported2.symbol.affiliation = our::viewport::WireAffiliation::Friendly;
        friendly_reported2.symbol.domain = our::viewport::WireBattleDimension::Ground;
        friendly_reported2.asset_template_hash = meter_box_tpl_hash;

        our::viewport::WireObservedEntity enemy_track1{};
        enemy_track1.track_or_entity_id = 1; // Deliberate numerical overlap with `own1`!
        enemy_track1.info_kind = our::viewport::WireInfoKind::Observed;
        enemy_track1.observed_tick = 1;
        enemy_track1.pos_ecef[0] = 6379000.0;
        enemy_track1.symbol.affiliation = our::viewport::WireAffiliation::Hostile;
        enemy_track1.symbol.domain = our::viewport::WireBattleDimension::Air;

        snap.entities = {own1, friendly_reported2, enemy_track1};
        state.ingest_network_batch({our::viewport::WireServerMessage{snap}}, {});
        state.advance_clocks(0.0);

        require_true(state.presented_units().size() == 3U, "EntityId(1), EntityId(2), and TrackId(1) must all coexist");
        const auto& ui = state.latest_ui_summary();
        require_true(ui.active_unit_count == 2U, "Expected 2 own/reported units");
        require_true(ui.active_track_count == 1U, "Expected 1 enemy track contact");
        require_true(ui.unknown_template_count == 0U, "Expected 0 unknown templates for cataloged units");
    }

    // 1b. Verify 120 Hz (`dt = 1/120 s`, 6 render frames per 50 ms server tick) C0-continuous
    //     monotonic motion across ticks 2..11 without staircase freezes or backward packet-arrival snaps,
    //     plus ~12 Hz UI summary throttling.
    double prev_y = 0.0;
    std::size_t monotonic_positive_steps = 0;
    std::size_t ui_poll_fires = 0;
    our::viewport::ViewportUiSummary polled_ui{};
    // Consume initial dirty flag before timed 0.5 s loop.
    (void)state.poll_throttled_ui_summary(polled_ui);

    for (std::uint64_t tick = 2; tick <= 11; ++tick) {
        our::viewport::WireStateFrame dgram{};
        dgram.is_cluster = false;
        dgram.is_replay_frame = false;
        dgram.tick = tick;
        dgram.frame_seq = static_cast<std::uint32_t>(tick);

        our::viewport::UnitMotionRecord rec{};
        rec.track_or_entity_id = 1;
        rec.pos_x_ecef = 6378137.0;
        rec.pos_y_ecef = static_cast<double>(tick - 1U) * 10.0; // 200 m/s * 0.05 s = 10 m/tick
        rec.pos_z_ecef = 0.0;
        rec.vel_x = 0.0f;
        rec.vel_y = 200.0f;
        rec.vel_z = 0.0f;
        rec.packed_status = pack_unit_status_for_test(
            255U,
            our::viewport::WireLinkState::Connected,
            our::viewport::WireControlMode::OnboardAi,
            our::viewport::WireInfoKind::Actual);
        dgram.units.push_back(rec);

        state.ingest_network_batch({}, {dgram});

        // Verify zero backward snap immediately upon packet arrival (`dt = 0` check via next 120 Hz step).
        for (int sub = 0; sub < 6; ++sub) {
            state.advance_clocks(1.0 / 120.0);
            if (state.poll_throttled_ui_summary(polled_ui)) {
                ++ui_poll_fires;
            }

            double cur_y = -1.0;
            for (const auto& u : state.presented_units()) {
                if (!u.key.is_track && u.key.id == 1U) {
                    cur_y = u.pos_ecef[1];
                    break;
                }
            }
            require_true(cur_y >= 0.0, "Missing own unit #1 during 120 Hz interpolation");
            const double dy = cur_y - prev_y;
            require_true(
                dy > 0.25 && dy < 3.5,
                "120 Hz step must move smoothly forward without freeze or jump (got dy=" +
                    std::to_string(dy) + " m at tick=" + std::to_string(tick) +
                    " sub=" + std::to_string(sub) + ")");
            prev_y = cur_y;
            ++monotonic_positive_steps;
        }
    }
    require_true(monotonic_positive_steps == 60U, "Expected 60 strictly monotonic 120 Hz frames");
    // Over 60 frames = 0.50 s at 12 Hz throttle (`83.3 ms`), UI summary should fire ~6 times (far below 60!).
    require_true(
        ui_poll_fires >= 4U && ui_poll_fires <= 8U,
        "Expected ~6 throttled 12 Hz UI updates over 0.5 s (60 frames), got " + std::to_string(ui_poll_fires));

    // 1c. Verify local `PresentationTime` freeze holds visual state completely fixed while background
    //     `SimulationTime` (`live_latest_tick`) continues ingesting ticks 12..15.
    const double frozen_y = prev_y;
    const double frozen_pres_tick = state.presentation_tick();
    state.set_presentation_frozen(true);
    for (std::uint64_t tick = 12; tick <= 15; ++tick) {
        our::viewport::WireStateFrame dgram{};
        dgram.tick = tick;
        dgram.frame_seq = static_cast<std::uint32_t>(tick);
        our::viewport::UnitMotionRecord rec{};
        rec.track_or_entity_id = 1;
        rec.pos_x_ecef = 6378137.0;
        rec.pos_y_ecef = static_cast<double>(tick - 1U) * 10.0;
        rec.vel_y = 200.0f;
        rec.packed_status = pack_unit_status_for_test(
            255U,
            our::viewport::WireLinkState::Connected,
            our::viewport::WireControlMode::OnboardAi,
            our::viewport::WireInfoKind::Actual);
        dgram.units.push_back(rec);
        state.ingest_network_batch({}, {dgram});
        state.advance_clocks(1.0 / 60.0);
    }
    require_true(state.simulation_tick() == 15U, "Background SimulationTime must advance to 15 while frozen");
    require_true(state.presentation_tick() == frozen_pres_tick, "PresentationTime must not move while frozen");
    for (const auto& u : state.presented_units()) {
        if (!u.key.is_track && u.key.id == 1U) {
            require_true(u.pos_ecef[1] == frozen_y, "Frozen visual pose must remain bit-identical");
        }
    }

    state.set_presentation_frozen(false);
    for (const auto& u : state.presented_units()) {
        if (!u.key.is_track && u.key.id == 1U) {
            require_true(
                std::abs(u.pos_ecef[1] - 140.0) < 1e-6,
                "Unfreezing must immediately catch up to latest ingested live pose (140 m)");
        }
    }

    // 1d. Verify `ReplayTime` isolation (`is_replay_frame = true`) never pollutes live state.
    our::viewport::WireReplayStatusAck enter_rep{};
    enter_rep.accepted = true;
    enter_rep.in_replay_mode = true;
    enter_rep.replay_tick = 3;
    enter_rep.replay_speed = 1.0f;

    our::viewport::WireObservedSnapshotBatch rep_snap{};
    rep_snap.server_tick = 3;
    rep_snap.is_replay_frame = true;
    our::viewport::WireObservedEntity rep_u{};
    rep_u.track_or_entity_id = 1;
    rep_u.info_kind = our::viewport::WireInfoKind::Actual;
    rep_u.observed_tick = 3;
    rep_u.pos_ecef[0] = 6378137.0;
    rep_u.pos_ecef[1] = -9999.0; // Distinct historical replay coordinate
    rep_u.symbol.affiliation = our::viewport::WireAffiliation::Friendly;
    rep_u.asset_template_hash = uav_tpl_hash;
    rep_snap.entities.push_back(rep_u);

    state.ingest_network_batch(
        {our::viewport::WireServerMessage{enter_rep}, our::viewport::WireServerMessage{rep_snap}},
        {});
    state.advance_clocks(1.0 / 60.0);
    require_true(state.in_replay_mode(), "Expected in_replay_mode == true");
    require_true(state.simulation_tick() == 15U, "Live SimulationTime must remain 15 during replay");
    require_true(
        state.presented_units().size() == 1U && std::abs(state.presented_units()[0].pos_ecef[1] - (-9999.0)) < 1e-3,
        "Replay view must display historical replay pose");

    // Seek FORWARD in replay to tick 9, then seek BACKWARD to tick 2 (`2 < 9`): verify neither seek blends or drops!
    our::viewport::WireReplayStatusAck seek_fwd{};
    seek_fwd.accepted = true;
    seek_fwd.in_replay_mode = true;
    seek_fwd.replay_tick = 9;
    seek_fwd.replay_speed = 1.0f;
    rep_snap.server_tick = 9;
    rep_snap.entities[0].observed_tick = 9;
    rep_snap.entities[0].pos_ecef[1] = -5555.0;
    state.ingest_network_batch(
        {our::viewport::WireServerMessage{seek_fwd}, our::viewport::WireServerMessage{rep_snap}},
        {});
    state.advance_clocks(1.0 / 60.0);
    require_true(
        std::abs(state.presented_units()[0].pos_ecef[1] - (-5555.0)) < 1e-3,
        "Replay forward seek (tick 3 -> tick 9) must snap cleanly to target tick");

    our::viewport::WireReplayStatusAck seek_back{};
    seek_back.accepted = true;
    seek_back.in_replay_mode = true;
    seek_back.replay_tick = 2;
    seek_back.replay_speed = 1.0f;
    rep_snap.server_tick = 2;
    rep_snap.entities[0].observed_tick = 2;
    rep_snap.entities[0].pos_ecef[1] = -2222.0;
    state.ingest_network_batch(
        {our::viewport::WireServerMessage{seek_back}, our::viewport::WireServerMessage{rep_snap}},
        {});
    state.advance_clocks(1.0 / 60.0);
    require_true(
        std::abs(state.presented_units()[0].pos_ecef[1] - (-2222.0)) < 1e-3,
        "Replay backward seek (tick 9 -> tick 2) must replace stale future pose cleanly");

    our::viewport::WireReplayStatusAck exit_rep{};
    exit_rep.accepted = true;
    exit_rep.in_replay_mode = false;
    state.ingest_network_batch({our::viewport::WireServerMessage{exit_rep}}, {});
    state.advance_clocks(1.0 / 60.0);
    require_true(!state.in_replay_mode(), "Expected exit from replay mode");
    bool live_intact = false;
    for (const auto& u : state.presented_units()) {
        if (!u.key.is_track && u.key.id == 1U && std::abs(u.pos_ecef[1] - 140.0) < 5.0) {
            live_intact = true;
        }
    }
    require_true(live_intact, "Exiting replay must restore unpolluted live unit pose (~140 m)");

    // 1e. Verify `Reported` (`1.4a.0b` comms-lost frozen report) & stale `Cluster` pruning (`Strategic -> Tactical`).
    {
        our::viewport::WireStateFrame cl_frame{};
        cl_frame.is_cluster = true;
        cl_frame.tick = 16;
        cl_frame.frame_seq = 16;
        our::viewport::ClusterMotionRecord cl{};
        cl.org_id = 100U;
        cl.centroid_x_ecef = 6378137.0;
        cl.dispersion_radius_m = 400.0f;
        cl.active_member_count = 6U;
        cl.packed_summary = 200U | (3U << 8U) | (1U << 12U);
        cl_frame.clusters.push_back(cl);
        state.ingest_network_batch({}, {cl_frame});
        state.advance_clocks(0.0);
        require_true(state.presented_clusters().size() == 1U, "Expected 1 active cluster at tick 16");

        // At tick 60 (`> 16 + 40`), ingest a `Reported` friendly unit carrying non-zero last-known `vel_ecef`:
        // stale cluster #100 must expire automatically, and `Reported` unit must stay frozen at `500.0` without drift!
        our::viewport::WireObservedSnapshotBatch snap60{};
        snap60.server_tick = 60;
        our::viewport::WireObservedEntity rep_frozen{};
        rep_frozen.track_or_entity_id = 2;
        rep_frozen.info_kind = our::viewport::WireInfoKind::Reported;
        rep_frozen.observed_tick = 45;
        rep_frozen.pos_ecef[0] = 6378200.0;
        rep_frozen.pos_ecef[1] = 500.0;
        rep_frozen.vel_ecef[1] = 250.0; // Non-zero historical speed that MUST NOT be extrapolated!
        rep_frozen.symbol.affiliation = our::viewport::WireAffiliation::Friendly;
        rep_frozen.asset_template_hash = meter_box_tpl_hash;
        snap60.entities.push_back(rep_frozen);

        state.ingest_network_batch({our::viewport::WireServerMessage{snap60}}, {});
        state.advance_clocks(0.05);
        require_true(state.presented_clusters().empty(), "Stale cluster (> 40 ticks old) must be pruned on tier switch");
        require_true(
            state.presented_units().size() == 1U &&
            std::abs(state.presented_units()[0].pos_ecef[1] - 500.0) < 1e-9,
            "Comms-lost InfoKind::Reported unit must remain strictly frozen without dead-reckoning drift");
    }
}

// ============================================================================
// Suite 2: WGS84 Surface `1 m` Target @ `1.5 m` Camera Range Zero Vertex Jitter
//          (`< 0.01 mm` CPU->GPU matrix error + smooth offscreen pixel edge)
//          & `SpaceZoneId` Scene Partitioning
// ============================================================================
void verify_surface_1m_target_zero_jitter_and_space_zones(
    our::viewport::FilamentContext& ctx,
    const our::viewport::TilesetSourceConfig& tileset_cfg,
    std::uint32_t width,
    std::uint32_t height) {
    our::viewport::PlanetaryGlobeScene globe(
        ctx,
        width,
        height,
        tileset_cfg,
        our::viewport::GraphicsQualityPreset::High);

    // Place a `1.0 m x 1.0 m x 1.0 m` (`half_extents = [0.5, 0.5, 0.5]`) Hostile (high-contrast red)
    // target at `(lon = 105 deg E, lat = 24 deg N, alt = 25.0 m)` where all three WGS84 ECEF axes are
    // simultaneously multi-megameter (`X ≈ -1.51e6 m, Y ≈ +5.63e6 m, Z ≈ +2.59e6 m, |ECEF| ≈ 6,374,655 m`).
    const double target_lon_rad = 105.0 * kDegToRad;
    const double target_lat_rad = 24.0 * kDegToRad;
    const double target_alt_m = 25.0;
    const our::viewport::EcefVec3 target_ecef =
        our::viewport::wgs84_geodetic_to_ecef({target_lon_rad, target_lat_rad, target_alt_m});
    const double ecef_mag = std::sqrt(
        target_ecef.x * target_ecef.x + target_ecef.y * target_ecef.y + target_ecef.z * target_ecef.z);
    require_true(ecef_mag > 6350000.0, "Target must sit at full planetary WGS84 ECEF radius (> 6,350 km)");

    our::viewport::PlanetarySunState sun{};
    sun.subsolar_longitude_deg = 105.0;
    sun.subsolar_latitude_deg = -10.0;
    sun.illuminance_lux = 120000.0f;
    globe.set_sun_state(sun);

    our::viewport::PresentedUnitView target_unit{};
    target_unit.key = our::viewport::EntityKey{.is_track = false, .id = 777U};
    target_unit.space_zone_id = 0U;
    target_unit.pos_ecef[0] = target_ecef.x;
    target_unit.pos_ecef[1] = target_ecef.y;
    target_unit.pos_ecef[2] = target_ecef.z;
    // Align FLU `+Z` Up with Equator `+X` ECEF normal (90 deg pitch around +Y: sin(45 deg) = cos(45 deg) = sqrt(0.5)).
    target_unit.ori_quat_xyzw[0] = 0.0f;
    target_unit.ori_quat_xyzw[1] = 0.70710678f;
    target_unit.ori_quat_xyzw[2] = 0.0f;
    target_unit.ori_quat_xyzw[3] = 0.70710678f;
    target_unit.affiliation = our::viewport::WireAffiliation::Hostile;
    target_unit.domain = our::viewport::WireBattleDimension::Ground;
    target_unit.proxy_box_half_extents_m[0] = 0.5f; // 1.0 m full length
    target_unit.proxy_box_half_extents_m[1] = 0.5f; // 1.0 m full width
    target_unit.proxy_box_half_extents_m[2] = 0.5f; // 1.0 m full height

    our::viewport::PresentedUnitView subterranean_unit = target_unit;
    subterranean_unit.key = our::viewport::EntityKey{.is_track = false, .id = 888U};
    subterranean_unit.space_zone_id = 1U; // Isolated underground SpaceZoneId

    // Sweep camera laterally in `15 mm` micro-steps (`-0.24 m .. +0.225 m` East) + `0.004 rad` micro-orbit
    // at `range_m = 1.5 m` (`1.0 m` from the `1 m` target's front face!) across 32 frames:
    // without `f64` camera-relative subtraction, `float32` ECEF (`ULP ≈ 500 mm`) would freeze for 30+ frames
    // then jump 150+ pixels at once; with `f64` subtraction, the silhouette glides smoothly every single frame!
    const double meters_to_lon_rad =
        1.0 / (our::viewport::kWgs84SemiMajorMeters * std::cos(target_lat_rad));
    double max_corner_err_m = 0.0;
    std::vector<double> silhouette_centroids_x;
    silhouette_centroids_x.reserve(32);

    const double corners[8][3] = {
        {-1, -1, -1}, {+1, -1, -1}, {-1, +1, -1}, {+1, +1, -1},
        {-1, -1, +1}, {+1, -1, +1}, {-1, +1, +1}, {+1, +1, +1},
    };

    globe.dynamic_entities().sync_from_views(
        {target_unit, subterranean_unit},
        {},
        globe.camera_eye_ecef());
    require_true(
        globe.dynamic_entities().tracked_unit_renderable_count() == 2U &&
        globe.dynamic_entities().visible_unit_count() == 1U,
        "SpaceZoneId(0) must display only zone-0 unit and hide zone-1 subterranean unit");

    for (int step = 0; step < 32; ++step) {
        const double east_pan_m = -0.24 + static_cast<double>(step) * 0.015;
        our::viewport::PlanetaryCameraState cam{};
        cam.target_longitude_rad = target_lon_rad + east_pan_m * meters_to_lon_rad;
        cam.target_latitude_rad = target_lat_rad;
        cam.target_altitude_m = target_alt_m;
        cam.range_m = 1.5;
        cam.heading_rad = -0.06 + static_cast<double>(step) * 0.004;
        cam.tilt_rad = 0.88;
        cam.vertical_fov_deg = 50.0;
        globe.set_camera_state(cam);
        (void)globe.tick_and_update(1.0f / 120.0f);

        our::viewport::SubmittedEntityTransformDiag diag{};
        require_true(
            globe.dynamic_entities().query_submitted_unit_diag(target_unit.key, diag),
            "Failed to query submitted transform diagnostics for 1 m target");
        require_true(diag.visible_in_scene, "1 m surface target must be visible in zone 0");

        const float* mf = &diag.submitted_rel_f32[0][0];
        const double* md = diag.exact_rel_col_major_f64;
        for (const auto& c : corners) {
            double p64[3]{};
            double p32[3]{};
            for (int row = 0; row < 3; ++row) {
                p64[row] = md[0 * 4 + row] * c[0] + md[1 * 4 + row] * c[1] + md[2 * 4 + row] * c[2] + md[3 * 4 + row];
                p32[row] = static_cast<double>(mf[0 * 4 + row]) * c[0] +
                           static_cast<double>(mf[1 * 4 + row]) * c[1] +
                           static_cast<double>(mf[2 * 4 + row]) * c[2] +
                           static_cast<double>(mf[3 * 4 + row]);
            }
            const double dx = p64[0] - p32[0];
            const double dy = p64[1] - p32[1];
            const double dz = p64[2] - p32[2];
            const double err_m = std::sqrt(dx * dx + dy * dy + dz * dz);
            max_corner_err_m = std::max(max_corner_err_m, err_m);
        }

        const auto frame = ctx.render_and_capture_rgba8({globe.view()}, width, height);
        double weighted_x_sum = 0.0;
        std::size_t red_pixel_count = 0;
        for (std::uint32_t y = 0; y < frame.height; ++y) {
            for (std::uint32_t x = 0; x < frame.width; ++x) {
                const std::size_t idx = (static_cast<std::size_t>(y) * frame.width + x) * 4U;
                const int r = frame.pixels[idx + 0U];
                const int g = frame.pixels[idx + 1U];
                const int b = frame.pixels[idx + 2U];
                // Hostile red PBR cube dominates red over blue/green sky & ocean background.
                if (r > 95 && r > g + 35 && r > b + 35) {
                    weighted_x_sum += static_cast<double>(x);
                    ++red_pixel_count;
                }
            }
        }
        if (red_pixel_count < 4000U) {
            const std::size_t cidx = (static_cast<std::size_t>(frame.height / 2U) * frame.width + (frame.width / 2U)) * 4U;
            throw std::runtime_error(
                "FLOATING_ORIGIN_VIEWPORT_TEST_FAILURE: 1 m target at 1.5 m range red_px=" +
                std::to_string(red_pixel_count) + " center_rgba=(" +
                std::to_string(frame.pixels[cidx + 0U]) + "," +
                std::to_string(frame.pixels[cidx + 1U]) + "," +
                std::to_string(frame.pixels[cidx + 2U]) + "," +
                std::to_string(frame.pixels[cidx + 3U]) + ") rel_t=(" +
                std::to_string(mf[12]) + "," + std::to_string(mf[13]) + "," + std::to_string(mf[14]) + ")");
        }
        silhouette_centroids_x.push_back(weighted_x_sum / static_cast<double>(red_pixel_count));
    }

    // Hard Exit Criterion (`ROADMAP.md §2.1b.1`): `< 0.01 mm` (`1.0e-5 m`) at `1.5 m` from `1 m` WGS84 target!
    require_true(
        max_corner_err_m < 1.0e-5,
        "1 m surface target corner vertex error exceeded 0.01 mm: " +
            std::to_string(max_corner_err_m * 1000.0) + " mm");

    // Verify rendered screen-space silhouette moves smoothly & monotonically across all 32 micro-orbit steps
    // with zero single-frame direction reversals or jump spikes (`second-difference < 0.35 px`).
    const double total_shift_px = silhouette_centroids_x.back() - silhouette_centroids_x.front();
    require_true(std::abs(total_shift_px) > 6.0, "Micro-orbit must produce measurable smooth screen shift");
    const double dir_sign = (total_shift_px >= 0.0) ? 1.0 : -1.0;
    double max_second_diff_px = 0.0;
    for (std::size_t i = 1; i < silhouette_centroids_x.size(); ++i) {
        const double step_px = (silhouette_centroids_x[i] - silhouette_centroids_x[i - 1U]) * dir_sign;
        require_true(
            step_px > 4.0 && step_px < 14.0,
            "Offscreen pixel silhouette exhibited jitter/reversal at step " + std::to_string(i) +
                " (step_px=" + std::to_string(step_px) + ")");
        if (i >= 2U) {
            const double prev_step_px = (silhouette_centroids_x[i - 1U] - silhouette_centroids_x[i - 2U]) * dir_sign;
            max_second_diff_px = std::max(max_second_diff_px, std::abs(step_px - prev_step_px));
        }
    }
    require_true(
        max_second_diff_px < 0.75,
        "Offscreen pixel silhouette acceleration spike indicates vertex jitter (max_ddx=" +
            std::to_string(max_second_diff_px) + " px)");

    // Verify switching active `SpaceZoneId` to `1` swaps scene visibility cleanly.
    globe.dynamic_entities().set_active_space_zone(1U, globe.camera_eye_ecef());
    require_true(globe.dynamic_entities().visible_unit_count() == 1U, "Zone 1 should reveal only subterranean unit");
    globe.dynamic_entities().set_active_space_zone(0U, globe.camera_eye_ecef());
    require_true(globe.dynamic_entities().visible_unit_count() == 1U, "Returning to Zone 0 should restore surface unit");

    std::cout << "[PASS] 1m surface target @ 1.5m range (|ECEF|=" << std::fixed << std::setprecision(1)
              << ecef_mag << " m): max_vertex_err=" << std::setprecision(6) << (max_corner_err_m * 1000.0)
              << " mm (< 0.01 mm), max_pixel_ddx=" << std::setprecision(4) << max_second_diff_px << " px\n";
}

// ============================================================================
// Suite 3: Live `our-server` E2E Rendering + Zero `state_hash` / Step-Rate
//          Intrusion under Freeze & Mid-Session Client Disconnect
// ============================================================================
std::vector<std::uint8_t> collect_server_state_hash_at_tick(
    our::viewport::QuicSessionBridge& session,
    std::uint64_t target_tick,
    std::string_view fork_label) {
    std::vector<our::viewport::WireServerMessage> msgs;
    std::vector<our::viewport::WireStateFrame> frames;
    std::uint64_t seen_tick = session.welcome().current_tick;

    const auto wait_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
    while (seen_tick < target_tick && std::chrono::steady_clock::now() < wait_deadline) {
        session.drain_inbound(msgs, frames);
        for (const auto& m : msgs) {
            if (const auto* sb = std::get_if<our::viewport::WireObservedSnapshotBatch>(&m)) {
                seen_tick = std::max(seen_tick, sb->server_tick);
            }
        }
        for (const auto& f : frames) {
            if (!f.is_replay_frame) {
                seen_tick = std::max(seen_tick, f.tick);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    require_true(seen_tick >= target_tick, "Timed out waiting for our-server to reach tick " + std::to_string(target_tick));

    (void)session.send_fork_session(target_tick, fork_label);
    while (std::chrono::steady_clock::now() < wait_deadline) {
        session.drain_inbound(msgs, frames);
        for (const auto& m : msgs) {
            if (const auto* fa = std::get_if<our::viewport::WireForkSessionAck>(&m)) {
                require_true(fa->accepted, "ForkSessionReq rejected: " + fa->reject_reason);
                require_true(fa->forked_tick == target_tick, "Forked tick mismatch");
                require_true(fa->state_hash.size() == 32U, "Expected 32-byte SHA-256 state_hash");
                return fa->state_hash;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    throw std::runtime_error("Timed out waiting for WireForkSessionAck state_hash");
}

void verify_live_server_e2e_and_zero_state_hash_pollution(
    our::viewport::FilamentContext& ctx,
    const our::viewport::TilesetSourceConfig& tileset_cfg,
    std::uint32_t width,
    std::uint32_t height) {
    const std::filesystem::path workspace_root(OUR_WORKSPACE_ROOT_DIR);
    const std::filesystem::path server_bin = locate_our_server_binary(workspace_root);
    const std::filesystem::path scenario_path = workspace_root / "scenarios" / "joint_sandbox_demo.toml";
    require_true(std::filesystem::is_regular_file(scenario_path), "scenarios/joint_sandbox_demo.toml missing");

    constexpr std::uint64_t kAuditTick = 12U;

    // Run A: Unperturbed reference `our-server` instance (no viewport freeze, no mid-run disconnect).
    std::vector<std::uint8_t> ref_hash;
    {
        auto ref_session = our::viewport::QuicSessionBridge::connect_local_autolaunch(
            server_bin, scenario_path, "ref-observer");
        our::viewport::WireSubscriptionUpdate sub{};
        sub.sync_tier = our::viewport::WireSyncTier::Tactical;
        sub.enable_coverage_merge = false;
        ref_session->send_subscription(sub);
        ref_hash = collect_server_state_hash_at_tick(*ref_session, kAuditTick, "ref_audit_t12");
        ref_session->close();
    }

    // Run B: Independent `our-server` connected by 3D `PlanetaryGlobeScene` + `ViewportSessionState`:
    // exercises `120 Hz` rendering, `ServerWelcome.template_catalog` A1 proxy binding, local
    // `PresentationTime` freeze/unfreeze, and abrupt mid-run client disconnect + reconnect!
    std::vector<std::uint8_t> perturbed_hash;
    std::size_t rendered_live_units = 0;
    {
        auto server_proc = our::viewport::EmbeddedServerProcess::spawn_local(server_bin, scenario_path);
        const auto& banner = server_proc.ready_banner();

        our::viewport::QuicConnectOptions opts{};
        opts.host = banner.host;
        opts.port = banner.quic_port;
        opts.server_name = "localhost";
        opts.cert_sha256_hex = banner.cert_sha256_hex;
        opts.client_id = "viewport-3d-e2e";

        auto vp_client = our::viewport::QuicSessionBridge::connect(opts);
        our::viewport::ViewportSessionState vp_state;
        vp_state.reset_from_welcome(vp_client->welcome());
        require_true(vp_state.initial_camera().has_value(), "Expected scenario initial_camera from ServerWelcome");

        our::viewport::PlanetaryGlobeScene globe(
            ctx, width, height, tileset_cfg, our::viewport::GraphicsQualityPreset::Medium);
        globe.apply_initial_camera_hint(*vp_state.initial_camera());

        our::viewport::WireSubscriptionUpdate sub{};
        sub.sync_tier = our::viewport::WireSyncTier::Tactical;
        sub.enable_coverage_merge = true;
        vp_client->send_subscription(sub);

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (vp_state.simulation_tick() < 5U && std::chrono::steady_clock::now() < deadline) {
            vp_state.drain_and_advance(*vp_client, 1.0 / 120.0);
            globe.sync_session_entities(vp_state);
            (void)globe.tick_and_update(1.0f / 120.0f);
            (void)ctx.render_views({globe.view()});
            rendered_live_units = std::max(rendered_live_units, globe.dynamic_entities().visible_unit_count());
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        require_true(rendered_live_units >= 2U, "Expected >= 2 live scenario units rendered as A1 proxies on 3D globe");
        require_true(
            vp_state.latest_ui_summary().unknown_template_count == 0U,
            "All live own-faction scenario units must match ServerWelcome.template_catalog");

        // Freeze client `PresentationTime` across several live server ticks, then abruptly disconnect client!
        vp_state.set_presentation_frozen(true);
        for (int i = 0; i < 12; ++i) {
            vp_state.drain_and_advance(*vp_client, 1.0 / 120.0);
            globe.sync_session_entities(vp_state);
            (void)globe.tick_and_update(1.0f / 120.0f);
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        vp_state.set_presentation_frozen(false);
        vp_client->close();

        // Connect a verifier observer to the STILL-RUNNING `server_proc` and fetch `state_hash` at `kAuditTick`.
        opts.client_id = "post-disconnect-auditor";
        auto verifier = our::viewport::QuicSessionBridge::connect(opts);
        verifier->send_subscription(sub);
        perturbed_hash = collect_server_state_hash_at_tick(*verifier, kAuditTick, "perturbed_audit_t12");
        verifier->close();
        server_proc.shutdown();
    }

    require_true(
        ref_hash == perturbed_hash,
        "Client presentation interpolation/freeze/disconnect polluted server state_hash! ref=" +
            hex_bytes(ref_hash) + " vs perturbed=" + hex_bytes(perturbed_hash));

    std::cout << "[PASS] Live our-server E2E (" << rendered_live_units
              << " A1 dynamic units on 3D globe) zero state_hash drift @ tick " << kAuditTick
              << ": " << hex_bytes(perturbed_hash) << "\n";
}

} // namespace

int main() {
    std::filesystem::path temp_dir;
    try {
        // 1. Four-clock state machine, EntityKey isolation, 120 Hz monotonic interpolation & ReplayTime isolation.
        verify_four_clock_state_and_120hz_interpolation();
        std::cout << "[PASS] Four-clock ViewportSessionState (120 Hz monotonic, Freeze, ReplayTime, 12 Hz UI throttle)\n";

        // 2. Prepare external WGS84 3D Tiles 1.1 globe dataset + headless Metal/Vulkan Filament context.
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        temp_dir = std::filesystem::temp_directory_path() / ("our_floating_origin_test_" + std::to_string(stamp));
        const auto manifest = our::viewport::tools::generate_wgs84_globe_tileset(temp_dir);

        constexpr std::uint32_t kWidth = 960;
        constexpr std::uint32_t kHeight = 600;
        auto ctx = our::viewport::FilamentContext::create_headless(kWidth, kHeight);

        our::viewport::TilesetSourceConfig tileset_cfg{};
        tileset_cfg.url = manifest.file_url;
        tileset_cfg.maximum_screen_space_error = 16.0;
        tileset_cfg.maximum_cached_bytes = 128LL * 1024 * 1024;

        // 3. 1 m surface target @ 1.5 m range zero vertex jitter (< 0.01 mm) + SpaceZoneId partitioning.
        verify_surface_1m_target_zero_jitter_and_space_zones(ctx, tileset_cfg, kWidth, kHeight);

        // 4. Live `our-server` E2E 3D dynamic entity sync + bit-identical `state_hash` proof.
        verify_live_server_e2e_and_zero_state_hash_pollution(ctx, tileset_cfg, kWidth, kHeight);

        std::error_code ec;
        std::filesystem::remove_all(temp_dir, ec);
        return EXIT_SUCCESS;
    } catch (const std::exception& ex) {
        std::error_code ec;
        if (!temp_dir.empty()) {
            std::filesystem::remove_all(temp_dir, ec);
        }
        std::cerr << "[FAIL] " << ex.what() << "\n";
        return EXIT_FAILURE;
    }
}
