#include "viewport_session_state.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>

namespace our::viewport {
namespace {

[[nodiscard]] bool is_zero_hash32(const std::array<std::uint8_t, 32>& h) noexcept {
    for (std::uint8_t b : h) {
        if (b != 0U) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] std::array<float, 4> normalize_quat_xyzw(const float q[4]) noexcept {
    const double n2 =
        static_cast<double>(q[0]) * q[0] +
        static_cast<double>(q[1]) * q[1] +
        static_cast<double>(q[2]) * q[2] +
        static_cast<double>(q[3]) * q[3];
    if (!std::isfinite(n2) || n2 <= 1e-18) {
        return {0.0f, 0.0f, 0.0f, 1.0f};
    }
    const double inv = 1.0 / std::sqrt(n2);
    // Canonical sign convention (`w >= 0` when non-zero) matching `our_spatial::canonicalize_unit_quat`.
    const double sign = (q[3] < 0.0f) ? -inv : inv;
    return {
        static_cast<float>(q[0] * sign),
        static_cast<float>(q[1] * sign),
        static_cast<float>(q[2] * sign),
        static_cast<float>(q[3] * sign),
    };
}

/// Shortest-arc spherical linear interpolation (`slerp`) between two unit quaternions `(x, y, z, w)`.
[[nodiscard]] std::array<float, 4> slerp_quat_xyzw(
    const float a[4],
    const float b_raw[4],
    double t) noexcept {
    const double alpha = std::clamp(t, 0.0, 1.0);
    float b[4] = {b_raw[0], b_raw[1], b_raw[2], b_raw[3]};
    double dot =
        static_cast<double>(a[0]) * b[0] +
        static_cast<double>(a[1]) * b[1] +
        static_cast<double>(a[2]) * b[2] +
        static_cast<double>(a[3]) * b[3];
    if (dot < 0.0) {
        dot = -dot;
        b[0] = -b[0];
        b[1] = -b[1];
        b[2] = -b[2];
        b[3] = -b[3];
    }

    double w0 = 1.0 - alpha;
    double w1 = alpha;
    if (dot < 0.9995) {
        const double theta = std::acos(std::clamp(dot, -1.0, 1.0));
        const double sin_theta = std::sin(theta);
        if (sin_theta > 1e-9) {
            w0 = std::sin((1.0 - alpha) * theta) / sin_theta;
            w1 = std::sin(alpha * theta) / sin_theta;
        }
    }

    const float blended[4] = {
        static_cast<float>(w0 * a[0] + w1 * b[0]),
        static_cast<float>(w0 * a[1] + w1 * b[1]),
        static_cast<float>(w0 * a[2] + w1 * b[2]),
        static_cast<float>(w0 * a[3] + w1 * b[3]),
    };
    return normalize_quat_xyzw(blended);
}

/// Default `A1` proxy half-extents `[hx_F, hy_L, hz_U]` (meters) for enemy `TrackTable` contacts
/// (whose `asset_template_hash` is intentionally omitted by `AC-027` anti-leakage projection)
/// or uncataloged contacts.
void fill_domain_fallback_half_extents(WireBattleDimension domain, float out_flu_m[3]) noexcept {
    switch (domain) {
        case WireBattleDimension::Air:
            out_flu_m[0] = 2.4f;
            out_flu_m[1] = 3.2f;
            out_flu_m[2] = 0.7f;
            return;
        case WireBattleDimension::Ground:
            out_flu_m[0] = 3.0f;
            out_flu_m[1] = 1.5f;
            out_flu_m[2] = 1.4f;
            return;
        case WireBattleDimension::Surface:
            out_flu_m[0] = 5.5f;
            out_flu_m[1] = 1.8f;
            out_flu_m[2] = 1.6f;
            return;
        case WireBattleDimension::Subsurface:
            out_flu_m[0] = 4.0f;
            out_flu_m[1] = 0.9f;
            out_flu_m[2] = 0.9f;
            return;
        case WireBattleDimension::Space:
            out_flu_m[0] = 2.5f;
            out_flu_m[1] = 4.5f;
            out_flu_m[2] = 1.8f;
            return;
        default:
            out_flu_m[0] = 1.5f;
            out_flu_m[1] = 1.5f;
            out_flu_m[2] = 1.5f;
            return;
    }
}

} // namespace

UnpackedUnitStatus unpack_unit_status(std::uint32_t packed_status) {
    if ((packed_status >> 24U) != 0U) {
        throw std::invalid_argument("UnitMotionRecord.packed_status contains non-zero reserved bits 24..31");
    }
    const std::uint32_t health_u8 = packed_status & 0xFFU;
    const std::uint32_t link_bits = (packed_status >> 8U) & 0x03U;
    const std::uint32_t mode_bits = (packed_status >> 10U) & 0x07U;
    const std::uint32_t info_bits = (packed_status >> 13U) & 0x07U;
    const std::uint32_t zone_u8 = (packed_status >> 16U) & 0xFFU;
    if (mode_bits > 4U || info_bits > 6U) {
        throw std::invalid_argument("UnitMotionRecord.packed_status contains out-of-range enum bits");
    }

    return UnpackedUnitStatus{
        .health_ratio = static_cast<float>(health_u8) / 255.0f,
        .link_state = static_cast<WireLinkState>(link_bits),
        .control_mode = static_cast<WireControlMode>(mode_bits),
        .info_kind = static_cast<WireInfoKind>(info_bits),
        .space_zone_id = zone_u8,
    };
}

UnpackedClusterSummary unpack_cluster_summary(std::uint32_t packed_summary) {
    if ((packed_summary >> 15U) != 0U) {
        throw std::invalid_argument("ClusterMotionRecord.packed_summary contains non-zero reserved bits");
    }
    const std::uint32_t health_u8 = packed_summary & 0xFFU;
    const std::uint32_t echelon_bits = (packed_summary >> 8U) & 0x0FU;
    const std::uint32_t info_bits = (packed_summary >> 12U) & 0x07U;
    if (echelon_bits > 10U || info_bits > 6U) {
        throw std::invalid_argument("ClusterMotionRecord.packed_summary contains out-of-range enum bits");
    }

    return UnpackedClusterSummary{
        .avg_health_ratio = static_cast<float>(health_u8) / 255.0f,
        .echelon = static_cast<WireEchelonLevel>(echelon_bits),
        .info_kind = static_cast<WireInfoKind>(info_bits),
    };
}

std::array<float, 4> unpack_quat_i16_xyzw(const std::int16_t q_i16[4]) noexcept {
    const float raw[4] = {
        static_cast<float>(q_i16[0]) / 32767.0f,
        static_cast<float>(q_i16[1]) / 32767.0f,
        static_cast<float>(q_i16[2]) / 32767.0f,
        static_cast<float>(q_i16[3]) / 32767.0f,
    };
    return normalize_quat_xyzw(raw);
}

ViewportSessionState::ViewportSessionState(double ui_refresh_interval_sec)
    : ui_refresh_interval_sec_(std::max(0.001, ui_refresh_interval_sec)) {}

void ViewportSessionState::reset_from_welcome(const WireServerWelcome& welcome) {
    if (!welcome.accepted) {
        throw std::invalid_argument(
            "ViewportSessionState::reset_from_welcome requires an accepted ServerWelcome");
    }
    if (welcome.fixed_dt_ms == 0U) {
        throw std::invalid_argument("ServerWelcome.fixed_dt_ms must be > 0");
    }

    fixed_dt_ms_ = welcome.fixed_dt_ms;
    actual_speed_ = welcome.actual_speed;
    server_paused_ = welcome.is_paused;
    presentation_frozen_ = false;
    in_replay_mode_ = false;
    replay_speed_ = 1.0f;

    live_latest_tick_ = welcome.current_tick;
    replay_latest_tick_ = 0;
    presented_tick_ = static_cast<double>(welcome.current_tick);

    initial_camera_ = welcome.initial_camera;
    templates_by_hash_.clear();
    for (const auto& tpl : welcome.template_catalog) {
        templates_by_hash_.emplace(tpl.template_hash, tpl);
    }

    live_store_ = TimelineStore{};
    live_store_.first_tick = welcome.current_tick;
    live_store_.latest_tick = welcome.current_tick;
    live_store_.playhead_tick = static_cast<double>(welcome.current_tick);

    replay_store_ = TimelineStore{};
    live_events_.clear();
    replay_events_.clear();
    live_graphics_.clear();
    presented_units_.clear();
    presented_clusters_.clear();
    asset_telemetry_ = DynamicAssetTelemetrySummary{};

    ui_dirty_immediate_ = true;
    refresh_ui_summary_now();
}

const WireTemplatePresentationMeta* ViewportSessionState::find_template(
    const std::array<std::uint8_t, 32>& template_hash) const noexcept {
    if (is_zero_hash32(template_hash)) {
        return nullptr;
    }
    const auto it = templates_by_hash_.find(template_hash);
    return (it != templates_by_hash_.end()) ? &it->second : nullptr;
}

void ViewportSessionState::apply_pose_sample(
    TrackedUnitTrack& tr,
    double current_playhead_tick,
    std::uint64_t sample_tick,
    const double pos_ecef[3],
    const float vel_mps[3],
    const float ori_xyzw[4]) noexcept {
    const auto norm_q = normalize_quat_xyzw(ori_xyzw);
    if (!tr.has_pose) {
        tr.has_pose = true;
        tr.auth_tick = sample_tick;
        std::memcpy(tr.auth_pos_ecef, pos_ecef, sizeof(double) * 3U);
        std::memcpy(tr.auth_vel_mps, vel_mps, sizeof(float) * 3U);
        std::memcpy(tr.auth_ori_xyzw, norm_q.data(), sizeof(float) * 4U);

        tr.seg_start_tick = static_cast<double>(sample_tick);
        tr.seg_end_tick = static_cast<double>(sample_tick);
        std::memcpy(tr.seg_start_pos_ecef, pos_ecef, sizeof(double) * 3U);
        std::memcpy(tr.seg_start_ori_xyzw, norm_q.data(), sizeof(float) * 4U);
        std::memcpy(tr.visual_pos_ecef, pos_ecef, sizeof(double) * 3U);
        std::memcpy(tr.visual_ori_xyzw, norm_q.data(), sizeof(float) * 4U);
        return;
    }

    if (sample_tick < tr.auth_tick) {
        return;
    }

    if (sample_tick > tr.auth_tick) {
        // Anchor new interpolation segment at the exact currently-rendered visual pose (`current_playhead_tick`)
        // so arrival of a new network packet introduces strictly 0.0 mm C0 visual snap.
        tr.seg_start_tick = std::min(current_playhead_tick, static_cast<double>(sample_tick));
        tr.seg_end_tick = static_cast<double>(sample_tick);
        std::memcpy(tr.seg_start_pos_ecef, tr.visual_pos_ecef, sizeof(double) * 3U);
        std::memcpy(tr.seg_start_ori_xyzw, tr.visual_ori_xyzw, sizeof(float) * 4U);
    }

    tr.auth_tick = sample_tick;
    std::memcpy(tr.auth_pos_ecef, pos_ecef, sizeof(double) * 3U);
    std::memcpy(tr.auth_vel_mps, vel_mps, sizeof(float) * 3U);
    std::memcpy(tr.auth_ori_xyzw, norm_q.data(), sizeof(float) * 4U);
}

void ViewportSessionState::prune_stale_clusters(TimelineStore& store) noexcept {
    for (auto it = store.clusters.begin(); it != store.clusters.end();) {
        if (store.latest_tick > it->second.authoritative_tick + kClusterStaleExpireTicks) {
            it = store.clusters.erase(it);
        } else {
            ++it;
        }
    }
}

void ViewportSessionState::ingest_snapshot_into(
    TimelineStore& store,
    const WireObservedSnapshotBatch& batch) {
    if (!store.initialized_clock) {
        store.initialized_clock = true;
        store.first_tick = batch.server_tick;
        store.latest_tick = batch.server_tick;
        store.sec_since_latest_tick = 0.0;
        store.playhead_tick = static_cast<double>(batch.server_tick);
    } else if (batch.server_tick > store.latest_tick) {
        store.latest_tick = batch.server_tick;
        store.sec_since_latest_tick = 0.0;
    } else if (&store == &replay_store_ && batch.server_tick < store.latest_tick) {
        // Explicit `ReplaySeek` backward jump resets the isolated replay timeline cleanly.
        store.units.clear();
        store.clusters.clear();
        store.first_tick = batch.server_tick;
        store.latest_tick = batch.server_tick;
        store.sec_since_latest_tick = 0.0;
        store.playhead_tick = static_cast<double>(batch.server_tick);
    }

    std::set<EntityKey> seen_keys;
    for (const auto& e : batch.entities) {
        if (e.track_or_entity_id == 0U) {
            continue;
        }
        const EntityKey key = EntityKey::from_wire(e.info_kind, e.track_or_entity_id);
        seen_keys.insert(key);

        auto& tr = store.units[key];
        tr.key = key;
        tr.space_zone_id = e.space_zone_id;
        tr.has_snapshot_meta = true;
        tr.affiliation = e.symbol.affiliation;
        tr.domain = e.symbol.domain;
        tr.echelon = e.symbol.echelon;
        tr.info_kind = e.info_kind;
        tr.provenance = e.provenance;
        tr.comms_state = e.symbol.comms_state;
        tr.control_mode = e.symbol.control_mode;
        tr.posture = e.posture;
        tr.function_code = e.symbol.function_code;
        tr.health_ratio = e.symbol.health_ratio;
        tr.confidence = e.confidence;
        tr.embarked_in_parent = e.embarked_in_parent;
        tr.asset_template_hash = e.asset_template_hash;
        tr.pos_uncertainty = e.pos_uncertainty;

        // Frozen C2 reports (`Reported`, `1.4a.0b`) and stale `Historical` contacts MUST stay anchored
        // at their last known position (uncertainty grows via `pos_uncertainty`, never runaway extrapolation).
        const bool is_frozen_report =
            (e.info_kind == WireInfoKind::Reported || e.info_kind == WireInfoKind::Historical);
        const float vel_f32[3] = {
            is_frozen_report ? 0.0f : static_cast<float>(e.vel_ecef[0]),
            is_frozen_report ? 0.0f : static_cast<float>(e.vel_ecef[1]),
            is_frozen_report ? 0.0f : static_cast<float>(e.vel_ecef[2]),
        };
        const std::uint64_t sample_tick = std::max(batch.server_tick, e.observed_tick);
        apply_pose_sample(tr, store.playhead_tick, sample_tick, e.pos_ecef, vel_f32, e.ori_quat_xyzw);
    }

    // Authoritative `ObservedSnapshotBatch` enumerates the full projected AOI entity set:
    // prune any stale tracks/units that despawned or left the AOI at or before `batch.server_tick`.
    for (auto it = store.units.begin(); it != store.units.end();) {
        if (seen_keys.find(it->first) == seen_keys.end() && it->second.auth_tick <= batch.server_tick) {
            it = store.units.erase(it);
        } else {
            ++it;
        }
    }
    prune_stale_clusters(store);
}

void ViewportSessionState::ingest_state_frame_into(
    TimelineStore& store,
    const WireStateFrame& frame) {
    if (!store.initialized_clock) {
        store.initialized_clock = true;
        store.first_tick = frame.tick;
        store.latest_tick = frame.tick;
        store.sec_since_latest_tick = 0.0;
        store.playhead_tick = static_cast<double>(frame.tick);
    } else if (frame.tick > store.latest_tick) {
        store.latest_tick = frame.tick;
        store.sec_since_latest_tick = 0.0;
    }

    if (frame.is_cluster) {
        for (const auto& c : frame.clusters) {
            if (c.org_id == 0U) {
                continue;
            }
            const UnpackedClusterSummary sum = unpack_cluster_summary(c.packed_summary);
            auto& dst = store.clusters[c.org_id];
            if (dst.authoritative_tick > frame.tick) {
                continue;
            }
            dst.org_id = c.org_id;
            dst.centroid_ecef[0] = c.centroid_x_ecef;
            dst.centroid_ecef[1] = c.centroid_y_ecef;
            dst.centroid_ecef[2] = c.centroid_z_ecef;
            dst.mean_vel_mps[0] = c.mean_vel_x;
            dst.mean_vel_mps[1] = c.mean_vel_y;
            dst.mean_vel_mps[2] = c.mean_vel_z;
            dst.dispersion_radius_m = c.dispersion_radius_m;
            dst.active_member_count = c.active_member_count;
            dst.avg_health_ratio = sum.avg_health_ratio;
            dst.echelon = sum.echelon;
            dst.info_kind = sum.info_kind;
            dst.authoritative_tick = frame.tick;
        }
        prune_stale_clusters(store);
        return;
    }

    for (const auto& u : frame.units) {
        if (u.track_or_entity_id == 0U) {
            continue;
        }
        const UnpackedUnitStatus st = unpack_unit_status(u.packed_status);
        const EntityKey key = EntityKey::from_wire(st.info_kind, u.track_or_entity_id);
        auto& tr = store.units[key];
        tr.key = key;
        tr.space_zone_id = st.space_zone_id;
        tr.info_kind = st.info_kind;
        if (!key.is_track) {
            tr.health_ratio = st.health_ratio;
            tr.comms_state = st.link_state;
            tr.control_mode = st.control_mode;
            if (!tr.has_snapshot_meta) {
                tr.affiliation = WireAffiliation::Friendly;
            }
        } else if (!tr.has_snapshot_meta) {
            tr.affiliation = WireAffiliation::Hostile;
        }

        const bool is_frozen_report =
            (st.info_kind == WireInfoKind::Reported || st.info_kind == WireInfoKind::Historical);
        const double pos[3] = {u.pos_x_ecef, u.pos_y_ecef, u.pos_z_ecef};
        const float vel[3] = {
            is_frozen_report ? 0.0f : u.vel_x,
            is_frozen_report ? 0.0f : u.vel_y,
            is_frozen_report ? 0.0f : u.vel_z,
        };
        const auto quat = unpack_quat_i16_xyzw(u.ori_quat_i16);

        apply_pose_sample(tr, store.playhead_tick, frame.tick, pos, vel, quat.data());
    }
    prune_stale_clusters(store);
}

void ViewportSessionState::ingest_network_batch(
    const std::vector<WireServerMessage>& stream_messages,
    const std::vector<WireStateFrame>& state_frames) {
    for (const auto& msg : stream_messages) {
        std::visit(
            [this](const auto& payload) {
                using T = std::decay_t<decltype(payload)>;
                if constexpr (std::is_same_v<T, WireObservedSnapshotBatch>) {
                    if (payload.is_replay_frame) {
                        ingest_snapshot_into(replay_store_, payload);
                        replay_latest_tick_ = replay_store_.latest_tick;
                    } else {
                        ingest_snapshot_into(live_store_, payload);
                        live_latest_tick_ = live_store_.latest_tick;
                    }
                } else if constexpr (std::is_same_v<T, WireFactEventBatch>) {
                    auto& log = payload.is_replay_stream ? replay_events_ : live_events_;
                    for (const auto& ev : payload.events) {
                        if (log.size() >= kMaxRetainedFactEvents) {
                            log.pop_front();
                        }
                        log.push_back(ev);
                    }
                } else if constexpr (std::is_same_v<T, WireTacticalGraphicBatch>) {
                    if (payload.replace_layer && !payload.graphics.empty()) {
                        const std::string& target_layer = payload.graphics.front().layer_id;
                        for (auto it = live_graphics_.begin(); it != live_graphics_.end();) {
                            if (it->second.layer_id == target_layer) {
                                it = live_graphics_.erase(it);
                            } else {
                                ++it;
                            }
                        }
                    }
                    for (std::uint64_t rem_id : payload.removed_graphic_ids) {
                        live_graphics_.erase(rem_id);
                    }
                    for (const auto& g : payload.graphics) {
                        live_graphics_[g.graphic_id] = g;
                    }
                } else if constexpr (std::is_same_v<T, WireTimeScaleSync>) {
                    live_latest_tick_ = std::max(live_latest_tick_, payload.server_tick);
                    actual_speed_ = payload.actual_speed;
                    server_paused_ = payload.is_paused;
                    ui_dirty_immediate_ = true;
                } else if constexpr (std::is_same_v<T, WireReplayStatusAck>) {
                    if (payload.accepted) {
                        const bool prev_mode = in_replay_mode_;
                        in_replay_mode_ = payload.in_replay_mode;
                        replay_latest_tick_ = payload.replay_tick;
                        replay_speed_ = payload.replay_speed;
                        if (in_replay_mode_) {
                            // `WireReplayStatusAck` is emitted exclusively in response to `ReplaySeekReq`:
                            // clear pre-seek entities/clusters on both forward and backward seeks so the
                            // incoming seek snapshot anchors instantaneously without blending across seek jumps.
                            replay_store_.units.clear();
                            replay_store_.clusters.clear();
                            if (!prev_mode || payload.replay_tick < replay_latest_tick_) {
                                replay_events_.clear();
                            }
                            replay_store_.initialized_clock = true;
                            replay_store_.first_tick = payload.replay_tick;
                            replay_store_.latest_tick = payload.replay_tick;
                            replay_store_.sec_since_latest_tick = 0.0;
                            replay_store_.playhead_tick = static_cast<double>(payload.replay_tick);
                        } else {
                            replay_store_ = TimelineStore{};
                            replay_events_.clear();
                        }
                        if (prev_mode != in_replay_mode_) {
                            ui_dirty_immediate_ = true;
                        }
                    }
                }
            },
            msg);
    }

    for (const auto& frame : state_frames) {
        if (frame.is_replay_frame) {
            ingest_state_frame_into(replay_store_, frame);
            replay_latest_tick_ = replay_store_.latest_tick;
        } else {
            ingest_state_frame_into(live_store_, frame);
            live_latest_tick_ = live_store_.latest_tick;
        }
    }
}

void ViewportSessionState::drain_and_advance(QuicSessionBridge& bridge, double dt_real_sec) {
    bridge.drain_inbound(scratch_stream_msgs_, scratch_state_frames_);
    ingest_network_batch(scratch_stream_msgs_, scratch_state_frames_);
    advance_clocks(dt_real_sec);
}

void ViewportSessionState::evaluate_unit_at_tick(
    TrackedUnitTrack& track,
    double eval_tick,
    double fixed_dt_sec) {
    if (!track.has_pose) {
        return;
    }
    const double seg_span = track.seg_end_tick - track.seg_start_tick;
    if (eval_tick <= track.seg_end_tick) {
        if (seg_span <= 1e-9 || eval_tick <= track.seg_start_tick) {
            const double* src_pos = (seg_span <= 1e-9) ? track.auth_pos_ecef : track.seg_start_pos_ecef;
            const float* src_ori = (seg_span <= 1e-9) ? track.auth_ori_xyzw : track.seg_start_ori_xyzw;
            std::memcpy(track.visual_pos_ecef, src_pos, sizeof(double) * 3U);
            std::memcpy(track.visual_ori_xyzw, src_ori, sizeof(float) * 4U);
            return;
        }
        const double alpha = std::clamp((eval_tick - track.seg_start_tick) / seg_span, 0.0, 1.0);
        for (int axis = 0; axis < 3; ++axis) {
            track.visual_pos_ecef[axis] =
                track.seg_start_pos_ecef[axis] +
                (track.auth_pos_ecef[axis] - track.seg_start_pos_ecef[axis]) * alpha;
        }
        const auto q = slerp_quat_xyzw(track.seg_start_ori_xyzw, track.auth_ori_xyzw, alpha);
        std::memcpy(track.visual_ori_xyzw, q.data(), sizeof(float) * 4U);
        return;
    }

    // Bounded dead-reckoning (at most `1.25` authoritative ticks beyond `seg_end_tick`) prevents
    // `120–600 Hz` frames from stalling on micro packet jitter while bounding runaway drift on link stall.
    const double over_ticks = std::min(eval_tick - track.seg_end_tick, 1.25);
    const double extrap_sec = over_ticks * fixed_dt_sec;
    for (int axis = 0; axis < 3; ++axis) {
        track.visual_pos_ecef[axis] =
            track.auth_pos_ecef[axis] + static_cast<double>(track.auth_vel_mps[axis]) * extrap_sec;
    }
    std::memcpy(track.visual_ori_xyzw, track.auth_ori_xyzw, sizeof(float) * 4U);
}

void ViewportSessionState::rebuild_presented_views(TimelineStore& active_store, double fixed_dt_sec) {
    presented_units_.clear();
    presented_units_.reserve(active_store.units.size());

    for (auto& [key, tr] : active_store.units) {
        if (!tr.has_pose) {
            continue;
        }
        evaluate_unit_at_tick(tr, active_store.playhead_tick, fixed_dt_sec);

        PresentedUnitView view{};
        view.key = key;
        view.space_zone_id = tr.space_zone_id;
        std::memcpy(view.pos_ecef, tr.visual_pos_ecef, sizeof(double) * 3U);
        std::memcpy(view.vel_mps, tr.auth_vel_mps, sizeof(float) * 3U);
        std::memcpy(view.ori_quat_xyzw, tr.visual_ori_xyzw, sizeof(float) * 4U);

        view.affiliation = tr.affiliation;
        view.domain = tr.domain;
        view.echelon = tr.echelon;
        view.info_kind = tr.info_kind;
        view.provenance = tr.provenance;
        view.comms_state = tr.comms_state;
        view.control_mode = tr.control_mode;
        view.posture = tr.posture;
        view.function_code = tr.function_code;
        view.health_ratio = tr.health_ratio;
        view.confidence = tr.confidence;
        view.embarked_in_parent = tr.embarked_in_parent;
        view.authoritative_tick = tr.auth_tick;
        view.asset_template_hash = tr.asset_template_hash;
        view.pos_uncertainty = tr.pos_uncertainty;

        if (const auto* tpl = find_template(tr.asset_template_hash); tpl != nullptr) {
            view.template_known = true;
            std::memcpy(view.proxy_box_half_extents_m, tpl->proxy_box_half_extents_m, sizeof(float) * 3U);
            view.has_glb_asset_hash = tpl->has_glb_asset_hash;
            view.glb_asset_hash = tpl->glb_asset_hash;
            if (view.domain == WireBattleDimension::Unspecified) {
                view.domain = tpl->domain;
            }
            if (view.function_code.empty()) {
                view.function_code = tpl->function_code;
            }
        } else {
            view.template_known = false;
            fill_domain_fallback_half_extents(view.domain, view.proxy_box_half_extents_m);
        }

        presented_units_.push_back(std::move(view));
    }

    presented_clusters_.clear();
    presented_clusters_.reserve(active_store.clusters.size());
    for (const auto& [org_id, cl] : active_store.clusters) {
        (void)org_id;
        presented_clusters_.push_back(cl);
    }
}

void ViewportSessionState::advance_clocks(double dt_real_sec) {
    if (!std::isfinite(dt_real_sec) || dt_real_sec < 0.0) {
        throw std::invalid_argument("ViewportSessionState::advance_clocks requires finite dt_real_sec >= 0");
    }

    real_time_sec_ += dt_real_sec;
    const double fixed_dt_sec = static_cast<double>(fixed_dt_ms_) * 0.001;

    if (!presentation_frozen_) {
        TimelineStore& active = in_replay_mode_ ? replay_store_ : live_store_;
        const bool paused = (!in_replay_mode_ && server_paused_);
        const double speed = in_replay_mode_
            ? std::max(0.0, static_cast<double>(replay_speed_))
            : (paused ? 0.0 : std::max(0.0, static_cast<double>(actual_speed_)));

        if (active.initialized_clock) {
            const double latest_d = static_cast<double>(active.latest_tick);
            if (speed > 0.0) {
                active.sec_since_latest_tick += dt_real_sec;
            }
            // Continuous phase-locked playhead (`T_hat_server - 1.0` once >= 2 ticks have arrived):
            // eliminates staircase sawtooth rate jitter while keeping `playhead_tick` strictly non-decreasing.
            const bool has_two_ticks = (active.latest_tick > active.first_tick);
            const double fractional_advance =
                (speed > 0.0) ? std::min(1.25, (active.sec_since_latest_tick / fixed_dt_sec) * speed) : 0.0;
            const double desired_tick = (speed > 0.0)
                ? (has_two_ticks ? (latest_d - 1.0 + fractional_advance) : latest_d)
                : latest_d;
            const double lag = desired_tick - active.playhead_tick;

            if (std::abs(lag) > 8.0) {
                active.playhead_tick = desired_tick;
            } else if (speed > 0.0 && has_two_ticks) {
                const double base_ticks = (dt_real_sec / fixed_dt_sec) * speed;
                const double rate_scale = std::clamp(1.0 + lag * 0.35, 0.70, 1.45);
                const double ceiling_tick = latest_d + 0.25;
                active.playhead_tick = std::min(
                    ceiling_tick,
                    active.playhead_tick + base_ticks * rate_scale);
            } else if (speed == 0.0 && lag > 0.0) {
                const double glide = (dt_real_sec / fixed_dt_sec) * 2.0;
                active.playhead_tick = std::min(latest_d, active.playhead_tick + glide);
            }
            presented_tick_ = active.playhead_tick;
        }

        rebuild_presented_views(active, fixed_dt_sec);
    }

    if (ui_dirty_immediate_ || real_time_sec_ >= next_ui_refresh_sec_) {
        refresh_ui_summary_now();
        next_ui_refresh_sec_ = real_time_sec_ + ui_refresh_interval_sec_;
    }
}

void ViewportSessionState::set_presentation_frozen(bool frozen) {
    if (presentation_frozen_ == frozen) {
        return;
    }
    presentation_frozen_ = frozen;
    ui_dirty_immediate_ = true;
    if (!frozen) {
        // Upon unfreezing, immediately refresh presented views to current live/replay truth without waiting.
        const double fixed_dt_sec = static_cast<double>(fixed_dt_ms_) * 0.001;
        TimelineStore& active = in_replay_mode_ ? replay_store_ : live_store_;
        if (active.initialized_clock) {
            active.playhead_tick = static_cast<double>(active.latest_tick);
            presented_tick_ = active.playhead_tick;
        }
        rebuild_presented_views(active, fixed_dt_sec);
    }
    refresh_ui_summary_now();
}

void ViewportSessionState::update_asset_streaming_telemetry(DynamicAssetTelemetrySummary summary) noexcept {
    const bool alert_changed =
        (asset_telemetry_.ac030_degraded_alert_active != summary.ac030_degraded_alert_active) ||
        (asset_telemetry_.degraded_unique_asset_count != summary.degraded_unique_asset_count);
    asset_telemetry_ = std::move(summary);
    if (alert_changed) {
        // Immediately bump `summary_generation` and mark unread so same-frame `poll_throttled_ui_summary`
        // delivers `AC-030` degraded asset alerts with zero 1-frame lag.
        refresh_ui_summary_now();
    } else {
        cached_ui_summary_.asset_streaming = asset_telemetry_;
    }
}

void ViewportSessionState::refresh_ui_summary_now() noexcept {
    std::size_t own_units = 0;
    std::size_t tracks = 0;
    std::size_t unknown_tpls = 0;
    for (const auto& u : presented_units_) {
        if (u.key.is_track) {
            ++tracks;
        } else {
            ++own_units;
            if (!u.template_known && !is_zero_hash32(u.asset_template_hash)) {
                ++unknown_tpls;
            }
        }
    }

    ++cached_ui_summary_.summary_generation;
    cached_ui_summary_.real_time_elapsed_sec = real_time_sec_;
    cached_ui_summary_.simulation_tick = live_latest_tick_;
    cached_ui_summary_.presentation_tick = presented_tick_;
    cached_ui_summary_.replay_tick = replay_latest_tick_;
    cached_ui_summary_.actual_speed = actual_speed_;
    cached_ui_summary_.server_paused = server_paused_;
    cached_ui_summary_.presentation_frozen = presentation_frozen_;
    cached_ui_summary_.in_replay_mode = in_replay_mode_;
    cached_ui_summary_.active_unit_count = own_units;
    cached_ui_summary_.active_track_count = tracks;
    cached_ui_summary_.active_cluster_count = presented_clusters_.size();
    cached_ui_summary_.unknown_template_count = unknown_tpls;
    cached_ui_summary_.fact_event_count =
        in_replay_mode_ ? replay_events_.size() : live_events_.size();
    cached_ui_summary_.tactical_graphic_count = live_graphics_.size();
    cached_ui_summary_.asset_streaming = asset_telemetry_;

    ui_dirty_immediate_ = false;
    ui_summary_unread_ = true;
}

bool ViewportSessionState::poll_throttled_ui_summary(ViewportUiSummary& out_summary) noexcept {
    if (!ui_summary_unread_) {
        return false;
    }
    out_summary = cached_ui_summary_;
    ui_summary_unread_ = false;
    return true;
}

} // namespace our::viewport
