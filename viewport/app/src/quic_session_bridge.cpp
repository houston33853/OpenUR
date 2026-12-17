#define OUR_QUIC_NET_EXPORTS 1

#include "quic_session_bridge.hpp"

#include "our_protocol.pb.h"

#include <ngtcp2/ngtcp2.h>
#include <ngtcp2/ngtcp2_crypto.h>
#include <ngtcp2/ngtcp2_crypto_ossl.h>
#include <openssl/crypto.h>
#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/rand.h>
#include <openssl/ssl.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>

#include <arpa/inet.h>
#include <csignal>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <bit>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

namespace our::viewport {
namespace {

static_assert(
    std::endian::native == std::endian::little,
    "OUR StateFrame POD wire codec requires a little-endian target architecture");

constexpr std::size_t kMaxControlFrameBytes = 16U * 1024U * 1024U; // Matches `MAX_CONTROL_FRAME_BYTES` in Rust
constexpr std::size_t kMaxInboundDatagramQueue = 256U;
constexpr std::uint8_t kAlpnOurV1Wire[] = {6, 'o', 'u', 'r', '-', 'v', '1'};

ngtcp2_tstamp monotonic_now_ns() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<ngtcp2_tstamp>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

void ensure_ossl_quic_backend_initialized() {
    static std::once_flag s_init_once;
    std::call_once(s_init_once, []() {
        GOOGLE_PROTOBUF_VERIFY_VERSION;
        if (ngtcp2_crypto_ossl_init() != 0) {
            throw std::runtime_error("ngtcp2_crypto_ossl_init() failed");
        }
    });
}

int hex_nibble(char c) noexcept {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    return -1;
}

std::array<std::uint8_t, 32> parse_sha256_hex_strict(std::string_view hex, const char* context) {
    if (hex.size() != 64U) {
        throw std::invalid_argument(
            std::string(context) + ": expected 64-char SHA-256 hex digest, got length " +
            std::to_string(hex.size()));
    }
    std::array<std::uint8_t, 32> out{};
    for (std::size_t i = 0; i < 32U; ++i) {
        const int hi = hex_nibble(hex[i * 2U + 0U]);
        const int lo = hex_nibble(hex[i * 2U + 1U]);
        if (hi < 0 || lo < 0) {
            throw std::invalid_argument(
                std::string(context) + ": invalid hex character in SHA-256 fingerprint");
        }
        out[i] = static_cast<std::uint8_t>((hi << 4) | lo);
    }
    return out;
}

bool is_ip_literal(const std::string& host) noexcept {
    in_addr v4{};
    if (inet_pton(AF_INET, host.c_str(), &v4) == 1) {
        return true;
    }
    in6_addr v6{};
    return inet_pton(AF_INET6, host.c_str(), &v6) == 1;
}

void set_fd_nonblocking_cloexec(int fd) {
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
    const int fd_flags = fcntl(fd, F_GETFD, 0);
    if (fd_flags >= 0) {
        (void)fcntl(fd, F_SETFD, fd_flags | FD_CLOEXEC);
    }
}

/// Extract a top-level JSON string value `"key":"value"` from `ServerReadyInfo` line (Fail-Fast).
std::string extract_json_string_field(std::string_view json, std::string_view key) {
    const std::string needle = "\"" + std::string(key) + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string_view::npos) {
        throw std::runtime_error("ServerReadyInfo JSON missing key '" + std::string(key) + "'");
    }
    pos += needle.size();
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) {
        ++pos;
    }
    if (pos >= json.size() || json[pos] != ':') {
        throw std::runtime_error("ServerReadyInfo JSON malformed ':' after '" + std::string(key) + "'");
    }
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) {
        ++pos;
    }
    if (pos >= json.size() || json[pos] != '"') {
        throw std::runtime_error("ServerReadyInfo JSON expected string value for '" + std::string(key) + "'");
    }
    ++pos;
    std::string out;
    while (pos < json.size() && json[pos] != '"') {
        if (json[pos] == '\\' && pos + 1U < json.size()) {
            ++pos;
        }
        out.push_back(json[pos]);
        ++pos;
    }
    if (pos >= json.size() || json[pos] != '"') {
        throw std::runtime_error("ServerReadyInfo JSON unterminated string for '" + std::string(key) + "'");
    }
    return out;
}

std::pair<std::string, std::uint16_t> split_host_port(std::string_view addr_str) {
    std::string host;
    std::string port_s;
    if (!addr_str.empty() && addr_str.front() == '[') {
        const auto close_bracket = addr_str.find(']');
        if (close_bracket == std::string_view::npos || close_bracket + 2U > addr_str.size() ||
            addr_str[close_bracket + 1U] != ':') {
            throw std::runtime_error("invalid bracketed IPv6 SocketAddr: " + std::string(addr_str));
        }
        host = std::string(addr_str.substr(1U, close_bracket - 1U));
        port_s = std::string(addr_str.substr(close_bracket + 2U));
    } else {
        const auto colon = addr_str.rfind(':');
        if (colon == std::string_view::npos || colon == 0U || colon + 1U >= addr_str.size()) {
            throw std::runtime_error("invalid SocketAddr: " + std::string(addr_str));
        }
        host = std::string(addr_str.substr(0U, colon));
        port_s = std::string(addr_str.substr(colon + 1U));
    }
    const unsigned long port_ul = std::stoul(port_s);
    if (port_ul == 0UL || port_ul > 65535UL) {
        throw std::runtime_error("SocketAddr port out of range: " + std::string(addr_str));
    }
    return {host, static_cast<std::uint16_t>(port_ul)};
}

std::vector<std::uint8_t> frame_client_envelope(const our::wire::v1::ClientEnvelope& env) {
    const std::size_t body_len = env.ByteSizeLong();
    if (body_len > kMaxControlFrameBytes) {
        throw std::runtime_error("ClientEnvelope exceeds 16 MiB MAX_CONTROL_FRAME_BYTES");
    }
    std::vector<std::uint8_t> framed(4U + body_len);
    const auto len_u32 = static_cast<std::uint32_t>(body_len);
    framed[0] = static_cast<std::uint8_t>(len_u32 & 0xFFU);
    framed[1] = static_cast<std::uint8_t>((len_u32 >> 8U) & 0xFFU);
    framed[2] = static_cast<std::uint8_t>((len_u32 >> 16U) & 0xFFU);
    framed[3] = static_cast<std::uint8_t>((len_u32 >> 24U) & 0xFFU);
    if (body_len > 0U && !env.SerializeToArray(framed.data() + 4U, static_cast<int>(body_len))) {
        throw std::runtime_error("Failed to serialize Protobuf ClientEnvelope");
    }
    return framed;
}

/// Fail-Fast wire enum mapping: an out-of-range value means `.proto` contract drift between
/// `our-server` and this client build, so it is rejected instead of being silently mapped to `0`.
template <typename EnumOut>
EnumOut checked_enum_u8(int raw, std::uint8_t max_val, const char* enum_name) {
    if (raw < 0 || raw > static_cast<int>(max_val)) {
        throw std::runtime_error(
            std::string("wire contract drift: unknown ") + enum_name + " value " + std::to_string(raw));
    }
    return static_cast<EnumOut>(static_cast<std::uint8_t>(raw));
}

/// Copy a mandatory 32-byte SHA-256 wire field (Fail-Fast on any other length, including empty).
void copy_required_sha256(const std::string& src, std::array<std::uint8_t, 32>& dst, const char* field) {
    if (src.size() != 32U) {
        throw std::runtime_error(
            std::string(field) + ": expected 32-byte SHA-256, got " + std::to_string(src.size()) + " bytes");
    }
    std::memcpy(dst.data(), src.data(), 32U);
}

/// Copy an optional SHA-256 wire field: empty means "absent" (returns false); any length other than
/// `0` or `32` is a malformed payload and fails fast.
bool copy_optional_sha256(const std::string& src, std::array<std::uint8_t, 32>& dst, const char* field) {
    if (src.empty()) {
        return false;
    }
    copy_required_sha256(src, dst, field);
    return true;
}

WireServerWelcome convert_welcome_pb(const our::wire::v1::ServerWelcome& pb_w) {
    WireServerWelcome out{};
    out.accepted = pb_w.accepted();
    out.reject_reason = pb_w.reject_reason();
    if (!out.accepted) {
        // A rejected handshake carries no room metadata; only the reason is meaningful.
        return out;
    }
    out.assigned_session_id = pb_w.assigned_session_id();
    out.faction_id = pb_w.faction_id();
    out.permission_mask = pb_w.permission_mask();
    copy_required_sha256(pb_w.scenario_hash(), out.scenario_hash, "ServerWelcome.scenario_hash");
    out.fixed_dt_ms = pb_w.fixed_dt_ms();
    out.current_tick = pb_w.current_tick();
    out.actual_speed = pb_w.actual_speed();
    out.is_paused = pb_w.is_paused();

    if (pb_w.has_initial_camera()) {
        const auto& ic = pb_w.initial_camera();
        out.initial_camera = WireInitialCameraHint{
            .lat_deg = ic.lat_deg(),
            .lon_deg = ic.lon_deg(),
            .alt_m = ic.alt_m(),
            .half_extent_m = ic.half_extent_m(),
        };
    }

    out.template_catalog.reserve(static_cast<std::size_t>(pb_w.template_catalog_size()));
    for (int i = 0; i < pb_w.template_catalog_size(); ++i) {
        const auto& src = pb_w.template_catalog(i);
        WireTemplatePresentationMeta dst{};
        copy_required_sha256(src.template_hash(), dst.template_hash, "TemplatePresentationMeta.template_hash");
        // `our-server` always emits `symbol` and `proxy_box_half_extents_m` (wire.rs
        // `template_presentation_to_pb`); absence means a malformed or foreign producer.
        if (!src.has_symbol() || !src.has_proxy_box_half_extents_m()) {
            throw std::runtime_error(
                "TemplatePresentationMeta '" + src.logical_id() + "' missing mandatory symbol/proxy_box_half_extents_m");
        }
        dst.logical_id = src.logical_id();
        dst.version = src.version();
        dst.provenance = checked_enum_u8<WireProvenanceKind>(static_cast<int>(src.provenance()), 3U, "WireProvenanceKind");
        dst.symbol_pack_id = src.symbol().pack_id();
        dst.domain = checked_enum_u8<WireBattleDimension>(static_cast<int>(src.symbol().domain()), 6U, "WireBattleDimension");
        dst.default_echelon =
            checked_enum_u8<WireEchelonLevel>(static_cast<int>(src.symbol().default_echelon()), 10U, "WireEchelonLevel");
        dst.function_code = src.symbol().function_code();
        dst.proxy_box_half_extents_m[0] = src.proxy_box_half_extents_m().x();
        dst.proxy_box_half_extents_m[1] = src.proxy_box_half_extents_m().y();
        dst.proxy_box_half_extents_m[2] = src.proxy_box_half_extents_m().z();
        dst.has_glb_asset_hash =
            copy_optional_sha256(src.glb_asset_hash(), dst.glb_asset_hash, "TemplatePresentationMeta.glb_asset_hash");
        dst.camera_mounts.reserve(static_cast<std::size_t>(src.camera_mounts_size()));
        for (int m = 0; m < src.camera_mounts_size(); ++m) {
            const auto& cm = src.camera_mounts(m);
            WireCameraMountMeta m_out{};
            m_out.mount_id = cm.mount_id();
            if (cm.has_offset_body_flu_m()) {
                m_out.offset_body_flu_m[0] = cm.offset_body_flu_m().x();
                m_out.offset_body_flu_m[1] = cm.offset_body_flu_m().y();
                m_out.offset_body_flu_m[2] = cm.offset_body_flu_m().z();
            }
            m_out.default_yaw_rad = cm.default_yaw_rad();
            m_out.default_pitch_rad = cm.default_pitch_rad();
            m_out.fov_vertical_rad = cm.fov_vertical_rad();
            dst.camera_mounts.push_back(std::move(m_out));
        }
        dst.audio_profile_id = src.audio_profile_id();
        out.template_catalog.push_back(std::move(dst));
    }
    // `template_hash` is the unique lookup key for `ObservedEntity.asset_template_hash`; duplicates
    // would make presentation binding ambiguous (server exports a deduplicated `CatalogRegistry`).
    for (std::size_t i = 1; i < out.template_catalog.size(); ++i) {
        for (std::size_t j = 0; j < i; ++j) {
            if (out.template_catalog[i].template_hash == out.template_catalog[j].template_hash) {
                throw std::runtime_error(
                    "ServerWelcome.template_catalog contains duplicate template_hash for '" +
                    out.template_catalog[i].logical_id + "'");
            }
        }
    }
    return out;
}

std::optional<WireServerMessage> convert_server_envelope_pb(const our::wire::v1::ServerEnvelope& env) {
    using PayloadCase = our::wire::v1::ServerEnvelope::PayloadCase;
    switch (env.payload_case()) {
        case PayloadCase::kSnapshotBatch: {
            const auto& sb = env.snapshot_batch();
            WireObservedSnapshotBatch out{};
            out.server_tick = sb.server_tick();
            out.is_replay_frame = sb.is_replay_frame();
            out.entities.reserve(static_cast<std::size_t>(sb.entities_size()));
            for (int i = 0; i < sb.entities_size(); ++i) {
                const auto& e = sb.entities(i);
                WireObservedEntity dst{};
                dst.track_or_entity_id = e.track_or_entity_id();
                dst.info_kind = checked_enum_u8<WireInfoKind>(static_cast<int>(e.info_kind()), 6U, "WireInfoKind");
                dst.provenance = checked_enum_u8<WireProvenanceKind>(static_cast<int>(e.provenance()), 3U, "WireProvenanceKind");
                dst.observed_tick = e.observed_tick();
                dst.confidence = e.confidence();
                if (e.has_est_transform()) {
                    const auto& tf = e.est_transform();
                    dst.space_zone_id = tf.space_zone_id();
                    if (tf.has_pos_ecef()) {
                        dst.pos_ecef[0] = tf.pos_ecef().x();
                        dst.pos_ecef[1] = tf.pos_ecef().y();
                        dst.pos_ecef[2] = tf.pos_ecef().z();
                    }
                    if (tf.has_ori_quat()) {
                        dst.ori_quat_xyzw[0] = tf.ori_quat().x();
                        dst.ori_quat_xyzw[1] = tf.ori_quat().y();
                        dst.ori_quat_xyzw[2] = tf.ori_quat().z();
                        dst.ori_quat_xyzw[3] = tf.ori_quat().w();
                    }
                }
                if (e.has_est_vel_ecef()) {
                    dst.vel_ecef[0] = e.est_vel_ecef().x();
                    dst.vel_ecef[1] = e.est_vel_ecef().y();
                    dst.vel_ecef[2] = e.est_vel_ecef().z();
                }
                if (e.has_pos_uncertainty()) {
                    const auto& iz = e.pos_uncertainty();
                    WireImpactZone u{};
                    if (iz.has_center_ecef()) {
                        u.center_ecef[0] = iz.center_ecef().x();
                        u.center_ecef[1] = iz.center_ecef().y();
                        u.center_ecef[2] = iz.center_ecef().z();
                    }
                    u.semi_major_m = iz.semi_major_m();
                    u.semi_minor_m = iz.semi_minor_m();
                    u.orientation_rad = iz.orientation_rad();
                    dst.pos_uncertainty = u;
                }
                if (e.has_symbol()) {
                    const auto& s = e.symbol();
                    dst.symbol.pack_id = s.pack_id();
                    dst.symbol.affiliation = checked_enum_u8<WireAffiliation>(static_cast<int>(s.affiliation()), 6U, "WireAffiliation");
                    dst.symbol.domain = checked_enum_u8<WireBattleDimension>(static_cast<int>(s.domain()), 6U, "WireBattleDimension");
                    dst.symbol.echelon = checked_enum_u8<WireEchelonLevel>(static_cast<int>(s.echelon()), 10U, "WireEchelonLevel");
                    dst.symbol.function_code = s.function_code();
                    dst.symbol.health_ratio = s.health_ratio();
                    dst.symbol.comms_state = checked_enum_u8<WireLinkState>(static_cast<int>(s.comms_state()), 3U, "WireLinkState");
                    dst.symbol.control_mode = checked_enum_u8<WireControlMode>(static_cast<int>(s.control_mode()), 4U, "WireControlMode");
                    dst.symbol.info_certainty = checked_enum_u8<WireInfoKind>(static_cast<int>(s.info_certainty()), 6U, "WireInfoKind");
                }
                // Empty for non-`Actual` tracks (projection.rs never leaks the true template of an
                // unidentified contact); otherwise must be a full 32-byte SHA-256.
                (void)copy_optional_sha256(
                    e.asset_template_hash(), dst.asset_template_hash, "ObservedEntity.asset_template_hash");
                dst.posture = checked_enum_u8<WirePostureState>(static_cast<int>(e.posture()), 4U, "WirePostureState");
                dst.embarked_in_parent = e.embarked_in_parent();
                out.entities.push_back(std::move(dst));
            }
            return WireServerMessage{std::move(out)};
        }
        case PayloadCase::kFactEvents: {
            const auto& fb = env.fact_events();
            WireFactEventBatch out{};
            out.from_tick = fb.from_tick();
            out.to_tick = fb.to_tick();
            out.is_replay_stream = fb.is_replay_stream();
            out.events.reserve(static_cast<std::size_t>(fb.events_size()));
            for (int i = 0; i < fb.events_size(); ++i) {
                const auto& ev = fb.events(i);
                WireFactEvent dst{};
                dst.tick = ev.tick();
                dst.seq_in_tick = ev.seq_in_tick();
                dst.min_tier = checked_enum_u8<WireSyncTier>(static_cast<int>(ev.min_tier()), 4U, "WireSyncTier");
                dst.source_kind = ev.source_kind();
                dst.event_type = ev.event_type();
                dst.payload_json = ev.payload_json();
                out.events.push_back(std::move(dst));
            }
            return WireServerMessage{std::move(out)};
        }
        case PayloadCase::kLeaseAck: {
            const auto& la = env.lease_ack();
            WireControlLeaseAck out{};
            out.granted = la.granted();
            out.entity_id = la.entity_id();
            out.slot_id = la.slot_id();
            out.lease_token = la.lease_token();
            out.active_mode = checked_enum_u8<WireControlMode>(static_cast<int>(la.active_mode()), 4U, "WireControlMode");
            out.reject_reason = la.reject_reason();
            return WireServerMessage{std::move(out)};
        }
        case PayloadCase::kTacticalGraphics: {
            const auto& tb = env.tactical_graphics();
            WireTacticalGraphicBatch out{};
            out.server_tick = tb.server_tick();
            out.replace_layer = tb.replace_layer();
            out.graphics.reserve(static_cast<std::size_t>(tb.graphics_size()));
            for (int i = 0; i < tb.graphics_size(); ++i) {
                const auto& g = tb.graphics(i);
                WireTacticalGraphic dst{};
                dst.graphic_id = g.graphic_id();
                dst.layer_id = g.layer_id();
                dst.kind = checked_enum_u8<WireGraphicKind>(static_cast<int>(g.kind()), 6U, "WireGraphicKind");
                dst.affiliation = checked_enum_u8<WireAffiliation>(static_cast<int>(g.affiliation()), 6U, "WireAffiliation");
                dst.info_kind = checked_enum_u8<WireInfoKind>(static_cast<int>(g.info_kind()), 6U, "WireInfoKind");
                dst.channel_id = g.channel_id();
                dst.label = g.label();
                dst.expire_tick = g.expire_tick();
                auto copy_rings = [](const auto& pb_rings, std::vector<std::vector<WireEcefPoint>>& dst_rings) {
                    dst_rings.reserve(static_cast<std::size_t>(pb_rings.size()));
                    for (const auto& ring : pb_rings) {
                        std::vector<WireEcefPoint> pts;
                        pts.reserve(static_cast<std::size_t>(ring.points_ecef_size()));
                        for (int p = 0; p < ring.points_ecef_size(); ++p) {
                            const auto& pt = ring.points_ecef(p);
                            pts.push_back(WireEcefPoint{pt.x(), pt.y(), pt.z()});
                        }
                        dst_rings.push_back(std::move(pts));
                    }
                };
                copy_rings(g.outer_rings(), dst.outer_rings);
                copy_rings(g.hole_rings(), dst.hole_rings);
                out.graphics.push_back(std::move(dst));
            }
            out.removed_graphic_ids.reserve(static_cast<std::size_t>(tb.removed_graphic_ids_size()));
            for (int i = 0; i < tb.removed_graphic_ids_size(); ++i) {
                out.removed_graphic_ids.push_back(tb.removed_graphic_ids(i));
            }
            return WireServerMessage{std::move(out)};
        }
        case PayloadCase::kTimeScaleSync: {
            const auto& ts = env.time_scale_sync();
            return WireServerMessage{WireTimeScaleSync{
                .server_tick = ts.server_tick(),
                .requested_speed = ts.requested_speed(),
                .actual_speed = ts.actual_speed(),
                .is_paused = ts.is_paused(),
            }};
        }
        case PayloadCase::kReplayStatus: {
            const auto& rs = env.replay_status();
            return WireServerMessage{WireReplayStatusAck{
                .accepted = rs.accepted(),
                .reject_reason = rs.reject_reason(),
                .in_replay_mode = rs.in_replay_mode(),
                .replay_tick = rs.replay_tick(),
                .replay_speed = rs.replay_speed(),
                .earliest_available_tick = rs.earliest_available_tick(),
                .latest_available_tick = rs.latest_available_tick(),
            }};
        }
        case PayloadCase::kForkAck: {
            const auto& fa = env.fork_ack();
            WireForkSessionAck out{};
            out.accepted = fa.accepted();
            out.reject_reason = fa.reject_reason();
            out.session_name = fa.session_name();
            out.forked_tick = fa.forked_tick();
            out.quic_addr = fa.quic_addr();
            out.cert_sha256 = fa.cert_sha256();
            out.state_hash.assign(fa.state_hash().begin(), fa.state_hash().end());
            return WireServerMessage{std::move(out)};
        }
        case PayloadCase::kWelcome:
        case PayloadCase::PAYLOAD_NOT_SET:
            return std::nullopt;
    }
    return std::nullopt;
}

} // namespace

// ============================================================================
// `StateFrame` Wire Decoder (`proto/README.md §2`)
// ============================================================================

namespace {

WireStateFrame decode_state_frame_bytes_internal(const std::uint8_t* data, std::size_t len) {
    if (data == nullptr || len < sizeof(StateFrameHeader) || len > kMaxDatagramBytes) {
        throw std::invalid_argument(
            "Invalid StateFrame datagram size: " + std::to_string(len) + " bytes");
    }
    StateFrameHeader hdr{};
    std::memcpy(&hdr, data, sizeof(hdr));
    if (hdr.magic != kStateFrameMagicLe) {
        throw std::runtime_error("StateFrame magic mismatch (expected ASCII 'OURS')");
    }
    if ((hdr.flags & ~0x0003U) != 0U) {
        throw std::runtime_error("StateFrame contains unknown header flag bits");
    }
    if (hdr.record_count > kMaxDatagramRecords) {
        throw std::runtime_error(
            "StateFrame record_count exceeds maximum 20: " + std::to_string(hdr.record_count));
    }
    const std::size_t expected_len =
        sizeof(StateFrameHeader) + static_cast<std::size_t>(hdr.record_count) * 56U;
    if (len != expected_len) {
        throw std::runtime_error(
            "StateFrame byte length mismatch: got " + std::to_string(len) +
            ", expected " + std::to_string(expected_len));
    }

    WireStateFrame out{};
    out.is_cluster = (hdr.flags & 0x0001U) != 0U;
    out.is_replay_frame = (hdr.flags & 0x0002U) != 0U;
    out.tick = hdr.tick;
    out.frame_seq = hdr.frame_seq;

    const std::uint8_t* cursor = data + sizeof(StateFrameHeader);
    if (out.is_cluster) {
        out.clusters.resize(hdr.record_count);
        if (hdr.record_count > 0U) {
            std::memcpy(out.clusters.data(), cursor, static_cast<std::size_t>(hdr.record_count) * 56U);
        }
        for (const auto& c : out.clusters) {
            if (c.org_id == 0U) {
                throw std::runtime_error("ClusterMotionRecord.org_id cannot be 0");
            }
            if (!std::isfinite(c.centroid_x_ecef) || !std::isfinite(c.centroid_y_ecef) ||
                !std::isfinite(c.centroid_z_ecef) || !std::isfinite(c.mean_vel_x) ||
                !std::isfinite(c.mean_vel_y) || !std::isfinite(c.mean_vel_z) ||
                !std::isfinite(c.dispersion_radius_m) || c.dispersion_radius_m < 0.0f) {
                throw std::runtime_error("ClusterMotionRecord contains non-finite or negative spatial value");
            }
            if ((c.packed_summary >> 15U) != 0U) {
                throw std::runtime_error("ClusterMotionRecord.packed_summary contains non-zero reserved bits");
            }
            const std::uint32_t echelon_bits = (c.packed_summary >> 8U) & 0x0FU;
            const std::uint32_t info_bits = (c.packed_summary >> 12U) & 0x07U;
            if (echelon_bits > 10U || info_bits > 6U) {
                throw std::runtime_error("ClusterMotionRecord.packed_summary contains out-of-range enum bits");
            }
        }
    } else {
        out.units.resize(hdr.record_count);
        if (hdr.record_count > 0U) {
            std::memcpy(out.units.data(), cursor, static_cast<std::size_t>(hdr.record_count) * 56U);
        }
        for (const auto& u : out.units) {
            if (u.track_or_entity_id == 0U) {
                throw std::runtime_error("UnitMotionRecord.track_or_entity_id cannot be 0");
            }
            if (!std::isfinite(u.pos_x_ecef) || !std::isfinite(u.pos_y_ecef) || !std::isfinite(u.pos_z_ecef) ||
                !std::isfinite(u.vel_x) || !std::isfinite(u.vel_y) || !std::isfinite(u.vel_z)) {
                throw std::runtime_error("UnitMotionRecord contains non-finite position or velocity");
            }
            const std::int64_t qn2 =
                static_cast<std::int64_t>(u.ori_quat_i16[0]) * u.ori_quat_i16[0] +
                static_cast<std::int64_t>(u.ori_quat_i16[1]) * u.ori_quat_i16[1] +
                static_cast<std::int64_t>(u.ori_quat_i16[2]) * u.ori_quat_i16[2] +
                static_cast<std::int64_t>(u.ori_quat_i16[3]) * u.ori_quat_i16[3];
            if (qn2 == 0) {
                throw std::runtime_error("UnitMotionRecord.ori_quat_i16 is degenerate zero quaternion");
            }
            if ((u.packed_status >> 24U) != 0U) {
                throw std::runtime_error("UnitMotionRecord.packed_status contains non-zero reserved bits 24..31");
            }
            const std::uint32_t mode_bits = (u.packed_status >> 10U) & 0x07U;
            const std::uint32_t info_bits = (u.packed_status >> 13U) & 0x07U;
            if (mode_bits > 4U || info_bits > 6U) {
                throw std::runtime_error("UnitMotionRecord.packed_status contains out-of-range enum bits");
            }
        }
    }
    return out;
}

} // namespace

AbiStatus decode_state_frame_bytes_abi(
    const std::uint8_t* data,
    std::size_t len,
    WireStateFrame& out_frame,
    std::string& out_error) noexcept {
    return run_abi_boundary(out_error, [&]() {
        out_frame = decode_state_frame_bytes_internal(data, len);
    });
}

// ============================================================================
// `EmbeddedServerProcess` Implementation (`our-server --local-mode`)
// ============================================================================

struct EmbeddedServerProcess::Impl {
    pid_t pid = -1;
    int stdout_fd = -1;
    int stderr_fd = -1;
    std::thread pipe_drain_thread;
    mutable std::atomic<bool> reaped{false};

    ~Impl() {
        shutdown();
    }

    void close_pipes() noexcept {
        if (stdout_fd >= 0) {
            (void)::close(stdout_fd);
            stdout_fd = -1;
        }
        if (stderr_fd >= 0) {
            (void)::close(stderr_fd);
            stderr_fd = -1;
        }
    }

    void shutdown() noexcept {
        if (pid > 0 && !reaped.load(std::memory_order_acquire)) {
            (void)::kill(pid, SIGTERM);
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
            int status = 0;
            bool exited = false;
            while (std::chrono::steady_clock::now() < deadline) {
                const pid_t w = ::waitpid(pid, &status, WNOHANG);
                if (w == pid || (w < 0 && errno == ECHILD)) {
                    exited = true;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            if (!exited) {
                (void)::kill(pid, SIGKILL);
                (void)::waitpid(pid, &status, 0);
            }
            reaped.store(true, std::memory_order_release);
        }
        if (pipe_drain_thread.joinable()) {
            pipe_drain_thread.join();
        }
        close_pipes();
        pid = -1;
    }
};

EmbeddedServerProcess::EmbeddedServerProcess(std::unique_ptr<Impl> impl, ServerReadyBanner banner) noexcept
    : impl_(std::move(impl))
    , banner_(std::move(banner)) {}

EmbeddedServerProcess::~EmbeddedServerProcess() = default;

EmbeddedServerProcess::EmbeddedServerProcess(EmbeddedServerProcess&& other) noexcept = default;
EmbeddedServerProcess& EmbeddedServerProcess::operator=(EmbeddedServerProcess&& other) noexcept = default;

bool EmbeddedServerProcess::is_running() const noexcept {
    if (!impl_ || impl_->pid <= 0 || impl_->reaped.load(std::memory_order_acquire)) {
        return false;
    }
    int status = 0;
    const pid_t w = ::waitpid(impl_->pid, &status, WNOHANG);
    if (w == 0) {
        return true;
    }
    impl_->reaped.store(true, std::memory_order_release);
    return false;
}

void EmbeddedServerProcess::shutdown() noexcept {
    if (impl_) {
        impl_->shutdown();
    }
}

AbiStatus EmbeddedServerProcess::spawn_local_abi(
    const std::filesystem::path& server_bin_path,
    const std::optional<std::filesystem::path>& scenario_path,
    std::unique_ptr<EmbeddedServerProcess>& out_proc,
    std::string& out_error) noexcept {
    return run_abi_boundary(out_error, [&]() {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(server_bin_path, ec)) {
        throw std::invalid_argument(
            "our-server binary not found at '" + server_bin_path.string() +
            "'; build it first with `cargo build -p our-session-net --bin our-server`");
    }
    if (scenario_path.has_value() && !std::filesystem::is_regular_file(*scenario_path, ec)) {
        throw std::invalid_argument(
            "scenario manifest not found at '" + scenario_path->string() + "'");
    }

    int out_pipe[2] = {-1, -1};
    int err_pipe[2] = {-1, -1};
    if (::pipe(out_pipe) != 0) {
        throw std::runtime_error("pipe(stdout) failed for our-server child process");
    }
    if (::pipe(err_pipe) != 0) {
        (void)::close(out_pipe[0]);
        (void)::close(out_pipe[1]);
        throw std::runtime_error("pipe(stderr) failed for our-server child process");
    }

    std::vector<std::string> arg_strings;
    arg_strings.push_back(server_bin_path.string());
    arg_strings.push_back("--local-mode");
    arg_strings.push_back("--bind");
    arg_strings.push_back("127.0.0.1:0");
    arg_strings.push_back("--metrics-bind");
    arg_strings.push_back("127.0.0.1:0");
    if (scenario_path.has_value()) {
        arg_strings.push_back("--scenario");
        arg_strings.push_back(scenario_path->string());
    }

    std::vector<char*> argv_ptrs;
    argv_ptrs.reserve(arg_strings.size() + 1U);
    for (auto& s : arg_strings) {
        argv_ptrs.push_back(s.data());
    }
    argv_ptrs.push_back(nullptr);

    const pid_t child = ::fork();
    if (child < 0) {
        (void)::close(out_pipe[0]);
        (void)::close(out_pipe[1]);
        (void)::close(err_pipe[0]);
        (void)::close(err_pipe[1]);
        throw std::runtime_error("fork() failed while launching our-server");
    }

    if (child == 0) {
        const int devnull = ::open("/dev/null", O_RDONLY);
        if (devnull >= 0) {
            (void)::dup2(devnull, STDIN_FILENO);
            if (devnull > STDERR_FILENO) {
                (void)::close(devnull);
            }
        }
        (void)::dup2(out_pipe[1], STDOUT_FILENO);
        (void)::dup2(err_pipe[1], STDERR_FILENO);
        (void)::close(out_pipe[0]);
        (void)::close(out_pipe[1]);
        (void)::close(err_pipe[0]);
        (void)::close(err_pipe[1]);
        ::execv(server_bin_path.c_str(), argv_ptrs.data());
        ::_exit(127);
    }

    (void)::close(out_pipe[1]);
    (void)::close(err_pipe[1]);
    set_fd_nonblocking_cloexec(out_pipe[0]);
    set_fd_nonblocking_cloexec(err_pipe[0]);

    auto impl = std::make_unique<Impl>();
    impl->pid = child;
    impl->stdout_fd = out_pipe[0];
    impl->stderr_fd = err_pipe[0];

    std::string stdout_acc;
    std::string stderr_acc;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);

    while (stdout_acc.find('\n') == std::string::npos) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            impl->shutdown();
            throw std::runtime_error("Timed out waiting 10s for our-server ServerReadyInfo JSON banner");
        }
        const auto rem_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());

        pollfd pfds[2]{};
        pfds[0].fd = impl->stdout_fd;
        pfds[0].events = POLLIN;
        pfds[1].fd = impl->stderr_fd;
        pfds[1].events = POLLIN;

        const int prc = ::poll(pfds, 2, std::min(rem_ms, 100));
        if (prc < 0 && errno != EINTR) {
            impl->shutdown();
            throw std::runtime_error("poll() failed waiting for our-server readiness banner");
        }

        char buf[1024];
        bool stdout_hup = false;
        if ((pfds[0].revents & (POLLIN | POLLHUP)) != 0) {
            for (;;) {
                const ssize_t n = ::read(impl->stdout_fd, buf, sizeof(buf));
                if (n > 0) {
                    stdout_acc.append(buf, static_cast<std::size_t>(n));
                } else if (n == 0) {
                    stdout_hup = true;
                    break;
                } else {
                    break;
                }
            }
        }
        if ((pfds[1].revents & (POLLIN | POLLHUP)) != 0) {
            for (;;) {
                const ssize_t n = ::read(impl->stderr_fd, buf, sizeof(buf));
                if (n > 0) {
                    stderr_acc.append(buf, static_cast<std::size_t>(n));
                } else {
                    break;
                }
            }
        }
        if (stdout_hup && stdout_acc.find('\n') == std::string::npos) {
            impl->shutdown();
            throw std::runtime_error(
                "our-server exited before emitting ServerReadyInfo JSON. stderr: " + stderr_acc);
        }
    }

    const std::size_t nl = stdout_acc.find('\n');
    std::string line = stdout_acc.substr(0U, nl);
    if (!line.empty() && line.back() == '\r') {
        line.pop_back();
    }

    const std::string status = extract_json_string_field(line, "status");
    if (status != "ready") {
        impl->shutdown();
        throw std::runtime_error("our-server reported unexpected readiness status: " + status);
    }
    const std::string quic_addr_s = extract_json_string_field(line, "quic_addr");
    const auto [host, port] = split_host_port(quic_addr_s);
    const std::string metrics_addr_s = extract_json_string_field(line, "metrics_addr");
    const std::string cert_hex = extract_json_string_field(line, "cert_sha256");
    const std::string scen_hex = extract_json_string_field(line, "scenario_hash");
    (void)parse_sha256_hex_strict(cert_hex, "ServerReadyInfo.cert_sha256");

    // Keep child pipes drained until child termination so `eprintln!` logs never stall `our-server`.
    const int drain_out_fd = impl->stdout_fd;
    const int drain_err_fd = impl->stderr_fd;
    impl->pipe_drain_thread = std::thread([drain_out_fd, drain_err_fd]() {
        bool out_open = true;
        bool err_open = true;
        char sink[1024];
        while (out_open || err_open) {
            pollfd fds[2]{};
            nfds_t nfds = 0;
            int out_idx = -1;
            int err_idx = -1;
            if (out_open) {
                out_idx = static_cast<int>(nfds);
                fds[nfds++] = pollfd{drain_out_fd, POLLIN, 0};
            }
            if (err_open) {
                err_idx = static_cast<int>(nfds);
                fds[nfds++] = pollfd{drain_err_fd, POLLIN, 0};
            }
            const int rc = ::poll(fds, nfds, 250);
            if (rc < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            if (out_idx >= 0 && (fds[out_idx].revents & (POLLIN | POLLHUP | POLLERR)) != 0) {
                const ssize_t n = ::read(drain_out_fd, sink, sizeof(sink));
                if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                    out_open = false;
                }
            }
            if (err_idx >= 0 && (fds[err_idx].revents & (POLLIN | POLLHUP | POLLERR)) != 0) {
                const ssize_t n = ::read(drain_err_fd, sink, sizeof(sink));
                if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                    err_open = false;
                }
            }
        }
    });

    ServerReadyBanner banner{
        .host = host,
        .quic_port = port,
        .metrics_addr = metrics_addr_s,
        .cert_sha256_hex = cert_hex,
        .scenario_hash_hex = scen_hex,
    };
    out_proc.reset(new EmbeddedServerProcess(std::move(impl), std::move(banner)));
    });
}

// ============================================================================
// `QuicSessionBridge::Impl` (`C_NET` Dual-Channel `ngtcp2` + `OpenSSL 3` Engine)
// ============================================================================

struct QuicSessionBridge::Impl {
    struct TxChunk {
        std::uint64_t stream_offset = 0;
        std::vector<std::uint8_t> bytes;
    };

    QuicConnectOptions options{};
    std::optional<EmbeddedServerProcess> owned_local_server;

    bool use_pinned_sha256 = false;
    std::array<std::uint8_t, 32> expected_cert_sha256{};

    int udp_fd = -1;
    int wake_pipe[2] = {-1, -1};
    sockaddr_storage local_addr{};
    socklen_t local_addrlen = 0;
    sockaddr_storage remote_addr{};
    socklen_t remote_addrlen = 0;

    SSL_CTX* ssl_ctx = nullptr;
    SSL* ssl = nullptr;
    ngtcp2_crypto_ossl_ctx* ossl_ctx = nullptr;
    ngtcp2_conn* conn = nullptr;
    ngtcp2_crypto_conn_ref conn_ref{};

    std::int64_t control_stream_id = -1;
    bool hello_queued = false;
    std::deque<TxChunk> tx_chunks;
    std::uint64_t tx_enqueued_end = 0;
    std::uint64_t tx_sent_offset = 0;

    std::vector<std::uint8_t> rx_stream_buf;
    std::size_t rx_stream_read_pos = 0;

    // Cross-thread synchronization (`C_RENDER <-> C_NET`)
    mutable std::mutex outbound_mutex;
    std::deque<std::vector<std::uint8_t>> pending_outbound_frames;
    std::atomic<std::uint64_t> next_client_seq{1};

    mutable std::mutex inbound_mutex;
    std::condition_variable handshake_cv;
    bool handshake_finished = false;
    bool handshake_succeeded = false;
    std::string fatal_error;
    std::string tls_verify_error;
    WireServerWelcome welcome_data{};

    std::deque<WireServerMessage> inbound_stream_msgs;
    std::deque<WireStateFrame> inbound_state_frames;

    bool has_last_live_seq = false;
    std::uint32_t last_live_seq = 0;
    bool has_last_replay_seq = false;
    std::uint32_t last_replay_seq = 0;

    std::atomic<bool> stop_requested{false};
    std::atomic<bool> connected_flag{false};
    std::atomic<std::uint64_t> stream_msgs_count{0};
    std::atomic<std::uint64_t> datagrams_count{0};
    std::atomic<std::uint64_t> stale_dgrams_dropped{0};
    std::atomic<std::uint64_t> overflow_dgrams_dropped{0};
    std::atomic<std::uint64_t> commands_sent_count{0};

    std::thread net_thread;

    ~Impl() {
        close();
    }

    void wake_net_thread() noexcept {
        if (wake_pipe[1] >= 0) {
            const std::uint8_t byte = 1U;
            const ssize_t ignored = ::write(wake_pipe[1], &byte, 1U);
            (void)ignored;
        }
    }

    void record_fatal_error(std::string msg) {
        std::lock_guard<std::mutex> lock(inbound_mutex);
        if (!tls_verify_error.empty() && msg.find(tls_verify_error) == std::string::npos) {
            msg = tls_verify_error + " (" + msg + ")";
        }
        if (fatal_error.empty()) {
            fatal_error = std::move(msg);
        }
        connected_flag.store(false, std::memory_order_release);
        if (!handshake_finished) {
            handshake_finished = true;
            handshake_succeeded = false;
            handshake_cv.notify_all();
        }
    }

    // --- OpenSSL 3 Pinned SHA-256 Certificate Verifier Callback ---
    static int verify_pinned_cert_cb(X509_STORE_CTX* x509_ctx, void* arg) noexcept {
        auto* self = static_cast<Impl*>(arg);
        X509* leaf = X509_STORE_CTX_get0_cert(x509_ctx);
        if (leaf == nullptr) {
            if (STACK_OF(X509)* chain = X509_STORE_CTX_get0_untrusted(x509_ctx);
                chain != nullptr && sk_X509_num(chain) > 0) {
                leaf = sk_X509_value(chain, 0);
            }
        }
        if (leaf == nullptr) {
            self->tls_verify_error = "TLS peer presented no leaf certificate";
            X509_STORE_CTX_set_error(x509_ctx, X509_V_ERR_CERT_UNTRUSTED);
            return 0;
        }

        unsigned char* der_buf = nullptr;
        const int der_len = i2d_X509(leaf, &der_buf);
        if (der_len <= 0 || der_buf == nullptr) {
            self->tls_verify_error = "Failed to DER-encode server X509 certificate";
            X509_STORE_CTX_set_error(x509_ctx, X509_V_ERR_APPLICATION_VERIFICATION);
            return 0;
        }

        unsigned char actual_sha256[32]{};
        unsigned int md_len = 0;
        const int md_ok = EVP_Digest(
            der_buf,
            static_cast<std::size_t>(der_len),
            actual_sha256,
            &md_len,
            EVP_sha256(),
            nullptr);
        OPENSSL_free(der_buf);

        if (md_ok != 1 || md_len != 32U ||
            CRYPTO_memcmp(actual_sha256, self->expected_cert_sha256.data(), 32U) != 0) {
            self->tls_verify_error = "server certificate SHA-256 fingerprint mismatch";
            X509_STORE_CTX_set_error(x509_ctx, X509_V_ERR_APPLICATION_VERIFICATION);
            return 0;
        }
        return 1;
    }

    // --- `ngtcp2` Static C Callbacks ---
    static ngtcp2_conn* get_ngtcp2_conn_cb(ngtcp2_crypto_conn_ref* ref) noexcept {
        return static_cast<Impl*>(ref->user_data)->conn;
    }

    static void rand_cb(std::uint8_t* dest, std::size_t destlen, const ngtcp2_rand_ctx* /*ctx*/) noexcept {
        if (destlen > 0U) {
            (void)RAND_bytes(dest, static_cast<int>(destlen));
        }
    }

    static int get_new_connection_id2_cb(
        ngtcp2_conn* /*conn*/,
        ngtcp2_cid* cid,
        ngtcp2_stateless_reset_token* token,
        std::size_t cidlen,
        void* /*user_data*/) noexcept {
        if (RAND_bytes(cid->data, static_cast<int>(cidlen)) != 1) {
            return NGTCP2_ERR_CALLBACK_FAILURE;
        }
        cid->datalen = cidlen;
        if (RAND_bytes(token->data, NGTCP2_STATELESS_RESET_TOKENLEN) != 1) {
            return NGTCP2_ERR_CALLBACK_FAILURE;
        }
        return 0;
    }

    static int handshake_completed_cb(ngtcp2_conn* /*conn*/, void* user_data) noexcept {
        auto* self = static_cast<Impl*>(user_data);
        return self->try_open_control_stream_and_queue_hello();
    }

    static int extend_max_local_streams_bidi_cb(
        ngtcp2_conn* /*conn*/,
        std::uint64_t /*max_streams*/,
        void* user_data) noexcept {
        auto* self = static_cast<Impl*>(user_data);
        return self->try_open_control_stream_and_queue_hello();
    }

    static int acked_stream_data_offset_cb(
        ngtcp2_conn* /*conn*/,
        std::int64_t stream_id,
        std::uint64_t offset,
        std::uint64_t datalen,
        void* user_data,
        void* /*stream_user_data*/) noexcept {
        auto* self = static_cast<Impl*>(user_data);
        if (stream_id != self->control_stream_id) {
            return 0;
        }
        const std::uint64_t acked_end = offset + datalen;
        while (!self->tx_chunks.empty()) {
            const auto& front = self->tx_chunks.front();
            if (front.stream_offset + front.bytes.size() <= acked_end) {
                self->tx_chunks.pop_front();
            } else {
                break;
            }
        }
        return 0;
    }

    static int recv_stream_data_cb(
        ngtcp2_conn* conn,
        std::uint32_t /*flags*/,
        std::int64_t stream_id,
        std::uint64_t /*offset*/,
        const std::uint8_t* data,
        std::size_t datalen,
        void* user_data,
        void* /*stream_user_data*/) noexcept {
        auto* self = static_cast<Impl*>(user_data);
        if (datalen > 0U) {
            (void)ngtcp2_conn_extend_max_stream_offset(conn, stream_id, datalen);
            ngtcp2_conn_extend_max_offset(conn, datalen);
        }
        if (stream_id != self->control_stream_id || datalen == 0U) {
            return 0;
        }
        try {
            self->on_control_stream_bytes(data, datalen);
            return 0;
        } catch (const std::exception& ex) {
            self->record_fatal_error(ex.what());
            return NGTCP2_ERR_CALLBACK_FAILURE;
        }
    }

    static int stream_close2_cb(
        ngtcp2_conn* /*conn*/,
        std::uint32_t /*flags*/,
        std::int64_t stream_id,
        std::uint64_t /*rx_app_err*/,
        std::uint64_t /*tx_app_err*/,
        void* user_data,
        void* /*stream_user_data*/) noexcept {
        auto* self = static_cast<Impl*>(user_data);
        if (stream_id == self->control_stream_id) {
            self->record_fatal_error("QUIC control stream closed by server");
        }
        return 0;
    }

    static int stream_reset_cb(
        ngtcp2_conn* /*conn*/,
        std::int64_t stream_id,
        std::uint64_t /*final_size*/,
        std::uint64_t app_error_code,
        void* user_data,
        void* /*stream_user_data*/) noexcept {
        auto* self = static_cast<Impl*>(user_data);
        if (stream_id == self->control_stream_id) {
            self->record_fatal_error(
                "QUIC control stream reset by server (code=" + std::to_string(app_error_code) + ")");
        }
        return 0;
    }

    static int recv_datagram_cb(
        ngtcp2_conn* /*conn*/,
        std::uint32_t /*flags*/,
        const std::uint8_t* data,
        std::size_t datalen,
        void* user_data) noexcept {
        auto* self = static_cast<Impl*>(user_data);
        try {
            WireStateFrame frame = decode_state_frame_bytes_internal(data, datalen);
            if (frame.is_replay_frame) {
                if (self->has_last_replay_seq && frame.frame_seq <= self->last_replay_seq) {
                    self->stale_dgrams_dropped.fetch_add(1, std::memory_order_relaxed);
                    return 0;
                }
                self->has_last_replay_seq = true;
                self->last_replay_seq = frame.frame_seq;
            } else {
                if (self->has_last_live_seq && frame.frame_seq <= self->last_live_seq) {
                    self->stale_dgrams_dropped.fetch_add(1, std::memory_order_relaxed);
                    return 0;
                }
                self->has_last_live_seq = true;
                self->last_live_seq = frame.frame_seq;
            }

            {
                std::lock_guard<std::mutex> lock(self->inbound_mutex);
                if (self->inbound_state_frames.size() >= kMaxInboundDatagramQueue) {
                    self->inbound_state_frames.pop_front();
                    self->overflow_dgrams_dropped.fetch_add(1, std::memory_order_relaxed);
                }
                self->inbound_state_frames.push_back(std::move(frame));
            }
            self->datagrams_count.fetch_add(1, std::memory_order_relaxed);
            return 0;
        } catch (const std::exception& ex) {
            self->record_fatal_error(std::string("Malformed StateFrame datagram: ") + ex.what());
            return NGTCP2_ERR_CALLBACK_FAILURE;
        }
    }

    void append_tx_frame_on_net_thread(std::vector<std::uint8_t>&& framed) {
        if (framed.empty()) {
            return;
        }
        const std::size_t n = framed.size();
        tx_chunks.push_back(TxChunk{
            .stream_offset = tx_enqueued_end,
            .bytes = std::move(framed),
        });
        tx_enqueued_end += static_cast<std::uint64_t>(n);
    }

    int try_open_control_stream_and_queue_hello() noexcept {
        if (hello_queued || conn == nullptr) {
            return 0;
        }
        if (ngtcp2_conn_get_handshake_completed2(conn) == 0 ||
            ngtcp2_conn_get_streams_bidi_left2(conn) == 0U) {
            return 0;
        }
        if (ngtcp2_conn_open_bidi_stream(conn, &control_stream_id, nullptr) != 0) {
            record_fatal_error("ngtcp2_conn_open_bidi_stream failed");
            return NGTCP2_ERR_CALLBACK_FAILURE;
        }

        try {
            our::wire::v1::ClientEnvelope hello_env;
            auto* h = hello_env.mutable_hello();
            h->set_protocol_version(options.protocol_version_override);
            h->set_client_id(options.client_id);
            h->set_auth_token(options.auth_token);
            h->set_is_agent_client(false);
            h->set_agent_role(our::wire::v1::CONTROL_MODE_UNSPECIFIED);

            append_tx_frame_on_net_thread(frame_client_envelope(hello_env));
            hello_queued = true;
            return 0;
        } catch (const std::exception& ex) {
            record_fatal_error(ex.what());
            return NGTCP2_ERR_CALLBACK_FAILURE;
        }
    }

    void on_control_stream_bytes(const std::uint8_t* data, std::size_t len) {
        rx_stream_buf.insert(rx_stream_buf.end(), data, data + len);

        while (rx_stream_buf.size() - rx_stream_read_pos >= 4U) {
            const std::uint8_t* p = rx_stream_buf.data() + rx_stream_read_pos;
            const std::uint32_t body_len =
                static_cast<std::uint32_t>(p[0]) |
                (static_cast<std::uint32_t>(p[1]) << 8U) |
                (static_cast<std::uint32_t>(p[2]) << 16U) |
                (static_cast<std::uint32_t>(p[3]) << 24U);

            if (body_len > kMaxControlFrameBytes) {
                throw std::runtime_error(
                    "Inbound ServerEnvelope frame exceeds 16 MiB: " + std::to_string(body_len));
            }
            if (rx_stream_buf.size() - rx_stream_read_pos < 4U + static_cast<std::size_t>(body_len)) {
                break;
            }

            our::wire::v1::ServerEnvelope env;
            if (!env.ParseFromArray(p + 4U, static_cast<int>(body_len))) {
                throw std::runtime_error("Failed to decode Protobuf ServerEnvelope from QUIC control stream");
            }
            rx_stream_read_pos += 4U + static_cast<std::size_t>(body_len);

            std::lock_guard<std::mutex> lock(inbound_mutex);
            if (!handshake_finished) {
                if (!env.has_welcome()) {
                    fatal_error = "First message on QUIC control stream was not ServerWelcome";
                    handshake_finished = true;
                    handshake_succeeded = false;
                    handshake_cv.notify_all();
                    throw std::runtime_error(fatal_error);
                }
                welcome_data = convert_welcome_pb(env.welcome());
                handshake_finished = true;
                if (!welcome_data.accepted) {
                    handshake_succeeded = false;
                    fatal_error = "ServerWelcome rejected handshake: " + welcome_data.reject_reason;
                    handshake_cv.notify_all();
                    throw std::runtime_error(fatal_error);
                }
                handshake_succeeded = true;
                connected_flag.store(true, std::memory_order_release);
                handshake_cv.notify_all();
            } else {
                if (auto converted = convert_server_envelope_pb(env); converted.has_value()) {
                    inbound_stream_msgs.push_back(std::move(*converted));
                    stream_msgs_count.fetch_add(1, std::memory_order_relaxed);
                }
            }
        }

        // Compact consumed prefix periodically without O(N) shifting on every small chunk.
        if (rx_stream_read_pos > 0U &&
            (rx_stream_read_pos == rx_stream_buf.size() || rx_stream_read_pos >= 65536U)) {
            rx_stream_buf.erase(
                rx_stream_buf.begin(),
                rx_stream_buf.begin() + static_cast<std::ptrdiff_t>(rx_stream_read_pos));
            rx_stream_read_pos = 0U;
        }
    }

    void drain_outbound_queue_on_net_thread() {
        if (!hello_queued) {
            return;
        }
        std::deque<std::vector<std::uint8_t>> batch;
        {
            std::lock_guard<std::mutex> lock(outbound_mutex);
            batch.swap(pending_outbound_frames);
        }
        for (auto& framed : batch) {
            append_tx_frame_on_net_thread(std::move(framed));
        }
    }

    bool flush_quic_egress() {
        if (conn == nullptr || udp_fd < 0) {
            return false;
        }
        drain_outbound_queue_on_net_thread();

        std::array<std::uint8_t, 1500> pkt_buf{};
        const ngtcp2_tstamp ts = monotonic_now_ns();

        for (int burst = 0; burst < 64; ++burst) {
            const TxChunk* active_chunk = nullptr;
            std::size_t chunk_rel = 0;
            if (control_stream_id >= 0) {
                for (const auto& ch : tx_chunks) {
                    const std::uint64_t ch_end = ch.stream_offset + ch.bytes.size();
                    if (ch_end > tx_sent_offset) {
                        active_chunk = &ch;
                        chunk_rel = static_cast<std::size_t>(tx_sent_offset - ch.stream_offset);
                        break;
                    }
                }
            }

            ngtcp2_path_storage ps{};
            ngtcp2_path_storage_zero(&ps);
            ngtcp2_pkt_info pi{};
            ngtcp2_ssize stream_written = -1;

            const std::int64_t sid = (active_chunk != nullptr) ? control_stream_id : -1;
            const std::uint8_t* sdata =
                (active_chunk != nullptr) ? (active_chunk->bytes.data() + chunk_rel) : nullptr;
            const std::size_t slen =
                (active_chunk != nullptr) ? (active_chunk->bytes.size() - chunk_rel) : 0U;

            ngtcp2_ssize pkt_len = ngtcp2_conn_write_stream(
                conn,
                &ps.path,
                &pi,
                pkt_buf.data(),
                pkt_buf.size(),
                &stream_written,
                NGTCP2_WRITE_STREAM_FLAG_NONE,
                sid,
                sdata,
                slen,
                ts);

            if (stream_written > 0) {
                tx_sent_offset += static_cast<std::uint64_t>(stream_written);
            }

            if (pkt_len == NGTCP2_ERR_STREAM_DATA_BLOCKED && sid >= 0) {
                // Stream flow-control temporarily full; still allow non-stream ACKs/control frames out.
                pkt_len = ngtcp2_conn_write_stream(
                    conn,
                    &ps.path,
                    &pi,
                    pkt_buf.data(),
                    pkt_buf.size(),
                    nullptr,
                    NGTCP2_WRITE_STREAM_FLAG_NONE,
                    -1,
                    nullptr,
                    0U,
                    ts);
            }

            if (pkt_len == 0) {
                break;
            }
            if (pkt_len < 0) {
                record_fatal_error(
                    std::string("ngtcp2_conn_write_stream error: ") + ngtcp2_strerror(static_cast<int>(pkt_len)));
                return false;
            }

            const ssize_t sent = ::send(udp_fd, pkt_buf.data(), static_cast<std::size_t>(pkt_len), 0);
            if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                break;
            }
            if (sent < 0 && errno != EINTR) {
                record_fatal_error("UDP send() failed on QUIC socket");
                return false;
            }
        }

        ngtcp2_conn_update_pkt_tx_time(conn, ts);
        return true;
    }

    bool read_quic_ingress() {
        std::array<std::uint8_t, 65536> buf{};
        ngtcp2_path path{};
        path.local.addr = reinterpret_cast<ngtcp2_sockaddr*>(&local_addr);
        path.local.addrlen = local_addrlen;
        path.remote.addr = reinterpret_cast<ngtcp2_sockaddr*>(&remote_addr);
        path.remote.addrlen = remote_addrlen;
        ngtcp2_pkt_info pi{};

        for (int i = 0; i < 64; ++i) {
            const ssize_t nread = ::recv(udp_fd, buf.data(), buf.size(), 0);
            if (nread < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                    return true;
                }
                record_fatal_error("UDP recv() failed (connection refused or peer unreachable)");
                return false;
            }
            if (nread == 0) {
                return true;
            }

            const int rv = ngtcp2_conn_read_pkt(
                conn,
                &path,
                &pi,
                buf.data(),
                static_cast<std::size_t>(nread),
                monotonic_now_ns());
            if (rv != 0) {
                if (rv == NGTCP2_ERR_DRAINING || rv == NGTCP2_ERR_CLOSING) {
                    record_fatal_error("QUIC connection closed by server");
                } else {
                    record_fatal_error(std::string("ngtcp2_conn_read_pkt failed: ") + ngtcp2_strerror(rv));
                }
                return false;
            }
            (void)try_open_control_stream_and_queue_hello();
        }
        return true;
    }

    void send_connection_close_best_effort() noexcept {
        if (conn == nullptr || udp_fd < 0) {
            return;
        }
        if (ngtcp2_conn_in_closing_period2(conn) != 0 || ngtcp2_conn_in_draining_period2(conn) != 0) {
            return;
        }
        std::array<std::uint8_t, 1280> pkt{};
        ngtcp2_path_storage ps{};
        ngtcp2_path_storage_zero(&ps);
        ngtcp2_pkt_info pi{};
        ngtcp2_ccerr ccerr{};
        ngtcp2_ccerr_default(&ccerr);
        const ngtcp2_ssize n = ngtcp2_conn_write_connection_close(
            conn,
            &ps.path,
            &pi,
            pkt.data(),
            pkt.size(),
            &ccerr,
            monotonic_now_ns());
        if (n > 0) {
            (void)::send(udp_fd, pkt.data(), static_cast<std::size_t>(n), 0);
        }
    }

    void run_net_loop() {
        if (!flush_quic_egress()) {
            return;
        }

        while (!stop_requested.load(std::memory_order_acquire)) {
            if (owned_local_server.has_value() && !owned_local_server->is_running()) {
                record_fatal_error("Local our-server child process terminated unexpectedly");
                break;
            }
            const ngtcp2_tstamp now = monotonic_now_ns();
            const ngtcp2_tstamp expiry = ngtcp2_conn_get_expiry2(conn);
            if (expiry <= now) {
                const int erv = ngtcp2_conn_handle_expiry(conn, now);
                if (erv != 0) {
                    record_fatal_error(std::string("QUIC timer expiry error: ") + ngtcp2_strerror(erv));
                    break;
                }
                if (!flush_quic_egress()) {
                    break;
                }
                continue;
            }

            int timeout_ms = 50;
            if (expiry != UINT64_MAX) {
                const std::uint64_t delta_ns = expiry - now;
                const std::uint64_t delta_ms = (delta_ns + 999999ULL) / 1000000ULL;
                timeout_ms = static_cast<int>(std::min<std::uint64_t>(delta_ms, 50ULL));
            }

            pollfd pfds[2]{};
            pfds[0].fd = udp_fd;
            pfds[0].events = POLLIN;
            pfds[1].fd = wake_pipe[0];
            pfds[1].events = POLLIN;

            const int prc = ::poll(pfds, 2, timeout_ms);
            if (prc < 0) {
                if (errno == EINTR) {
                    continue;
                }
                record_fatal_error("poll() failed in C_NET loop");
                break;
            }

            if ((pfds[1].revents & POLLIN) != 0) {
                char drain[64];
                while (::read(wake_pipe[0], drain, sizeof(drain)) > 0) {}
            }
            if (stop_requested.load(std::memory_order_acquire)) {
                break;
            }
            if ((pfds[0].revents & (POLLIN | POLLERR | POLLHUP)) != 0) {
                if (!read_quic_ingress()) {
                    break;
                }
            }
            if (!flush_quic_egress()) {
                break;
            }
        }

        send_connection_close_best_effort();
        connected_flag.store(false, std::memory_order_release);
    }

    void init_socket_and_quic() {
        ensure_ossl_quic_backend_initialized();

        const bool has_pin = !options.cert_sha256_hex.empty();
        const bool has_ca = !options.ca_pem_path.empty();
        if (has_pin == has_ca) {
            throw std::invalid_argument(
                "QuicConnectOptions requires exactly one of cert_sha256_hex or ca_pem_path (insecure TLS forbidden)");
        }
        if (options.client_id.empty()) {
            throw std::invalid_argument("QuicConnectOptions.client_id must be non-empty");
        }
        if (options.port == 0U) {
            throw std::invalid_argument("QuicConnectOptions.port must be non-zero");
        }

        if (has_pin) {
            use_pinned_sha256 = true;
            expected_cert_sha256 =
                parse_sha256_hex_strict(options.cert_sha256_hex, "QuicConnectOptions.cert_sha256_hex");
        } else {
            std::error_code ec;
            if (!std::filesystem::is_regular_file(options.ca_pem_path, ec)) {
                throw std::invalid_argument(
                    "QuicConnectOptions.ca_pem_path does not exist: " + options.ca_pem_path.string());
            }
        }

        if (::pipe(wake_pipe) != 0) {
            throw std::runtime_error("pipe() failed for QuicSessionBridge wakeup channel");
        }
        set_fd_nonblocking_cloexec(wake_pipe[0]);
        set_fd_nonblocking_cloexec(wake_pipe[1]);

        addrinfo hints{};
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_DGRAM;
        hints.ai_protocol = IPPROTO_UDP;

        const std::string port_str = std::to_string(options.port);
        addrinfo* res = nullptr;
        const int gai_rc = ::getaddrinfo(options.host.c_str(), port_str.c_str(), &hints, &res);
        if (gai_rc != 0 || res == nullptr) {
            throw std::runtime_error(
                "getaddrinfo failed for " + options.host + ":" + port_str + " (" + gai_strerror(gai_rc) + ")");
        }

        for (addrinfo* rp = res; rp != nullptr; rp = rp->ai_next) {
            const int fd = ::socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
            if (fd < 0) {
                continue;
            }
            if (::connect(fd, rp->ai_addr, rp->ai_addrlen) == 0) {
                udp_fd = fd;
                std::memcpy(&remote_addr, rp->ai_addr, rp->ai_addrlen);
                remote_addrlen = static_cast<socklen_t>(rp->ai_addrlen);
                break;
            }
            (void)::close(fd);
        }
        ::freeaddrinfo(res);

        if (udp_fd < 0) {
            throw std::runtime_error("Failed to open/connect UDP socket to " + options.host + ":" + port_str);
        }
        set_fd_nonblocking_cloexec(udp_fd);

        const int rcvbuf = 2 * 1024 * 1024;
        (void)::setsockopt(udp_fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

        local_addrlen = sizeof(local_addr);
        if (::getsockname(udp_fd, reinterpret_cast<sockaddr*>(&local_addr), &local_addrlen) != 0) {
            throw std::runtime_error("getsockname() failed on QUIC client UDP socket");
        }

        ssl_ctx = SSL_CTX_new(TLS_client_method());
        if (ssl_ctx == nullptr) {
            throw std::runtime_error("SSL_CTX_new(TLS_client_method()) failed");
        }
        (void)SSL_CTX_set_min_proto_version(ssl_ctx, TLS1_3_VERSION);
        (void)SSL_CTX_set_max_proto_version(ssl_ctx, TLS1_3_VERSION);

        if (use_pinned_sha256) {
            SSL_CTX_set_verify(ssl_ctx, SSL_VERIFY_PEER, nullptr);
            SSL_CTX_set_cert_verify_callback(ssl_ctx, &Impl::verify_pinned_cert_cb, this);
        } else {
            if (SSL_CTX_load_verify_locations(ssl_ctx, options.ca_pem_path.c_str(), nullptr) != 1) {
                throw std::runtime_error(
                    "Failed to load CA PEM certificate from " + options.ca_pem_path.string());
            }
            SSL_CTX_set_verify(ssl_ctx, SSL_VERIFY_PEER, nullptr);
        }

        ssl = SSL_new(ssl_ctx);
        if (ssl == nullptr) {
            throw std::runtime_error("SSL_new() failed");
        }

        conn_ref.get_conn = &Impl::get_ngtcp2_conn_cb;
        conn_ref.user_data = this;
        SSL_set_app_data(ssl, &conn_ref);
        SSL_set_connect_state(ssl);

        if (SSL_set_alpn_protos(ssl, kAlpnOurV1Wire, sizeof(kAlpnOurV1Wire)) != 0) {
            throw std::runtime_error("SSL_set_alpn_protos('our-v1') failed");
        }

        const std::string& sni = options.server_name.empty() ? options.host : options.server_name;
        if (!is_ip_literal(sni)) {
            (void)SSL_set_tlsext_host_name(ssl, sni.c_str());
        }
        if (!use_pinned_sha256) {
            X509_VERIFY_PARAM* param = SSL_get0_param(ssl);
            if (is_ip_literal(sni)) {
                if (X509_VERIFY_PARAM_set1_ip_asc(param, sni.c_str()) != 1) {
                    throw std::runtime_error("X509_VERIFY_PARAM_set1_ip_asc failed for " + sni);
                }
            } else {
                if (X509_VERIFY_PARAM_set1_host(param, sni.c_str(), sni.size()) != 1) {
                    throw std::runtime_error("X509_VERIFY_PARAM_set1_host failed for " + sni);
                }
            }
        }

        if (ngtcp2_crypto_ossl_configure_client_session(ssl) != 0) {
            throw std::runtime_error("ngtcp2_crypto_ossl_configure_client_session failed");
        }
        if (ngtcp2_crypto_ossl_ctx_new(&ossl_ctx, ssl) != 0 || ossl_ctx == nullptr) {
            throw std::runtime_error("ngtcp2_crypto_ossl_ctx_new failed");
        }

        ngtcp2_cid dcid{};
        ngtcp2_cid scid{};
        dcid.datalen = 16U;
        scid.datalen = 16U;
        if (RAND_bytes(dcid.data, 16) != 1 || RAND_bytes(scid.data, 16) != 1) {
            throw std::runtime_error("RAND_bytes failed generating QUIC connection IDs");
        }

        ngtcp2_callbacks cb{};
        cb.client_initial = ngtcp2_crypto_client_initial_cb;
        cb.recv_crypto_data = ngtcp2_crypto_recv_crypto_data_cb;
        cb.handshake_completed = &Impl::handshake_completed_cb;
        cb.encrypt = ngtcp2_crypto_encrypt_cb;
        cb.decrypt = ngtcp2_crypto_decrypt_cb;
        cb.hp_mask = ngtcp2_crypto_hp_mask_cb;
        cb.recv_stream_data = &Impl::recv_stream_data_cb;
        cb.acked_stream_data_offset = &Impl::acked_stream_data_offset_cb;
        cb.recv_retry = ngtcp2_crypto_recv_retry_cb;
        cb.extend_max_local_streams_bidi = &Impl::extend_max_local_streams_bidi_cb;
        cb.rand = &Impl::rand_cb;
        cb.get_new_connection_id2 = &Impl::get_new_connection_id2_cb;
        cb.update_key = ngtcp2_crypto_update_key_cb;
        cb.stream_reset = &Impl::stream_reset_cb;
        cb.stream_close2 = &Impl::stream_close2_cb;
        cb.delete_crypto_aead_ctx = ngtcp2_crypto_delete_crypto_aead_ctx_cb;
        cb.delete_crypto_cipher_ctx = ngtcp2_crypto_delete_crypto_cipher_ctx_cb;
        cb.recv_datagram = &Impl::recv_datagram_cb;
        cb.get_path_challenge_data2 = ngtcp2_crypto_get_path_challenge_data2_cb;
        cb.version_negotiation = ngtcp2_crypto_version_negotiation_cb;

        const ngtcp2_tstamp now = monotonic_now_ns();
        ngtcp2_settings settings{};
        ngtcp2_settings_default(&settings);
        settings.initial_ts = now;
        settings.handshake_timeout =
            static_cast<ngtcp2_duration>(std::max<std::uint32_t>(500U, options.handshake_timeout_ms)) *
            NGTCP2_MILLISECONDS;

        ngtcp2_transport_params params{};
        ngtcp2_transport_params_default(&params);
        params.initial_max_stream_data_bidi_local = 8ULL * 1024ULL * 1024ULL;
        params.initial_max_stream_data_bidi_remote = 2ULL * 1024ULL * 1024ULL;
        params.initial_max_stream_data_uni = 1ULL * 1024ULL * 1024ULL;
        params.initial_max_data = 16ULL * 1024ULL * 1024ULL;
        params.initial_max_streams_bidi = 4ULL;
        params.initial_max_streams_uni = 4ULL;
        params.max_idle_timeout = 10ULL * NGTCP2_SECONDS;
        params.max_datagram_frame_size = 1400ULL;

        ngtcp2_path path{};
        path.local.addr = reinterpret_cast<ngtcp2_sockaddr*>(&local_addr);
        path.local.addrlen = local_addrlen;
        path.remote.addr = reinterpret_cast<ngtcp2_sockaddr*>(&remote_addr);
        path.remote.addrlen = remote_addrlen;

        const int crv = ngtcp2_conn_client_new(
            &conn,
            &dcid,
            &scid,
            &path,
            NGTCP2_PROTO_VER_V1,
            &cb,
            &settings,
            &params,
            nullptr,
            this);
        if (crv != 0 || conn == nullptr) {
            throw std::runtime_error(std::string("ngtcp2_conn_client_new failed: ") + ngtcp2_strerror(crv));
        }

        ngtcp2_conn_set_tls_native_handle(conn, ossl_ctx);
        // 1 s idle QUIC PING keep-alive ensures silent peer crashes surface via connected-UDP ICMP / PTO within ~1 s.
        ngtcp2_conn_set_keep_alive_timeout(conn, 1ULL * NGTCP2_SECONDS);
    }

    void start_and_wait_welcome() {
        net_thread = std::thread([this]() { run_net_loop(); });

        std::unique_lock<std::mutex> lock(inbound_mutex);
        const auto timeout = std::chrono::milliseconds(std::max<std::uint32_t>(500U, options.handshake_timeout_ms));
        const bool ok = handshake_cv.wait_for(lock, timeout, [this]() { return handshake_finished; });
        if (!ok) {
            const std::string err = tls_verify_error.empty()
                ? "Timed out waiting for QUIC TLS 1.3 / ServerWelcome handshake"
                : tls_verify_error;
            lock.unlock();
            close();
            throw std::runtime_error(err);
        }
        if (!handshake_succeeded) {
            const std::string err = fatal_error.empty() ? "QUIC handshake failed" : fatal_error;
            lock.unlock();
            close();
            throw std::runtime_error(err);
        }
    }

    /// Frame and hand off one uplink envelope to `C_NET`. Never throws across the dylib boundary
    /// (`FIL-03`): a framing failure (> 16 MiB contract violation) tears the session down Fail-Fast
    /// so the caller observes it via `is_connected()` / `telemetry().last_error`.
    void enqueue_client_envelope(const our::wire::v1::ClientEnvelope& env) noexcept {
        try {
            std::vector<std::uint8_t> framed = frame_client_envelope(env);
            std::lock_guard<std::mutex> lock(outbound_mutex);
            pending_outbound_frames.push_back(std::move(framed));
        } catch (const std::exception& ex) {
            record_fatal_error(std::string("uplink ClientEnvelope rejected: ") + ex.what());
            stop_requested.store(true, std::memory_order_release);
        }
        wake_net_thread();
    }

    void close() noexcept {
        stop_requested.store(true, std::memory_order_release);
        wake_net_thread();
        if (net_thread.joinable()) {
            net_thread.join();
        }
        connected_flag.store(false, std::memory_order_release);

        if (ssl != nullptr) {
            SSL_set_app_data(ssl, nullptr);
        }
        if (conn != nullptr) {
            ngtcp2_conn_del(conn);
            conn = nullptr;
        }
        if (ossl_ctx != nullptr) {
            ngtcp2_crypto_ossl_ctx_del(ossl_ctx);
            ossl_ctx = nullptr;
        }
        if (ssl != nullptr) {
            SSL_free(ssl);
            ssl = nullptr;
        }
        if (ssl_ctx != nullptr) {
            SSL_CTX_free(ssl_ctx);
            ssl_ctx = nullptr;
        }
        if (udp_fd >= 0) {
            (void)::close(udp_fd);
            udp_fd = -1;
        }
        if (wake_pipe[0] >= 0) {
            (void)::close(wake_pipe[0]);
            wake_pipe[0] = -1;
        }
        if (wake_pipe[1] >= 0) {
            (void)::close(wake_pipe[1]);
            wake_pipe[1] = -1;
        }
        if (owned_local_server.has_value()) {
            owned_local_server->shutdown();
            owned_local_server.reset();
        }
    }
};

// ============================================================================
// `QuicSessionBridge` Public Facade
// ============================================================================

QuicSessionBridge::QuicSessionBridge(std::unique_ptr<Impl> impl) noexcept
    : impl_(std::move(impl)) {}

QuicSessionBridge::~QuicSessionBridge() = default;

AbiStatus QuicSessionBridge::connect_abi(
    const QuicConnectOptions& options,
    std::unique_ptr<QuicSessionBridge>& out_bridge,
    std::string& out_error) noexcept {
    return run_abi_boundary(out_error, [&]() {
        auto impl = std::make_unique<Impl>();
        impl->options = options;
        impl->init_socket_and_quic();
        impl->start_and_wait_welcome();
        out_bridge.reset(new QuicSessionBridge(std::move(impl)));
    });
}

AbiStatus QuicSessionBridge::connect_local_autolaunch_abi(
    const std::filesystem::path& server_bin_path,
    const std::optional<std::filesystem::path>& scenario_path,
    std::string client_id,
    std::string auth_token,
    std::unique_ptr<QuicSessionBridge>& out_bridge,
    std::string& out_error) noexcept {
    std::unique_ptr<EmbeddedServerProcess> proc;
    const AbiStatus spawn_st =
        EmbeddedServerProcess::spawn_local_abi(server_bin_path, scenario_path, proc, out_error);
    if (spawn_st != AbiStatus::Ok) {
        return spawn_st;
    }
    return run_abi_boundary(out_error, [&]() {
        const ServerReadyBanner banner = proc->ready_banner();
        auto impl = std::make_unique<Impl>();
        impl->owned_local_server = std::move(*proc);
        impl->options = QuicConnectOptions{
            .host = banner.host,
            .port = banner.quic_port,
            .server_name = "localhost",
            .cert_sha256_hex = banner.cert_sha256_hex,
            .ca_pem_path = {},
            .client_id = std::move(client_id),
            .auth_token = std::move(auth_token),
        };
        impl->init_socket_and_quic();
        impl->start_and_wait_welcome();
        out_bridge.reset(new QuicSessionBridge(std::move(impl)));
    });
}

const WireServerWelcome& QuicSessionBridge::welcome() const noexcept {
    return impl_->welcome_data;
}

std::optional<ServerReadyBanner> QuicSessionBridge::local_server_banner() const noexcept {
    if (impl_->owned_local_server.has_value()) {
        return impl_->owned_local_server->ready_banner();
    }
    return std::nullopt;
}

bool QuicSessionBridge::is_connected() const noexcept {
    return impl_->connected_flag.load(std::memory_order_acquire);
}

QuicSessionTelemetry QuicSessionBridge::telemetry() const noexcept {
    QuicSessionTelemetry out{};
    out.connected = impl_->connected_flag.load(std::memory_order_acquire);
    out.stream_messages_received = impl_->stream_msgs_count.load(std::memory_order_relaxed);
    out.datagrams_received = impl_->datagrams_count.load(std::memory_order_relaxed);
    out.stale_datagrams_dropped = impl_->stale_dgrams_dropped.load(std::memory_order_relaxed);
    out.ring_overflow_datagrams_dropped = impl_->overflow_dgrams_dropped.load(std::memory_order_relaxed);
    out.commands_sent = impl_->commands_sent_count.load(std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(impl_->inbound_mutex);
        out.last_error = impl_->fatal_error;
    }
    return out;
}

void QuicSessionBridge::drain_inbound(
    std::vector<WireServerMessage>& out_stream_messages,
    std::vector<WireStateFrame>& out_state_frames) noexcept {
    out_stream_messages.clear();
    out_state_frames.clear();

    std::deque<WireServerMessage> msgs;
    std::deque<WireStateFrame> frames;
    {
        std::lock_guard<std::mutex> lock(impl_->inbound_mutex);
        msgs.swap(impl_->inbound_stream_msgs);
        frames.swap(impl_->inbound_state_frames);
    }

    out_stream_messages.reserve(msgs.size());
    for (auto& m : msgs) {
        out_stream_messages.push_back(std::move(m));
    }
    out_state_frames.reserve(frames.size());
    for (auto& f : frames) {
        out_state_frames.push_back(std::move(f));
    }
}

void QuicSessionBridge::send_subscription(const WireSubscriptionUpdate& sub) noexcept {
    our::wire::v1::ClientEnvelope env;
    auto* pb_sub = env.mutable_subscription();
    pb_sub->set_sync_tier(static_cast<our::wire::v1::SyncTier>(sub.sync_tier));
    if (sub.focus_region.has_value()) {
        auto* fr = pb_sub->mutable_focus_region();
        auto* c = fr->mutable_center();
        c->set_x(sub.focus_region->center_ecef[0]);
        c->set_y(sub.focus_region->center_ecef[1]);
        c->set_z(sub.focus_region->center_ecef[2]);
        fr->set_radius_m(sub.focus_region->radius_m);
        fr->set_space_zone_id(sub.focus_region->space_zone_id);
    }
    for (const auto& layer : sub.visible_layer_ids) {
        pb_sub->add_visible_layer_ids(layer);
    }
    pb_sub->set_enable_coverage_merge(sub.enable_coverage_merge);
    pb_sub->set_max_bandwidth_kbps(sub.max_bandwidth_kbps);

    impl_->enqueue_client_envelope(env);
}

std::uint64_t QuicSessionBridge::send_set_time_scale(
    bool pause,
    float requested_speed,
    std::uint64_t target_tick) noexcept {
    const std::uint64_t seq = impl_->next_client_seq.fetch_add(1, std::memory_order_relaxed);
    our::wire::v1::ClientEnvelope env;
    auto* cmd = env.mutable_command();
    cmd->set_client_seq(seq);
    cmd->set_target_tick(target_tick);
    auto* ts = cmd->mutable_set_time_scale();
    ts->set_pause(pause);
    ts->set_requested_speed(requested_speed);

    impl_->enqueue_client_envelope(env);
    impl_->commands_sent_count.fetch_add(1, std::memory_order_relaxed);
    return seq;
}

std::uint64_t QuicSessionBridge::send_acquire_lease(std::uint64_t entity_id, std::string_view slot_id) noexcept {
    const std::uint64_t seq = impl_->next_client_seq.fetch_add(1, std::memory_order_relaxed);
    our::wire::v1::ClientEnvelope env;
    auto* cmd = env.mutable_command();
    cmd->set_client_seq(seq);
    auto* req = cmd->mutable_acquire_lease();
    req->set_entity_id(entity_id);
    req->set_slot_id(std::string(slot_id));

    impl_->enqueue_client_envelope(env);
    impl_->commands_sent_count.fetch_add(1, std::memory_order_relaxed);
    return seq;
}

std::uint64_t QuicSessionBridge::send_release_lease(
    std::uint64_t entity_id,
    std::string_view slot_id,
    std::uint64_t lease_token) noexcept {
    const std::uint64_t seq = impl_->next_client_seq.fetch_add(1, std::memory_order_relaxed);
    our::wire::v1::ClientEnvelope env;
    auto* cmd = env.mutable_command();
    cmd->set_client_seq(seq);
    auto* req = cmd->mutable_release_lease();
    req->set_entity_id(entity_id);
    req->set_slot_id(std::string(slot_id));
    req->set_lease_token(lease_token);

    impl_->enqueue_client_envelope(env);
    impl_->commands_sent_count.fetch_add(1, std::memory_order_relaxed);
    return seq;
}

std::uint64_t QuicSessionBridge::send_lease_heartbeat(
    std::uint64_t entity_id,
    std::string_view slot_id,
    std::uint64_t lease_token) noexcept {
    const std::uint64_t seq = impl_->next_client_seq.fetch_add(1, std::memory_order_relaxed);
    our::wire::v1::ClientEnvelope env;
    auto* cmd = env.mutable_command();
    cmd->set_client_seq(seq);
    auto* req = cmd->mutable_lease_heartbeat();
    req->set_entity_id(entity_id);
    req->set_slot_id(std::string(slot_id));
    req->set_lease_token(lease_token);

    impl_->enqueue_client_envelope(env);
    impl_->commands_sent_count.fetch_add(1, std::memory_order_relaxed);
    return seq;
}

std::uint64_t QuicSessionBridge::send_control_input(
    const WireControlInput& input,
    std::uint64_t target_tick) noexcept {
    const std::uint64_t seq = impl_->next_client_seq.fetch_add(1, std::memory_order_relaxed);
    our::wire::v1::ClientEnvelope env;
    auto* cmd = env.mutable_command();
    cmd->set_client_seq(seq);
    cmd->set_target_tick(target_tick);
    auto* ci = cmd->mutable_control_input();
    ci->set_entity_id(input.entity_id);
    ci->set_slot_id(input.slot_id);
    ci->set_lease_token(input.lease_token);
    ci->set_desired_throttle(input.desired_throttle);
    ci->set_desired_yaw_rate(input.desired_yaw_rate);
    ci->set_desired_pitch_or_climb(input.desired_pitch_or_climb);
    ci->set_gimbal_yaw(input.gimbal_yaw);
    ci->set_gimbal_pitch(input.gimbal_pitch);
    ci->set_trigger_effector_mask(input.trigger_effector_mask);
    ci->set_requested_posture(static_cast<our::wire::v1::PostureState>(input.requested_posture));

    impl_->enqueue_client_envelope(env);
    impl_->commands_sent_count.fetch_add(1, std::memory_order_relaxed);
    return seq;
}

std::uint64_t QuicSessionBridge::send_replay_seek(
    bool enter_replay,
    std::uint64_t target_tick,
    float replay_speed) noexcept {
    const std::uint64_t seq = impl_->next_client_seq.fetch_add(1, std::memory_order_relaxed);
    our::wire::v1::ClientEnvelope env;
    auto* cmd = env.mutable_command();
    cmd->set_client_seq(seq);
    auto* rs = cmd->mutable_replay_seek();
    rs->set_enter_replay(enter_replay);
    rs->set_target_tick(target_tick);
    rs->set_replay_speed(replay_speed);

    impl_->enqueue_client_envelope(env);
    impl_->commands_sent_count.fetch_add(1, std::memory_order_relaxed);
    return seq;
}

std::uint64_t QuicSessionBridge::send_fork_session(
    std::uint64_t checkpoint_tick,
    std::string_view new_session_name) noexcept {
    const std::uint64_t seq = impl_->next_client_seq.fetch_add(1, std::memory_order_relaxed);
    our::wire::v1::ClientEnvelope env;
    auto* cmd = env.mutable_command();
    cmd->set_client_seq(seq);
    auto* fs = cmd->mutable_fork_session();
    fs->set_checkpoint_tick(checkpoint_tick);
    fs->set_new_session_name(std::string(new_session_name));

    impl_->enqueue_client_envelope(env);
    impl_->commands_sent_count.fetch_add(1, std::memory_order_relaxed);
    return seq;
}

void QuicSessionBridge::close() noexcept {
    if (impl_) {
        impl_->close();
    }
}

} // namespace our::viewport
