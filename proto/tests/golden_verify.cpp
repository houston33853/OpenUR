// C++20 Cross-Language Golden-Byte Verifier for OUR Wire Protocol (`proto/README.md §3`).
// Verifies compile-time sizeof/offsetof invariants for 24B StateFrameHeader and 56B
// UnitMotionRecord / ClusterMotionRecord, plus bit-exact StateFrame & Protobuf round-trip.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "our_protocol.pb.h"

namespace fs = std::filesystem;

struct StateFrameHeader {
    uint32_t magic;
    uint16_t flags;
    uint16_t record_count;
    uint64_t tick;
    uint32_t frame_seq;
    uint32_t reserved_crc32;
};

struct UnitMotionRecord {
    uint64_t track_or_entity_id;
    double pos_x_ecef;
    double pos_y_ecef;
    double pos_z_ecef;
    float vel_x;
    float vel_y;
    float vel_z;
    int16_t ori_quat_i16[4];
    uint32_t packed_status;
};

struct ClusterMotionRecord {
    uint64_t org_id;
    double centroid_x_ecef;
    double centroid_y_ecef;
    double centroid_z_ecef;
    float mean_vel_x;
    float mean_vel_y;
    float mean_vel_z;
    float dispersion_radius_m;
    uint32_t active_member_count;
    uint32_t packed_summary;
};

// Compile-time layout locks required by `proto/README.md §3`:
static_assert(sizeof(StateFrameHeader) == 24, "StateFrameHeader must be 24 bytes");
static_assert(offsetof(StateFrameHeader, magic) == 0);
static_assert(offsetof(StateFrameHeader, flags) == 4);
static_assert(offsetof(StateFrameHeader, record_count) == 6);
static_assert(offsetof(StateFrameHeader, tick) == 8);
static_assert(offsetof(StateFrameHeader, frame_seq) == 16);
static_assert(offsetof(StateFrameHeader, reserved_crc32) == 20);

static_assert(sizeof(UnitMotionRecord) == 56, "UnitMotionRecord must be 56 bytes");
static_assert(offsetof(UnitMotionRecord, track_or_entity_id) == 0);
static_assert(offsetof(UnitMotionRecord, pos_x_ecef) == 8);
static_assert(offsetof(UnitMotionRecord, pos_y_ecef) == 16);
static_assert(offsetof(UnitMotionRecord, pos_z_ecef) == 24);
static_assert(offsetof(UnitMotionRecord, vel_x) == 32);
static_assert(offsetof(UnitMotionRecord, vel_y) == 36);
static_assert(offsetof(UnitMotionRecord, vel_z) == 40);
static_assert(offsetof(UnitMotionRecord, ori_quat_i16) == 44);
static_assert(offsetof(UnitMotionRecord, packed_status) == 52);

static_assert(sizeof(ClusterMotionRecord) == 56, "ClusterMotionRecord must be 56 bytes");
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

static std::vector<uint8_t> read_file(const fs::path& p) {
    std::ifstream ifs(p, std::ios::binary | std::ios::ate);
    if (!ifs) {
        throw std::runtime_error("failed to open input file: " + p.string());
    }
    const auto sz = static_cast<size_t>(ifs.tellg());
    std::vector<uint8_t> buf(sz);
    ifs.seekg(0);
    if (sz > 0 && !ifs.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(sz))) {
        throw std::runtime_error("failed to read file: " + p.string());
    }
    return buf;
}

static void write_file(const fs::path& p, const std::vector<uint8_t>& buf) {
    std::ofstream ofs(p, std::ios::binary | std::ios::trunc);
    if (!ofs) {
        throw std::runtime_error("failed to open output file: " + p.string());
    }
    if (!buf.empty() && !ofs.write(reinterpret_cast<const char*>(buf.data()), static_cast<std::streamsize>(buf.size()))) {
        throw std::runtime_error("failed to write file: " + p.string());
    }
}

static void require(bool cond, const char* msg) {
    if (!cond) {
        throw std::runtime_error(msg);
    }
}

int main(int argc, char** argv) {
    GOOGLE_PROTOBUF_VERIFY_VERSION;
    if (argc != 2) {
        std::cerr << "Usage: golden_verify <dir>\n";
        return 2;
    }
    const fs::path dir(argv[1]);

    // 1. Verify UnitMotionRecord StateFrame golden bytes
    {
        const auto raw = read_file(dir / "unit_frame.bin");
        require(raw.size() == 24 + 2 * 56, "unexpected unit_frame.bin size");
        StateFrameHeader hdr{};
        std::memcpy(&hdr, raw.data(), sizeof(hdr));
        require(std::memcmp(&hdr.magic, "OURS", 4) == 0, "magic bytes must be ASCII OURS");
        require(hdr.magic == 0x5352554Fu, "magic LE u32 must be 0x5352554F");
        require(hdr.flags == 0x0002u, "unit frame flags must be 0x0002 (is_replay_frame=1)");
        require(hdr.record_count == 2u, "unit record_count must be 2");
        require(hdr.tick == 4200ULL, "unit tick must be 4200");
        require(hdr.frame_seq == 77u, "unit frame_seq must be 77");
        require(hdr.reserved_crc32 == 0u, "reserved_crc32 must be 0");

        UnitMotionRecord r0{};
        UnitMotionRecord r1{};
        std::memcpy(&r0, raw.data() + 24, sizeof(r0));
        std::memcpy(&r1, raw.data() + 24 + 56, sizeof(r1));

        require(r0.track_or_entity_id == 1001ULL, "r0 id mismatch");
        require(r0.pos_x_ecef == -2400000.5, "r0 pos_x mismatch");
        require(r0.pos_y_ecef == 4500000.25, "r0 pos_y mismatch");
        require(r0.pos_z_ecef == 3800000.75, "r0 pos_z mismatch");
        require(r0.vel_x == 12.5f && r0.vel_y == -3.25f && r0.vel_z == 0.5f, "r0 vel mismatch");
        require(r0.ori_quat_i16[0] == 0 && r0.ori_quat_i16[1] == 0 &&
                r0.ori_quat_i16[2] == 0 && r0.ori_quat_i16[3] == 32767, "r0 identity quat mismatch");
        require((r0.packed_status & 0xFFu) == 255u, "r0 health_u8 mismatch");
        require(((r0.packed_status >> 8) & 0x03u) == 1u, "r0 link_state must be Connected(1)");
        require(((r0.packed_status >> 10) & 0x07u) == 4u, "r0 control_mode must be HumanRemote(4)");
        require(((r0.packed_status >> 13) & 0x07u) == 1u, "r0 info_kind must be Actual(1)");
        require(((r0.packed_status >> 16) & 0xFFu) == 3u, "r0 space_zone must be 3");
        require((r0.packed_status >> 24) == 0u, "r0 reserved bits must be 0");

        require(r1.track_or_entity_id == 900001ULL, "r1 track_id mismatch");
        require((r1.packed_status & 0xFFu) == 0u, "r1 non-actual health must be 0");
        require(((r1.packed_status >> 8) & 0x03u) == 0u, "r1 link_state must be Unspecified(0)");
        require(((r1.packed_status >> 10) & 0x07u) == 0u, "r1 control_mode must be Unspecified(0)");
        require(((r1.packed_status >> 13) & 0x07u) == 2u, "r1 info_kind must be Observed(2)");
        require(((r1.packed_status >> 16) & 0xFFu) == 0u, "r1 space_zone must be 0");

        // Re-pack from C++20 structs and assert byte-for-byte equality
        std::vector<uint8_t> reencoded(sizeof(hdr) + 2 * sizeof(UnitMotionRecord));
        std::memcpy(reencoded.data(), &hdr, sizeof(hdr));
        std::memcpy(reencoded.data() + 24, &r0, sizeof(r0));
        std::memcpy(reencoded.data() + 24 + 56, &r1, sizeof(r1));
        write_file(dir / "unit_frame_cpp_roundtrip.bin", reencoded);
        require(reencoded == raw, "C++20 unit frame roundtrip bytes differ");
    }

    // 2. Verify ClusterMotionRecord StateFrame golden bytes
    {
        const auto raw = read_file(dir / "cluster_frame.bin");
        require(raw.size() == 24 + 56, "unexpected cluster_frame.bin size");
        StateFrameHeader hdr{};
        std::memcpy(&hdr, raw.data(), sizeof(hdr));
        require(hdr.magic == 0x5352554Fu, "cluster magic mismatch");
        require(hdr.flags == 0x0001u, "cluster flags must be 0x0001");
        require(hdr.record_count == 1u, "cluster record_count must be 1");
        require(hdr.tick == 4201ULL, "cluster tick mismatch");
        require(hdr.frame_seq == 78u, "cluster frame_seq mismatch");

        ClusterMotionRecord c0{};
        std::memcpy(&c0, raw.data() + 24, sizeof(c0));
        require(c0.org_id == 100ULL, "c0 org_id mismatch");
        require(c0.centroid_x_ecef == -2400100.0, "c0 centroid_x mismatch");
        require(c0.dispersion_radius_m == 1250.5f, "c0 dispersion mismatch");
        require(c0.active_member_count == 24u, "c0 member count mismatch");
        require((c0.packed_summary & 0xFFu) == 204u, "c0 avg_health_u8 mismatch");
        require(((c0.packed_summary >> 8) & 0x0Fu) == 7u, "c0 echelon must be Brigade(7)");
        require(((c0.packed_summary >> 12) & 0x07u) == 1u, "c0 info_kind must be Actual(1)");
        require((c0.packed_summary >> 15) == 0u, "c0 reserved bits must be 0");

        std::vector<uint8_t> reencoded(sizeof(hdr) + sizeof(ClusterMotionRecord));
        std::memcpy(reencoded.data(), &hdr, sizeof(hdr));
        std::memcpy(reencoded.data() + 24, &c0, sizeof(c0));
        write_file(dir / "cluster_frame_cpp_roundtrip.bin", reencoded);
        require(reencoded == raw, "C++20 cluster frame roundtrip bytes differ");
    }

    // 3. Verify Protobuf ClientEnvelope & ServerEnvelope golden bytes and round-trip
    {
        const auto c_raw = read_file(dir / "client_envelope.pb");
        our::wire::v1::ClientEnvelope ce;
        require(ce.ParseFromArray(c_raw.data(), static_cast<int>(c_raw.size())), "failed to parse client_envelope.pb");
        require(ce.has_command(), "ClientEnvelope must carry command");
        require(ce.command().client_seq() == 99ULL, "client_seq mismatch");
        require(ce.command().target_tick() == 4205ULL, "target_tick mismatch");
        require(ce.command().has_trigger_effector(), "command must carry trigger_effector");
        require(ce.command().trigger_effector().entity_id() == 1001ULL, "trigger_effector.entity_id mismatch");
        require(ce.command().trigger_effector().slot_id() == "ew_pod_1", "trigger_effector.slot_id mismatch");
        require(ce.command().trigger_effector().track_id() == 777ULL, "trigger_effector.track_id mismatch");

        std::string c_rt;
        require(ce.SerializeToString(&c_rt), "failed to serialize ClientEnvelope");
        write_file(dir / "client_envelope_cpp_roundtrip.pb", std::vector<uint8_t>(c_rt.begin(), c_rt.end()));

        const auto s_raw = read_file(dir / "server_envelope.pb");
        our::wire::v1::ServerEnvelope se;
        require(se.ParseFromArray(s_raw.data(), static_cast<int>(s_raw.size())), "failed to parse server_envelope.pb");
        require(se.has_welcome(), "ServerEnvelope must carry welcome");
        require(se.welcome().accepted(), "welcome.accepted must be true");
        require(se.welcome().assigned_session_id() == 7ULL, "assigned_session_id mismatch");
        require(se.welcome().faction_id() == 2u, "faction_id mismatch");
        require(se.welcome().permission_mask() == 0xFFu, "permission_mask mismatch");
        require(se.welcome().scenario_hash().size() == 32, "scenario_hash must be 32 bytes");
        require(se.welcome().fixed_dt_ms() == 50ULL, "fixed_dt_ms mismatch");
        require(se.welcome().has_initial_camera(), "welcome must carry initial_camera");
        require(std::abs(se.welcome().initial_camera().lat_deg() - 24.02) < 1e-12, "initial_camera.lat_deg mismatch");
        require(std::abs(se.welcome().initial_camera().lon_deg() - 121.02) < 1e-12, "initial_camera.lon_deg mismatch");
        require(std::abs(se.welcome().initial_camera().half_extent_m() - 45000.0) < 1e-9, "initial_camera.half_extent_m mismatch");
        require(se.welcome().template_catalog_size() == 1, "template_catalog_size must be 1");
        const auto& tm = se.welcome().template_catalog(0);
        require(tm.template_hash().size() == 32, "template_hash must be 32 bytes");
        require(tm.logical_id() == "our:air/recon_uav", "logical_id mismatch");
        require(tm.version() == 1u, "version mismatch");
        require(tm.symbol().function_code() == "uav_recon", "function_code mismatch");
        require(std::abs(tm.proxy_box_half_extents_m().x() - 2.4f) < 1e-6f, "proxy_box x mismatch");
        require(tm.glb_asset_hash().size() == 32, "glb_asset_hash must be 32 bytes");
        require(tm.camera_mounts_size() == 1 && tm.camera_mounts(0).mount_id() == "eo_nose", "camera_mounts mismatch");

        std::string s_rt;
        require(se.SerializeToString(&s_rt), "failed to serialize ServerEnvelope");
        write_file(dir / "server_envelope_cpp_roundtrip.pb", std::vector<uint8_t>(s_rt.begin(), s_rt.end()));
    }

    google::protobuf::ShutdownProtobufLibrary();
    std::cout << "CPP20_GOLDEN_OK\n";
    return 0;
}
