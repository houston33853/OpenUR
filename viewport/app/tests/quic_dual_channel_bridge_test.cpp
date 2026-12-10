#include "filament_context.hpp"
#include "quic_session_bridge.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace {

void require_true(bool cond, const std::string& msg) {
    if (!cond) {
        throw std::runtime_error("QUIC_BRIDGE_TEST_FAILURE: " + msg);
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

std::string hex_from_bytes32(const std::array<std::uint8_t, 32>& arr) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(64U);
    for (std::uint8_t b : arr) {
        out.push_back(kHex[(b >> 4U) & 0x0FU]);
        out.push_back(kHex[b & 0x0FU]);
    }
    return out;
}

#if defined(__APPLE__) || defined(__linux__)
void verify_shared_lib_symbol_isolation(const std::filesystem::path& dylib_path) {
    require_true(std::filesystem::is_regular_file(dylib_path), "our_quic_net shared library missing");
#if defined(__APPLE__)
    const std::string cmd = "nm -gU \"" + dylib_path.string() + "\"";
#else
    const std::string cmd = "nm -D --defined-only \"" + dylib_path.string() + "\"";
#endif
    FILE* pipe = ::popen(cmd.c_str(), "r");
    require_true(pipe != nullptr, "popen(nm) failed");

    std::size_t exported_count = 0;
    char line[1024];
    while (std::fgets(line, sizeof(line), pipe) != nullptr) {
        const std::string s(line);
        if (s.empty()) {
            continue;
        }
        // Ignore linker internal symbols on Linux (`_edata`, `_end`, `__bss_start`, `_fini`, `_init`).
        if (s.find(" _edata") != std::string::npos || s.find(" _end") != std::string::npos ||
            s.find(" __bss_start") != std::string::npos || s.find(" _fini") != std::string::npos ||
            s.find(" _init") != std::string::npos) {
            continue;
        }
        require_true(
            s.find("N3our8viewport") != std::string::npos ||
            s.find("NK3our8viewport") != std::string::npos,
            "Leaked non-our::viewport symbol from our_quic_net: " + s);
        require_true(
            s.find("absl") == std::string::npos &&
            s.find("protobuf") == std::string::npos &&
            s.find("ngtcp2") == std::string::npos &&
            s.find("SSL_") == std::string::npos &&
            s.find("CRYPTO_") == std::string::npos,
            "Forbidden third-party symbol leaked from our_quic_net: " + s);
        ++exported_count;
    }
    const int rc = ::pclose(pipe);
    require_true(rc == 0, "nm command returned non-zero status");
    require_true(exported_count > 0U, "Expected our_quic_net to export our::viewport API symbols");
    std::cout << "[quic_dual_channel_bridge_test] symbol isolation OK (" << exported_count
              << " allowlisted our::viewport symbols, 0 third-party leaks)\n";
}
#endif

} // namespace

int main() {
    try {
        // 0. Coexistence check: instantiate headless Filament Engine in the SAME process as `our_quic_net`
        //    and `our_cesium_tiles` to prove zero Abseil / OpenSSL / Zstd ODR or static-init collisions.
        auto filament_ctx = our::viewport::FilamentContext::create_headless(128, 128);
        filament_ctx.engine().flushAndWait();

#if defined(__APPLE__) || defined(__linux__)
        verify_shared_lib_symbol_isolation(std::filesystem::path(OUR_QUIC_NET_LIB_PATH));
#endif

        const std::filesystem::path workspace_root(OUR_WORKSPACE_ROOT_DIR);
        const std::filesystem::path server_bin = locate_our_server_binary(workspace_root);
        const std::filesystem::path scenario_toml =
            workspace_root / "scenarios" / "joint_sandbox_demo.toml";
        require_true(
            std::filesystem::is_regular_file(scenario_toml),
            "Missing product scenario file: " + scenario_toml.string());

        // 1. Negative Fail-Fast Test A: forbid unverified TLS connections.
        {
            bool rejected = false;
            try {
                our::viewport::QuicConnectOptions insecure_opts{};
                insecure_opts.host = "127.0.0.1";
                insecure_opts.port = 7443;
                (void)our::viewport::QuicSessionBridge::connect(insecure_opts);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require_true(rejected, "Expected unpinned/no-CA QuicConnectOptions to Fail-Fast");
        }

        // 2. Negative Fail-Fast Test B: 1-nibble tampered SHA-256 certificate fingerprint MUST fail TLS 1.3 handshake.
        //    Negative Fail-Fast Test C: unsupported protocol_version MUST fail with ServerWelcome rejection.
        {
            auto server_proc =
                our::viewport::EmbeddedServerProcess::spawn_local(server_bin, scenario_toml);
            require_true(server_proc.is_running(), "Embedded our-server failed to stay running");
            const auto& banner = server_proc.ready_banner();
            require_true(banner.cert_sha256_hex.size() == 64U, "Expected 64-char cert_sha256_hex");

            std::string tampered_hex = banner.cert_sha256_hex;
            tampered_hex[0] = (tampered_hex[0] == 'a') ? 'b' : 'a';

            bool tls_rejected = false;
            std::string tls_err;
            try {
                our::viewport::QuicConnectOptions bad_pin{};
                bad_pin.host = banner.host;
                bad_pin.port = banner.quic_port;
                bad_pin.server_name = "localhost";
                bad_pin.cert_sha256_hex = tampered_hex;
                bad_pin.handshake_timeout_ms = 2500;
                (void)our::viewport::QuicSessionBridge::connect(bad_pin);
            } catch (const std::exception& ex) {
                tls_rejected = true;
                tls_err = ex.what();
            }
            require_true(tls_rejected, "Tampered cert_sha256_hex must be rejected by TLS 1.3 verifier");
            require_true(
                tls_err.find("fingerprint mismatch") != std::string::npos,
                "Expected explicit fingerprint mismatch error, got: " + tls_err);

            bool proto_rejected = false;
            std::string proto_err;
            try {
                our::viewport::QuicConnectOptions bad_ver{};
                bad_ver.host = banner.host;
                bad_ver.port = banner.quic_port;
                bad_ver.server_name = "localhost";
                bad_ver.cert_sha256_hex = banner.cert_sha256_hex;
                bad_ver.protocol_version_override = 999U;
                bad_ver.handshake_timeout_ms = 2500;
                (void)our::viewport::QuicSessionBridge::connect(bad_ver);
            } catch (const std::exception& ex) {
                proto_rejected = true;
                proto_err = ex.what();
            }
            require_true(proto_rejected, "Mismatched protocol_version must be rejected");
            require_true(
                proto_err.find("ServerWelcome rejected") != std::string::npos ||
                proto_err.find("closed by server") != std::string::npos ||
                proto_err.find("reset by server") != std::string::npos,
                "Expected explicit server rejection/close on bad protocol_version, got: " + proto_err);

            server_proc.shutdown();
            require_true(!server_proc.is_running(), "EmbeddedServerProcess should be reaped after shutdown()");
        }

        // 3. Full Dual-Channel QUIC Closed-Loop Verification (`connect_local_autolaunch`).
        {
            auto session = our::viewport::QuicSessionBridge::connect_local_autolaunch(
                server_bin,
                scenario_toml,
                "our-viewport-ctest-2.1b.0");
            require_true(session->is_connected(), "Session should be connected after welcome");

            const auto& welcome = session->welcome();
            require_true(welcome.accepted, "ServerWelcome.accepted must be true");
            require_true(welcome.fixed_dt_ms == 50ULL, "Expected fixed_dt_ms == 50");
            require_true(welcome.faction_id == 1U, "Expected local-mode faction_id == 1");
            require_true(welcome.permission_mask == 0xFFU, "Expected full 8-bit LOCAL_FULL permission_mask");

            // Verify unified room presentation metadata (`initial_camera` + 5 `TemplatePresentationMeta` entries)
            // delivered directly over `ServerWelcome` without reading `.toml` in C++!
            require_true(welcome.initial_camera.has_value(), "Expected scenario initial_camera in ServerWelcome");
            require_true(
                std::abs(welcome.initial_camera->lat_deg - 24.02) < 1e-6 &&
                std::abs(welcome.initial_camera->lon_deg - 121.02) < 1e-6 &&
                std::abs(welcome.initial_camera->half_extent_m - 45000.0) < 1e-3,
                "Scenario initial_camera values mismatch");
            require_true(
                welcome.template_catalog.size() == 5U,
                "Expected 5 TemplatePresentationMeta entries from joint_sandbox_demo.toml, got " +
                    std::to_string(welcome.template_catalog.size()));

            std::unordered_map<std::string, our::viewport::WireTemplatePresentationMeta> catalog_by_hash;
            for (const auto& tpl : welcome.template_catalog) {
                require_true(!tpl.logical_id.empty(), "TemplatePresentationMeta.logical_id empty");
                require_true(
                    tpl.proxy_box_half_extents_m[0] > 0.0f &&
                    tpl.proxy_box_half_extents_m[1] > 0.0f &&
                    tpl.proxy_box_half_extents_m[2] > 0.0f,
                    "TemplatePresentationMeta proxy_box_half_extents_m must be positive");
                catalog_by_hash.emplace(hex_from_bytes32(tpl.template_hash), tpl);
            }
            require_true(catalog_by_hash.size() == 5U, "Template hashes in ServerWelcome must be unique");

            // Subscribe at Tactical tier with CoverageMerge enabled.
            our::viewport::WireSubscriptionUpdate sub{};
            sub.sync_tier = our::viewport::WireSyncTier::Tactical;
            sub.enable_coverage_merge = true;
            session->send_subscription(sub);

            bool got_snapshot = false;
            bool got_graphics_with_hole = false;
            bool got_unit_datagram = false;
            std::size_t snapshot_entity_count = 0;
            std::size_t unit_dgram_records = 0;

            std::vector<our::viewport::WireServerMessage> msgs;
            std::vector<our::viewport::WireStateFrame> frames;

            const auto t_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (std::chrono::steady_clock::now() < t_deadline &&
                   !(got_snapshot && got_graphics_with_hole && got_unit_datagram)) {
                session->drain_inbound(msgs, frames);
                for (const auto& m : msgs) {
                    if (const auto* snap = std::get_if<our::viewport::WireObservedSnapshotBatch>(&m)) {
                        if (!snap->entities.empty()) {
                            got_snapshot = true;
                            snapshot_entity_count = std::max(snapshot_entity_count, snap->entities.size());
                            for (const auto& ent : snap->entities) {
                                const double r = std::sqrt(
                                    ent.pos_ecef[0] * ent.pos_ecef[0] +
                                    ent.pos_ecef[1] * ent.pos_ecef[1] +
                                    ent.pos_ecef[2] * ent.pos_ecef[2]);
                                require_true(r > 6300000.0 && r < 6500000.0, "Entity ECEF radius out of WGS84 bounds");
                                if (ent.info_kind == our::viewport::WireInfoKind::Actual) {
                                    const std::string h = hex_from_bytes32(ent.asset_template_hash);
                                    require_true(
                                        catalog_by_hash.find(h) != catalog_by_hash.end(),
                                        "Actual entity asset_template_hash missing from ServerWelcome.template_catalog");
                                }
                            }
                        }
                    } else if (const auto* tg = std::get_if<our::viewport::WireTacticalGraphicBatch>(&m)) {
                        for (const auto& g : tg->graphics) {
                            if (!g.outer_rings.empty() && !g.hole_rings.empty()) {
                                got_graphics_with_hole = true;
                            }
                        }
                    }
                }
                for (const auto& f : frames) {
                    if (!f.is_cluster && !f.units.empty()) {
                        got_unit_datagram = true;
                        unit_dgram_records = std::max(unit_dgram_records, f.units.size());
                        for (const auto& u : f.units) {
                            const double r = std::sqrt(
                                u.pos_x_ecef * u.pos_x_ecef +
                                u.pos_y_ecef * u.pos_y_ecef +
                                u.pos_z_ecef * u.pos_z_ecef);
                            require_true(r > 6300000.0 && r < 6500000.0, "StateFrame Unit ECEF radius invalid");
                        }
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }

            require_true(got_snapshot, "Did not receive ObservedSnapshotBatch over QUIC BiStream");
            require_true(
                got_graphics_with_hole,
                "Did not receive TacticalGraphicBatch with annular SAM hole_rings over QUIC BiStream");
            require_true(got_unit_datagram, "Did not receive 56B UnitMotionRecord StateFrame over QUIC Datagram");

            // Verify ControlSlot Lease Acquire/Release while simulation clock is actively ticking (`Stage 3`).
            (void)session->send_acquire_lease(1ULL, "flight_primary");
            std::optional<std::uint64_t> granted_token;
            const auto lease_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
            while (std::chrono::steady_clock::now() < lease_deadline && !granted_token.has_value()) {
                session->drain_inbound(msgs, frames);
                for (const auto& m : msgs) {
                    if (const auto* la = std::get_if<our::viewport::WireControlLeaseAck>(&m)) {
                        require_true(
                            la->granted,
                            "AcquireLease(entity=1, flight_primary) unexpectedly rejected: " + la->reject_reason);
                        require_true(la->lease_token != 0ULL, "Granted lease_token must be non-zero");
                        granted_token = la->lease_token;
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
            require_true(granted_token.has_value(), "Did not receive ControlLeaseAck(granted=true)");
            (void)session->send_release_lease(1ULL, "flight_primary", *granted_token);

            // Verify TimeScale pause -> TimeScaleSync(is_paused=true).
            (void)session->send_set_time_scale(true, 1.0f);
            bool got_pause_ack = false;
            const auto cmd_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
            while (std::chrono::steady_clock::now() < cmd_deadline && !got_pause_ack) {
                session->drain_inbound(msgs, frames);
                for (const auto& m : msgs) {
                    if (const auto* ts = std::get_if<our::viewport::WireTimeScaleSync>(&m)) {
                        if (ts->is_paused) {
                            got_pause_ack = true;
                        }
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
            require_true(got_pause_ack, "Did not receive TimeScaleSync(is_paused=true)");

            // Unpause at 4x speed and switch to Strategic tier to verify 56B ClusterMotionRecord datagrams!
            (void)session->send_set_time_scale(false, 4.0f);
            sub.sync_tier = our::viewport::WireSyncTier::Strategic;
            session->send_subscription(sub);

            bool got_cluster_datagram = false;
            bool got_speed4_sync = false;
            const auto strat_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
            while (std::chrono::steady_clock::now() < strat_deadline &&
                   !(got_cluster_datagram && got_speed4_sync)) {
                session->drain_inbound(msgs, frames);
                for (const auto& m : msgs) {
                    if (const auto* ts = std::get_if<our::viewport::WireTimeScaleSync>(&m)) {
                        if (!ts->is_paused && std::abs(ts->requested_speed - 4.0f) < 1e-3f) {
                            got_speed4_sync = true;
                        }
                    }
                }
                for (const auto& f : frames) {
                    if (f.is_cluster && !f.clusters.empty()) {
                        got_cluster_datagram = true;
                        require_true(f.clusters[0].active_member_count >= 2U, "Expected active org cluster members");
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
            require_true(got_speed4_sync, "Did not receive TimeScaleSync(is_paused=false, requested_speed=4.0)");
            require_true(got_cluster_datagram, "Did not receive 56B ClusterMotionRecord StateFrame at Strategic tier");

            const auto tel = session->telemetry();
            session->close();
            require_true(!session->is_connected(), "Session must report disconnected after close()");

            std::cout << "[quic_dual_channel_bridge_test] PASS | templates=" << welcome.template_catalog.size()
                      << " | snapshot_entities=" << snapshot_entity_count
                      << " | unit_dgram_records=" << unit_dgram_records
                      << " | stream_msgs=" << tel.stream_messages_received
                      << " | datagrams=" << tel.datagrams_received
                      << " | cmds_sent=" << tel.commands_sent << "\n";
        }

        return EXIT_SUCCESS;
    } catch (const std::exception& ex) {
        std::cerr << ex.what() << "\n";
        return EXIT_FAILURE;
    }
}
