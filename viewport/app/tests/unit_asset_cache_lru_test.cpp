#include "cesium_tiles_bridge.hpp"
#include "disk_asset_lru_cache.hpp"
#include "sha256.hpp"
#include "unit_asset_generator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#if !defined(_WIN32)
    #include <unistd.h>
#endif

namespace {

using namespace our::viewport;
using namespace our::viewport::tools;

void require_true(bool cond, const std::string& msg) {
    if (!cond) {
        throw std::runtime_error("ASSERTION FAILED: " + msg);
    }
}

struct ScopedTempDir {
    std::filesystem::path path;

    explicit ScopedTempDir(std::string_view prefix) {
        const auto base = std::filesystem::temp_directory_path();
#if !defined(_WIN32)
        const auto pid = static_cast<unsigned long>(::getpid());
#else
        const unsigned long pid = 1UL;
#endif
        path = base / (std::string(prefix) + "_" + std::to_string(pid));
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
        std::filesystem::create_directories(path);
    }

    ~ScopedTempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

std::vector<std::uint8_t> read_file_bytes(const std::filesystem::path& p) {
    std::ifstream ifs(p, std::ios::binary | std::ios::ate);
    require_true(ifs.is_open(), "Failed to open file: " + p.string());
    const auto sz = static_cast<std::size_t>(ifs.tellg());
    ifs.seekg(0, std::ios::beg);
    std::vector<std::uint8_t> buf(sz);
    if (sz > 0U) {
        ifs.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(sz));
        require_true(static_cast<bool>(ifs), "Failed reading bytes from: " + p.string());
    }
    return buf;
}

bool has_node_with_prefix(const std::vector<std::string>& names, std::string_view prefix) {
    for (const std::string& n : names) {
        if (n.rfind(prefix, 0U) == 0U) {
            return true;
        }
    }
    return false;
}

void test_sha256_fips_vectors() {
    // NIST FIPS 180-4 official test vectors
    {
        const Sha256Digest empty_d = compute_sha256(nullptr, 0U);
        require_true(
            sha256_to_hex(empty_d) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
            "SHA-256('') mismatch");
    }
    {
        const char* abc = "abc";
        const Sha256Digest d = compute_sha256(abc, 3U);
        require_true(
            sha256_to_hex(d) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
            "SHA-256('abc') mismatch");
    }
    {
        const std::string_view multi =
            "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        const Sha256Digest single_shot = compute_sha256(multi.data(), multi.size());
        require_true(
            sha256_to_hex(single_shot) == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
            "SHA-256 multi-block NIST vector mismatch");

        // Verify 1-byte-at-a-time streaming produces bit-identical digest.
        Sha256Hasher stream_hasher;
        for (const char c : multi) {
            stream_hasher.update(&c, 1U);
        }
        require_true(stream_hasher.finalize() == single_shot, "Streaming 1-byte SHA-256 diverged from single-shot");

        Sha256Digest parsed{};
        require_true(try_parse_sha256_hex(sha256_to_hex(single_shot), parsed), "Valid 64-hex parse failed");
        require_true(parsed == single_shot, "Hex roundtrip digest mismatch");
    }

    Sha256Digest dummy{};
    require_true(!try_parse_sha256_hex("abcd", dummy), "Short hex must fail");
    require_true(
        !try_parse_sha256_hex("zzzz6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1", dummy),
        "Non-hex character must fail");
    require_true(is_zero_sha256(Sha256Digest{}), "Default Sha256Digest must be recognized as zero");
}

GeneratedUnitAssetPackManifest test_unit_glb_generation_and_gltf_contract(const std::filesystem::path& asset_dir) {
    const GeneratedUnitAssetPackManifest manifest = generate_default_reference_unit_assets(asset_dir);
    require_true(manifest.assets.size() == 9U, "Expected 9 reference unit .glb assets");
    require_true(std::filesystem::exists(manifest.manifest_sha256_path), "manifest.sha256 missing");
    require_true(std::filesystem::exists(manifest.catalog_index_toml_path), "catalog_index.toml missing");

    // Verify deterministic bit-identical regeneration.
    const std::vector<UnitGlbBuildSpec> specs = default_reference_unit_asset_specs();
    require_true(specs.size() == manifest.assets.size(), "Reference spec count mismatch");

    float worst_rel_err = 0.0f;

    for (std::size_t i = 0; i < manifest.assets.size(); ++i) {
        const GeneratedUnitAssetEntry& entry = manifest.assets[i];
        const UnitGlbBuildSpec& spec = specs[i];

        require_true(!is_zero_sha256(entry.sha256), "Generated asset SHA-256 must be non-zero");
        require_true(std::filesystem::exists(entry.glb_path), "Generated .glb file missing: " + entry.glb_path.string());

        const std::vector<std::uint8_t> disk_bytes = read_file_bytes(entry.glb_path);
        require_true(disk_bytes.size() == entry.byte_size, "Manifest byte_size mismatch for " + entry.slug);
        require_true(compute_sha256(disk_bytes) == entry.sha256, "Disk .glb SHA-256 mismatch for " + entry.slug);

        const std::vector<std::uint8_t> regen_bytes = build_unit_glb_bytes(spec);
        require_true(regen_bytes == disk_bytes, "Non-deterministic .glb generation for " + entry.slug);

        // Parse through real `CesiumGltfReader` across `our_cesium_tiles` (`FIL-03` boundary)!
        const CpuDecodedUnitGlb decoded = decode_unit_glb_bytes(disk_bytes.data(), disk_bytes.size());
        require_true(!decoded.mesh_payload.primitives.empty(), "Zero primitives decoded for " + entry.slug);
        require_true(decoded.mesh_payload.images.size() == 1U, "Expected 1 embedded PBR PNG texture for " + entry.slug);
        require_true(
            decoded.mesh_payload.images[0].width == 64U && decoded.mesh_payload.images[0].height == 64U,
            "Unexpected PBR atlas dimensions for " + entry.slug);
        require_true(
            decoded.total_triangle_count >= 24U && decoded.total_triangle_count <= 15000U,
            "Triangle count outside [24, 15000] budget for " + entry.slug);

        // Exit Criterion ①: AABB half-extents in FLU must match `proxy_box_half_extents_m` within `<= ±10%`!
        for (int axis = 0; axis < 3; ++axis) {
            const float target_h = entry.target_flu_half_extents_m[axis];
            const float actual_h = decoded.flu_half_extents_m[axis];
            const float rel_err = std::abs(actual_h - target_h) / target_h;
            worst_rel_err = std::max(worst_rel_err, rel_err);
            require_true(
                rel_err <= 0.10f,
                "FLU half-extent error > 10% on " + entry.slug + " axis " + std::to_string(axis) +
                    " (target=" + std::to_string(target_h) + ", actual=" + std::to_string(actual_h) + ")");
        }

        // Verify vertical pivot rule (`COMBAT_UNITS_AND_3D_ASSETS.md §4.2`).
        if (entry.pivot_mode == UnitGlbPivotMode::GroundContact) {
            require_true(
                std::abs(decoded.gltf_aabb_min[1]) <= 1e-3f && std::abs(decoded.flu_aabb_min[2]) <= 1e-3f,
                "GroundContact asset must sit on y_gltf = 0 / z_flu = 0: " + entry.slug);
        } else {
            for (int axis = 0; axis < 3; ++axis) {
                const float center = 0.5f * (decoded.flu_aabb_min[axis] + decoded.flu_aabb_max[axis]);
                require_true(
                    std::abs(center) <= 1e-3f,
                    "CenterOfMass asset must be centered at [0,0,0]: " + entry.slug);
            }
        }

        // Verify reserved performance node conventions (`COMBAT_UNITS_AND_3D_ASSETS.md §4.3`).
        switch (spec.archetype) {
        case UnitGlbArchetype::FixedWingUav:
        case UnitGlbArchetype::LoiteringMunition:
            require_true(has_node_with_prefix(decoded.node_names, "prop_"), "UAV missing prop_* node");
            require_true(has_node_with_prefix(decoded.node_names, "gimbal_"), "UAV missing gimbal_* node");
            break;
        case UnitGlbArchetype::MobileSamLauncher:
            require_true(has_node_with_prefix(decoded.node_names, "turret_yaw"), "SAM missing turret_yaw node");
            require_true(has_node_with_prefix(decoded.node_names, "gun_pitch"), "SAM missing gun_pitch node");
            break;
        case UnitGlbArchetype::GroundRadarSite:
            require_true(has_node_with_prefix(decoded.node_names, "rotor_"), "Radar missing rotor_* node");
            break;
        case UnitGlbArchetype::SurfaceVessel:
            require_true(has_node_with_prefix(decoded.node_names, "turret_yaw"), "USV missing turret_yaw node");
            require_true(has_node_with_prefix(decoded.node_names, "rotor_"), "USV missing rotor_* node");
            break;
        case UnitGlbArchetype::SubsurfaceUuv:
            require_true(has_node_with_prefix(decoded.node_names, "prop_"), "UUV missing prop_* node");
            break;
        case UnitGlbArchetype::OrbitalSatellite:
            require_true(has_node_with_prefix(decoded.node_names, "gimbal_"), "Satellite missing gimbal_* node");
            break;
        case UnitGlbArchetype::CivilianFacility:
            require_true(!decoded.node_names.empty(), "Facility missing root node name");
            break;
        }
    }

    // Verify `manifest.sha256` line format (`<64-hex>  <64-hex>.glb`).
    {
        std::ifstream mfs(manifest.manifest_sha256_path);
        std::string line;
        std::size_t count = 0U;
        while (std::getline(mfs, line)) {
            if (line.empty()) {
                continue;
            }
            require_true(
                line.size() == 64U + 2U + 68U && line.substr(64U, 2U) == "  ",
                "Invalid sha256sum line format: " + line);
            const std::string hex = line.substr(0U, 64U);
            const std::string fname = line.substr(66U);
            require_true(fname == hex + ".glb", "Filename in manifest.sha256 must match content hash");
            ++count;
        }
        require_true(count == manifest.assets.size(), "manifest.sha256 line count mismatch");
    }

    // Verify `decode_unit_glb_bytes` Fail-Fast rejects malformed GLB payloads without crossing dylib with raw exception.
    {
        const std::array<std::uint8_t, 32> garbage = {1, 2, 3, 4, 5, 6, 7, 8};
        CpuDecodedUnitGlb out{};
        std::string err;
        const AbiStatus st = decode_unit_glb_bytes_abi(garbage.data(), garbage.size(), out, err);
        require_true(st != AbiStatus::Ok && !err.empty(), "Corrupt GLB magic must be rejected Fail-Fast");
    }

    std::cout << "[2.1b.2a] Verified 9 multi-domain .glb assets via CesiumGltfReader (max FLU AABB error = "
              << (worst_rel_err * 100.0f) << "% <= 10.0%)\n";
    return manifest;
}

void test_disk_lru_cache_quota_and_tamper(
    const std::filesystem::path& temp_root,
    const GeneratedUnitAssetPackManifest& manifest) {
    // 1. Physical separation guard against `.ourdem` DEM cache directories (`OPERATIONS_AND_CONFIG.md §4.1`).
    {
        std::shared_ptr<DiskAssetLruCache> bad_cache;
        std::string err;
        const AbiStatus st1 =
            DiskAssetLruCache::create_abi({temp_root / "server_dem.ourdem", 1024ULL * 1024ULL}, bad_cache, err);
        require_true(
            st1 == AbiStatus::InvalidArgument && !bad_cache && !err.empty(),
            "Cache path ending in .ourdem must be rejected Fail-Fast via AbiStatus");

        const std::filesystem::path polluted_dir = temp_root / "polluted_dem_dir";
        std::filesystem::create_directories(polluted_dir);
        {
            std::ofstream ofs(polluted_dir / "n24e121.ourdem", std::ios::binary);
            ofs << "DEM";
        }
        err.clear();
        const AbiStatus st2 = DiskAssetLruCache::create_abi({polluted_dir, 1024ULL * 1024ULL}, bad_cache, err);
        require_true(
            st2 == AbiStatus::RuntimeError && !bad_cache && !err.empty(),
            "Directory containing .ourdem file must be rejected Fail-Fast via AbiStatus");
    }

    // Load all 9 generated `.glb` payloads into memory to drive LRU & tamper tests.
    std::vector<std::vector<std::uint8_t>> payloads(manifest.assets.size());
    for (std::size_t i = 0; i < manifest.assets.size(); ++i) {
        payloads[i] = read_file_bytes(manifest.assets[i].glb_path);
    }

    // Quota sized to hold at most 3 assets (`asset[0] + asset[1] + asset[2] + 32 bytes`, strictly `< 4` assets).
    const std::uint64_t tight_quota =
        manifest.assets[0].byte_size + manifest.assets[1].byte_size + manifest.assets[2].byte_size + 32ULL;
    require_true(
        tight_quota <
            manifest.assets[0].byte_size + manifest.assets[1].byte_size +
                manifest.assets[2].byte_size + manifest.assets[3].byte_size,
        "Tight quota setup must not fit 4 assets simultaneously");

    const std::filesystem::path cache_dir = temp_root / "m5_asset_cache";
    {
        auto cache_ptr = DiskAssetLruCache::create({cache_dir, tight_quota});
        DiskAssetLruCache& cache = *cache_ptr;

        // 2. Write-side Fail-Fast guards (zero hash, empty payload, wrong SHA-256, aborted transaction, oversize).
        {
            const auto zero_res = cache.put(Sha256Digest{}, payloads[0]);
            require_true(zero_res.status == CachePutStatus::InvalidZeroHash, "Zero hash put must fail");

            const auto empty_res = cache.put(manifest.assets[0].sha256, {});
            require_true(empty_res.status == CachePutStatus::EmptyPayload, "Empty payload put must fail");

            // Wrong expected hash (feed asset[1] bytes under asset[0]'s hash): must delete temp file before rename!
            const auto mismatch_res = cache.put(manifest.assets[0].sha256, payloads[1]);
            require_true(
                mismatch_res.status == CachePutStatus::IntegrityFailure,
                "Write-time SHA-256 mismatch must Fail-Fast before rename");
            require_true(
                !cache.contains_index_entry(manifest.assets[0].sha256),
                "Mismatched staging write must never enter cache index");
            require_true(cache.measure_actual_disk_bytes() == 0U, "Staging temp file must be cleaned up on mismatch");

            // Aborted streaming transaction (simulating `2.1b.2b` `AbortToken` mid-download cancellation):
            {
                auto tx = cache.begin_write(manifest.assets[0].sha256);
                require_true(tx.write_chunk(payloads[0].data(), payloads[0].size() / 2U), "Partial chunk write failed");
                // Let `tx` go out of scope without `commit()` -> RAII must delete staging `.tmp`!
            }
            require_true(cache.measure_actual_disk_bytes() == 0U, "Aborted StagingTransaction leaked temp bytes");

            // Oversize single payload (`> tight_quota`):
            std::vector<std::uint8_t> huge(static_cast<std::size_t>(tight_quota + 128ULL), 0x42U);
            const Sha256Digest huge_hash = compute_sha256(huge);
            const auto over_res = cache.put(huge_hash, huge);
            require_true(over_res.status == CachePutStatus::ExceedsQuota, "Oversize single asset must be rejected");
            require_true(cache.measure_actual_disk_bytes() == 0U, "Oversize staging file must be deleted immediately");
            require_true(cache.stats().oversize_rejections == 1U, "oversize_rejections counter mismatch");
            require_true(cache.stats().integrity_failures == 1U, "integrity_failures counter mismatch");
        }

        // 3. Exit Criterion ②: Exact LRU promotion & strict `used_bytes <= quota_bytes` eviction under pressure.
        for (std::size_t i = 0; i < 3U; ++i) {
            const auto pr = cache.put(manifest.assets[i].sha256, payloads[i]);
            require_true(pr.ok(), "Initial put failed for asset " + std::to_string(i));
            require_true(
                cache.stats().used_bytes == cache.measure_actual_disk_bytes() &&
                    cache.stats().used_bytes <= tight_quota,
                "Disk accounting or quota invariant violated during initial fill");
        }
        require_true(cache.stats().entry_count == 3U, "Expected 3 cached assets");

        // Touch `asset[0]` via `get()` -> promotes `asset[0]` to MRU!
        // Order from MRU -> LRU is now: `[asset[0], asset[2], asset[1]]`, so `asset[1]` is the exact LRU victim!
        {
            const CacheGetResult hit0 = cache.get(manifest.assets[0].sha256);
            require_true(hit0.hit() && hit0.bytes == payloads[0], "Cache get(asset[0]) failed");
        }

        // Re-putting an already-cached item (`asset[2]`) at full quota must NOT evict `asset[0]` or `asset[1]`!
        {
            const auto reput = cache.put(manifest.assets[2].sha256, payloads[2]);
            require_true(reput.ok() && reput.evicted_entries == 0U, "Re-putting existing asset must not evict peers");
            require_true(cache.stats().entry_count == 3U, "Entry count changed on idempotent re-put");
        }
        // Order from MRU -> LRU is now: `[asset[2], asset[0], asset[1]]` -> `asset[1]` is STILL the oldest LRU!

        // Insert `asset[3]`: must evict `asset[1]` (oldest LRU) while keeping `asset[0]` and `asset[2]`!
        {
            const auto pr3 = cache.put(manifest.assets[3].sha256, payloads[3]);
            require_true(pr3.ok() && pr3.evicted_entries >= 1U, "Inserting asset[3] must evict LRU entry");
            require_true(
                !cache.contains_index_entry(manifest.assets[1].sha256) &&
                    !std::filesystem::exists(cache.blob_path_for(manifest.assets[1].sha256)),
                "Least-recently-used asset[1] was not evicted first");
            require_true(
                cache.contains_index_entry(manifest.assets[0].sha256) &&
                    cache.contains_index_entry(manifest.assets[2].sha256) &&
                    cache.contains_index_entry(manifest.assets[3].sha256),
                "MRU entries asset[0]/asset[2]/asset[3] should remain resident");
            require_true(cache.get(manifest.assets[1].sha256).status == CacheGetStatus::Miss, "Evicted asset[1] must miss");
        }

        // Stream remaining assets `4..8` in multi-chunk mode to stress continuous LRU eviction under `tight_quota`.
        for (std::size_t i = 4U; i < manifest.assets.size(); ++i) {
            auto tx = cache.begin_write(manifest.assets[i].sha256);
            const std::size_t split = payloads[i].size() / 3U;
            require_true(tx.write_chunk(payloads[i].data(), split), "Chunk 1 write failed");
            require_true(
                tx.write_chunk(payloads[i].data() + split, payloads[i].size() - split),
                "Chunk 2 write failed");
            const CachePutResult cr = tx.commit();
            require_true(cr.ok(), "Chunked commit failed for asset " + std::to_string(i));

            const DiskAssetCacheStats st = cache.stats();
            const std::uint64_t disk_now = cache.measure_actual_disk_bytes();
            require_true(
                st.used_bytes == disk_now && disk_now <= tight_quota,
                "Disk bytes exceeded quota_bytes during LRU churn");
        }

        // 4. Exit Criterion ③: 1-bit disk corruption / tamper MUST be caught Fail-Fast and evicted immediately!
        const Sha256Digest target_hash = manifest.assets.back().sha256;
        const std::filesystem::path target_blob = cache.blob_path_for(target_hash);
        require_true(std::filesystem::exists(target_blob), "Target blob missing before tamper test");

        {
            std::vector<std::uint8_t> tampered = read_file_bytes(target_blob);
            require_true(tampered.size() > 64U, "Unexpected tiny blob");
            // Flip exactly ONE bit in the middle of the `.glb` binary payload on disk!
            tampered[tampered.size() / 2U] ^= 0x01U;
            std::ofstream ofs(target_blob, std::ios::binary | std::ios::trunc);
            ofs.write(reinterpret_cast<const char*>(tampered.data()), static_cast<std::streamsize>(tampered.size()));
        }

        const std::uint64_t failures_before = cache.stats().integrity_failures;
        const CacheGetResult tampered_read = cache.get(target_hash);
        require_true(
            tampered_read.status == CacheGetStatus::IntegrityFailure && tampered_read.bytes.empty(),
            "1-bit tampered .glb must Fail-Fast with IntegrityFailure and return zero corrupt bytes");
        require_true(
            cache.stats().integrity_failures == failures_before + 1U,
            "integrity_failures counter must increment on read-time tamper");
        require_true(
            !cache.contains_index_entry(target_hash) && !std::filesystem::exists(target_blob),
            "Tampered blob file and index entry must be purged immediately");
        require_true(
            cache.stats().used_bytes == cache.measure_actual_disk_bytes(),
            "used_bytes accounting drifted after tamper eviction");
    }

    // 5. Restart persistence, orphan staging cleanup, and quota-shrink eviction on reopen.
    {
        std::ofstream orphan(cache_dir / "staging" / "crashed_download.tmp", std::ios::binary);
        orphan << "partial_bytes";
    }
    const std::uint64_t shrunk_quota = manifest.assets[7].byte_size + 16ULL;
    {
        auto reopened = DiskAssetLruCache::create({cache_dir, shrunk_quota});
        const DiskAssetCacheStats st = reopened->stats();
        const std::uint64_t actual_disk = reopened->measure_actual_disk_bytes();
        require_true(
            !std::filesystem::exists(cache_dir / "staging" / "crashed_download.tmp"),
            "Orphaned staging .tmp file must be purged on cache startup");
        require_true(
            st.used_bytes == actual_disk && actual_disk <= shrunk_quota,
            "Reopened cache failed to enforce shrunk quota_bytes");
    }

    std::cout << "[2.1b.2a] Verified DiskAssetLruCache (.ourdem isolation, atomic SHA-256 commit, strict quota <= "
              << tight_quota << " B LRU eviction, and 1-bit disk tamper Fail-Fast purge)\n";
}

#if defined(__APPLE__)
void test_macos_dylib_symbol_isolation() {
    for (const char* lib_path : {OUR_CESIUM_TILES_LIB_PATH, OUR_UNIT_ASSET_GEN_LIB_PATH}) {
        const std::string cmd = std::string("nm -gU \"") + lib_path + "\"";
        FILE* pipe = ::popen(cmd.c_str(), "r");
        require_true(pipe != nullptr, "Failed to invoke nm -gU on " + std::string(lib_path));
        char line[1024];
        std::size_t exported_count = 0U;
        while (std::fgets(line, sizeof(line), pipe) != nullptr) {
            const std::string s(line);
            if (s.find(" T ") != std::string::npos || s.find(" S ") != std::string::npos) {
                require_true(
                    s.find("__ZN3our8viewport") != std::string::npos ||
                        s.find("__ZNK3our8viewport") != std::string::npos,
                    "Third-party symbol leaked from " + std::string(lib_path) + ": " + s);
                ++exported_count;
            }
        }
        const int rc = ::pclose(pipe);
        require_true(rc == 0 && exported_count > 0U, "nm -gU check failed for " + std::string(lib_path));
    }
    std::cout << "[2.1b.2a] Verified macOS dylib symbol isolation (zero third-party exports in our_cesium_tiles & our_unit_asset_gen)\n";
}
#endif

} // namespace

int main() {
    try {
        ScopedTempDir temp("our_unit_asset_cache_2_1b_2a");
        test_sha256_fips_vectors();
        const auto manifest = test_unit_glb_generation_and_gltf_contract(temp.path / "generated_assets");
        test_disk_lru_cache_quota_and_tamper(temp.path, manifest);
#if defined(__APPLE__)
        test_macos_dylib_symbol_isolation();
#endif
        std::cout << "[unit_asset_cache_lru_test] ALL 2.1b.2a CHECKS PASSED.\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& ex) {
        std::cerr << "[unit_asset_cache_lru_test] FAILED: " << ex.what() << "\n";
        return EXIT_FAILURE;
    }
}
