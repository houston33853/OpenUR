use our_spatial::{
    encode_ourdem_v1, lla_to_ecef, DemTile, DemTileKey, DemTileStore, DemWaterSpec,
    ElevationSource, EnvProvider, LlaCoord, SpaceZoneId, SpatialError, OURDEM_HEADER_BYTES,
};

#[test]
fn ourdem_roundtrip_dry_basin_and_coastal_bilinear_sampling() {
    // 1. Dry inland depression (Turpan Basin `-154 m` to `+800 m` hills): MUST remain dry (`water = None`)!
    let turpan_key = DemTileKey::try_new(0, 42, 89).unwrap();
    let rows = 65u32;
    let cols = 65u32;
    let mut dry_posts = Vec::with_capacity((rows * cols) as usize);
    for r in 0..rows {
        for c in 0..cols {
            let h = -154.0 + (r as f32) * 12.0 + (c as f32) * 3.0;
            dry_posts.push(h);
        }
    }
    let (dry_bytes, dry_sha) =
        encode_ourdem_v1(turpan_key, rows, cols, &dry_posts, DemWaterSpec::AllDry).unwrap();
    let dry_tile = DemTile::from_ourdem_bytes(&dry_bytes, Some(dry_sha)).unwrap();
    assert_eq!(dry_tile.key(), turpan_key);
    assert!((dry_tile.min_alt_m() - (-154.0)).abs() < 0.05);

    let basin_floor = dry_tile.sample_lla(
        SpaceZoneId::GLOBAL,
        LlaCoord::from_degrees(42.0, 89.0, 0.0).unwrap(),
    );
    assert_eq!(basin_floor.water_surface_alt_m, None);
    assert!((basin_floor.terrain_alt_m - (-154.0)).abs() < 0.05);
    assert!(basin_floor.surface_slope_rad > 0.0);

    // 2. Coastal island + trench (`lon < 121.5°` = rising island, `lon >= 121.5°` = `-500 m` ocean):
    let coast_key = DemTileKey::try_new(0, 24, 121).unwrap();
    let mut coast_posts = Vec::with_capacity((rows * cols) as usize);
    let mut water_flags = Vec::with_capacity((rows * cols) as usize);
    for r in 0..rows {
        for c in 0..cols {
            if c < 32 {
                coast_posts.push(50.0 + (r as f32) * 20.0);
                water_flags.push(false);
            } else {
                coast_posts.push(-500.0);
                water_flags.push(true);
            }
        }
    }
    let (coast_bytes, coast_sha) = encode_ourdem_v1(
        coast_key,
        rows,
        cols,
        &coast_posts,
        DemWaterSpec::CoastalMask {
            water_surface_m: 0.0,
            is_water: &water_flags,
        },
    )
    .unwrap();
    let coast_tile = DemTile::from_ourdem_bytes(&coast_bytes, Some(coast_sha)).unwrap();

    let land_sample = coast_tile.sample_lla(
        SpaceZoneId::GLOBAL,
        LlaCoord::from_degrees(24.5, 121.2, 100.0).unwrap(),
    );
    assert_eq!(land_sample.water_surface_alt_m, None);
    assert!(land_sample.terrain_alt_m > 500.0);

    let sea_sample = coast_tile.sample_lla(
        SpaceZoneId::GLOBAL,
        LlaCoord::from_degrees(24.5, 121.8, -50.0).unwrap(),
    );
    assert_eq!(sea_sample.water_surface_alt_m, Some(0.0));
    assert!((sea_sample.terrain_alt_m - (-500.0)).abs() < 0.05);
    assert!(!sea_sample.gnss_available);
}

#[test]
fn sha256_and_binary_corruption_fail_fast() {
    let key = DemTileKey::try_new(0, 10, 20).unwrap();
    let posts = [100.0_f32; 16];
    let (bytes, sha) = encode_ourdem_v1(key, 4, 4, &posts, DemWaterSpec::AllDry).unwrap();

    // 1-bit flip in elevation sample payload MUST fail SHA-256!
    let mut corrupted_payload = bytes.clone();
    corrupted_payload[OURDEM_HEADER_BYTES + 3] ^= 0x01;
    assert_eq!(
        DemTile::from_ourdem_bytes(&corrupted_payload, None),
        Err(SpatialError::DemChecksumMismatch)
    );

    // 1-bit flip in header metadata (`lat_deg_floor`) MUST ALSO fail SHA-256!
    let mut corrupted_header = bytes.clone();
    corrupted_header[10] ^= 0x01;
    assert_eq!(
        DemTile::from_ourdem_bytes(&corrupted_header, None),
        Err(SpatialError::DemChecksumMismatch)
    );

    // Mismatched external `expected_sha256` MUST fail fast!
    let mut wrong_expected = sha;
    wrong_expected[0] ^= 0xFF;
    assert_eq!(
        DemTile::from_ourdem_bytes(&bytes, Some(wrong_expected)),
        Err(SpatialError::DemChecksumMismatch)
    );

    // Truncated buffer MUST fail fast!
    assert!(matches!(
        DemTile::from_ourdem_bytes(&bytes[..bytes.len() - 1], None),
        Err(SpatialError::InvalidDemTile { .. })
    ));

    // Bad magic MUST fail fast!
    let mut bad_magic = bytes.clone();
    bad_magic[0] = b'X';
    assert!(matches!(
        DemTile::from_ourdem_bytes(&bad_magic, None),
        Err(SpatialError::InvalidDemTile { .. })
    ));
}

#[test]
fn lru_quota_eviction_and_local_cache_dir_loading() {
    let make_tile = |lat: i16, lon: i16, alt: f32| -> (DemTileKey, Vec<u8>, [u8; 32], DemTile) {
        let k = DemTileKey::try_new(0, lat, lon).unwrap();
        let posts = vec![alt; 32 * 32];
        let (bytes, sha) = encode_ourdem_v1(k, 32, 32, &posts, DemWaterSpec::AllDry).unwrap();
        let tile = DemTile::from_ourdem_bytes(&bytes, Some(sha)).unwrap();
        (k, bytes, sha, tile)
    };

    let (key_a, bytes_a, sha_a, tile_a) = make_tile(20, 110, 100.0);
    let (key_b, bytes_b, _sha_b, tile_b) = make_tile(21, 110, 200.0);
    let (key_c, _bytes_c, _sha_c, tile_c) = make_tile(22, 110, 300.0);

    let single_size = tile_a.resident_bytes();
    // Quota strictly fits at most 2 tiles (`2 * single_size`):
    let mut store = DemTileStore::try_new(0, single_size * 2).unwrap();

    assert!(store.mount_tile(tile_a).unwrap().is_empty());
    assert!(store.mount_tile(tile_b).unwrap().is_empty());
    assert_eq!(store.mounted_tile_count(), 2);
    assert!(store.resident_bytes() <= store.max_quota_bytes());

    // Touch `key_a` so `key_b` becomes Least-Recently-Used:
    assert!(store.touch_tile(key_a));

    // Mounting `tile_c` MUST deterministically evict `key_b` while keeping `key_a`!
    let evicted = store.mount_tile(tile_c).unwrap();
    assert_eq!(evicted, vec![key_b]);
    assert!(store.contains_tile(key_a));
    assert!(!store.contains_tile(key_b));
    assert!(store.contains_tile(key_c));
    assert!(store.resident_bytes() <= store.max_quota_bytes());

    // Querying `key_a` returns AuthoritativeDem; querying evicted `key_b` returns explicit FallbackContour!
    let pos_a = lla_to_ecef(LlaCoord::from_degrees(20.5, 110.5, 500.0).unwrap());
    let samp_a = store.query_env(SpaceZoneId::GLOBAL, pos_a, 0.0).unwrap();
    assert_eq!(samp_a.source, ElevationSource::AuthoritativeDem);
    assert!((samp_a.terrain_alt_m - 100.0).abs() < 0.05);

    let pos_b = lla_to_ecef(LlaCoord::from_degrees(21.5, 110.5, 500.0).unwrap());
    let samp_b = store.query_env(SpaceZoneId::GLOBAL, pos_b, 0.0).unwrap();
    assert_eq!(
        samp_b.source,
        ElevationSource::FallbackContour {
            missing_tile: key_b
        }
    );

    // Local cache directory loading & corrupted-file Fail-Fast test:
    let tmp_dir = std::env::temp_dir().join(format!("ourdem_test_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();

    // Missing file on disk -> returns `Ok(false)` cleanly without panicking:
    assert!(!store
        .load_tile_from_cache_dir(&tmp_dir, key_b, None)
        .unwrap());

    // Write valid `key_a` and corrupted `key_b` to `tmp_dir`:
    std::fs::write(tmp_dir.join(key_a.canonical_filename()), &bytes_a).unwrap();
    let mut bad_bytes_b = bytes_b;
    bad_bytes_b[80] ^= 0x55;
    std::fs::write(tmp_dir.join(key_b.canonical_filename()), &bad_bytes_b).unwrap();

    let mut disk_store = DemTileStore::try_new(0, single_size * 2).unwrap();
    assert!(disk_store
        .load_tile_from_cache_dir(&tmp_dir, key_a, Some(sha_a))
        .unwrap());
    assert_eq!(
        disk_store.load_tile_from_cache_dir(&tmp_dir, key_b, None),
        Err(SpatialError::DemChecksumMismatch)
    );

    let _ = std::fs::remove_dir_all(&tmp_dir);
}
