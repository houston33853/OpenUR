use std::sync::LazyLock;
use proptest::prelude::*;
use sha2::{Digest, Sha256};

use our_spatial::{
    ecef_to_lla, encode_ourdem_v1, lla_to_ecef, orientation_from_enu_heading_pitch,
    raymarch_los_reference, step_kinematics_with_env, DemTile, DemTileKey, DemTileStore,
    DemWaterSpec, EnvProvider, KinematicEnvelope, KinematicsComponent, LlaCoord, LocalEnuFrame,
    MobilityDomain, MotionIntent, SpaceZoneId, SpatialError, TransformEcef, OURDEM_HEADER_BYTES,
};

/// Build a rugged `257 × 257` multi-peak mountain + valley + coastal seamount DEM tile for `(lat, lon)`.
fn build_rugged_test_tile(lat_floor: i16, lon_floor: i16, coastal: bool) -> DemTile {
    let key = DemTileKey::try_new(0, lat_floor, lon_floor).unwrap();
    let rows = 257u32;
    let cols = 257u32;
    let mut posts = Vec::with_capacity((rows * cols) as usize);
    let mut water_mask = Vec::with_capacity((rows * cols) as usize);

    for r in 0..rows {
        let u = (r as f64) / ((rows - 1) as f64);
        for c in 0..cols {
            let v = (c as f64) / ((cols - 1) as f64);
            if coastal && v > 0.65 {
                // Ocean basin with an underwater seamount rising from `-700 m` up to `-80 m`:
                let dx = u - 0.5;
                let dy = v - 0.82;
                let seamount = 620.0 * libm::exp(-(dx * dx + dy * dy) / 0.008);
                posts.push((-700.0 + seamount) as f32);
                water_mask.push(true);
            } else {
                // Twin mountain ridges + rolling foothills (`50 m` .. `2,600 m`):
                let r1 = 2_100.0 * libm::exp(-((u - 0.30) * (u - 0.30)) / 0.004);
                let r2 = 1_750.0 * libm::exp(-((u - 0.72) * (u - 0.72)) / 0.003);
                let hills = 180.0 * (1.0 + libm::sin(u * 19.0) * libm::cos(v * 17.0));
                posts.push((40.0 + r1 + r2 + hills) as f32);
                water_mask.push(false);
            }
        }
    }

    let spec = if coastal {
        DemWaterSpec::CoastalMask {
            water_surface_m: 0.0,
            is_water: &water_mask,
        }
    } else {
        DemWaterSpec::AllDry
    };
    let (bytes, sha) = encode_ourdem_v1(key, rows, cols, &posts, spec).unwrap();
    DemTile::from_ourdem_bytes(&bytes, Some(sha)).unwrap()
}

#[test]
fn non_canonical_water_mask_trailing_bits_rejected() {
    // `3 × 3 = 9` posts -> `water_mask` is 2 bytes (`9` used bits, `7` trailing bits in byte 1).
    let key = DemTileKey::try_new(0, 24, 121).unwrap();
    let posts = [10.0_f32; 9];
    let mask = [true, false, true, false, false, true, false, false, true];
    let (mut bytes, _) = encode_ourdem_v1(
        key,
        3,
        3,
        &posts,
        DemWaterSpec::CoastalMask {
            water_surface_m: 0.0,
            is_water: &mask,
        },
    )
    .unwrap();

    // Set an unused padding bit (`bit 7` of last mask byte) AND recompute valid SHA-256 so we
    // specifically test canonical padding rejection rather than checksum rejection!
    let last_idx = bytes.len() - 1;
    bytes[last_idx] |= 0b1000_0000;
    let mut hasher = Sha256::new();
    hasher.update(&bytes[0..40]);
    hasher.update(&bytes[OURDEM_HEADER_BYTES..]);
    let new_sha: [u8; 32] = hasher.finalize().into();
    bytes[40..72].copy_from_slice(&new_sha);

    assert!(matches!(
        DemTile::from_ourdem_bytes(&bytes, None),
        Err(SpatialError::InvalidDemTile { .. })
    ));
}

#[test]
fn minmax_pyramid_never_underestimates_peak_or_overestimates_valley() {
    let tile = build_rugged_test_tile(24, 121, true);

    // Sample 100 interior points in sub-region `[24.20°..24.45°, 121.10°..121.50°]` and verify
    // `region_min_max_alt_m` strictly bounds every bilinear sample!
    let (r_min, r_max) = tile.region_min_max_alt_m(24.20, 24.45, 121.10, 121.50);
    for i in 0..=20 {
        for j in 0..=20 {
            let lat = 24.20 + (i as f64) * (0.25 / 20.0);
            let lon = 121.10 + (j as f64) * (0.40 / 20.0);
            let s = tile.sample_lla(
                SpaceZoneId::GLOBAL,
                LlaCoord::from_degrees(lat, lon, 0.0).unwrap(),
            );
            assert!(
                s.terrain_alt_m >= r_min - 1e-6 && s.terrain_alt_m <= r_max + 1e-6,
                "sample {} outside pyramid bounds [{}, {}]",
                s.terrain_alt_m,
                r_min,
                r_max
            );
        }
    }
}

#[test]
fn earliest_peak_is_reported_when_multiple_ridges_block_ray() {
    let mut store = DemTileStore::try_new(0, 64 * 1024 * 1024).unwrap();
    store
        .mount_tile(build_rugged_test_tile(24, 121, true))
        .unwrap();

    // Ray from `24.05° N` (South of both `24.30°` and `24.72°` ridges) to `24.95° N` at `alt = 500 m`:
    // Midpoint `t = 0.5` (`24.50°`) is in the valley or near Ridge #2, while Ridge #1 (`24.30°`, `2,100 m` tall)
    // blocks the ray much earlier around `t ≈ 0.22..0.32`!
    let p_south = lla_to_ecef(LlaCoord::from_degrees(24.05, 121.25, 500.0).unwrap());
    let p_north = lla_to_ecef(LlaCoord::from_degrees(24.95, 121.25, 500.0).unwrap());

    let fast = store
        .query_los(SpaceZoneId::GLOBAL, p_south, SpaceZoneId::GLOBAL, p_north, 0.0)
        .unwrap();
    let oracle = raymarch_los_reference(
        &store,
        SpaceZoneId::GLOBAL,
        p_south,
        SpaceZoneId::GLOBAL,
        p_north,
        0.0,
        20.0,
    )
    .unwrap();

    assert!(!fast.clear);
    assert!(!oracle.clear);
    let fast_t = fast.occluded_at_fraction.unwrap();
    let oracle_t = oracle.occluded_at_fraction.unwrap();
    assert!(
        (fast_t - oracle_t).abs() < 0.02,
        "quadtree hit_t {fast_t} diverged from 20m-step oracle hit_t {oracle_t}"
    );
}

#[test]
fn terrain_clamped_kinematics_climbs_mountain_and_reports_missing_tile() {
    let store: &DemTileStore = &SHARED_RUGGED_STORE;

    // 1. Ground UGV driving North up the southern flank of Ridge #1 (`24.20° -> 24.30° N`):
    let start_lla = LlaCoord::from_degrees(24.20, 121.25, 0.0).unwrap();
    let enu = LocalEnuFrame::from_lla(start_lla);
    let north_ori = orientation_from_enu_heading_pitch(&enu, 0.0, 0.0).unwrap();
    let ugv_env = KinematicEnvelope::try_new(-5.0, 25.0, 10.0, 10.0, 0.0, 1.0, 0.0, 4.0).unwrap();

    let mut ugv_tf =
        TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(start_lla), north_ori).unwrap();
    let mut ugv_kin = KinematicsComponent::stationary(MobilityDomain::Ground, ugv_env);

    for _ in 0..200 {
        let sample = step_kinematics_with_env(
            &mut ugv_tf,
            &mut ugv_kin,
            MotionIntent::try_new(1.0, 0.0, 0.0).unwrap(),
            store,
            0.0,
            0.05,
        )
        .unwrap();
        assert_eq!(sample.missing_tile_warning(), None);
        let cur_lla = ecef_to_lla(ugv_tf.pos_ecef()).unwrap();
        assert!(
            (cur_lla.alt_m() - sample.terrain_alt_m).abs() < 1e-3,
            "Ground UGV alt {} diverged from terrain {}",
            cur_lla.alt_m(),
            sample.terrain_alt_m
        );
    }

    // 2. Diving UAV over a `2,100 m` ridge MUST be clamped at the mountain surface, never underground:
    let crest_lla = LlaCoord::from_degrees(24.30, 121.25, 2_300.0).unwrap();
    let crest_enu = LocalEnuFrame::from_lla(crest_lla);
    let dive_ori = orientation_from_enu_heading_pitch(&crest_enu, 0.0, -0.6).unwrap();
    let uav_env =
        KinematicEnvelope::try_new(20.0, 150.0, 30.0, 30.0, 80.0, 1.0, 1.0, 4.0).unwrap();
    let mut uav_tf =
        TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(crest_lla), dive_ori).unwrap();
    let mut uav_kin = KinematicsComponent::stationary(MobilityDomain::Air, uav_env);

    for _ in 0..100 {
        let sample = step_kinematics_with_env(
            &mut uav_tf,
            &mut uav_kin,
            MotionIntent::try_new(1.0, 0.0, -1.0).unwrap(),
            store,
            0.0,
            0.05,
        )
        .unwrap();
        let cur_lla = ecef_to_lla(uav_tf.pos_ecef()).unwrap();
        assert!(
            cur_lla.alt_m() >= sample.occluding_surface_alt_m() - 1e-3,
            "Air UAV penetrated underground: alt {} < surface {}",
            cur_lla.alt_m(),
            sample.occluding_surface_alt_m()
        );
    }

    // 3. Stepping in an unmounted neighbor tile (`lat = 23.90° N`) surfaces explicit FallbackContour warning:
    let border_lla = LlaCoord::from_degrees(23.90, 121.25, 100.0).unwrap();
    let mut border_tf =
        TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(border_lla), north_ori).unwrap();
    let mut border_kin = KinematicsComponent::stationary(MobilityDomain::Ground, ugv_env);
    let warn_sample = step_kinematics_with_env(
        &mut border_tf,
        &mut border_kin,
        MotionIntent::HOLD_ZERO,
        store,
        0.0,
        0.05,
    )
    .unwrap();
    assert_eq!(
        warn_sample.missing_tile_warning(),
        Some(DemTileKey::try_new(0, 23, 121).unwrap())
    );
}

static SHARED_RUGGED_STORE: LazyLock<DemTileStore> = LazyLock::new(|| {
    let mut s = DemTileStore::try_new(0, 64 * 1024 * 1024).unwrap();
    s.mount_tile(build_rugged_test_tile(24, 121, true)).unwrap();
    s.mount_tile(build_rugged_test_tile(24, 120, false)).unwrap();
    s
});

proptest! {
    #![proptest_config(ProptestConfig::with_cases(250))]

    /// Step 1.1c.3 Core Verification: Across 250 random rays spanning 2 adjacent rugged coastal/mountain
    /// tiles (plus unmounted neighbor tiles), `DemTileStore::query_los` (Min-Max Quadtree) MUST
    /// agree with the fine `25 m`-step `raymarch_los_reference` ground-truth oracle!
    #[test]
    fn prop_quadtree_los_matches_fine_raymarch_oracle(
        lat_a in 23.8_f64..=25.2_f64,
        lon_a in 120.8_f64..=122.2_f64,
        alt_offset_a in 5.0_f64..=4_500.0_f64,
        lat_b in 23.8_f64..=25.2_f64,
        lon_b in 120.8_f64..=122.2_f64,
        alt_offset_b in 5.0_f64..=4_500.0_f64,
    ) {
        let store: &DemTileStore = &SHARED_RUGGED_STORE;

        // Place endpoints at `surface + alt_offset` so rays exercise grazing crests, blocked valleys,
        // high-altitude clear paths, cross-tile seams, AND unmounted fallback tiles (`lat < 24` or `>= 25`)!
        let probe_a = lla_to_ecef(LlaCoord::from_degrees(lat_a, lon_a, 0.0).unwrap());
        let surf_a = store.query_env(SpaceZoneId::GLOBAL, probe_a, 0.0).unwrap().occluding_surface_alt_m();
        let pos_a = lla_to_ecef(LlaCoord::from_degrees(lat_a, lon_a, surf_a + alt_offset_a).unwrap());

        let probe_b = lla_to_ecef(LlaCoord::from_degrees(lat_b, lon_b, 0.0).unwrap());
        let surf_b = store.query_env(SpaceZoneId::GLOBAL, probe_b, 0.0).unwrap().occluding_surface_alt_m();
        let pos_b = lla_to_ecef(LlaCoord::from_degrees(lat_b, lon_b, surf_b + alt_offset_b).unwrap());

        let quad_res = store
            .query_los(SpaceZoneId::GLOBAL, pos_a, SpaceZoneId::GLOBAL, pos_b, 0.0)
            .unwrap();
        let ref_res = raymarch_los_reference(
            store,
            SpaceZoneId::GLOBAL,
            pos_a,
            SpaceZoneId::GLOBAL,
            pos_b,
            0.0,
            25.0,
        )
        .unwrap();

        // Only allow ultra-grazing ambiguity within 0.5 m of crest height between discrete step phases;
        // if they ever disagree, verify with a 2 m ultra-fine reference check!
        if quad_res.clear != ref_res.clear {
            let ultra_ref = raymarch_los_reference(
                store,
                SpaceZoneId::GLOBAL,
                pos_a,
                SpaceZoneId::GLOBAL,
                pos_b,
                0.0,
                2.0,
            )
            .unwrap();
            prop_assert_eq!(
                quad_res.clear,
                ultra_ref.clear,
                "Quadtree LOS ({:?}) disagreed with 2m ultra-fine oracle ({:?}) from ({},{},{}) to ({},{},{})",
                quad_res, ultra_ref, lat_a, lon_a, surf_a + alt_offset_a, lat_b, lon_b, surf_b + alt_offset_b
            );
        }
    }
}
