//! Criterion benchmark suite for Node `1.1c` Exit Criteria (`ROADMAP.md §1.1c`):
//! - Regional `30 m` resolution (`3601 × 3601` posts = `1° × 1°` SRTM1 / Copernicus GLO-30 scale)
//!   authoritative `.ourdem` tile package;
//! - Terrain clamping (`step_kinematics_with_env`) + `10,000` mixed 3D terrain LOS occlusion
//!   queries/sec budget verification (`20 Hz` single-tick budget = `50 ms`, i.e. `500` LOS queries
//!   per tick = `10,000` queries/sec; we benchmark a full batch of `10,000` LOS queries directly!).

use std::hint::black_box;
use std::time::Duration;

use criterion::{criterion_group, criterion_main, Criterion};
use our_spatial::{
    encode_ourdem_v1, lla_to_ecef, orientation_from_enu_heading_pitch, step_kinematics_with_env,
    DemTile, DemTileKey, DemTileStore, DemWaterSpec, EcefPos, EnvProvider, KinematicEnvelope,
    KinematicsComponent, LlaCoord, LocalEnuFrame, MobilityDomain, MotionIntent, SpaceZoneId,
    TransformEcef,
};

struct SplitMix64(u64);

impl SplitMix64 {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn range_f64(&mut self, lo: f64, hi: f64) -> f64 {
        let unit = (self.next_u64() >> 11) as f64 * (1.0 / ((1u64 << 53) as f64));
        lo + unit * (hi - lo)
    }
}

/// Synthesize a full `30 m` resolution (`3601 × 3601` = 12,967,201 posts, `1° × 1°`) mountainous
/// and coastal `.ourdem` v1 tile (`~26.3 MB` encoded, verified via SHA-256).
fn build_30m_1deg_tile(lat_floor: i16, lon_floor: i16) -> DemTile {
    const ROWS: u32 = 3_601;
    const COLS: u32 = 3_601;
    let count = (ROWS * COLS) as usize;
    let mut posts = Vec::with_capacity(count);
    let mut water_mask = Vec::with_capacity(count);

    // Fast separable ridge + undulating terrain + coastal shelf synthesis:
    let mut row_profile = Vec::with_capacity(ROWS as usize);
    for r in 0..ROWS {
        let u = (r as f64) / ((ROWS - 1) as f64);
        let main_ridge = 2_350.0 * libm::exp(-((u - 0.38) * (u - 0.38)) / 0.005);
        let north_ridge = 1_650.0 * libm::exp(-((u - 0.74) * (u - 0.74)) / 0.003);
        let wave_u = libm::sin(u * 23.0);
        row_profile.push((main_ridge + north_ridge, wave_u));
    }

    let mut col_wave = Vec::with_capacity(COLS as usize);
    for c in 0..COLS {
        let v = (c as f64) / ((COLS - 1) as f64);
        col_wave.push((v, libm::cos(v * 19.0)));
    }

    for &(ridge_h, wu) in &row_profile {
        for &(v, wv) in &col_wave {
            if v > 0.78 {
                // Coastal strait & continental shelf (`-450 m` .. `-20 m`):
                let depth = -40.0 - (v - 0.78) * 1_800.0 + 35.0 * wu * wv;
                posts.push(depth as f32);
                water_mask.push(true);
            } else {
                let coastal_taper = ((0.78 - v) / 0.15).clamp(0.0, 1.0);
                let h = (25.0 + ridge_h * coastal_taper + 160.0 * (1.0 + wu * wv)) * coastal_taper;
                posts.push(h as f32);
                water_mask.push(false);
            }
        }
    }

    let key = DemTileKey::try_new(0, lat_floor, lon_floor).unwrap();
    let (bytes, sha) = encode_ourdem_v1(
        key,
        ROWS,
        COLS,
        &posts,
        DemWaterSpec::CoastalMask {
            water_surface_m: 0.0,
            is_water: &water_mask,
        },
    )
    .unwrap();
    DemTile::from_ourdem_bytes(&bytes, Some(sha)).unwrap()
}

fn bench_dem_los_30m(c: &mut Criterion) {
    let tile_30m = build_30m_1deg_tile(24, 121);
    let mut store = DemTileStore::try_new(0, 128 * 1024 * 1024).unwrap();
    store.mount_tile(tile_30m).unwrap();

    // Generate 10,000 realistic tactical/operational LOS pairs (`5 km` .. `90 km` slant range,
    // mixing high-altitude ISR/Relay clear paths, valley-to-valley blocked paths, coastal radar,
    // and 5% cross-border missing-tile queries):
    let mut rng = SplitMix64(0x11C4_3030_BEEF_2026);
    let mut los_pairs: Vec<(EcefPos, EcefPos)> = Vec::with_capacity(10_000);
    for i in 0..10_000 {
        let (lat_a, lon_a, agl_a, lat_b, lon_b, agl_b) = if i % 20 == 0 {
            // 5% cross into unmounted tile `lat = 23.8°..23.99°` to exercise FallbackContour path
            (
                rng.range_f64(23.85, 24.15),
                rng.range_f64(121.05, 121.90),
                rng.range_f64(50.0, 2_500.0),
                rng.range_f64(24.05, 24.45),
                rng.range_f64(121.05, 121.90),
                rng.range_f64(50.0, 2_500.0),
            )
        } else if i % 3 == 0 {
            // Airborne ISR / Relay UAV (`1,800..4,500 m` AGL) to ground/valley unit (`10..150 m` AGL)
            let la = rng.range_f64(24.05, 24.95);
            let loa = rng.range_f64(121.05, 121.95);
            let lb = (la + rng.range_f64(-0.35, 0.35)).clamp(24.02, 24.98);
            let lob = (loa + rng.range_f64(-0.35, 0.35)).clamp(121.02, 121.98);
            (
                la,
                loa,
                rng.range_f64(1_800.0, 4_500.0),
                lb,
                lob,
                rng.range_f64(10.0, 150.0),
            )
        } else {
            // Low-altitude tactical / ground / coastal (`5..400 m` AGL, `3..40 km` range)
            let la = rng.range_f64(24.05, 24.95);
            let loa = rng.range_f64(121.05, 121.95);
            let lb = (la + rng.range_f64(-0.25, 0.25)).clamp(24.02, 24.98);
            let lob = (loa + rng.range_f64(-0.25, 0.25)).clamp(121.02, 121.98);
            (
                la,
                loa,
                rng.range_f64(5.0, 400.0),
                lb,
                lob,
                rng.range_f64(5.0, 400.0),
            )
        };

        let surf_a = store
            .query_env(
                SpaceZoneId::GLOBAL,
                lla_to_ecef(LlaCoord::from_degrees(lat_a, lon_a, 0.0).unwrap()),
                0.0,
            )
            .unwrap()
            .occluding_surface_alt_m();
        let surf_b = store
            .query_env(
                SpaceZoneId::GLOBAL,
                lla_to_ecef(LlaCoord::from_degrees(lat_b, lon_b, 0.0).unwrap()),
                0.0,
            )
            .unwrap()
            .occluding_surface_alt_m();

        los_pairs.push((
            lla_to_ecef(LlaCoord::from_degrees(lat_a, lon_a, surf_a + agl_a).unwrap()),
            lla_to_ecef(LlaCoord::from_degrees(lat_b, lon_b, surf_b + agl_b).unwrap()),
        ));
    }

    let mut group = c.benchmark_group("our_spatial_30m_dem_los");
    group.warm_up_time(Duration::from_secs(1));
    group.measurement_time(Duration::from_secs(3));

    // Batch of 10,000 mixed 3D LOS queries on 30 m DEM (Exit Criterion: >= 10,000 queries/sec,
    // and single-tick 20 Hz share of 500 queries/tick well under a few milliseconds!):
    group.bench_function("los_10k_mixed_queries_30m_quadtree", |b| {
        b.iter(|| {
            let mut clear_count = 0u32;
            for &(orig, dst) in black_box(&los_pairs) {
                let res = store
                    .query_los(SpaceZoneId::GLOBAL, orig, SpaceZoneId::GLOBAL, dst, 0.0)
                    .unwrap();
                if res.clear {
                    clear_count += 1;
                }
            }
            black_box(clear_count)
        });
    });

    // Stage-4 terrain-clamped kinematics (`step_kinematics_with_env`) for 10,000 Ground/Air units on 30 m DEM:
    let env = KinematicEnvelope::try_new(-5.0, 120.0, 15.0, 15.0, 20.0, 1.2, 0.8, 4.0).unwrap();
    let intent = MotionIntent::try_new(0.75, 0.05, 0.0).unwrap();
    let mut units: Vec<(TransformEcef, KinematicsComponent)> = (0..10_000)
        .map(|i| {
            let lat = rng.range_f64(24.05, 24.95);
            let lon = rng.range_f64(121.05, 121.75);
            let domain = if i % 2 == 0 {
                MobilityDomain::Ground
            } else {
                MobilityDomain::Air
            };
            let surf = store
                .query_env(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(lat, lon, 0.0).unwrap()),
                    0.0,
                )
                .unwrap()
                .terrain_alt_m;
            let alt = if domain == MobilityDomain::Ground {
                surf
            } else {
                surf + 150.0
            };
            let lla = LlaCoord::from_degrees(lat, lon, alt).unwrap();
            let enu = LocalEnuFrame::from_lla(lla);
            let ori = orientation_from_enu_heading_pitch(&enu, 0.4, 0.0).unwrap();
            (
                TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(lla), ori).unwrap(),
                KinematicsComponent::stationary(domain, env),
            )
        })
        .collect();

    group.bench_function("terrain_clamped_kinematics_10k_units_30m_dem", |b| {
        b.iter(|| {
            let mut slope_acc = 0.0_f32;
            for (tf, kin) in &mut units {
                let s =
                    step_kinematics_with_env(tf, kin, black_box(intent), &store, 0.0, 0.05)
                        .unwrap();
                slope_acc += s.surface_slope_rad;
            }
            black_box(slope_acc)
        });
    });

    group.finish();
}

criterion_group!(benches, bench_dem_los_30m);
criterion_main!(benches);
