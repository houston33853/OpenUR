//! Criterion benchmark suite for Node `1.1b` Exit Criteria (`ROADMAP.md §1.1b`):
//! - 100,000 dynamic 3D ECEF moving points: per-tick position advance + `SpatialIndex3d::rebuild`
//!   + `BoundingSphereEcef` radius query must complete in `< 2 ms`.
//! - Multi-scale sphere query latencies (`5 km` tactical, `50 km` operational, `500 km` strategic).
//! - Full 6-DOF `step_kinematics` integration throughput (`10,000` active units).

use std::hint::black_box;
use std::time::Duration;

use criterion::{criterion_group, criterion_main, Criterion};
use glam::{DVec3, Vec3};
use our_spatial::{
    lla_to_ecef, orientation_from_enu_heading_pitch, step_kinematics, BoundingSphereEcef, EcefPos,
    EntityId, KinematicEnvelope, KinematicsComponent, LlaCoord, LocalEnuFrame, MobilityDomain,
    MotionIntent, SpaceZoneId, SpatialEntry, SpatialIndex3d, TransformEcef,
};

/// Deterministic SplitMix64 generator so benchmark datasets are 100% reproducible across machines.
struct SplitMix64(u64);

impl SplitMix64 {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform `f64` in `[lo, hi]`.
    fn range_f64(&mut self, lo: f64, hi: f64) -> f64 {
        let unit = (self.next_u64() >> 11) as f64 * (1.0 / ((1u64 << 53) as f64));
        lo + unit * (hi - lo)
    }
}

/// Generate a realistic 100,000-unit multi-scale planetary deployment:
/// - 70,000 dense tactical UAVs/UGVs clustered inside a ~200 km × 200 km active theater;
/// - 25,000 regional air/surface/subsurface units spread across ~3,000 km;
/// - 5,000 LEO / MEO / GEO orbital assets up to `36,000 km`.
fn generate_100k_dataset() -> (Vec<SpatialEntry>, Vec<DVec3>, EcefPos) {
    const N: usize = 100_000;
    let mut rng = SplitMix64(0x0052_2026_1104_BEEF);
    let mut entries = Vec::with_capacity(N);
    let mut velocities = Vec::with_capacity(N);

    let theater_center = lla_to_ecef(LlaCoord::from_degrees(24.5, 121.0, 1_500.0).unwrap());

    for i in 0..N {
        let id = (i + 1) as EntityId;
        let (lat, lon, alt) = if i < 70_000 {
            (
                rng.range_f64(23.5, 25.5),
                rng.range_f64(120.0, 122.0),
                rng.range_f64(0.0, 8_000.0),
            )
        } else if i < 95_000 {
            (
                rng.range_f64(10.0, 45.0),
                rng.range_f64(105.0, 145.0),
                rng.range_f64(-400.0, 15_000.0),
            )
        } else {
            (
                rng.range_f64(-89.9, 89.9),
                rng.range_f64(-180.0, 180.0),
                rng.range_f64(400_000.0, 36_000_000.0),
            )
        };
        let pos = lla_to_ecef(LlaCoord::from_degrees(lat, lon, alt).unwrap());
        let vel = DVec3::new(
            rng.range_f64(-150.0, 150.0),
            rng.range_f64(-150.0, 150.0),
            rng.range_f64(-20.0, 20.0),
        );
        entries.push(SpatialEntry::new(id, SpaceZoneId::GLOBAL, pos));
        velocities.push(vel);
    }

    (entries, velocities, theater_center)
}

fn bench_spatial_100k(c: &mut Criterion) {
    let (mut entries, velocities, theater_center) = generate_100k_dataset();
    let mut index = SpatialIndex3d::with_capacity(entries.len());
    index.rebuild(&entries).unwrap();

    let sphere_5km =
        BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, theater_center, 5_000.0).unwrap();
    let sphere_50km =
        BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, theater_center, 50_000.0).unwrap();
    let sphere_500km =
        BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, theater_center, 500_000.0).unwrap();
    let mut hits = Vec::with_capacity(32_768);

    let mut group = c.benchmark_group("our_spatial_100k");
    group.warm_up_time(Duration::from_secs(1));
    group.measurement_time(Duration::from_secs(3));

    // Exit Criterion 1.1b: 100,000 dynamic points per-step update + index rebuild + sphere query (< 2 ms)
    group.bench_function("tick_update_rebuild_and_50km_query_100k", |b| {
        b.iter(|| {
            let dt = 0.05_f64;
            for (entry, vel) in entries.iter_mut().zip(velocities.iter()) {
                let p = entry.pos;
                entry.pos = EcefPos::new(
                    p.x() + vel.x * dt,
                    p.y() + vel.y * dt,
                    p.z() + vel.z * dt,
                );
            }
            index.rebuild(black_box(&entries)).unwrap();
            index.query_sphere_into(black_box(&sphere_50km), &mut hits);
            black_box(hits.len())
        });
    });

    group.bench_function("query_only_5km_tactical_on_100k", |b| {
        b.iter(|| {
            index.query_sphere_into(black_box(&sphere_5km), &mut hits);
            black_box(hits.len())
        });
    });

    group.bench_function("query_only_50km_operational_on_100k", |b| {
        b.iter(|| {
            index.query_sphere_into(black_box(&sphere_50km), &mut hits);
            black_box(hits.len())
        });
    });

    group.bench_function("query_only_500km_strategic_on_100k", |b| {
        b.iter(|| {
            index.query_sphere_into(black_box(&sphere_500km), &mut hits);
            black_box(hits.len())
        });
    });

    group.finish();

    // Also benchmark full 6-DOF second-order `step_kinematics` for 10,000 active units:
    let mut rng = SplitMix64(0xCAFE_BABE_2026_0001);
    let env = KinematicEnvelope::try_new(0.0, 250.0, 20.0, 20.0, 30.0, 1.2, 0.8, 4.0).unwrap();
    let intent = MotionIntent::try_new(0.8, 0.1, 0.05).unwrap();
    let mut units_10k: Vec<(TransformEcef, KinematicsComponent)> = (0..10_000)
        .map(|i| {
            let lat = rng.range_f64(-80.0, 80.0);
            let lon = rng.range_f64(-180.0, 180.0);
            let alt = rng.range_f64(100.0, 10_000.0);
            let lla = LlaCoord::from_degrees(lat, lon, alt).unwrap();
            let enu = LocalEnuFrame::from_lla(lla);
            let ori = orientation_from_enu_heading_pitch(&enu, 0.3, 0.0).unwrap();
            let domain = if i % 3 == 0 {
                MobilityDomain::Ground
            } else {
                MobilityDomain::Air
            };
            (
                TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(lla), ori).unwrap(),
                KinematicsComponent::try_new(domain, DVec3::new(50.0, 0.0, 0.0), Vec3::ZERO, env)
                    .unwrap(),
            )
        })
        .collect();

    let mut kin_group = c.benchmark_group("our_spatial_kinematics");
    kin_group.warm_up_time(Duration::from_secs(1));
    kin_group.measurement_time(Duration::from_secs(2));
    kin_group.bench_function("step_6dof_kinematics_10k_units", |b| {
        b.iter(|| {
            for (tf, kin) in &mut units_10k {
                step_kinematics(tf, kin, black_box(intent), 0.05).unwrap();
            }
            black_box(units_10k[0].0.pos_ecef())
        });
    });
    kin_group.finish();
}

criterion_group!(benches, bench_spatial_100k);
criterion_main!(benches);
