use glam::{DVec3, Quat, Vec3};
use our_spatial::{
    canonicalize_f32, canonicalize_f64, canonicalize_unit_quat, ecef_to_lla, lla_to_ecef,
    pack_quat_i16, unpack_quat_i16, BoundingSphereEcef, DeterministicHasher, EcefPos, LlaCoord,
    LocalEnuFrame, SpaceZoneId, SpatialError, TransformEcef, WGS84_SEMI_MAJOR_M,
    WGS84_SEMI_MINOR_M,
};
use proptest::prelude::*;

/// Deterministic golden vector suite covering equator, prime meridian, antimeridian (`±180°`),
/// exact geographic North/South poles (`±90°`), Mariana Trench (`-11,000 m`), LEO (`400 km`),
/// and geostationary orbit (`35,786 km` / `36,000 km`).
fn compute_golden_suite_digest() -> String {
    let cases_deg_m: &[(f64, f64, f64)] = &[
        (0.0, 0.0, 0.0),
        (0.0, 180.0, 0.0),
        (0.0, -180.0, 0.0),
        (90.0, 0.0, 0.0),
        (90.0, 137.5, 36_000_000.0),
        (-90.0, -45.0, -11_000.0),
        (89.999_999_9, 179.999_999_9, 12_500.0),
        (-89.999_999_9, -179.999_999_9, -10_994.0),
        (11.349_3, 142.199_6, -10_984.0),   // Challenger Deep
        (27.988_1, 86.925_0, 8_848.86),     // Mt. Everest
        (25.033_0, 121.565_4, 400_000.0),   // LEO altitude
        (-33.868_8, 151.209_3, 35_786_000.0), // GEO altitude
    ];

    let mut hasher = DeterministicHasher::new();
    for &(lat_deg, lon_deg, alt_m) in cases_deg_m {
        let lla = LlaCoord::from_degrees(lat_deg, lon_deg, alt_m).unwrap();
        let ecef = lla_to_ecef(lla);
        let roundtrip = ecef_to_lla(ecef).unwrap();
        let enu = LocalEnuFrame::from_lla(lla);
        let shifted = EcefPos::new(ecef.x() + 123.456, ecef.y() - 789.012, ecef.z() + 345.678);
        let local_f32 = enu.ecef_to_enu_f32(shifted);

        ecef.hash_into(&mut hasher);
        roundtrip.hash_into(&mut hasher);
        hasher.write_f32(local_f32.x);
        hasher.write_f32(local_f32.y);
        hasher.write_f32(local_f32.z);
    }
    hasher.finish_hex()
}

#[test]
fn canonicalize_negative_zero_and_nan() {
    assert_eq!(canonicalize_f64(-0.0).to_bits(), 0.0_f64.to_bits());
    assert_eq!(canonicalize_f32(-0.0).to_bits(), 0.0_f32.to_bits());

    let nan1 = f64::from_bits(0x7ff8_0000_0000_0001);
    let nan2 = f64::from_bits(0xfff8_0000_0000_0099);
    assert_eq!(
        canonicalize_f64(nan1).to_bits(),
        canonicalize_f64(nan2).to_bits()
    );
}

#[test]
fn exact_poles_and_antimeridian_singularities() {
    // Exact North Pole at 36,000 km GEO
    let north = LlaCoord::from_degrees(90.0, 123.45, 36_000_000.0).unwrap();
    assert_eq!(north.lon_rad(), 0.0);
    let ecef_n = lla_to_ecef(north);
    assert_eq!(ecef_n, EcefPos::new(0.0, 0.0, WGS84_SEMI_MINOR_M + 36_000_000.0));
    let rt_n = ecef_to_lla(ecef_n).unwrap();
    assert!((rt_n.lat_deg() - 90.0).abs() < 1e-12);
    assert!((rt_n.alt_m() - 36_000_000.0).abs() < 1e-6);

    // Exact South Pole at -11 km deep trench
    let south = LlaCoord::from_degrees(-90.0, -77.0, -11_000.0).unwrap();
    let ecef_s = lla_to_ecef(south);
    assert_eq!(ecef_s, EcefPos::new(0.0, 0.0, -(WGS84_SEMI_MINOR_M - 11_000.0)));
    let rt_s = ecef_to_lla(ecef_s).unwrap();
    assert!((rt_s.lat_deg() + 90.0).abs() < 1e-12);
    assert!((rt_s.alt_m() + 11_000.0).abs() < 1e-6);

    // Antimeridian -180° and +180° must produce bit-identical LLA and ECEF
    let pos_180 = LlaCoord::from_degrees(0.0, 180.0, 0.0).unwrap();
    let neg_180 = LlaCoord::from_degrees(0.0, -180.0, 0.0).unwrap();
    assert_eq!(pos_180, neg_180);
    let ecef_180 = lla_to_ecef(pos_180);
    assert_eq!(ecef_180, EcefPos::new(-WGS84_SEMI_MAJOR_M, 0.0, 0.0));
    let rt_180 = ecef_to_lla(ecef_180).unwrap();
    assert!((rt_180.lon_deg() - 180.0).abs() < 1e-12);
    assert!(rt_180.alt_m().abs() < 1e-9);
}

#[test]
fn fail_fast_invalid_inputs() {
    assert_eq!(
        LlaCoord::from_degrees(90.001, 0.0, 0.0),
        Err(SpatialError::InvalidLatitudeRad {
            lat_rad: 90.001_f64.to_radians()
        })
    );
    assert_eq!(
        LlaCoord::from_degrees(f64::NAN, 0.0, 0.0),
        Err(SpatialError::NonFiniteCoordinate)
    );
    assert!(matches!(
        LlaCoord::from_degrees(0.0, 0.0, -100_001.0),
        Err(SpatialError::BelowMinimumAltitude { .. })
    ));
    // Earth center (0, 0, 0) is inside the evolute and below -100 km -> must fail fast!
    assert!(matches!(
        ecef_to_lla(EcefPos::new(0.0, 0.0, 0.0)),
        Err(SpatialError::BelowMinimumAltitude { .. })
    ));
    assert!(matches!(
        BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, EcefPos::new(1.0, 2.0, 3.0), -1.0),
        Err(SpatialError::InvalidRadius { .. })
    ));
}

#[test]
fn bounding_sphere_zone_isolation() {
    let center = EcefPos::new(WGS84_SEMI_MAJOR_M, 0.0, 0.0);
    let sphere_global = BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, center, 100.0).unwrap();
    let nearby = EcefPos::new(WGS84_SEMI_MAJOR_M + 50.0, 0.0, 0.0);

    assert!(sphere_global.contains(SpaceZoneId::GLOBAL, nearby));
    // Different SpaceZoneId MUST NOT match even at identical ECEF numbers.
    assert!(!sphere_global.contains(SpaceZoneId(1), nearby));

    let sphere_underground = BoundingSphereEcef::try_new(SpaceZoneId(1), center, 100.0).unwrap();
    assert!(!sphere_global.intersects(&sphere_underground));
}

#[test]
fn transform_ecef_and_quat_i16_wire_precision() {
    // Antipodal quaternions `q` and `-q` represent the exact same 3D rotation and must canonicalize identically.
    let q_pos = Quat::from_axis_angle(Vec3::new(0.3, -0.7, 0.6).normalize(), 1.234);
    let q_neg = -q_pos;
    let c_pos = canonicalize_unit_quat(q_pos).unwrap();
    let c_neg = canonicalize_unit_quat(q_neg).unwrap();
    assert_eq!(c_pos.to_array(), c_neg.to_array());

    // Zero quaternion must fail fast.
    assert!(matches!(
        TransformEcef::try_new(
            SpaceZoneId::GLOBAL,
            EcefPos::new(WGS84_SEMI_MAJOR_M, 0.0, 0.0),
            Quat::from_xyzw(0.0, 0.0, 0.0, 0.0)
        ),
        Err(SpatialError::DegenerateQuaternion { .. })
    ));

    // Verify `proto/README.md §2.2` quantization precision (< 0.003 degrees).
    let packed = pack_quat_i16(c_pos);
    let unpacked = unpack_quat_i16(packed).unwrap();
    let angle_err_deg = c_pos.angle_between(unpacked).to_degrees();
    assert!(
        angle_err_deg < 0.003,
        "i16 quaternion quantization error {angle_err_deg} deg >= 0.003 deg"
    );
}

#[test]
fn serde_deserialization_enforces_invariants() {
    use serde::de::value::{Error as ValueError, MapDeserializer};
    use serde::Deserialize;

    // Attempting to deserialize out-of-range latitude (2.0 rad > pi/2) MUST fail fast!
    let bad_lla_map = MapDeserializer::<_, ValueError>::new(
        [
            ("lat_rad", 2.0_f64),
            ("lon_rad", 0.0_f64),
            ("alt_m", 0.0_f64),
        ]
        .into_iter(),
    );
    assert!(LlaCoord::deserialize(bad_lla_map).is_err());

    // Deserializing `-0.0` in EcefPos MUST canonicalize to `+0.0` bits!
    let neg_zero_ecef = MapDeserializer::<_, ValueError>::new(
        [("x", -0.0_f64), ("y", 1.0_f64), ("z", -0.0_f64)].into_iter(),
    );
    let ecef = EcefPos::deserialize(neg_zero_ecef).unwrap();
    assert_eq!(ecef.x().to_bits(), 0.0_f64.to_bits());
    assert_eq!(ecef.z().to_bits(), 0.0_f64.to_bits());
}

#[test]
fn golden_sha256_bit_digest_stability() {
    const EXPECTED_GOLDEN_SHA256: &str =
        "8b88183dc79bb953b6bf7ef8b270dd17b524f66a8863b56d0192d80689f18886";
    let digest = compute_golden_suite_digest();
    assert_eq!(
        digest, EXPECTED_GOLDEN_SHA256,
        "Cross-platform f64/f32 bit-pattern SHA-256 drifted: got {digest}"
    );
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(2000))]

    /// Exit Criterion 1: Global LLA -> ECEF -> LLA round-trip error < 1 mm
    /// across [-90°, +90°], [-180°, +180°], and [-11 km, 36,000 km].
    #[test]
    fn prop_lla_ecef_roundtrip_under_one_millimeter(
        lat_deg in -90.0_f64..=90.0_f64,
        lon_deg in -180.0_f64..=180.0_f64,
        alt_m in -11_000.0_f64..=36_000_000.0_f64,
    ) {
        let lla = LlaCoord::from_degrees(lat_deg, lon_deg, alt_m).unwrap();
        let ecef1 = lla_to_ecef(lla);
        let lla_rt = ecef_to_lla(ecef1).unwrap();
        let ecef2 = lla_to_ecef(lla_rt);

        let pos_err_m = ecef1.distance_m(ecef2);
        let alt_err_m = (lla_rt.alt_m() - lla.alt_m()).abs();

        // Physical 3D position error and altitude error must be well under 1 mm (0.001 m).
        prop_assert!(pos_err_m < 1e-4, "3D roundtrip error {} m >= 0.1 mm for {:?}", pos_err_m, lla);
        prop_assert!(alt_err_m < 1e-4, "Altitude error {} m >= 0.1 mm for {:?}", alt_err_m, lla);
    }

    /// Exit Criterion 2: Extreme boundary stress near poles (within 0.001°) and antimeridian (±180°).
    #[test]
    fn prop_polar_and_antimeridian_boundary_under_one_millimeter(
        north in any::<bool>(),
        pole_offset_deg in 0.0_f64..=0.001_f64,
        antimeridian_offset_deg in -0.001_f64..=0.001_f64,
        alt_m in -11_000.0_f64..=36_000_000.0_f64,
    ) {
        let lat_deg = if north { 90.0 - pole_offset_deg } else { -90.0 + pole_offset_deg };
        let raw_lon = 180.0 + antimeridian_offset_deg;
        let lla = LlaCoord::from_radians(lat_deg.to_radians(), raw_lon.to_radians(), alt_m).unwrap();
        let ecef1 = lla_to_ecef(lla);
        let lla_rt = ecef_to_lla(ecef1).unwrap();
        let ecef2 = lla_to_ecef(lla_rt);

        prop_assert!(ecef1.distance_m(ecef2) < 1e-4);
        prop_assert!((lla_rt.alt_m() - lla.alt_m()).abs() < 1e-4);
    }

    /// Exit Criterion 3: LocalEnuFrame right-handed orthonormality and Floating Origin round-trip < 1 mm
    /// within a 5 km tactical viewport radius (and < 1 um in f64 up to 1,000 km).
    #[test]
    fn prop_local_enu_floating_origin_roundtrip(
        lat_deg in -90.0_f64..=90.0_f64,
        lon_deg in -180.0_f64..=180.0_f64,
        alt_m in -11_000.0_f64..=36_000_000.0_f64,
        dx_f32 in -5_000.0_f32..=5_000.0_f32,
        dy_f32 in -5_000.0_f32..=5_000.0_f32,
        dz_f32 in -5_000.0_f32..=5_000.0_f32,
    ) {
        let origin_lla = LlaCoord::from_degrees(lat_deg, lon_deg, alt_m).unwrap();
        let origin_ecef = lla_to_ecef(origin_lla);
        let frame = LocalEnuFrame::from_ecef(origin_ecef).unwrap();

        // Exact zero at camera origin (critical Floating Origin invariant)
        prop_assert_eq!(frame.ecef_to_enu_f32(origin_ecef), Vec3::ZERO);

        // Right-handed orthonormal basis: east x north == up
        let cross = frame.east_axis().cross(frame.north_axis());
        prop_assert!((cross - frame.up_axis()).length() < 1e-14);

        // f32 Floating Origin round-trip within 5 km camera radius (< 1 mm)
        let offset_f32 = Vec3::new(dx_f32, dy_f32, dz_f32);
        let target_ecef = frame.enu_f32_to_ecef(offset_f32);
        let recovered_f32 = frame.ecef_to_enu_f32(target_ecef);
        let rebuilt_ecef = frame.enu_f32_to_ecef(recovered_f32);
        prop_assert!(
            target_ecef.distance_m(rebuilt_ecef) < 1e-3,
            "f32 ENU roundtrip drift {} m >= 1 mm",
            target_ecef.distance_m(rebuilt_ecef)
        );

        // f64 ENU round-trip at 500 km range (< 1 um)
        let offset_f64 = DVec3::new(dx_f32 as f64 * 100.0, dy_f32 as f64 * 100.0, dz_f32 as f64 * 100.0);
        let far_ecef = frame.enu_f64_to_ecef(offset_f64);
        let rec_f64 = frame.ecef_to_enu_f64(far_ecef);
        prop_assert!((rec_f64 - offset_f64).length() < 1e-6);
    }
}
