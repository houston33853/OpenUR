use glam::{DVec3, Quat, Vec3};
use our_spatial::{
    ecef_to_lla, ellipsoid_normal_ecef, lla_to_ecef, orientation_from_enu_heading_pitch,
    step_kinematics, BoundingSphereEcef, DeterministicHasher, EntityId, KinematicEnvelope,
    KinematicsComponent, LlaCoord, LocalEnuFrame, MobilityDomain, MotionIntent, SpaceZoneId,
    SpatialEntry, SpatialError, SpatialIndex3d, TransformEcef, WGS84_GM_M3_S2, WGS84_OMEGA_RAD_S,
    WGS84_SEMI_MAJOR_M,
};
use proptest::prelude::*;

#[test]
fn polar_overflight_and_antimeridian_crossing_have_zero_singularity() {
    // Fixed-wing UAV starting at 89.95° N, 0° E, 5,000 m altitude, flying due North directly
    // across the exact geographic North Pole into the Western/Eastern antimeridian hemisphere (180°)!
    let start_lla = LlaCoord::from_degrees(89.95, 0.0, 5_000.0).unwrap();
    let enu = LocalEnuFrame::from_lla(start_lla);
    let ori = orientation_from_enu_heading_pitch(&enu, 0.0, 0.0).unwrap();

    let env = KinematicEnvelope::try_new(
        30.0,  // stall min speed 30 m/s
        250.0, // max speed 250 m/s
        20.0,  // max accel
        15.0,  // max decel
        25.0,  // max climb
        0.5,   // max yaw rate
        0.4,   // max pitch rate
        2.0,   // max ang accel
    )
    .unwrap();

    let fwd_3 = ori * Vec3::X;
    let init_vel = DVec3::new(fwd_3.x as f64, fwd_3.y as f64, fwd_3.z as f64).normalize() * 250.0;

    let mut tf = TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(start_lla), ori).unwrap();
    let mut kin = KinematicsComponent::try_new(MobilityDomain::Air, init_vel, Vec3::ZERO, env).unwrap();

    let intent = MotionIntent::try_new(1.0, 0.0, 0.0).unwrap();
    // 50 s * 250 m/s = 12,500 m (~0.112° latitude), flying straight across 90.0° N to ~89.94° N, 180° E!
    for _ in 0..1_000 {
        step_kinematics(&mut tf, &mut kin, intent, 0.05).unwrap();
        assert!(
            kin.speed_mps() <= 250.0 + 1e-9,
            "speed {} exceeded max_speed_mps",
            kin.speed_mps()
        );
    }

    let end_lla = ecef_to_lla(tf.pos_ecef()).unwrap();
    // Crossed the North Pole onto the 180° meridian cleanly!
    assert!(end_lla.lat_deg() > 89.90 && end_lla.lat_deg() < 89.96);
    assert!((end_lla.lon_deg().abs() - 180.0).abs() < 1e-3);
    // Horizon parallel transport kept altitude steady near 5,000 m across curved Earth!
    assert!(
        (end_lla.alt_m() - 5_000.0).abs() < 1.0,
        "altitude drifted to {} m across polar overflight",
        end_lla.alt_m()
    );
}

#[test]
fn reversible_ground_vehicle_and_fixed_wing_stall_floor() {
    let lla = LlaCoord::from_degrees(0.0, 179.999, 10.0).unwrap();
    let enu = LocalEnuFrame::from_lla(lla);
    // Heading due East (`+pi/2`) right across the +180° / -180° antimeridian!
    let ori = orientation_from_enu_heading_pitch(&enu, core::f64::consts::FRAC_PI_2, 0.0).unwrap();

    // 1. Reversible UGV (`min_speed = -8 m/s`, `max_speed = 20 m/s`, `max_climb = 0`)
    let ugv_env =
        KinematicEnvelope::try_new(-8.0, 20.0, 5.0, 10.0, 0.0, 1.2, 0.0, 4.0).unwrap();
    let mut ugv_tf = TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(lla), ori).unwrap();
    let mut ugv_kin = KinematicsComponent::stationary(MobilityDomain::Ground, ugv_env);

    // Command full reverse (`throttle = -1.0`) for 5 seconds (100 ticks @ 50 ms)
    let rev_intent = MotionIntent::try_new(-1.0, 0.0, 1.0).unwrap();
    for _ in 0..100 {
        step_kinematics(&mut ugv_tf, &mut ugv_kin, rev_intent, 0.05).unwrap();
        let up = ellipsoid_normal_ecef(ugv_tf.pos_ecef()).unwrap();
        assert!(
            ugv_kin.vel_ecef().dot(up).abs() < 1e-9,
            "ground vehicle must stay tangent to ellipsoid normal"
        );
    }
    assert!((ugv_kin.speed_mps() - 8.0).abs() < 1e-4);

    // 2. Fixed-wing UAV with stall speed `min_speed = 25 m/s` cannot decelerate below 25 m/s
    let fw_env = KinematicEnvelope::try_new(25.0, 80.0, 10.0, 10.0, 12.0, 0.6, 0.5, 2.0).unwrap();
    let mut fw_tf = TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(lla), ori).unwrap();
    let mut fw_kin = KinematicsComponent::stationary(MobilityDomain::Air, fw_env);

    step_kinematics(&mut fw_tf, &mut fw_kin, MotionIntent::try_new(0.0, 0.0, 0.0).unwrap(), 0.05)
        .unwrap();
    assert!(
        fw_kin.speed_mps() >= 25.0 - 1e-9,
        "fixed-wing speed {} dropped below stall floor 25 m/s",
        fw_kin.speed_mps()
    );
}

#[test]
fn geostationary_satellite_equilibrium_in_rotating_ecef() {
    // Exact GEO orbital radius where `GM / r^2 == omega^2 * r` => `r = (GM / omega^2)^(1/3)`
    let r_geo = libm::cbrt(WGS84_GM_M3_S2 / (WGS84_OMEGA_RAD_S * WGS84_OMEGA_RAD_S));
    let alt_geo = r_geo - WGS84_SEMI_MAJOR_M;
    let geo_lla = LlaCoord::from_degrees(0.0, 120.0, alt_geo).unwrap();
    let start_pos = lla_to_ecef(geo_lla);

    let space_env =
        KinematicEnvelope::try_new(0.0, 12_000.0, 20.0, 20.0, 1_000.0, 1.0, 1.0, 2.0).unwrap();
    let mut tf = TransformEcef::from_global_pos(start_pos);
    let mut kin = KinematicsComponent::stationary(MobilityDomain::Space, space_env);

    // Coast for 60 seconds (1,200 ticks @ 50 ms) with zero thrust: must remain stationary in ECEF!
    for _ in 0..1_200 {
        step_kinematics(&mut tf, &mut kin, MotionIntent::default(), 0.05).unwrap();
    }
    assert!(
        tf.pos_ecef().distance_m(start_pos) < 1e-4,
        "GEO satellite drifted {} m in rotating ECEF",
        tf.pos_ecef().distance_m(start_pos)
    );
}

#[test]
fn envelope_and_dt_fail_fast_validation() {
    // Negative max_speed or min > max must fail fast
    assert!(matches!(
        KinematicEnvelope::try_new(50.0, 30.0, 5.0, 5.0, 5.0, 1.0, 1.0, 1.0),
        Err(SpatialError::InvalidKinematicEnvelope { .. })
    ));
    assert!(matches!(
        KinematicEnvelope::try_new(0.0, 30.0, 0.0, 5.0, 5.0, 1.0, 1.0, 1.0),
        Err(SpatialError::InvalidKinematicEnvelope { .. })
    ));

    let env = KinematicEnvelope::try_new(0.0, 30.0, 5.0, 5.0, 5.0, 1.0, 1.0, 1.0).unwrap();
    let mut tf = TransformEcef::from_global_pos(our_spatial::EcefPos::new(WGS84_SEMI_MAJOR_M, 0.0, 0.0));
    let mut kin = KinematicsComponent::stationary(MobilityDomain::Air, env);

    assert_eq!(
        step_kinematics(&mut tf, &mut kin, MotionIntent::default(), 0.0),
        Err(SpatialError::InvalidDeltaTime { dt_sec: 0.0 })
    );
    assert_eq!(
        step_kinematics(&mut tf, &mut kin, MotionIntent::default(), -0.05),
        Err(SpatialError::InvalidDeltaTime { dt_sec: -0.05 })
    );

    // Transactional atomicity check: if a step crosses below MIN_VALID_ALT_M (-100 km),
    // NEITHER `tf` NOR `kin` (including `ang_vel_body`) may be partially mutated!
    let deep_lla = LlaCoord::from_degrees(0.0, 0.0, -99_995.0).unwrap();
    let enu = LocalEnuFrame::from_lla(deep_lla);
    let dive_ori = orientation_from_enu_heading_pitch(&enu, 0.0, -core::f64::consts::FRAC_PI_2).unwrap();
    let dive_env = KinematicEnvelope::try_new(0.0, 500.0, 500.0, 500.0, 500.0, 2.0, 2.0, 10.0).unwrap();
    let mut dive_tf = TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(deep_lla), dive_ori).unwrap();
    let mut dive_kin = KinematicsComponent::stationary(MobilityDomain::Subsurface, dive_env);
    let snap_tf = dive_tf;
    let snap_kin = dive_kin;

    let res = step_kinematics(
        &mut dive_tf,
        &mut dive_kin,
        MotionIntent::try_new(1.0, 1.5, 0.0).unwrap(),
        1.0,
    );
    assert!(matches!(res, Err(SpatialError::BelowMinimumAltitude { .. })));
    assert_eq!(dive_tf, snap_tf, "TransformEcef must remain untouched on Err");
    assert_eq!(dive_kin, snap_kin, "KinematicsComponent must remain untouched on Err");
}

#[test]
fn algebraic_ellipsoid_normal_matches_trig_enu_up() {
    for &(lat, lon, alt) in &[
        (0.0, 0.0, 0.0),
        (0.0, 180.0, 500.0),
        (90.0, 0.0, 10_000.0),
        (-90.0, 0.0, -5_000.0),
        (45.1234, -73.5678, 12_345.0),
        (-33.8688, 151.2093, 35_786_000.0),
    ] {
        let lla = LlaCoord::from_degrees(lat, lon, alt).unwrap();
        let enu = LocalEnuFrame::from_lla(lla);
        let normal = ellipsoid_normal_ecef(lla_to_ecef(lla)).unwrap();
        assert!(
            (normal - enu.up_axis()).length() < 1e-14,
            "algebraic normal {normal:?} diverged from ENU up {:?}",
            enu.up_axis()
        );
    }
}

#[test]
fn vertical_nose_stall_floor_does_not_violate_climb_ceiling() {
    // Regression test for 1.1b.2 audit finding: a fixed-wing UAV pitched 85° nose-up starting from
    // zero velocity with `min_speed = 40 m/s` and `max_climb_rate = 10 m/s` MUST satisfy BOTH
    // `speed >= 40 m/s` AND `|v · up| <= 10 m/s` simultaneously!
    let lla = LlaCoord::from_degrees(35.0, 139.0, 2_000.0).unwrap();
    let enu = LocalEnuFrame::from_lla(lla);
    let steep_ori = orientation_from_enu_heading_pitch(&enu, 0.0, 85.0_f64.to_radians()).unwrap();

    let env = KinematicEnvelope::try_new(40.0, 120.0, 15.0, 15.0, 10.0, 0.8, 0.8, 3.0).unwrap();
    let mut tf = TransformEcef::try_new(SpaceZoneId::GLOBAL, lla_to_ecef(lla), steep_ori).unwrap();
    let mut kin = KinematicsComponent::stationary(MobilityDomain::Air, env);

    step_kinematics(&mut tf, &mut kin, MotionIntent::try_new(0.0, 0.0, 1.0).unwrap(), 0.05)
        .unwrap();

    let up = ellipsoid_normal_ecef(tf.pos_ecef()).unwrap();
    let climb_rate = kin.vel_ecef().dot(up).abs();
    assert!(
        kin.speed_mps() >= 40.0 - 1e-6 && kin.speed_mps() <= 120.0 + 1e-6,
        "unexpected speed {}",
        kin.speed_mps()
    );
    assert!(
        climb_rate <= 10.0 + 1e-6,
        "climb rate {climb_rate} violated max_climb_rate_mps = 10.0"
    );
}

fn domain_from_idx(idx: u8) -> MobilityDomain {
    match idx % 5 {
        0 => MobilityDomain::Air,
        1 => MobilityDomain::Ground,
        2 => MobilityDomain::Surface,
        3 => MobilityDomain::Subsurface,
        _ => MobilityDomain::Space,
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(300))]

    /// Step 1.1b.3 Property 1: Under arbitrary initial globe/polar/orbital coordinates, arbitrary 3D
    /// orientations (including straight-up vertical), and violent random steering/throttle sequences,
    /// `step_kinematics` NEVER produces NaN, NEVER exceeds `max_speed_mps` or `max_climb_rate_mps`,
    /// respects fixed-wing `min_speed_mps`, and keeps `Ground/Surface` strictly tangent to the ellipsoid.
    #[test]
    fn prop_multi_domain_envelope_invariants_never_break(
        domain_idx in 0u8..5u8,
        lat_deg in -90.0_f64..=90.0_f64,
        lon_deg in -180.0_f64..=180.0_f64,
        alt_m in -5_000.0_f64..=36_000_000.0_f64,
        qx in -1.0_f32..=1.0_f32,
        qy in -1.0_f32..=1.0_f32,
        qz in -1.0_f32..=1.0_f32,
        qw in -1.0_f32..=1.0_f32,
        min_spd in -15.0_f32..=40.0_f32,
        extra_spd in 5.0_f32..=300.0_f32,
        max_accel in 1.0_f32..=50.0_f32,
        max_decel in 1.0_f32..=50.0_f32,
        max_climb in 0.0_f32..=60.0_f32,
        max_yaw in 0.0_f32..=3.0_f32,
        max_pitch in 0.0_f32..=2.0_f32,
        max_ang_acc in 0.5_f32..=10.0_f32,
        cmds in prop::collection::vec((-1.0_f32..=1.0_f32, -4.0_f32..=4.0_f32, -1.0_f32..=1.0_f32), 1..25),
    ) {
        let domain = domain_from_idx(domain_idx);
        // Ensure Space altitude isn't underground so gravity doesn't dive below -100 km!
        let safe_alt = if domain == MobilityDomain::Space {
            alt_m.max(200_000.0)
        } else {
            alt_m
        };
        let max_spd = min_spd.max(0.0) + extra_spd;
        let env = KinematicEnvelope::try_new(
            min_spd, max_spd, max_accel, max_decel, max_climb, max_yaw, max_pitch, max_ang_acc,
        ).unwrap();

        let raw_q = Quat::from_xyzw(qx, qy, qz, qw);
        let init_q = if raw_q.length_squared() < 1e-6 {
            Quat::IDENTITY
        } else {
            raw_q
        };

        let start_pos = lla_to_ecef(LlaCoord::from_degrees(lat_deg, lon_deg, safe_alt).unwrap());
        let mut tf = TransformEcef::try_new(SpaceZoneId::GLOBAL, start_pos, init_q).unwrap();
        let mut kin = KinematicsComponent::stationary(domain, env);

        for (thr, yaw, pitch) in cmds {
            let intent = MotionIntent::try_new(thr, yaw, pitch).unwrap();
            step_kinematics(&mut tf, &mut kin, intent, 0.05).unwrap();

            let spd = kin.speed_mps();
            prop_assert!(spd.is_finite());
            prop_assert!(
                spd <= (max_spd as f64) + 1e-5,
                "speed {spd} exceeded max_spd {max_spd} in {domain:?}"
            );

            let q_len = tf.ori_quat().length();
            prop_assert!((q_len - 1.0).abs() < 1e-4, "quaternion lost unit norm: {q_len}");

            let up = ellipsoid_normal_ecef(tf.pos_ecef()).unwrap();
            let v_vert = kin.vel_ecef().dot(up).abs();

            match domain {
                MobilityDomain::Ground | MobilityDomain::Surface => {
                    prop_assert!(v_vert < 1e-8, "surface/ground vertical leak: {v_vert}");
                }
                MobilityDomain::Air | MobilityDomain::Subsurface => {
                    let climb_cap = (max_climb as f64).min(max_spd as f64);
                    prop_assert!(
                        v_vert <= climb_cap + 1e-5,
                        "vertical rate {v_vert} exceeded cap {climb_cap}"
                    );
                    if min_spd > 0.0 {
                        prop_assert!(
                            spd + 1e-5 >= (min_spd as f64),
                            "speed {spd} fell below stall floor {min_spd}"
                        );
                    }
                }
                MobilityDomain::Space => {}
            }
        }
    }

    /// Step 1.1b.3 Property 2: Multi-step moving fleet integrated and indexed into `SpatialIndex3d`
    /// matches brute-force sphere queries 100% and produces identical canonical `state_hash` digests
    /// regardless of the order in which entities are updated.
    #[test]
    fn prop_moving_fleet_spatial_index_and_hash_determinism(
        units in prop::collection::vec(
            (0u8..4u8, -89.9_f64..=89.9_f64, -180.0_f64..=180.0_f64, 0.0_f64..=20_000.0_f64, 0u32..=1u32, -1.0_f32..=1.0_f32, -1.5_f32..=1.5_f32),
            5..60
        ),
        q_radius in 1_000.0_f64..=5_000_000.0_f64,
    ) {
        let env = KinematicEnvelope::try_new(-5.0, 180.0, 20.0, 20.0, 25.0, 1.5, 1.0, 4.0).unwrap();

        let build_fleet = || -> Vec<(EntityId, TransformEcef, KinematicsComponent, MotionIntent)> {
            units
                .iter()
                .enumerate()
                .map(|(i, &(d_idx, lat, lon, alt, z, thr, yaw))| {
                    let id = (i as u64 + 1) * 3;
                    let lla = LlaCoord::from_degrees(lat, lon, alt).unwrap();
                    let enu = LocalEnuFrame::from_lla(lla);
                    let ori = orientation_from_enu_heading_pitch(&enu, 0.5, 0.0).unwrap();
                    let tf = TransformEcef::try_new(SpaceZoneId(z), lla_to_ecef(lla), ori).unwrap();
                    let kin = KinematicsComponent::stationary(domain_from_idx(d_idx), env);
                    let intent = MotionIntent::try_new(thr, yaw, 0.2).unwrap();
                    (id, tf, kin, intent)
                })
                .collect()
        };

        let mut fleet_a = build_fleet();
        let mut fleet_b = build_fleet();
        fleet_b.reverse();

        let mut index_a = SpatialIndex3d::with_capacity(fleet_a.len());
        let mut index_b = SpatialIndex3d::with_capacity(fleet_b.len());

        for _ in 0..10 {
            for (_, tf, kin, intent) in &mut fleet_a {
                step_kinematics(tf, kin, *intent, 0.05).unwrap();
            }
            for (_, tf, kin, intent) in &mut fleet_b {
                step_kinematics(tf, kin, *intent, 0.05).unwrap();
            }

            let entries_a: Vec<SpatialEntry> = fleet_a
                .iter()
                .map(|(id, tf, _, _)| SpatialEntry::new(*id, tf.space_zone(), tf.pos_ecef()))
                .collect();
            let entries_b: Vec<SpatialEntry> = fleet_b
                .iter()
                .map(|(id, tf, _, _)| SpatialEntry::new(*id, tf.space_zone(), tf.pos_ecef()))
                .collect();

            index_a.rebuild(&entries_a).unwrap();
            index_b.rebuild(&entries_b).unwrap();
        }

        // Query centered at the first entity of fleet_a:
        let anchor_tf = fleet_a[0].1;
        let sphere = BoundingSphereEcef::try_new(anchor_tf.space_zone(), anchor_tf.pos_ecef(), q_radius).unwrap();

        let mut oracle: Vec<EntityId> = fleet_a
            .iter()
            .filter(|(_, tf, _, _)| sphere.contains(tf.space_zone(), tf.pos_ecef()))
            .map(|(id, _, _, _)| *id)
            .collect();
        oracle.sort_unstable();

        prop_assert_eq!(index_a.query_sphere(&sphere), oracle.clone());
        prop_assert_eq!(index_b.query_sphere(&sphere), oracle);

        // Sort `fleet_b` back by `EntityId` (canonical state_hash rule) and assert bit-identical hash!
        fleet_b.sort_by_key(|(id, _, _, _)| *id);
        let mut hasher_a = DeterministicHasher::new();
        let mut hasher_b = DeterministicHasher::new();
        for (id, tf, kin, _) in &fleet_a {
            hasher_a.write_u64(*id);
            tf.hash_into(&mut hasher_a);
            kin.hash_into(&mut hasher_a);
        }
        for (id, tf, kin, _) in &fleet_b {
            hasher_b.write_u64(*id);
            tf.hash_into(&mut hasher_b);
            kin.hash_into(&mut hasher_b);
        }
        prop_assert_eq!(hasher_a.finish_bytes(), hasher_b.finish_bytes());
    }
}
