use our_spatial::{
    lla_to_ecef, AnalyticalRidgeEnv, DemTileKey, ElevationSource, EnvProvider, LlaCoord, LosResult,
    MobilityDomain, SpaceZoneId, Wgs84FallbackEnv,
};

#[test]
fn mountain_ridge_blocks_valley_los_and_high_relay_clears_it() {
    // 2,400 m high East-West mountain ridge along 24.0° N, half-width 15 km:
    let env =
        AnalyticalRidgeEnv::standard_coastal_ridge(24.0, 121.0, 2_400.0, 15_000.0, -800.0).unwrap();

    // Ridge crest check at 24.0° N:
    let crest = env.sample_at_degrees(24.0, 121.0, 0.0).unwrap();
    assert_eq!(crest.source, ElevationSource::AuthoritativeDem);
    assert!((crest.terrain_alt_m - 2_400.0).abs() < 1e-6);

    // Flank slope check halfway down the ridge (~24.067° N): slope must be strictly positive!
    let flank = env.sample_at_degrees(24.067, 121.0, 0.0).unwrap();
    assert!(flank.terrain_alt_m > 400.0 && flank.terrain_alt_m < 2_000.0);
    assert!(flank.surface_slope_rad > 0.05);

    // South valley unit (23.80° N, alt 120 m) <-> North valley unit (24.20° N, alt 120 m):
    let south_valley = lla_to_ecef(LlaCoord::from_degrees(23.80, 121.0, 120.0).unwrap());
    let north_valley = lla_to_ecef(LlaCoord::from_degrees(24.20, 121.0, 120.0).unwrap());

    let direct_los = env
        .query_los(
            SpaceZoneId::GLOBAL,
            south_valley,
            SpaceZoneId::GLOBAL,
            north_valley,
            0.0,
        )
        .unwrap();
    assert!(!direct_los.clear, "2,400 m ridge must block 120 m valley-to-valley LOS");
    let hit_t = direct_los.occluded_at_fraction.unwrap();
    assert!(hit_t > 0.2 && hit_t < 0.8);
    assert_eq!(direct_los.first_missing_tile, None);

    // High-altitude airborne relay at 24.0° N, alt 3,500 m (> 2,400 m crest) sees BOTH valleys!
    let relay_uav = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 3_500.0).unwrap());
    let los_to_south = env
        .query_los(
            SpaceZoneId::GLOBAL,
            relay_uav,
            SpaceZoneId::GLOBAL,
            south_valley,
            0.0,
        )
        .unwrap();
    let los_to_north = env
        .query_los(
            SpaceZoneId::GLOBAL,
            relay_uav,
            SpaceZoneId::GLOBAL,
            north_valley,
            0.0,
        )
        .unwrap();
    assert!(los_to_south.clear);
    assert!(los_to_north.clear);
}

#[test]
fn earth_curvature_horizon_blocks_distant_low_units_and_flags_missing_tiles() {
    let fallback_env = Wgs84FallbackEnv;

    // Two surface ships (mast height 25 m) separated by ~330 km (3.0° longitude at equator):
    // Radar/optical horizon for two 25 m masts is ~36 km << 330 km!
    let ship_a = lla_to_ecef(LlaCoord::from_degrees(0.0, 10.0, 25.0).unwrap());
    let ship_b = lla_to_ecef(LlaCoord::from_degrees(0.0, 13.0, 25.0).unwrap());

    let over_horizon = fallback_env
        .query_los(SpaceZoneId::GLOBAL, ship_a, SpaceZoneId::GLOBAL, ship_b, 0.0)
        .unwrap();
    assert!(
        !over_horizon.clear,
        "Earth curvature bulge must occlude 25 m masts 330 km apart"
    );
    // Explicit missing-tile warning (`AC-030`) must be populated on fallback env!
    assert_eq!(
        over_horizon.first_missing_tile,
        Some(DemTileKey::try_new(0, 0, 10).unwrap())
    );

    // Overhead LEO satellite at 450 km altitude has unobstructed LOS to `ship_a`:
    let leo_sat = lla_to_ecef(LlaCoord::from_degrees(0.5, 10.5, 450_000.0).unwrap());
    let space_to_ship = fallback_env
        .query_los(
            SpaceZoneId::GLOBAL,
            leo_sat,
            SpaceZoneId::GLOBAL,
            ship_a,
            0.0,
        )
        .unwrap();
    assert!(space_to_ship.clear);
    assert!(space_to_ship.first_missing_tile.is_some());
}

#[test]
fn coastal_bathymetry_domain_clamping_and_out_of_bounds_fallback() {
    let env =
        AnalyticalRidgeEnv::standard_coastal_ridge(24.0, 121.0, 1_500.0, 10_000.0, -600.0).unwrap();

    // Query in coastal ocean basin (`lon = 122.2° > 121.8°`) for a submerged UUV at `-120 m`:
    let uuv_pos = lla_to_ecef(LlaCoord::from_degrees(24.0, 122.2, -120.0).unwrap());
    let sea_sample = env.query_env(SpaceZoneId::GLOBAL, uuv_pos, 10.0).unwrap();
    assert_eq!(sea_sample.source, ElevationSource::AuthoritativeDem);
    assert_eq!(sea_sample.terrain_alt_m, -600.0);
    assert_eq!(sea_sample.water_surface_alt_m, Some(0.0));
    assert!(!sea_sample.gnss_available, "submerged UUV at -120 m cannot receive GNSS");

    assert_eq!(
        sea_sample.clamp_altitude_for_domain(MobilityDomain::Surface, 12.0),
        0.0
    );
    assert_eq!(
        sea_sample.clamp_altitude_for_domain(MobilityDomain::Subsurface, -900.0),
        -600.0
    );
    assert_eq!(
        sea_sample.clamp_altitude_for_domain(MobilityDomain::Subsurface, 15.0),
        0.0
    );
    assert_eq!(
        sea_sample.clamp_altitude_for_domain(MobilityDomain::Air, -5.0),
        0.0
    );

    // Query far outside mounted theater (`lat = -10.5°, lon = 45.2°`) -> must trigger FallbackContour!
    let unmounted_lla = LlaCoord::from_degrees(-10.5, 45.2, 100.0).unwrap();
    let fallback_sample = env
        .query_env(SpaceZoneId::GLOBAL, lla_to_ecef(unmounted_lla), 10.0)
        .unwrap();
    assert_eq!(
        fallback_sample.missing_tile_warning(),
        Some(DemTileKey::try_new(0, -11, 45).unwrap())
    );

    // Underwater submarine-to-submarine sonar LOS check (1.1c.1 audit regression test):
    // Two UUVs at `-120 m` in the `-600 m` ocean basin MUST have clear underwater LOS,
    // whereas an aircraft at `+500 m` trying to see the `-120 m` UUV is blocked at the air-sea boundary!
    let uuv_b = lla_to_ecef(LlaCoord::from_degrees(24.05, 122.25, -120.0).unwrap());
    let sub_to_sub = env
        .query_los(SpaceZoneId::GLOBAL, uuv_pos, SpaceZoneId::GLOBAL, uuv_b, 10.0)
        .unwrap();
    assert!(sub_to_sub.clear, "submerged UUVs above -600 m seabed must have clear underwater LOS");

    let patrol_aircraft = lla_to_ecef(LlaCoord::from_degrees(24.0, 122.1, 500.0).unwrap());
    let air_to_sub = env
        .query_los(
            SpaceZoneId::GLOBAL,
            patrol_aircraft,
            SpaceZoneId::GLOBAL,
            uuv_pos,
            10.0,
        )
        .unwrap();
    assert!(!air_to_sub.clear, "air-to-submerged geometric LOS must stop at sea surface");

    // Cross-zone LOS (`SpaceZoneId::GLOBAL` vs `SpaceZoneId(1)`) is strictly blocked:
    let sub_pos = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 100.0).unwrap());
    assert_eq!(
        env.query_los(SpaceZoneId::GLOBAL, sub_pos, SpaceZoneId(1), sub_pos, 0.0)
            .unwrap(),
        LosResult::BLOCKED_CROSS_ZONE
    );
}
