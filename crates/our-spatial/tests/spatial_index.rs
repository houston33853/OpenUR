use our_spatial::{
    lla_to_ecef, BoundingSphereEcef, EcefPos, EntityId, LlaCoord, SpaceZoneId, SpatialEntry,
    SpatialError, SpatialIndex3d, WGS84_SEMI_MAJOR_M,
};
use proptest::prelude::*;

#[test]
fn empty_and_single_entity_index() {
    let mut index = SpatialIndex3d::new();
    assert!(index.is_empty());

    let sphere = BoundingSphereEcef::try_new(
        SpaceZoneId::GLOBAL,
        EcefPos::new(WGS84_SEMI_MAJOR_M, 0.0, 0.0),
        1_000.0,
    )
    .unwrap();
    assert!(index.query_sphere(&sphere).is_empty());

    let entries = [SpatialEntry::new(
        42,
        SpaceZoneId::GLOBAL,
        EcefPos::new(WGS84_SEMI_MAJOR_M + 100.0, 0.0, 0.0),
    )];
    index.rebuild(&entries).unwrap();
    assert_eq!(index.len(), 1);
    assert_eq!(index.query_sphere(&sphere), vec![42]);
}

#[test]
fn duplicate_entity_id_fails_fast_even_across_zones() {
    let mut index = SpatialIndex3d::new();
    let p = EcefPos::new(WGS84_SEMI_MAJOR_M, 0.0, 0.0);

    // Duplicate in same zone (even when input looks unsorted or adjacent)
    let dup_same = [
        SpatialEntry::new(10, SpaceZoneId::GLOBAL, p),
        SpatialEntry::new(10, SpaceZoneId::GLOBAL, p),
    ];
    assert_eq!(
        index.rebuild(&dup_same),
        Err(SpatialError::DuplicateEntityId { entity_id: 10 })
    );

    // Duplicate across different SpaceZoneIds MUST also fail fast!
    let dup_cross_zone = [
        SpatialEntry::new(77, SpaceZoneId::GLOBAL, p),
        SpatialEntry::new(99, SpaceZoneId(1), p),
        SpatialEntry::new(77, SpaceZoneId(2), p),
    ];
    assert_eq!(
        index.rebuild(&dup_cross_zone),
        Err(SpatialError::DuplicateEntityId { entity_id: 77 })
    );
}

#[test]
fn zone_isolation_and_coincident_points() {
    let mut index = SpatialIndex3d::new();
    let base = EcefPos::new(WGS84_SEMI_MAJOR_M, 0.0, 0.0);

    // 40 entities at the EXACT same coordinate in zone 0 (exceeds LEAF_CAPACITY=32 -> tests degenerate span=0!)
    // plus 5 entities at the exact same coordinate in zone 1.
    let mut entries = Vec::new();
    for id in (1..=40).rev() {
        entries.push(SpatialEntry::new(id, SpaceZoneId::GLOBAL, base));
    }
    for id in 101..=105 {
        entries.push(SpatialEntry::new(id, SpaceZoneId(1), base));
    }

    index.rebuild(&entries).unwrap();
    assert_eq!(index.len(), 45);
    assert_eq!(index.len_in_zone(SpaceZoneId::GLOBAL), 40);
    assert_eq!(index.len_in_zone(SpaceZoneId(1)), 5);
    assert_eq!(index.len_in_zone(SpaceZoneId(9)), 0);

    let q_global = BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, base, 0.0).unwrap();
    let hits_global = index.query_sphere(&q_global);
    let expected_global: Vec<EntityId> = (1..=40).collect();
    assert_eq!(hits_global, expected_global);

    let q_sub = BoundingSphereEcef::try_new(SpaceZoneId(1), base, 0.0).unwrap();
    assert_eq!(index.query_sphere(&q_sub), vec![101, 102, 103, 104, 105]);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(200))]

    /// Property test: `SpatialIndex3d::query_sphere` must match brute-force `BoundingSphereEcef::contains`
    /// 100% identically across multi-scale planetary distributions (dense tactical + orbital),
    /// and produce identical sorted `EntityId` lists regardless of input ordering.
    #[test]
    fn prop_spatial_index_matches_bruteforce_and_is_order_invariant(
        coords in prop::collection::vec(
            (-90.0_f64..=90.0_f64, -180.0_f64..=180.0_f64, -10_000.0_f64..=36_000_000.0_f64, 0u32..=2u32),
            1..250
        ),
        q_lat in -90.0_f64..=90.0_f64,
        q_lon in -180.0_f64..=180.0_f64,
        q_alt in -10_000.0_f64..=36_000_000.0_f64,
        q_radius in 0.0_f64..=15_000_000.0_f64,
        q_zone_raw in 0u32..=2u32,
    ) {
        let mut forward_entries = Vec::with_capacity(coords.len());
        for (i, &(lat, lon, alt, z)) in coords.iter().enumerate() {
            let pos = lla_to_ecef(LlaCoord::from_degrees(lat, lon, alt).unwrap());
            forward_entries.push(SpatialEntry::new((i as u64 + 1) * 7, SpaceZoneId(z), pos));
        }

        // Reversed / scrambled order of the exact same entities
        let mut reversed_entries = forward_entries.clone();
        reversed_entries.reverse();

        let mut idx_fwd = SpatialIndex3d::new();
        let mut idx_rev = SpatialIndex3d::new();
        idx_fwd.rebuild(&forward_entries).unwrap();
        idx_rev.rebuild(&reversed_entries).unwrap();

        let q_center = lla_to_ecef(LlaCoord::from_degrees(q_lat, q_lon, q_alt).unwrap());
        let sphere = BoundingSphereEcef::try_new(SpaceZoneId(q_zone_raw), q_center, q_radius).unwrap();

        // Brute-force oracle
        let mut oracle: Vec<EntityId> = forward_entries
            .iter()
            .filter(|e| sphere.contains(e.zone, e.pos))
            .map(|e| e.entity_id)
            .collect();
        oracle.sort_unstable();

        let res_fwd = idx_fwd.query_sphere(&sphere);
        let res_rev = idx_rev.query_sphere(&sphere);

        prop_assert_eq!(&res_fwd, &oracle);
        prop_assert_eq!(&res_rev, &oracle);
    }
}
