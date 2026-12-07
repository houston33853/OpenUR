//! Step `1.3c.1` (`our-spatial`): `PolygonBooleanUnion` coverage merging tests
//! (`ROADMAP.md §1.3c` Exit Criteria: 100 overlapping radius circles without self-intersections).

use core::f64::consts::{PI, TAU};

use our_spatial::{
    has_self_intersections_2d, lla_to_ecef, signed_area_2d, union_coverages_2d,
    union_coverages_to_ecef, CoveragePrimitive2d, LlaCoord, DEFAULT_COVERAGE_ARC_SEGMENTS,
};

#[test]
fn hundred_overlapping_circles_ring_and_cluster_merge_without_self_intersections() {
    // 1. Place 100 overlapping 12 km radar circles around a 30 km annulus + cluster center bridge,
    // leaving an intentional uncovered courtyard hole on one side and a solid union on the other.
    let mut prims = Vec::with_capacity(100);
    for idx in 0..80usize {
        let theta = (idx as f64) * (TAU / 80.0);
        let radius_deg = 0.27; // ~30 km loop
        let lat = 24.0 + radius_deg * theta.sin();
        let lon = 121.0 + radius_deg * theta.cos();
        let pos = lla_to_ecef(LlaCoord::from_degrees(lat, lon, 100.0).unwrap());
        prims.push(CoveragePrimitive2d::try_new(pos, 0.0, 14_000.0, [0.0, 1.0], TAU).unwrap());
    }
    // Remaining 20 dense overlapping circles offset into an overlapping inner cluster.
    for idx in 0..20usize {
        let theta = (idx as f64) * (TAU / 20.0);
        let lat = 24.16 + 0.06 * theta.sin();
        let lon = 121.12 + 0.06 * theta.cos();
        let pos = lla_to_ecef(LlaCoord::from_degrees(lat, lon, 150.0).unwrap());
        prims.push(CoveragePrimitive2d::try_new(pos, 0.0, 10_000.0, [1.0, 0.0], TAU).unwrap());
    }
    assert_eq!(prims.len(), 100);

    let merged_a = union_coverages_2d(&prims, DEFAULT_COVERAGE_ARC_SEGMENTS).unwrap();
    let merged_b = union_coverages_2d(&prims, DEFAULT_COVERAGE_ARC_SEGMENTS).unwrap();
    assert_eq!(merged_a, merged_b, "PolygonBooleanUnion must be deterministic");

    assert_eq!(
        merged_a.outer_rings.len(),
        1,
        "100 connected overlapping circles must fuse into 1 outer boundary"
    );
    assert!(
        !merged_a.hole_rings.is_empty(),
        "annular loop of circles should preserve interior uncovered hole"
    );

    for outer in &merged_a.outer_rings {
        assert!(
            signed_area_2d(outer) > 0.0,
            "outer ring must be counter-clockwise"
        );
    }
    for hole in &merged_a.hole_rings {
        assert!(
            signed_area_2d(hole) < 0.0,
            "hole ring must be clockwise"
        );
    }

    let mut all_rings = merged_a.outer_rings.clone();
    all_rings.extend(merged_a.hole_rings.clone());
    assert!(
        !has_self_intersections_2d(&all_rings),
        "merged 100-circle polygon must have zero self-intersections"
    );

    let ecef = union_coverages_to_ecef(&prims, DEFAULT_COVERAGE_ARC_SEGMENTS).unwrap();
    assert_eq!(ecef.outer_rings.len(), merged_a.outer_rings.len());
    assert_eq!(ecef.hole_rings.len(), merged_a.hole_rings.len());
}

#[test]
fn directional_sectors_and_annular_donuts_merge_cleanly() {
    let c1 = lla_to_ecef(LlaCoord::from_degrees(24.0, 121.0, 500.0).unwrap());
    let c2 = lla_to_ecef(LlaCoord::from_degrees(24.04, 121.0, 500.0).unwrap());
    let c3 = lla_to_ecef(LlaCoord::from_degrees(24.02, 121.04, 500.0).unwrap());

    let sector_east = CoveragePrimitive2d::try_new(c1, 0.0, 8_000.0, [1.0, 0.0], PI * 0.5).unwrap();
    let annular_full = CoveragePrimitive2d::try_new(c2, 2_000.0, 7_500.0, [0.0, 1.0], TAU).unwrap();
    let annular_sector =
        CoveragePrimitive2d::try_new(c3, 1_500.0, 9_000.0, [-1.0, 0.0], PI * 0.6).unwrap();

    let merged = union_coverages_2d(&[sector_east, annular_full, annular_sector], 32).unwrap();
    assert!(!merged.outer_rings.is_empty());

    let mut all_rings = merged.outer_rings.clone();
    all_rings.extend(merged.hole_rings.clone());
    assert!(!has_self_intersections_2d(&all_rings));
    for outer in &merged.outer_rings {
        assert!(signed_area_2d(outer) > 0.0);
    }
    for hole in &merged.hole_rings {
        assert!(signed_area_2d(hole) < 0.0);
    }
}

#[test]
fn fail_fast_invalid_coverage_parameters() {
    let p = lla_to_ecef(LlaCoord::from_degrees(0.0, 0.0, 0.0).unwrap());
    assert!(CoveragePrimitive2d::try_new(p, -1.0, 100.0, [1.0, 0.0], TAU).is_err());
    assert!(CoveragePrimitive2d::try_new(p, 100.0, 100.0, [1.0, 0.0], TAU).is_err());
    assert!(CoveragePrimitive2d::try_new(p, 0.0, 100.0, [f64::NAN, 0.0], TAU).is_err());
    assert!(CoveragePrimitive2d::try_new(p, 0.0, 100.0, [1.0, 0.0], 0.0).is_err());
    assert!(CoveragePrimitive2d::try_new(p, 0.0, 100.0, [1.0, 0.0], 7.0).is_err());

    let valid = CoveragePrimitive2d::try_new(p, 0.0, 100.0, [1.0, 0.0], TAU).unwrap();
    assert!(union_coverages_2d(&[valid], 4).is_err());
    assert!(union_coverages_2d(&[valid], 512).is_err());
}
