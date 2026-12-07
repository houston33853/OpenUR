//! 2D Tangent-Plane `PolygonBooleanUnion` coverage merging (`REQUIREMENTS.md §2.6`, `ROADMAP.md §1.3c`,
//! Step `1.3c.1`).
//!
//! Converts overlapping circles, annular rings, and directional field-of-view sectors from ECEF
//! entities into a local ENU tangent plane, merges them in a single integer-grid sweep via
//! `i_overlay` (`OverlayRule::Subject`, `FillRule::NonZero`, `ogc: true`) to prevent floating-point
//! self-intersections and spurious interior chords, and reconstructs canonical ECEF rings (`outer_rings`
//! CCW, `hole_rings` CW).

use core::f64::consts::{PI, TAU};

use glam::DVec3;
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::core::solver::Solver;
use i_overlay::float::overlay::{FloatOverlay, OverlayOptions};

use crate::{canonicalize_f64, EcefPos, LocalEnuFrame, SpatialError};

/// Default circle discretization resolution (`36` segments = 10° per segment).
pub const DEFAULT_COVERAGE_ARC_SEGMENTS: usize = 36;
pub const MIN_COVERAGE_ARC_SEGMENTS: usize = 8;
pub const MAX_COVERAGE_ARC_SEGMENTS: usize = 256;

/// Declarative circular, annular, or sector footprint anchored at an entity's ECEF center.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoveragePrimitive2d {
    center_ecef: EcefPos,
    inner_radius_m: f64,
    outer_radius_m: f64,
    forward_enu_xy: [f64; 2],
    fov_rad: f64,
}

impl CoveragePrimitive2d {
    /// Validate and canonicalize a 2D tangent-plane coverage footprint (`Fail-Fast`).
    pub fn try_new(
        center_ecef: EcefPos,
        inner_radius_m: f64,
        outer_radius_m: f64,
        forward_enu_xy: [f64; 2],
        fov_rad: f64,
    ) -> Result<Self, SpatialError> {
        if !inner_radius_m.is_finite() || inner_radius_m < 0.0 {
            return Err(SpatialError::InvalidRadius {
                radius_m: inner_radius_m,
            });
        }
        if !outer_radius_m.is_finite() || outer_radius_m <= inner_radius_m {
            return Err(SpatialError::InvalidRadius {
                radius_m: outer_radius_m,
            });
        }
        if !forward_enu_xy[0].is_finite() || !forward_enu_xy[1].is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        if !fov_rad.is_finite() || fov_rad <= 0.0 || fov_rad > TAU + 1e-6 {
            return Err(SpatialError::InvalidCoverageGeometry {
                reason: "fov_rad must be finite and in (0, 2*PI]",
            });
        }

        let norm = libm::hypot(forward_enu_xy[0], forward_enu_xy[1]);
        let fwd = if norm > 1e-9 {
            [
                canonicalize_f64(forward_enu_xy[0] / norm),
                canonicalize_f64(forward_enu_xy[1] / norm),
            ]
        } else {
            // Vertical orientation defaults deterministically to due-North in ENU.
            [0.0, 1.0]
        };

        Ok(Self {
            center_ecef,
            inner_radius_m: canonicalize_f64(inner_radius_m),
            outer_radius_m: canonicalize_f64(outer_radius_m),
            forward_enu_xy: fwd,
            fov_rad: canonicalize_f64(fov_rad.min(TAU)),
        })
    }

    #[inline]
    pub fn center_ecef(&self) -> EcefPos {
        self.center_ecef
    }

    #[inline]
    pub fn inner_radius_m(&self) -> f64 {
        self.inner_radius_m
    }

    #[inline]
    pub fn outer_radius_m(&self) -> f64 {
        self.outer_radius_m
    }

    #[inline]
    pub fn forward_enu_xy(&self) -> [f64; 2] {
        self.forward_enu_xy
    }

    #[inline]
    pub fn fov_rad(&self) -> f64 {
        self.fov_rad
    }
}

/// Merged tangent-plane 2D multi-polygon (`outer_rings` CCW, `hole_rings` CW).
#[derive(Debug, Clone, PartialEq)]
pub struct MergedPolygon2d {
    pub anchor: LocalEnuFrame,
    pub outer_rings: Vec<Vec<[f64; 2]>>,
    pub hole_rings: Vec<Vec<[f64; 2]>>,
}

/// Merged global ECEF multi-polygon matching `proto::TacticalGraphic.{outer_rings, hole_rings}`.
#[derive(Debug, Clone, PartialEq)]
pub struct MergedPolygonEcef {
    pub outer_rings: Vec<Vec<EcefPos>>,
    pub hole_rings: Vec<Vec<EcefPos>>,
}

/// Extract deterministic body `+X` unit vector projected onto local `(east, north)` ENU tangent plane.
pub fn body_forward_enu_xy(
    pos_ecef: EcefPos,
    ori_body_to_ecef: glam::Quat,
) -> Result<[f64; 2], SpatialError> {
    let enu = LocalEnuFrame::from_ecef(pos_ecef)?;
    let fwd_ecef = ori_body_to_ecef.as_dquat() * DVec3::X;
    let east = fwd_ecef.dot(enu.east_axis());
    let north = fwd_ecef.dot(enu.north_axis());
    let norm = libm::hypot(east, north);
    if norm > 1e-9 {
        Ok([canonicalize_f64(east / norm), canonicalize_f64(north / norm)])
    } else {
        Ok([0.0, 1.0])
    }
}

/// Perform exact OGC-valid boolean union over `primitives` in a common tangent-plane `LocalEnuFrame`.
pub fn union_coverages_2d(
    primitives: &[CoveragePrimitive2d],
    arc_segments: usize,
) -> Result<MergedPolygon2d, SpatialError> {
    if !(MIN_COVERAGE_ARC_SEGMENTS..=MAX_COVERAGE_ARC_SEGMENTS).contains(&arc_segments) {
        return Err(SpatialError::InvalidCoverageGeometry {
            reason: "arc_segments must be in 8..=256",
        });
    }
    if primitives.is_empty() {
        let origin = EcefPos::try_new(crate::WGS84_SEMI_MAJOR_M, 0.0, 0.0)?;
        return Ok(MergedPolygon2d {
            anchor: LocalEnuFrame::from_ecef(origin)?,
            outer_rings: Vec::new(),
            hole_rings: Vec::new(),
        });
    }

    // Anchor tangent plane at mean ECEF of inputs (falling back to first center if antipodal sum vanishes).
    let mut sum = DVec3::ZERO;
    for p in primitives {
        sum += p.center_ecef.as_dvec3();
    }
    let anchor_vec = sum / (primitives.len() as f64);
    let anchor_ecef = if anchor_vec.length_squared() >= 1.0 {
        EcefPos::from_dvec3(anchor_vec)?
    } else {
        primitives[0].center_ecef
    };
    let anchor = LocalEnuFrame::from_ecef(anchor_ecef)?;

    let mut subj_shapes: Vec<Vec<Vec<[f64; 2]>>> = Vec::with_capacity(primitives.len());
    for prim in primitives {
        let enu = anchor.ecef_to_enu_f64(prim.center_ecef);
        let center = [canonicalize_f64(enu.x), canonicalize_f64(enu.y)];
        subj_shapes.push(discretize_primitive(center, prim, arc_segments));
    }

    let mut options = OverlayOptions::<f64, i64>::default();
    options.ogc = true;
    options.clean_result = true;
    options.preserve_input_collinear = false;
    options.preserve_output_collinear = false;
    let mut overlay = FloatOverlay::<[f64; 2], i64>::from_subj_custom(
        &subj_shapes,
        options,
        Solver::default(),
    );
    let merged = overlay.overlay(OverlayRule::Subject, FillRule::NonZero);

    let mut outer_rings = Vec::new();
    let mut hole_rings = Vec::new();
    for shape in merged {
        let mut contours = shape.into_iter();
        if let Some(outer) = contours.next() {
            if outer.len() >= 3 {
                outer_rings.push(canonicalize_contour(outer));
            }
        }
        for hole in contours {
            if hole.len() >= 3 {
                hole_rings.push(canonicalize_contour(hole));
            }
        }
    }

    Ok(MergedPolygon2d {
        anchor,
        outer_rings,
        hole_rings,
    })
}

/// Merge `primitives` into OGC-valid 2D tangent-plane polygons and reconstruct ECEF ring coordinates.
pub fn union_coverages_to_ecef(
    primitives: &[CoveragePrimitive2d],
    arc_segments: usize,
) -> Result<MergedPolygonEcef, SpatialError> {
    let merged = union_coverages_2d(primitives, arc_segments)?;
    let map_rings = |rings: &[Vec<[f64; 2]>]| -> Vec<Vec<EcefPos>> {
        rings
            .iter()
            .map(|ring| {
                ring.iter()
                    .map(|&[e, n]| merged.anchor.enu_f64_to_ecef(DVec3::new(e, n, 0.0)))
                    .collect()
            })
            .collect()
    };
    Ok(MergedPolygonEcef {
        outer_rings: map_rings(&merged.outer_rings),
        hole_rings: map_rings(&merged.hole_rings),
    })
}

/// Compute 2D shoelace signed area (`> 0` for counter-clockwise rings, `< 0` for clockwise holes).
#[inline]
pub fn signed_area_2d(ring: &[[f64; 2]]) -> f64 {
    if ring.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0f64;
    for i in 0..ring.len() {
        let [x1, y1] = ring[i];
        let [x2, y2] = ring[(i + 1) % ring.len()];
        sum += x1 * y2 - x2 * y1;
    }
    canonicalize_f64(0.5 * sum)
}

/// Check whether any closed polygon ring exhibits strict segment self-intersection or zero-length edges.
pub fn has_self_intersections_2d(rings: &[Vec<[f64; 2]>]) -> bool {
    let mut segs: Vec<(usize, usize, [f64; 2], [f64; 2])> = Vec::new();
    for (ring_idx, ring) in rings.iter().enumerate() {
        if ring.len() < 3 {
            return true;
        }
        for i in 0..ring.len() {
            let a = ring[i];
            let b = ring[(i + 1) % ring.len()];
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            if dx * dx + dy * dy <= 1e-18 {
                return true;
            }
            segs.push((ring_idx, i, a, b));
        }
    }

    for i in 0..segs.len() {
        let (r1, e1, a1, b1) = segs[i];
        let r1_len = rings[r1].len();
        for &(r2, e2, a2, b2) in &segs[i + 1..] {
            if r1 == r2 && (e2 == e1 + 1 || (e1 == 0 && e2 + 1 == r1_len)) {
                continue;
            }
            if segments_properly_intersect(a1, b1, a2, b2) {
                return true;
            }
        }
    }
    false
}

fn canonicalize_contour(pts: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    pts.into_iter()
        .map(|[x, y]| [canonicalize_f64(x), canonicalize_f64(y)])
        .collect()
}

fn discretize_primitive(
    center: [f64; 2],
    prim: &CoveragePrimitive2d,
    arc_segments: usize,
) -> Vec<Vec<[f64; 2]>> {
    let [cx, cy] = center;
    let full_circle = prim.fov_rad >= TAU - 1e-4;

    if full_circle {
        let mut outer = Vec::with_capacity(arc_segments);
        for i in 0..arc_segments {
            let angle = (i as f64) * (TAU / (arc_segments as f64));
            outer.push([
                canonicalize_f64(cx + prim.outer_radius_m * libm::cos(angle)),
                canonicalize_f64(cy + prim.outer_radius_m * libm::sin(angle)),
            ]);
        }
        if prim.inner_radius_m > 1e-3 {
            // CW hole contour paired with CCW outer ring for FillRule::NonZero.
            let mut inner = Vec::with_capacity(arc_segments);
            for i in (0..arc_segments).rev() {
                let angle = (i as f64) * (TAU / (arc_segments as f64));
                inner.push([
                    canonicalize_f64(cx + prim.inner_radius_m * libm::cos(angle)),
                    canonicalize_f64(cy + prim.inner_radius_m * libm::sin(angle)),
                ]);
            }
            vec![outer, inner]
        } else {
            vec![outer]
        }
    } else {
        // Note: `atan2(north, east)` gives standard Cartesian angle from +East axis matching cos/sin!
        let center_angle = libm::atan2(prim.forward_enu_xy[1], prim.forward_enu_xy[0]);
        let half = 0.5 * prim.fov_rad;
        let a_start = center_angle - half;
        let a_end = center_angle + half;
        let steps = libm::ceil((prim.fov_rad / TAU) * (arc_segments as f64))
            .max(4.0) as usize;

        let mut contour = Vec::with_capacity(steps * 2 + 2);
        if prim.inner_radius_m <= 1e-3 {
            contour.push([cx, cy]);
        }
        for i in 0..=steps {
            let t = (i as f64) / (steps as f64);
            let angle = a_start + (a_end - a_start) * t;
            contour.push([
                canonicalize_f64(cx + prim.outer_radius_m * libm::cos(angle)),
                canonicalize_f64(cy + prim.outer_radius_m * libm::sin(angle)),
            ]);
        }
        if prim.inner_radius_m > 1e-3 {
            for i in (0..=steps).rev() {
                let t = (i as f64) / (steps as f64);
                let angle = a_start + (a_end - a_start) * t;
                contour.push([
                    canonicalize_f64(cx + prim.inner_radius_m * libm::cos(angle)),
                    canonicalize_f64(cy + prim.inner_radius_m * libm::sin(angle)),
                ]);
            }
        }
        vec![contour]
    }
}

#[inline]
fn orient_2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn segments_properly_intersect(a1: [f64; 2], b1: [f64; 2], a2: [f64; 2], b2: [f64; 2]) -> bool {
    let max1x = a1[0].max(b1[0]);
    let min1x = a1[0].min(b1[0]);
    let max2x = a2[0].max(b2[0]);
    let min2x = a2[0].min(b2[0]);
    if max1x < min2x - 1e-9 || max2x < min1x - 1e-9 {
        return false;
    }
    let max1y = a1[1].max(b1[1]);
    let min1y = a1[1].min(b1[1]);
    let max2y = a2[1].max(b2[1]);
    let min2y = a2[1].min(b2[1]);
    if max1y < min2y - 1e-9 || max2y < min1y - 1e-9 {
        return false;
    }
    let o1 = orient_2d(a1, b1, a2);
    let o2 = orient_2d(a1, b1, b2);
    let o3 = orient_2d(a2, b2, a1);
    let o4 = orient_2d(a2, b2, b1);
    (o1 * o2) < -1e-9 && (o3 * o4) < -1e-9
}

// Keep unused PI import clean across builds without warnings.
const _: f64 = PI;
