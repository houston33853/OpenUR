//! M1: `our-spatial` — Deterministic planetary spatial math, coordinates, 3D indexing, and kinematics.
//!
//! All transcendental math MUST go through `libm` (and `glam` is locked to `scalar-math` + `libm`)
//! to guarantee bit-identical `f64`/`f32` results across `arm64` (Apple Silicon) and `x86_64`
//! (Linux/Windows) targets.

#![deny(unsafe_code)]

pub mod coords;
pub mod coverage;
pub mod dem;
pub mod env;
pub mod hash;
pub mod index;
pub mod kinematics;
pub mod los;

pub use coords::{
    canonicalize_unit_quat, ecef_to_lla, lla_to_ecef, normalize_lon_rad, pack_quat_i16,
    tangent_bearing_rad, unpack_quat_i16, within_fov_cone, BoundingSphereEcef, EcefPos, LlaCoord,
    LocalEnuFrame, TransformEcef, MIN_VALID_ALT_M, WGS84_ECC_SQ, WGS84_FLATTENING,
    WGS84_INV_FLATTENING, WGS84_SECOND_ECC_SQ, WGS84_SEMI_MAJOR_M, WGS84_SEMI_MINOR_M,
};
pub use coverage::{
    body_forward_enu_xy, has_self_intersections_2d, signed_area_2d, union_coverages_2d,
    union_coverages_to_ecef, CoveragePrimitive2d, MergedPolygon2d, MergedPolygonEcef,
    DEFAULT_COVERAGE_ARC_SEGMENTS, MAX_COVERAGE_ARC_SEGMENTS, MIN_COVERAGE_ARC_SEGMENTS,
};
pub use dem::{
    encode_ourdem_v1, DemTile, DemTileStore, DemWaterSpec, MAX_DEM_AXIS_POSTS,
    MAX_PLAUSIBLE_DEM_ALT_M, OURDEM_HEADER_BYTES, OURDEM_MAGIC_V1,
};
pub use env::{
    raymarch_los_reference, AnalyticalRidgeEnv, DemTileKey, ElevationSource, EnvProvider,
    EnvSample, LosResult, Wgs84FallbackEnv,
};
pub use hash::{canonicalize_f32, canonicalize_f64, DeterministicHasher};
pub use index::{EntityId, SpatialEntry, SpatialIndex3d};
pub use kinematics::{
    ellipsoid_normal_ecef, orientation_from_enu_heading_pitch, step_kinematics,
    step_kinematics_with_env, KinematicEnvelope, KinematicsComponent, MobilityDomain,
    MotionIntent, WGS84_GM_M3_S2, WGS84_OMEGA_RAD_S,
};
pub use los::query_los_quadtree;

/// Logical isolation domain for spatial coordinates.
///
/// `0` is the default global open-world WGS84 ECEF space.
/// Non-zero values are reserved for interior, underground, or isolated sub-spaces.
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    Default,
    serde::Serialize,
    serde::Deserialize,
)]
pub struct SpaceZoneId(pub u32);

impl SpaceZoneId {
    /// Default global open-world space zone.
    pub const GLOBAL: Self = Self(0);
}

/// Fail-fast validation errors for spatial coordinates, transforms, bounds, indexing, and kinematics.
#[derive(Debug, Clone, Copy, PartialEq, thiserror::Error)]
pub enum SpatialError {
    #[error("coordinate, velocity, or orientation contains NaN or Infinity")]
    NonFiniteCoordinate,

    #[error("latitude {lat_rad} rad is outside valid geodetic range [-pi/2, +pi/2]")]
    InvalidLatitudeRad { lat_rad: f64 },

    #[error("ellipsoidal altitude {alt_m} m is below minimum safe bound (-100,000 m)")]
    BelowMinimumAltitude { alt_m: f64 },

    #[error("bounding radius {radius_m} m must be finite and non-negative")]
    InvalidRadius { radius_m: f64 },

    #[error("quaternion norm^2 ({norm_sq}) is too close to zero to normalize")]
    DegenerateQuaternion { norm_sq: f32 },

    #[error("duplicate entity_id {entity_id} inserted into SpatialIndex3d")]
    DuplicateEntityId { entity_id: EntityId },

    #[error("invalid kinematic envelope: {reason}")]
    InvalidKinematicEnvelope { reason: &'static str },

    #[error("integration step dt_sec ({dt_sec}) must be finite and strictly positive")]
    InvalidDeltaTime { dt_sec: f64 },

    #[error("invalid .ourdem tile or key: {reason}")]
    InvalidDemTile { reason: &'static str },

    #[error(".ourdem SHA-256 content integrity check failed")]
    DemChecksumMismatch,

    #[error("DEM tile size ({tile_bytes} B) exceeds store quota ({max_quota_bytes} B)")]
    DemQuotaExceeded {
        tile_bytes: usize,
        max_quota_bytes: usize,
    },

    #[error("invalid coverage geometry: {reason}")]
    InvalidCoverageGeometry { reason: &'static str },
}
