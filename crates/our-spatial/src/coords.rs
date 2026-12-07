//! Planetary WGS84 coordinate primitives and deterministic closed-form transformations:
//! `LlaCoord <-> EcefPos (f64) <-> LocalEnuFrame (f64 / f32 Floating Origin)`.
//!
//! Design invariants:
//! 1. Zero platform math drift: all non-arithmetic operations (`sin`, `cos`, `atan2`, `hypot`,
//!    `sqrt`, `fmod`, `fabs`, `copysign`) strictly invoke software `libm`, and no FMA (`mul_add`)
//!    is used, ensuring bit-identical `f64` outputs on `arm64` and `x86_64`.
//! 2. Unbreakable encapsulation (Single Canonical Entry): `EcefPos`, `LlaCoord`, `TransformEcef`,
//!    and `BoundingSphereEcef` keep fields private and validate invariants even during `serde`
//!    deserialization (`#[serde(try_from = ...)]`), so `NaN`, `Inf`, `-0.0`, or out-of-range
//!    values can never enter the spatial domain.
//! 3. Zero polar or antimeridian singularities: closed-form unrolled Bowring + orthogonal altitude
//!    projection handles `±90°` poles, `±180°` antimeridian, `-11 km` deep ocean trenches, and
//!    `36,000 km` geostationary orbits with sub-micrometer round-trip accuracy (`<< 1 mm`).

use core::f64::consts::{FRAC_PI_2, PI, TAU};
use glam::{DVec3, Quat, Vec3};
use serde::{Deserialize, Serialize};

use crate::hash::{canonicalize_f32, canonicalize_f64, DeterministicHasher};
use crate::{SpaceZoneId, SpatialError};

/// WGS84 semi-major axis `a` in meters.
pub const WGS84_SEMI_MAJOR_M: f64 = 6_378_137.0;

/// WGS84 inverse flattening `1 / f`.
pub const WGS84_INV_FLATTENING: f64 = 298.257_223_563;

/// WGS84 flattening `f`.
pub const WGS84_FLATTENING: f64 = 1.0 / WGS84_INV_FLATTENING;

/// WGS84 semi-minor axis `b = a * (1 - f)` in meters.
pub const WGS84_SEMI_MINOR_M: f64 = WGS84_SEMI_MAJOR_M * (1.0 - WGS84_FLATTENING);

/// WGS84 first eccentricity squared `e^2 = f * (2 - f)`.
pub const WGS84_ECC_SQ: f64 = WGS84_FLATTENING * (2.0 - WGS84_FLATTENING);

/// WGS84 second eccentricity squared `e'^2 = e^2 / (1 - e^2)`.
pub const WGS84_SECOND_ECC_SQ: f64 = WGS84_ECC_SQ / (1.0 - WGS84_ECC_SQ);

/// Minimum valid ellipsoidal altitude (`-100 km`), safely above the ~42.7 km WGS84 evolute cusp
/// while accommodating deep-ocean trenches (`-11 km`) and deep underground facilities.
pub const MIN_VALID_ALT_M: f64 = -100_000.0;

#[derive(Deserialize)]
struct RawEcefPos {
    x: f64,
    y: f64,
    z: f64,
}

/// Authoritative 3D Earth-Centered, Earth-Fixed (ECEF) position in meters (`f64`).
///
/// Fields are private to guarantee all instances are finite and `-0.0`-canonicalized,
/// including instances deserialized via `serde`.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(try_from = "RawEcefPos")]
pub struct EcefPos {
    x: f64,
    y: f64,
    z: f64,
}

impl TryFrom<RawEcefPos> for EcefPos {
    type Error = SpatialError;

    #[inline]
    fn try_from(raw: RawEcefPos) -> Result<Self, Self::Error> {
        Self::try_new(raw.x, raw.y, raw.z)
    }
}

impl EcefPos {
    /// Canonical constructor: fails fast on `NaN`/`Inf` and normalizes `-0.0 -> +0.0`
    /// via IEEE-754 branchless `v + 0.0`.
    #[inline]
    pub fn try_new(x: f64, y: f64, z: f64) -> Result<Self, SpatialError> {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        Ok(Self {
            x: x + 0.0,
            y: y + 0.0,
            z: z + 0.0,
        })
    }

    /// Convenience constructor for known-finite values (panics on `NaN`/`Inf`; use `try_new` at boundaries).
    #[inline]
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self::try_new(x, y, z).expect("EcefPos components must be finite")
    }

    #[inline]
    pub fn from_dvec3(v: DVec3) -> Result<Self, SpatialError> {
        Self::try_new(v.x, v.y, v.z)
    }

    #[inline]
    pub fn x(self) -> f64 {
        self.x
    }

    #[inline]
    pub fn y(self) -> f64 {
        self.y
    }

    #[inline]
    pub fn z(self) -> f64 {
        self.z
    }

    #[inline]
    pub fn as_dvec3(self) -> DVec3 {
        DVec3::new(self.x, self.y, self.z)
    }

    /// Euclidean distance in meters between two ECEF points, using software `libm::sqrt`.
    #[inline]
    pub fn distance_m(self, other: Self) -> f64 {
        let dx = self.x - other.x;
        let dy = self.y - other.y;
        let dz = self.z - other.z;
        libm::sqrt(dx * dx + dy * dy + dz * dz)
    }

    /// Squared Euclidean distance in meters^2 (avoids `sqrt` in spatial range checks).
    #[inline]
    pub fn distance_sq_m2(self, other: Self) -> f64 {
        let dx = self.x - other.x;
        let dy = self.y - other.y;
        let dz = self.z - other.z;
        dx * dx + dy * dy + dz * dz
    }

    /// Append canonical IEEE-754 little-endian bits into a `DeterministicHasher`.
    #[inline]
    pub fn hash_into(self, hasher: &mut DeterministicHasher) {
        hasher.write_f64(self.x);
        hasher.write_f64(self.y);
        hasher.write_f64(self.z);
    }
}

#[derive(Deserialize)]
struct RawLlaCoord {
    lat_rad: f64,
    lon_rad: f64,
    alt_m: f64,
}

/// Validated WGS84 Geodetic Latitude, Longitude, and Ellipsoidal Altitude.
///
/// - `lat_rad` is guaranteed in `[-pi/2, +pi/2]`;
/// - `lon_rad` is canonically wrapped into `(-pi, +pi]` (`-180°` maps to `+180°`, poles pin to `0.0`);
/// - `alt_m` is guaranteed `>= MIN_VALID_ALT_M` (`-100 km`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawLlaCoord")]
pub struct LlaCoord {
    lat_rad: f64,
    lon_rad: f64,
    alt_m: f64,
}

impl TryFrom<RawLlaCoord> for LlaCoord {
    type Error = SpatialError;

    #[inline]
    fn try_from(raw: RawLlaCoord) -> Result<Self, Self::Error> {
        Self::from_radians(raw.lat_rad, raw.lon_rad, raw.alt_m)
    }
}

impl LlaCoord {
    /// Construct from radians and meters, failing fast if out of geodetic bounds.
    pub fn from_radians(lat_rad: f64, lon_rad: f64, alt_m: f64) -> Result<Self, SpatialError> {
        if !lat_rad.is_finite() || !lon_rad.is_finite() || !alt_m.is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        if !(-FRAC_PI_2..=FRAC_PI_2).contains(&lat_rad) {
            return Err(SpatialError::InvalidLatitudeRad { lat_rad });
        }
        if alt_m < MIN_VALID_ALT_M {
            return Err(SpatialError::BelowMinimumAltitude { alt_m });
        }
        // At exact geographic poles, longitude is physically undefined; canonically pin to `0.0`.
        let canonical_lon = if libm::fabs(lat_rad) == FRAC_PI_2 {
            0.0
        } else {
            normalize_lon_rad(lon_rad)
        };
        Ok(Self {
            lat_rad: canonicalize_f64(lat_rad),
            lon_rad: canonical_lon,
            alt_m: canonicalize_f64(alt_m),
        })
    }

    /// Construct from degrees (`lat_deg` in `[-90, 90]`, `lon_deg` wrapped to `(-180, 180]`) and meters.
    pub fn from_degrees(lat_deg: f64, lon_deg: f64, alt_m: f64) -> Result<Self, SpatialError> {
        if !lat_deg.is_finite() || !lon_deg.is_finite() || !alt_m.is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        if !(-90.0..=90.0).contains(&lat_deg) {
            return Err(SpatialError::InvalidLatitudeRad {
                lat_rad: lat_deg.to_radians(),
            });
        }
        let lat_rad = if lat_deg == 90.0 {
            FRAC_PI_2
        } else if lat_deg == -90.0 {
            -FRAC_PI_2
        } else {
            lat_deg.to_radians()
        };
        let lon_rad = if libm::fabs(lon_deg) == 180.0 {
            PI
        } else {
            lon_deg.to_radians()
        };
        Self::from_radians(lat_rad, lon_rad, alt_m)
    }

    #[inline]
    pub fn lat_rad(self) -> f64 {
        self.lat_rad
    }

    #[inline]
    pub fn lon_rad(self) -> f64 {
        self.lon_rad
    }

    #[inline]
    pub fn alt_m(self) -> f64 {
        self.alt_m
    }

    #[inline]
    pub fn lat_deg(self) -> f64 {
        self.lat_rad.to_degrees()
    }

    #[inline]
    pub fn lon_deg(self) -> f64 {
        self.lon_rad.to_degrees()
    }

    #[inline]
    pub fn to_ecef(self) -> EcefPos {
        lla_to_ecef(self)
    }

    #[inline]
    pub fn hash_into(self, hasher: &mut DeterministicHasher) {
        hasher.write_f64(self.lat_rad);
        hasher.write_f64(self.lon_rad);
        hasher.write_f64(self.alt_m);
    }
}

/// Normalize any finite longitude in radians into the canonical half-open interval `(-pi, +pi]`.
#[inline]
pub fn normalize_lon_rad(lon_rad: f64) -> f64 {
    if (-PI < lon_rad) && (lon_rad <= PI) {
        return canonicalize_f64(lon_rad);
    }
    if lon_rad == -PI {
        return PI;
    }
    let mut wrapped = libm::fmod(lon_rad, TAU);
    if wrapped <= -PI {
        wrapped += TAU;
    } else if wrapped > PI {
        wrapped -= TAU;
    }
    if wrapped == -PI {
        PI
    } else {
        canonicalize_f64(wrapped)
    }
}

/// Deterministic closed-form WGS84 `LlaCoord -> EcefPos` conversion using software `libm`.
pub fn lla_to_ecef(lla: LlaCoord) -> EcefPos {
    let (sin_lat, cos_lat) = if libm::fabs(lla.lat_rad) == FRAC_PI_2 {
        (libm::copysign(1.0, lla.lat_rad), 0.0)
    } else {
        (libm::sin(lla.lat_rad), libm::cos(lla.lat_rad))
    };

    if cos_lat == 0.0 {
        let z = (WGS84_SEMI_MINOR_M + lla.alt_m) * sin_lat;
        return EcefPos::new(0.0, 0.0, z);
    }

    let (sin_lon, cos_lon) = if lla.lon_rad == PI {
        (0.0, -1.0)
    } else {
        (libm::sin(lla.lon_rad), libm::cos(lla.lon_rad))
    };

    let n = WGS84_SEMI_MAJOR_M / libm::sqrt(1.0 - WGS84_ECC_SQ * sin_lat * sin_lat);
    let horiz = (n + lla.alt_m) * cos_lat;
    let x = horiz * cos_lon;
    let y = horiz * sin_lon;
    let z = (n * (1.0 - WGS84_ECC_SQ) + lla.alt_m) * sin_lat;

    EcefPos::new(x, y, z)
}

/// Deterministic closed-form WGS84 `EcefPos -> LlaCoord` conversion.
///
/// Uses an unrolled 2-pass Bowring parametric refinement paired with Vermeille/Fukushima's
/// branchless orthogonal altitude formula:
/// `h = p * cos(phi) + z * sin(phi) - a * sqrt(1 - e^2 * sin^2(phi))`
/// which has zero polar singularity (`cos(phi) == 0` safe) and sub-nanometer accuracy from
/// `-100 km` underground up to `> 1,000,000 km` deep space.
pub fn ecef_to_lla(ecef: EcefPos) -> Result<LlaCoord, SpatialError> {
    let p = libm::hypot(ecef.x, ecef.y);
    let z = ecef.z;

    // Exact polar axis (`x == 0 && y == 0`).
    if p == 0.0 {
        let abs_z = libm::fabs(z);
        let alt_m = abs_z - WGS84_SEMI_MINOR_M;
        if alt_m < MIN_VALID_ALT_M {
            return Err(SpatialError::BelowMinimumAltitude { alt_m });
        }
        let lat_rad = libm::copysign(FRAC_PI_2, z);
        return LlaCoord::from_radians(lat_rad, 0.0, alt_m);
    }

    // Fast reject points deep inside Earth's core/evolute before parametric division.
    let r = libm::hypot(p, z);
    if r < WGS84_SEMI_MINOR_M + MIN_VALID_ALT_M - 50_000.0 {
        return Err(SpatialError::BelowMinimumAltitude {
            alt_m: r - WGS84_SEMI_MINOR_M,
        });
    }

    let lon_rad = normalize_lon_rad(libm::atan2(ecef.y, ecef.x));

    // Bowring initial parametric seed + 2 fixed algebraic passes (4th-order in e^2 per pass -> < 1e-16 rad).
    let mut t_sin = WGS84_SEMI_MINOR_M * z * (1.0 + WGS84_SECOND_ECC_SQ * WGS84_SEMI_MINOR_M / r);
    let mut t_cos = WGS84_SEMI_MAJOR_M * p;

    let mut sin_lat = 0.0;
    let mut cos_lat = 1.0;
    for _ in 0..2 {
        let hyp_b = libm::hypot(t_sin, t_cos);
        let sb = t_sin / hyp_b;
        let cb = t_cos / hyp_b;
        let num = z + WGS84_SECOND_ECC_SQ * WGS84_SEMI_MINOR_M * (sb * sb * sb);
        let den = p - WGS84_ECC_SQ * WGS84_SEMI_MAJOR_M * (cb * cb * cb);
        let hyp_phi = libm::hypot(num, den);
        sin_lat = num / hyp_phi;
        cos_lat = den / hyp_phi;
        t_sin = (1.0 - WGS84_FLATTENING) * num;
        t_cos = den;
    }

    let lat_rad = libm::atan2(sin_lat, cos_lat).clamp(-FRAC_PI_2, FRAC_PI_2);
    let alt_m = p * cos_lat + z * sin_lat
        - WGS84_SEMI_MAJOR_M * libm::sqrt(1.0 - WGS84_ECC_SQ * sin_lat * sin_lat);

    if alt_m < MIN_VALID_ALT_M {
        return Err(SpatialError::BelowMinimumAltitude { alt_m });
    }

    LlaCoord::from_radians(lat_rad, lon_rad, alt_m)
}

/// Normalize a 3D attitude quaternion deterministically using `libm::sqrtf`, canonicalizing to the
/// positive hemisphere (`w >= 0`, or first non-zero axis `> 0` when `w == 0`) so antipodal `q` and `-q`
/// produce identical `state_hash` and `i16` wire representations.
pub fn canonicalize_unit_quat(raw: Quat) -> Result<Quat, SpatialError> {
    let [mut x, mut y, mut z, mut w] = raw.to_array();
    if !x.is_finite() || !y.is_finite() || !z.is_finite() || !w.is_finite() {
        return Err(SpatialError::NonFiniteCoordinate);
    }
    let norm_sq = (x * x) + (y * y) + (z * z) + (w * w);
    if norm_sq < 1e-12 {
        return Err(SpatialError::DegenerateQuaternion { norm_sq });
    }
    let inv_norm = 1.0_f32 / libm::sqrtf(norm_sq);
    x *= inv_norm;
    y *= inv_norm;
    z *= inv_norm;
    w *= inv_norm;

    // Canonical double-cover hemisphere: force the first significant component (preferring `w`) >= 0.
    canonicalize_quat_hemisphere(Quat::from_xyzw(x, y, z, w))
}

#[inline]
fn canonicalize_quat_hemisphere(q: Quat) -> Result<Quat, SpatialError> {
    let [mut x, mut y, mut z, mut w] = q.to_array();
    let flip = if w != 0.0 {
        w < 0.0
    } else if x != 0.0 {
        x < 0.0
    } else if y != 0.0 {
        y < 0.0
    } else {
        z < 0.0
    };
    if flip {
        x = -x;
        y = -y;
        z = -z;
        w = -w;
    }

    Ok(Quat::from_xyzw(
        canonicalize_f32(x),
        canonicalize_f32(y),
        canonicalize_f32(z),
        canonicalize_f32(w),
    ))
}

/// Quantize a canonical unit quaternion `(x, y, z, w)` into `[-32767, 32767]` for the 56B `StateFrame`
/// wire format (`proto/README.md §2.2`, angular error `< 0.003°`).
#[inline]
pub fn pack_quat_i16(unit_quat: Quat) -> [i16; 4] {
    const SCALE: f32 = 32_767.0;
    let [x, y, z, w] = unit_quat.to_array();
    [
        libm::roundf(x.clamp(-1.0, 1.0) * SCALE) as i16,
        libm::roundf(y.clamp(-1.0, 1.0) * SCALE) as i16,
        libm::roundf(z.clamp(-1.0, 1.0) * SCALE) as i16,
        libm::roundf(w.clamp(-1.0, 1.0) * SCALE) as i16,
    ]
}

/// Unpack a quantized `[i16; 4]` quaternion from `StateFrame` back into a canonical unit `Quat`.
#[inline]
pub fn unpack_quat_i16(packed: [i16; 4]) -> Result<Quat, SpatialError> {
    const INV_SCALE: f32 = 1.0 / 32_767.0;
    let raw = Quat::from_xyzw(
        packed[0] as f32 * INV_SCALE,
        packed[1] as f32 * INV_SCALE,
        packed[2] as f32 * INV_SCALE,
        packed[3] as f32 * INV_SCALE,
    );
    canonicalize_unit_quat(raw)
}

#[derive(Deserialize)]
struct RawTransformEcef {
    space_zone: SpaceZoneId,
    pos_ecef: EcefPos,
    ori_quat: Quat,
}

/// Layer 0 authoritative spatial transform component (`DOMAIN_AND_DATA_MODEL.md §3.1` & `proto::TransformECEF`).
///
/// Combines `SpaceZoneId`, double-precision `EcefPos`, and a canonicalized unit attitude quaternion `ori_quat`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawTransformEcef")]
pub struct TransformEcef {
    space_zone: SpaceZoneId,
    pos_ecef: EcefPos,
    ori_quat: Quat,
}

impl TryFrom<RawTransformEcef> for TransformEcef {
    type Error = SpatialError;

    #[inline]
    fn try_from(raw: RawTransformEcef) -> Result<Self, Self::Error> {
        // Preserve already-normalized quaternions bit-for-bit across serialize/deserialize round-trips:
        // dividing by `sqrt(norm_sq)` again can perturb components by 1 ULP and break snapshot hashes.
        let [x, y, z, w] = raw.ori_quat.to_array();
        if !x.is_finite() || !y.is_finite() || !z.is_finite() || !w.is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        let norm_sq = (x * x) + (y * y) + (z * z) + (w * w);
        if norm_sq < 1e-12 {
            return Err(SpatialError::DegenerateQuaternion { norm_sq });
        }
        let ori_quat = if libm::fabsf(norm_sq - 1.0) <= 1e-5 {
            canonicalize_quat_hemisphere(raw.ori_quat)?
        } else {
            canonicalize_unit_quat(raw.ori_quat)?
        };
        Ok(Self {
            space_zone: raw.space_zone,
            pos_ecef: raw.pos_ecef,
            ori_quat,
        })
    }
}

impl TransformEcef {
    /// Construct a validated `TransformEcef`, normalizing and canonicalizing `ori_quat`.
    #[inline]
    pub fn try_new(
        space_zone: SpaceZoneId,
        pos_ecef: EcefPos,
        ori_quat: Quat,
    ) -> Result<Self, SpatialError> {
        Ok(Self {
            space_zone,
            pos_ecef,
            ori_quat: canonicalize_unit_quat(ori_quat)?,
        })
    }

    /// Construct at `pos_ecef` in `SpaceZoneId::GLOBAL` with identity orientation `(0, 0, 0, 1)`.
    #[inline]
    pub fn from_global_pos(pos_ecef: EcefPos) -> Self {
        Self {
            space_zone: SpaceZoneId::GLOBAL,
            pos_ecef,
            ori_quat: Quat::IDENTITY,
        }
    }

    #[inline]
    pub fn space_zone(&self) -> SpaceZoneId {
        self.space_zone
    }

    #[inline]
    pub fn pos_ecef(&self) -> EcefPos {
        self.pos_ecef
    }

    #[inline]
    pub fn ori_quat(&self) -> Quat {
        self.ori_quat
    }

    #[inline]
    pub fn set_pos_ecef(&mut self, pos_ecef: EcefPos) {
        self.pos_ecef = pos_ecef;
    }

    #[inline]
    pub fn set_ori_quat(&mut self, ori_quat: Quat) -> Result<(), SpatialError> {
        self.ori_quat = canonicalize_unit_quat(ori_quat)?;
        Ok(())
    }

    #[inline]
    pub fn hash_into(&self, hasher: &mut DeterministicHasher) {
        hasher.write_u32(self.space_zone.0);
        self.pos_ecef.hash_into(hasher);
        let [x, y, z, w] = self.ori_quat.to_array();
        hasher.write_f32(x);
        hasher.write_f32(y);
        hasher.write_f32(z);
        hasher.write_f32(w);
    }
}

/// Local East-North-Up (ENU) right-handed tangent frame anchored at a `f64` ECEF Floating Origin.
///
/// Used both for local tactical tangent-plane calculations (`f64`) and GPU rendering camera
/// Floating Origin (`f32`), subtracting the `6.37e6 m` Earth radius in `f64` before casting to `f32`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalEnuFrame {
    origin_ecef: EcefPos,
    east: DVec3,
    north: DVec3,
    up: DVec3,
}

impl LocalEnuFrame {
    /// Build a right-handed ENU tangent frame at `origin_lla`.
    pub fn from_lla(origin_lla: LlaCoord) -> Self {
        let origin_ecef = lla_to_ecef(origin_lla);
        Self::from_origin_and_angles(origin_ecef, origin_lla.lat_rad, origin_lla.lon_rad)
    }

    /// Build a right-handed ENU tangent frame anchored at exact `origin_ecef`
    /// (`ecef_to_enu_f32(origin_ecef)` is guaranteed to equal `Vec3::ZERO`).
    pub fn from_ecef(origin_ecef: EcefPos) -> Result<Self, SpatialError> {
        let lla = ecef_to_lla(origin_ecef)?;
        Ok(Self::from_origin_and_angles(
            origin_ecef,
            lla.lat_rad,
            lla.lon_rad,
        ))
    }

    fn from_origin_and_angles(origin_ecef: EcefPos, lat_rad: f64, lon_rad: f64) -> Self {
        let (sin_lat, cos_lat) = if libm::fabs(lat_rad) == FRAC_PI_2 {
            (libm::copysign(1.0, lat_rad), 0.0)
        } else {
            (libm::sin(lat_rad), libm::cos(lat_rad))
        };
        let (sin_lon, cos_lon) = if lon_rad == PI {
            (0.0, -1.0)
        } else {
            (libm::sin(lon_rad), libm::cos(lon_rad))
        };

        let east = DVec3::new(
            canonicalize_f64(-sin_lon),
            canonicalize_f64(cos_lon),
            0.0,
        );
        let north = DVec3::new(
            canonicalize_f64(-sin_lat * cos_lon),
            canonicalize_f64(-sin_lat * sin_lon),
            canonicalize_f64(cos_lat),
        );
        let up = DVec3::new(
            canonicalize_f64(cos_lat * cos_lon),
            canonicalize_f64(cos_lat * sin_lon),
            canonicalize_f64(sin_lat),
        );

        Self {
            origin_ecef,
            east,
            north,
            up,
        }
    }

    #[inline]
    pub fn origin_ecef(&self) -> EcefPos {
        self.origin_ecef
    }

    #[inline]
    pub fn east_axis(&self) -> DVec3 {
        self.east
    }

    #[inline]
    pub fn north_axis(&self) -> DVec3 {
        self.north
    }

    #[inline]
    pub fn up_axis(&self) -> DVec3 {
        self.up
    }

    /// Exact double-precision `ECEF -> Local ENU` offset in meters.
    #[inline]
    pub fn ecef_to_enu_f64(&self, target: EcefPos) -> DVec3 {
        let delta = target.as_dvec3() - self.origin_ecef.as_dvec3();
        DVec3::new(
            canonicalize_f64(delta.dot(self.east)),
            canonicalize_f64(delta.dot(self.north)),
            canonicalize_f64(delta.dot(self.up)),
        )
    }

    /// Exact double-precision `Local ENU -> ECEF` reconstruction.
    #[inline]
    pub fn enu_f64_to_ecef(&self, enu: DVec3) -> EcefPos {
        let world = self.origin_ecef.as_dvec3()
            + self.east * enu.x
            + self.north * enu.y
            + self.up * enu.z;
        EcefPos::new(world.x, world.y, world.z)
    }

    /// Floating-origin `ECEF (f64) -> Local ENU (f32)` for GPU/viewport consumption.
    ///
    /// Subtracts `origin_ecef` and projects onto ENU axes in `f64` BEFORE narrowing to `f32`.
    #[inline]
    pub fn ecef_to_enu_f32(&self, target: EcefPos) -> Vec3 {
        let enu64 = self.ecef_to_enu_f64(target);
        Vec3::new(
            canonicalize_f32(enu64.x as f32),
            canonicalize_f32(enu64.y as f32),
            canonicalize_f32(enu64.z as f32),
        )
    }

    /// Reconstruct `ECEF (f64)` from a local `f32` ENU offset relative to `origin_ecef`.
    #[inline]
    pub fn enu_f32_to_ecef(&self, enu: Vec3) -> EcefPos {
        self.enu_f64_to_ecef(DVec3::new(enu.x as f64, enu.y as f64, enu.z as f64))
    }

    /// Rotate a free directional/velocity vector from ECEF (`f64`) into local ENU (`f32`) without translation.
    #[inline]
    pub fn vector_ecef_to_enu_f32(&self, vec_ecef: DVec3) -> Vec3 {
        Vec3::new(
            canonicalize_f32(vec_ecef.dot(self.east) as f32),
            canonicalize_f32(vec_ecef.dot(self.north) as f32),
            canonicalize_f32(vec_ecef.dot(self.up) as f32),
        )
    }
}

#[derive(Deserialize)]
struct RawBoundingSphereEcef {
    zone: SpaceZoneId,
    center: EcefPos,
    radius_m: f64,
}

/// 3D Bounding Sphere in ECEF space, isolated by `SpaceZoneId` (matches `proto` `BoundingSphereECEF`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawBoundingSphereEcef")]
pub struct BoundingSphereEcef {
    zone: SpaceZoneId,
    center: EcefPos,
    radius_m: f64,
}

impl TryFrom<RawBoundingSphereEcef> for BoundingSphereEcef {
    type Error = SpatialError;

    #[inline]
    fn try_from(raw: RawBoundingSphereEcef) -> Result<Self, Self::Error> {
        Self::try_new(raw.zone, raw.center, raw.radius_m)
    }
}

impl BoundingSphereEcef {
    pub fn try_new(zone: SpaceZoneId, center: EcefPos, radius_m: f64) -> Result<Self, SpatialError> {
        if !radius_m.is_finite() || radius_m < 0.0 {
            return Err(SpatialError::InvalidRadius { radius_m });
        }
        Ok(Self {
            zone,
            center,
            radius_m: canonicalize_f64(radius_m),
        })
    }

    #[inline]
    pub fn zone(&self) -> SpaceZoneId {
        self.zone
    }

    #[inline]
    pub fn center(&self) -> EcefPos {
        self.center
    }

    #[inline]
    pub fn radius_m(&self) -> f64 {
        self.radius_m
    }

    /// Returns `true` iff `point_zone == self.zone` and `distance(center, point) <= radius_m`.
    #[inline]
    pub fn contains(&self, point_zone: SpaceZoneId, point: EcefPos) -> bool {
        if self.zone != point_zone {
            return false;
        }
        self.center.distance_sq_m2(point) <= self.radius_m * self.radius_m
    }

    /// Returns `true` iff both spheres share the same `SpaceZoneId` and overlap/touch.
    #[inline]
    pub fn intersects(&self, other: &Self) -> bool {
        if self.zone != other.zone {
            return false;
        }
        let sum_r = self.radius_m + other.radius_m;
        self.center.distance_sq_m2(other.center) <= sum_r * sum_r
    }
}

/// Deterministic cross-platform field-of-view cone check around body forward `+X` (`ori_quat * X`)
/// using software `libm::cos` / `libm::sqrt` (`ROADMAP.md §1.2d`).
#[inline]
pub fn within_fov_cone(ori_quat: Quat, delta_ecef: DVec3, fov_rad: f32) -> bool {
    if !fov_rad.is_finite() || fov_rad <= 0.0 {
        return false;
    }
    if (fov_rad as f64) >= TAU - 1e-4 {
        return true;
    }
    let dist_sq = delta_ecef.length_squared();
    if dist_sq <= 1e-9 {
        return true;
    }
    let fwd3 = ori_quat * Vec3::X;
    let fwd = DVec3::new(fwd3.x as f64, fwd3.y as f64, fwd3.z as f64);
    let fwd_sq = fwd.length_squared();
    if fwd_sq <= 1e-12 {
        return false;
    }
    let cos_half = libm::cos((fov_rad as f64) * 0.5);
    fwd.dot(delta_ecef) >= cos_half * libm::sqrt(dist_sq * fwd_sq)
}

/// Deterministic local-ENU azimuth bearing `(0 = North, +PI/2 = East)` from `origin` to `target`
/// using software `libm::atan2` (`ROADMAP.md §1.2d`).
#[inline]
pub fn tangent_bearing_rad(origin: EcefPos, target: EcefPos) -> Result<f32, SpatialError> {
    let enu = LocalEnuFrame::from_ecef(origin)?;
    let delta = target.as_dvec3() - origin.as_dvec3();
    let east = delta.dot(enu.east_axis());
    let north = delta.dot(enu.north_axis());
    if east * east + north * north <= 1e-12 {
        return Ok(0.0);
    }
    Ok(canonicalize_f32(libm::atan2(east, north) as f32))
}
