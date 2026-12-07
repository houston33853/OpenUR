//! Componentized second-order kinematic envelopes and singularity-free 3D ECEF integration
//! (`DOMAIN_AND_DATA_MODEL.md §3.1`, Node `1.1b`, Step `1.1b.2`).
//!
//! Coordinate & Body-Frame Convention (Unified across OUR):
//! - **World Frame**: 3D Cartesian WGS84 ECEF (`f64` position & velocity), completely avoiding
//!   spherical `(lat, lon, heading)` `1 / cos(lat)` polar singularities and `±180°` wrap jumps.
//! - **Body Frame (ISO 8855 / FLU Right-Handed)**:
//!   - `+X`: Forward (nose / bow),
//!   - `+Y`: Left (port wing),
//!   - `+Z`: Up (dorsal), satisfying `+X × +Y = +Z`.
//!   - Positive angular velocity around `+Z` (`yaw_rate_rps > 0`) turns counter-clockwise (left)
//!     viewed from above; negative turns clockwise (right).
//!   - Positive angular velocity around `+Y` (`pitch_rate_rps > 0`) pitches nose-down; negative
//!     pitches nose-up. (Accordingly, `MotionIntent::pitch_or_climb > 0` commands climb / nose-up!)
//! - **Curvature Parallel Transport**: as non-orbital craft (`Air`, `Ground`, `Surface`,
//!   `Subsurface`) move over the curved WGS84 ellipsoid, their attitude quaternion is parallel-
//!   transported by the minimal arc from `up_old -> up_new`, keeping level cruise tangent to the
//!   horizon all the way around the Earth and directly across the North and South Poles.

use glam::{DMat3, DVec3, Mat3, Quat, Vec3};
use serde::{Deserialize, Serialize};

use crate::coords::{
    canonicalize_unit_quat, ecef_to_lla, lla_to_ecef, EcefPos, LlaCoord, LocalEnuFrame,
    TransformEcef, MIN_VALID_ALT_M, WGS84_ECC_SQ, WGS84_FLATTENING, WGS84_SECOND_ECC_SQ,
    WGS84_SEMI_MAJOR_M, WGS84_SEMI_MINOR_M,
};
use crate::env::{EnvProvider, EnvSample};
use crate::hash::{canonicalize_f32, canonicalize_f64, DeterministicHasher};
use crate::{SpaceZoneId, SpatialError};

/// WGS84 Earth gravitational parameter `GM` (`m^3 / s^2`).
pub const WGS84_GM_M3_S2: f64 = 3.986_004_418e14;

/// WGS84 nominal Earth rotation rate `omega` around `+Z` (`rad / s`).
pub const WGS84_OMEGA_RAD_S: f64 = 7.292_115_0e-5;

/// Physical mobility domain of a spatial entity (`DOMAIN_AND_DATA_MODEL.md §3.1`).
///
/// Non-physical entities (e.g., pure cyber/info nodes or static structures) simply omit
/// `KinematicsComponent` in the ECS rather than carrying a dummy variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MobilityDomain {
    Air,
    Ground,
    Surface,
    Subsurface,
    Space,
}

#[derive(Deserialize)]
struct RawKinematicEnvelope {
    min_speed_mps: f32,
    max_speed_mps: f32,
    max_accel_mps2: f32,
    max_decel_mps2: f32,
    max_climb_rate_mps: f32,
    max_yaw_rate_rps: f32,
    max_pitch_rate_rps: f32,
    max_ang_accel_rps2: f32,
}

/// Physical performance limits bounding second-order motion (`KinematicEnvelope`).
///
/// Validated at construction and `serde` deserialization:
/// - `max_speed_mps > 0.0` and `min_speed_mps <= max_speed_mps` (`min_speed_mps > 0` models
///   fixed-wing stall speed; `< 0` models reverse speed for ground/surface vehicles);
/// - `max_accel_mps2 > 0.0`, `max_decel_mps2 > 0.0`, `max_ang_accel_rps2 > 0.0`;
/// - `max_climb_rate_mps >= 0.0`, `max_yaw_rate_rps >= 0.0`, `max_pitch_rate_rps >= 0.0`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawKinematicEnvelope")]
pub struct KinematicEnvelope {
    min_speed_mps: f32,
    max_speed_mps: f32,
    max_accel_mps2: f32,
    max_decel_mps2: f32,
    max_climb_rate_mps: f32,
    max_yaw_rate_rps: f32,
    max_pitch_rate_rps: f32,
    max_ang_accel_rps2: f32,
}

impl TryFrom<RawKinematicEnvelope> for KinematicEnvelope {
    type Error = SpatialError;

    #[inline]
    fn try_from(raw: RawKinematicEnvelope) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.min_speed_mps,
            raw.max_speed_mps,
            raw.max_accel_mps2,
            raw.max_decel_mps2,
            raw.max_climb_rate_mps,
            raw.max_yaw_rate_rps,
            raw.max_pitch_rate_rps,
            raw.max_ang_accel_rps2,
        )
    }
}

impl KinematicEnvelope {
    #[allow(clippy::too_many_arguments)]
    pub fn try_new(
        min_speed_mps: f32,
        max_speed_mps: f32,
        max_accel_mps2: f32,
        max_decel_mps2: f32,
        max_climb_rate_mps: f32,
        max_yaw_rate_rps: f32,
        max_pitch_rate_rps: f32,
        max_ang_accel_rps2: f32,
    ) -> Result<Self, SpatialError> {
        let all_finite = min_speed_mps.is_finite()
            && max_speed_mps.is_finite()
            && max_accel_mps2.is_finite()
            && max_decel_mps2.is_finite()
            && max_climb_rate_mps.is_finite()
            && max_yaw_rate_rps.is_finite()
            && max_pitch_rate_rps.is_finite()
            && max_ang_accel_rps2.is_finite();
        if !all_finite {
            return Err(SpatialError::InvalidKinematicEnvelope {
                reason: "envelope parameter is NaN or Infinity",
            });
        }
        if max_speed_mps <= 0.0 || min_speed_mps > max_speed_mps {
            return Err(SpatialError::InvalidKinematicEnvelope {
                reason: "require max_speed_mps > 0 and min_speed_mps <= max_speed_mps",
            });
        }
        if max_accel_mps2 <= 0.0 || max_decel_mps2 <= 0.0 || max_ang_accel_rps2 <= 0.0 {
            return Err(SpatialError::InvalidKinematicEnvelope {
                reason: "linear and angular acceleration limits must be strictly positive",
            });
        }
        if max_climb_rate_mps < 0.0 || max_yaw_rate_rps < 0.0 || max_pitch_rate_rps < 0.0 {
            return Err(SpatialError::InvalidKinematicEnvelope {
                reason: "climb, yaw, and pitch rate limits must be non-negative",
            });
        }

        Ok(Self {
            min_speed_mps: canonicalize_f32(min_speed_mps),
            max_speed_mps: canonicalize_f32(max_speed_mps),
            max_accel_mps2: canonicalize_f32(max_accel_mps2),
            max_decel_mps2: canonicalize_f32(max_decel_mps2),
            max_climb_rate_mps: canonicalize_f32(max_climb_rate_mps),
            max_yaw_rate_rps: canonicalize_f32(max_yaw_rate_rps),
            max_pitch_rate_rps: canonicalize_f32(max_pitch_rate_rps),
            max_ang_accel_rps2: canonicalize_f32(max_ang_accel_rps2),
        })
    }

    #[inline]
    pub fn min_speed_mps(&self) -> f32 {
        self.min_speed_mps
    }
    #[inline]
    pub fn max_speed_mps(&self) -> f32 {
        self.max_speed_mps
    }
    #[inline]
    pub fn max_accel_mps2(&self) -> f32 {
        self.max_accel_mps2
    }
    #[inline]
    pub fn max_decel_mps2(&self) -> f32 {
        self.max_decel_mps2
    }
    #[inline]
    pub fn max_climb_rate_mps(&self) -> f32 {
        self.max_climb_rate_mps
    }
    #[inline]
    pub fn max_yaw_rate_rps(&self) -> f32 {
        self.max_yaw_rate_rps
    }
    #[inline]
    pub fn max_pitch_rate_rps(&self) -> f32 {
        self.max_pitch_rate_rps
    }
    #[inline]
    pub fn max_ang_accel_rps2(&self) -> f32 {
        self.max_ang_accel_rps2
    }
}

#[derive(Deserialize)]
struct RawKinematicsComponent {
    domain: MobilityDomain,
    vel_ecef: DVec3,
    ang_vel_body: Vec3,
    envelope: KinematicEnvelope,
}

/// Layer 0 ECS kinematics component (`DOMAIN_AND_DATA_MODEL.md §3.1`: `KinematicsComponent`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawKinematicsComponent")]
pub struct KinematicsComponent {
    domain: MobilityDomain,
    vel_ecef: DVec3,
    ang_vel_body: Vec3,
    envelope: KinematicEnvelope,
}

impl TryFrom<RawKinematicsComponent> for KinematicsComponent {
    type Error = SpatialError;

    #[inline]
    fn try_from(raw: RawKinematicsComponent) -> Result<Self, Self::Error> {
        Self::try_new(raw.domain, raw.vel_ecef, raw.ang_vel_body, raw.envelope)
    }
}

impl KinematicsComponent {
    pub fn try_new(
        domain: MobilityDomain,
        vel_ecef: DVec3,
        ang_vel_body: Vec3,
        envelope: KinematicEnvelope,
    ) -> Result<Self, SpatialError> {
        if !vel_ecef.is_finite() || !ang_vel_body.is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        Ok(Self {
            domain,
            vel_ecef: canonicalize_dvec3(vel_ecef),
            ang_vel_body: canonicalize_vec3(ang_vel_body),
            envelope,
        })
    }

    /// Construct at rest (`vel_ecef = 0`, `ang_vel_body = 0`) in `domain`.
    #[inline]
    pub fn stationary(domain: MobilityDomain, envelope: KinematicEnvelope) -> Self {
        Self {
            domain,
            vel_ecef: DVec3::ZERO,
            ang_vel_body: Vec3::ZERO,
            envelope,
        }
    }

    #[inline]
    pub fn domain(&self) -> MobilityDomain {
        self.domain
    }

    #[inline]
    pub fn vel_ecef(&self) -> DVec3 {
        self.vel_ecef
    }

    #[inline]
    pub fn speed_mps(&self) -> f64 {
        dvec3_length(self.vel_ecef)
    }

    #[inline]
    pub fn ang_vel_body(&self) -> Vec3 {
        self.ang_vel_body
    }

    #[inline]
    pub fn envelope(&self) -> &KinematicEnvelope {
        &self.envelope
    }

    #[inline]
    pub fn hash_into(&self, hasher: &mut DeterministicHasher) {
        hasher.write_u32(self.domain as u32);
        hasher.write_f64(self.vel_ecef.x);
        hasher.write_f64(self.vel_ecef.y);
        hasher.write_f64(self.vel_ecef.z);
        hasher.write_f32(self.ang_vel_body.x);
        hasher.write_f32(self.ang_vel_body.y);
        hasher.write_f32(self.ang_vel_body.z);
    }
}

#[derive(Deserialize)]
struct RawMotionIntent {
    throttle: f32,
    yaw_rate_rps: f32,
    pitch_or_climb: f32,
}

/// Domain-neutral control intent driving `step_kinematics` (maps `proto::ControlInput` or AI output).
///
/// Fields are private to enforce finite values and `[-1.0, +1.0]` clamping across both construction
/// and `serde` deserialization.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(try_from = "RawMotionIntent")]
pub struct MotionIntent {
    throttle: f32,
    yaw_rate_rps: f32,
    pitch_or_climb: f32,
}

impl TryFrom<RawMotionIntent> for MotionIntent {
    type Error = SpatialError;

    #[inline]
    fn try_from(raw: RawMotionIntent) -> Result<Self, Self::Error> {
        Self::try_new(raw.throttle, raw.yaw_rate_rps, raw.pitch_or_climb)
    }
}

impl MotionIntent {
    /// Zero throttle, zero turn rate, zero climb intent.
    pub const HOLD_ZERO: Self = Self {
        throttle: 0.0,
        yaw_rate_rps: 0.0,
        pitch_or_climb: 0.0,
    };

    /// Construct a validated `MotionIntent`:
    /// - `throttle`: clamped to `[-1.0, +1.0]`;
    /// - `yaw_rate_rps`: finite desired body yaw rate around `+Z Up` (`rad/s`);
    /// - `pitch_or_climb`: clamped to `[-1.0, +1.0]`.
    pub fn try_new(
        throttle: f32,
        yaw_rate_rps: f32,
        pitch_or_climb: f32,
    ) -> Result<Self, SpatialError> {
        if !throttle.is_finite() || !yaw_rate_rps.is_finite() || !pitch_or_climb.is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        Ok(Self {
            throttle: canonicalize_f32(throttle.clamp(-1.0, 1.0)),
            yaw_rate_rps: canonicalize_f32(yaw_rate_rps),
            pitch_or_climb: canonicalize_f32(pitch_or_climb.clamp(-1.0, 1.0)),
        })
    }

    #[inline]
    pub fn throttle(self) -> f32 {
        self.throttle
    }

    #[inline]
    pub fn yaw_rate_rps(self) -> f32 {
        self.yaw_rate_rps
    }

    #[inline]
    pub fn pitch_or_climb(self) -> f32 {
        self.pitch_or_climb
    }
}

/// Build an ECEF body orientation `Quat` from local ENU compass heading (`0 = North`, `+pi/2 = East`
/// clockwise) and pitch (`+ = nose up`) with zero roll, matching the FLU `(+X Forward, +Y Left, +Z Up)` convention.
pub fn orientation_from_enu_heading_pitch(
    enu: &LocalEnuFrame,
    heading_cw_from_north_rad: f64,
    pitch_up_rad: f64,
) -> Result<Quat, SpatialError> {
    if !heading_cw_from_north_rad.is_finite() || !pitch_up_rad.is_finite() {
        return Err(SpatialError::NonFiniteCoordinate);
    }
    let sh = libm::sin(heading_cw_from_north_rad);
    let ch = libm::cos(heading_cw_from_north_rad);
    let sp = libm::sin(pitch_up_rad);
    let cp = libm::cos(pitch_up_rad);

    // Horizontal forward & left in tangent plane:
    let horiz_fwd = enu.east_axis() * sh + enu.north_axis() * ch;
    let body_left = -enu.east_axis() * ch + enu.north_axis() * sh;
    let body_fwd = horiz_fwd * cp + enu.up_axis() * sp;
    let body_up = -horiz_fwd * sp + enu.up_axis() * cp;

    let rot_f64 = DMat3::from_cols(body_fwd, body_left, body_up);
    let rot_f32 = Mat3::from_cols(
        rot_f64.x_axis.as_vec3(),
        rot_f64.y_axis.as_vec3(),
        rot_f64.z_axis.as_vec3(),
    );
    canonicalize_unit_quat(Quat::from_mat3(&rot_f32))
}

/// Compute the exact outward WGS84 ellipsoid unit normal `up_ecef` at `pos`, smooth everywhere
/// including the exact North and South Poles (`(0, 0, ±1)`).
///
/// Purely algebraic (2-pass Bowring `hypot` ratios without `atan2`/`sin`/`cos` round-tripping).
pub fn ellipsoid_normal_ecef(pos: EcefPos) -> Result<DVec3, SpatialError> {
    let x = pos.x();
    let y = pos.y();
    let z = pos.z();
    let p = libm::hypot(x, y);

    if p == 0.0 {
        let alt_m = libm::fabs(z) - WGS84_SEMI_MINOR_M;
        if alt_m < MIN_VALID_ALT_M {
            return Err(SpatialError::BelowMinimumAltitude { alt_m });
        }
        return Ok(DVec3::new(0.0, 0.0, libm::copysign(1.0, z)));
    }

    let r = libm::hypot(p, z);
    if r < WGS84_SEMI_MINOR_M + MIN_VALID_ALT_M - 50_000.0 {
        return Err(SpatialError::BelowMinimumAltitude {
            alt_m: r - WGS84_SEMI_MINOR_M,
        });
    }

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

    let alt_m = p * cos_lat + z * sin_lat
        - WGS84_SEMI_MAJOR_M * libm::sqrt(1.0 - WGS84_ECC_SQ * sin_lat * sin_lat);
    if alt_m < MIN_VALID_ALT_M {
        return Err(SpatialError::BelowMinimumAltitude { alt_m });
    }

    // Exact cos(lon) = x / p, sin(lon) = y / p (with canonical exactness on the -X antimeridian):
    let (sin_lon, cos_lon) = if y == 0.0 && x < 0.0 {
        (0.0, -1.0)
    } else {
        (y / p, x / p)
    };

    Ok(canonicalize_dvec3(DVec3::new(
        cos_lat * cos_lon,
        cos_lat * sin_lon,
        sin_lat,
    )))
}

#[inline]
fn canonicalize_dvec3(v: DVec3) -> DVec3 {
    DVec3::new(
        canonicalize_f64(v.x),
        canonicalize_f64(v.y),
        canonicalize_f64(v.z),
    )
}

#[inline]
fn canonicalize_vec3(v: Vec3) -> Vec3 {
    Vec3::new(
        canonicalize_f32(v.x),
        canonicalize_f32(v.y),
        canonicalize_f32(v.z),
    )
}

#[inline]
fn dvec3_length(v: DVec3) -> f64 {
    libm::sqrt((v.x * v.x) + (v.y * v.y) + (v.z * v.z))
}

#[inline]
fn vec3_length(v: Vec3) -> f32 {
    libm::sqrtf((v.x * v.x) + (v.y * v.y) + (v.z * v.z))
}

/// Deterministic exponential map on `so(3)`: converts body angular displacement `omega * dt` (`rad`)
/// into an exact unit quaternion via software `libm::sinf / cosf`.
fn quat_from_scaled_axis_deterministic(axis_angle: Vec3) -> Quat {
    let theta = vec3_length(axis_angle);
    if theta < 1e-7 {
        let half = 0.5_f32;
        return Quat::from_xyzw(
            axis_angle.x * half,
            axis_angle.y * half,
            axis_angle.z * half,
            1.0,
        );
    }
    let half_theta = 0.5 * theta;
    let k = libm::sinf(half_theta) / theta;
    let w = libm::cosf(half_theta);
    Quat::from_xyzw(axis_angle.x * k, axis_angle.y * k, axis_angle.z * k, w)
}

/// Minimal-arc unit quaternion rotating unit vector `from` onto `to` (`f64` dot/cross -> `Quat`),
/// used for smooth horizon parallel transport across tiny per-tick curvature angles.
fn minimal_arc_quat(from: DVec3, to: DVec3) -> Result<Quat, SpatialError> {
    let dot = from.dot(to).clamp(-1.0, 1.0);
    if dot > 0.999_999_999_999 {
        return Ok(Quat::IDENTITY);
    }
    if dot < -0.999_999 {
        // 180-degree antipodal fallback (never hit in normal sub-second ticks).
        let ortho = if libm::fabs(from.x) < 0.9 {
            DVec3::X.cross(from)
        } else {
            DVec3::Y.cross(from)
        };
        let len = dvec3_length(ortho);
        let axis = ortho / len;
        return canonicalize_unit_quat(Quat::from_xyzw(
            axis.x as f32,
            axis.y as f32,
            axis.z as f32,
            0.0,
        ));
    }
    let cross = from.cross(to);
    let s = libm::sqrt((1.0 + dot) * 2.0);
    let inv_s = 1.0 / s;
    canonicalize_unit_quat(Quat::from_xyzw(
        (cross.x * inv_s) as f32,
        (cross.y * inv_s) as f32,
        (cross.z * inv_s) as f32,
        (s * 0.5) as f32,
    ))
}

/// Pick a deterministic unit tangent vector orthogonal to `up` when `fwd` is nearly vertical.
fn fallback_tangent_dir(rotated_quat: Quat, up: DVec3) -> DVec3 {
    // If body `+X` is parallel to `±up`, body `+Z` (or `+Y`) MUST lie in the horizontal plane!
    let z3 = rotated_quat * Vec3::Z;
    let cand = DVec3::new(z3.x as f64, z3.y as f64, z3.z as f64);
    let proj = cand - up * cand.dot(up);
    let len = dvec3_length(proj);
    if len > 1e-9 {
        return proj / len;
    }
    let ortho = if libm::fabs(up.x) < 0.9 {
        DVec3::X.cross(up)
    } else {
        DVec3::Y.cross(up)
    };
    ortho / dvec3_length(ortho)
}

/// Enforce vertical climb ceiling AND total `[min_speed, max_speed]` simultaneously via orthogonal
/// decomposition `v = v_horiz + v_vert * up` so clamping `||v|| >= min_speed` never violates `max_climb_rate`!
fn clamp_velocity_to_envelope(
    v: DVec3,
    up: DVec3,
    rotated_quat: Quat,
    fwd_ecef: DVec3,
    domain: MobilityDomain,
    env: &KinematicEnvelope,
) -> DVec3 {
    let max_spd = env.max_speed_mps as f64;
    let min_spd = env.min_speed_mps as f64;

    let v_vert = match domain {
        MobilityDomain::Ground | MobilityDomain::Surface => 0.0,
        MobilityDomain::Air | MobilityDomain::Subsurface => {
            let lim = (env.max_climb_rate_mps as f64).min(max_spd);
            v.dot(up).clamp(-lim, lim)
        }
        MobilityDomain::Space => return v,
    };

    let mut v_horiz = v - up * v.dot(up);
    let horiz_spd = dvec3_length(v_horiz);

    let max_horiz_sq = (max_spd * max_spd - v_vert * v_vert).max(0.0);
    let max_horiz = libm::sqrt(max_horiz_sq);

    if horiz_spd > max_horiz && horiz_spd > 0.0 {
        v_horiz *= max_horiz / horiz_spd;
    } else if min_spd > 0.0 {
        let min_horiz_sq = (min_spd * min_spd - v_vert * v_vert).max(0.0);
        let min_horiz = libm::sqrt(min_horiz_sq);
        if horiz_spd < min_horiz {
            let dir = if horiz_spd > 1e-12 {
                v_horiz / horiz_spd
            } else {
                let fwd_h = fwd_ecef - up * fwd_ecef.dot(up);
                let fh_len = dvec3_length(fwd_h);
                if fh_len > 1e-12 {
                    fwd_h / fh_len
                } else {
                    fallback_tangent_dir(rotated_quat, up)
                }
            };
            v_horiz = dir * min_horiz;
        }
    }

    let mut combined = v_horiz + up * v_vert;
    // Guard against 1-ULP floating-point rounding above `max_spd`:
    let total_spd = dvec3_length(combined);
    if total_spd > max_spd && total_spd > 0.0 {
        combined *= max_spd / total_spd;
    }
    combined
}

/// Deterministically advance `(TransformEcef, KinematicsComponent)` by one fixed tick `dt_sec`.
///
/// Guarantees:
/// 1. Fails fast if `dt_sec <= 0` or any `MotionIntent` component is non-finite.
/// 2. Enforces second-order angular & linear acceleration limits AND hard envelope speed/climb ceilings.
/// 3. Zero polar (`±90°`) or antimeridian (`±180°`) singularities; non-orbital craft parallel-transport
///    their attitude along the WGS84 ellipsoid normal across every tick.
pub fn step_kinematics(
    transform: &mut TransformEcef,
    kin: &mut KinematicsComponent,
    intent: MotionIntent,
    dt_sec: f64,
) -> Result<(), SpatialError> {
    if !dt_sec.is_finite() || dt_sec <= 0.0 {
        return Err(SpatialError::InvalidDeltaTime { dt_sec });
    }

    let dt_f32 = dt_sec as f32;
    let env = kin.envelope;
    let domain = kin.domain;

    let pos_old = transform.pos_ecef();
    let up_old = ellipsoid_normal_ecef(pos_old)?;

    // --- 1. Second-order angular velocity & attitude integration (kept in local vars until commit!) ---
    let target_yaw_rate = intent
        .yaw_rate_rps
        .clamp(-env.max_yaw_rate_rps, env.max_yaw_rate_rps);
    let target_pitch_rate = match domain {
        MobilityDomain::Ground | MobilityDomain::Surface => 0.0,
        // Nose-up climb corresponds to negative rotation around `+Y Left` in right-handed FLU!
        MobilityDomain::Air | MobilityDomain::Subsurface | MobilityDomain::Space => {
            -intent.pitch_or_climb * env.max_pitch_rate_rps
        }
    };
    let target_ang_vel = Vec3::new(0.0, target_pitch_rate, target_yaw_rate);
    let delta_w = target_ang_vel - kin.ang_vel_body;
    let max_dw = env.max_ang_accel_rps2 * dt_f32;
    let dw_len = vec3_length(delta_w);
    let final_ang_vel = canonicalize_vec3(if dw_len > max_dw && dw_len > 0.0 {
        kin.ang_vel_body + delta_w * (max_dw / dw_len)
    } else {
        target_ang_vel
    });

    let dq = quat_from_scaled_axis_deterministic(final_ang_vel * dt_f32);
    let rotated_quat = canonicalize_unit_quat(transform.ori_quat() * dq)?;

    // Extract unit body Forward (`+X`) in `f64` ECEF.
    let fwd_f32 = rotated_quat * Vec3::X;
    let mut fwd_ecef = DVec3::new(fwd_f32.x as f64, fwd_f32.y as f64, fwd_f32.z as f64);
    let fwd_len = dvec3_length(fwd_ecef);
    if fwd_len > 1e-12 {
        fwd_ecef /= fwd_len;
    }

    // --- 2. Second-order linear velocity & envelope clamping ---
    let vel_old = kin.vel_ecef;
    let vel_new = match domain {
        MobilityDomain::Space => {
            // Rotating ECEF two-body central gravity + centrifugal + Coriolis + body thrust:
            let r_vec = pos_old.as_dvec3();
            let r_len = dvec3_length(r_vec);
            let inv_r3 = 1.0 / (r_len * r_len * r_len);
            let grav = -WGS84_GM_M3_S2 * inv_r3 * r_vec;

            let omega = DVec3::new(0.0, 0.0, WGS84_OMEGA_RAD_S);
            let centrifugal = -omega.cross(omega.cross(r_vec));
            let coriolis = -2.0 * omega.cross(vel_old);
            let thrust = fwd_ecef * ((intent.throttle * env.max_accel_mps2) as f64);

            let mut candidate = vel_old + (grav + centrifugal + coriolis + thrust) * dt_sec;
            let spd = dvec3_length(candidate);
            let max_spd = env.max_speed_mps as f64;
            if spd > max_spd && spd > 0.0 {
                candidate *= max_spd / spd;
            }
            candidate
        }
        MobilityDomain::Air
        | MobilityDomain::Ground
        | MobilityDomain::Surface
        | MobilityDomain::Subsurface => {
            let min_spd = env.min_speed_mps as f64;
            let max_spd = env.max_speed_mps as f64;
            let min_fwd_spd = if min_spd > 0.0 { min_spd } else { 0.0 };

            let target_signed_spd = if intent.throttle >= 0.0 {
                min_fwd_spd + (intent.throttle as f64) * (max_spd - min_fwd_spd)
            } else if min_spd < 0.0 {
                // Reverse capable (e.g. UGV / USV): `throttle = -1` -> `min_spd < 0`.
                (-intent.throttle as f64) * min_spd
            } else {
                min_fwd_spd
            };

            let v_des_raw = match domain {
                MobilityDomain::Ground | MobilityDomain::Surface => {
                    let tangent = fwd_ecef - up_old * fwd_ecef.dot(up_old);
                    let t_len = dvec3_length(tangent);
                    let horiz_dir = if t_len > 1e-12 {
                        tangent / t_len
                    } else {
                        fallback_tangent_dir(rotated_quat, up_old)
                    };
                    horiz_dir * target_signed_spd
                }
                MobilityDomain::Air | MobilityDomain::Subsurface => fwd_ecef * target_signed_spd,
                MobilityDomain::Space => unreachable!(),
            };

            let v_des = clamp_velocity_to_envelope(
                v_des_raw,
                up_old,
                rotated_quat,
                fwd_ecef,
                domain,
                &env,
            );
            let des_spd = dvec3_length(v_des);

            let dv = v_des - vel_old;
            let dv_len = dvec3_length(dv);
            let old_spd = dvec3_length(vel_old);
            let rate_limit = if des_spd + 1e-9 < old_spd {
                env.max_decel_mps2 as f64
            } else {
                env.max_accel_mps2 as f64
            };
            let max_dv = rate_limit * dt_sec;

            let v_next = if dv_len > max_dv && dv_len > 0.0 {
                vel_old + dv * (max_dv / dv_len)
            } else {
                v_des
            };

            clamp_velocity_to_envelope(v_next, up_old, rotated_quat, fwd_ecef, domain, &env)
        }
    };

    // --- 3. Second-order trapezoidal ECEF position integration ---
    let displacement = (vel_old + vel_new) * (0.5 * dt_sec);
    let pos_new = EcefPos::from_dvec3(pos_old.as_dvec3() + displacement)?;

    // --- 4. Ellipsoid curvature parallel transport for non-orbital craft (single `up_new` evaluation) ---
    let (final_quat, final_vel) = if domain != MobilityDomain::Space {
        let up_new = ellipsoid_normal_ecef(pos_new)?;
        let transport = minimal_arc_quat(up_old, up_new)?;
        let q_out = canonicalize_unit_quat(transport * rotated_quat)?;

        let cos_arc = up_old.dot(up_new).clamp(-1.0, 1.0);
        let rotated_v = if cos_arc > -0.999_999 {
            let cross = up_old.cross(up_new);
            let k_dot_v = cross.dot(vel_new);
            vel_new * cos_arc + cross.cross(vel_new) + cross * (k_dot_v / (1.0 + cos_arc))
        } else {
            vel_new
        };

        let fwd_new_f32 = q_out * Vec3::X;
        let mut fwd_new = DVec3::new(
            fwd_new_f32.x as f64,
            fwd_new_f32.y as f64,
            fwd_new_f32.z as f64,
        );
        let fn_len = dvec3_length(fwd_new);
        if fn_len > 1e-12 {
            fwd_new /= fn_len;
        }
        let v_out = clamp_velocity_to_envelope(rotated_v, up_new, q_out, fwd_new, domain, &env);
        (q_out, v_out)
    } else {
        (rotated_quat, vel_new)
    };

    // Atomic state commit: build validated `next_transform` first so on any `Err`, neither
    // `transform` nor `kin` is partially mutated!
    let next_transform = TransformEcef::try_new(transform.space_zone(), pos_new, final_quat)?;
    *transform = next_transform;
    kin.ang_vel_body = final_ang_vel;
    kin.vel_ecef = canonicalize_dvec3(final_vel);

    Ok(())
}

/// Stage-4 canonical integration primitive (`DYNAMIC_ARCHITECTURE.md §2` & `ROADMAP.md §1.1c`):
/// advances `(transform, kin)` by `dt_sec`, samples `env_provider.query_env`, and clamps global
/// physical surface/seabed altitude constraints atomically, returning the `EnvSample` (including
/// any `FallbackContour { missing_tile }` warning and `surface_slope_rad`).
///
/// Entities in isolated non-global zones (`SpaceZoneId != GLOBAL`, e.g. underground sub-scenes)
/// are NOT clamped to global surface DEM (`ROADMAP.md §3.2`).
pub fn step_kinematics_with_env<P: EnvProvider + ?Sized>(
    transform: &mut TransformEcef,
    kin: &mut KinematicsComponent,
    intent: MotionIntent,
    env_provider: &P,
    sim_time_sec: f64,
    dt_sec: f64,
) -> Result<EnvSample, SpatialError> {
    let mut cand_tf = *transform;
    let mut cand_kin = *kin;

    step_kinematics(&mut cand_tf, &mut cand_kin, intent, dt_sec)?;
    let sample = env_provider.query_env(cand_tf.space_zone(), cand_tf.pos_ecef(), sim_time_sec)?;

    if cand_tf.space_zone() == SpaceZoneId::GLOBAL {
        let lla = ecef_to_lla(cand_tf.pos_ecef())?;
        let raw_alt = lla.alt_m();
        let clamped_alt = sample.clamp_altitude_for_domain(cand_kin.domain(), raw_alt);

        if libm::fabs(clamped_alt - raw_alt) > 1e-6 {
            let clamped_lla = LlaCoord::from_radians(lla.lat_rad(), lla.lon_rad(), clamped_alt)?;
            let clamped_pos = lla_to_ecef(clamped_lla);
            cand_tf.set_pos_ecef(clamped_pos);

            // Prevent downward velocity accumulation into solid terrain/seabed or upward breach out of water:
            let up = ellipsoid_normal_ecef(clamped_pos)?;
            let v_vert = cand_kin.vel_ecef.dot(up);
            let cancel_normal_vel = match cand_kin.domain() {
                MobilityDomain::Ground | MobilityDomain::Surface => true,
                MobilityDomain::Air | MobilityDomain::Space => clamped_alt > raw_alt && v_vert < 0.0,
                MobilityDomain::Subsurface => {
                    (clamped_alt > raw_alt && v_vert < 0.0)
                        || (clamped_alt < raw_alt && v_vert > 0.0)
                }
            };
            if cancel_normal_vel {
                let mut v = cand_kin.vel_ecef - up * v_vert;
                // Re-enforce fixed-wing horizontal stall floor along projected nose heading:
                let min_spd = cand_kin.envelope().min_speed_mps() as f64;
                let spd = dvec3_length(v);
                if min_spd > 0.0 && spd < min_spd {
                    let dir = if spd > 1e-12 {
                        v / spd
                    } else {
                        let fwd3 = cand_tf.ori_quat() * Vec3::X;
                        let fwd = DVec3::new(fwd3.x as f64, fwd3.y as f64, fwd3.z as f64);
                        let fwd_h = fwd - up * fwd.dot(up);
                        let fh_len = dvec3_length(fwd_h);
                        if fh_len > 1e-12 {
                            fwd_h / fh_len
                        } else {
                            fallback_tangent_dir(cand_tf.ori_quat(), up)
                        }
                    };
                    v = dir * min_spd;
                }
                cand_kin.vel_ecef = canonicalize_dvec3(v);
            }
        }
    }

    *transform = cand_tf;
    *kin = cand_kin;
    Ok(sample)
}
