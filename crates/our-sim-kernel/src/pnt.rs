//! PNT / GNSS denial lock evaluation, strapdown INS drift accumulation, and visual/TERCOM
//! terrain-matching arrest (`INFO_WAR_AND_COMMS.md §2.3, §3, §4.4`, `ROADMAP.md §1.2c`, Step `1.2c.3`).
//!
//! Physical model:
//! - `gnss_locked` requires intact `POWER`, `jamming_ratio < DEGRADED_JAMMING_RATIO (0.40)`,
//!   environmental satellite visibility (`EnvSample::gnss_available`, blocked underwater or in
//!   isolated underground `SpaceZoneId != GLOBAL`), and exclusion from active `gnss_denial_zones`.
//! - When `gnss_locked == true`, onboard GPS/INS fusion trims `gnss_drift_offset_ecef` back to
//!   `[0.0, 0.0, 0.0]` at [`GNSS_RELOCK_CORRECTION_MPS`] without teleporting physical `pos_ecef`.
//! - When `gnss_locked == false` and `visual_matching_active == true` under sufficient visibility
//!   (`visibility_factor >= MIN_VISUAL_MATCH_VISIBILITY`), optical/terrain matching arrests new
//!   drift and trims residual INS error at [`VISUAL_MATCH_TRIM_MPS`].
//! - Otherwise, uncompensated IMU bias (`gnss_drift_rate_mps`) accumulates `gnss_drift_offset_ecef`
//!   and perturbs moving vehicles laterally off their intended course while respecting domain
//!   terrain/water altitude boundaries.

use glam::{DVec3, Quat, Vec3};

use our_spatial::{
    canonicalize_f64, ecef_to_lla, ellipsoid_normal_ecef, lla_to_ecef, EcefPos, EntityId,
    EnvSample, KinematicsComponent, SpaceZoneId, TransformEcef,
};

use crate::components::CommsRuntimeComponent;
use crate::KernelError;

/// Rate (`m/s`) at which GPS/GNSS re-acquisition converges `gnss_drift_offset_ecef` to zero.
pub const GNSS_RELOCK_CORRECTION_MPS: f64 = 50.0;

/// Rate (`m/s`) at which active visual/terrain matching trims residual INS position offset.
pub const VISUAL_MATCH_TRIM_MPS: f64 = 5.0;

/// Minimum `EnvSample::visibility_factor` required for optical/visual terrain matching to function.
pub const MIN_VISUAL_MATCH_VISIBILITY: f32 = 0.25;

#[inline]
fn canonicalize_offset(v: DVec3) -> [f64; 3] {
    [
        canonicalize_f64(v.x),
        canonicalize_f64(v.y),
        canonicalize_f64(v.z),
    ]
}

#[inline]
fn trim_offset_towards_zero(offset: [f64; 3], max_trim_m: f64) -> [f64; 3] {
    let cur = DVec3::from_array(offset);
    let len_sq = cur.length_squared();
    if len_sq == 0.0 {
        return [0.0, 0.0, 0.0];
    }
    let len = len_sq.sqrt();
    if len <= max_trim_m {
        [0.0, 0.0, 0.0]
    } else {
        canonicalize_offset(cur * ((len - max_trim_m) / len))
    }
}

/// Compute a deterministic, `sin/cos`-free unit horizontal IMU bias vector in ECEF tangent space
/// seeded purely from `entity_id` (IEEE-754 `.sqrt()` exact across `arm64` and `x86_64`).
fn imu_bias_tangent_dir(
    entity_id: EntityId,
    pos_ecef: EcefPos,
    ori_quat: Quat,
) -> Result<DVec3, KernelError> {
    let up = ellipsoid_normal_ecef(pos_ecef)?;
    let fwd3 = ori_quat * Vec3::X;
    let fwd = DVec3::new(fwd3.x as f64, fwd3.y as f64, fwd3.z as f64);
    let proj = fwd - up * fwd.dot(up);
    let proj_len = proj.length_squared().sqrt();
    let fwd_h = if proj_len > 1e-9 {
        proj / proj_len
    } else {
        let fallback = if up.x.abs() < 0.9 {
            DVec3::X.cross(up)
        } else {
            DVec3::Y.cross(up)
        };
        fallback / fallback.length_squared().sqrt()
    };
    let left_h = up.cross(fwd_h);

    // SplitMix64 deterministic airframe IMU calibration signature:
    let mut z = entity_id.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;

    let u_unit = ((z & 0xFFFF) as f64) / 65_535.0; // [0.0, 1.0]
    let v_unit = (((z >> 16) & 0xFFFF) as f64) / 65_535.0; // [0.0, 1.0]
    let cross_sign = if (z >> 32) & 1 == 0 { 1.0 } else { -1.0 };

    let along_bias = (u_unit - 0.5) * 0.70; // [-0.35, +0.35]
    let cross_bias = cross_sign * (0.65 + 0.35 * v_unit); // ±[0.65, 1.00]

    let raw = fwd_h * along_bias + left_h * cross_bias;
    let norm = raw.length_squared().sqrt();
    Ok(raw / norm)
}

/// Advance Stage 4 PNT / INS drift or GNSS/visual convergence for one mobile entity.
pub(crate) fn step_mobile_pnt_drift(
    entity_id: EntityId,
    transform: &mut TransformEcef,
    kin: &KinematicsComponent,
    comms: &mut CommsRuntimeComponent,
    env_sample: &EnvSample,
    visual_matching_intact: bool,
    dt_sec: f64,
) -> Result<(), KernelError> {
    if comms.gnss_locked {
        comms.gnss_drift_offset_ecef =
            trim_offset_towards_zero(comms.gnss_drift_offset_ecef, GNSS_RELOCK_CORRECTION_MPS * dt_sec);
        return Ok(());
    }

    // Visual/TERCOM matching requires active toggle, intact POWER & SENSOR subsystems,
    // and sufficient optical/environmental visibility (`DOMAIN_AND_DATA_MODEL.md §3.1`).
    if visual_matching_intact
        && comms.visual_matching_active
        && env_sample.visibility_factor >= MIN_VISUAL_MATCH_VISIBILITY
    {
        comms.gnss_drift_offset_ecef =
            trim_offset_towards_zero(comms.gnss_drift_offset_ecef, VISUAL_MATCH_TRIM_MPS * dt_sec);
        return Ok(());
    }

    let drift_rate = comms.spec.gnss_drift_rate_mps() as f64;
    if drift_rate <= 0.0 {
        return Ok(());
    }

    let step_m = drift_rate * dt_sec;
    let bias_dir = imu_bias_tangent_dir(entity_id, transform.pos_ecef(), transform.ori_quat())?;
    let delta_ecef = bias_dir * step_m;

    // Onboard INS fails to sense `+delta_ecef`, so `perceived - actual` shifts by `-delta_ecef`.
    let next_offset = DVec3::from_array(comms.gnss_drift_offset_ecef) - delta_ecef;
    comms.gnss_drift_offset_ecef = canonicalize_offset(next_offset);

    // Moving vehicles physically drift off their dead-reckoned course while respecting surface clamping.
    if kin.speed_mps() > 1e-3 {
        let raw_pos = EcefPos::from_dvec3(transform.pos_ecef().as_dvec3() + delta_ecef)?;
        let final_pos = if transform.space_zone() == SpaceZoneId::GLOBAL {
            let lla = ecef_to_lla(raw_pos)?;
            let clamped_alt = env_sample.clamp_altitude_for_domain(kin.domain(), lla.alt_m());
            if (clamped_alt - lla.alt_m()).abs() > 1e-6 {
                lla_to_ecef(our_spatial::LlaCoord::from_radians(
                    lla.lat_rad(),
                    lla.lon_rad(),
                    clamped_alt,
                )?)
            } else {
                raw_pos
            }
        } else {
            raw_pos
        };
        transform.set_pos_ecef(final_pos);
    }

    Ok(())
}
