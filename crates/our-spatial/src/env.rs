//! Authoritative Environment Query Abstraction (`EnvProvider` / `query_env`) and Deterministic
//! Analytical Terrain Backend (`ARCHITECTURE.md §1.5`, `ROADMAP.md §1.1c`, Step `1.1c.1`).
//!
//! Architectural rules:
//! 1. **Single Canonical Environment Interface**: Both Stage 4 (terrain/seabed clamping), Stage 5
//!    (geometric LOS occlusion & visibility attenuation), and Phase 3.2 (4D weather / oceanography /
//!    underground sub-zones) consume the world exclusively through `EnvProvider::query_env` and
//!    `EnvProvider::query_los`.
//! 2. **Non-Blocking Deterministic Hot Path**: `query_env` is called on the single-writer `S_SIM`
//!    tick thread and MUST NEVER perform blocking disk or network I/O.
//! 3. **Explicit Missing-Tile Alerting (`AC-030`, zero silent failure)**: When high-resolution DEM
//!    coverage is not mounted for a queried `DemTileKey`, the provider deterministically returns a
//!    base contour sample tagged with `ElevationSource::FallbackContour { missing_tile }`, enabling
//!    the kernel to emit an explicit `FactEvent` / telemetry alert and schedule async tile loading
//!    at tick boundaries without corrupting `state_hash`.

use core::f64::consts::PI;
use serde::{Deserialize, Serialize};

use crate::coords::{ecef_to_lla, lla_to_ecef, EcefPos, LlaCoord};
use crate::hash::canonicalize_f64;
use crate::kinematics::MobilityDomain;
use crate::{SpaceZoneId, SpatialError};

#[derive(Deserialize)]
struct RawDemTileKey {
    level: u8,
    lat_deg_floor: i16,
    lon_deg_floor: i16,
}

/// Canonical geocell / quadtree tile key identifying an authoritative DEM chunk.
///
/// At `level == 0` (`1° × 1°` standard geocell, e.g. `30 m` SRTM1 / GLO-30 `3601 × 3601` tile):
/// - `lat_deg_floor` is guaranteed in `[-90, 89]` (exact `+90°` North Pole maps to `89`);
/// - `lon_deg_floor` is guaranteed in `[-180, 179]` (exact `+180°` maps to `-180` / `179`).
///
/// At `level > 0` (`<= 8`), grid span is `1° / 2^level` and indices scale by `2^level`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(try_from = "RawDemTileKey")]
pub struct DemTileKey {
    level: u8,
    lat_deg_floor: i16,
    lon_deg_floor: i16,
}

impl TryFrom<RawDemTileKey> for DemTileKey {
    type Error = SpatialError;

    #[inline]
    fn try_from(raw: RawDemTileKey) -> Result<Self, Self::Error> {
        Self::try_new(raw.level, raw.lat_deg_floor, raw.lon_deg_floor)
    }
}

impl DemTileKey {
    pub const MAX_LEVEL: u8 = 8;

    /// Construct a validated `DemTileKey`.
    pub fn try_new(level: u8, lat_deg_floor: i16, lon_deg_floor: i16) -> Result<Self, SpatialError> {
        if level > Self::MAX_LEVEL {
            return Err(SpatialError::InvalidDemTile {
                reason: "DemTileKey level exceeds MAX_LEVEL (8)",
            });
        }
        let scale = 1i32 << level;
        let lat = lat_deg_floor as i32;
        let lon = lon_deg_floor as i32;
        if lat < -90 * scale || lat >= 90 * scale || lon < -180 * scale || lon >= 180 * scale {
            return Err(SpatialError::InvalidDemTile {
                reason: "DemTileKey lat/lon index out of valid global bounds",
            });
        }
        Ok(Self {
            level,
            lat_deg_floor,
            lon_deg_floor,
        })
    }

    /// Map any valid `LlaCoord` to its canonical `level` (`1° / 2^level`) geocell key.
    #[inline]
    pub fn from_lla(lla: LlaCoord, level: u8) -> Result<Self, SpatialError> {
        if level > Self::MAX_LEVEL {
            return Err(SpatialError::InvalidDemTile {
                reason: "DemTileKey level exceeds MAX_LEVEL (8)",
            });
        }
        let scale = (1u32 << level) as f64;
        let max_lat_idx = (90 * (1i32 << level) - 1) as i16;
        let min_lat_idx = (-90 * (1i32 << level)) as i16;
        let max_lon_idx = (180 * (1i32 << level) - 1) as i16;
        let min_lon_idx = (-180 * (1i32 << level)) as i16;

        let lat_floor = (libm::floor(lla.lat_deg() * scale) as i16).clamp(min_lat_idx, max_lat_idx);
        let lon_deg = lla.lon_deg();
        let lon_wrapped = if lon_deg >= 180.0 { -180.0 } else { lon_deg };
        let lon_floor = (libm::floor(lon_wrapped * scale) as i16).clamp(min_lon_idx, max_lon_idx);
        Ok(Self {
            level,
            lat_deg_floor: lat_floor,
            lon_deg_floor: lon_floor,
        })
    }

    /// Map any valid `LlaCoord` to its canonical `1° × 1°` (`level = 0`) geocell key.
    #[inline]
    pub fn from_lla_1deg(lla: LlaCoord) -> Self {
        Self::from_lla(lla, 0).expect("level 0 is always valid")
    }

    #[inline]
    pub fn level(self) -> u8 {
        self.level
    }

    #[inline]
    pub fn lat_deg_floor(self) -> i16 {
        self.lat_deg_floor
    }

    #[inline]
    pub fn lon_deg_floor(self) -> i16 {
        self.lon_deg_floor
    }

    /// Geodetic bounding box `(min_lat_deg, max_lat_deg, min_lon_deg, max_lon_deg)` of this tile.
    #[inline]
    pub fn bounds_deg(self) -> (f64, f64, f64, f64) {
        let span = 1.0 / ((1u32 << self.level) as f64);
        let min_lat = (self.lat_deg_floor as f64) * span;
        let min_lon = (self.lon_deg_floor as f64) * span;
        (min_lat, min_lat + span, min_lon, min_lon + span)
    }

    /// Canonical deterministic cache filename, e.g. `L0_N24_E121.ourdem` or `L0_S011_E045.ourdem`.
    pub fn canonical_filename(self) -> String {
        let ns = if self.lat_deg_floor >= 0 { 'N' } else { 'S' };
        let ew = if self.lon_deg_floor >= 0 { 'E' } else { 'W' };
        let lat_abs = self.lat_deg_floor.unsigned_abs();
        let lon_abs = self.lon_deg_floor.unsigned_abs();
        format!("L{}_{}{:03}_{}{:04}.ourdem", self.level, ns, lat_abs, ew, lon_abs)
    }
}

/// Provenance of an authoritative terrain/bathymetry sample (`ROADMAP.md §1.1c` & `AC-030`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ElevationSource {
    /// Sampled from a loaded, verified authoritative DEM/bathymetry chunk or analytical scenario model.
    AuthoritativeDem,
    /// High-resolution DEM tile was absent; a deterministic base contour was used and MUST be
    /// surfaced as an explicit warning/telemetry event by the caller.
    FallbackContour { missing_tile: DemTileKey },
}

/// Authoritative environmental sample returned by `EnvProvider::query_env`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EnvSample {
    /// Solid ground or ocean-floor ellipsoidal elevation in meters (`< 0` in ocean basins / deep valleys).
    pub terrain_alt_m: f64,
    /// Water surface ellipsoidal elevation (`Some(0.0)` over seas, `Some(lake_alt)` on inland lakes,
    /// `None` on dry land).
    pub water_surface_alt_m: Option<f64>,
    /// Local solid-surface slope angle in radians (`>= 0.0`, used for `Ground` passability rules).
    pub surface_slope_rad: f32,
    /// Electro-optical / IR atmospheric or underwater visibility multiplier in `(0.0, 1.0]`.
    pub visibility_factor: f32,
    /// Whether satellite navigation (GNSS) signals reach this location unblocked by terrain/overburden.
    pub gnss_available: bool,
    /// Explicit provenance indicating whether authoritative data or missing-tile fallback was hit.
    pub source: ElevationSource,
}

impl EnvSample {
    /// Highest obstacle surface at this horizontal location that blocks airborne/optical rays
    /// (`max(terrain_alt_m, water_surface_alt_m)`).
    #[inline]
    pub fn occluding_surface_alt_m(&self) -> f64 {
        match self.water_surface_alt_m {
            Some(w) if w > self.terrain_alt_m => w,
            _ => self.terrain_alt_m,
        }
    }

    /// Returns `Some(missing_tile)` if this sample fell back due to an unmounted DEM tile.
    #[inline]
    pub fn missing_tile_warning(&self) -> Option<DemTileKey> {
        match self.source {
            ElevationSource::AuthoritativeDem => None,
            ElevationSource::FallbackContour { missing_tile } => Some(missing_tile),
        }
    }

    /// Clamp a candidate ellipsoidal altitude `alt_m` against physical domain boundaries:
    /// - `Ground`: pinned to `terrain_alt_m`;
    /// - `Surface`: pinned to `water_surface_alt_m` (or `terrain_alt_m` if dry);
    /// - `Subsurface`: constrained within `[terrain_alt_m, water_surface_alt_m]` (seabed to surface);
    /// - `Air` / `Space`: prevented from going below `occluding_surface_alt_m` (no flying underground).
    #[inline]
    pub fn clamp_altitude_for_domain(&self, domain: MobilityDomain, alt_m: f64) -> f64 {
        let clamped = match domain {
            MobilityDomain::Ground => self.terrain_alt_m,
            MobilityDomain::Surface => self.water_surface_alt_m.unwrap_or(self.terrain_alt_m),
            MobilityDomain::Subsurface => match self.water_surface_alt_m {
                Some(water_top) if water_top >= self.terrain_alt_m => {
                    alt_m.clamp(self.terrain_alt_m, water_top)
                }
                _ => self.terrain_alt_m,
            },
            MobilityDomain::Air | MobilityDomain::Space => {
                let floor = self.occluding_surface_alt_m();
                if alt_m < floor {
                    floor
                } else {
                    alt_m
                }
            }
        };
        canonicalize_f64(clamped)
    }
}

/// Result of a 3D geometric Line-of-Sight (LOS) terrain & Earth-curvature check.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LosResult {
    /// `true` iff the straight 3D ray from `origin` to `target` clears both Earth curvature and terrain.
    pub clear: bool,
    /// Fractional distance `t` in `(0.0, 1.0)` along `origin -> target` where occlusion was first detected.
    pub occluded_at_fraction: Option<f64>,
    /// First missing DEM tile encountered along the ray, if any (`AC-030` explicit warning).
    pub first_missing_tile: Option<DemTileKey>,
}

impl LosResult {
    pub const BLOCKED_CROSS_ZONE: Self = Self {
        clear: false,
        occluded_at_fraction: Some(0.0),
        first_missing_tile: None,
    };
}

/// Canonical authoritative environment provider trait (`ARCHITECTURE.md §1.5`).
pub trait EnvProvider: Send + Sync {
    /// Sample terrain, bathymetry, slope, visibility, and DEM provenance at `(zone, pos_ecef, sim_time_sec)`.
    fn query_env(
        &self,
        zone: SpaceZoneId,
        pos_ecef: EcefPos,
        sim_time_sec: f64,
    ) -> Result<EnvSample, SpatialError>;

    /// Query 3D geometric Line-of-Sight (LOS) between `(zone_a, origin_ecef)` and `(zone_b, target_ecef)`.
    fn query_los(
        &self,
        zone_a: SpaceZoneId,
        origin_ecef: EcefPos,
        zone_b: SpaceZoneId,
        target_ecef: EcefPos,
        sim_time_sec: f64,
    ) -> Result<LosResult, SpatialError> {
        // Default exact 3D ECEF chord raymarching oracle (overridden in `1.1c.3` by Min-Max Quadtree
        // DEM raycaster while retaining `raymarch_los_reference` as ground-truth test oracle!).
        raymarch_los_reference(
            self,
            zone_a,
            origin_ecef,
            zone_b,
            target_ecef,
            sim_time_sec,
            250.0,
        )
    }
}

/// Maximum geocentric radius (`6,400 km`) below which terrain/Everest (`~6,387 km`) can exist.
pub(crate) const MAX_TERRAIN_RADIUS_M: f64 = 6_400_000.0;

/// Validated endpoint classification shared by both `raymarch_los_reference` and `query_los_quadtree` (DRY).
pub(crate) enum LosEndpointSetup {
    Immediate(LosResult),
    Ready {
        origin_lla: LlaCoord,
        target_lla: LlaCoord,
        underwater_ray: bool,
        total_dist_m: f64,
        t_start: f64,
        t_end: f64,
        first_missing_tile: Option<DemTileKey>,
    },
}

pub(crate) fn classify_los_endpoints<P: EnvProvider + ?Sized>(
    provider: &P,
    zone_a: SpaceZoneId,
    origin_ecef: EcefPos,
    zone_b: SpaceZoneId,
    target_ecef: EcefPos,
    sim_time_sec: f64,
) -> Result<LosEndpointSetup, SpatialError> {
    if !sim_time_sec.is_finite() {
        return Err(SpatialError::NonFiniteCoordinate);
    }
    if zone_a != zone_b {
        return Ok(LosEndpointSetup::Immediate(LosResult::BLOCKED_CROSS_ZONE));
    }

    let mut first_missing_tile: Option<DemTileKey> = None;

    let origin_lla = ecef_to_lla(origin_ecef)?;
    let origin_env = provider.query_env(zone_a, origin_ecef, sim_time_sec)?;
    if first_missing_tile.is_none() {
        first_missing_tile = origin_env.missing_tile_warning();
    }
    if origin_lla.alt_m() < origin_env.terrain_alt_m - 1e-3 {
        return Ok(LosEndpointSetup::Immediate(LosResult {
            clear: false,
            occluded_at_fraction: Some(0.0),
            first_missing_tile,
        }));
    }

    let target_lla = ecef_to_lla(target_ecef)?;
    let target_env = provider.query_env(zone_b, target_ecef, sim_time_sec)?;
    if first_missing_tile.is_none() {
        first_missing_tile = target_env.missing_tile_warning();
    }
    if target_lla.alt_m() < target_env.terrain_alt_m - 1e-3 {
        return Ok(LosEndpointSetup::Immediate(LosResult {
            clear: false,
            occluded_at_fraction: Some(1.0),
            first_missing_tile,
        }));
    }

    let origin_submerged = origin_env
        .water_surface_alt_m
        .is_some_and(|w| origin_lla.alt_m() <= w + 1e-3);
    let target_submerged = target_env
        .water_surface_alt_m
        .is_some_and(|w| target_lla.alt_m() <= w + 1e-3);
    let origin_strictly_underwater = origin_env
        .water_surface_alt_m
        .is_some_and(|w| origin_lla.alt_m() < w - 1e-3);
    let target_strictly_underwater = target_env
        .water_surface_alt_m
        .is_some_and(|w| target_lla.alt_m() < w - 1e-3);
    if origin_strictly_underwater != target_strictly_underwater
        && !(origin_submerged && target_submerged)
    {
        let frac = if origin_strictly_underwater { 0.0 } else { 1.0 };
        return Ok(LosEndpointSetup::Immediate(LosResult {
            clear: false,
            occluded_at_fraction: Some(frac),
            first_missing_tile,
        }));
    }
    let underwater_ray = origin_submerged && target_submerged;

    let total_dist_m = origin_ecef.distance_m(target_ecef);
    if total_dist_m <= 1e-3 {
        return Ok(LosEndpointSetup::Immediate(LosResult {
            clear: true,
            occluded_at_fraction: None,
            first_missing_tile,
        }));
    }

    let a = origin_ecef.as_dvec3();
    let ab = target_ecef.as_dvec3() - a;
    let ab_len_sq = ab.length_squared();
    let (t_start, t_end) = clip_segment_to_sphere(a, ab, ab_len_sq, MAX_TERRAIN_RADIUS_M);
    if t_start >= t_end {
        return Ok(LosEndpointSetup::Immediate(LosResult {
            clear: true,
            occluded_at_fraction: None,
            first_missing_tile,
        }));
    }

    Ok(LosEndpointSetup::Ready {
        origin_lla,
        target_lla,
        underwater_ray,
        total_dist_m,
        t_start,
        t_end,
        first_missing_tile,
    })
}

/// Reference 3D ECEF straight-line chord raymarcher (`max_step_m` resolution).
///
/// Because `P(t) = origin + t * (target - origin)` is evaluated directly in 3D Cartesian ECEF,
/// Earth curvature horizon occlusion (`~4.9 km` bulge over a `500 km` sea path) is captured
/// automatically with zero spherical approximations!
pub fn raymarch_los_reference<P: EnvProvider + ?Sized>(
    provider: &P,
    zone_a: SpaceZoneId,
    origin_ecef: EcefPos,
    zone_b: SpaceZoneId,
    target_ecef: EcefPos,
    sim_time_sec: f64,
    max_step_m: f64,
) -> Result<LosResult, SpatialError> {
    if !max_step_m.is_finite() || max_step_m <= 0.0 {
        return Err(SpatialError::NonFiniteCoordinate);
    }
    let (underwater_ray, dist_m, t_start, t_end, mut first_missing_tile) =
        match classify_los_endpoints(
            provider,
            zone_a,
            origin_ecef,
            zone_b,
            target_ecef,
            sim_time_sec,
        )? {
            LosEndpointSetup::Immediate(res) => return Ok(res),
            LosEndpointSetup::Ready {
                underwater_ray,
                total_dist_m,
                t_start,
                t_end,
                first_missing_tile,
                ..
            } => (
                underwater_ray,
                total_dist_m,
                t_start,
                t_end,
                first_missing_tile,
            ),
        };

    let a = origin_ecef.as_dvec3();
    let ab = target_ecef.as_dvec3() - a;
    let sub_len_m = dist_m * (t_end - t_start);
    let steps = (libm::ceil(sub_len_m / max_step_m) as usize).clamp(2, 20_000);

    for i in 1..steps {
        let u = (i as f64) / (steps as f64);
        let t = t_start + u * (t_end - t_start);
        let p = EcefPos::from_dvec3(a + ab * t)?;
        let lla = match ecef_to_lla(p) {
            Ok(c) => c,
            Err(SpatialError::BelowMinimumAltitude { .. }) => {
                return Ok(LosResult {
                    clear: false,
                    occluded_at_fraction: Some(canonicalize_f64(t)),
                    first_missing_tile,
                });
            }
            Err(e) => return Err(e),
        };
        let env = provider.query_env(zone_a, p, sim_time_sec)?;
        if first_missing_tile.is_none() {
            first_missing_tile = env.missing_tile_warning();
        }
        let blocked = if underwater_ray {
            match env.water_surface_alt_m {
                Some(w_top) => lla.alt_m() < env.terrain_alt_m || lla.alt_m() > w_top + 1e-3,
                None => true,
            }
        } else {
            lla.alt_m() < env.occluding_surface_alt_m()
        };
        if blocked {
            return Ok(LosResult {
                clear: false,
                occluded_at_fraction: Some(canonicalize_f64(t)),
                first_missing_tile,
            });
        }
    }

    Ok(LosResult {
        clear: true,
        occluded_at_fraction: None,
        first_missing_tile,
    })
}

/// Intersect `P(t) = a + t * ab`, `t in [0, 1]` with sphere `||P|| <= radius_m` around Earth's origin.
/// Returns `(t_enter, t_exit)` clamped to `[0.0, 1.0]`, or `(1.0, 0.0)` if the segment misses the sphere.
pub(crate) fn clip_segment_to_sphere(
    a: glam::DVec3,
    ab: glam::DVec3,
    ab_len_sq: f64,
    radius_m: f64,
) -> (f64, f64) {
    if ab_len_sq <= 0.0 {
        return (1.0, 0.0);
    }
    let half_b = a.dot(ab);
    let c = a.length_squared() - radius_m * radius_m;
    let disc = half_b * half_b - ab_len_sq * c;
    if disc < 0.0 {
        return (1.0, 0.0);
    }
    let root = libm::sqrt(disc);
    let t0 = ((-half_b - root) / ab_len_sq).clamp(0.0, 1.0);
    let t1 = ((-half_b + root) / ab_len_sq).clamp(0.0, 1.0);
    (t0, t1)
}

/// Zero-tile baseline environment provider: models a smooth WGS84 sea-level (`0.0 m`) globe and
/// always flags `ElevationSource::FallbackContour { missing_tile }` so missing-tile warnings can
/// be deterministically tested and handled.
#[derive(Debug, Clone, Copy, Default)]
pub struct Wgs84FallbackEnv;

impl EnvProvider for Wgs84FallbackEnv {
    fn query_env(
        &self,
        zone: SpaceZoneId,
        pos_ecef: EcefPos,
        sim_time_sec: f64,
    ) -> Result<EnvSample, SpatialError> {
        if !sim_time_sec.is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        let lla = ecef_to_lla(pos_ecef)?;
        let missing_tile = DemTileKey::from_lla_1deg(lla);
        Ok(EnvSample {
            terrain_alt_m: 0.0,
            water_surface_alt_m: Some(0.0),
            surface_slope_rad: 0.0,
            visibility_factor: 1.0,
            gnss_available: zone == SpaceZoneId::GLOBAL,
            source: ElevationSource::FallbackContour { missing_tile },
        })
    }
}

/// Deterministic mathematical mountain-ridge & coastal ocean-basin environment backend for
/// unit/integration verification (`Step 1.1c.1`).
///
/// Inside its valid bounding box `[min_lat..max_lat, min_lon..max_lon]`, returns
/// `ElevationSource::AuthoritativeDem` with:
/// - a raised East-West or North-South cosine mountain ridge (`peak_height_m`, `ridge_half_width_m`)
///   with exact analytical slope `surface_slope_rad`, plus
/// - an optional coastal ocean trench (`ocean_lon_threshold_rad`, `seabed_depth_m < 0` with `water = 0 m`).
///
/// Outside the bounding box, deterministically triggers `ElevationSource::FallbackContour { missing_tile }`!
#[derive(Debug, Clone, Copy)]
pub struct AnalyticalRidgeEnv {
    min_lat_rad: f64,
    max_lat_rad: f64,
    min_lon_rad: f64,
    max_lon_rad: f64,
    ridge_center_lat_rad: f64,
    ridge_half_width_m: f64,
    peak_height_m: f64,
    ocean_east_of_lon_rad: Option<f64>,
    seabed_depth_m: f64,
}

impl AnalyticalRidgeEnv {
    /// Construct a standard coastal mountain-ridge theater centered around `(center_lat_deg, center_lon_deg)`
    /// covering `±2.0°` latitude/longitude:
    /// - An East-West mountain ridge along `center_lat_deg` rising to `peak_height_m` over `±ridge_half_width_m`;
    /// - East of `center_lon_deg + 0.8°`, transitions into an ocean basin of depth `seabed_depth_m` (`< 0`).
    pub fn standard_coastal_ridge(
        center_lat_deg: f64,
        center_lon_deg: f64,
        peak_height_m: f64,
        ridge_half_width_m: f64,
        seabed_depth_m: f64,
    ) -> Result<Self, SpatialError> {
        let center = LlaCoord::from_degrees(center_lat_deg, center_lon_deg, 0.0)?;
        if !peak_height_m.is_finite()
            || !ridge_half_width_m.is_finite()
            || ridge_half_width_m <= 1.0
            || !seabed_depth_m.is_finite()
            || seabed_depth_m >= 0.0
        {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        let span_rad = 2.0_f64.to_radians();
        Ok(Self {
            min_lat_rad: center.lat_rad() - span_rad,
            max_lat_rad: center.lat_rad() + span_rad,
            min_lon_rad: center.lon_rad() - span_rad,
            max_lon_rad: center.lon_rad() + span_rad,
            ridge_center_lat_rad: center.lat_rad(),
            ridge_half_width_m,
            peak_height_m,
            ocean_east_of_lon_rad: Some(center.lon_rad() + 0.8_f64.to_radians()),
            seabed_depth_m,
        })
    }

    /// Helper to sample elevation right at `(lat_deg, lon_deg)` for concise test setup.
    pub fn sample_at_degrees(
        &self,
        lat_deg: f64,
        lon_deg: f64,
        sim_time_sec: f64,
    ) -> Result<EnvSample, SpatialError> {
        let lla = LlaCoord::from_degrees(lat_deg, lon_deg, 0.0)?;
        self.query_env(SpaceZoneId::GLOBAL, lla_to_ecef(lla), sim_time_sec)
    }
}

impl EnvProvider for AnalyticalRidgeEnv {
    fn query_env(
        &self,
        zone: SpaceZoneId,
        pos_ecef: EcefPos,
        sim_time_sec: f64,
    ) -> Result<EnvSample, SpatialError> {
        if !sim_time_sec.is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        let lla = ecef_to_lla(pos_ecef)?;

        // Outside mounted theater bounds -> deterministic fallback contour + explicit missing-tile alert!
        let in_bounds = (self.min_lat_rad..=self.max_lat_rad).contains(&lla.lat_rad())
            && (self.min_lon_rad..=self.max_lon_rad).contains(&lla.lon_rad());
        if !in_bounds {
            let missing_tile = DemTileKey::from_lla_1deg(lla);
            return Ok(EnvSample {
                terrain_alt_m: 0.0,
                water_surface_alt_m: Some(0.0),
                surface_slope_rad: 0.0,
                visibility_factor: 1.0,
                gnss_available: zone == SpaceZoneId::GLOBAL,
                source: ElevationSource::FallbackContour { missing_tile },
            });
        }

        // Coastal ocean zone east of threshold:
        if let Some(ocean_lon) = self.ocean_east_of_lon_rad {
            if lla.lon_rad() > ocean_lon {
                return Ok(EnvSample {
                    terrain_alt_m: canonicalize_f64(self.seabed_depth_m),
                    water_surface_alt_m: Some(0.0),
                    surface_slope_rad: 0.0,
                    visibility_factor: 0.85,
                    gnss_available: zone == SpaceZoneId::GLOBAL && lla.alt_m() >= -0.5,
                    source: ElevationSource::AuthoritativeDem,
                });
            }
        }

        // Raised cosine ridge `h(d) = 0.5 * H * (1 + cos(pi * d / W))` for `|d| < W`, `0` otherwise:
        // Meridional arc approximation `d_north_m = (lat - center_lat) * R_meridional`.
        const METERS_PER_RAD_LAT: f64 = 6_367_449.0;
        let d_m = (lla.lat_rad() - self.ridge_center_lat_rad) * METERS_PER_RAD_LAT;
        let abs_d = libm::fabs(d_m);

        let (height_m, slope_rad) = if abs_d < self.ridge_half_width_m {
            let phase = PI * abs_d / self.ridge_half_width_m;
            let h = 0.5 * self.peak_height_m * (1.0 + libm::cos(phase));
            // Exact derivative `|dh/dd| = 0.5 * H * (pi / W) * sin(phase)` -> `slope = atan(|dh/dd|)`:
            let dh_dd = 0.5 * self.peak_height_m * (PI / self.ridge_half_width_m) * libm::sin(phase);
            let slope = libm::atan(dh_dd) as f32;
            (canonicalize_f64(h), slope)
        } else {
            (0.0, 0.0)
        };

        Ok(EnvSample {
            terrain_alt_m: height_m,
            water_surface_alt_m: None,
            surface_slope_rad: slope_rad,
            visibility_factor: 1.0,
            gnss_available: zone == SpaceZoneId::GLOBAL,
            source: ElevationSource::AuthoritativeDem,
        })
    }
}
