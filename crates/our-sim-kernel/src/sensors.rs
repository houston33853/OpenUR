//! Stage 5 multi-modal sensing, Stealth/EMCON exposure symmetry & per-faction anti-leakage
//! `TrackTable` (`DOMAIN_AND_DATA_MODEL.md §3.1, §3.4`, `INFO_WAR_AND_COMMS.md §2.1–§2.2, §4.1–§4.3`,
//! `ROADMAP.md §1.2d`, Step `1.2d.1`).
//!
//! Anti-leakage invariant (`AC-027` / `proto/README.md`):
//! - Each `FactionId` owns an isolated `TrackTable` allocating monotonic local `track_id`s.
//! - Ground-truth `truth_entity_id` is stored strictly for internal server correlation and is
//!   physically absent from [`ProjectedTrackObservation`] (`TrackTable::project_tracks`).
//! - Observers whose `CommsRuntimeComponent` is `LinkState::Lost` (and not `is_c2_anchor`) cannot
//!   upload fresh detections into their faction's shared `TrackTable`.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use our_schema::{EmconLevel, FactionId, Identifier, PostureState, SensorDomain, SubsystemMask};
use our_spatial::{
    canonicalize_f32, canonicalize_f64, ecef_to_lla, tangent_bearing_rad, within_fov_cone,
    BoundingSphereEcef, DemTileKey, EcefPos, EntityId, SpaceZoneId, TransformEcef,
};

use crate::components::{
    CommsRuntimeComponent, EmbarkedInComponent, IdentityComponent, IntegrityComponent,
    KinematicsStateComponent, LinkState, PostureComponent, SensorMountSet, SignaturesComponent,
    TransformComponent,
};
use crate::events::{EventSourceKind, FactPayload, SyncTier};
use crate::{KernelError, SimWorld};

/// Consecutive missed ticks before a live `Observed` track degrades to `InfoKind::Historical`.
pub const TRACK_HISTORICAL_AFTER_TICKS: u64 = 10;

/// Consecutive missed ticks before an unobserved track is pruned (`TrackDropped`).
pub const TRACK_PRUNE_AFTER_TICKS: u64 = 60;

/// Track information certainty classification matching `proto::InfoKind`.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub enum InfoKind {
    Actual,
    Observed,
    Reported,
    Estimated,
    Historical,
    Annotation,
}

/// Elliptical uncertainty / impact footprint matching `proto::ImpactZone`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ImpactZone {
    pub center_ecef: EcefPos,
    pub semi_major_m: f32,
    pub semi_minor_m: f32,
    pub orientation_rad: f32,
}

impl ImpactZone {
    #[inline]
    pub fn new_canonical(
        center_ecef: EcefPos,
        semi_major_m: f32,
        semi_minor_m: f32,
        orientation_rad: f32,
    ) -> Self {
        let major = canonicalize_f32(semi_major_m.max(semi_minor_m).max(0.0));
        let minor = canonicalize_f32(semi_major_m.min(semi_minor_m).max(0.0));
        Self {
            center_ecef,
            semi_major_m: major,
            semi_minor_m: minor,
            orientation_rad: canonicalize_f32(orientation_rad),
        }
    }
}

/// Internal per-faction track record (`DOMAIN_AND_DATA_MODEL.md §3.4`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrackRecord {
    pub track_id: u64,
    /// Server-private ground-truth entity reference (stripped in projection when non-`Actual`).
    pub truth_entity_id: EntityId,
    pub classification: InfoKind,
    pub first_observed_tick: u64,
    pub last_observed_tick: u64,
    pub confidence: f32,
    pub est_transform: TransformEcef,
    pub est_vel_ecef: [f64; 3],
    pub pos_uncertainty: ImpactZone,
    pub apparent_rcs_m2: f32,
    pub apparent_em_emission: f32,
    pub spoofed_function_code: Option<Identifier>,
    pub decoy_unmasked: bool,
    pub detected_modalities: BTreeSet<SensorDomain>,
    pub observing_sensors: BTreeSet<EntityId>,
}

/// Leak-safe observation projected for faction C2 & wire `ObservedEntity` (`AC-027`).
///
/// Notice `truth_entity_id` is physically omitted when `info_kind != InfoKind::Actual`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProjectedTrackObservation {
    pub track_or_entity_id: u64,
    pub info_kind: InfoKind,
    pub first_observed_tick: u64,
    pub last_observed_tick: u64,
    pub confidence: f32,
    pub est_transform: TransformEcef,
    pub est_vel_ecef: [f64; 3],
    pub pos_uncertainty: ImpactZone,
    pub apparent_rcs_m2: f32,
    pub apparent_em_emission: f32,
    pub spoofed_function_code: Option<Identifier>,
    pub decoy_unmasked: bool,
    pub detected_modalities: BTreeSet<SensorDomain>,
}

/// Isolated per-faction track table (`DOMAIN_AND_DATA_MODEL.md §3.4`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrackTable {
    pub owner_faction: FactionId,
    pub next_track_id: u64,
    pub tracks: BTreeMap<u64, TrackRecord>,
    pub entity_to_track_id: BTreeMap<EntityId, u64>,
}

impl TrackTable {
    #[inline]
    pub fn new(owner_faction: FactionId) -> Self {
        Self {
            owner_faction,
            next_track_id: 1,
            tracks: BTreeMap::new(),
            entity_to_track_id: BTreeMap::new(),
        }
    }

    /// Project tracks into leak-safe views (`track_id` only for non-`Actual` contacts).
    pub fn project_tracks(&self) -> Vec<ProjectedTrackObservation> {
        self.tracks
            .values()
            .map(|r| ProjectedTrackObservation {
                track_or_entity_id: if r.classification == InfoKind::Actual {
                    r.truth_entity_id
                } else {
                    r.track_id
                },
                info_kind: r.classification,
                first_observed_tick: r.first_observed_tick,
                last_observed_tick: r.last_observed_tick,
                confidence: r.confidence,
                est_transform: r.est_transform,
                est_vel_ecef: r.est_vel_ecef,
                pos_uncertainty: r.pos_uncertainty,
                apparent_rcs_m2: r.apparent_rcs_m2,
                apparent_em_emission: r.apparent_em_emission,
                spoofed_function_code: r.spoofed_function_code.clone(),
                decoy_unmasked: r.decoy_unmasked,
                detected_modalities: r.detected_modalities.clone(),
            })
            .collect()
    }
}

pub(crate) struct Stage5Outcome {
    pub missing_dem_tiles: BTreeSet<DemTileKey>,
    pub events: Vec<(SyncTier, EventSourceKind, FactPayload)>,
}

pub(crate) fn validate_restored_track_table(
    expected_faction: FactionId,
    table: &TrackTable,
    valid_entities: &BTreeMap<EntityId, hecs::Entity>,
    snapshot_tick: u64,
) -> Result<(), KernelError> {
    if table.owner_faction != expected_faction || table.next_track_id == 0 {
        return Err(KernelError::InvalidSnapshot {
            reason: "TrackTable owner_faction mismatch or zero next_track_id",
        });
    }
    if table.tracks.len() != table.entity_to_track_id.len() {
        return Err(KernelError::InvalidSnapshot {
            reason: "TrackTable tracks and entity_to_track_id length mismatch",
        });
    }
    for (&track_id, rec) in &table.tracks {
        if track_id == 0
            || track_id != rec.track_id
            || track_id >= table.next_track_id
            || !valid_entities.contains_key(&rec.truth_entity_id)
            || rec.first_observed_tick > rec.last_observed_tick
            || rec.last_observed_tick > snapshot_tick
            || !rec.confidence.is_finite()
            || !(0.0..=1.0).contains(&rec.confidence)
            || !rec.est_vel_ecef.iter().all(|v| v.is_finite())
            || !rec.pos_uncertainty.semi_major_m.is_finite()
            || !rec.pos_uncertainty.semi_minor_m.is_finite()
            || rec.pos_uncertainty.semi_minor_m < 0.0
            || rec.pos_uncertainty.semi_major_m < rec.pos_uncertainty.semi_minor_m
            || !rec.pos_uncertainty.orientation_rad.is_finite()
            || !rec.apparent_rcs_m2.is_finite()
            || rec.apparent_rcs_m2 < 0.0
            || !rec.apparent_em_emission.is_finite()
            || rec.apparent_em_emission < 0.0
        {
            return Err(KernelError::InvalidSnapshot {
                reason: "corrupted TrackRecord fields in TrackTable",
            });
        }
        if table.entity_to_track_id.get(&rec.truth_entity_id) != Some(&track_id) {
            return Err(KernelError::InvalidSnapshot {
                reason: "TrackTable entity_to_track_id reverse mapping mismatch",
            });
        }
        if !rec
            .observing_sensors
            .iter()
            .all(|eid| valid_entities.contains_key(eid))
        {
            return Err(KernelError::InvalidSnapshot {
                reason: "TrackRecord observing_sensors references missing entity",
            });
        }
    }
    Ok(())
}

struct SpatialTargetSnapshot {
    entity_id: EntityId,
    faction_id: FactionId,
    zone: SpaceZoneId,
    transform: TransformEcef,
    vel_ecef: [f64; 3],
    is_submerged: bool,
    is_strictly_underwater: bool,
    vis_factor: f32,
    effective_rcs: f32,
    effective_eo: f32,
    effective_ac: f32,
    effective_em: f32,
    decoy: Option<(f32, f32, Identifier)>,
    sensors: Vec<our_schema::SensorSpec>,
    sensor_power_intact: bool,
    emcon_level: EmconLevel,
    obs_jamming: f32,
    can_upload_to_faction: bool,
}

struct FusedContact {
    observing_sensors: BTreeSet<EntityId>,
    modalities: BTreeSet<SensorDomain>,
    sum_log_miss: f64,
    best_zone: Option<ImpactZone>,
    best_major_m: f32,
    min_eo_range_frac: Option<f32>,
}

impl FusedContact {
    fn new() -> Self {
        Self {
            observing_sensors: BTreeSet::new(),
            modalities: BTreeSet::new(),
            sum_log_miss: 1.0,
            best_zone: None,
            best_major_m: f32::INFINITY,
            min_eo_range_frac: None,
        }
    }

    fn push_hit(
        &mut self,
        sensor_entity_id: EntityId,
        domain: SensorDomain,
        confidence: f32,
        zone: ImpactZone,
        range_frac: f32,
    ) {
        self.observing_sensors.insert(sensor_entity_id);
        self.modalities.insert(domain);
        self.sum_log_miss *= (1.0 - (confidence as f64)).clamp(0.01, 1.0);
        if zone.semi_major_m < self.best_major_m {
            self.best_major_m = zone.semi_major_m;
            self.best_zone = Some(zone);
        }
        if domain == SensorDomain::ElectroOpticalIr {
            self.min_eo_range_frac = Some(
                self.min_eo_range_frac
                    .map_or(range_frac, |cur| cur.min(range_frac)),
            );
        }
    }
}

/// Derive a stable, non-zero, cryptographically non-invertible local onboard `track_id`
/// scoped to `(salt, observer_entity_id, truth_entity_id)` (`AC-027` + `REQUIREMENTS.md §5.1`).
///
/// Setting bit 62 (`0x4000_0000_0000_0000`) guarantees the resulting `u64` is always non-zero
/// and strictly disjoint from rear-C2 `TrackTable` `1..N` sequential track IDs.
#[inline]
pub fn derive_salted_onboard_track_id(
    salt: &[u8; 32],
    observer_entity_id: EntityId,
    truth_entity_id: EntityId,
) -> u64 {
    let mut buf = [0u8; 22 + 32 + 8 + 8];
    buf[..22].copy_from_slice(b"OUR_ONBOARD_TRACK_V1::");
    buf[22..54].copy_from_slice(salt);
    buf[54..62].copy_from_slice(&observer_entity_id.to_le_bytes());
    buf[62..70].copy_from_slice(&truth_entity_id.to_le_bytes());
    let digest = our_schema::ContentHash::compute(&buf);
    let mut raw = [0u8; 8];
    raw.copy_from_slice(&digest.as_bytes()[..8]);
    (u64::from_le_bytes(raw) & 0x3FFF_FFFF_FFFF_FFFF) | 0x4000_0000_0000_0000
}

#[inline]
fn single_sensor_uncertainty_and_conf(
    domain: SensorDomain,
    dist_m: f64,
    eff_range_m: f64,
    target_pos: EcefPos,
    bearing_rad: f32,
) -> (ImpactZone, f32) {
    let frac = (dist_m / eff_range_m.max(1.0)).clamp(0.0, 1.0) as f32;
    let d = dist_m as f32;
    let (major, minor, conf) = match domain {
        SensorDomain::ElectroOpticalIr => (
            (0.005 * d).clamp(4.0, 150.0),
            (0.003 * d).clamp(2.5, 90.0),
            (0.90 - 0.12 * frac).clamp(0.75, 0.92),
        ),
        SensorDomain::ActiveRadar => (
            (0.015 * d).clamp(15.0, 600.0),
            (0.008 * d).clamp(10.0, 320.0),
            (0.85 - 0.15 * frac).clamp(0.68, 0.86),
        ),
        SensorDomain::Acoustic => (
            (0.060 * d).clamp(50.0, 2500.0),
            (0.035 * d).clamp(30.0, 1500.0),
            (0.68 - 0.18 * frac).clamp(0.48, 0.70),
        ),
        SensorDomain::PassiveEsm => (
            (0.080 * d).clamp(80.0, 4000.0),
            (0.025 * d).clamp(30.0, 1200.0),
            (0.62 - 0.17 * frac).clamp(0.42, 0.64),
        ),
    };
    (
        ImpactZone::new_canonical(target_pos, major, minor, bearing_rad),
        canonicalize_f32(conf),
    )
}

impl SimWorld {
    /// Read-only access to a faction's internal `TrackTable` (`Stage 5`).
    #[inline]
    pub fn track_table(&self, faction_id: FactionId) -> Option<&TrackTable> {
        self.track_tables.get(&faction_id)
    }

    /// All active per-faction track tables ordered deterministically by `FactionId`.
    #[inline]
    pub const fn track_tables(&self) -> &BTreeMap<FactionId, TrackTable> {
        &self.track_tables
    }

    /// Project a faction's `TrackTable` into leak-safe client views (`AC-027`: `truth_entity_id` stripped).
    pub fn projected_tracks_for_faction(
        &self,
        faction_id: FactionId,
    ) -> Vec<ProjectedTrackObservation> {
        self.track_tables
            .get(&faction_id)
            .map(TrackTable::project_tracks)
            .unwrap_or_default()
    }

    fn build_spatial_target_snapshot(
        &self,
        entity_id: EntityId,
        handle: hecs::Entity,
        sim_time_sec: f64,
        missing_dem_tiles: &mut BTreeSet<DemTileKey>,
    ) -> Result<Option<SpatialTargetSnapshot>, KernelError> {
        if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
            return Ok(None);
        }
        let Ok(tf) = self.ecs.get::<&TransformComponent>(handle) else {
            return Ok(None);
        };
        let identity = self.ecs.get::<&IdentityComponent>(handle).map_err(|_| {
            KernelError::CorruptEntityState {
                entity_id,
                reason: "missing mandatory IdentityComponent in Stage 5",
            }
        })?;
        let zone = tf.transform.space_zone();
        let pos = tf.transform.pos_ecef();
        let lla = ecef_to_lla(pos)?;
        let env_sample = self.env.query_env(zone, pos, sim_time_sec)?;
        if let Some(tile) = env_sample.missing_tile_warning() {
            missing_dem_tiles.insert(tile);
        }
        let alt = lla.alt_m();
        let is_submerged = env_sample
            .water_surface_alt_m
            .is_some_and(|w| alt <= w + 1.0);
        let is_strictly_underwater = env_sample
            .water_surface_alt_m
            .is_some_and(|w| alt < w - 1.0);

        let vel_ecef = match self.ecs.get::<&KinematicsStateComponent>(handle) {
            Ok(k) => {
                let v = k.kinematics.vel_ecef();
                [
                    canonicalize_f64(v.x),
                    canonicalize_f64(v.y),
                    canonicalize_f64(v.z),
                ]
            }
            Err(_) => [0.0, 0.0, 0.0],
        };

        let (sensor_power_intact, comms_power_intact) =
            match self.ecs.get::<&IntegrityComponent>(handle) {
                Ok(int) => {
                    let pwr =
                        int.overall_ratio > 0.0 && !int.subsystem_flags.contains(SubsystemMask::POWER);
                    (
                        pwr && !int.subsystem_flags.contains(SubsystemMask::SENSOR),
                        pwr && !int.subsystem_flags.contains(SubsystemMask::COMMS),
                    )
                }
                Err(_) => (true, true),
            };

        let posture_state = self
            .ecs
            .get::<&PostureComponent>(handle)
            .map(|p| p.posture)
            .unwrap_or(PostureState::Combat);
        let stealth_mult = if posture_state == PostureState::Stealth {
            self.catalog
                .get_template_by_hash(&identity.template_hash)
                .and_then(|t| t.components().posture())
                .map_or(1.0, |p| p.stealth_signature_mult())
        } else {
            1.0
        };

        let (emcon_level, obs_jamming, can_upload_to_faction, has_active_comms_tx) =
            match self.ecs.get::<&CommsRuntimeComponent>(handle) {
                Ok(comms) => {
                    let upload_ok = comms.is_c2_anchor || comms.link_state != LinkState::Lost;
                    let active_tx = comms_power_intact
                        && !comms.spec.bearers().is_empty()
                        && matches!(comms.emcon_level, EmconLevel::Charlie | EmconLevel::Delta);
                    (
                        comms.emcon_level,
                        comms.effective_jamming_ratio(),
                        upload_ok,
                        active_tx,
                    )
                }
                // Un-commsed fixed sensors (e.g. wired static EW radar) upload directly.
                Err(_) => (EmconLevel::Delta, 0.0, true, false),
            };

        let sensors = self
            .ecs
            .get::<&SensorMountSet>(handle)
            .map(|s| s.sensors.clone())
            .unwrap_or_default();
        let has_active_radar = sensor_power_intact
            && matches!(emcon_level, EmconLevel::Charlie | EmconLevel::Delta)
            && sensors
                .iter()
                .any(|s| s.active_emitter() || s.domain() == SensorDomain::ActiveRadar);

        let (base_rcs, base_eo, base_ac, base_em, decoy) =
            match self.ecs.get::<&SignaturesComponent>(handle) {
                Ok(s) => {
                    let d = s.spec.decoy_emitter().and_then(|dec| {
                        if posture_state == PostureState::Stealth || emcon_level == EmconLevel::Alpha
                        {
                            None
                        } else {
                            Some((
                                dec.spoofed_rcs_m2(),
                                dec.spoofed_em_emission(),
                                dec.spoofed_function_code().clone(),
                            ))
                        }
                    });
                    (
                        s.spec.radar_cross_section_m2(),
                        s.spec.electro_optical_ir_sig(),
                        s.spec.acoustic_sig(),
                        s.spec.em_passive_emission(),
                        d,
                    )
                }
                Err(_) => (0.0, 0.0, 0.0, 0.0, None),
            };

        let decoy_rcs = decoy.as_ref().map_or(0.0, |(r, _, _)| *r);
        let decoy_em = decoy.as_ref().map_or(0.0, |(_, e, _)| *e);

        // Emission Exposure Symmetry (`INFO_WAR_AND_COMMS.md §2.1, §4.1`):
        // Full EMCON_ALPHA silences all electromagnetic emissions; Charlie/Delta expose radar & comms.
        let effective_em = match emcon_level {
            EmconLevel::Alpha => 0.0,
            EmconLevel::Bravo => base_em * stealth_mult,
            EmconLevel::Charlie => {
                base_em * stealth_mult
                    + decoy_em * 0.5
                    + if has_active_comms_tx { 0.25 } else { 0.0 }
                    + if has_active_radar { 0.75 } else { 0.0 }
            }
            EmconLevel::Delta => {
                base_em * stealth_mult
                    + decoy_em
                    + if has_active_comms_tx { 0.85 } else { 0.0 }
                    + if has_active_radar { 2.50 } else { 0.0 }
            }
        };

        Ok(Some(SpatialTargetSnapshot {
            entity_id,
            faction_id: identity.faction_id,
            zone,
            transform: tf.transform,
            vel_ecef,
            is_submerged,
            is_strictly_underwater,
            vis_factor: env_sample.visibility_factor,
            effective_rcs: base_rcs * stealth_mult + decoy_rcs,
            effective_eo: base_eo * stealth_mult,
            effective_ac: base_ac * stealth_mult,
            effective_em,
            decoy,
            sensors,
            sensor_power_intact,
            emcon_level,
            obs_jamming,
            can_upload_to_faction,
        }))
    }

    #[allow(clippy::too_many_arguments)]
    fn evaluate_single_sensor_hit(
        &self,
        obs: &SpatialTargetSnapshot,
        sensor: &our_schema::SensorSpec,
        tgt: &SpatialTargetSnapshot,
        active_emcon_scale: f64,
        radar_jam_scale: f64,
        sim_time_sec: f64,
        missing_dem_tiles: &mut BTreeSet<DemTileKey>,
    ) -> Result<Option<(ImpactZone, f32, f32)>, KernelError> {
        if tgt.faction_id == obs.faction_id {
            return Ok(None);
        }

        let (raw_sig, medium_scale) = match sensor.domain() {
            SensorDomain::ActiveRadar => {
                if tgt.is_strictly_underwater {
                    return Ok(None);
                }
                (tgt.effective_rcs, active_emcon_scale * radar_jam_scale)
            }
            SensorDomain::PassiveEsm => {
                if tgt.is_strictly_underwater {
                    return Ok(None);
                }
                (tgt.effective_em, 1.0)
            }
            SensorDomain::ElectroOpticalIr => {
                if obs.is_strictly_underwater != tgt.is_strictly_underwater {
                    return Ok(None);
                }
                let vis = ((obs.vis_factor as f64) * (tgt.vis_factor as f64))
                    .max(0.0)
                    .sqrt();
                let water_scale = if obs.is_strictly_underwater { 0.05 } else { 1.0 };
                (tgt.effective_eo, vis * water_scale)
            }
            SensorDomain::Acoustic => {
                if obs.is_submerged {
                    if !tgt.is_submerged {
                        return Ok(None);
                    }
                } else if tgt.is_strictly_underwater {
                    return Ok(None);
                }
                (tgt.effective_ac, 1.0)
            }
        };

        if raw_sig < sensor.min_detectable_sig() || medium_scale <= 0.0 {
            return Ok(None);
        }

        let sig_gain = ((raw_sig / (4.0 * sensor.min_detectable_sig())) as f64)
            .clamp(0.0, 1.0)
            .sqrt();
        let eff_range_m = (sensor.max_range_m() as f64) * sig_gain * medium_scale;
        if eff_range_m <= 1.0 {
            return Ok(None);
        }

        let obs_pos = obs.transform.pos_ecef();
        let tgt_pos = tgt.transform.pos_ecef();
        let delta = tgt_pos.as_dvec3() - obs_pos.as_dvec3();
        let dist_sq = delta.length_squared();
        if dist_sq > eff_range_m * eff_range_m {
            return Ok(None);
        }
        if !within_fov_cone(obs.transform.ori_quat(), delta, sensor.fov_rad()) {
            return Ok(None);
        }

        let los = self
            .env
            .query_los(obs.zone, obs_pos, tgt.zone, tgt_pos, sim_time_sec)?;
        if let Some(tile) = los.first_missing_tile {
            missing_dem_tiles.insert(tile);
        }
        if !los.clear {
            return Ok(None);
        }

        let dist_m = dist_sq.sqrt();
        let bearing_rad = tangent_bearing_rad(obs_pos, tgt_pos).unwrap_or(0.0);
        let (uncertainty, conf) = single_sensor_uncertainty_and_conf(
            sensor.domain(),
            dist_m,
            eff_range_m,
            tgt_pos,
            bearing_rad,
        );
        let range_frac = (dist_m / eff_range_m) as f32;
        Ok(Some((uncertainty, conf, range_frac)))
    }

    /// Evaluate read-only local onboard sensor detections for a single front-line platform
    /// (`REQUIREMENTS.md §5.1` + `AC-027`, Step `1.4b.0`).
    ///
    /// - Completely independent of `CommsRuntimeComponent.link_state` (an `OnboardAI` inside a jammed
    ///   or `EMCON_ALPHA` UAV still sees through its own local EO/IR / passive sensors!).
    /// - Mutates ZERO `SimWorld` state (`state_hash` and `TrackTable` remain untouched).
    /// - Assigns cryptographically salted opaque `track_or_entity_id`s and sorts output by
    ///   `track_or_entity_id` so enemy ground-truth `EntityId`s are NEVER leaked on the wire.
    pub fn project_onboard_sensor_contacts(
        &self,
        observer_entity_id: EntityId,
        track_id_salt: &[u8; 32],
    ) -> Result<Vec<ProjectedTrackObservation>, KernelError> {
        let Some(&obs_handle) = self.ordered_entities.get(&observer_entity_id) else {
            return Ok(Vec::new());
        };
        let tick = self.clock.current_tick();
        let sim_time_sec = (tick as f64) * self.clock.fixed_dt_sec();
        let mut ignored_missing = BTreeSet::new();
        let Some(obs) = self.build_spatial_target_snapshot(
            observer_entity_id,
            obs_handle,
            sim_time_sec,
            &mut ignored_missing,
        )?
        else {
            return Ok(Vec::new());
        };
        if !obs.sensor_power_intact || obs.sensors.is_empty() {
            return Ok(Vec::new());
        }

        let obs_pos = obs.transform.pos_ecef();
        let mut target_cache: BTreeMap<EntityId, Option<SpatialTargetSnapshot>> = BTreeMap::new();
        let mut local_contacts: BTreeMap<EntityId, FusedContact> = BTreeMap::new();

        for sensor in &obs.sensors {
            if (sensor.active_emitter() || sensor.domain() == SensorDomain::ActiveRadar)
                && matches!(obs.emcon_level, EmconLevel::Alpha | EmconLevel::Bravo)
            {
                continue;
            }
            if matches!(
                sensor.domain(),
                SensorDomain::ActiveRadar | SensorDomain::PassiveEsm
            ) && obs.is_strictly_underwater
            {
                continue;
            }
            let active_emcon_scale =
                if sensor.active_emitter() && obs.emcon_level == EmconLevel::Charlie {
                    0.70_f64
                } else {
                    1.0_f64
                };
            let radar_jam_scale = if sensor.domain() == SensorDomain::ActiveRadar {
                (1.0 - 0.5 * (obs.obs_jamming as f64)).clamp(0.15, 1.0)
            } else {
                1.0_f64
            };
            let search_sphere = BoundingSphereEcef::try_new(
                obs.zone,
                obs_pos,
                sensor.max_range_m() as f64,
            )?;
            let candidates = self.spatial_index.query_sphere(&search_sphere);
            for tgt_eid in candidates {
                if tgt_eid == observer_entity_id {
                    continue;
                }
                if let std::collections::btree_map::Entry::Vacant(e) = target_cache.entry(tgt_eid) {
                    let snap_opt = match self.ordered_entities.get(&tgt_eid) {
                        Some(&h) => self.build_spatial_target_snapshot(
                            tgt_eid,
                            h,
                            sim_time_sec,
                            &mut ignored_missing,
                        )?,
                        None => None,
                    };
                    e.insert(snap_opt);
                }
                let Some(Some(tgt)) = target_cache.get(&tgt_eid) else {
                    continue;
                };
                if let Some((uncertainty, conf, range_frac)) = self.evaluate_single_sensor_hit(
                    &obs,
                    sensor,
                    tgt,
                    active_emcon_scale,
                    radar_jam_scale,
                    sim_time_sec,
                    &mut ignored_missing,
                )? {
                    local_contacts
                        .entry(tgt_eid)
                        .or_insert_with(FusedContact::new)
                        .push_hit(observer_entity_id, sensor.domain(), conf, uncertainty, range_frac);
                }
            }
        }

        let mut out = Vec::with_capacity(local_contacts.len());
        for (tgt_eid, fused) in local_contacts {
            let Some(Some(tgt)) = target_cache.get(&tgt_eid) else {
                continue;
            };
            let uncertainty = fused.best_zone.unwrap_or_else(|| {
                ImpactZone::new_canonical(tgt.transform.pos_ecef(), 100.0, 100.0, 0.0)
            });
            let mut confidence =
                canonicalize_f32((1.0 - fused.sum_log_miss).clamp(0.0, 0.98) as f32);
            let has_non_em_confirm = fused.min_eo_range_frac.is_some_and(|frac| frac <= 0.60);
            let (spoofed_function_code, decoy_unmasked) = match &tgt.decoy {
                Some((_, _, spoof_fn)) if !has_non_em_confirm => {
                    confidence = canonicalize_f32(confidence.min(0.65));
                    (Some(spoof_fn.clone()), false)
                }
                Some(_) => (None, true),
                None => (None, false),
            };
            let salted_tid =
                derive_salted_onboard_track_id(track_id_salt, observer_entity_id, tgt_eid);
            out.push(ProjectedTrackObservation {
                track_or_entity_id: salted_tid,
                info_kind: InfoKind::Observed,
                first_observed_tick: tick,
                last_observed_tick: tick,
                confidence,
                est_transform: tgt.transform,
                est_vel_ecef: tgt.vel_ecef,
                pos_uncertainty: uncertainty,
                apparent_rcs_m2: canonicalize_f32(tgt.effective_rcs),
                apparent_em_emission: canonicalize_f32(tgt.effective_em),
                spoofed_function_code,
                decoy_unmasked,
                detected_modalities: fused.modalities,
            });
        }
        // Sort by opaque salted track ID so array ordering never leaks ascending truth EntityIds.
        out.sort_by_key(|o| o.track_or_entity_id);
        Ok(out)
    }

    /// Execute Stage 5 multi-modal sensing, Stealth/EMCON signature modulation, LOS raymarching,
    /// and per-faction `TrackTable` updates in strictly ascending `EntityId` / `FactionId` order.
    pub(crate) fn evaluate_stage_5_sensors_and_tracks(
        &mut self,
        tick: u64,
    ) -> Result<Stage5Outcome, KernelError> {
        let sim_time_sec = (tick as f64) * self.clock.fixed_dt_sec();
        let mut missing_dem_tiles = BTreeSet::new();
        let mut snapshots = Vec::new();
        let mut eid_to_snap_idx = BTreeMap::new();

        // 1. Collect authoritative physical signatures & active emitter states (ascending EntityId).
        for (&entity_id, &handle) in &self.ordered_entities {
            if let Some(snap) = self.build_spatial_target_snapshot(
                entity_id,
                handle,
                sim_time_sec,
                &mut missing_dem_tiles,
            )? {
                let snap_idx = snapshots.len();
                eid_to_snap_idx.insert(entity_id, snap_idx);
                snapshots.push(snap);
            }
        }

        // 2. Run multi-modal detection queries keyed deterministically by `(FactionId, target_eid)`.
        let mut faction_contacts: BTreeMap<FactionId, BTreeMap<EntityId, FusedContact>> =
            BTreeMap::new();

        for obs in &snapshots {
            if !obs.can_upload_to_faction || !obs.sensor_power_intact || obs.sensors.is_empty() {
                continue;
            }
            let obs_pos = obs.transform.pos_ecef();

            for sensor in &obs.sensors {
                if (sensor.active_emitter() || sensor.domain() == SensorDomain::ActiveRadar)
                    && matches!(obs.emcon_level, EmconLevel::Alpha | EmconLevel::Bravo)
                {
                    continue;
                }
                if matches!(
                    sensor.domain(),
                    SensorDomain::ActiveRadar | SensorDomain::PassiveEsm
                ) && obs.is_strictly_underwater
                {
                    continue;
                }

                let active_emcon_scale =
                    if sensor.active_emitter() && obs.emcon_level == EmconLevel::Charlie {
                        0.70_f64
                    } else {
                        1.0_f64
                    };
                let radar_jam_scale = if sensor.domain() == SensorDomain::ActiveRadar {
                    (1.0 - 0.5 * (obs.obs_jamming as f64)).clamp(0.15, 1.0)
                } else {
                    1.0_f64
                };

                let search_sphere = BoundingSphereEcef::try_new(
                    obs.zone,
                    obs_pos,
                    sensor.max_range_m() as f64,
                )?;
                let candidates = self.spatial_index.query_sphere(&search_sphere);

                for tgt_eid in candidates {
                    let Some(&tgt_idx) = eid_to_snap_idx.get(&tgt_eid) else {
                        continue;
                    };
                    let tgt = &snapshots[tgt_idx];
                    if let Some((uncertainty, conf, range_frac)) = self.evaluate_single_sensor_hit(
                        obs,
                        sensor,
                        tgt,
                        active_emcon_scale,
                        radar_jam_scale,
                        sim_time_sec,
                        &mut missing_dem_tiles,
                    )? {
                        faction_contacts
                            .entry(obs.faction_id)
                            .or_default()
                            .entry(tgt.entity_id)
                            .or_insert_with(FusedContact::new)
                            .push_hit(
                                obs.entity_id,
                                sensor.domain(),
                                conf,
                                uncertainty,
                                range_frac,
                            );
                    }
                }
            }
        }

        // 3. Commit updates, Historical transitions, and TrackDrops strictly ordered by FactionId.
        let mut all_factions: BTreeSet<FactionId> = self.track_tables.keys().copied().collect();
        all_factions.extend(faction_contacts.keys().copied());

        let mut events = Vec::new();
        for faction_id in all_factions {
            let table = self
                .track_tables
                .entry(faction_id)
                .or_insert_with(|| TrackTable::new(faction_id));
            let contacts = faction_contacts.remove(&faction_id).unwrap_or_default();

            // 3a. Process missed / unobserved tracks strictly ordered by existing track_id.
            let stale_ids: Vec<u64> = table
                .tracks
                .iter()
                .filter_map(|(&tid, r)| {
                    if !contacts.contains_key(&r.truth_entity_id) {
                        Some(tid)
                    } else {
                        None
                    }
                })
                .collect();

            for tid in stale_ids {
                let mut should_drop = false;
                if let Some(rec) = table.tracks.get_mut(&tid) {
                    let missed = tick.saturating_sub(rec.last_observed_tick);
                    rec.observing_sensors.clear();
                    rec.detected_modalities.clear();
                    if missed >= TRACK_PRUNE_AFTER_TICKS {
                        should_drop = true;
                    } else if missed >= TRACK_HISTORICAL_AFTER_TICKS
                        && rec.classification != InfoKind::Historical
                    {
                        rec.classification = InfoKind::Historical;
                        rec.confidence = canonicalize_f32((rec.confidence * 0.85).max(0.10));
                        events.push((
                            SyncTier::Tactical,
                            EventSourceKind::Rule,
                            FactPayload::TrackHistorical {
                                observer_faction: faction_id,
                                track_id: tid,
                                last_observed_tick: rec.last_observed_tick,
                            },
                        ));
                    }
                }
                if should_drop {
                    if let Some(removed) = table.tracks.remove(&tid) {
                        table.entity_to_track_id.remove(&removed.truth_entity_id);
                        events.push((
                            SyncTier::Tactical,
                            EventSourceKind::Rule,
                            FactPayload::TrackDropped {
                                observer_faction: faction_id,
                                track_id: tid,
                            },
                        ));
                    }
                }
            }

            // 3b. Process active detections strictly ordered by truth EntityId.
            for (tgt_eid, fused) in contacts {
                let tgt = &snapshots[eid_to_snap_idx[&tgt_eid]];
                let mut uncertainty = fused.best_zone.unwrap_or_else(|| {
                    ImpactZone::new_canonical(tgt.transform.pos_ecef(), 100.0, 100.0, 0.0)
                });
                if fused.observing_sensors.len() >= 2 {
                    // Cross-bearing multi-sensor triangulation tightens error ellipse.
                    uncertainty = ImpactZone::new_canonical(
                        uncertainty.center_ecef,
                        (uncertainty.semi_major_m * 0.55).max(3.0),
                        (uncertainty.semi_minor_m * 0.55).max(2.0),
                        uncertainty.orientation_rad,
                    );
                }

                let mut confidence = canonicalize_f32((1.0 - fused.sum_log_miss).clamp(0.0, 0.98) as f32);
                let has_non_em_confirm = fused
                    .min_eo_range_frac
                    .is_some_and(|frac| frac <= 0.60);
                let (spoofed_function_code, decoy_unmasked_now) = match &tgt.decoy {
                    Some((_, _, spoof_fn)) if !has_non_em_confirm => {
                        confidence = canonicalize_f32(confidence.min(0.65));
                        (Some(spoof_fn.clone()), false)
                    }
                    Some(_) => (None, true),
                    None => (None, false),
                };

                if let Some(&existing_tid) = table.entity_to_track_id.get(&tgt_eid) {
                    if let Some(rec) = table.tracks.get_mut(&existing_tid) {
                        let was_historical = rec.classification == InfoKind::Historical;
                        let was_unmasked = rec.decoy_unmasked;
                        rec.classification = InfoKind::Observed;
                        rec.last_observed_tick = tick;
                        rec.confidence = confidence;
                        rec.est_transform = tgt.transform;
                        rec.est_vel_ecef = tgt.vel_ecef;
                        rec.pos_uncertainty = uncertainty;
                        rec.apparent_rcs_m2 = canonicalize_f32(tgt.effective_rcs);
                        rec.apparent_em_emission = canonicalize_f32(tgt.effective_em);
                        rec.spoofed_function_code = spoofed_function_code;
                        rec.decoy_unmasked = decoy_unmasked_now || was_unmasked;
                        if rec.decoy_unmasked {
                            rec.spoofed_function_code = None;
                        }
                        rec.detected_modalities = fused.modalities;
                        rec.observing_sensors = fused.observing_sensors;

                        if was_historical {
                            events.push((
                                SyncTier::Tactical,
                                EventSourceKind::Rule,
                                FactPayload::TrackDetected {
                                    observer_faction: faction_id,
                                    track_id: existing_tid,
                                    classification: InfoKind::Observed,
                                    confidence_milli: (confidence * 1000.0).round() as u16,
                                },
                            ));
                        }
                        if !was_unmasked && rec.decoy_unmasked {
                            events.push((
                                SyncTier::Tactical,
                                EventSourceKind::Rule,
                                FactPayload::TrackDecoyUnmasked {
                                    observer_faction: faction_id,
                                    track_id: existing_tid,
                                },
                            ));
                        }
                    }
                } else {
                    let track_id = table.next_track_id;
                    table.next_track_id = track_id
                        .checked_add(1)
                        .ok_or(KernelError::TrackIdExhausted)?;
                    table.entity_to_track_id.insert(tgt_eid, track_id);
                    table.tracks.insert(
                        track_id,
                        TrackRecord {
                            track_id,
                            truth_entity_id: tgt_eid,
                            classification: InfoKind::Observed,
                            first_observed_tick: tick,
                            last_observed_tick: tick,
                            confidence,
                            est_transform: tgt.transform,
                            est_vel_ecef: tgt.vel_ecef,
                            pos_uncertainty: uncertainty,
                            apparent_rcs_m2: canonicalize_f32(tgt.effective_rcs),
                            apparent_em_emission: canonicalize_f32(tgt.effective_em),
                            spoofed_function_code,
                            decoy_unmasked: decoy_unmasked_now,
                            detected_modalities: fused.modalities,
                            observing_sensors: fused.observing_sensors,
                        },
                    );
                    events.push((
                        SyncTier::Tactical,
                        EventSourceKind::Rule,
                        FactPayload::TrackDetected {
                            observer_faction: faction_id,
                            track_id,
                            classification: InfoKind::Observed,
                            confidence_milli: (confidence * 1000.0).round() as u16,
                        },
                    ));
                }
            }
        }

        Ok(Stage5Outcome {
            missing_dem_tiles,
            events,
        })
    }
}
