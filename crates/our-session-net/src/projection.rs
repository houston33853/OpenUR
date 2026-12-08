//! Anti-leakage hierarchical observation projection (`SyncTier` × `PermissionMask` × `focus_region`
//! × `TrackTable` isolation, `DOMAIN_AND_DATA_MODEL.md §3.4`, `ROADMAP.md §1.3b`, Step `1.3b.2`).
//!
//! Enforces `AC-027` & the "Four Kinds of Invisible":
//! 1. **Permission Gating**: Clients lacking `PermissionMask::OBSERVATION` receive zero state/events.
//! 2. **Geometric / Sensor Occlusion**: Non-owned entities appear ONLY via `TrackTable` contacts
//!    (already gated by Stage 5 DEM LOS, Stealth/EMCON, and comms upload); raw enemy ECS entities
//!    are NEVER serialized into downlink streams or datagrams.
//! 3. **Environmental Attenuation**: Preserved via `TrackRecord.confidence` and `pos_uncertainty`.
//! 4. **Information Uncertainty**: Enemy contacts are projected strictly with per-faction `track_id`,
//!    `InfoKind::Observed | Historical`, `ImpactZone` error ellipse, empty `asset_template_hash`,
//!    and masked internal health/comms/control fields.

use core::f64::consts::TAU;
use std::collections::{BTreeMap, BTreeSet};

use glam::DVec3;

use our_schema::{
    Affiliation, BattleDimension, EchelonLevel, FactionId, PostureState, ProvenanceKind,
};
use our_sim_kernel::{
    ActiveControlMode, CommsRuntimeComponent, ControlSlotSet, EffectorSlotSet, EmbarkedInComponent,
    FactEvent, FactPayload, IdentityComponent, ImpactZone, InfoKind, IntegrityComponent,
    KinematicsStateComponent, LinkState, PostureComponent, ProjectedTrackObservation,
    SensorMountSet, SimWorld, SyncTier, TransformComponent, TRACK_HISTORICAL_AFTER_TICKS,
};
use our_spatial::{
    body_forward_enu_xy, canonicalize_f32, union_coverages_to_ecef, BoundingSphereEcef,
    CoveragePrimitive2d, EcefPos, EntityId, SpaceZoneId, TransformEcef,
    DEFAULT_COVERAGE_ARC_SEGMENTS,
};

use crate::state_frame::{
    ClusterMotionRecord, StateFrame, UnitMotionRecord, WireControlMode, WireEchelonLevel,
    WireInfoKind, WireLinkState, MAX_RECORDS_PER_FRAME,
};
use crate::wire::{
    affiliation_to_pb, battle_dimension_to_pb, control_mode_to_pb, echelon_to_pb, impact_zone_to_pb,
    info_kind_to_pb, link_state_to_pb, pb, posture_to_pb, provenance_to_pb, transform_to_pb,
    ClientSessionRole, PermissionMask,
};

/// Authenticated subscriber context passed to projection & event-filtering gateways (`1.4b.0`).
#[derive(Debug, Clone, Copy)]
pub struct ClientViewerContext {
    pub session_id: u64,
    pub faction_id: FactionId,
    pub permissions: PermissionMask,
    pub role: ClientSessionRole,
    pub last_onboard_entity: Option<EntityId>,
}

/// Per-client subscription state updated via `SubscriptionUpdate` (`proto/our_protocol.proto`).
#[derive(Debug, Clone, PartialEq)]
pub struct ClientSubscription {
    pub max_tier: SyncTier,
    pub focus_region: Option<BoundingSphereEcef>,
    pub visible_layer_ids: Vec<String>,
    pub enable_coverage_merge: bool,
}

impl Default for ClientSubscription {
    fn default() -> Self {
        Self {
            max_tier: SyncTier::Unit,
            focus_region: None,
            visible_layer_ids: Vec::new(),
            enable_coverage_merge: false,
        }
    }
}

/// Spatial unit projection entry pairing a `UnitMotionRecord` with its rich `pb::ObservedEntity`
/// and spatial filter coordinates (`zone`, `pos_ecef`).
#[derive(Debug, Clone)]
pub struct ProjectedUnitEntry {
    pub zone: SpaceZoneId,
    pub pos_ecef: EcefPos,
    pub motion: UnitMotionRecord,
    pub observed: pb::ObservedEntity,
}

/// Spatial cluster projection entry for `SyncTier::Strategic` / `Operational`.
#[derive(Debug, Clone)]
pub struct ProjectedClusterEntry {
    pub zone: SpaceZoneId,
    pub centroid_ecef: EcefPos,
    pub motion: ClusterMotionRecord,
}

/// Raw lightweight coverage source captured inside `S_SIM` (heavy boolean union runs in `S_NET`).
#[derive(Debug, Clone)]
pub struct CoverageSourceEntry {
    pub zone: SpaceZoneId,
    pub layer_id: String,
    pub channel_id: String,
    pub primitive: CoveragePrimitive2d,
}

/// Pure, lock-free snapshot of one simulation tick's per-faction projections emitted by `S_SIM`.
#[derive(Debug, Clone)]
pub struct TickProjectionData {
    pub current_tick: u64,
    pub entity_factions: BTreeMap<EntityId, FactionId>,
    pub entity_uplink_active: BTreeMap<EntityId, bool>,
    pub own_units_truth_by_faction: BTreeMap<FactionId, Vec<ProjectedUnitEntry>>,
    pub own_units_c2_by_faction: BTreeMap<FactionId, Vec<ProjectedUnitEntry>>,
    pub track_contacts_by_faction: BTreeMap<FactionId, Vec<ProjectedUnitEntry>>,
    pub clusters_truth_by_faction: BTreeMap<FactionId, Vec<ProjectedClusterEntry>>,
    pub clusters_c2_by_faction: BTreeMap<FactionId, Vec<ProjectedClusterEntry>>,
    pub coverage_sources_truth_by_faction: BTreeMap<FactionId, Vec<CoverageSourceEntry>>,
    pub coverage_sources_c2_by_faction: BTreeMap<FactionId, Vec<CoverageSourceEntry>>,
    /// Active external `OnboardAI` edge bindings (`holder_session_id -> bound_entity_id`).
    pub onboard_active_sessions: BTreeMap<u64, EntityId>,
    /// Most-recent `OnboardAI` session -> entity mapping (delivers terminal lease release/fallback event).
    pub onboard_last_bound_by_session: BTreeMap<u64, EntityId>,
    /// Own-platform onboard INS state (`perceived_pos_ecef` + live health/comms/mode) for bound platforms.
    pub onboard_own_unit_by_entity: BTreeMap<EntityId, ProjectedUnitEntry>,
    /// Local onboard sensor contacts (salted opaque `track_id`s, active even under `LinkState::Lost`).
    pub onboard_local_contacts_by_entity: BTreeMap<EntityId, Vec<ProjectedUnitEntry>>,
    /// Local onboard sensor/effector coverage footprints per bound platform.
    pub onboard_coverage_by_entity: BTreeMap<EntityId, Vec<CoverageSourceEntry>>,
}

#[inline]
const fn wire_info_from_kernel(k: InfoKind) -> WireInfoKind {
    match k {
        InfoKind::Actual => WireInfoKind::Actual,
        InfoKind::Observed => WireInfoKind::Observed,
        InfoKind::Reported => WireInfoKind::Reported,
        InfoKind::Estimated => WireInfoKind::Estimated,
        InfoKind::Historical => WireInfoKind::Historical,
        InfoKind::Annotation => WireInfoKind::Annotation,
    }
}

impl TickProjectionData {
    /// Extract canonical faction-isolated projections from authoritative `SimWorld` inside `S_SIM`.
    pub fn capture(world: &SimWorld) -> Self {
        Self::capture_with_onboard_salt(world, &[0u8; 32], BTreeMap::new())
    }

    /// Extract faction-isolated C2 projections plus local-only onboard slices for any active
    /// `OnboardAI` edge-compute sessions (`REQUIREMENTS.md §5.1` + `AC-027`, Step `1.4b.0`).
    pub fn capture_with_onboard_salt(
        world: &SimWorld,
        onboard_track_salt: &[u8; 32],
        mut onboard_last_bound_by_session: BTreeMap<u64, EntityId>,
    ) -> Self {
        let current_tick = world.clock().current_tick();
        let mut entity_factions = BTreeMap::new();
        let mut entity_uplink_active = BTreeMap::new();
        let mut own_units_truth_by_faction: BTreeMap<FactionId, Vec<ProjectedUnitEntry>> =
            BTreeMap::new();
        let mut own_units_c2_by_faction: BTreeMap<FactionId, Vec<ProjectedUnitEntry>> =
            BTreeMap::new();
        let mut coverage_sources_truth_by_faction: BTreeMap<FactionId, Vec<CoverageSourceEntry>> =
            BTreeMap::new();
        let mut coverage_sources_c2_by_faction: BTreeMap<FactionId, Vec<CoverageSourceEntry>> =
            BTreeMap::new();
        let mut onboard_active_sessions: BTreeMap<u64, EntityId> = BTreeMap::new();
        let mut onboard_entities: BTreeSet<EntityId> = BTreeSet::new();
        let mut onboard_own_unit_by_entity: BTreeMap<EntityId, ProjectedUnitEntry> = BTreeMap::new();
        let mut onboard_local_contacts_by_entity: BTreeMap<EntityId, Vec<ProjectedUnitEntry>> =
            BTreeMap::new();
        let mut onboard_coverage_by_entity: BTreeMap<EntityId, Vec<CoverageSourceEntry>> =
            BTreeMap::new();

        for entity_id in world.entity_ids() {
            if let Some(handle) = world.ecs_handle(entity_id) {
                if let Ok(slots) = world.ecs().get::<&ControlSlotSet>(handle) {
                    for slot in slots.slots.values() {
                        if let Some(ob_lease) = slot.onboard_ai_lease {
                            onboard_active_sessions.insert(ob_lease.holder_session_id, entity_id);
                            onboard_last_bound_by_session
                                .insert(ob_lease.holder_session_id, entity_id);
                            onboard_entities.insert(entity_id);
                        }
                    }
                }
            }
        }

        for entity_id in world.entity_ids() {
            let Some(handle) = world.ecs_handle(entity_id) else {
                continue;
            };
            let Ok(id) = world.ecs().get::<&IdentityComponent>(handle) else {
                continue;
            };
            entity_factions.insert(entity_id, id.faction_id);
            let uplink_active = world.is_entity_c2_uplink_active(entity_id);
            entity_uplink_active.insert(entity_id, uplink_active);

            let embarked_in_parent = world
                .ecs()
                .get::<&EmbarkedInComponent>(handle)
                .ok()
                .map_or(0, |e| e.parent_entity_id);
            let Ok(tf) = world.ecs().get::<&TransformComponent>(handle) else {
                continue;
            };

            let vel_f64 = world
                .ecs()
                .get::<&KinematicsStateComponent>(handle)
                .map(|k| {
                    let v = k.kinematics.vel_ecef();
                    [v.x, v.y, v.z]
                })
                .unwrap_or([0.0, 0.0, 0.0]);

            let health_ratio = world
                .ecs()
                .get::<&IntegrityComponent>(handle)
                .map(|i| i.overall_ratio)
                .unwrap_or(1.0);
            let link_state = world
                .ecs()
                .get::<&CommsRuntimeComponent>(handle)
                .ok()
                .map(|c| c.link_state);
            let control_mode = world
                .ecs()
                .get::<&ControlSlotSet>(handle)
                .ok()
                .and_then(|s| {
                    s.slots
                        .values()
                        .find(|slot| slot.drives_kinematics)
                        .or_else(|| s.slots.values().next())
                        .map(|slot| slot.active_mode)
                });
            let posture_kind = world
                .ecs()
                .get::<&PostureComponent>(handle)
                .ok()
                .map(|p| p.posture);

            let tpl_sym = world
                .catalog()
                .get_template_by_hash(&id.template_hash)
                .map(|t| t.presentation_spec().symbol());
            let pack_id = tpl_sym
                .map(|s| s.pack_id.as_str().to_owned())
                .unwrap_or_else(|| "app6_std".to_owned());
            let domain = tpl_sym
                .map(|s| battle_dimension_to_pb(s.domain) as i32)
                .unwrap_or(battle_dimension_to_pb(BattleDimension::Air) as i32);
            let echelon = tpl_sym
                .map(|s| echelon_to_pb(s.default_echelon) as i32)
                .unwrap_or(echelon_to_pb(EchelonLevel::Individual) as i32);
            let function_code = tpl_sym
                .map(|s| s.function_code.as_str().to_owned())
                .unwrap_or_else(|| "unit".to_owned());

            let build_own_entry = |info_kind: InfoKind,
                                   obs_tick: u64,
                                   confidence: f32,
                                   rep_tf: TransformEcef,
                                   rep_vel: [f64; 3],
                                   rep_health: f32,
                                   rep_link: Option<LinkState>,
                                   rep_ctrl: Option<ActiveControlMode>,
                                   rep_posture: Option<PostureState>,
                                   rep_embarked: u64,
                                   uncertainty: Option<ImpactZone>|
             -> Option<ProjectedUnitEntry> {
                let sym = pb::SymbolSpec {
                    pack_id: pack_id.clone(),
                    affiliation: affiliation_to_pb(Affiliation::Friendly) as i32,
                    domain,
                    echelon,
                    function_code: function_code.clone(),
                    health_ratio: rep_health,
                    comms_state: rep_link
                        .map(|l| link_state_to_pb(l) as i32)
                        .unwrap_or(pb::LinkState::Unspecified as i32),
                    control_mode: rep_ctrl
                        .map(|m| control_mode_to_pb(m) as i32)
                        .unwrap_or(pb::ActiveControlMode::ControlModeUnspecified as i32),
                    info_certainty: info_kind_to_pb(info_kind) as i32,
                };
                let observed = pb::ObservedEntity {
                    track_or_entity_id: entity_id,
                    info_kind: info_kind_to_pb(info_kind) as i32,
                    provenance: provenance_to_pb(id.provenance) as i32,
                    observed_tick: obs_tick,
                    confidence,
                    est_transform: Some(transform_to_pb(rep_tf)),
                    est_vel_ecef: Some(pb::Vec3F64 {
                        x: rep_vel[0],
                        y: rep_vel[1],
                        z: rep_vel[2],
                    }),
                    pos_uncertainty: uncertainty.map(impact_zone_to_pb),
                    symbol: Some(sym),
                    asset_template_hash: id.template_hash.as_bytes().to_vec(),
                    posture: rep_posture
                        .map(|p| posture_to_pb(p) as i32)
                        .unwrap_or(pb::PostureState::PostureUnspecified as i32),
                    embarked_in_parent: rep_embarked,
                };
                let motion_vel = if rep_embarked != 0 {
                    [0.0, 0.0, 0.0]
                } else {
                    [rep_vel[0] as f32, rep_vel[1] as f32, rep_vel[2] as f32]
                };
                let motion = UnitMotionRecord::try_new(
                    entity_id,
                    rep_tf.pos_ecef(),
                    motion_vel,
                    rep_tf.ori_quat(),
                    rep_health,
                    WireLinkState::from_kernel(rep_link),
                    WireControlMode::from_kernel(rep_ctrl),
                    wire_info_from_kernel(info_kind),
                    rep_tf.space_zone(),
                )
                .ok()?;
                Some(ProjectedUnitEntry {
                    zone: rep_tf.space_zone(),
                    pos_ecef: rep_tf.pos_ecef(),
                    motion,
                    observed,
                })
            };

            if let Some(truth_entry) = build_own_entry(
                InfoKind::Actual,
                current_tick,
                1.0,
                tf.transform,
                vel_f64,
                health_ratio,
                link_state,
                control_mode,
                posture_kind,
                embarked_in_parent,
                None,
            ) {
                own_units_truth_by_faction
                    .entry(id.faction_id)
                    .or_default()
                    .push(truth_entry);
            }

            if onboard_entities.contains(&entity_id) {
                let perceived_pos = world
                    .perceived_pos_ecef(entity_id)
                    .ok()
                    .flatten()
                    .unwrap_or_else(|| tf.transform.pos_ecef());
                let onboard_tf = TransformEcef::try_new(
                    tf.transform.space_zone(),
                    perceived_pos,
                    tf.transform.ori_quat(),
                )
                .unwrap_or(tf.transform);
                if let Some(ob_own) = build_own_entry(
                    InfoKind::Actual,
                    current_tick,
                    1.0,
                    onboard_tf,
                    vel_f64,
                    health_ratio,
                    link_state,
                    control_mode,
                    posture_kind,
                    embarked_in_parent,
                    None,
                ) {
                    onboard_own_unit_by_entity.insert(entity_id, ob_own);
                }
                if let Ok(local_obs) =
                    world.project_onboard_sensor_contacts(entity_id, onboard_track_salt)
                {
                    let mut local_entries = Vec::with_capacity(local_obs.len());
                    for obs in &local_obs {
                        if let Some(entry) = project_track_entry(obs) {
                            local_entries.push(entry);
                        }
                    }
                    onboard_local_contacts_by_entity.insert(entity_id, local_entries);
                }
            }

            if let Some(rep) = world.last_c2_report(entity_id) {
                if let Some(rep_tf) = rep.transform {
                    let age_ticks = current_tick.saturating_sub(rep.reported_tick);
                    let (c2_kind, c2_conf, c2_unc, c2_link) = if uplink_active {
                        let k = if age_ticks == 0 {
                            InfoKind::Actual
                        } else {
                            InfoKind::Reported
                        };
                        (k, 1.0, None, link_state)
                    } else {
                        let k = if age_ticks >= TRACK_HISTORICAL_AFTER_TICKS {
                            InfoKind::Historical
                        } else {
                            InfoKind::Estimated
                        };
                        let conf =
                            canonicalize_f32((0.85 - (age_ticks as f32) * 0.002).clamp(0.20, 0.85));
                        let dt_sec = (age_ticks as f64) * world.clock().fixed_dt_sec();
                        let speed = DVec3::from_array(rep.vel_ecef).length().max(5.0);
                        let radius_m =
                            (50.0 + dt_sec * speed * 0.5).clamp(50.0, 25_000.0) as f32;
                        let unc = ImpactZone::new_canonical(
                            rep_tf.pos_ecef(),
                            radius_m,
                            radius_m,
                            0.0,
                        );
                        (k, conf, Some(unc), Some(LinkState::Lost))
                    };
                    if let Some(c2_entry) = build_own_entry(
                        c2_kind,
                        rep.reported_tick,
                        c2_conf,
                        rep_tf,
                        rep.vel_ecef,
                        rep.overall_ratio,
                        c2_link,
                        rep.control_mode,
                        rep.posture,
                        rep.embarked_in_parent.unwrap_or(0),
                        c2_unc,
                    ) {
                        own_units_c2_by_faction
                            .entry(id.faction_id)
                            .or_default()
                            .push(c2_entry);
                    }
                }
            }

            if embarked_in_parent == 0 && health_ratio > 0.0 {
                let pos = tf.transform.pos_ecef();
                let zone = tf.transform.space_zone();
                let fwd = body_forward_enu_xy(pos, tf.transform.ori_quat()).unwrap_or([0.0, 1.0]);
                let mut entity_covs = Vec::new();

                if let Ok(sensors) = world.ecs().get::<&SensorMountSet>(handle) {
                    for sensor in &sensors.sensors {
                        if let Ok(prim) = CoveragePrimitive2d::try_new(
                            pos,
                            0.0,
                            sensor.max_range_m() as f64,
                            fwd,
                            sensor.fov_rad() as f64,
                        ) {
                            entity_covs.push(CoverageSourceEntry {
                                zone,
                                layer_id: "coverage:sensor".to_owned(),
                                channel_id: "SENSOR".to_owned(),
                                primitive: prim,
                            });
                        }
                    }
                }

                if posture_kind != Some(PostureState::Deploying) {
                    if let Ok(effectors) = world.ecs().get::<&EffectorSlotSet>(handle) {
                        for eff in &effectors.slots {
                            let cov = eff.spec.coverage();
                            if let Ok(prim) = CoveragePrimitive2d::try_new(
                                pos,
                                cov.min_range_m() as f64,
                                cov.max_range_m() as f64,
                                fwd,
                                cov.sector_fov_rad() as f64,
                            ) {
                                for contrib in eff.spec.channels() {
                                    let channel_id = contrib.channel().as_str().to_owned();
                                    let layer_id = format!("coverage:effector:{channel_id}");
                                    entity_covs.push(CoverageSourceEntry {
                                        zone,
                                        layer_id,
                                        channel_id,
                                        primitive: prim,
                                    });
                                }
                            }
                        }
                    }
                }

                if let Ok(comms) = world.ecs().get::<&CommsRuntimeComponent>(handle) {
                    if comms.link_state != LinkState::Lost {
                        let max_range = comms
                            .spec
                            .bearers()
                            .iter()
                            .map(|b| b.max_range_m() as f64)
                            .fold(0.0f64, f64::max);
                        if max_range > 0.0 {
                            if let Ok(prim) =
                                CoveragePrimitive2d::try_new(pos, 0.0, max_range, fwd, TAU)
                            {
                                entity_covs.push(CoverageSourceEntry {
                                    zone,
                                    layer_id: "coverage:comms".to_owned(),
                                    channel_id: "COMMS".to_owned(),
                                    primitive: prim,
                                });
                            }
                        }
                    }
                }

                if !entity_covs.is_empty() {
                    if onboard_entities.contains(&entity_id) {
                        onboard_coverage_by_entity.insert(entity_id, entity_covs.clone());
                    }
                    if uplink_active {
                        coverage_sources_c2_by_faction
                            .entry(id.faction_id)
                            .or_default()
                            .extend(entity_covs.iter().cloned());
                    }
                    coverage_sources_truth_by_faction
                        .entry(id.faction_id)
                        .or_default()
                        .extend(entity_covs);
                }
            }
        }

        // Project strictly isolated per-faction TrackTables (`truth_entity_id` physically stripped).
        let mut track_contacts_by_faction: BTreeMap<FactionId, Vec<ProjectedUnitEntry>> =
            BTreeMap::new();
        for (&faction_id, table) in world.track_tables() {
            let mut entries = Vec::with_capacity(table.tracks.len());
            for obs in table.project_tracks() {
                if let Some(entry) = project_track_entry(&obs) {
                    entries.push(entry);
                }
            }
            if !entries.is_empty() {
                track_contacts_by_faction.insert(faction_id, entries);
            }
        }

        // Compute SSOT organizational clusters per faction for Strategic tier subscribers:
        // - `clusters_truth_by_faction`: live truth for `DIRECTING` seats;
        // - `clusters_c2_by_faction`: aggregated strictly from `last_c2_reports` so `SyncTier::Strategic`
        //   never leaks live motion or unreported damage of disconnected/silent friendly units.
        let mut clusters_truth_by_faction: BTreeMap<FactionId, Vec<ProjectedClusterEntry>> =
            BTreeMap::new();
        let mut clusters_c2_by_faction: BTreeMap<FactionId, Vec<ProjectedClusterEntry>> =
            BTreeMap::new();
        for (&org_id, node) in world.catalog().orgs().nodes() {
            if let Ok(summary) = world.aggregate_org_summary(org_id) {
                if let Some(centroid) = summary.live_centroid_ecef {
                    if let Ok(motion) = ClusterMotionRecord::try_new(
                        org_id,
                        centroid,
                        [0.0, 0.0, 0.0],
                        0.0,
                        summary.alive_count as u32,
                        summary.mean_overall_ratio as f32,
                        WireEchelonLevel::from_schema(node.echelon()),
                        WireInfoKind::Actual,
                    ) {
                        clusters_truth_by_faction
                            .entry(summary.faction_id)
                            .or_default()
                            .push(ProjectedClusterEntry {
                                zone: SpaceZoneId::GLOBAL,
                                centroid_ecef: centroid,
                                motion,
                            });
                    }
                }
            }

            if let Ok(members) = world.catalog().orgs().collect_subtree_members(org_id) {
                let mut member_count = 0u32;
                let mut alive_count = 0u32;
                let mut ratio_sum = 0.0f64;
                let mut pos_sum = DVec3::ZERO;
                let mut pos_count = 0u32;
                let mut any_stale = false;
                for eid in members {
                    let Some(rep) = world.last_c2_report(eid) else {
                        continue;
                    };
                    if rep.faction_id != node.faction_id() {
                        continue;
                    }
                    member_count += 1;
                    if rep.overall_ratio > 0.0 {
                        alive_count += 1;
                    }
                    ratio_sum += rep.overall_ratio as f64;
                    if !entity_uplink_active.get(&eid).copied().unwrap_or(false)
                        || rep.reported_tick < current_tick
                    {
                        any_stale = true;
                    }
                    if rep.overall_ratio > 0.0 && rep.embarked_in_parent.is_none() {
                        if let Some(tf) = rep.transform {
                            if tf.space_zone() == SpaceZoneId::GLOBAL {
                                pos_sum += tf.pos_ecef().as_dvec3();
                                pos_count += 1;
                            }
                        }
                    }
                }
                if pos_count > 0 && member_count > 0 {
                    let avg = pos_sum / (pos_count as f64);
                    if let Ok(centroid) = EcefPos::try_new(avg.x, avg.y, avg.z) {
                        let mean_ratio = (ratio_sum / (member_count as f64)) as f32;
                        let wire_info = if any_stale {
                            WireInfoKind::Estimated
                        } else {
                            WireInfoKind::Actual
                        };
                        if let Ok(motion) = ClusterMotionRecord::try_new(
                            org_id,
                            centroid,
                            [0.0, 0.0, 0.0],
                            0.0,
                            alive_count,
                            mean_ratio,
                            WireEchelonLevel::from_schema(node.echelon()),
                            wire_info,
                        ) {
                            clusters_c2_by_faction
                                .entry(node.faction_id())
                                .or_default()
                                .push(ProjectedClusterEntry {
                                    zone: SpaceZoneId::GLOBAL,
                                    centroid_ecef: centroid,
                                    motion,
                                });
                        }
                    }
                }
            }
        }

        Self {
            current_tick,
            entity_factions,
            entity_uplink_active,
            own_units_truth_by_faction,
            own_units_c2_by_faction,
            track_contacts_by_faction,
            clusters_truth_by_faction,
            clusters_c2_by_faction,
            coverage_sources_truth_by_faction,
            coverage_sources_c2_by_faction,
            onboard_active_sessions,
            onboard_last_bound_by_session,
            onboard_own_unit_by_entity,
            onboard_local_contacts_by_entity,
            onboard_coverage_by_entity,
        }
    }
}

fn project_track_entry(obs: &ProjectedTrackObservation) -> Option<ProjectedUnitEntry> {
    let motion = UnitMotionRecord::from_projected_track(obs).ok()?;
    let affiliation = if obs.confidence >= 0.60 {
        Affiliation::Hostile
    } else {
        Affiliation::Unknown
    };
    let function_code = obs
        .spoofed_function_code
        .as_ref()
        .map(|id| id.as_str().to_owned())
        .unwrap_or_else(|| "unknown".to_owned());

    let symbol = pb::SymbolSpec {
        pack_id: "app6_std".to_owned(),
        affiliation: affiliation_to_pb(affiliation) as i32,
        domain: pb::BattleDimension::DomainUnspecified as i32,
        echelon: pb::EchelonLevel::EchelonUnspecified as i32,
        function_code,
        health_ratio: 0.0,
        comms_state: pb::LinkState::Unspecified as i32,
        control_mode: pb::ActiveControlMode::ControlModeUnspecified as i32,
        info_certainty: info_kind_to_pb(obs.info_kind) as i32,
    };

    let observed = pb::ObservedEntity {
        track_or_entity_id: obs.track_or_entity_id,
        info_kind: info_kind_to_pb(obs.info_kind) as i32,
        provenance: provenance_to_pb(ProvenanceKind::ModelPredicted) as i32,
        observed_tick: obs.last_observed_tick,
        confidence: obs.confidence,
        est_transform: Some(transform_to_pb(obs.est_transform)),
        est_vel_ecef: Some(pb::Vec3F64 {
            x: obs.est_vel_ecef[0],
            y: obs.est_vel_ecef[1],
            z: obs.est_vel_ecef[2],
        }),
        pos_uncertainty: Some(impact_zone_to_pb(obs.pos_uncertainty)),
        symbol: Some(symbol),
        asset_template_hash: Vec::new(),
        posture: pb::PostureState::PostureUnspecified as i32,
        embarked_in_parent: 0,
    };

    Some(ProjectedUnitEntry {
        zone: obs.est_transform.space_zone(),
        pos_ecef: obs.est_transform.pos_ecef(),
        motion,
        observed,
    })
}

#[inline]
fn within_focus(sub: &ClientSubscription, zone: SpaceZoneId, pos: EcefPos) -> bool {
    match &sub.focus_region {
        Some(sphere) => sphere.contains(zone, pos),
        None => true,
    }
}

/// Filter an authoritative [`FactEvent`] against the subscriber's `ClientViewerContext`,
/// `ClientSessionRole`, `FactionId`, and entity C2 uplink state (`AC-027` + `1.4a.0b` + `1.4b.0`).
pub fn filter_fact_event_for_client(
    ev: &FactEvent,
    viewer: ClientViewerContext,
    data: &TickProjectionData,
) -> bool {
    // Front-line `OnboardAi` edge sessions NEVER receive theater-wide C2 events or other units'
    // telemetry; they observe ONLY their own bound platform's onboard events (even under `LinkState::Lost`).
    if viewer.role == ClientSessionRole::OnboardAi {
        let active_bound = data.onboard_active_sessions.get(&viewer.session_id).copied();
        let is_active_bound = |eid: EntityId| active_bound == Some(eid);
        return match &ev.payload {
            FactPayload::CommandRejected {
                source_entity_id, ..
            } => *source_entity_id == viewer.session_id,
            FactPayload::ControlLeaseAcquired {
                entity_id,
                holder_session_id,
                ..
            } => *holder_session_id == viewer.session_id || is_active_bound(*entity_id),
            FactPayload::ControlLeaseReleased { entity_id, .. }
            | FactPayload::ControlLeaseFallback { entity_id, .. } => {
                is_active_bound(*entity_id) || viewer.last_onboard_entity == Some(*entity_id)
            }
            FactPayload::CommsLinkChanged { entity_id, .. }
            | FactPayload::LocalControlModeChanged { entity_id, .. }
            | FactPayload::VisualMatchingChanged { entity_id, .. }
            | FactPayload::GnssLockChanged { entity_id, .. }
            | FactPayload::PostureChanged { entity_id, .. }
            | FactPayload::DeclarativeRuleTriggered { entity_id, .. }
            | FactPayload::MissionOrderAssigned { entity_id, .. }
            | FactPayload::DeployCompleted { entity_id, .. }
            | FactPayload::EntityDespawned { entity_id, .. } => is_active_bound(*entity_id),
            FactPayload::MotionIntentApplied {
                target_entity_id, ..
            }
            | FactPayload::EmconLevelSet {
                target_entity_id, ..
            }
            | FactPayload::EntityDamaged {
                target_entity_id, ..
            } => is_active_bound(*target_entity_id),
            FactPayload::EffectorTriggered {
                shooter_entity_id, ..
            } => is_active_bound(*shooter_entity_id),
            FactPayload::ChildLaunched {
                carrier_entity_id,
                child_entity_id,
            }
            | FactPayload::ChildRecovered {
                carrier_entity_id,
                child_entity_id,
            } => is_active_bound(*carrier_entity_id) || is_active_bound(*child_entity_id),
            _ => false,
        };
    }

    let is_director = viewer.role == ClientSessionRole::HumanRemote
        && viewer.permissions.contains(PermissionMask::DIRECTING);
    let is_own_entity = |eid: EntityId| -> bool {
        data.entity_factions.get(&eid).copied() == Some(viewer.faction_id)
    };
    let can_receive_unit_telemetry = |eid: EntityId| -> bool {
        is_own_entity(eid) && data.entity_uplink_active.get(&eid).copied().unwrap_or(false)
    };

    match &ev.payload {
        FactPayload::CommandRejected {
            source_entity_id, ..
        } => *source_entity_id == viewer.session_id,

        FactPayload::CommandDispatched {
            target_entity_id, ..
        }
        | FactPayload::CommandDeliveryFailed {
            target_entity_id, ..
        } => is_director || is_own_entity(*target_entity_id),

        FactPayload::EntitySpawned { faction_id, .. }
        | FactPayload::EntityDespawned { faction_id, .. } => {
            is_director || *faction_id == viewer.faction_id
        }

        FactPayload::TrackDetected {
            observer_faction, ..
        }
        | FactPayload::TrackHistorical {
            observer_faction, ..
        }
        | FactPayload::TrackDecoyUnmasked {
            observer_faction, ..
        }
        | FactPayload::TrackDropped {
            observer_faction, ..
        } => is_director || *observer_faction == viewer.faction_id,

        // Rear-C2 observable link & lease events are always delivered to own faction:
        FactPayload::CommsLinkChanged { entity_id, .. }
        | FactPayload::ControlLeaseAcquired { entity_id, .. }
        | FactPayload::ControlLeaseReleased { entity_id, .. }
        | FactPayload::ControlLeaseFallback { entity_id, .. } => {
            is_director || is_own_entity(*entity_id)
        }

        // Front-line entity telemetry & combat feedback require active C2 uplink for non-Directors:
        FactPayload::MotionIntentApplied {
            target_entity_id, ..
        }
        | FactPayload::EmconLevelSet {
            target_entity_id, ..
        } => is_director || can_receive_unit_telemetry(*target_entity_id),

        FactPayload::LocalControlModeChanged { entity_id, .. }
        | FactPayload::VisualMatchingChanged { entity_id, .. }
        | FactPayload::GnssLockChanged { entity_id, .. }
        | FactPayload::PostureChanged { entity_id, .. }
        | FactPayload::DeclarativeRuleTriggered { entity_id, .. }
        | FactPayload::TdlMembershipsUpdated { entity_id, .. }
        | FactPayload::MissionOrderAssigned { entity_id, .. }
        | FactPayload::DeployCompleted { entity_id, .. } => {
            is_director || can_receive_unit_telemetry(*entity_id)
        }

        FactPayload::EffectorTriggered {
            shooter_entity_id, ..
        } => is_director || can_receive_unit_telemetry(*shooter_entity_id),

        FactPayload::TrajectoryImpacted {
            source_entity_id, ..
        } => is_director || can_receive_unit_telemetry(*source_entity_id),

        FactPayload::EntityDamaged {
            target_entity_id, ..
        } => is_director || can_receive_unit_telemetry(*target_entity_id),

        FactPayload::TargetDesignated {
            sensor_entity_id, ..
        } => is_director || can_receive_unit_telemetry(*sensor_entity_id),

        FactPayload::ChildLaunched {
            carrier_entity_id, ..
        }
        | FactPayload::ChildRecovered {
            carrier_entity_id, ..
        } => is_director || can_receive_unit_telemetry(*carrier_entity_id),

        FactPayload::IhlAuditAlert {
            source_entity_id,
            target_entity_id,
            ..
        } => {
            is_director
                || can_receive_unit_telemetry(*source_entity_id)
                || can_receive_unit_telemetry(*target_entity_id)
        }

        FactPayload::EffectVolumeExpired { .. } | FactPayload::DirectorAudit { .. } => is_director,

        FactPayload::GnssDenialZoneUpdated { .. } | FactPayload::MissingDemTile { .. } => true,
    }
}

/// Build a leak-safe [`pb::ObservedSnapshotBatch`] scoped to `viewer` and `subscription`.
pub fn build_observed_snapshot_batch_for_client(
    data: &TickProjectionData,
    viewer: ClientViewerContext,
    sub: &ClientSubscription,
    is_replay_frame: bool,
) -> Option<pb::ObservedSnapshotBatch> {
    if viewer.role == ClientSessionRole::OnboardAi {
        let bound_eid = data.onboard_active_sessions.get(&viewer.session_id).copied()?;
        let mut entities = Vec::new();
        if let Some(own) = data.onboard_own_unit_by_entity.get(&bound_eid) {
            if within_focus(sub, own.zone, own.pos_ecef) {
                entities.push(own.observed.clone());
            }
        }
        if let Some(local_tracks) = data.onboard_local_contacts_by_entity.get(&bound_eid) {
            for entry in local_tracks {
                if within_focus(sub, entry.zone, entry.pos_ecef) {
                    entities.push(entry.observed.clone());
                }
            }
        }
        if entities.is_empty() {
            return None;
        }
        return Some(pb::ObservedSnapshotBatch {
            server_tick: data.current_tick,
            is_replay_frame,
            entities,
        });
    }

    let is_director = viewer.role == ClientSessionRole::HumanRemote
        && viewer.permissions.contains(PermissionMask::DIRECTING);
    let own_map = if is_director {
        &data.own_units_truth_by_faction
    } else {
        &data.own_units_c2_by_faction
    };
    let mut entities = Vec::new();
    if let Some(own) = own_map.get(&viewer.faction_id) {
        for entry in own {
            if within_focus(sub, entry.zone, entry.pos_ecef) {
                entities.push(entry.observed.clone());
            }
        }
    }
    if let Some(tracks) = data.track_contacts_by_faction.get(&viewer.faction_id) {
        for entry in tracks {
            if within_focus(sub, entry.zone, entry.pos_ecef) {
                entities.push(entry.observed.clone());
            }
        }
    }
    if entities.is_empty() {
        return None;
    }
    Some(pb::ObservedSnapshotBatch {
        server_tick: data.current_tick,
        is_replay_frame,
        entities,
    })
}

/// Build leak-safe 56B `StateFrame` datagrams scoped to `viewer` and `subscription`.
pub fn build_state_frames_for_client(
    data: &TickProjectionData,
    viewer: ClientViewerContext,
    sub: &ClientSubscription,
    is_replay_frame: bool,
    frame_seq: &mut u32,
) -> Vec<StateFrame> {
    if viewer.role == ClientSessionRole::OnboardAi {
        let Some(bound_eid) = data.onboard_active_sessions.get(&viewer.session_id).copied() else {
            return Vec::new();
        };
        let mut records = Vec::new();
        if let Some(own) = data.onboard_own_unit_by_entity.get(&bound_eid) {
            if own.observed.embarked_in_parent == 0 && within_focus(sub, own.zone, own.pos_ecef) {
                records.push(own.motion);
            }
        }
        if let Some(local_tracks) = data.onboard_local_contacts_by_entity.get(&bound_eid) {
            for entry in local_tracks {
                if within_focus(sub, entry.zone, entry.pos_ecef) {
                    records.push(entry.motion);
                }
            }
        }
        let mut frames = Vec::new();
        for chunk in records.chunks(MAX_RECORDS_PER_FRAME) {
            let seq = *frame_seq;
            *frame_seq = frame_seq.wrapping_add(1).max(1);
            frames.push(StateFrame::Unit {
                is_replay_frame,
                tick: data.current_tick,
                frame_seq: seq,
                reserved_crc32: 0,
                records: chunk.to_vec(),
            });
        }
        return frames;
    }

    let is_director = viewer.role == ClientSessionRole::HumanRemote
        && viewer.permissions.contains(PermissionMask::DIRECTING);
    let own_map = if is_director {
        &data.own_units_truth_by_faction
    } else {
        &data.own_units_c2_by_faction
    };
    let mut frames = Vec::new();

    if sub.max_tier == SyncTier::Strategic {
        let cluster_map = if is_director {
            &data.clusters_truth_by_faction
        } else {
            &data.clusters_c2_by_faction
        };
        if let Some(clusters) = cluster_map.get(&viewer.faction_id) {
            let filtered: Vec<ClusterMotionRecord> = clusters
                .iter()
                .filter(|c| within_focus(sub, c.zone, c.centroid_ecef))
                .map(|c| c.motion)
                .collect();
            for chunk in filtered.chunks(MAX_RECORDS_PER_FRAME) {
                let seq = *frame_seq;
                *frame_seq = frame_seq.wrapping_add(1).max(1);
                frames.push(StateFrame::Cluster {
                    is_replay_frame,
                    tick: data.current_tick,
                    frame_seq: seq,
                    reserved_crc32: 0,
                    records: chunk.to_vec(),
                });
            }
        }
        return frames;
    }

    let mut records = Vec::new();
    if let Some(own) = own_map.get(&viewer.faction_id) {
        for entry in own {
            let is_live_or_reported = entry.observed.info_kind == (pb::InfoKind::Actual as i32)
                || entry.observed.info_kind == (pb::InfoKind::Reported as i32);
            if is_live_or_reported
                && entry.observed.embarked_in_parent == 0
                && within_focus(sub, entry.zone, entry.pos_ecef)
            {
                records.push(entry.motion);
            }
        }
    }
    if let Some(tracks) = data.track_contacts_by_faction.get(&viewer.faction_id) {
        for entry in tracks {
            if within_focus(sub, entry.zone, entry.pos_ecef) {
                records.push(entry.motion);
            }
        }
    }

    for chunk in records.chunks(MAX_RECORDS_PER_FRAME) {
        let seq = *frame_seq;
        *frame_seq = frame_seq.wrapping_add(1).max(1);
        frames.push(StateFrame::Unit {
            is_replay_frame,
            tick: data.current_tick,
            frame_seq: seq,
            reserved_crc32: 0,
            records: chunk.to_vec(),
        });
    }
    frames
}

/// Merge same-faction, same-layer/channel coverage footprints via `PolygonBooleanUnion` (`S_NET`,
/// `REQUIREMENTS.md §2.6`, `ROADMAP.md §1.3c`, Step `1.3c.1`).
///
/// Never leaks opposing-faction footprints and never alters underlying simulation truth radii.
pub fn build_tactical_graphics_batch_for_client(
    data: &TickProjectionData,
    viewer: ClientViewerContext,
    sub: &ClientSubscription,
) -> Option<pb::TacticalGraphicBatch> {
    if !sub.enable_coverage_merge {
        return None;
    }

    let sources_slice: Option<&[CoverageSourceEntry]> = if viewer.role == ClientSessionRole::OnboardAi
    {
        let bound_eid = data.onboard_active_sessions.get(&viewer.session_id).copied()?;
        data.onboard_coverage_by_entity
            .get(&bound_eid)
            .map(Vec::as_slice)
    } else {
        let is_director = viewer.role == ClientSessionRole::HumanRemote
            && viewer.permissions.contains(PermissionMask::DIRECTING);
        let cov_map = if is_director {
            &data.coverage_sources_truth_by_faction
        } else {
            &data.coverage_sources_c2_by_faction
        };
        cov_map.get(&viewer.faction_id).map(Vec::as_slice)
    };
    let mut grouped: BTreeMap<(&str, &str), Vec<CoveragePrimitive2d>> = BTreeMap::new();
    if let Some(sources) = sources_slice {
        for src in sources {
            let layer_ok = sub.visible_layer_ids.is_empty()
                || sub.visible_layer_ids.iter().any(|id| id == &src.layer_id);
            if !layer_ok {
                continue;
            }
            let focus_ok = match &sub.focus_region {
                Some(sphere) => {
                    if sphere.zone() != src.zone {
                        false
                    } else {
                        let sum_r = sphere.radius_m() + src.primitive.outer_radius_m();
                        sphere.center().distance_sq_m2(src.primitive.center_ecef()) <= sum_r * sum_r
                    }
                }
                None => true,
            };
            if focus_ok {
                grouped
                    .entry((src.layer_id.as_str(), src.channel_id.as_str()))
                    .or_default()
                    .push(src.primitive);
            }
        }
    }

    let to_pb_rings = |rings: Vec<Vec<EcefPos>>| -> Vec<pb::PolygonRingEcef> {
        rings
            .into_iter()
            .map(|ring| pb::PolygonRingEcef {
                points_ecef: ring
                    .into_iter()
                    .map(|p| pb::Vec3F64 {
                        x: p.x(),
                        y: p.y(),
                        z: p.z(),
                    })
                    .collect(),
            })
            .collect()
    };

    let mut graphics = Vec::with_capacity(grouped.len());
    let mut next_gid = 1u64;
    for ((layer_id, channel_id), prims) in grouped {
        let Ok(merged) = union_coverages_to_ecef(&prims, DEFAULT_COVERAGE_ARC_SEGMENTS) else {
            continue;
        };
        if merged.outer_rings.is_empty() {
            continue;
        }
        let gid = next_gid;
        next_gid += 1;
        graphics.push(pb::TacticalGraphic {
            graphic_id: gid,
            layer_id: layer_id.to_owned(),
            kind: pb::GraphicKind::MergedCoverage as i32,
            affiliation: affiliation_to_pb(Affiliation::Friendly) as i32,
            info_kind: info_kind_to_pb(InfoKind::Actual) as i32,
            channel_id: channel_id.to_owned(),
            outer_rings: to_pb_rings(merged.outer_rings),
            hole_rings: to_pb_rings(merged.hole_rings),
            label: format!("{channel_id} ({} sources)", prims.len()),
            expire_tick: 0,
        });
    }

    Some(pb::TacticalGraphicBatch {
        server_tick: data.current_tick,
        replace_layer: true,
        graphics,
        removed_graphic_ids: Vec::new(),
    })
}
