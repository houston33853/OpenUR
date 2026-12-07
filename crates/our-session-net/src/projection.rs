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
use std::collections::BTreeMap;

use our_schema::{
    Affiliation, BattleDimension, EchelonLevel, FactionId, PostureState, ProvenanceKind,
};
use our_sim_kernel::{
    CommsRuntimeComponent, ControlSlotSet, EffectorSlotSet, EmbarkedInComponent, FactEvent,
    FactPayload, IdentityComponent, InfoKind, IntegrityComponent, KinematicsStateComponent,
    LinkState, PostureComponent, ProjectedTrackObservation, SensorMountSet, SimWorld, SyncTier,
    TransformComponent,
};
use our_spatial::{
    body_forward_enu_xy, union_coverages_to_ecef, BoundingSphereEcef, CoveragePrimitive2d, EcefPos,
    EntityId, SpaceZoneId, DEFAULT_COVERAGE_ARC_SEGMENTS,
};

use crate::state_frame::{
    ClusterMotionRecord, StateFrame, UnitMotionRecord, WireControlMode, WireEchelonLevel,
    WireInfoKind, WireLinkState, MAX_RECORDS_PER_FRAME,
};
use crate::wire::{
    affiliation_to_pb, battle_dimension_to_pb, control_mode_to_pb, echelon_to_pb, impact_zone_to_pb,
    info_kind_to_pb, link_state_to_pb, pb, posture_to_pb, provenance_to_pb, transform_to_pb,
    PermissionMask,
};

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
    pub own_units_by_faction: BTreeMap<FactionId, Vec<ProjectedUnitEntry>>,
    pub track_contacts_by_faction: BTreeMap<FactionId, Vec<ProjectedUnitEntry>>,
    pub clusters_by_faction: BTreeMap<FactionId, Vec<ProjectedClusterEntry>>,
    pub coverage_sources_by_faction: BTreeMap<FactionId, Vec<CoverageSourceEntry>>,
}

impl TickProjectionData {
    /// Extract canonical faction-isolated projections from authoritative `SimWorld` inside `S_SIM`.
    pub fn capture(world: &SimWorld) -> Self {
        let current_tick = world.clock().current_tick();
        let mut entity_factions = BTreeMap::new();
        let mut own_units_by_faction: BTreeMap<FactionId, Vec<ProjectedUnitEntry>> = BTreeMap::new();
        let mut coverage_sources_by_faction: BTreeMap<FactionId, Vec<CoverageSourceEntry>> =
            BTreeMap::new();

        for entity_id in world.entity_ids() {
            let Some(handle) = world.ecs_handle(entity_id) else {
                continue;
            };
            let Ok(id) = world.ecs().get::<&IdentityComponent>(handle) else {
                continue;
            };
            entity_factions.insert(entity_id, id.faction_id);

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
            let vel_f32 = [vel_f64[0] as f32, vel_f64[1] as f32, vel_f64[2] as f32];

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
            let posture = posture_kind
                .map(|p| posture_to_pb(p) as i32)
                .unwrap_or(pb::PostureState::PostureUnspecified as i32);

            let tpl_sym = world
                .catalog()
                .get_template_by_hash(&id.template_hash)
                .map(|t| t.presentation_spec().symbol());

            let symbol = pb::SymbolSpec {
                pack_id: tpl_sym
                    .map(|s| s.pack_id.as_str().to_owned())
                    .unwrap_or_else(|| "app6_std".to_owned()),
                affiliation: affiliation_to_pb(Affiliation::Friendly) as i32,
                domain: tpl_sym
                    .map(|s| battle_dimension_to_pb(s.domain) as i32)
                    .unwrap_or(battle_dimension_to_pb(BattleDimension::Air) as i32),
                echelon: tpl_sym
                    .map(|s| echelon_to_pb(s.default_echelon) as i32)
                    .unwrap_or(echelon_to_pb(EchelonLevel::Individual) as i32),
                function_code: tpl_sym
                    .map(|s| s.function_code.as_str().to_owned())
                    .unwrap_or_else(|| "unit".to_owned()),
                health_ratio,
                comms_state: link_state
                    .map(|l| link_state_to_pb(l) as i32)
                    .unwrap_or(pb::LinkState::Unspecified as i32),
                control_mode: control_mode
                    .map(|m| control_mode_to_pb(m) as i32)
                    .unwrap_or(pb::ActiveControlMode::ControlModeUnspecified as i32),
                info_certainty: info_kind_to_pb(InfoKind::Actual) as i32,
            };

            let observed = pb::ObservedEntity {
                track_or_entity_id: entity_id,
                info_kind: info_kind_to_pb(InfoKind::Actual) as i32,
                provenance: provenance_to_pb(id.provenance) as i32,
                observed_tick: current_tick,
                confidence: 1.0,
                est_transform: Some(transform_to_pb(tf.transform)),
                est_vel_ecef: Some(pb::Vec3F64 {
                    x: vel_f64[0],
                    y: vel_f64[1],
                    z: vel_f64[2],
                }),
                pos_uncertainty: None,
                symbol: Some(symbol),
                asset_template_hash: id.template_hash.as_bytes().to_vec(),
                posture,
                embarked_in_parent,
            };

            // Embarked child units stay inside ObservedSnapshotBatch (with embarked_in_parent != 0)
            // while free-moving spatial units emit StateFrame datagrams.
            if embarked_in_parent == 0 {
                if let Ok(motion) = UnitMotionRecord::try_new(
                    entity_id,
                    tf.transform.pos_ecef(),
                    vel_f32,
                    tf.transform.ori_quat(),
                    health_ratio,
                    WireLinkState::from_kernel(link_state),
                    WireControlMode::from_kernel(control_mode),
                    WireInfoKind::Actual,
                    tf.transform.space_zone(),
                ) {
                    own_units_by_faction
                        .entry(id.faction_id)
                        .or_default()
                        .push(ProjectedUnitEntry {
                            zone: tf.transform.space_zone(),
                            pos_ecef: tf.transform.pos_ecef(),
                            motion,
                            observed,
                        });
                }

                if health_ratio > 0.0 {
                    let pos = tf.transform.pos_ecef();
                    let zone = tf.transform.space_zone();
                    let fwd = body_forward_enu_xy(pos, tf.transform.ori_quat())
                        .unwrap_or([0.0, 1.0]);
                    let cov_vec = coverage_sources_by_faction
                        .entry(id.faction_id)
                        .or_default();

                    if let Ok(sensors) = world.ecs().get::<&SensorMountSet>(handle) {
                        for sensor in &sensors.sensors {
                            if let Ok(prim) = CoveragePrimitive2d::try_new(
                                pos,
                                0.0,
                                sensor.max_range_m() as f64,
                                fwd,
                                sensor.fov_rad() as f64,
                            ) {
                                cov_vec.push(CoverageSourceEntry {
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
                                        cov_vec.push(CoverageSourceEntry {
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
                                    cov_vec.push(CoverageSourceEntry {
                                        zone,
                                        layer_id: "coverage:comms".to_owned(),
                                        channel_id: "COMMS".to_owned(),
                                        primitive: prim,
                                    });
                                }
                            }
                        }
                    }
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

        // Compute SSOT organizational clusters per faction for Strategic tier subscribers.
        let mut clusters_by_faction: BTreeMap<FactionId, Vec<ProjectedClusterEntry>> =
            BTreeMap::new();
        for (&org_id, node) in world.catalog().orgs().nodes() {
            let Ok(summary) = world.aggregate_org_summary(org_id) else {
                continue;
            };
            let Some(centroid) = summary.live_centroid_ecef else {
                continue;
            };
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
                clusters_by_faction
                    .entry(summary.faction_id)
                    .or_default()
                    .push(ProjectedClusterEntry {
                        zone: SpaceZoneId::GLOBAL,
                        centroid_ecef: centroid,
                        motion,
                    });
            }
        }

        Self {
            current_tick,
            entity_factions,
            own_units_by_faction,
            track_contacts_by_faction,
            clusters_by_faction,
            coverage_sources_by_faction,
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

/// Filter an authoritative [`FactEvent`] against the subscriber's `SyncTier`, `PermissionMask`,
/// and `FactionId` (`AC-027` exhaustive variant match — zero implicit allow-all fallback).
pub fn filter_fact_event_for_client(
    ev: &FactEvent,
    viewer_session_id: u64,
    viewer_faction: FactionId,
    viewer_permissions: PermissionMask,
    entity_factions: &BTreeMap<EntityId, FactionId>,
) -> bool {
    let is_director = viewer_permissions.contains(PermissionMask::DIRECTING);
    let is_own_entity = |eid: EntityId| -> bool {
        entity_factions.get(&eid).copied() == Some(viewer_faction)
    };

    match &ev.payload {
        FactPayload::CommandRejected {
            source_entity_id, ..
        } => *source_entity_id == viewer_session_id,

        FactPayload::EntitySpawned { faction_id, .. } => {
            is_director || *faction_id == viewer_faction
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
        } => is_director || *observer_faction == viewer_faction,

        FactPayload::MotionIntentApplied {
            target_entity_id, ..
        }
        | FactPayload::EmconLevelSet {
            target_entity_id, ..
        } => is_director || is_own_entity(*target_entity_id),

        FactPayload::CommsLinkChanged { entity_id, .. }
        | FactPayload::ControlLeaseAcquired { entity_id, .. }
        | FactPayload::ControlLeaseReleased { entity_id, .. }
        | FactPayload::ControlLeaseFallback { entity_id, .. }
        | FactPayload::LocalControlModeChanged { entity_id, .. }
        | FactPayload::VisualMatchingChanged { entity_id, .. }
        | FactPayload::GnssLockChanged { entity_id, .. }
        | FactPayload::PostureChanged { entity_id, .. }
        | FactPayload::DeclarativeRuleTriggered { entity_id, .. }
        | FactPayload::TdlMembershipsUpdated { entity_id, .. }
        | FactPayload::MissionOrderAssigned { entity_id, .. }
        | FactPayload::DeployCompleted { entity_id, .. } => is_director || is_own_entity(*entity_id),

        FactPayload::EffectorTriggered {
            shooter_entity_id, ..
        } => is_director || is_own_entity(*shooter_entity_id),

        FactPayload::TrajectoryImpacted {
            source_entity_id, ..
        } => is_director || is_own_entity(*source_entity_id),

        FactPayload::EntityDamaged {
            target_entity_id, ..
        } => is_director || is_own_entity(*target_entity_id),

        FactPayload::TargetDesignated {
            sensor_entity_id, ..
        } => is_director || is_own_entity(*sensor_entity_id),

        FactPayload::ChildLaunched {
            carrier_entity_id, ..
        }
        | FactPayload::ChildRecovered {
            carrier_entity_id, ..
        } => is_director || is_own_entity(*carrier_entity_id),

        FactPayload::IhlAuditAlert {
            source_entity_id,
            target_entity_id,
            ..
        } => {
            is_director
                || is_own_entity(*source_entity_id)
                || is_own_entity(*target_entity_id)
        }

        FactPayload::EffectVolumeExpired { .. } => is_director,

        FactPayload::GnssDenialZoneUpdated { .. } | FactPayload::MissingDemTile { .. } => true,
    }
}

/// Build a leak-safe [`pb::ObservedSnapshotBatch`] scoped to `viewer_faction` and `subscription`.
pub fn build_observed_snapshot_batch_for_client(
    data: &TickProjectionData,
    viewer_faction: FactionId,
    sub: &ClientSubscription,
) -> Option<pb::ObservedSnapshotBatch> {
    let mut entities = Vec::new();
    if let Some(own) = data.own_units_by_faction.get(&viewer_faction) {
        for entry in own {
            if within_focus(sub, entry.zone, entry.pos_ecef) {
                entities.push(entry.observed.clone());
            }
        }
    }
    if let Some(tracks) = data.track_contacts_by_faction.get(&viewer_faction) {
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
        is_replay_frame: false,
        entities,
    })
}

/// Build leak-safe 56B `StateFrame` datagrams scoped to `viewer_faction` and `subscription`.
pub fn build_state_frames_for_client(
    data: &TickProjectionData,
    viewer_faction: FactionId,
    sub: &ClientSubscription,
    frame_seq: &mut u32,
) -> Vec<StateFrame> {
    let mut frames = Vec::new();

    if sub.max_tier == SyncTier::Strategic {
        if let Some(clusters) = data.clusters_by_faction.get(&viewer_faction) {
            let filtered: Vec<ClusterMotionRecord> = clusters
                .iter()
                .filter(|c| within_focus(sub, c.zone, c.centroid_ecef))
                .map(|c| c.motion)
                .collect();
            for chunk in filtered.chunks(MAX_RECORDS_PER_FRAME) {
                let seq = *frame_seq;
                *frame_seq = frame_seq.wrapping_add(1).max(1);
                frames.push(StateFrame::Cluster {
                    is_replay_frame: false,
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
    if let Some(own) = data.own_units_by_faction.get(&viewer_faction) {
        for entry in own {
            if within_focus(sub, entry.zone, entry.pos_ecef) {
                records.push(entry.motion);
            }
        }
    }
    if let Some(tracks) = data.track_contacts_by_faction.get(&viewer_faction) {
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
            is_replay_frame: false,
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
    viewer_faction: FactionId,
    sub: &ClientSubscription,
) -> Option<pb::TacticalGraphicBatch> {
    if !sub.enable_coverage_merge {
        return None;
    }

    let mut grouped: BTreeMap<(&str, &str), Vec<CoveragePrimitive2d>> = BTreeMap::new();
    if let Some(sources) = data.coverage_sources_by_faction.get(&viewer_faction) {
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
