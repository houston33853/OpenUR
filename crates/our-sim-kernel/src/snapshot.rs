//! Canonical binary `WorldSnapshot` serialization & deterministic restoration
//! (`DOMAIN_AND_DATA_MODEL.md §3.5`, `ROADMAP.md §1.2b`, Step `1.2b.3`).
//!
//! Guarantees:
//! 1. **Zero-Clone Canonical Export**: `SimWorld::export_snapshot` streams every entity strictly in
//!    ascending `EntityId` order (`CanonicalEntityState<'_>`) into compact binary `postcard` bytes,
//!    binding `tick`, `fixed_dt_ms`, `next_entity_id`, `state_hash`, and `scenario_hash`.
//! 2. **Fail-Fast Restore Verification**: `SimWorld::restore_snapshot` rejects unsupported versions,
//!    mismatched `CatalogRegistry` fingerprints (`SnapshotScenarioMismatch`), non-monotonic `EntityId`
//!    streams, unknown `template_hash`es, corrupted embarkation references, and post-restore
//!    `SnapshotStateHashMismatch`, then rebuilds `hecs::World` + `SpatialIndex3d`.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use serde::ser::SerializeSeq;
use serde::{Deserialize, Serialize};

use our_schema::{CatalogRegistry, ContentHash, FactionId, Identifier, PropertyBag};
use our_spatial::{BoundingSphereEcef, EntityId, EnvProvider, SpatialIndex3d};

use crate::c2_transit::{
    validate_restored_c2_transit, FriendlyTelemetryReport, InFlightC2Command, InFlightCommandKey,
    InFlightUplinkKey,
};
use crate::clock::SessionClock;
use crate::components::{
    ActiveControlMode, CarrierBayComponent, CommsRuntimeComponent, ControlSlotSet, EffectorSlotSet,
    EmbarkedInComponent, IdentityComponent, IntegrityComponent, KinematicsStateComponent, LinkState,
    PostureComponent, ResourcePoolSet, SensorMountSet, SignaturesComponent, TaskOrderComponent,
    TransformComponent,
};
use crate::effects::{validate_restored_effect_state, ActiveEffectVolume, TrajectoryInstance};
use crate::sensors::{validate_restored_track_table, TrackTable};
use crate::{KernelError, SimWorld};

/// Current binary schema format version for `WorldSnapshot`.
pub const SNAPSHOT_FORMAT_VERSION: u32 = 3;

/// Framing magic header prefixed to `WorldSnapshot::to_bytes()`.
const SNAPSHOT_WIRE_MAGIC: &[u8; 8] = b"OURSNAP1";

/// Borrowed wire projection for one entity in strictly canonical field order (`compute_state_hash`
/// & `WorldSnapshot::serialized_ecs` share exact field layout).
#[derive(Serialize)]
pub(crate) struct CanonicalEntityState<'a> {
    pub identity: &'a IdentityComponent,
    pub transform: Option<&'a TransformComponent>,
    pub kinematics: Option<&'a KinematicsStateComponent>,
    pub integrity: Option<&'a IntegrityComponent>,
    pub posture: Option<&'a PostureComponent>,
    pub resources: Option<&'a ResourcePoolSet>,
    pub signatures: Option<&'a SignaturesComponent>,
    pub comms: Option<&'a CommsRuntimeComponent>,
    pub sensors: Option<&'a SensorMountSet>,
    pub effectors: Option<&'a EffectorSlotSet>,
    pub control_slots: Option<&'a ControlSlotSet>,
    pub carrier_bay: Option<&'a CarrierBayComponent>,
    pub embarked_in: Option<&'a EmbarkedInComponent>,
    pub task_order: Option<&'a TaskOrderComponent>,
    pub props: Option<&'a PropertyBag>,
}

/// Owned counterpart deserialized during `SimWorld::restore_snapshot` (`postcard` wire-identical
/// to `CanonicalEntityState<'a>`).
#[derive(Deserialize)]
struct OwnedEntityState {
    identity: IdentityComponent,
    transform: Option<TransformComponent>,
    kinematics: Option<KinematicsStateComponent>,
    integrity: Option<IntegrityComponent>,
    posture: Option<PostureComponent>,
    resources: Option<ResourcePoolSet>,
    signatures: Option<SignaturesComponent>,
    comms: Option<CommsRuntimeComponent>,
    sensors: Option<SensorMountSet>,
    effectors: Option<EffectorSlotSet>,
    control_slots: Option<ControlSlotSet>,
    carrier_bay: Option<CarrierBayComponent>,
    embarked_in: Option<EmbarkedInComponent>,
    task_order: Option<TaskOrderComponent>,
    props: Option<PropertyBag>,
}

struct StreamingEntities<'a> {
    world: &'a SimWorld,
    error: RefCell<Option<KernelError>>,
}

impl Serialize for StreamingEntities<'_> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut seq = serializer.serialize_seq(Some(self.world.ordered_entities.len()))?;
        for (&entity_id, &handle) in &self.world.ordered_entities {
            let res = self.world.with_canonical_entity(entity_id, handle, |record| {
                seq.serialize_element(record).map_err(|e| {
                    // Record first serde error generically; kernel invariant errors are captured explicitly.
                    let _ = e;
                    KernelError::CanonicalSerializationFailed {
                        context: "WorldSnapshot::serialized_ecs",
                    }
                })
            });
            if let Err(err) = res {
                *self.error.borrow_mut() = Some(err.clone());
                return Err(serde::ser::Error::custom(err));
            }
        }
        seq.end()
    }
}

/// Authoritative checkpoint of committed simulation state at tick `K` (`DOMAIN_AND_DATA_MODEL.md §3.5`).
///
/// Host pacing (`requested_speed`, `actual_speed`, `is_paused`, `tick_accumulator_ns`) and client
/// viewports are excluded; pending future inputs remain in the external `InputLog` / replay buffer.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct WorldSnapshot {
    pub format_version: u32,
    pub tick: u64,
    pub fixed_dt_ms: u64,
    pub next_entity_id: EntityId,
    pub next_lease_token: u64,
    pub next_effect_id: u64,
    pub next_order_id: u64,
    pub lease_timeout_ticks: u64,
    pub next_c2_delivery_id: u64,
    pub state_hash: ContentHash,
    pub scenario_hash: ContentHash,
    pub serialized_denial_zones: Vec<u8>,
    pub serialized_track_tables: Vec<u8>,
    pub serialized_effects_state: Vec<u8>,
    pub serialized_c2_transit: Vec<u8>,
    pub serialized_ecs: Vec<u8>,
}

impl WorldSnapshot {
    /// Encode this `WorldSnapshot` into compact canonical binary bytes prefixed by `OURSNAP1`.
    pub fn to_bytes(&self) -> Result<Vec<u8>, KernelError> {
        let body = postcard::to_allocvec(self).map_err(|_| {
            KernelError::CanonicalSerializationFailed {
                context: "WorldSnapshot::to_bytes",
            }
        })?;
        let mut out = Vec::with_capacity(SNAPSHOT_WIRE_MAGIC.len() + body.len());
        out.extend_from_slice(SNAPSHOT_WIRE_MAGIC);
        out.extend_from_slice(&body);
        Ok(out)
    }

    /// Decode a `WorldSnapshot` encoded with [`Self::to_bytes`], rejecting bad headers/trailing bytes.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self, KernelError> {
        let payload = bytes.strip_prefix(SNAPSHOT_WIRE_MAGIC).ok_or(
            KernelError::InvalidSnapshot {
                reason: "missing or invalid OURSNAP1 binary header",
            },
        )?;
        let (snapshot, trailing): (Self, &[u8]) = postcard::take_from_bytes(payload).map_err(|_| {
            KernelError::InvalidSnapshot {
                reason: "corrupted postcard WorldSnapshot payload",
            }
        })?;
        if !trailing.is_empty() {
            return Err(KernelError::InvalidSnapshot {
                reason: "unexpected trailing bytes after WorldSnapshot payload",
            });
        }
        if snapshot.format_version != SNAPSHOT_FORMAT_VERSION {
            return Err(KernelError::InvalidSnapshot {
                reason: "unsupported snapshot format_version",
            });
        }
        Ok(snapshot)
    }
}

fn validate_restored_entity(
    record: &OwnedEntityState,
    snapshot_tick: u64,
    next_lease_token: u64,
    next_order_id: u64,
) -> Result<(), KernelError> {
    let eid = record.identity.entity_id;
    if let Some(tf) = &record.transform {
        if !tf.bounding_radius_m.is_finite() || tf.bounding_radius_m <= 0.0 {
            return Err(KernelError::CorruptEntityState {
                entity_id: eid,
                reason: "TransformComponent.bounding_radius_m must be finite and > 0",
            });
        }
    }
    if let Some(int) = &record.integrity {
        if !int.overall_ratio.is_finite()
            || !(0.0..=1.0).contains(&int.overall_ratio)
            || !int.max_structural_hp.is_finite()
            || int.max_structural_hp <= 0.0
        {
            return Err(KernelError::CorruptEntityState {
                entity_id: eid,
                reason: "IntegrityComponent contains out-of-range or non-finite values",
            });
        }
    }
    if let Some(posture) = &record.posture {
        if !posture.suppression_ratio.is_finite()
            || !(0.0..=1.0).contains(&posture.suppression_ratio)
        {
            return Err(KernelError::CorruptEntityState {
                entity_id: eid,
                reason: "PostureComponent.suppression_ratio must be finite in [0.0, 1.0]",
            });
        }
    }
    if let Some(res) = &record.resources {
        for pool in res.pools.values() {
            if !pool.current.is_finite()
                || !pool.max.is_finite()
                || !pool.regen_per_sec.is_finite()
                || pool.max <= 0.0
                || pool.current < 0.0
                || pool.current > pool.max
                || pool.regen_per_sec < 0.0
            {
                return Err(KernelError::CorruptEntityState {
                    entity_id: eid,
                    reason: "ResourcePoolState contains invalid or out-of-bounds values",
                });
            }
        }
    }
    if let Some(comms) = &record.comms {
        if !comms.jamming_ratio.is_finite()
            || !(0.0..=1.0).contains(&comms.jamming_ratio)
            || !comms.ew_jamming_ratio.is_finite()
            || !(0.0..=1.0).contains(&comms.ew_jamming_ratio)
        {
            return Err(KernelError::CorruptEntityState {
                entity_id: eid,
                reason: "CommsRuntimeComponent jamming_ratio / ew_jamming_ratio must be finite in [0.0, 1.0]",
            });
        }
        if !comms.gnss_drift_offset_ecef.iter().all(|v| v.is_finite()) {
            return Err(KernelError::CorruptEntityState {
                entity_id: eid,
                reason: "CommsRuntimeComponent.gnss_drift_offset_ecef contains non-finite values",
            });
        }
        if comms.visual_matching_active && !comms.spec.has_visual_terrain_matching() {
            return Err(KernelError::CorruptEntityState {
                entity_id: eid,
                reason: "visual_matching_active=true requires CommsSpec.has_visual_terrain_matching",
            });
        }
        if comms.link_state == LinkState::Lost
            && (comms.effective_bandwidth_bps != 0 || comms.active_relay_hops != 0)
        {
            return Err(KernelError::CorruptEntityState {
                entity_id: eid,
                reason: "CommsRuntimeComponent with LinkState::Lost must have 0 bandwidth and 0 relay hops",
            });
        }
    }
    if let Some(slots) = &record.control_slots {
        for (slot_key, slot) in &slots.slots {
            if slot_key != &slot.slot_id {
                return Err(KernelError::CorruptEntityState {
                    entity_id: eid,
                    reason: "ControlSlotSet key does not match ControlSlotRuntime.slot_id",
                });
            }
            if slot.drives_kinematics && record.kinematics.is_none() {
                return Err(KernelError::CorruptEntityState {
                    entity_id: eid,
                    reason: "ControlSlotRuntime.drives_kinematics=true requires KinematicsStateComponent",
                });
            }
            match slot.active_mode {
                ActiveControlMode::HumanRemote | ActiveControlMode::SimulatedOperatorAI => {
                    let Some(lease) = slot.active_lease else {
                        return Err(KernelError::CorruptEntityState {
                            entity_id: eid,
                            reason: "remote ActiveControlMode requires Some(active_lease)",
                        });
                    };
                    if lease.lease_token == 0
                        || lease.lease_token >= next_lease_token
                        || lease.acquired_tick > lease.last_heartbeat_tick
                        || lease.last_heartbeat_tick > snapshot_tick
                    {
                        return Err(KernelError::CorruptEntityState {
                            entity_id: eid,
                            reason: "ControlLease token or tick timestamps out of valid bounds",
                        });
                    }
                    if slot.active_mode != ActiveControlMode::HumanRemote
                        && slot.standby_operator_session_id.is_some()
                    {
                        return Err(KernelError::CorruptEntityState {
                            entity_id: eid,
                            reason: "standby_operator_session_id only valid while HumanRemote holds lease",
                        });
                    }
                }
                ActiveControlMode::OnboardAI => {
                    if slot.onboard_ai_id.is_none()
                        || slot.active_lease.is_some()
                        || slot.standby_operator_session_id.is_some()
                    {
                        return Err(KernelError::CorruptEntityState {
                            entity_id: eid,
                            reason: "OnboardAI mode requires onboard_ai_id and no active/standby remote lease",
                        });
                    }
                }
                ActiveControlMode::ScriptedBot => {
                    if slot.active_lease.is_some() || slot.standby_operator_session_id.is_some() {
                        return Err(KernelError::CorruptEntityState {
                            entity_id: eid,
                            reason: "ScriptedBot mode cannot carry active or standby remote lease",
                        });
                    }
                }
            }
            if let Some(ob_lease) = slot.onboard_ai_lease {
                if slot.onboard_ai_id.is_none() {
                    return Err(KernelError::CorruptEntityState {
                        entity_id: eid,
                        reason: "onboard_ai_lease requires onboard_ai_id on ControlSlotRuntime",
                    });
                }
                if ob_lease.lease_token == 0
                    || ob_lease.lease_token >= next_lease_token
                    || ob_lease.acquired_tick > ob_lease.last_heartbeat_tick
                    || ob_lease.last_heartbeat_tick > snapshot_tick
                {
                    return Err(KernelError::CorruptEntityState {
                        entity_id: eid,
                        reason: "onboard_ai_lease token or tick timestamps out of valid bounds",
                    });
                }
                if slot
                    .active_lease
                    .is_some_and(|rem| rem.lease_token == ob_lease.lease_token)
                {
                    return Err(KernelError::CorruptEntityState {
                        entity_id: eid,
                        reason: "active_lease and onboard_ai_lease cannot share the same lease_token",
                    });
                }
            }
        }
    }
    if let Some(order) = &record.task_order {
        if order.order_id == 0
            || order.order_id >= next_order_id
            || !order.zone_radius_m.is_finite()
            || order.zone_radius_m < 0.0
            || !order.target_speed_mps.is_finite()
            || order.target_speed_mps < 0.0
            || (!order.waypoints_ecef.is_empty()
                && order.current_waypoint_idx >= order.waypoints_ecef.len())
        {
            return Err(KernelError::CorruptEntityState {
                entity_id: eid,
                reason: "TaskOrderComponent contains invalid order_id or parameters",
            });
        }
    }
    Ok(())
}

impl SimWorld {
    /// Capture an immutable, cryptographically verifiable `WorldSnapshot` at the current tick.
    pub fn export_snapshot(&self) -> Result<WorldSnapshot, KernelError> {
        let scenario_hash = self.catalog.catalog_hash()?;
        let state_hash = self.compute_state_hash()?;
        let streamer = StreamingEntities {
            world: self,
            error: RefCell::new(None),
        };
        let serialized_ecs = match postcard::to_allocvec(&streamer) {
            Ok(bytes) => bytes,
            Err(_) => {
                if let Some(err) = streamer.error.into_inner() {
                    return Err(err);
                }
                return Err(KernelError::CanonicalSerializationFailed {
                    context: "SimWorld::export_snapshot",
                });
            }
        };

        let serialized_denial_zones =
            postcard::to_allocvec(&self.gnss_denial_zones).map_err(|_| {
                KernelError::CanonicalSerializationFailed {
                    context: "SimWorld::export_snapshot(gnss_denial_zones)",
                }
            })?;
        let serialized_track_tables = postcard::to_allocvec(&self.track_tables).map_err(|_| {
            KernelError::CanonicalSerializationFailed {
                context: "SimWorld::export_snapshot(track_tables)",
            }
        })?;
        let serialized_effects_state = postcard::to_allocvec(&(
            &self.active_trajectories,
            &self.active_effect_volumes,
            &self.fired_behavior_rules,
        ))
        .map_err(|_| KernelError::CanonicalSerializationFailed {
            context: "SimWorld::export_snapshot(effects_state)",
        })?;
        let serialized_c2_transit = postcard::to_allocvec(&(
            &self.in_flight_c2_commands,
            &self.in_flight_uplink_reports,
            &self.last_c2_reports,
        ))
        .map_err(|_| KernelError::CanonicalSerializationFailed {
            context: "SimWorld::export_snapshot(c2_transit)",
        })?;

        Ok(WorldSnapshot {
            format_version: SNAPSHOT_FORMAT_VERSION,
            tick: self.clock.current_tick(),
            fixed_dt_ms: self.clock.fixed_dt_ms(),
            next_entity_id: self.next_entity_id,
            next_lease_token: self.next_lease_token,
            next_effect_id: self.next_effect_id,
            next_order_id: self.next_order_id,
            lease_timeout_ticks: self.lease_timeout_ticks,
            next_c2_delivery_id: self.next_c2_delivery_id,
            state_hash,
            scenario_hash,
            serialized_denial_zones,
            serialized_track_tables,
            serialized_effects_state,
            serialized_c2_transit,
            serialized_ecs,
        })
    }

    /// Reconstruct an authoritative `SimWorld` from a `WorldSnapshot` + `CatalogRegistry`,
    /// verifying catalog fingerprint, entity monotonicity, template integrity, embarkation links,
    /// `SpatialIndex3d`, and post-restore `state_hash` exactness.
    pub fn restore_snapshot(
        snapshot: &WorldSnapshot,
        catalog: CatalogRegistry,
        env: Arc<dyn EnvProvider>,
        requested_speed: f32,
        is_paused: bool,
    ) -> Result<Self, KernelError> {
        if snapshot.format_version != SNAPSHOT_FORMAT_VERSION {
            return Err(KernelError::InvalidSnapshot {
                reason: "unsupported snapshot format_version",
            });
        }
        if snapshot.next_entity_id == 0 {
            return Err(KernelError::InvalidSnapshot {
                reason: "next_entity_id must be >= 1",
            });
        }
        if snapshot.next_lease_token == 0
            || snapshot.lease_timeout_ticks == 0
            || snapshot.next_order_id == 0
        {
            return Err(KernelError::InvalidSnapshot {
                reason: "next_lease_token, next_order_id, and lease_timeout_ticks must be >= 1",
            });
        }

        let catalog_hash = catalog.catalog_hash()?;
        if snapshot.scenario_hash != catalog_hash {
            return Err(KernelError::SnapshotScenarioMismatch {
                snapshot: snapshot.scenario_hash,
                catalog: catalog_hash,
            });
        }

        let clock = SessionClock::try_with_tick(
            snapshot.tick,
            snapshot.fixed_dt_ms,
            requested_speed,
            is_paused,
        )?;

        let (gnss_denial_zones, zones_trailing): (
            BTreeMap<u64, BoundingSphereEcef>,
            &[u8],
        ) = postcard::take_from_bytes(&snapshot.serialized_denial_zones).map_err(|_| {
            KernelError::InvalidSnapshot {
                reason: "corrupted serialized_denial_zones payload",
            }
        })?;
        if !zones_trailing.is_empty() {
            return Err(KernelError::InvalidSnapshot {
                reason: "unexpected trailing bytes in serialized_denial_zones payload",
            });
        }

        let (track_tables, tracks_trailing): (BTreeMap<FactionId, TrackTable>, &[u8]) =
            postcard::take_from_bytes(&snapshot.serialized_track_tables).map_err(|_| {
                KernelError::InvalidSnapshot {
                    reason: "corrupted serialized_track_tables payload",
                }
            })?;
        if !tracks_trailing.is_empty() {
            return Err(KernelError::InvalidSnapshot {
                reason: "unexpected trailing bytes in serialized_track_tables payload",
            });
        }

        type EffectsTuple = (
            BTreeMap<u64, TrajectoryInstance>,
            BTreeMap<u64, ActiveEffectVolume>,
            BTreeMap<EntityId, BTreeSet<Identifier>>,
        );
        let ((active_trajectories, active_effect_volumes, fired_behavior_rules), effects_trailing): (
            EffectsTuple,
            &[u8],
        ) = postcard::take_from_bytes(&snapshot.serialized_effects_state).map_err(|_| {
            KernelError::InvalidSnapshot {
                reason: "corrupted serialized_effects_state payload",
            }
        })?;
        if !effects_trailing.is_empty() {
            return Err(KernelError::InvalidSnapshot {
                reason: "unexpected trailing bytes in serialized_effects_state payload",
            });
        }

        type C2TransitTuple = (
            BTreeMap<InFlightCommandKey, InFlightC2Command>,
            BTreeMap<InFlightUplinkKey, FriendlyTelemetryReport>,
            BTreeMap<EntityId, FriendlyTelemetryReport>,
        );
        let ((in_flight_c2_commands, in_flight_uplink_reports, last_c2_reports), c2_trailing): (
            C2TransitTuple,
            &[u8],
        ) = postcard::take_from_bytes(&snapshot.serialized_c2_transit).map_err(|_| {
            KernelError::InvalidSnapshot {
                reason: "corrupted serialized_c2_transit payload",
            }
        })?;
        if !c2_trailing.is_empty() {
            return Err(KernelError::InvalidSnapshot {
                reason: "unexpected trailing bytes in serialized_c2_transit payload",
            });
        }

        let (records, ecs_trailing): (Vec<OwnedEntityState>, &[u8]) =
            postcard::take_from_bytes(&snapshot.serialized_ecs).map_err(|_| {
                KernelError::InvalidSnapshot {
                    reason: "corrupted serialized_ecs payload",
                }
            })?;
        if !ecs_trailing.is_empty() {
            return Err(KernelError::InvalidSnapshot {
                reason: "unexpected trailing bytes in serialized_ecs payload",
            });
        }

        let mut ecs = hecs::World::new();
        let mut ordered_entities = BTreeMap::new();
        let mut prev_entity_id: EntityId = 0;

        for record in records {
            let eid = record.identity.entity_id;
            if eid == 0 || eid <= prev_entity_id || eid >= snapshot.next_entity_id {
                return Err(KernelError::InvalidSnapshot {
                    reason: "entity IDs in snapshot must be strictly ascending inside 1..next_entity_id",
                });
            }
            prev_entity_id = eid;

            if catalog
                .get_template_by_hash(&record.identity.template_hash)
                .is_none()
            {
                return Err(KernelError::UnknownTemplateHash {
                    template_hash: record.identity.template_hash,
                });
            }
            validate_restored_entity(
                &record,
                snapshot.tick,
                snapshot.next_lease_token,
                snapshot.next_order_id,
            )?;

            let mut builder = hecs::EntityBuilder::new();
            builder.add(record.identity);
            if let Some(c) = record.transform {
                builder.add(c);
            }
            if let Some(c) = record.kinematics {
                builder.add(c);
            }
            if let Some(c) = record.integrity {
                builder.add(c);
            }
            if let Some(c) = record.posture {
                builder.add(c);
            }
            if let Some(c) = record.resources {
                builder.add(c);
            }
            if let Some(c) = record.signatures {
                builder.add(c);
            }
            if let Some(c) = record.comms {
                builder.add(c);
            }
            if let Some(c) = record.sensors {
                builder.add(c);
            }
            if let Some(c) = record.effectors {
                builder.add(c);
            }
            if let Some(c) = record.control_slots {
                builder.add(c);
            }
            if let Some(c) = record.carrier_bay {
                builder.add(c);
            }
            if let Some(c) = record.embarked_in {
                builder.add(c);
            }
            if let Some(c) = record.task_order {
                builder.add(c);
            }
            if let Some(c) = record.props {
                builder.add(c);
            }

            let handle = ecs.spawn(builder.build());
            ordered_entities.insert(eid, handle);
        }

        // Cross-check CarrierBay <-> EmbarkedIn bijective referential integrity.
        for (&eid, &handle) in &ordered_entities {
            if let Ok(emb) = ecs.get::<&EmbarkedInComponent>(handle) {
                let Some(&parent_handle) = ordered_entities.get(&emb.parent_entity_id) else {
                    return Err(KernelError::CorruptEntityState {
                        entity_id: eid,
                        reason: "EmbarkedInComponent references missing parent entity",
                    });
                };
                let Ok(bay) = ecs.get::<&CarrierBayComponent>(parent_handle) else {
                    return Err(KernelError::CorruptEntityState {
                        entity_id: eid,
                        reason: "EmbarkedInComponent parent lacks CarrierBayComponent",
                    });
                };
                if !bay.embarked_children.contains(&eid) {
                    return Err(KernelError::CorruptEntityState {
                        entity_id: eid,
                        reason: "EmbarkedInComponent missing from parent's CarrierBayComponent",
                    });
                }
            }
            if let Ok(bay) = ecs.get::<&CarrierBayComponent>(handle) {
                if bay.embarked_children.len() > bay.capacity as usize {
                    return Err(KernelError::CorruptEntityState {
                        entity_id: eid,
                        reason: "CarrierBayComponent embarked_children exceeds capacity",
                    });
                }
                for &child_id in &bay.embarked_children {
                    let Some(&child_handle) = ordered_entities.get(&child_id) else {
                        return Err(KernelError::CorruptEntityState {
                            entity_id: eid,
                            reason: "CarrierBayComponent references missing child entity",
                        });
                    };
                    let Ok(child_emb) = ecs.get::<&EmbarkedInComponent>(child_handle) else {
                        return Err(KernelError::CorruptEntityState {
                            entity_id: eid,
                            reason: "CarrierBayComponent child lacks EmbarkedInComponent",
                        });
                    };
                    if child_emb.parent_entity_id != eid {
                        return Err(KernelError::CorruptEntityState {
                            entity_id: eid,
                            reason: "CarrierBayComponent child EmbarkedInComponent points to wrong parent",
                        });
                    }
                }
            }
        }

        for (&faction_id, table) in &track_tables {
            validate_restored_track_table(faction_id, table, &ordered_entities, snapshot.tick)?;
        }
        validate_restored_effect_state(
            &active_trajectories,
            &active_effect_volumes,
            &fired_behavior_rules,
            &ordered_entities,
            snapshot.next_effect_id,
            snapshot.tick,
        )?;
        validate_restored_c2_transit(
            &in_flight_c2_commands,
            &last_c2_reports,
            &in_flight_uplink_reports,
            &ordered_entities,
            snapshot.next_c2_delivery_id,
            snapshot.tick,
        )?;

        let mut world = Self {
            ecs,
            catalog,
            clock,
            env,
            ordered_entities,
            next_entity_id: snapshot.next_entity_id,
            next_lease_token: snapshot.next_lease_token,
            next_effect_id: snapshot.next_effect_id,
            next_order_id: snapshot.next_order_id,
            lease_timeout_ticks: snapshot.lease_timeout_ticks,
            next_c2_delivery_id: snapshot.next_c2_delivery_id,
            gnss_denial_zones,
            track_tables,
            active_trajectories,
            active_effect_volumes,
            fired_behavior_rules,
            in_flight_c2_commands,
            in_flight_uplink_reports,
            last_c2_reports,
            spatial_index: SpatialIndex3d::new(),
            pending_inputs: BTreeMap::new(),
            event_seq_tick: snapshot.tick,
            next_seq_in_tick: 1,
            buffered_events: Vec::new(),
        };
        world.rebuild_spatial_index()?;

        let actual_hash = world.compute_state_hash()?;
        if actual_hash != snapshot.state_hash {
            return Err(KernelError::SnapshotStateHashMismatch {
                expected: snapshot.state_hash,
                actual: actual_hash,
            });
        }

        Ok(world)
    }
}
