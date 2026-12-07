//! Authoritative single-writer simulation world (`SimWorld`), component-selective `EntitySpawner`,
//! and canonical `state_hash` computation (`DOMAIN_AND_DATA_MODEL.md §3.1, §3.5`, `ROADMAP.md §1.2b`).
//!
//! Determinism invariants:
//! 1. **Ascending `EntityId` Order**: `ordered_entities: BTreeMap<EntityId, hecs::Entity>`
//!    maintains an authoritative sorted index so systems and `compute_state_hash()` NEVER depend
//!    on internal `hecs` archetype table order or allocation history.
//! 2. **Strict Separation of Truth & Clock Pacing**: `compute_state_hash()` hashes `current_tick`,
//!    `fixed_dt_ms`, `next_entity_id`, and all canonicalized domain components (`-0.0 -> +0.0`),
//!    while excluding `SessionClock` pacing fields (`requested_speed`, `actual_speed`, `is_paused`,
//!    `tick_accumulator_ns`) and `hecs::Entity` slab IDs.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use glam::{DVec3, Vec3};

use our_schema::{CatalogRegistry, ContentHash, FactionId, Identifier, PostureState, PropertyBag};
use our_spatial::{
    canonicalize_f32, canonicalize_f64, BoundingSphereEcef, EcefPos, EntityId, EnvProvider,
    KinematicsComponent, MotionIntent, SpatialEntry, SpatialIndex3d, TransformEcef,
    Wgs84FallbackEnv,
};

use crate::clock::SessionClock;
use crate::components::{
    ActiveControlMode, CarrierBayComponent, CommsRuntimeComponent, ControlSlotRuntime,
    ControlSlotSet, EffectorSlotRuntime, EffectorSlotSet, EmbarkedInComponent, IdentityComponent,
    IntegrityComponent, KinematicsStateComponent, PostureComponent, ResourcePoolSet,
    ResourcePoolState, SensorMountSet, SignaturesComponent, TaskOrderComponent, TransformComponent,
};
use crate::control::DEFAULT_LEASE_TIMEOUT_TICKS;
use crate::effects::{ActiveEffectVolume, TrajectoryInstance};
use crate::events::{EventSourceKind, FactEvent, FactPayload, SyncTier};
use crate::pipeline::{InputOrderKey, KernelCommand};
use crate::sensors::TrackTable;
use crate::snapshot::CanonicalEntityState;
use crate::KernelError;

/// Domain-separation prefix for deterministic authoritative world `state_hash` computation.
const WORLD_STATE_HASH_DOMAIN_TAG: &[u8] = b"OUR_WORLD_STATE_V1\0";

/// Parameters for spawning a new entity instance from an immutable `EntityTemplate` (`REQUIREMENTS.md §4.1`).
#[derive(Debug, Clone)]
pub struct SpawnParams {
    pub template_hash: ContentHash,
    pub faction_id: FactionId,
    pub initial_transform: Option<TransformEcef>,
    pub initial_vel_ecef: Option<[f64; 3]>,
    /// Set `true` for Ground Control Stations / Command Posts wired directly into rear C2 backhaul.
    pub is_c2_anchor: bool,
}

/// Headless authoritative simulation world owning `hecs::World` under single-writer ownership.
pub struct SimWorld {
    pub(crate) ecs: hecs::World,
    pub(crate) catalog: CatalogRegistry,
    pub(crate) clock: SessionClock,
    pub(crate) env: Arc<dyn EnvProvider>,
    pub(crate) ordered_entities: BTreeMap<EntityId, hecs::Entity>,
    pub(crate) next_entity_id: EntityId,
    pub(crate) next_lease_token: u64,
    pub(crate) next_effect_id: u64,
    pub(crate) next_order_id: u64,
    pub(crate) lease_timeout_ticks: u64,
    pub(crate) gnss_denial_zones: BTreeMap<u64, BoundingSphereEcef>,
    pub(crate) track_tables: BTreeMap<FactionId, TrackTable>,
    pub(crate) active_trajectories: BTreeMap<u64, TrajectoryInstance>,
    pub(crate) active_effect_volumes: BTreeMap<u64, ActiveEffectVolume>,
    pub(crate) fired_behavior_rules: BTreeMap<EntityId, BTreeSet<Identifier>>,
    pub(crate) spatial_index: SpatialIndex3d,
    /// Pending inputs keyed by `(target_tick, client_seq, source_entity_id)` (`Stage 0`).
    pub(crate) pending_inputs: BTreeMap<InputOrderKey, KernelCommand>,
    pub(crate) event_seq_tick: u64,
    pub(crate) next_seq_in_tick: u64,
    /// Events emitted outside `step_one_tick` (e.g. initial scenario spawns at `tick = 0`).
    pub(crate) buffered_events: Vec<FactEvent>,
}

impl SimWorld {
    /// Create a new authoritative `SimWorld` bound to a validated `CatalogRegistry`, `SessionClock`,
    /// and default `Wgs84FallbackEnv`.
    pub fn new(catalog: CatalogRegistry, clock: SessionClock) -> Self {
        Self::with_env(catalog, clock, Arc::new(Wgs84FallbackEnv))
    }

    /// Create a new authoritative `SimWorld` backed by a caller-supplied authoritative `EnvProvider`
    /// (e.g. `DemTileStore` or `AnalyticalRidgeEnv`).
    pub fn with_env(
        catalog: CatalogRegistry,
        clock: SessionClock,
        env: Arc<dyn EnvProvider>,
    ) -> Self {
        let current_tick = clock.current_tick();
        Self {
            ecs: hecs::World::new(),
            catalog,
            clock,
            env,
            ordered_entities: BTreeMap::new(),
            next_entity_id: 1,
            next_lease_token: 1,
            next_effect_id: 1,
            next_order_id: 1,
            lease_timeout_ticks: DEFAULT_LEASE_TIMEOUT_TICKS,
            gnss_denial_zones: BTreeMap::new(),
            track_tables: BTreeMap::new(),
            active_trajectories: BTreeMap::new(),
            active_effect_volumes: BTreeMap::new(),
            fired_behavior_rules: BTreeMap::new(),
            spatial_index: SpatialIndex3d::new(),
            pending_inputs: BTreeMap::new(),
            event_seq_tick: current_tick,
            next_seq_in_tick: 1,
            buffered_events: Vec::new(),
        }
    }

    #[inline]
    pub const fn ecs(&self) -> &hecs::World {
        &self.ecs
    }

    #[inline]
    pub const fn catalog(&self) -> &CatalogRegistry {
        &self.catalog
    }

    #[inline]
    pub const fn clock(&self) -> &SessionClock {
        &self.clock
    }

    #[inline]
    pub fn clock_mut(&mut self) -> &mut SessionClock {
        &mut self.clock
    }

    #[inline]
    pub fn entity_count(&self) -> usize {
        self.ordered_entities.len()
    }

    #[inline]
    pub fn ecs_handle(&self, entity_id: EntityId) -> Option<hecs::Entity> {
        self.ordered_entities.get(&entity_id).copied()
    }

    #[inline]
    pub fn entity_ids(&self) -> impl Iterator<Item = EntityId> + '_ {
        self.ordered_entities.keys().copied()
    }

    #[inline]
    pub const fn spatial_index(&self) -> &SpatialIndex3d {
        &self.spatial_index
    }

    #[inline]
    pub fn env(&self) -> &dyn EnvProvider {
        &*self.env
    }

    #[inline]
    pub fn pending_input_count(&self) -> usize {
        self.pending_inputs.len()
    }

    #[inline]
    pub const fn lease_timeout_ticks(&self) -> u64 {
        self.lease_timeout_ticks
    }

    #[inline]
    pub const fn gnss_denial_zones(&self) -> &BTreeMap<u64, BoundingSphereEcef> {
        &self.gnss_denial_zones
    }

    /// Return the entity's onboard INS perceived ECEF position (`true_pos_ecef + gnss_drift_offset_ecef`),
    /// or `true_pos_ecef` if the entity omits `CommsRuntimeComponent`.
    pub fn perceived_pos_ecef(&self, entity_id: EntityId) -> Result<Option<EcefPos>, KernelError> {
        let Some(&handle) = self.ordered_entities.get(&entity_id) else {
            return Ok(None);
        };
        let Ok(tf) = self.ecs.get::<&TransformComponent>(handle) else {
            return Ok(None);
        };
        let true_pos = tf.transform.pos_ecef();
        let Ok(comms) = self.ecs.get::<&CommsRuntimeComponent>(handle) else {
            return Ok(Some(true_pos));
        };
        let [dx, dy, dz] = comms.gnss_drift_offset_ecef;
        let est = EcefPos::from_dvec3(true_pos.as_dvec3() + DVec3::new(dx, dy, dz))?;
        Ok(Some(est))
    }

    /// Configure the maximum number of consecutive ticks (`>= 1`) a remote `ControlLease` may
    /// elapse without receiving a `LeaseHeartbeat` or `ControlSlotInput` before `Stage 3` revokes it.
    pub fn set_lease_timeout_ticks(&mut self, ticks: u64) -> Result<(), KernelError> {
        if ticks == 0 {
            return Err(KernelError::InvalidClockParam {
                field: "SimWorld.lease_timeout_ticks",
                reason: "must be >= 1 tick",
            });
        }
        self.lease_timeout_ticks = ticks;
        Ok(())
    }

    #[inline]
    pub(crate) fn allocate_lease_token(&mut self) -> Result<u64, KernelError> {
        let token = self.next_lease_token;
        let next = token
            .checked_add(1)
            .ok_or(KernelError::LeaseTokenExhausted)?;
        self.next_lease_token = next;
        Ok(token)
    }

    #[inline]
    pub(crate) fn allocate_effect_id(&mut self) -> Result<u64, KernelError> {
        let id = self.next_effect_id;
        let next = id.checked_add(1).ok_or(KernelError::EffectIdExhausted)?;
        self.next_effect_id = next;
        Ok(id)
    }

    #[inline]
    pub(crate) fn allocate_order_id(&mut self) -> Result<u64, KernelError> {
        let id = self.next_order_id;
        let next = id.checked_add(1).ok_or(KernelError::OrderIdExhausted)?;
        self.next_order_id = next;
        Ok(id)
    }

    /// Drain all buffered `FactEvent`s emitted outside `step_one_tick()` (e.g. initial scenario spawns).
    pub fn drain_fact_events(&mut self) -> Vec<FactEvent> {
        std::mem::take(&mut self.buffered_events)
    }

    /// Update external `EM_JAMMING` suppression ratio (`[0.0, 1.0]`) on a comms-capable entity
    /// (used by Director fault injection & Stage 6 `EM_JAMMING` channel resolution).
    pub fn set_entity_jamming_ratio(
        &mut self,
        entity_id: EntityId,
        jamming_ratio: f32,
    ) -> Result<(), KernelError> {
        if !jamming_ratio.is_finite() || !(0.0..=1.0).contains(&jamming_ratio) {
            return Err(KernelError::InvalidRuntimeParam {
                entity_id,
                field: "CommsRuntimeComponent.jamming_ratio",
                reason: "must be finite and in [0.0, 1.0]",
            });
        }
        let handle = self
            .ordered_entities
            .get(&entity_id)
            .copied()
            .ok_or(KernelError::InvalidRuntimeParam {
                entity_id,
                field: "entity_id",
                reason: "entity does not exist",
            })?;
        let mut comms = self
            .ecs
            .get::<&mut CommsRuntimeComponent>(handle)
            .map_err(|_| KernelError::InvalidRuntimeParam {
                entity_id,
                field: "CommsRuntimeComponent",
                reason: "entity omits CommsRuntimeComponent",
            })?;
        comms.jamming_ratio = canonicalize_f32(jamming_ratio);
        Ok(())
    }

    /// Allocate the next monotonic `(tick, seq_in_tick)` pair and build an immutable `FactEvent`.
    pub(crate) fn allocate_fact_event(
        &mut self,
        min_tier: SyncTier,
        source_kind: EventSourceKind,
        payload: FactPayload,
    ) -> FactEvent {
        let tick = self.clock.current_tick();
        if self.event_seq_tick != tick {
            self.event_seq_tick = tick;
            self.next_seq_in_tick = 1;
        }
        let seq_in_tick = self.next_seq_in_tick;
        self.next_seq_in_tick = self.next_seq_in_tick.saturating_add(1);
        FactEvent {
            tick,
            seq_in_tick,
            min_tier,
            source_kind,
            payload,
        }
    }

    /// Allocate the next monotonic `EntityId` (`>= 1`) and selectively mount ONLY the Layer 0
    /// components declared in the target `EntityTemplate::ComponentBundle`.
    pub fn spawn_entity(&mut self, params: SpawnParams) -> Result<EntityId, KernelError> {
        let entity_id = self.next_entity_id;
        let next_id = entity_id
            .checked_add(1)
            .ok_or(KernelError::EntityIdExhausted)?;

        let tpl = self
            .catalog
            .get_template_by_hash(&params.template_hash)
            .ok_or(KernelError::UnknownTemplateHash {
                template_hash: params.template_hash,
            })?
            .clone();
        let bundle = tpl.components();

        // Cross-check spawn spatial parameters against template's TransformSpec / KinematicsSpec:
        let transform_comp = match (bundle.transform(), params.initial_transform) {
            (Some(t_spec), Some(transform)) => Some(TransformComponent {
                transform,
                bounding_radius_m: t_spec.bounding_radius_m(),
            }),
            (Some(_), None) => {
                return Err(KernelError::InvalidSpawnParams {
                    reason: "template mounts TransformSpec so initial_transform must be Some",
                });
            }
            (None, Some(_)) => {
                return Err(KernelError::InvalidSpawnParams {
                    reason: "template omits TransformSpec so initial_transform must be None",
                });
            }
            (None, None) => None,
        };

        let kinematics_comp = match (bundle.kinematics(), params.initial_vel_ecef) {
            (Some(k_spec), vel_opt) => {
                let vel = match vel_opt {
                    None => DVec3::ZERO,
                    Some([vx, vy, vz]) => DVec3::new(
                        canonicalize_f64(vx),
                        canonicalize_f64(vy),
                        canonicalize_f64(vz),
                    ),
                };
                if !vel.is_finite() {
                    return Err(KernelError::Spatial(our_spatial::SpatialError::NonFiniteCoordinate));
                }
                let kin = KinematicsComponent::try_new(
                    k_spec.domain(),
                    vel,
                    Vec3::ZERO,
                    *k_spec.envelope(),
                )?;
                Some(KinematicsStateComponent {
                    kinematics: kin,
                    intent: MotionIntent::HOLD_ZERO,
                })
            }
            (None, Some(_)) => {
                return Err(KernelError::InvalidSpawnParams {
                    reason: "template omits KinematicsSpec so initial_vel_ecef must be None",
                });
            }
            (None, None) => None,
        };

        let identity = IdentityComponent {
            entity_id,
            template_hash: params.template_hash,
            faction_id: params.faction_id,
            protected_tag: bundle.identity().protected_status,
            provenance: tpl.provenance().kind(),
            roe: tpl.behavior_spec().default_roe(),
        };

        let mut builder = hecs::EntityBuilder::new();
        builder.add(identity);

        if let Some(tc) = transform_comp {
            builder.add(tc);
        }
        if let Some(kc) = kinematics_comp {
            builder.add(kc);
        }
        if let Some(integrity) = bundle.integrity() {
            builder.add(IntegrityComponent {
                overall_ratio: 1.0,
                max_structural_hp: integrity.max_structural_hp(),
                subsystem_flags: our_schema::SubsystemMask::NONE,
            });
        }
        if let Some(posture) = bundle.posture() {
            let deploy_remaining_ticks = if posture.default_posture() == PostureState::Deploying {
                posture.deploy_transition_ticks()
            } else {
                0
            };
            builder.add(PostureComponent {
                posture: posture.default_posture(),
                deploy_remaining_ticks,
                suppression_ratio: 0.0,
            });
        }
        if !bundle.resources().is_empty() {
            let mut pools = BTreeMap::new();
            for spec in bundle.resources() {
                pools.insert(
                    spec.id().clone(),
                    ResourcePoolState {
                        current: spec.initial(),
                        max: spec.max(),
                        regen_per_sec: spec.regen_per_sec(),
                    },
                );
            }
            builder.add(ResourcePoolSet { pools });
        }
        if let Some(sig) = bundle.signatures() {
            builder.add(SignaturesComponent { spec: sig.clone() });
        }
        if params.is_c2_anchor && bundle.comms().is_none() {
            return Err(KernelError::InvalidSpawnParams {
                reason: "is_c2_anchor=true requires CommsSpec on template",
            });
        }
        if let Some(comms) = bundle.comms() {
            builder.add(CommsRuntimeComponent::from_spec(
                comms.clone(),
                params.is_c2_anchor,
            ));
        }
        if !bundle.sensors().is_empty() {
            builder.add(SensorMountSet {
                sensors: bundle.sensors().to_vec(),
            });
        }
        if !bundle.effectors().is_empty() {
            let slots = bundle
                .effectors()
                .iter()
                .cloned()
                .map(|spec| EffectorSlotRuntime {
                    spec,
                    cooldown_remaining_ticks: 0,
                })
                .collect();
            builder.add(EffectorSlotSet { slots });
        }
        if !bundle.control_slots().is_empty() {
            let has_kinematics = bundle.kinematics().is_some();
            let mut slots = BTreeMap::new();
            for (idx, spec) in bundle.control_slots().iter().enumerate() {
                let active_mode = if spec.default_onboard_ai_id.is_some() {
                    ActiveControlMode::OnboardAI
                } else {
                    ActiveControlMode::ScriptedBot
                };
                slots.insert(
                    spec.slot_id.clone(),
                    ControlSlotRuntime {
                        slot_id: spec.slot_id.clone(),
                        fallback_bot_id: spec.fallback_bot_id.clone(),
                        onboard_ai_id: spec.default_onboard_ai_id.clone(),
                        allow_remote_takeover: spec.allow_remote_takeover,
                        drives_kinematics: idx == 0 && has_kinematics,
                        active_mode,
                        active_lease: None,
                        standby_operator_session_id: None,
                    },
                );
            }
            builder.add(ControlSlotSet { slots });
        }
        if let Some(bay) = bundle.carrier_bay() {
            builder.add(CarrierBayComponent {
                capacity: bay.capacity(),
                embarked_children: Default::default(),
            });
        }
        if !bundle.default_props().is_empty() {
            builder.add(bundle.default_props().clone());
        }

        let handle = self.ecs.spawn(builder.build());
        self.ordered_entities.insert(entity_id, handle);
        self.next_entity_id = next_id;

        self.rebuild_spatial_index()?;
        let ev = self.allocate_fact_event(
            SyncTier::Tactical,
            EventSourceKind::Director,
            FactPayload::EntitySpawned {
                entity_id,
                template_hash: params.template_hash,
                faction_id: params.faction_id,
            },
        );
        self.buffered_events.push(ev);
        Ok(entity_id)
    }

    /// Borrow all canonical Layer 0 components for one entity in ascending-field schema order
    /// without cloning, driving both `compute_state_hash()` and `export_snapshot()` from ONE helper (DRY).
    pub(crate) fn with_canonical_entity<R>(
        &self,
        entity_id: EntityId,
        handle: hecs::Entity,
        f: impl FnOnce(&CanonicalEntityState<'_>) -> Result<R, KernelError>,
    ) -> Result<R, KernelError> {
        let identity = self.ecs.get::<&IdentityComponent>(handle).map_err(|_| {
            KernelError::CorruptEntityState {
                entity_id,
                reason: "missing mandatory IdentityComponent",
            }
        })?;
        let transform = self.ecs.get::<&TransformComponent>(handle).ok();
        let kinematics = self.ecs.get::<&KinematicsStateComponent>(handle).ok();
        let integrity = self.ecs.get::<&IntegrityComponent>(handle).ok();
        let posture = self.ecs.get::<&PostureComponent>(handle).ok();
        let resources = self.ecs.get::<&ResourcePoolSet>(handle).ok();
        let signatures = self.ecs.get::<&SignaturesComponent>(handle).ok();
        let comms = self.ecs.get::<&CommsRuntimeComponent>(handle).ok();
        let sensors = self.ecs.get::<&SensorMountSet>(handle).ok();
        let effectors = self.ecs.get::<&EffectorSlotSet>(handle).ok();
        let control_slots = self.ecs.get::<&ControlSlotSet>(handle).ok();
        let carrier_bay = self.ecs.get::<&CarrierBayComponent>(handle).ok();
        let embarked_in = self.ecs.get::<&EmbarkedInComponent>(handle).ok();
        let task_order = self.ecs.get::<&TaskOrderComponent>(handle).ok();
        let props = self.ecs.get::<&PropertyBag>(handle).ok();

        let record = CanonicalEntityState {
            identity: &identity,
            transform: transform.as_deref(),
            kinematics: kinematics.as_deref(),
            integrity: integrity.as_deref(),
            posture: posture.as_deref(),
            resources: resources.as_deref(),
            signatures: signatures.as_deref(),
            comms: comms.as_deref(),
            sensors: sensors.as_deref(),
            effectors: effectors.as_deref(),
            control_slots: control_slots.as_deref(),
            carrier_bay: carrier_bay.as_deref(),
            embarked_in: embarked_in.as_deref(),
            task_order: task_order.as_deref(),
            props: props.as_deref(),
        };
        f(&record)
    }

    /// Rebuild the 3D ECEF `SpatialIndex3d` over all currently non-embarked spatial entities
    /// strictly in ascending `EntityId` order (`DYNAMIC_ARCHITECTURE.md §2 Stage 4`).
    pub fn rebuild_spatial_index(&mut self) -> Result<(), KernelError> {
        let mut entries = Vec::with_capacity(self.ordered_entities.len());
        for (&entity_id, &handle) in &self.ordered_entities {
            if self.ecs.get::<&EmbarkedInComponent>(handle).is_ok() {
                continue;
            }
            if let Ok(tf) = self.ecs.get::<&TransformComponent>(handle) {
                entries.push(SpatialEntry::new(
                    entity_id,
                    tf.transform.space_zone(),
                    tf.transform.pos_ecef(),
                ));
            }
        }
        self.spatial_index.rebuild(&entries)?;
        Ok(())
    }

    /// Compute the deterministic `SHA-256` `state_hash` (`DOMAIN_AND_DATA_MODEL.md §3.5`).
    ///
    /// Traverses `ordered_entities` strictly by ascending `EntityId` so `state_hash` is
    /// completely invariant to `hecs` archetype allocation order, host frame speed, or presentation state.
    pub fn compute_state_hash(&self) -> Result<ContentHash, KernelError> {
        let mut entities = Vec::with_capacity(self.ordered_entities.len());

        // Hold per-entity component Ref guards simultaneously only within each single entity scope.
        for (&entity_id, &handle) in &self.ordered_entities {
            let encoded = self.with_canonical_entity(entity_id, handle, |record| {
                postcard::to_allocvec(record).map_err(|_| {
                    KernelError::CanonicalSerializationFailed {
                        context: "SimWorld::compute_state_hash(entity)",
                    }
                })
            })?;
            entities.push(encoded);
        }

        let mut buf = Vec::with_capacity(256);
        buf.extend_from_slice(WORLD_STATE_HASH_DOMAIN_TAG);
        let header = postcard::to_allocvec(&(
            self.clock.current_tick(),
            self.clock.fixed_dt_ms(),
            self.next_entity_id,
            self.next_lease_token,
            self.next_effect_id,
            self.next_order_id,
            self.lease_timeout_ticks,
            &self.gnss_denial_zones,
            &self.track_tables,
            &self.active_trajectories,
            &self.active_effect_volumes,
            &self.fired_behavior_rules,
            entities.len() as u64,
        ))
        .map_err(|_| KernelError::CanonicalSerializationFailed {
            context: "SimWorld::compute_state_hash(header)",
        })?;
        buf.extend_from_slice(&header);
        for encoded_entity in entities {
            buf.extend_from_slice(&(encoded_entity.len() as u32).to_le_bytes());
            buf.extend_from_slice(&encoded_entity);
        }

        Ok(ContentHash::compute(&buf))
    }
}
