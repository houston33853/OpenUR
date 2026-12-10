//! Prost-generated Protobuf contract (`our.wire.v1`) and Fail-Fast bidirectional mappings
//! to `our-spatial`, `our-schema`, and `our-sim-kernel` (`proto/our_protocol.proto`).

use std::collections::BTreeSet;

use glam::Quat;

use our_schema::{
    Affiliation, BattleDimension, CatalogRegistry, EchelonLevel, EmconLevel, EntityTemplate,
    Identifier, OrgId, PostureState, ProvenanceKind, RoEPolicy,
};
use our_sim_kernel::{
    ActiveControlMode, EffectAimTarget, EventSourceKind, FactEvent, ImpactZone, InfoKind,
    KernelCommand, LinkState, RemoteControlKind, SyncTier, TaskVerb,
};
use our_spatial::{
    canonicalize_f32, canonicalize_f64, canonicalize_unit_quat, BoundingSphereEcef, EcefPos,
    LlaCoord, MotionIntent, SpaceZoneId, TransformEcef,
};

use crate::SessionError;

pub mod pb {
    include!(concat!(env!("OUT_DIR"), "/our.wire.v1.rs"));
}

/// Wire protocol version negotiated during `ClientHello <-> ServerWelcome`.
pub const PROTOCOL_VERSION: u32 = 1;

use serde::{Deserialize, Serialize};

/// Eight orthogonal session permissions (`REQUIREMENTS.md §7.1`, `ServerWelcome.permission_mask`).
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(try_from = "u32", into = "u32")]
pub struct PermissionMask(u32);

impl TryFrom<u32> for PermissionMask {
    type Error = SessionError;

    #[inline]
    fn try_from(bits: u32) -> Result<Self, Self::Error> {
        Self::try_from_bits(bits)
    }
}

impl From<PermissionMask> for u32 {
    #[inline]
    fn from(mask: PermissionMask) -> Self {
        mask.0
    }
}

impl core::fmt::Display for PermissionMask {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        const NAMES: [(PermissionMask, &str); 8] = [
            (PermissionMask::OBSERVATION, "OBSERVATION"),
            (PermissionMask::INTERACTION, "INTERACTION"),
            (PermissionMask::CONTROL, "CONTROL"),
            (PermissionMask::AUTHORING, "AUTHORING"),
            (PermissionMask::PUBLISHING, "PUBLISHING"),
            (PermissionMask::DIRECTING, "DIRECTING"),
            (PermissionMask::ANALYSIS, "ANALYSIS"),
            (PermissionMask::ADMINISTRATION, "ADMINISTRATION"),
        ];
        let mut first = true;
        for (bit, name) in NAMES {
            if self.contains(bit) {
                if !first {
                    f.write_str("|")?;
                }
                f.write_str(name)?;
                first = false;
            }
        }
        if first {
            f.write_str("NONE")?;
        }
        Ok(())
    }
}

impl PermissionMask {
    pub const NONE: Self = Self(0);
    pub const OBSERVATION: Self = Self(1 << 0);
    pub const INTERACTION: Self = Self(1 << 1);
    pub const CONTROL: Self = Self(1 << 2);
    pub const AUTHORING: Self = Self(1 << 3);
    pub const PUBLISHING: Self = Self(1 << 4);
    pub const DIRECTING: Self = Self(1 << 5);
    pub const ANALYSIS: Self = Self(1 << 6);
    pub const ADMINISTRATION: Self = Self(1 << 7);
    pub const ALL: Self = Self(0xFF);

    /// Standard permissions granted in `--local-mode` single-machine play.
    pub const LOCAL_FULL: Self = Self::ALL;

    /// Standard operator guest permissions (no authoring/publishing/directing/admin).
    pub const OPERATOR_DEFAULT: Self =
        Self(Self::OBSERVATION.0 | Self::INTERACTION.0 | Self::CONTROL.0 | Self::ANALYSIS.0);

    /// Maximum least-privilege ceiling permitted for automated `is_agent_client` AI sessions (`1.4b.0`).
    pub const AGENT_MAX: Self =
        Self(Self::OBSERVATION.0 | Self::INTERACTION.0 | Self::CONTROL.0);

    #[inline]
    pub const fn intersection(self, other: Self) -> Self {
        Self(self.0 & other.0)
    }

    #[inline]
    pub fn try_from_bits(bits: u32) -> Result<Self, SessionError> {
        if (bits & !Self::ALL.0) != 0 {
            return Err(SessionError::InvalidWirePayload {
                context: "PermissionMask",
                reason: format!("unknown high permission bits set: 0x{bits:08x}"),
            });
        }
        Ok(Self(bits))
    }

    #[inline]
    pub const fn bits(self) -> u32 {
        self.0
    }

    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }
}

#[inline]
pub fn vec3_f32_to_pb(v: [f32; 3]) -> pb::Vec3F32 {
    pb::Vec3F32 {
        x: canonicalize_f32(v[0]),
        y: canonicalize_f32(v[1]),
        z: canonicalize_f32(v[2]),
    }
}

pub fn initial_camera_to_pb(lla: LlaCoord, half_extent_m: f64) -> pb::InitialCameraHint {
    pb::InitialCameraHint {
        lat_deg: canonicalize_f64(lla.lat_deg()),
        lon_deg: canonicalize_f64(lla.lon_deg()),
        alt_m: canonicalize_f64(lla.alt_m()),
        half_extent_m: canonicalize_f64(half_extent_m),
    }
}

/// Project an immutable `EntityTemplate`'s decorative `PresentationSpec` into wire metadata
/// (`ServerWelcome.template_catalog`, zero simulation truth authority).
pub fn template_presentation_to_pb(tpl: &EntityTemplate) -> pb::TemplatePresentationMeta {
    let pres = tpl.presentation_spec();
    let sym = pres.symbol();
    let camera_mounts = pres
        .camera_mounts()
        .iter()
        .map(|m| {
            let [yaw, pitch] = m.default_yaw_pitch_rad();
            pb::CameraMountMeta {
                mount_id: m.mount_id().as_str().to_owned(),
                offset_body_flu_m: Some(vec3_f32_to_pb(m.offset_body_flu_m())),
                default_yaw_rad: canonicalize_f32(yaw),
                default_pitch_rad: canonicalize_f32(pitch),
                fov_vertical_rad: canonicalize_f32(m.fov_vertical_rad()),
            }
        })
        .collect();

    pb::TemplatePresentationMeta {
        template_hash: tpl.template_hash().as_bytes().to_vec(),
        logical_id: tpl.logical_id().as_str().to_owned(),
        version: tpl.version(),
        provenance: provenance_to_pb(tpl.provenance().kind()) as i32,
        symbol: Some(pb::SymbolTemplateMeta {
            pack_id: sym.pack_id.as_str().to_owned(),
            domain: battle_dimension_to_pb(sym.domain) as i32,
            default_echelon: echelon_to_pb(sym.default_echelon) as i32,
            function_code: sym.function_code.as_str().to_owned(),
        }),
        proxy_box_half_extents_m: Some(vec3_f32_to_pb(pres.proxy_box_half_extents_m())),
        glb_asset_hash: pres
            .glb_asset_hash()
            .map(|h| h.as_bytes().to_vec())
            .unwrap_or_default(),
        camera_mounts,
        audio_profile_id: pres
            .audio_profile_id()
            .map(|id| id.as_str().to_owned())
            .unwrap_or_default(),
    }
}

/// Deterministically export all template presentation entries in `CatalogRegistry` (already sorted
/// by `ContentHash` in `CatalogRegistry::templates()`).
pub fn catalog_presentations_to_pb(registry: &CatalogRegistry) -> Vec<pb::TemplatePresentationMeta> {
    registry
        .templates()
        .map(template_presentation_to_pb)
        .collect()
}

#[inline]
pub fn vec3_from_ecef(pos: EcefPos) -> pb::Vec3F64 {
    pb::Vec3F64 {
        x: canonicalize_f64(pos.x()),
        y: canonicalize_f64(pos.y()),
        z: canonicalize_f64(pos.z()),
    }
}

#[inline]
pub fn ecef_from_vec3(v: &pb::Vec3F64) -> Result<EcefPos, SessionError> {
    Ok(EcefPos::try_new(v.x, v.y, v.z)?)
}

#[inline]
pub fn quat_to_pb(q: Quat) -> pb::QuatF32 {
    let [x, y, z, w] = q.to_array();
    pb::QuatF32 {
        x: canonicalize_f32(x),
        y: canonicalize_f32(y),
        z: canonicalize_f32(z),
        w: canonicalize_f32(w),
    }
}

#[inline]
pub fn quat_from_pb(q: &pb::QuatF32) -> Result<Quat, SessionError> {
    Ok(canonicalize_unit_quat(Quat::from_xyzw(q.x, q.y, q.z, q.w))?)
}

pub fn transform_to_pb(tf: TransformEcef) -> pb::TransformEcef {
    pb::TransformEcef {
        space_zone_id: tf.space_zone().0,
        pos_ecef: Some(vec3_from_ecef(tf.pos_ecef())),
        ori_quat: Some(quat_to_pb(tf.ori_quat())),
    }
}

pub fn transform_from_pb(tf: &pb::TransformEcef) -> Result<TransformEcef, SessionError> {
    let pos_pb = tf.pos_ecef.as_ref().ok_or_else(|| SessionError::InvalidWirePayload {
        context: "TransformECEF.pos_ecef",
        reason: "missing required pos_ecef".to_owned(),
    })?;
    let ori_pb = tf.ori_quat.as_ref().ok_or_else(|| SessionError::InvalidWirePayload {
        context: "TransformECEF.ori_quat",
        reason: "missing required ori_quat".to_owned(),
    })?;
    Ok(TransformEcef::try_new(
        SpaceZoneId(tf.space_zone_id),
        ecef_from_vec3(pos_pb)?,
        quat_from_pb(ori_pb)?,
    )?)
}

pub fn bounding_sphere_to_pb(s: BoundingSphereEcef) -> pb::BoundingSphereEcef {
    pb::BoundingSphereEcef {
        center: Some(vec3_from_ecef(s.center())),
        radius_m: canonicalize_f64(s.radius_m()),
        space_zone_id: s.zone().0,
    }
}

pub fn bounding_sphere_from_pb(s: &pb::BoundingSphereEcef) -> Result<BoundingSphereEcef, SessionError> {
    let center_pb = s.center.as_ref().ok_or_else(|| SessionError::InvalidWirePayload {
        context: "BoundingSphereECEF.center",
        reason: "missing required center".to_owned(),
    })?;
    Ok(BoundingSphereEcef::try_new(
        SpaceZoneId(s.space_zone_id),
        ecef_from_vec3(center_pb)?,
        s.radius_m,
    )?)
}

pub fn impact_zone_to_pb(zone: ImpactZone) -> pb::ImpactZone {
    pb::ImpactZone {
        center_ecef: Some(vec3_from_ecef(zone.center_ecef)),
        semi_major_m: canonicalize_f32(zone.semi_major_m),
        semi_minor_m: canonicalize_f32(zone.semi_minor_m),
        orientation_rad: canonicalize_f32(zone.orientation_rad),
    }
}

#[inline]
pub const fn sync_tier_to_pb(tier: SyncTier) -> pb::SyncTier {
    match tier {
        SyncTier::Strategic => pb::SyncTier::Strategic,
        SyncTier::Operational => pb::SyncTier::Operational,
        SyncTier::Tactical => pb::SyncTier::Tactical,
        SyncTier::Unit => pb::SyncTier::Unit,
    }
}

pub fn sync_tier_from_i32(raw: i32) -> Result<SyncTier, SessionError> {
    match pb::SyncTier::try_from(raw) {
        Ok(pb::SyncTier::Strategic) => Ok(SyncTier::Strategic),
        Ok(pb::SyncTier::Operational) => Ok(SyncTier::Operational),
        Ok(pb::SyncTier::Tactical) => Ok(SyncTier::Tactical),
        Ok(pb::SyncTier::Unit) => Ok(SyncTier::Unit),
        _ => Err(SessionError::InvalidWirePayload {
            context: "SyncTier",
            reason: format!("invalid or unspecified SyncTier value {raw}"),
        }),
    }
}

#[inline]
pub const fn control_mode_to_pb(mode: ActiveControlMode) -> pb::ActiveControlMode {
    match mode {
        ActiveControlMode::ScriptedBot => pb::ActiveControlMode::ControlModeScriptedBot,
        ActiveControlMode::OnboardAI => pb::ActiveControlMode::ControlModeOnboardAi,
        ActiveControlMode::SimulatedOperatorAI => {
            pb::ActiveControlMode::ControlModeSimulatedOperatorAi
        }
        ActiveControlMode::HumanRemote => pb::ActiveControlMode::ControlModeHumanRemote,
    }
}

#[inline]
pub const fn link_state_to_pb(state: LinkState) -> pb::LinkState {
    match state {
        LinkState::Connected => pb::LinkState::Connected,
        LinkState::Degraded => pb::LinkState::Degraded,
        LinkState::Lost => pb::LinkState::Lost,
    }
}

#[inline]
pub const fn info_kind_to_pb(kind: InfoKind) -> pb::InfoKind {
    match kind {
        InfoKind::Actual => pb::InfoKind::Actual,
        InfoKind::Observed => pb::InfoKind::Observed,
        InfoKind::Reported => pb::InfoKind::Reported,
        InfoKind::Estimated => pb::InfoKind::Estimated,
        InfoKind::Historical => pb::InfoKind::Historical,
        InfoKind::Annotation => pb::InfoKind::Annotation,
    }
}

#[inline]
pub const fn provenance_to_pb(p: ProvenanceKind) -> pb::ProvenanceKind {
    match p {
        ProvenanceKind::RealData => pb::ProvenanceKind::ProvenanceRealData,
        ProvenanceKind::FictionalParam => pb::ProvenanceKind::ProvenanceFictionalParam,
        ProvenanceKind::ModelPredicted => pb::ProvenanceKind::ProvenanceModelPredicted,
    }
}

#[inline]
pub const fn affiliation_to_pb(a: Affiliation) -> pb::Affiliation {
    match a {
        Affiliation::Friendly => pb::Affiliation::Friendly,
        Affiliation::Hostile => pb::Affiliation::Hostile,
        Affiliation::Neutral => pb::Affiliation::Neutral,
        Affiliation::Unknown => pb::Affiliation::Unknown,
        Affiliation::Assumed => pb::Affiliation::Assumed,
        Affiliation::Simulated => pb::Affiliation::Simulated,
    }
}

#[inline]
pub const fn battle_dimension_to_pb(d: BattleDimension) -> pb::BattleDimension {
    match d {
        BattleDimension::Air => pb::BattleDimension::DomainAir,
        BattleDimension::Ground => pb::BattleDimension::DomainGround,
        BattleDimension::Surface => pb::BattleDimension::DomainSurface,
        BattleDimension::Subsurface => pb::BattleDimension::DomainSubsurface,
        BattleDimension::Space => pb::BattleDimension::DomainSpace,
        BattleDimension::CyberInfo => pb::BattleDimension::DomainCyberInfo,
    }
}

#[inline]
pub const fn echelon_to_pb(e: EchelonLevel) -> pb::EchelonLevel {
    match e {
        EchelonLevel::Individual => pb::EchelonLevel::EchelonIndividual,
        EchelonLevel::Squad => pb::EchelonLevel::EchelonSquad,
        EchelonLevel::Platoon => pb::EchelonLevel::EchelonPlatoon,
        EchelonLevel::Company => pb::EchelonLevel::EchelonCompany,
        EchelonLevel::Battalion => pb::EchelonLevel::EchelonBattalion,
        EchelonLevel::Regiment => pb::EchelonLevel::EchelonRegiment,
        EchelonLevel::Brigade => pb::EchelonLevel::EchelonBrigade,
        EchelonLevel::Division => pb::EchelonLevel::EchelonDivision,
        EchelonLevel::Corps => pb::EchelonLevel::EchelonCorps,
        EchelonLevel::Theater => pb::EchelonLevel::EchelonTheater,
    }
}

#[inline]
pub const fn posture_to_pb(p: PostureState) -> pb::PostureState {
    match p {
        PostureState::Transit => pb::PostureState::PostureTransit,
        PostureState::Combat => pb::PostureState::PostureCombat,
        PostureState::Stealth => pb::PostureState::PostureStealth,
        PostureState::Deploying => pb::PostureState::PostureDeploying,
    }
}

pub fn posture_from_i32(raw: i32) -> Result<PostureState, SessionError> {
    match pb::PostureState::try_from(raw) {
        Ok(pb::PostureState::PostureTransit) => Ok(PostureState::Transit),
        Ok(pb::PostureState::PostureCombat) => Ok(PostureState::Combat),
        Ok(pb::PostureState::PostureStealth) => Ok(PostureState::Stealth),
        Ok(pb::PostureState::PostureDeploying) => Ok(PostureState::Deploying),
        _ => Err(SessionError::InvalidWirePayload {
            context: "PostureState",
            reason: format!("invalid or unspecified PostureState {raw}"),
        }),
    }
}

pub fn emcon_from_i32(raw: i32) -> Result<EmconLevel, SessionError> {
    match pb::EmconLevel::try_from(raw) {
        Ok(pb::EmconLevel::Alpha) => Ok(EmconLevel::Alpha),
        Ok(pb::EmconLevel::Bravo) => Ok(EmconLevel::Bravo),
        Ok(pb::EmconLevel::Charlie) => Ok(EmconLevel::Charlie),
        Ok(pb::EmconLevel::Delta) => Ok(EmconLevel::Delta),
        _ => Err(SessionError::InvalidWirePayload {
            context: "EmconLevel",
            reason: format!("invalid or unspecified EmconLevel {raw}"),
        }),
    }
}

pub const fn emcon_to_pb(e: EmconLevel) -> pb::EmconLevel {
    match e {
        EmconLevel::Alpha => pb::EmconLevel::Alpha,
        EmconLevel::Bravo => pb::EmconLevel::Bravo,
        EmconLevel::Charlie => pb::EmconLevel::Charlie,
        EmconLevel::Delta => pb::EmconLevel::Delta,
    }
}

pub fn task_verb_from_i32(raw: i32) -> Result<TaskVerb, SessionError> {
    match pb::TaskVerb::try_from(raw) {
        Ok(pb::TaskVerb::MoveWaypoints) => Ok(TaskVerb::MoveWaypoints),
        Ok(pb::TaskVerb::PatrolCap) => Ok(TaskVerb::PatrolCap),
        Ok(pb::TaskVerb::ReconZone) => Ok(TaskVerb::ReconZone),
        Ok(pb::TaskVerb::RelayOrbit) => Ok(TaskVerb::RelayOrbit),
        Ok(pb::TaskVerb::EngageStrike) => Ok(TaskVerb::EngageStrike),
        Ok(pb::TaskVerb::JamSuppress) => Ok(TaskVerb::JamSuppress),
        Ok(pb::TaskVerb::DefendHold) => Ok(TaskVerb::DefendHold),
        Ok(pb::TaskVerb::Escort) => Ok(TaskVerb::Escort),
        Ok(pb::TaskVerb::ReturnToBase) => Ok(TaskVerb::ReturnToBase),
        _ => Err(SessionError::InvalidWirePayload {
            context: "TaskVerb",
            reason: format!("invalid or unspecified TaskVerb {raw}"),
        }),
    }
}

pub fn roe_from_u32(raw: u32) -> Result<Option<RoEPolicy>, SessionError> {
    match raw {
        0 => Ok(None),
        1 => Ok(Some(RoEPolicy::WeaponsFree)),
        2 => Ok(Some(RoEPolicy::WeaponsTightAuthorized)),
        3 => Ok(Some(RoEPolicy::WeaponsHold)),
        _ => Err(SessionError::InvalidWirePayload {
            context: "roe_policy",
            reason: format!("invalid roe_policy {raw} (expected 0..=3)"),
        }),
    }
}

/// Convert an authoritative [`FactEvent`] into its wire [`pb::FactEvent`] envelope.
pub fn fact_event_to_pb(event: &FactEvent) -> Result<pb::FactEvent, SessionError> {
    let payload_json = serde_json::to_vec(&event.payload).map_err(|e| SessionError::JsonPayload {
        context: "FactEvent.payload_json",
        reason: e.to_string(),
    })?;
    Ok(pb::FactEvent {
        tick: event.tick,
        seq_in_tick: event.seq_in_tick,
        min_tier: sync_tier_to_pb(event.min_tier) as i32,
        source_kind: event.source_kind.as_str().to_owned(),
        event_type: event.payload.event_type().to_owned(),
        payload_json,
    })
}

/// Decode a `FactEvent` from wire `pb::FactEvent` (primarily used by clients/tests).
pub fn fact_event_from_pb(raw: &pb::FactEvent) -> Result<FactEvent, SessionError> {
    let min_tier = sync_tier_from_i32(raw.min_tier)?;
    let source_kind = match raw.source_kind.as_str() {
        "rule" => EventSourceKind::Rule,
        "player" => EventSourceKind::Player,
        "agent" => EventSourceKind::Agent,
        "director" => EventSourceKind::Director,
        other => {
            return Err(SessionError::InvalidWirePayload {
                context: "FactEvent.source_kind",
                reason: format!("unknown source_kind '{other}'"),
            });
        }
    };
    let payload: our_sim_kernel::FactPayload =
        serde_json::from_slice(&raw.payload_json).map_err(|e| SessionError::JsonPayload {
            context: "FactEvent.payload_json",
            reason: e.to_string(),
        })?;
    if payload.event_type() != raw.event_type {
        return Err(SessionError::InvalidWirePayload {
            context: "FactEvent.event_type",
            reason: format!(
                "event_type '{}' mismatches decoded payload '{}'",
                raw.event_type,
                payload.event_type()
            ),
        });
    }
    Ok(FactEvent {
        tick: raw.tick,
        seq_in_tick: raw.seq_in_tick,
        min_tier,
        source_kind,
        payload,
    })
}

/// Authenticated client control & perception domain (`REQUIREMENTS.md §5.1`, Step `1.4b.0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ClientSessionRole {
    /// Rear-C2 human player (`ClientHello.is_agent_client == false`).
    HumanRemote,
    /// Rear-C2 external AI operator (`is_agent_client == true, agent_role == SIMULATED_OPERATOR_AI`).
    SimulatedOperatorAi,
    /// Front-line onboard edge-compute AI (`is_agent_client == true, agent_role == ONBOARD_AI`).
    OnboardAi,
}

/// Session-aware classification of a wire [`pb::CommandEnvelope`] into either simulation kernel
/// commands or room-level session commands (`SetTimeScale`, `DirectorIntervention`, `ReplaySeek`, `Fork`).
#[derive(Debug, Clone, PartialEq)]
pub enum DecodedWireCommand {
    Kernel(Vec<KernelCommand>),
    SetTimeScale {
        pause: bool,
        requested_speed: f32,
    },
    DirectorIntervention {
        reason: String,
        intervention_kind: String,
        params_json: Vec<u8>,
    },
    ReplaySeek {
        enter_replay: bool,
        target_tick: u64,
        replay_speed: f32,
    },
    ForkSession {
        checkpoint_tick: u64,
        new_session_name: String,
    },
}

/// Decode and validate a wire [`pb::CommandEnvelope`] using the authenticated session's identity and role.
pub fn decode_command_envelope(
    env: &pb::CommandEnvelope,
    holder_session_id: u64,
    role: ClientSessionRole,
) -> Result<DecodedWireCommand, SessionError> {
    let payload = env.payload.as_ref().ok_or_else(|| SessionError::InvalidWirePayload {
        context: "CommandEnvelope.payload",
        reason: "empty CommandEnvelope payload".to_owned(),
    })?;

    use pb::command_envelope::Payload as P;
    match payload {
        P::AcquireLease(req) => {
            let slot_id = Identifier::try_new(req.slot_id.clone())?;
            let cmd = match role {
                ClientSessionRole::OnboardAi => KernelCommand::AcquireOnboardAiLease {
                    target_entity_id: req.entity_id,
                    slot_id,
                    holder_session_id,
                },
                ClientSessionRole::SimulatedOperatorAi => KernelCommand::AcquireControlLease {
                    target_entity_id: req.entity_id,
                    slot_id,
                    holder_session_id,
                    kind: RemoteControlKind::SimulatedOperatorAI,
                },
                ClientSessionRole::HumanRemote => KernelCommand::AcquireControlLease {
                    target_entity_id: req.entity_id,
                    slot_id,
                    holder_session_id,
                    kind: RemoteControlKind::HumanRemote,
                },
            };
            Ok(DecodedWireCommand::Kernel(vec![cmd]))
        }
        P::ReleaseLease(req) => {
            let slot_id = Identifier::try_new(req.slot_id.clone())?;
            let cmd = match role {
                ClientSessionRole::OnboardAi => KernelCommand::ReleaseOnboardAiLease {
                    target_entity_id: req.entity_id,
                    slot_id,
                    lease_token: req.lease_token,
                },
                ClientSessionRole::SimulatedOperatorAi | ClientSessionRole::HumanRemote => {
                    KernelCommand::ReleaseControlLease {
                        target_entity_id: req.entity_id,
                        slot_id,
                        lease_token: req.lease_token,
                    }
                }
            };
            Ok(DecodedWireCommand::Kernel(vec![cmd]))
        }
        P::LeaseHeartbeat(req) => {
            let slot_id = Identifier::try_new(req.slot_id.clone())?;
            let cmd = match role {
                ClientSessionRole::OnboardAi => KernelCommand::OnboardAiHeartbeat {
                    target_entity_id: req.entity_id,
                    slot_id,
                    lease_token: req.lease_token,
                },
                ClientSessionRole::SimulatedOperatorAi | ClientSessionRole::HumanRemote => {
                    KernelCommand::LeaseHeartbeat {
                        target_entity_id: req.entity_id,
                        slot_id,
                        lease_token: req.lease_token,
                    }
                }
            };
            Ok(DecodedWireCommand::Kernel(vec![cmd]))
        }
        P::ControlInput(input) => {
            if input.trigger_effector_mask != 0 {
                return Err(SessionError::InvalidWirePayload {
                    context: "ControlInput.trigger_effector_mask",
                    reason: "use explicit TriggerEffectorCmd with spatial aim target instead of trigger_effector_mask".to_owned(),
                });
            }
            if !input.gimbal_yaw.is_finite() || !input.gimbal_pitch.is_finite() {
                return Err(SessionError::InvalidWirePayload {
                    context: "ControlInput.gimbal",
                    reason: "gimbal angles must be finite".to_owned(),
                });
            }
            let slot_id = Identifier::try_new(input.slot_id.clone())?;
            let intent = MotionIntent::try_new(
                input.desired_throttle,
                input.desired_yaw_rate,
                input.desired_pitch_or_climb,
            )?;
            let slot_cmd = match role {
                ClientSessionRole::OnboardAi => KernelCommand::OnboardAiSlotInput {
                    target_entity_id: input.entity_id,
                    slot_id,
                    lease_token: input.lease_token,
                    intent,
                },
                ClientSessionRole::SimulatedOperatorAi | ClientSessionRole::HumanRemote => {
                    KernelCommand::ControlSlotInput {
                        target_entity_id: input.entity_id,
                        slot_id,
                        lease_token: input.lease_token,
                        intent,
                    }
                }
            };
            let mut cmds = vec![slot_cmd];
            if input.requested_posture != pb::PostureState::PostureUnspecified as i32 {
                cmds.push(KernelCommand::SetPosture {
                    target_entity_id: input.entity_id,
                    posture: posture_from_i32(input.requested_posture)?,
                });
            }
            Ok(DecodedWireCommand::Kernel(cmds))
        }
        P::MissionTask(cmd) => {
            let verb = task_verb_from_i32(cmd.task_verb)?;
            let target_posture = if cmd.target_posture == pb::PostureState::PostureUnspecified as i32
            {
                PostureState::Combat
            } else {
                posture_from_i32(cmd.target_posture)?
            };
            let mut org_ids = Vec::with_capacity(cmd.org_ids.len());
            for &raw in &cmd.org_ids {
                org_ids.push(OrgId::try_new(raw)?);
            }
            let mut waypoints = Vec::with_capacity(cmd.waypoints_ecef.len());
            for wp in &cmd.waypoints_ecef {
                waypoints.push(ecef_from_vec3(wp)?);
            }
            let roe_policy = roe_from_u32(cmd.roe_policy)?;
            let designated_track_or_entity_id = if cmd.target_track_or_entity_id == 0 {
                None
            } else {
                Some(cmd.target_track_or_entity_id)
            };
            Ok(DecodedWireCommand::Kernel(vec![KernelCommand::MissionTask {
                entity_ids: cmd.entity_ids.clone(),
                org_ids,
                verb,
                target_posture,
                waypoints_ecef: waypoints,
                zone_radius_m: cmd.zone_radius_m,
                target_speed_mps: cmd.target_speed_mps,
                roe_policy,
                designated_track_or_entity_id,
            }]))
        }
        P::DesignateTarget(cmd) => Ok(DecodedWireCommand::Kernel(vec![
            KernelCommand::DesignateTarget {
                sensor_entity_id: cmd.sensor_entity_id,
                target_track_id: cmd.target_track_id,
                shooter_entity_ids: cmd.shooter_entity_ids.clone(),
            },
        ])),
        P::EmbarkCmd(cmd) => Ok(DecodedWireCommand::Kernel(vec![
            KernelCommand::EmbarkControl {
                carrier_entity_id: cmd.carrier_entity_id,
                child_entity_id: cmd.child_entity_id,
                launch: cmd.launch,
            },
        ])),
        P::SetEmcon(cmd) => Ok(DecodedWireCommand::Kernel(vec![
            KernelCommand::SetEmconLevel {
                target_entity_id: cmd.entity_id,
                emcon_level: emcon_from_i32(cmd.emcon_level)?,
            },
        ])),
        P::SetLocalMode(cmd) => Ok(DecodedWireCommand::Kernel(vec![
            KernelCommand::SetLocalControlMode {
                target_entity_id: cmd.entity_id,
                slot_id: Identifier::try_new(cmd.slot_id.clone())?,
                use_onboard_ai: cmd.use_onboard_ai,
            },
        ])),
        P::SetTdlMemberships(cmd) => {
            let mut tdl_nets = BTreeSet::new();
            for net in &cmd.tdl_nets {
                tdl_nets.insert(Identifier::try_new(net.clone())?);
            }
            Ok(DecodedWireCommand::Kernel(vec![
                KernelCommand::SetTdlMemberships {
                    target_entity_id: cmd.entity_id,
                    tdl_nets,
                },
            ]))
        }
        P::SetPosture(cmd) => Ok(DecodedWireCommand::Kernel(vec![
            KernelCommand::SetPosture {
                target_entity_id: cmd.entity_id,
                posture: posture_from_i32(cmd.posture)?,
            },
        ])),
        P::TriggerEffector(cmd) => {
            let slot_id = Identifier::try_new(cmd.slot_id.clone())?;
            let aim = match cmd.aim.as_ref() {
                Some(pb::trigger_effector_cmd::Aim::PointEcef(p)) => {
                    EffectAimTarget::PointEcef(ecef_from_vec3(p)?)
                }
                Some(pb::trigger_effector_cmd::Aim::TrackId(tid)) => EffectAimTarget::TrackId(*tid),
                Some(pb::trigger_effector_cmd::Aim::TargetEntityId(eid)) => {
                    EffectAimTarget::EntityId(*eid)
                }
                None => {
                    return Err(SessionError::InvalidWirePayload {
                        context: "TriggerEffectorCmd.aim",
                        reason: "missing required spatial aim target".to_owned(),
                    });
                }
            };
            Ok(DecodedWireCommand::Kernel(vec![
                KernelCommand::TriggerEffector {
                    target_entity_id: cmd.entity_id,
                    slot_id,
                    aim,
                },
            ]))
        }
        P::SetTimeScale(cmd) => {
            if !cmd.requested_speed.is_finite() || cmd.requested_speed < 0.0 {
                return Err(SessionError::InvalidWirePayload {
                    context: "SetTimeScaleCmd.requested_speed",
                    reason: "requested_speed must be finite and >= 0".to_owned(),
                });
            }
            Ok(DecodedWireCommand::SetTimeScale {
                pause: cmd.pause,
                requested_speed: cmd.requested_speed,
            })
        }
        P::DirectorCmd(cmd) => Ok(DecodedWireCommand::DirectorIntervention {
            reason: cmd.reason.clone(),
            intervention_kind: cmd.intervention_kind.clone(),
            params_json: cmd.params_json.clone(),
        }),
        P::ReplaySeek(cmd) => {
            if !cmd.replay_speed.is_finite() || cmd.replay_speed < 0.0 {
                return Err(SessionError::InvalidWirePayload {
                    context: "ReplaySeekReq.replay_speed",
                    reason: "replay_speed must be finite and >= 0 (0.0 = paused scrubbing)".to_owned(),
                });
            }
            Ok(DecodedWireCommand::ReplaySeek {
                enter_replay: cmd.enter_replay,
                target_tick: cmd.target_tick,
                replay_speed: cmd.replay_speed,
            })
        }
        P::ForkSession(cmd) => Ok(DecodedWireCommand::ForkSession {
            checkpoint_tick: cmd.checkpoint_tick,
            new_session_name: cmd.new_session_name.clone(),
        }),
    }
}
