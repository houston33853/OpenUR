//! Componentized `EntityTemplate` & `ComponentBundle` (`DOMAIN_AND_DATA_MODEL.md §2, §3.1–§3.4`,
//! `INFO_WAR_AND_COMMS.md §1–§3`, `REQUIREMENTS.md §3.2.4, §3.2.6, §4.1–§4.2`, `AC-033`).
//!
//! Design invariants:
//! 1. **ECS Component Composition (No God Struct)**: Every unit (UAV, USV, UUV, static radar,
//!    command post, relay satellite, EM decoy, or civilian hospital) is composed from orthogonal,
//!    enumerable Layer 0 atomic component specs inside `ComponentBundle`.
//! 2. **Single Canonical Entry & Fail-Fast Validation**: Every spec struct keeps fields private and
//!    funnels both Rust construction and `serde` deserialization (`#[serde(try_from = ...)]`)
//!    through deterministic float canonicalization (`-0.0 -> +0.0`, no `NaN/Inf`) and cross-component
//!    referential integrity checks.
//! 3. **Immutable Content-Addressed Identity (`AC-033`)**: `EntityTemplate` computes its immutable
//!    `ContentHash (SHA-256)` over domain-prefixed canonical `postcard` bytes (`BTreeMap`/`BTreeSet`
//!    sorted collections + canonicalized IEEE-754 floats). Deserializing a template whose declared
//!    `template_hash` differs from the recomputed SHA-256 fails fast with `TemplateHashMismatch`.

use core::f32::consts::{FRAC_PI_2, PI, TAU};
use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use our_spatial::{canonicalize_f32, KinematicEnvelope, MobilityDomain, SpaceZoneId};

use crate::dict::{
    ChannelContribution, CommsBearerKind, EffectChannelId, EmconLevel, Identifier, PostureState,
    ProtectedStatus, ProvenanceMeta, RoEPolicy, SensorDomain, SubsystemMask, SymbolTemplateSpec,
};
use crate::hash::ContentHash;
use crate::props::PropertyBag;
use crate::SchemaError;

/// Maximum number of effector slots per entity, matching the 32-bit `trigger_effector_mask: uint32`
/// wire contract in `proto/our_protocol.proto` (`ControlInput.trigger_effector_mask`).
pub const MAX_EFFECTORS_PER_ENTITY: usize = 32;

/// Cryptographic domain-separation prefix for canonical `EntityTemplate` SHA-256 hashing.
const TEMPLATE_HASH_DOMAIN_TAG: &[u8] = b"OUR_ENTITY_TEMPLATE_V1\0";

#[inline]
fn validate_pos_f32(val: f32, field: &'static str) -> Result<f32, SchemaError> {
    if !val.is_finite() || val <= 0.0 {
        return Err(SchemaError::InvalidNumericField {
            field,
            reason: "must be finite and strictly positive (> 0.0)",
        });
    }
    Ok(canonicalize_f32(val))
}

#[inline]
fn validate_nonneg_f32(val: f32, field: &'static str) -> Result<f32, SchemaError> {
    if !val.is_finite() || val < 0.0 {
        return Err(SchemaError::InvalidNumericField {
            field,
            reason: "must be finite and non-negative (>= 0.0)",
        });
    }
    Ok(canonicalize_f32(val))
}

#[inline]
fn validate_ratio_open_zero_closed_one_f32(
    val: f32,
    field: &'static str,
) -> Result<f32, SchemaError> {
    if !val.is_finite() || val <= 0.0 || val > 1.0 {
        return Err(SchemaError::InvalidNumericField {
            field,
            reason: "must be finite and in (0.0, 1.0]",
        });
    }
    Ok(canonicalize_f32(val))
}

#[inline]
fn validate_ratio_strict_open_f32(val: f32, field: &'static str) -> Result<f32, SchemaError> {
    if !val.is_finite() || val <= 0.0 || val >= 1.0 {
        return Err(SchemaError::InvalidNumericField {
            field,
            reason: "must be finite and strictly inside (0.0, 1.0)",
        });
    }
    Ok(canonicalize_f32(val))
}

#[inline]
fn ensure_unique_ids<'a>(
    ids: impl IntoIterator<Item = &'a Identifier>,
    collection: &'static str,
) -> Result<(), SchemaError> {
    let mut seen = BTreeSet::new();
    for id in ids {
        if !seen.insert(id.as_str()) {
            return Err(SchemaError::DuplicateIdentifier {
                collection,
                id: id.as_str().to_owned(),
            });
        }
    }
    Ok(())
}

#[inline]
const fn mobility_domain_rank(domain: MobilityDomain) -> u8 {
    match domain {
        MobilityDomain::Air => 0,
        MobilityDomain::Ground => 1,
        MobilityDomain::Surface => 2,
        MobilityDomain::Subsurface => 3,
        MobilityDomain::Space => 4,
    }
}

// ============================================================================
// Layer 0 Atomic Component Specifications
// ============================================================================

/// Mandatory identity & IHL protection classification (`DOMAIN_AND_DATA_MODEL.md §3.1`).
///
/// Runtime `entity_id` and `faction_id` are assigned at instance spawn; `ProvenanceKind` is
/// derived directly from `EntityTemplate::provenance()` to avoid redundant dual fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IdentitySpec {
    pub protected_status: ProtectedStatus,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawTransformSpec {
    default_space_zone: SpaceZoneId,
    bounding_radius_m: f32,
}

/// Spatial presence specification (`TransformECEF` + bounding sphere radius in meters).
///
/// Pure logical/cyber entities may omit `TransformSpec`; any physical entity (including static
/// radar installations or civilian buildings) mounts `TransformSpec` without requiring `KinematicsSpec`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawTransformSpec")]
pub struct TransformSpec {
    default_space_zone: SpaceZoneId,
    bounding_radius_m: f32,
}

impl TryFrom<RawTransformSpec> for TransformSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawTransformSpec) -> Result<Self, Self::Error> {
        Self::try_new(raw.default_space_zone, raw.bounding_radius_m)
    }
}

impl TransformSpec {
    pub fn try_new(
        default_space_zone: SpaceZoneId,
        bounding_radius_m: f32,
    ) -> Result<Self, SchemaError> {
        Ok(Self {
            default_space_zone,
            bounding_radius_m: validate_pos_f32(
                bounding_radius_m,
                "TransformSpec.bounding_radius_m",
            )?,
        })
    }

    #[inline]
    pub const fn default_space_zone(&self) -> SpaceZoneId {
        self.default_space_zone
    }

    #[inline]
    pub const fn bounding_radius_m(&self) -> f32 {
        self.bounding_radius_m
    }
}

/// Second-order mobility domain and physical envelope (`DOMAIN_AND_DATA_MODEL.md §3.1`).
///
/// Static structures omit `KinematicsSpec` completely so the kinematics integration system never
/// iterates over them. `KinematicEnvelope` already enforces private fields and `#[serde(try_from)]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KinematicsSpec {
    domain: MobilityDomain,
    envelope: KinematicEnvelope,
}

impl KinematicsSpec {
    #[inline]
    pub const fn new(domain: MobilityDomain, envelope: KinematicEnvelope) -> Self {
        Self { domain, envelope }
    }

    #[inline]
    pub const fn domain(&self) -> MobilityDomain {
        self.domain
    }

    #[inline]
    pub const fn envelope(&self) -> &KinematicEnvelope {
        &self.envelope
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawChannelResistance {
    vulnerability_mult: f32,
    affected_subsystems: SubsystemMask,
    subsystem_impair_threshold: f32,
}

/// Target vulnerability & 5-axis subsystem mapping for a specific `EffectChannelId`
/// (`DOMAIN_AND_DATA_MODEL.md §3.1–§3.2`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawChannelResistance")]
pub struct ChannelResistance {
    vulnerability_mult: f32,
    affected_subsystems: SubsystemMask,
    subsystem_impair_threshold: f32,
}

impl TryFrom<RawChannelResistance> for ChannelResistance {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawChannelResistance) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.vulnerability_mult,
            raw.affected_subsystems,
            raw.subsystem_impair_threshold,
        )
    }
}

impl ChannelResistance {
    pub fn try_new(
        vulnerability_mult: f32,
        affected_subsystems: SubsystemMask,
        subsystem_impair_threshold: f32,
    ) -> Result<Self, SchemaError> {
        Ok(Self {
            vulnerability_mult: validate_nonneg_f32(
                vulnerability_mult,
                "ChannelResistance.vulnerability_mult",
            )?,
            affected_subsystems,
            subsystem_impair_threshold: validate_ratio_open_zero_closed_one_f32(
                subsystem_impair_threshold,
                "ChannelResistance.subsystem_impair_threshold",
            )?,
        })
    }

    #[inline]
    pub const fn vulnerability_mult(&self) -> f32 {
        self.vulnerability_mult
    }

    #[inline]
    pub const fn affected_subsystems(&self) -> SubsystemMask {
        self.affected_subsystems
    }

    #[inline]
    pub const fn subsystem_impair_threshold(&self) -> f32 {
        self.subsystem_impair_threshold
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawIntegritySpec {
    max_structural_hp: f32,
    #[serde(default)]
    resistance_profile: BTreeMap<EffectChannelId, ChannelResistance>,
}

/// Structural integrity baseline & deterministic `BTreeMap` multi-channel resistance profile
/// (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawIntegritySpec")]
pub struct IntegritySpec {
    max_structural_hp: f32,
    resistance_profile: BTreeMap<EffectChannelId, ChannelResistance>,
}

impl TryFrom<RawIntegritySpec> for IntegritySpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawIntegritySpec) -> Result<Self, Self::Error> {
        Self::try_new(raw.max_structural_hp, raw.resistance_profile)
    }
}

impl IntegritySpec {
    pub fn try_new(
        max_structural_hp: f32,
        resistance_profile: BTreeMap<EffectChannelId, ChannelResistance>,
    ) -> Result<Self, SchemaError> {
        Ok(Self {
            max_structural_hp: validate_pos_f32(
                max_structural_hp,
                "IntegritySpec.max_structural_hp",
            )?,
            resistance_profile,
        })
    }

    #[inline]
    pub const fn max_structural_hp(&self) -> f32 {
        self.max_structural_hp
    }

    #[inline]
    pub const fn resistance_profile(&self) -> &BTreeMap<EffectChannelId, ChannelResistance> {
        &self.resistance_profile
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawPostureSpec {
    default_posture: PostureState,
    #[serde(default)]
    deploy_transition_ticks: u32,
    stealth_signature_mult: f32,
    stealth_speed_mult: f32,
}

/// Tactical operational posture transitions and stealth trade-offs (`DOMAIN_AND_DATA_MODEL.md §3.1`,
/// `ROADMAP.md §1.2d`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawPostureSpec")]
pub struct PostureSpec {
    default_posture: PostureState,
    deploy_transition_ticks: u32,
    stealth_signature_mult: f32,
    stealth_speed_mult: f32,
}

impl TryFrom<RawPostureSpec> for PostureSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawPostureSpec) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.default_posture,
            raw.deploy_transition_ticks,
            raw.stealth_signature_mult,
            raw.stealth_speed_mult,
        )
    }
}

impl PostureSpec {
    pub fn try_new(
        default_posture: PostureState,
        deploy_transition_ticks: u32,
        stealth_signature_mult: f32,
        stealth_speed_mult: f32,
    ) -> Result<Self, SchemaError> {
        Ok(Self {
            default_posture,
            deploy_transition_ticks,
            stealth_signature_mult: validate_ratio_open_zero_closed_one_f32(
                stealth_signature_mult,
                "PostureSpec.stealth_signature_mult",
            )?,
            stealth_speed_mult: validate_ratio_open_zero_closed_one_f32(
                stealth_speed_mult,
                "PostureSpec.stealth_speed_mult",
            )?,
        })
    }

    #[inline]
    pub const fn default_posture(&self) -> PostureState {
        self.default_posture
    }

    #[inline]
    pub const fn deploy_transition_ticks(&self) -> u32 {
        self.deploy_transition_ticks
    }

    #[inline]
    pub const fn stealth_signature_mult(&self) -> f32 {
        self.stealth_signature_mult
    }

    #[inline]
    pub const fn stealth_speed_mult(&self) -> f32 {
        self.stealth_speed_mult
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawDecoyEmitterSpec {
    spoofed_rcs_m2: f32,
    spoofed_em_emission: f32,
    spoofed_function_code: Identifier,
}

/// Electromagnetic / radar decoy payload spoofing a higher-value platform in enemy `Observed`
/// tracks (`INFO_WAR_AND_COMMS.md §2.2`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawDecoyEmitterSpec")]
pub struct DecoyEmitterSpec {
    spoofed_rcs_m2: f32,
    spoofed_em_emission: f32,
    spoofed_function_code: Identifier,
}

impl TryFrom<RawDecoyEmitterSpec> for DecoyEmitterSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawDecoyEmitterSpec) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.spoofed_rcs_m2,
            raw.spoofed_em_emission,
            raw.spoofed_function_code,
        )
    }
}

impl DecoyEmitterSpec {
    pub fn try_new(
        spoofed_rcs_m2: f32,
        spoofed_em_emission: f32,
        spoofed_function_code: Identifier,
    ) -> Result<Self, SchemaError> {
        let rcs = validate_nonneg_f32(spoofed_rcs_m2, "DecoyEmitterSpec.spoofed_rcs_m2")?;
        let em = validate_nonneg_f32(spoofed_em_emission, "DecoyEmitterSpec.spoofed_em_emission")?;
        if rcs == 0.0 && em == 0.0 {
            return Err(SchemaError::InvalidNumericField {
                field: "DecoyEmitterSpec",
                reason: "at least one of spoofed_rcs_m2 or spoofed_em_emission must be > 0.0",
            });
        }
        Ok(Self {
            spoofed_rcs_m2: rcs,
            spoofed_em_emission: em,
            spoofed_function_code,
        })
    }

    #[inline]
    pub const fn spoofed_rcs_m2(&self) -> f32 {
        self.spoofed_rcs_m2
    }

    #[inline]
    pub const fn spoofed_em_emission(&self) -> f32 {
        self.spoofed_em_emission
    }

    #[inline]
    pub fn spoofed_function_code(&self) -> &Identifier {
        &self.spoofed_function_code
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawSignaturesSpec {
    radar_cross_section_m2: f32,
    electro_optical_ir_sig: f32,
    acoustic_sig: f32,
    em_passive_emission: f32,
    #[serde(default)]
    decoy_emitter: Option<DecoyEmitterSpec>,
}

/// Authoritative multi-spectral observability signatures (`DOMAIN_AND_DATA_MODEL.md §3.1`,
/// `REQUIREMENTS.md §3.2.4` Lesson 9).
///
/// `acoustic_sig` drives kernel `SensorDomain::Acoustic` detection (underwater sonar & anti-UAV
/// acoustic arrays) and is strictly separated from decorative `PresentationSpec::audio_profile_id`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawSignaturesSpec")]
pub struct SignaturesSpec {
    radar_cross_section_m2: f32,
    electro_optical_ir_sig: f32,
    acoustic_sig: f32,
    em_passive_emission: f32,
    decoy_emitter: Option<DecoyEmitterSpec>,
}

impl TryFrom<RawSignaturesSpec> for SignaturesSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawSignaturesSpec) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.radar_cross_section_m2,
            raw.electro_optical_ir_sig,
            raw.acoustic_sig,
            raw.em_passive_emission,
            raw.decoy_emitter,
        )
    }
}

impl SignaturesSpec {
    pub fn try_new(
        radar_cross_section_m2: f32,
        electro_optical_ir_sig: f32,
        acoustic_sig: f32,
        em_passive_emission: f32,
        decoy_emitter: Option<DecoyEmitterSpec>,
    ) -> Result<Self, SchemaError> {
        Ok(Self {
            radar_cross_section_m2: validate_nonneg_f32(
                radar_cross_section_m2,
                "SignaturesSpec.radar_cross_section_m2",
            )?,
            electro_optical_ir_sig: validate_nonneg_f32(
                electro_optical_ir_sig,
                "SignaturesSpec.electro_optical_ir_sig",
            )?,
            acoustic_sig: validate_nonneg_f32(acoustic_sig, "SignaturesSpec.acoustic_sig")?,
            em_passive_emission: validate_nonneg_f32(
                em_passive_emission,
                "SignaturesSpec.em_passive_emission",
            )?,
            decoy_emitter,
        })
    }

    #[inline]
    pub const fn radar_cross_section_m2(&self) -> f32 {
        self.radar_cross_section_m2
    }

    #[inline]
    pub const fn electro_optical_ir_sig(&self) -> f32 {
        self.electro_optical_ir_sig
    }

    #[inline]
    pub const fn acoustic_sig(&self) -> f32 {
        self.acoustic_sig
    }

    #[inline]
    pub const fn em_passive_emission(&self) -> f32 {
        self.em_passive_emission
    }

    #[inline]
    pub const fn decoy_emitter(&self) -> Option<&DecoyEmitterSpec> {
        self.decoy_emitter.as_ref()
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawCommsBearerSpec {
    bearer_id: Identifier,
    kind: CommsBearerKind,
    max_range_m: f32,
    max_bandwidth_bps: u64,
    requires_los: bool,
}

/// Layer-1 physical communications bearer (`INFO_WAR_AND_COMMS.md §1, §3`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawCommsBearerSpec")]
pub struct CommsBearerSpec {
    bearer_id: Identifier,
    kind: CommsBearerKind,
    max_range_m: f32,
    max_bandwidth_bps: u64,
    requires_los: bool,
}

impl TryFrom<RawCommsBearerSpec> for CommsBearerSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawCommsBearerSpec) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.bearer_id,
            raw.kind,
            raw.max_range_m,
            raw.max_bandwidth_bps,
            raw.requires_los,
        )
    }
}

impl CommsBearerSpec {
    pub fn try_new(
        bearer_id: Identifier,
        kind: CommsBearerKind,
        max_range_m: f32,
        max_bandwidth_bps: u64,
        requires_los: bool,
    ) -> Result<Self, SchemaError> {
        if max_bandwidth_bps == 0 {
            return Err(SchemaError::InvalidNumericField {
                field: "CommsBearerSpec.max_bandwidth_bps",
                reason: "must be strictly positive (> 0 bps)",
            });
        }
        Ok(Self {
            bearer_id,
            kind,
            max_range_m: validate_pos_f32(max_range_m, "CommsBearerSpec.max_range_m")?,
            max_bandwidth_bps,
            requires_los,
        })
    }

    #[inline]
    pub fn bearer_id(&self) -> &Identifier {
        &self.bearer_id
    }

    #[inline]
    pub const fn kind(&self) -> CommsBearerKind {
        self.kind
    }

    #[inline]
    pub const fn max_range_m(&self) -> f32 {
        self.max_range_m
    }

    #[inline]
    pub const fn max_bandwidth_bps(&self) -> u64 {
        self.max_bandwidth_bps
    }

    #[inline]
    pub const fn requires_los(&self) -> bool {
        self.requires_los
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawCommsSpec {
    #[serde(default)]
    bearers: Vec<CommsBearerSpec>,
    #[serde(default)]
    default_tdl_nets: BTreeSet<Identifier>,
    #[serde(default)]
    default_emcon: EmconLevel,
    #[serde(default)]
    is_relay_capable: bool,
    #[serde(default)]
    max_relay_hops: u8,
    #[serde(default)]
    gnss_drift_rate_mps: f32,
    #[serde(default)]
    has_visual_terrain_matching: bool,
}

/// Physical bearers (Layer 1), logical Tactical Data Link memberships (Layer 2a), EMCON defaults,
/// multi-hop relay capability, and PNT/GNSS denial navigation attributes (`INFO_WAR_AND_COMMS.md §1–§3`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawCommsSpec")]
pub struct CommsSpec {
    bearers: Vec<CommsBearerSpec>,
    default_tdl_nets: BTreeSet<Identifier>,
    default_emcon: EmconLevel,
    is_relay_capable: bool,
    max_relay_hops: u8,
    gnss_drift_rate_mps: f32,
    has_visual_terrain_matching: bool,
}

impl TryFrom<RawCommsSpec> for CommsSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawCommsSpec) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.bearers,
            raw.default_tdl_nets,
            raw.default_emcon,
            raw.is_relay_capable,
            raw.max_relay_hops,
            raw.gnss_drift_rate_mps,
            raw.has_visual_terrain_matching,
        )
    }
}

impl CommsSpec {
    pub fn try_new(
        bearers: Vec<CommsBearerSpec>,
        default_tdl_nets: BTreeSet<Identifier>,
        default_emcon: EmconLevel,
        is_relay_capable: bool,
        max_relay_hops: u8,
        gnss_drift_rate_mps: f32,
        has_visual_terrain_matching: bool,
    ) -> Result<Self, SchemaError> {
        ensure_unique_ids(bearers.iter().map(|b| &b.bearer_id), "CommsSpec.bearers")?;

        if !default_tdl_nets.is_empty() && bearers.is_empty() {
            return Err(SchemaError::IllegalComponentCombination {
                context: "CommsSpec",
                reason: "logical TDL memberships require at least one physical CommsBearerSpec",
            });
        }
        if is_relay_capable {
            if bearers.is_empty() {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "CommsSpec",
                    reason: "is_relay_capable=true requires at least one physical CommsBearerSpec",
                });
            }
            if max_relay_hops == 0 {
                return Err(SchemaError::InvalidNumericField {
                    field: "CommsSpec.max_relay_hops",
                    reason: "must be >= 1 when is_relay_capable is true",
                });
            }
        } else if max_relay_hops != 0 {
            return Err(SchemaError::InvalidNumericField {
                field: "CommsSpec.max_relay_hops",
                reason: "must be 0 when is_relay_capable is false",
            });
        }

        Ok(Self {
            bearers,
            default_tdl_nets,
            default_emcon,
            is_relay_capable,
            max_relay_hops,
            gnss_drift_rate_mps: validate_nonneg_f32(
                gnss_drift_rate_mps,
                "CommsSpec.gnss_drift_rate_mps",
            )?,
            has_visual_terrain_matching,
        })
    }

    #[inline]
    pub fn bearers(&self) -> &[CommsBearerSpec] {
        &self.bearers
    }

    #[inline]
    pub const fn default_tdl_nets(&self) -> &BTreeSet<Identifier> {
        &self.default_tdl_nets
    }

    #[inline]
    pub const fn default_emcon(&self) -> EmconLevel {
        self.default_emcon
    }

    #[inline]
    pub const fn is_relay_capable(&self) -> bool {
        self.is_relay_capable
    }

    #[inline]
    pub const fn max_relay_hops(&self) -> u8 {
        self.max_relay_hops
    }

    #[inline]
    pub const fn gnss_drift_rate_mps(&self) -> f32 {
        self.gnss_drift_rate_mps
    }

    #[inline]
    pub const fn has_visual_terrain_matching(&self) -> bool {
        self.has_visual_terrain_matching
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawSensorSpec {
    slot_id: Identifier,
    domain: SensorDomain,
    max_range_m: f32,
    fov_rad: f32,
    min_detectable_sig: f32,
    active_emitter: bool,
}

/// Multi-modal sensor mount specification (`DOMAIN_AND_DATA_MODEL.md §3.1` `SensorMount`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawSensorSpec")]
pub struct SensorSpec {
    slot_id: Identifier,
    domain: SensorDomain,
    max_range_m: f32,
    fov_rad: f32,
    min_detectable_sig: f32,
    active_emitter: bool,
}

impl TryFrom<RawSensorSpec> for SensorSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawSensorSpec) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.slot_id,
            raw.domain,
            raw.max_range_m,
            raw.fov_rad,
            raw.min_detectable_sig,
            raw.active_emitter,
        )
    }
}

impl SensorSpec {
    pub fn try_new(
        slot_id: Identifier,
        domain: SensorDomain,
        max_range_m: f32,
        fov_rad: f32,
        min_detectable_sig: f32,
        active_emitter: bool,
    ) -> Result<Self, SchemaError> {
        if !fov_rad.is_finite() || fov_rad <= 0.0 || fov_rad > TAU {
            return Err(SchemaError::InvalidNumericField {
                field: "SensorSpec.fov_rad",
                reason: "must be finite and in (0.0, 2*PI]",
            });
        }
        match (domain, active_emitter) {
            (SensorDomain::ActiveRadar, false) => {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "SensorSpec",
                    reason: "SensorDomain::ActiveRadar must have active_emitter = true",
                });
            }
            (SensorDomain::PassiveEsm, true) => {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "SensorSpec",
                    reason: "SensorDomain::PassiveEsm must have active_emitter = false",
                });
            }
            _ => {}
        }

        Ok(Self {
            slot_id,
            domain,
            max_range_m: validate_pos_f32(max_range_m, "SensorSpec.max_range_m")?,
            fov_rad: canonicalize_f32(fov_rad),
            min_detectable_sig: validate_pos_f32(
                min_detectable_sig,
                "SensorSpec.min_detectable_sig",
            )?,
            active_emitter,
        })
    }

    #[inline]
    pub fn slot_id(&self) -> &Identifier {
        &self.slot_id
    }

    #[inline]
    pub const fn domain(&self) -> SensorDomain {
        self.domain
    }

    #[inline]
    pub const fn max_range_m(&self) -> f32 {
        self.max_range_m
    }

    #[inline]
    pub const fn fov_rad(&self) -> f32 {
        self.fov_rad
    }

    #[inline]
    pub const fn min_detectable_sig(&self) -> f32 {
        self.min_detectable_sig
    }

    #[inline]
    pub const fn active_emitter(&self) -> bool {
        self.active_emitter
    }
}

/// Abstract non-classified kinematic trajectory geometry (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum TrajectoryProfileKind {
    StraightLine,
    BallisticArc,
    GuidedCruise,
    TerminalDive,
}

#[derive(Deserialize)]
enum RawSpatialVolumeSpec {
    Sphere { radius_m: f32 },
    Cylinder { radius_m: f32, half_height_m: f32 },
    ConeSector { range_m: f32, half_angle_rad: f32 },
}

/// 3D geometric shape of an AOE or persistent effect volume (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawSpatialVolumeSpec")]
pub enum SpatialVolumeSpec {
    Sphere { radius_m: f32 },
    Cylinder { radius_m: f32, half_height_m: f32 },
    ConeSector { range_m: f32, half_angle_rad: f32 },
}

impl TryFrom<RawSpatialVolumeSpec> for SpatialVolumeSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawSpatialVolumeSpec) -> Result<Self, Self::Error> {
        let candidate = match raw {
            RawSpatialVolumeSpec::Sphere { radius_m } => Self::Sphere { radius_m },
            RawSpatialVolumeSpec::Cylinder {
                radius_m,
                half_height_m,
            } => Self::Cylinder {
                radius_m,
                half_height_m,
            },
            RawSpatialVolumeSpec::ConeSector {
                range_m,
                half_angle_rad,
            } => Self::ConeSector {
                range_m,
                half_angle_rad,
            },
        };
        candidate.validate_and_canonicalize()
    }
}

impl SpatialVolumeSpec {
    pub fn validate_and_canonicalize(self) -> Result<Self, SchemaError> {
        match self {
            Self::Sphere { radius_m } => Ok(Self::Sphere {
                radius_m: validate_pos_f32(radius_m, "SpatialVolumeSpec::Sphere.radius_m")?,
            }),
            Self::Cylinder {
                radius_m,
                half_height_m,
            } => Ok(Self::Cylinder {
                radius_m: validate_pos_f32(radius_m, "SpatialVolumeSpec::Cylinder.radius_m")?,
                half_height_m: validate_pos_f32(
                    half_height_m,
                    "SpatialVolumeSpec::Cylinder.half_height_m",
                )?,
            }),
            Self::ConeSector {
                range_m,
                half_angle_rad,
            } => {
                if !half_angle_rad.is_finite() || half_angle_rad <= 0.0 || half_angle_rad > PI {
                    return Err(SchemaError::InvalidNumericField {
                        field: "SpatialVolumeSpec::ConeSector.half_angle_rad",
                        reason: "must be finite and in (0.0, PI]",
                    });
                }
                Ok(Self::ConeSector {
                    range_m: validate_pos_f32(range_m, "SpatialVolumeSpec::ConeSector.range_m")?,
                    half_angle_rad: canonicalize_f32(half_angle_rad),
                })
            }
        }
    }
}

#[derive(Deserialize)]
enum RawEffectDeliverySpec {
    DirectLine,
    Trajectory {
        profile: TrajectoryProfileKind,
        cruise_speed_mps: f32,
        cep_m: f32,
    },
    PersistentVolume {
        geometry: SpatialVolumeSpec,
        duration_ticks: u32,
        pulse_interval_ticks: u32,
    },
}

/// Effect delivery geometry (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawEffectDeliverySpec")]
pub enum EffectDeliverySpec {
    /// Instantaneous / line-of-sight beam, dazzler, directional jammer, or short-range supply rig.
    DirectLine,
    /// Non-classified kinematic flight profile producing `TrajectorySpec` + `ImpactZone`.
    Trajectory {
        profile: TrajectoryProfileKind,
        cruise_speed_mps: f32,
        cep_m: f32,
    },
    /// Spawns an `ActiveEffectVolume` evaluated periodically every `pulse_interval_ticks`.
    PersistentVolume {
        geometry: SpatialVolumeSpec,
        duration_ticks: u32,
        pulse_interval_ticks: u32,
    },
}

impl TryFrom<RawEffectDeliverySpec> for EffectDeliverySpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawEffectDeliverySpec) -> Result<Self, Self::Error> {
        let candidate = match raw {
            RawEffectDeliverySpec::DirectLine => Self::DirectLine,
            RawEffectDeliverySpec::Trajectory {
                profile,
                cruise_speed_mps,
                cep_m,
            } => Self::Trajectory {
                profile,
                cruise_speed_mps,
                cep_m,
            },
            RawEffectDeliverySpec::PersistentVolume {
                geometry,
                duration_ticks,
                pulse_interval_ticks,
            } => Self::PersistentVolume {
                geometry,
                duration_ticks,
                pulse_interval_ticks,
            },
        };
        candidate.validate_and_canonicalize()
    }
}

impl EffectDeliverySpec {
    pub fn validate_and_canonicalize(self) -> Result<Self, SchemaError> {
        match self {
            Self::DirectLine => Ok(Self::DirectLine),
            Self::Trajectory {
                profile,
                cruise_speed_mps,
                cep_m,
            } => Ok(Self::Trajectory {
                profile,
                cruise_speed_mps: validate_pos_f32(
                    cruise_speed_mps,
                    "EffectDeliverySpec::Trajectory.cruise_speed_mps",
                )?,
                cep_m: validate_nonneg_f32(cep_m, "EffectDeliverySpec::Trajectory.cep_m")?,
            }),
            Self::PersistentVolume {
                geometry,
                duration_ticks,
                pulse_interval_ticks,
            } => {
                if duration_ticks == 0 {
                    return Err(SchemaError::InvalidNumericField {
                        field: "EffectDeliverySpec::PersistentVolume.duration_ticks",
                        reason: "must be >= 1 tick",
                    });
                }
                if pulse_interval_ticks == 0 || pulse_interval_ticks > duration_ticks {
                    return Err(SchemaError::InvalidNumericField {
                        field: "EffectDeliverySpec::PersistentVolume.pulse_interval_ticks",
                        reason: "must be in 1..=duration_ticks",
                    });
                }
                Ok(Self::PersistentVolume {
                    geometry: geometry.validate_and_canonicalize()?,
                    duration_ticks,
                    pulse_interval_ticks,
                })
            }
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawCoverageSpec {
    min_range_m: f32,
    max_range_m: f32,
    sector_fov_rad: f32,
}

/// Engagement / projection envelope of an `EffectorSpec`, also feeding `CoverageMergePolicy`
/// (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawCoverageSpec")]
pub struct CoverageSpec {
    min_range_m: f32,
    max_range_m: f32,
    sector_fov_rad: f32,
}

impl TryFrom<RawCoverageSpec> for CoverageSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawCoverageSpec) -> Result<Self, Self::Error> {
        Self::try_new(raw.min_range_m, raw.max_range_m, raw.sector_fov_rad)
    }
}

impl CoverageSpec {
    pub fn try_new(
        min_range_m: f32,
        max_range_m: f32,
        sector_fov_rad: f32,
    ) -> Result<Self, SchemaError> {
        let min_r = validate_nonneg_f32(min_range_m, "CoverageSpec.min_range_m")?;
        let max_r = validate_pos_f32(max_range_m, "CoverageSpec.max_range_m")?;
        if min_r >= max_r {
            return Err(SchemaError::InvalidNumericField {
                field: "CoverageSpec.max_range_m",
                reason: "must be strictly greater than min_range_m",
            });
        }
        if !sector_fov_rad.is_finite() || sector_fov_rad <= 0.0 || sector_fov_rad > TAU {
            return Err(SchemaError::InvalidNumericField {
                field: "CoverageSpec.sector_fov_rad",
                reason: "must be finite and in (0.0, 2*PI]",
            });
        }
        Ok(Self {
            min_range_m: min_r,
            max_range_m: max_r,
            sector_fov_rad: canonicalize_f32(sector_fov_rad),
        })
    }

    #[inline]
    pub const fn min_range_m(&self) -> f32 {
        self.min_range_m
    }

    #[inline]
    pub const fn max_range_m(&self) -> f32 {
        self.max_range_m
    }

    #[inline]
    pub const fn sector_fov_rad(&self) -> f32 {
        self.sector_fov_rad
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawResourceCost {
    resource_id: Identifier,
    amount: f32,
}

/// Per-activation resource consumption of an `EffectorSpec` (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawResourceCost")]
pub struct ResourceCost {
    resource_id: Identifier,
    amount: f32,
}

impl TryFrom<RawResourceCost> for ResourceCost {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawResourceCost) -> Result<Self, Self::Error> {
        Self::try_new(raw.resource_id, raw.amount)
    }
}

impl ResourceCost {
    pub fn try_new(resource_id: Identifier, amount: f32) -> Result<Self, SchemaError> {
        Ok(Self {
            resource_id,
            amount: validate_pos_f32(amount, "ResourceCost.amount")?,
        })
    }

    #[inline]
    pub fn resource_id(&self) -> &Identifier {
        &self.resource_id
    }

    #[inline]
    pub const fn amount(&self) -> f32 {
        self.amount
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawEffectorSpec {
    slot_id: Identifier,
    delivery: EffectDeliverySpec,
    channels: Vec<ChannelContribution>,
    coverage: CoverageSpec,
    #[serde(default)]
    cost_per_use: Option<ResourceCost>,
    #[serde(default)]
    cooldown_ticks: u32,
}

/// Multi-channel effector slot specification (`DOMAIN_AND_DATA_MODEL.md §3.2` `EffectorSlot`)
/// uniformly expressing kinetic/blast effectors, EW jammers, optical dazzlers, area-denial fields,
/// or logistics supply/repair rigs without hardcoding weapon classes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawEffectorSpec")]
pub struct EffectorSpec {
    slot_id: Identifier,
    delivery: EffectDeliverySpec,
    channels: Vec<ChannelContribution>,
    coverage: CoverageSpec,
    cost_per_use: Option<ResourceCost>,
    cooldown_ticks: u32,
}

impl TryFrom<RawEffectorSpec> for EffectorSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawEffectorSpec) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.slot_id,
            raw.delivery,
            raw.channels,
            raw.coverage,
            raw.cost_per_use,
            raw.cooldown_ticks,
        )
    }
}

impl EffectorSpec {
    pub fn try_new(
        slot_id: Identifier,
        delivery: EffectDeliverySpec,
        channels: Vec<ChannelContribution>,
        coverage: CoverageSpec,
        cost_per_use: Option<ResourceCost>,
        cooldown_ticks: u32,
    ) -> Result<Self, SchemaError> {
        if channels.is_empty() {
            return Err(SchemaError::EmptyCollection {
                collection: "EffectorSpec.channels",
                reason: "an effector must emit at least one ChannelContribution",
            });
        }
        let mut seen_channels = BTreeSet::new();
        for contrib in &channels {
            if !seen_channels.insert(contrib.channel().as_str()) {
                return Err(SchemaError::DuplicateIdentifier {
                    collection: "EffectorSpec.channels",
                    id: contrib.channel().as_str().to_owned(),
                });
            }
        }
        Ok(Self {
            slot_id,
            delivery: delivery.validate_and_canonicalize()?,
            channels,
            coverage,
            cost_per_use,
            cooldown_ticks,
        })
    }

    #[inline]
    pub fn slot_id(&self) -> &Identifier {
        &self.slot_id
    }

    #[inline]
    pub const fn delivery(&self) -> EffectDeliverySpec {
        self.delivery
    }

    #[inline]
    pub fn channels(&self) -> &[ChannelContribution] {
        &self.channels
    }

    #[inline]
    pub const fn coverage(&self) -> &CoverageSpec {
        &self.coverage
    }

    #[inline]
    pub const fn cost_per_use(&self) -> Option<&ResourceCost> {
        self.cost_per_use.as_ref()
    }

    #[inline]
    pub const fn cooldown_ticks(&self) -> u32 {
        self.cooldown_ticks
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawResourcePoolSpec {
    id: Identifier,
    max: f32,
    initial: f32,
    regen_per_sec: f32,
}

/// Generic resource pool specification (`DOMAIN_AND_DATA_MODEL.md §3.1` `ResourcePool`, e.g.,
/// battery energy, fuel, munition canisters, or repair supplies).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawResourcePoolSpec")]
pub struct ResourcePoolSpec {
    id: Identifier,
    max: f32,
    initial: f32,
    regen_per_sec: f32,
}

impl TryFrom<RawResourcePoolSpec> for ResourcePoolSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawResourcePoolSpec) -> Result<Self, Self::Error> {
        Self::try_new(raw.id, raw.max, raw.initial, raw.regen_per_sec)
    }
}

impl ResourcePoolSpec {
    pub fn try_new(
        id: Identifier,
        max: f32,
        initial: f32,
        regen_per_sec: f32,
    ) -> Result<Self, SchemaError> {
        let max_val = validate_pos_f32(max, "ResourcePoolSpec.max")?;
        let init_val = validate_nonneg_f32(initial, "ResourcePoolSpec.initial")?;
        if init_val > max_val {
            return Err(SchemaError::InvalidNumericField {
                field: "ResourcePoolSpec.initial",
                reason: "initial resource amount cannot exceed max capacity",
            });
        }
        Ok(Self {
            id,
            max: max_val,
            initial: init_val,
            regen_per_sec: validate_nonneg_f32(regen_per_sec, "ResourcePoolSpec.regen_per_sec")?,
        })
    }

    #[inline]
    pub fn id(&self) -> &Identifier {
        &self.id
    }

    #[inline]
    pub const fn max(&self) -> f32 {
        self.max
    }

    #[inline]
    pub const fn initial(&self) -> f32 {
        self.initial
    }

    #[inline]
    pub const fn regen_per_sec(&self) -> f32 {
        self.regen_per_sec
    }
}

/// Named control seat specification (`DOMAIN_AND_DATA_MODEL.md §3.3` `ControlSlot`,
/// `REQUIREMENTS.md §5.1`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ControlSlotSpec {
    pub slot_id: Identifier,
    pub fallback_bot_id: Identifier,
    #[serde(default)]
    pub default_onboard_ai_id: Option<Identifier>,
    #[serde(default)]
    pub allow_remote_takeover: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawCarrierBaySpec {
    capacity: u32,
    allowed_domains: Vec<MobilityDomain>,
}

/// Mothership / carrier embarkation bay specification (`DOMAIN_AND_DATA_MODEL.md §3.1`
/// `CarrierBayComponent`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(try_from = "RawCarrierBaySpec")]
pub struct CarrierBaySpec {
    capacity: u32,
    allowed_domains: Vec<MobilityDomain>,
}

impl TryFrom<RawCarrierBaySpec> for CarrierBaySpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawCarrierBaySpec) -> Result<Self, Self::Error> {
        Self::try_new(raw.capacity, raw.allowed_domains)
    }
}

impl CarrierBaySpec {
    pub fn try_new(
        capacity: u32,
        mut allowed_domains: Vec<MobilityDomain>,
    ) -> Result<Self, SchemaError> {
        if capacity == 0 {
            return Err(SchemaError::InvalidNumericField {
                field: "CarrierBaySpec.capacity",
                reason: "must be >= 1 embarked unit",
            });
        }
        if allowed_domains.is_empty() {
            return Err(SchemaError::EmptyCollection {
                collection: "CarrierBaySpec.allowed_domains",
                reason: "carrier bay must allow at least one MobilityDomain",
            });
        }
        // Canonical sort & deduplication so `{Surface, Air}` and `{Air, Surface}` produce
        // bit-identical `ContentHash`es.
        allowed_domains.sort_by_key(|&d| mobility_domain_rank(d));
        allowed_domains.dedup();
        Ok(Self {
            capacity,
            allowed_domains,
        })
    }

    #[inline]
    pub const fn capacity(&self) -> u32 {
        self.capacity
    }

    #[inline]
    pub fn allowed_domains(&self) -> &[MobilityDomain] {
        &self.allowed_domains
    }
}

// ============================================================================
// ComponentBundle (Cross-Component Validated Composition)
// ============================================================================

/// Declarative input parts for constructing a `ComponentBundle` without God-Struct positional bloat.
///
/// Callers populate only the Layer 0 atomic components an entity actually mounts and leave the
/// rest at `..Default::default()`.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ComponentBundleParts {
    pub identity: IdentitySpec,
    pub transform: Option<TransformSpec>,
    pub kinematics: Option<KinematicsSpec>,
    pub integrity: Option<IntegritySpec>,
    pub posture: Option<PostureSpec>,
    pub signatures: Option<SignaturesSpec>,
    pub comms: Option<CommsSpec>,
    pub sensors: Vec<SensorSpec>,
    pub effectors: Vec<EffectorSpec>,
    pub resources: Vec<ResourcePoolSpec>,
    pub control_slots: Vec<ControlSlotSpec>,
    pub carrier_bay: Option<CarrierBaySpec>,
    pub default_props: PropertyBag,
}

/// Validated ECS component bundle for an `EntityTemplate` (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "ComponentBundleParts")]
pub struct ComponentBundle {
    identity: IdentitySpec,
    transform: Option<TransformSpec>,
    kinematics: Option<KinematicsSpec>,
    integrity: Option<IntegritySpec>,
    posture: Option<PostureSpec>,
    signatures: Option<SignaturesSpec>,
    comms: Option<CommsSpec>,
    sensors: Vec<SensorSpec>,
    effectors: Vec<EffectorSpec>,
    resources: Vec<ResourcePoolSpec>,
    control_slots: Vec<ControlSlotSpec>,
    carrier_bay: Option<CarrierBaySpec>,
    default_props: PropertyBag,
}

impl TryFrom<ComponentBundleParts> for ComponentBundle {
    type Error = SchemaError;

    #[inline]
    fn try_from(parts: ComponentBundleParts) -> Result<Self, Self::Error> {
        Self::try_new(parts)
    }
}

impl Default for ComponentBundle {
    fn default() -> Self {
        Self::try_new(ComponentBundleParts::default())
            .expect("empty ComponentBundleParts is always valid")
    }
}

impl ComponentBundle {
    pub fn try_new(parts: ComponentBundleParts) -> Result<Self, SchemaError> {
        // 1. Spatial dependency checks: kinematics, sensors, effectors, signatures, and carrier
        //    bays physically exist in 3D space and therefore require `TransformSpec`.
        if parts.transform.is_none() {
            if parts.kinematics.is_some() {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "ComponentBundle",
                    reason: "KinematicsSpec requires TransformSpec",
                });
            }
            if parts.signatures.is_some() {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "ComponentBundle",
                    reason: "SignaturesSpec requires TransformSpec",
                });
            }
            if !parts.sensors.is_empty() {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "ComponentBundle",
                    reason: "SensorSpec mounts require TransformSpec",
                });
            }
            if !parts.effectors.is_empty() {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "ComponentBundle",
                    reason: "EffectorSpec slots require TransformSpec",
                });
            }
            if parts.carrier_bay.is_some() {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "ComponentBundle",
                    reason: "CarrierBaySpec requires TransformSpec",
                });
            }
        }

        // 2. Posture consistency: `PostureState::Transit` ("行軍機動") requires `KinematicsSpec`.
        if let Some(ref posture) = parts.posture {
            if posture.default_posture() == PostureState::Transit && parts.kinematics.is_none() {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "ComponentBundle",
                    reason: "PostureState::Transit default_posture requires KinematicsSpec",
                });
            }
        }

        // 3. Unique slot/pool identifiers & architectural effector bitmask limit (32 bits).
        ensure_unique_ids(
            parts.sensors.iter().map(|s| &s.slot_id),
            "ComponentBundle.sensors",
        )?;
        if parts.effectors.len() > MAX_EFFECTORS_PER_ENTITY {
            return Err(SchemaError::CollectionLimitExceeded {
                collection: "ComponentBundle.effectors",
                len: parts.effectors.len(),
                max: MAX_EFFECTORS_PER_ENTITY,
            });
        }
        ensure_unique_ids(
            parts.effectors.iter().map(|e| &e.slot_id),
            "ComponentBundle.effectors",
        )?;
        ensure_unique_ids(
            parts.resources.iter().map(|r| &r.id),
            "ComponentBundle.resources",
        )?;
        ensure_unique_ids(
            parts.control_slots.iter().map(|c| &c.slot_id),
            "ComponentBundle.control_slots",
        )?;

        // 4. Remote C2 takeover requires physical CommsSpec bearers.
        let any_remote_slot = parts
            .control_slots
            .iter()
            .any(|slot| slot.allow_remote_takeover);
        if any_remote_slot {
            let has_bearers = parts
                .comms
                .as_ref()
                .is_some_and(|comms| !comms.bearers().is_empty());
            if !has_bearers {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "ComponentBundle.control_slots",
                    reason: "allow_remote_takeover=true requires CommsSpec with at least one physical CommsBearerSpec",
                });
            }
        }

        // 5. Effector ResourceCost referential integrity against ResourcePoolSpec.
        for eff in &parts.effectors {
            if let Some(cost) = eff.cost_per_use() {
                let pool = parts
                    .resources
                    .iter()
                    .find(|p| p.id() == cost.resource_id());
                match pool {
                    None => {
                        return Err(SchemaError::DanglingReference {
                            context: "EffectorSpec.cost_per_use",
                            target: cost.resource_id().as_str().to_owned(),
                            reason: "referenced ResourcePoolSpec id does not exist in ComponentBundle.resources",
                        });
                    }
                    Some(p) if p.max() < cost.amount() => {
                        return Err(SchemaError::InvalidNumericField {
                            field: "EffectorSpec.cost_per_use.amount",
                            reason: "cost per activation exceeds referenced ResourcePoolSpec.max",
                        });
                    }
                    Some(_) => {}
                }
            }
        }

        Ok(Self {
            identity: parts.identity,
            transform: parts.transform,
            kinematics: parts.kinematics,
            integrity: parts.integrity,
            posture: parts.posture,
            signatures: parts.signatures,
            comms: parts.comms,
            sensors: parts.sensors,
            effectors: parts.effectors,
            resources: parts.resources,
            control_slots: parts.control_slots,
            carrier_bay: parts.carrier_bay,
            default_props: parts.default_props,
        })
    }

    #[inline]
    pub const fn identity(&self) -> &IdentitySpec {
        &self.identity
    }

    #[inline]
    pub const fn transform(&self) -> Option<&TransformSpec> {
        self.transform.as_ref()
    }

    #[inline]
    pub const fn kinematics(&self) -> Option<&KinematicsSpec> {
        self.kinematics.as_ref()
    }

    #[inline]
    pub const fn integrity(&self) -> Option<&IntegritySpec> {
        self.integrity.as_ref()
    }

    #[inline]
    pub const fn posture(&self) -> Option<&PostureSpec> {
        self.posture.as_ref()
    }

    #[inline]
    pub const fn signatures(&self) -> Option<&SignaturesSpec> {
        self.signatures.as_ref()
    }

    #[inline]
    pub const fn comms(&self) -> Option<&CommsSpec> {
        self.comms.as_ref()
    }

    #[inline]
    pub fn sensors(&self) -> &[SensorSpec] {
        &self.sensors
    }

    #[inline]
    pub fn effectors(&self) -> &[EffectorSpec] {
        &self.effectors
    }

    #[inline]
    pub fn resources(&self) -> &[ResourcePoolSpec] {
        &self.resources
    }

    #[inline]
    pub fn control_slots(&self) -> &[ControlSlotSpec] {
        &self.control_slots
    }

    #[inline]
    pub const fn carrier_bay(&self) -> Option<&CarrierBaySpec> {
        self.carrier_bay.as_ref()
    }

    #[inline]
    pub const fn default_props(&self) -> &PropertyBag {
        &self.default_props
    }
}

// ============================================================================
// BehaviorSpec (Layer 1a Declarative Threshold Rules & Layer 1b Wasm Hook)
// ============================================================================

#[derive(Deserialize)]
enum RawRuleTrigger {
    ResourceRatioBelow {
        resource_id: Identifier,
        threshold_ratio: f32,
    },
    CommsLostTicksExceed {
        ticks: u32,
    },
    StructuralRatioBelow {
        threshold_ratio: f32,
    },
}

/// Layer 1a declarative condition trigger (`DOMAIN_AND_DATA_MODEL.md §2`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawRuleTrigger")]
pub enum RuleTrigger {
    ResourceRatioBelow {
        resource_id: Identifier,
        threshold_ratio: f32,
    },
    CommsLostTicksExceed {
        ticks: u32,
    },
    StructuralRatioBelow {
        threshold_ratio: f32,
    },
}

impl TryFrom<RawRuleTrigger> for RuleTrigger {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawRuleTrigger) -> Result<Self, Self::Error> {
        let candidate = match raw {
            RawRuleTrigger::ResourceRatioBelow {
                resource_id,
                threshold_ratio,
            } => Self::ResourceRatioBelow {
                resource_id,
                threshold_ratio,
            },
            RawRuleTrigger::CommsLostTicksExceed { ticks } => Self::CommsLostTicksExceed { ticks },
            RawRuleTrigger::StructuralRatioBelow { threshold_ratio } => {
                Self::StructuralRatioBelow { threshold_ratio }
            }
        };
        candidate.validate_and_canonicalize()
    }
}

impl RuleTrigger {
    pub fn validate_and_canonicalize(self) -> Result<Self, SchemaError> {
        match self {
            Self::ResourceRatioBelow {
                resource_id,
                threshold_ratio,
            } => Ok(Self::ResourceRatioBelow {
                resource_id,
                threshold_ratio: validate_ratio_strict_open_f32(
                    threshold_ratio,
                    "RuleTrigger::ResourceRatioBelow.threshold_ratio",
                )?,
            }),
            Self::CommsLostTicksExceed { ticks } => {
                if ticks == 0 {
                    return Err(SchemaError::InvalidNumericField {
                        field: "RuleTrigger::CommsLostTicksExceed.ticks",
                        reason: "must be >= 1 tick",
                    });
                }
                Ok(Self::CommsLostTicksExceed { ticks })
            }
            Self::StructuralRatioBelow { threshold_ratio } => Ok(Self::StructuralRatioBelow {
                threshold_ratio: validate_ratio_strict_open_f32(
                    threshold_ratio,
                    "RuleTrigger::StructuralRatioBelow.threshold_ratio",
                )?,
            }),
        }
    }
}

/// Layer 1a declarative response action (`DOMAIN_AND_DATA_MODEL.md §2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RuleAction {
    ReturnToBase,
    SwitchPosture { posture: PostureState },
    SwitchEmcon { level: EmconLevel },
    SwitchRoE { roe: RoEPolicy },
}

/// Single Layer 1a condition-action rule entry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DeclarativeRuleSpec {
    pub rule_id: Identifier,
    pub trigger: RuleTrigger,
    pub action: RuleAction,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawBehaviorSpec {
    #[serde(default)]
    default_roe: RoEPolicy,
    #[serde(default)]
    rules: Vec<DeclarativeRuleSpec>,
    #[serde(default)]
    wasm_policy_hash: Option<ContentHash>,
}

/// Layer 1a declarative rules + optional Layer 1b deterministic `.wasm` sandbox binding
/// (`DOMAIN_AND_DATA_MODEL.md §2, §3.1`, `ROADMAP.md §2.4`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(try_from = "RawBehaviorSpec")]
pub struct BehaviorSpec {
    default_roe: RoEPolicy,
    rules: Vec<DeclarativeRuleSpec>,
    wasm_policy_hash: Option<ContentHash>,
}

impl TryFrom<RawBehaviorSpec> for BehaviorSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawBehaviorSpec) -> Result<Self, Self::Error> {
        Self::try_new(raw.default_roe, raw.rules, raw.wasm_policy_hash)
    }
}

impl BehaviorSpec {
    pub fn try_new(
        default_roe: RoEPolicy,
        mut rules: Vec<DeclarativeRuleSpec>,
        wasm_policy_hash: Option<ContentHash>,
    ) -> Result<Self, SchemaError> {
        ensure_unique_ids(rules.iter().map(|r| &r.rule_id), "BehaviorSpec.rules")?;
        for rule in &mut rules {
            rule.trigger = rule.trigger.clone().validate_and_canonicalize()?;
        }
        if wasm_policy_hash == Some(ContentHash::ZERO) {
            return Err(SchemaError::ZeroContentHash {
                field: "BehaviorSpec.wasm_policy_hash",
            });
        }
        Ok(Self {
            default_roe,
            rules,
            wasm_policy_hash,
        })
    }

    #[inline]
    pub const fn default_roe(&self) -> RoEPolicy {
        self.default_roe
    }

    #[inline]
    pub fn rules(&self) -> &[DeclarativeRuleSpec] {
        &self.rules
    }

    #[inline]
    pub const fn wasm_policy_hash(&self) -> Option<ContentHash> {
        self.wasm_policy_hash
    }
}

// ============================================================================
// PresentationSpec (Pure Decorative Symbology, A0-A5 Proxy/GLB, External Cameras, Spatial Audio)
// ============================================================================

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawCameraMountSpec {
    mount_id: Identifier,
    offset_body_flu_m: [f32; 3],
    default_yaw_pitch_rad: [f32; 2],
    fov_vertical_rad: f32,
}

/// External body-mounted camera viewpoint replacing cockpit interior modeling
/// (`REQUIREMENTS.md §3.2.6`, FLU `+X Forward, +Y Left, +Z Up` body frame).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawCameraMountSpec")]
pub struct CameraMountSpec {
    mount_id: Identifier,
    offset_body_flu_m: [f32; 3],
    default_yaw_pitch_rad: [f32; 2],
    fov_vertical_rad: f32,
}

impl TryFrom<RawCameraMountSpec> for CameraMountSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawCameraMountSpec) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.mount_id,
            raw.offset_body_flu_m,
            raw.default_yaw_pitch_rad,
            raw.fov_vertical_rad,
        )
    }
}

impl CameraMountSpec {
    pub fn try_new(
        mount_id: Identifier,
        offset_body_flu_m: [f32; 3],
        default_yaw_pitch_rad: [f32; 2],
        fov_vertical_rad: f32,
    ) -> Result<Self, SchemaError> {
        if !offset_body_flu_m.iter().all(|v| v.is_finite()) {
            return Err(SchemaError::InvalidNumericField {
                field: "CameraMountSpec.offset_body_flu_m",
                reason: "camera mount body-frame offset coordinates must be finite",
            });
        }
        let [yaw, pitch] = default_yaw_pitch_rad;
        if !yaw.is_finite() || !(-PI..=PI).contains(&yaw) {
            return Err(SchemaError::InvalidNumericField {
                field: "CameraMountSpec.default_yaw_pitch_rad[0]",
                reason: "default yaw must be finite and in [-PI, PI]",
            });
        }
        if !pitch.is_finite() || !(-FRAC_PI_2..=FRAC_PI_2).contains(&pitch) {
            return Err(SchemaError::InvalidNumericField {
                field: "CameraMountSpec.default_yaw_pitch_rad[1]",
                reason: "default pitch must be finite and in [-PI/2, PI/2]",
            });
        }
        if !fov_vertical_rad.is_finite() || fov_vertical_rad < 0.05 || fov_vertical_rad >= PI {
            return Err(SchemaError::InvalidNumericField {
                field: "CameraMountSpec.fov_vertical_rad",
                reason: "vertical FOV must be finite and in [0.05, PI) rad",
            });
        }

        Ok(Self {
            mount_id,
            offset_body_flu_m: offset_body_flu_m.map(canonicalize_f32),
            default_yaw_pitch_rad: [canonicalize_f32(yaw), canonicalize_f32(pitch)],
            fov_vertical_rad: canonicalize_f32(fov_vertical_rad),
        })
    }

    #[inline]
    pub fn mount_id(&self) -> &Identifier {
        &self.mount_id
    }

    #[inline]
    pub const fn offset_body_flu_m(&self) -> [f32; 3] {
        self.offset_body_flu_m
    }

    #[inline]
    pub const fn default_yaw_pitch_rad(&self) -> [f32; 2] {
        self.default_yaw_pitch_rad
    }

    #[inline]
    pub const fn fov_vertical_rad(&self) -> f32 {
        self.fov_vertical_rad
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawPresentationSpec {
    symbol: SymbolTemplateSpec,
    proxy_box_half_extents_m: [f32; 3],
    #[serde(default)]
    glb_asset_hash: Option<ContentHash>,
    #[serde(default)]
    camera_mounts: Vec<CameraMountSpec>,
    #[serde(default)]
    audio_profile_id: Option<Identifier>,
}

/// Pure presentation & `A0–A5` lazy asset binding contract (`DOMAIN_AND_DATA_MODEL.md §3.1, §3.4`,
/// `REQUIREMENTS.md §3.2.1, §3.2.4, §3.2.6`, `AC-025`, `AC-030`).
///
/// Contains zero simulation truth authority: `proxy_box_half_extents_m` guarantees instant `A0/A1`
/// geometric placeholder rendering when `glb_asset_hash` is absent or still streaming.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawPresentationSpec")]
pub struct PresentationSpec {
    symbol: SymbolTemplateSpec,
    proxy_box_half_extents_m: [f32; 3],
    glb_asset_hash: Option<ContentHash>,
    camera_mounts: Vec<CameraMountSpec>,
    audio_profile_id: Option<Identifier>,
}

impl TryFrom<RawPresentationSpec> for PresentationSpec {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawPresentationSpec) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.symbol,
            raw.proxy_box_half_extents_m,
            raw.glb_asset_hash,
            raw.camera_mounts,
            raw.audio_profile_id,
        )
    }
}

impl PresentationSpec {
    pub fn try_new(
        symbol: SymbolTemplateSpec,
        proxy_box_half_extents_m: [f32; 3],
        glb_asset_hash: Option<ContentHash>,
        camera_mounts: Vec<CameraMountSpec>,
        audio_profile_id: Option<Identifier>,
    ) -> Result<Self, SchemaError> {
        let extents = [
            validate_pos_f32(
                proxy_box_half_extents_m[0],
                "PresentationSpec.proxy_box_half_extents_m[0]",
            )?,
            validate_pos_f32(
                proxy_box_half_extents_m[1],
                "PresentationSpec.proxy_box_half_extents_m[1]",
            )?,
            validate_pos_f32(
                proxy_box_half_extents_m[2],
                "PresentationSpec.proxy_box_half_extents_m[2]",
            )?,
        ];
        if glb_asset_hash == Some(ContentHash::ZERO) {
            return Err(SchemaError::ZeroContentHash {
                field: "PresentationSpec.glb_asset_hash",
            });
        }
        ensure_unique_ids(
            camera_mounts.iter().map(|c| &c.mount_id),
            "PresentationSpec.camera_mounts",
        )?;

        Ok(Self {
            symbol,
            proxy_box_half_extents_m: extents,
            glb_asset_hash,
            camera_mounts,
            audio_profile_id,
        })
    }

    #[inline]
    pub const fn symbol(&self) -> &SymbolTemplateSpec {
        &self.symbol
    }

    #[inline]
    pub const fn proxy_box_half_extents_m(&self) -> [f32; 3] {
        self.proxy_box_half_extents_m
    }

    #[inline]
    pub const fn glb_asset_hash(&self) -> Option<ContentHash> {
        self.glb_asset_hash
    }

    #[inline]
    pub fn camera_mounts(&self) -> &[CameraMountSpec] {
        &self.camera_mounts
    }

    #[inline]
    pub const fn audio_profile_id(&self) -> Option<&Identifier> {
        self.audio_profile_id.as_ref()
    }
}

// ============================================================================
// EntityTemplate (Immutable Content-Addressed SHA-256 Template, AC-033)
// ============================================================================

#[derive(Serialize)]
struct CanonicalTemplateHashPayload<'a> {
    logical_id: &'a Identifier,
    version: u32,
    provenance: &'a ProvenanceMeta,
    components: &'a ComponentBundle,
    behavior_spec: &'a BehaviorSpec,
    presentation_spec: &'a PresentationSpec,
}

#[derive(Deserialize)]
struct RawEntityTemplate {
    template_hash: ContentHash,
    logical_id: Identifier,
    version: u32,
    provenance: ProvenanceMeta,
    components: ComponentBundle,
    behavior_spec: BehaviorSpec,
    presentation_spec: PresentationSpec,
}

/// Immutable, content-addressed `EntityTemplate` (`DOMAIN_AND_DATA_MODEL.md §3.1`, `AC-033`).
///
/// Keyed by `template_hash: ContentHash` (SHA-256 over canonical `postcard` bytes) so multiple
/// versions (`v1`, `v2`, ...) of the same `logical_id` can coexist concurrently inside one running
/// simulation session or replay without overwriting each other.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawEntityTemplate")]
pub struct EntityTemplate {
    template_hash: ContentHash,
    logical_id: Identifier,
    version: u32,
    provenance: ProvenanceMeta,
    components: ComponentBundle,
    behavior_spec: BehaviorSpec,
    presentation_spec: PresentationSpec,
}

impl TryFrom<RawEntityTemplate> for EntityTemplate {
    type Error = SchemaError;

    fn try_from(raw: RawEntityTemplate) -> Result<Self, Self::Error> {
        let constructed = Self::try_new(
            raw.logical_id,
            raw.version,
            raw.provenance,
            raw.components,
            raw.behavior_spec,
            raw.presentation_spec,
        )?;
        if raw.template_hash != constructed.template_hash {
            return Err(SchemaError::TemplateHashMismatch {
                logical_id: constructed.logical_id.as_str().to_owned(),
                version: constructed.version,
                expected: raw.template_hash,
                computed: constructed.template_hash,
            });
        }
        Ok(constructed)
    }
}

impl EntityTemplate {
    pub fn try_new(
        logical_id: Identifier,
        version: u32,
        provenance: ProvenanceMeta,
        components: ComponentBundle,
        behavior_spec: BehaviorSpec,
        presentation_spec: PresentationSpec,
    ) -> Result<Self, SchemaError> {
        if version == 0 {
            return Err(SchemaError::InvalidNumericField {
                field: "EntityTemplate.version",
                reason: "template version must be >= 1",
            });
        }

        if components.transform().is_none() && !presentation_spec.camera_mounts().is_empty() {
            return Err(SchemaError::IllegalComponentCombination {
                context: "EntityTemplate",
                reason: "PresentationSpec.camera_mounts requires TransformSpec in ComponentBundle",
            });
        }

        // Cross-check Layer 1a BehaviorSpec triggers and actions against mounted Layer 0 components.
        for rule in behavior_spec.rules() {
            match &rule.trigger {
                RuleTrigger::ResourceRatioBelow { resource_id, .. } => {
                    if !components.resources().iter().any(|p| p.id() == resource_id) {
                        return Err(SchemaError::DanglingReference {
                            context: "BehaviorSpec.rules.trigger(ResourceRatioBelow)",
                            target: resource_id.as_str().to_owned(),
                            reason: "referenced ResourcePoolSpec id is not present in ComponentBundle.resources",
                        });
                    }
                }
                RuleTrigger::CommsLostTicksExceed { .. } => {
                    if components.comms().is_none() {
                        return Err(SchemaError::IllegalComponentCombination {
                            context: "BehaviorSpec.rules.trigger(CommsLostTicksExceed)",
                            reason: "requires CommsSpec in ComponentBundle",
                        });
                    }
                }
                RuleTrigger::StructuralRatioBelow { .. } => {
                    if components.integrity().is_none() {
                        return Err(SchemaError::IllegalComponentCombination {
                            context: "BehaviorSpec.rules.trigger(StructuralRatioBelow)",
                            reason: "requires IntegritySpec in ComponentBundle",
                        });
                    }
                }
            }

            match rule.action {
                RuleAction::ReturnToBase => {
                    if components.kinematics().is_none() {
                        return Err(SchemaError::IllegalComponentCombination {
                            context: "BehaviorSpec.rules.action(ReturnToBase)",
                            reason: "requires KinematicsSpec in ComponentBundle",
                        });
                    }
                }
                RuleAction::SwitchPosture { posture } => {
                    if components.posture().is_none() {
                        return Err(SchemaError::IllegalComponentCombination {
                            context: "BehaviorSpec.rules.action(SwitchPosture)",
                            reason: "requires PostureSpec in ComponentBundle",
                        });
                    }
                    if posture == PostureState::Transit && components.kinematics().is_none() {
                        return Err(SchemaError::IllegalComponentCombination {
                            context: "BehaviorSpec.rules.action(SwitchPosture::Transit)",
                            reason: "requires KinematicsSpec in ComponentBundle",
                        });
                    }
                }
                RuleAction::SwitchEmcon { .. } => {
                    if components.comms().is_none() {
                        return Err(SchemaError::IllegalComponentCombination {
                            context: "BehaviorSpec.rules.action(SwitchEmcon)",
                            reason: "requires CommsSpec in ComponentBundle",
                        });
                    }
                }
                RuleAction::SwitchRoE { .. } => {}
            }
        }

        let template_hash = Self::compute_canonical_hash(
            &logical_id,
            version,
            &provenance,
            &components,
            &behavior_spec,
            &presentation_spec,
        )?;

        Ok(Self {
            template_hash,
            logical_id,
            version,
            provenance,
            components,
            behavior_spec,
            presentation_spec,
        })
    }

    fn compute_canonical_hash(
        logical_id: &Identifier,
        version: u32,
        provenance: &ProvenanceMeta,
        components: &ComponentBundle,
        behavior_spec: &BehaviorSpec,
        presentation_spec: &PresentationSpec,
    ) -> Result<ContentHash, SchemaError> {
        let payload = CanonicalTemplateHashPayload {
            logical_id,
            version,
            provenance,
            components,
            behavior_spec,
            presentation_spec,
        };
        let mut buf = Vec::with_capacity(256);
        buf.extend_from_slice(TEMPLATE_HASH_DOMAIN_TAG);
        let body_bytes = postcard::to_allocvec(&payload).map_err(|_| {
            SchemaError::CanonicalEncodingFailed {
                context: "EntityTemplate",
            }
        })?;
        buf.extend_from_slice(&body_bytes);
        Ok(ContentHash::compute(&buf))
    }

    /// Encode the full `EntityTemplate` (including its `template_hash`) to canonical `postcard` bytes.
    pub fn to_canonical_postcard(&self) -> Result<Vec<u8>, SchemaError> {
        postcard::to_allocvec(self).map_err(|_| SchemaError::CanonicalEncodingFailed {
            context: "EntityTemplate::to_canonical_postcard",
        })
    }

    /// Decode an `EntityTemplate` from `postcard` bytes and verify its `template_hash` Fail-Fast.
    ///
    /// Decodes `RawEntityTemplate` first and delegates to the single canonical `TryFrom` gatekeeper
    /// so structured errors (`TemplateHashMismatch`, `IllegalComponentCombination`, etc.) are
    /// preserved in full rather than collapsed by `postcard`'s allocation-free Serde error type.
    pub fn from_canonical_postcard(bytes: &[u8]) -> Result<Self, SchemaError> {
        let raw: RawEntityTemplate =
            postcard::from_bytes(bytes).map_err(|e| SchemaError::CanonicalDecodingFailed {
                context: "EntityTemplate::from_canonical_postcard",
                reason: e.to_string(),
            })?;
        Self::try_from(raw)
    }

    #[inline]
    pub const fn template_hash(&self) -> ContentHash {
        self.template_hash
    }

    #[inline]
    pub fn logical_id(&self) -> &Identifier {
        &self.logical_id
    }

    #[inline]
    pub const fn version(&self) -> u32 {
        self.version
    }

    #[inline]
    pub const fn provenance(&self) -> &ProvenanceMeta {
        &self.provenance
    }

    #[inline]
    pub const fn components(&self) -> &ComponentBundle {
        &self.components
    }

    #[inline]
    pub const fn behavior_spec(&self) -> &BehaviorSpec {
        &self.behavior_spec
    }

    #[inline]
    pub const fn presentation_spec(&self) -> &PresentationSpec {
        &self.presentation_spec
    }
}
