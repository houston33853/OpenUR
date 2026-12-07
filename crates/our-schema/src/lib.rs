//! M2: `our-schema` — Componentized three-layer open domain schema, content-addressed templates,
//! organization DAG validation, and asset/provenance contract enforcement.
//!
//! Unidirectional DAG rule (`ARCHITECTURE.md §2`): depends ONLY on `M1: our-spatial`, with zero
//! awareness of `hecs`, `quinn`, or presentation rendering.

#![forbid(unsafe_code)]

pub mod catalog;
pub mod dict;
pub mod hash;
pub mod manifest;
pub mod org;
pub mod props;
pub mod template;

pub use catalog::CatalogRegistry;
pub use dict::{
    Affiliation, BattleDimension, ChannelContribution, CommsBearerKind, EchelonLevel,
    EffectChannelId, EmconLevel, FalloffCurve, Identifier, PostureState, ProtectedStatus,
    ProvenanceKind, ProvenanceMeta, RoEPolicy, SensorDomain, SubsystemMask, SymbolTemplateSpec,
};
pub use hash::ContentHash;
pub use manifest::{
    CatalogManifest, CompiledScenario, InitialCameraSpec, InitialEntitySpec, ResolvedEntitySpawn,
    TemplateManifestEntry,
};
pub use org::{FactionId, OrgHierarchy, OrgId, OrgNode};
pub use props::{PropValue, PropertyBag};
pub use template::{
    BehaviorSpec, CameraMountSpec, CarrierBaySpec, ChannelResistance, CommsBearerSpec, CommsSpec,
    ComponentBundle, ComponentBundleParts, ControlSlotSpec, CoverageSpec, DeclarativeRuleSpec,
    DecoyEmitterSpec, EffectDeliverySpec, EffectorSpec, EntityTemplate, IdentitySpec,
    IntegritySpec, KinematicsSpec, PostureSpec, PresentationSpec, ResourceCost, ResourcePoolSpec,
    RuleAction, RuleTrigger, SensorSpec, SignaturesSpec, SpatialVolumeSpec, TrajectoryProfileKind,
    TransformSpec, MAX_EFFECTORS_PER_ENTITY,
};

/// Fail-fast validation errors for `M2: our-schema` templates, dictionaries, and catalogs.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum SchemaError {
    #[error("spatial constraint violation in schema: {0}")]
    Spatial(#[from] our_spatial::SpatialError),

    #[error("invalid SHA-256 hex digest: {reason}")]
    InvalidHexDigest { reason: &'static str },

    #[error("invalid identifier '{value}': {reason}")]
    InvalidIdentifier { value: String, reason: &'static str },

    #[error("invalid SubsystemMask raw bits 0x{raw_bits:02x} (only low 5 bits 0x00..=0x1f are valid)")]
    InvalidSubsystemMask { raw_bits: u8 },

    #[error("invalid EffectChannelId '{value}': {reason}")]
    InvalidEffectChannel { value: String, reason: &'static str },

    #[error("invalid numeric schema field `{field}`: {reason}")]
    InvalidNumericField {
        field: &'static str,
        reason: &'static str,
    },

    #[error("missing or blank required text field `{field}`")]
    MissingRequiredText { field: &'static str },

    #[error("duplicate identifier '{id}' in `{collection}`")]
    DuplicateIdentifier {
        collection: &'static str,
        id: String,
    },

    #[error("empty collection `{collection}`: {reason}")]
    EmptyCollection {
        collection: &'static str,
        reason: &'static str,
    },

    #[error("collection `{collection}` length {len} exceeds architectural limit {max}")]
    CollectionLimitExceeded {
        collection: &'static str,
        len: usize,
        max: usize,
    },

    #[error("illegal component combination in `{context}`: {reason}")]
    IllegalComponentCombination {
        context: &'static str,
        reason: &'static str,
    },

    #[error("dangling schema reference in `{context}`: `{target}` ({reason})")]
    DanglingReference {
        context: &'static str,
        target: String,
        reason: &'static str,
    },

    #[error("invalid content hash in `{field}`: zero SHA-256 digest is forbidden")]
    ZeroContentHash { field: &'static str },

    #[error(
        "EntityTemplate SHA-256 mismatch for '{logical_id}@v{version}': expected {expected}, computed {computed}"
    )]
    TemplateHashMismatch {
        logical_id: String,
        version: u32,
        expected: ContentHash,
        computed: ContentHash,
    },

    #[error(
        "template version conflict for '{logical_id}@v{version}': already bound to {existing_hash}, cannot overwrite with {new_hash}"
    )]
    TemplateVersionConflict {
        logical_id: String,
        version: u32,
        existing_hash: ContentHash,
        new_hash: ContentHash,
    },

    #[error("duplicate organization id {org_id}")]
    DuplicateOrgId { org_id: OrgId },

    #[error("cycle detected in organization hierarchy: {cycle:?}")]
    OrgCycleDetected { cycle: Vec<OrgId> },

    #[error(
        "cross-faction parent link forbidden: org {org_id} (faction {child_faction}) cannot report to org {parent_org} (faction {parent_faction})"
    )]
    CrossFactionParent {
        org_id: OrgId,
        child_faction: FactionId,
        parent_org: OrgId,
        parent_faction: FactionId,
    },

    #[error(
        "entity {entity_id} cannot belong to opposing factions: org {first_org} (faction {first_faction}) vs org {second_org} (faction {second_faction})"
    )]
    CrossFactionMemberConflict {
        entity_id: our_spatial::EntityId,
        first_org: OrgId,
        first_faction: FactionId,
        second_org: OrgId,
        second_faction: FactionId,
    },

    #[error("failed to read schema manifest '{path}': {reason}")]
    ManifestIoError { path: String, reason: String },

    #[error("invalid TOML schema manifest: {reason}")]
    ManifestParseError { reason: String },

    #[error("canonical postcard encoding failed in `{context}`")]
    CanonicalEncodingFailed { context: &'static str },

    #[error("canonical postcard decoding failed in `{context}`: {reason}")]
    CanonicalDecodingFailed {
        context: &'static str,
        reason: String,
    },
}
