//! Foundational domain dictionaries, 5-axis subsystem bitmasks, multi-channel effect taxonomy,
//! provenance & IHL tags, C2/EMCON/ROE enums, and parametric military symbology grammar
//! (`DOMAIN_AND_DATA_MODEL.md §3.1–3.4`, `INFO_WAR_AND_COMMS.md`, `proto/our_protocol.proto`).

use serde::{Deserialize, Serialize};

use our_spatial::canonicalize_f32;

use crate::SchemaError;

/// Validated non-empty identifier (`1..=64` ASCII `[a-zA-Z0-9_.:/-]` characters) used for logical
/// template IDs, slot names, resource IDs, symbology pack IDs, and function codes.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(try_from = "String", into = "String")]
pub struct Identifier(String);

impl TryFrom<String> for Identifier {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: String) -> Result<Self, Self::Error> {
        Self::validate_str(&raw)?;
        Ok(Self(raw))
    }
}

impl From<Identifier> for String {
    #[inline]
    fn from(id: Identifier) -> Self {
        id.0
    }
}

impl Identifier {
    pub fn try_new(s: impl Into<String>) -> Result<Self, SchemaError> {
        Self::try_from(s.into())
    }

    pub fn validate_str(s: &str) -> Result<(), SchemaError> {
        if s.is_empty() || s.len() > 64 {
            return Err(SchemaError::InvalidIdentifier {
                value: s.to_owned(),
                reason: "identifier length must be in 1..=64 bytes",
            });
        }
        let ok = s
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-' | b'.' | b':' | b'/'));
        if !ok {
            return Err(SchemaError::InvalidIdentifier {
                value: s.to_owned(),
                reason: "identifier may only contain ASCII [a-zA-Z0-9_.:/-]",
            });
        }
        Ok(())
    }

    #[inline]
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// 5-axis orthogonal subsystem damage/impairment bitmask (`DOMAIN_AND_DATA_MODEL.md §3.1`).
///
/// Replaces single-HP-bar oversimplification: each bit marks a damaged/disabled subsystem,
/// while `0` (`NONE`) indicates all 5 subsystems are operational.
/// Unknown high bits (`0b1110_0000`) are rejected at both construction and deserialization!
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
#[serde(try_from = "u8", into = "u8")]
pub struct SubsystemMask(u8);

impl TryFrom<u8> for SubsystemMask {
    type Error = SchemaError;

    #[inline]
    fn try_from(bits: u8) -> Result<Self, Self::Error> {
        Self::try_from_bits(bits)
    }
}

impl From<SubsystemMask> for u8 {
    #[inline]
    fn from(m: SubsystemMask) -> Self {
        m.0
    }
}

impl SubsystemMask {
    /// Zero damaged subsystems (fully operational).
    pub const NONE: Self = Self(0);
    /// Propulsion / steering / control surfaces damaged (`bit 0`).
    pub const MOBILITY: Self = Self(1 << 0);
    /// Electro-optical / radar / acoustic sensors damaged or dazzled (`bit 1`).
    pub const SENSOR: Self = Self(1 << 1);
    /// Physical comms bearers / antennas damaged (`bit 2`).
    pub const COMMS: Self = Self(1 << 2);
    /// Primary/secondary effectors (weapons, jammers, supply rigs) damaged (`bit 3`).
    pub const EFFECTOR: Self = Self(1 << 3);
    /// Power generation / distribution damaged (`bit 4`).
    pub const POWER: Self = Self(1 << 4);
    /// All 5 canonical subsystem flags set (`0b0001_1111`).
    pub const ALL_FIVE: Self = Self(0b0001_1111);

    #[inline]
    pub fn try_from_bits(bits: u8) -> Result<Self, SchemaError> {
        if (bits & !Self::ALL_FIVE.0) != 0 {
            return Err(SchemaError::InvalidSubsystemMask { raw_bits: bits });
        }
        Ok(Self(bits))
    }

    #[inline]
    pub const fn bits(self) -> u8 {
        self.0
    }

    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    #[inline]
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    #[inline]
    pub const fn without(self, other: Self) -> Self {
        Self(self.0 & !other.0)
    }
}

/// Open-registered Multi-Channel Effect identifier (`DOMAIN_AND_DATA_MODEL.md §3.2`).
///
/// Predefines the 8 foundational orthogonal channels while allowing creators to register custom
/// uppercase `[A-Z0-9_]` channels (`1..=48` chars) in `M2` schemas without modifying kernel loops!
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(try_from = "String", into = "String")]
pub struct EffectChannelId(String);

impl TryFrom<String> for EffectChannelId {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: String) -> Result<Self, Self::Error> {
        Self::validate_str(&raw)?;
        Ok(Self(raw))
    }
}

impl From<EffectChannelId> for String {
    #[inline]
    fn from(c: EffectChannelId) -> Self {
        c.0
    }
}

impl EffectChannelId {
    pub const KINETIC_STRUCTURAL: &'static str = "KINETIC_STRUCTURAL";
    pub const THERMAL_BLAST: &'static str = "THERMAL_BLAST";
    pub const EM_JAMMING: &'static str = "EM_JAMMING";
    pub const SENSOR_DAZZLE: &'static str = "SENSOR_DAZZLE";
    pub const C2_CYBER_DISRUPT: &'static str = "C2_CYBER_DISRUPT";
    pub const MOBILITY_IMPAIR: &'static str = "MOBILITY_IMPAIR";
    pub const AREA_DENIAL_HAZARD: &'static str = "AREA_DENIAL_HAZARD";
    pub const RESOURCE_SUPPLY: &'static str = "RESOURCE_SUPPLY";

    pub const BUILTIN_EIGHT: [&'static str; 8] = [
        Self::KINETIC_STRUCTURAL,
        Self::THERMAL_BLAST,
        Self::EM_JAMMING,
        Self::SENSOR_DAZZLE,
        Self::C2_CYBER_DISRUPT,
        Self::MOBILITY_IMPAIR,
        Self::AREA_DENIAL_HAZARD,
        Self::RESOURCE_SUPPLY,
    ];

    pub fn try_new(name: impl Into<String>) -> Result<Self, SchemaError> {
        Self::try_from(name.into())
    }

    pub fn validate_str(s: &str) -> Result<(), SchemaError> {
        if s.is_empty() || s.len() > 48 {
            return Err(SchemaError::InvalidEffectChannel {
                value: s.to_owned(),
                reason: "EffectChannelId length must be in 1..=48 bytes",
            });
        }
        let first = s.as_bytes()[0];
        if !first.is_ascii_uppercase()
            || !s
                .bytes()
                .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')
        {
            return Err(SchemaError::InvalidEffectChannel {
                value: s.to_owned(),
                reason: "EffectChannelId must be UPPER_SNAKE_CASE ([A-Z][A-Z0-9_]*)",
            });
        }
        Ok(())
    }

    #[inline]
    pub fn as_str(&self) -> &str {
        &self.0
    }

    #[inline]
    pub fn is_builtin(&self) -> bool {
        Self::BUILTIN_EIGHT.contains(&self.0.as_str())
    }
}

#[derive(Deserialize)]
enum RawFalloffCurve {
    Constant,
    Linear,
    InverseSquare { ref_dist_m: f32 },
}

/// Spatial distance attenuation curve for an `EffectChannelId` (`DOMAIN_AND_DATA_MODEL.md §3.2`).
///
/// Validated at both construction and `serde` deserialization (`#[serde(try_from = ...)]`) so
/// `InverseSquare { ref_dist_m }` can never contain `NaN`, `Inf`, `<= 0.0`, or `-0.0`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawFalloffCurve")]
pub enum FalloffCurve {
    /// Uniform magnitude across the entire volume/range.
    Constant,
    /// Linearly decays from `1.0` at `0 m` to `0.0` at `max_range_m`.
    Linear,
    /// Inverse-square decay `1 / (1 + (d / ref_dist_m)^2)` (`ref_dist_m > 0`).
    InverseSquare { ref_dist_m: f32 },
}

impl TryFrom<RawFalloffCurve> for FalloffCurve {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawFalloffCurve) -> Result<Self, Self::Error> {
        let candidate = match raw {
            RawFalloffCurve::Constant => Self::Constant,
            RawFalloffCurve::Linear => Self::Linear,
            RawFalloffCurve::InverseSquare { ref_dist_m } => Self::InverseSquare { ref_dist_m },
        };
        candidate.validate_and_canonicalize()
    }
}

impl FalloffCurve {
    /// Validate and canonicalize (`-0.0 -> +0.0`) any `FalloffCurve` variant.
    #[inline]
    pub fn validate_and_canonicalize(self) -> Result<Self, SchemaError> {
        match self {
            Self::Constant => Ok(Self::Constant),
            Self::Linear => Ok(Self::Linear),
            Self::InverseSquare { ref_dist_m } => {
                if !ref_dist_m.is_finite() || ref_dist_m <= 0.0 {
                    return Err(SchemaError::InvalidNumericField {
                        field: "FalloffCurve::InverseSquare.ref_dist_m",
                        reason: "must be finite and strictly positive",
                    });
                }
                Ok(Self::InverseSquare {
                    ref_dist_m: canonicalize_f32(ref_dist_m),
                })
            }
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawChannelContribution {
    channel: EffectChannelId,
    base_magnitude: f32,
    falloff: FalloffCurve,
}

/// Single channel component inside an `EffectChannelVector` (`DOMAIN_AND_DATA_MODEL.md §3.2`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawChannelContribution")]
pub struct ChannelContribution {
    channel: EffectChannelId,
    base_magnitude: f32,
    falloff: FalloffCurve,
}

impl TryFrom<RawChannelContribution> for ChannelContribution {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawChannelContribution) -> Result<Self, Self::Error> {
        Self::try_new(raw.channel, raw.base_magnitude, raw.falloff)
    }
}

impl ChannelContribution {
    pub fn try_new(
        channel: EffectChannelId,
        base_magnitude: f32,
        falloff: FalloffCurve,
    ) -> Result<Self, SchemaError> {
        if !base_magnitude.is_finite() || base_magnitude <= 0.0 {
            return Err(SchemaError::InvalidNumericField {
                field: "ChannelContribution.base_magnitude",
                reason: "must be finite and strictly positive",
            });
        }
        let canonical_falloff = falloff.validate_and_canonicalize()?;
        Ok(Self {
            channel,
            base_magnitude: canonicalize_f32(base_magnitude),
            falloff: canonical_falloff,
        })
    }

    #[inline]
    pub fn channel(&self) -> &EffectChannelId {
        &self.channel
    }

    #[inline]
    pub fn base_magnitude(&self) -> f32 {
        self.base_magnitude
    }

    #[inline]
    pub fn falloff(&self) -> FalloffCurve {
        self.falloff
    }
}

/// Data provenance classification (`REQUIREMENTS.md §4.3`, `ARCHITECTURE.md §1.6`, `proto::ProvenanceKind`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum ProvenanceKind {
    RealData,
    FictionalParam,
    ModelPredicted,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawProvenanceMeta {
    kind: ProvenanceKind,
    source_citation: String,
    license_spdx: String,
}

/// Mandatory provenance and licensing metadata on every `EntityTemplate` (`REQUIREMENTS.md §8.3`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(try_from = "RawProvenanceMeta")]
pub struct ProvenanceMeta {
    kind: ProvenanceKind,
    source_citation: String,
    license_spdx: String,
}

impl TryFrom<RawProvenanceMeta> for ProvenanceMeta {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawProvenanceMeta) -> Result<Self, Self::Error> {
        Self::try_new(raw.kind, raw.source_citation, raw.license_spdx)
    }
}

impl ProvenanceMeta {
    pub fn try_new(
        kind: ProvenanceKind,
        source_citation: impl Into<String>,
        license_spdx: impl Into<String>,
    ) -> Result<Self, SchemaError> {
        let source_citation = source_citation.into().trim().to_owned();
        let license_spdx = license_spdx.into().trim().to_owned();
        if source_citation.is_empty() {
            return Err(SchemaError::MissingRequiredText {
                field: "ProvenanceMeta.source_citation",
            });
        }
        if license_spdx.is_empty() {
            return Err(SchemaError::MissingRequiredText {
                field: "ProvenanceMeta.license_spdx",
            });
        }
        Ok(Self {
            kind,
            source_citation,
            license_spdx,
        })
    }

    #[inline]
    pub fn kind(&self) -> ProvenanceKind {
        self.kind
    }

    #[inline]
    pub fn source_citation(&self) -> &str {
        &self.source_citation
    }

    #[inline]
    pub fn license_spdx(&self) -> &str {
        &self.license_spdx
    }
}

/// International Humanitarian Law (IHL) & civilian protection status (`REQUIREMENTS.md §2.12`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub enum ProtectedStatus {
    /// Lawful military/unmanned combatant or dual-use military target (no special IHL immunity).
    #[default]
    None,
    /// Civilian population center or civilian vehicle.
    CivilianPopulation,
    /// Protected civilian public infrastructure (dams, hospitals, power plants).
    CivilianInfrastructure,
    /// Marked medical evacuation / ambulance / hospital ship unit.
    MedicalUnit,
    /// Neutral humanitarian relief / peacekeeping convoy.
    HumanitarianRelief,
}

impl ProtectedStatus {
    #[inline]
    pub const fn is_protected(self) -> bool {
        !matches!(self, Self::None)
    }
}

/// Tactical operational posture (`REQUIREMENTS.md §2.10` & `proto::PostureState`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub enum PostureState {
    Transit,
    #[default]
    Combat,
    Stealth,
    Deploying,
}

/// Rules of Engagement (ROE) authorization policy (`REQUIREMENTS.md §2.3` & `FUNCTIONAL_MINDMAP.md §2.3 A4A`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub enum RoEPolicy {
    /// Engage positively identified hostile targets automatically within range.
    WeaponsFree,
    /// Require explicit human/commander target designation or self-defense trigger.
    #[default]
    WeaponsTightAuthorized,
    /// Strictly hold fire (reconnaissance / ceasefire / EMCON infiltration).
    WeaponsHold,
}

/// Four-tier Electromagnetic Emission Control (`INFO_WAR_AND_COMMS.md §2.1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub enum EmconLevel {
    /// Total active emission silence (passive sensors & onboard AI only).
    Alpha,
    /// Receive-only broadcast listening; zero uplink transmission.
    Bravo,
    /// Low-probability-of-intercept intermittent burst sync.
    Charlie,
    /// Unrestricted full-power radar, TDL, and remote C2 link.
    #[default]
    Delta,
}

/// Physical sensing modality (`DOMAIN_AND_DATA_MODEL.md §3.1` & Lesson 9).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum SensorDomain {
    ElectroOpticalIr,
    ActiveRadar,
    PassiveEsm,
    Acoustic,
}

/// Physical Layer-1 communication bearer (`INFO_WAR_AND_COMMS.md §1`, distinct from logical TDL!).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum CommsBearerKind {
    RadioRf,
    Satcom,
    FreeSpaceOptical,
    UnderwaterAcoustic,
}

/// Military symbology affiliation frame (`REQUIREMENTS.md §3.2.2` & `proto::Affiliation`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Affiliation {
    Friendly,
    Hostile,
    Neutral,
    Unknown,
    Assumed,
    Simulated,
}

/// Symbology battle dimension (`REQUIREMENTS.md §3.2.2` & `proto::BattleDimension`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum BattleDimension {
    Air,
    Ground,
    Surface,
    Subsurface,
    Space,
    CyberInfo,
}

/// 10-tier military echelon modifier (`REQUIREMENTS.md §3.2.2` & `proto::EchelonLevel`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub enum EchelonLevel {
    #[default]
    Individual,
    Squad,
    Platoon,
    Company,
    Battalion,
    Regiment,
    Brigade,
    Division,
    Corps,
    Theater,
}

/// Template-level parametric symbology specification (`DOMAIN_AND_DATA_MODEL.md §3.4`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SymbolTemplateSpec {
    pub pack_id: Identifier,
    pub domain: BattleDimension,
    pub default_echelon: EchelonLevel,
    pub function_code: Identifier,
}
