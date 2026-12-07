//! TOML schema manifest loader & Fail-Fast catalog compiler (`CatalogManifest`)
//! (`ROADMAP.md §1.2a`, `OPERATIONS_AND_CONFIG.md §3.3`).
//!
//! Bridges human-authored `.toml` template/organization catalogs into immutable content-addressed
//! `EntityTemplate`s and cycle-checked `CatalogRegistry` instances, enforcing `#[serde(deny_unknown_fields)]`
//! and optional pinned `expected_template_hash` integrity checks without touching git/filesystem
//! beyond the explicitly requested manifest path.

use std::fs;
use std::path::Path;

use our_spatial::{lla_to_ecef, EcefPos, LlaCoord, SpaceZoneId};
use serde::{Deserialize, Serialize};

use crate::catalog::CatalogRegistry;
use crate::dict::{Identifier, ProvenanceMeta};
use crate::hash::ContentHash;
use crate::org::{FactionId, OrgNode};
use crate::template::{BehaviorSpec, ComponentBundle, EntityTemplate, PresentationSpec};
use crate::SchemaError;

/// Supported manifest schema format version.
pub const CURRENT_MANIFEST_SCHEMA_VERSION: u32 = 1;

/// Optional scenario viewport camera anchor (`[initial_camera]` in `.toml`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InitialCameraSpec {
    pub lat_deg: f64,
    pub lon_deg: f64,
    #[serde(default)]
    pub alt_m: f64,
    pub half_extent_m: f64,
}

impl InitialCameraSpec {
    pub fn validate(&self) -> Result<(LlaCoord, f64), SchemaError> {
        let lla = LlaCoord::from_degrees(self.lat_deg, self.lon_deg, self.alt_m)?;
        if !self.half_extent_m.is_finite() || !(500.0..=6_000_000.0).contains(&self.half_extent_m)
        {
            return Err(SchemaError::InvalidNumericField {
                field: "InitialCameraSpec.half_extent_m",
                reason: "must be finite and in [500.0, 6_000_000.0] meters",
            });
        }
        Ok((lla, self.half_extent_m))
    }
}

/// Authoring entry for a tick-0 initial world entity (`[[initial_entities]]` in `.toml`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InitialEntitySpec {
    pub logical_id: Identifier,
    #[serde(default)]
    pub version: Option<u32>,
    pub faction_id: FactionId,
    pub lat_deg: f64,
    pub lon_deg: f64,
    #[serde(default)]
    pub alt_m: f64,
    #[serde(default)]
    pub is_c2_anchor: bool,
}

/// Validated tick-0 entity spawn resolved against an immutable `CatalogRegistry`.
#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedEntitySpawn {
    pub template_hash: ContentHash,
    pub faction_id: FactionId,
    pub space_zone: SpaceZoneId,
    pub pos_ecef: EcefPos,
    pub is_c2_anchor: bool,
}

/// Validated scenario bundle combining an immutable `CatalogRegistry` with optional camera and
/// tick-0 entity deployments (`REQUIREMENTS.md §97` `Scenario Definition`).
#[derive(Debug, Clone)]
pub struct CompiledScenario {
    pub registry: CatalogRegistry,
    pub initial_camera: Option<(LlaCoord, f64)>,
    pub initial_entities: Vec<ResolvedEntitySpawn>,
}

impl CompiledScenario {
    #[inline]
    pub fn from_registry(registry: CatalogRegistry) -> Self {
        Self {
            registry,
            initial_camera: None,
            initial_entities: Vec::new(),
        }
    }
}

/// Authoring entry for one `EntityTemplate` inside a `.toml` manifest.
///
/// If `expected_template_hash` is provided (`64`-char SHA-256 hex digest), it is verified against
/// the canonical hash computed from `(logical_id, version, provenance, components, behavior_spec,
/// presentation_spec)` and fails fast with `TemplateHashMismatch` if different.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TemplateManifestEntry {
    pub logical_id: Identifier,
    pub version: u32,
    pub provenance: ProvenanceMeta,
    #[serde(default)]
    pub expected_template_hash: Option<ContentHash>,
    #[serde(default)]
    pub components: ComponentBundle,
    #[serde(default)]
    pub behavior_spec: BehaviorSpec,
    pub presentation_spec: PresentationSpec,
}

impl TemplateManifestEntry {
    pub fn into_entity_template(self) -> Result<EntityTemplate, SchemaError> {
        let compiled = EntityTemplate::try_new(
            self.logical_id,
            self.version,
            self.provenance,
            self.components,
            self.behavior_spec,
            self.presentation_spec,
        )?;
        if let Some(expected) = self.expected_template_hash {
            if expected != compiled.template_hash() {
                return Err(SchemaError::TemplateHashMismatch {
                    logical_id: compiled.logical_id().as_str().to_owned(),
                    version: compiled.version(),
                    expected,
                    computed: compiled.template_hash(),
                });
            }
        }
        Ok(compiled)
    }
}

/// Top-level TOML catalog & scenario manifest validated by `our-schema-check`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogManifest {
    pub schema_version: u32,
    #[serde(default)]
    pub initial_camera: Option<InitialCameraSpec>,
    #[serde(default)]
    pub templates: Vec<TemplateManifestEntry>,
    #[serde(default)]
    pub org_nodes: Vec<OrgNode>,
    #[serde(default)]
    pub initial_entities: Vec<InitialEntitySpec>,
}

impl CatalogManifest {
    /// Parse a TOML manifest string and compile/validate its full `CompiledScenario` Fail-Fast.
    pub fn load_scenario_from_toml_str(toml_src: &str) -> Result<CompiledScenario, SchemaError> {
        let manifest: Self =
            toml::from_str(toml_src).map_err(|e| SchemaError::ManifestParseError {
                reason: e.to_string(),
            })?;
        manifest.into_scenario()
    }

    /// Read a `.toml` manifest file and compile/validate its full `CompiledScenario` Fail-Fast.
    pub fn load_scenario_from_toml_file(path: &Path) -> Result<CompiledScenario, SchemaError> {
        let contents = fs::read_to_string(path).map_err(|e| SchemaError::ManifestIoError {
            path: path.display().to_string(),
            reason: e.to_string(),
        })?;
        Self::load_scenario_from_toml_str(&contents)
    }

    /// Parse a TOML catalog string and compile/validate it into a `CatalogRegistry` Fail-Fast.
    pub fn load_registry_from_toml_str(toml_src: &str) -> Result<CatalogRegistry, SchemaError> {
        Self::load_scenario_from_toml_str(toml_src).map(|s| s.registry)
    }

    /// Read a `.toml` catalog file and compile/validate it into a `CatalogRegistry` Fail-Fast.
    pub fn load_registry_from_toml_file(path: &Path) -> Result<CatalogRegistry, SchemaError> {
        Self::load_scenario_from_toml_file(path).map(|s| s.registry)
    }

    /// Single canonical validation entry compiling catalog templates, org tree, camera, and tick-0 spawns.
    pub fn into_scenario(self) -> Result<CompiledScenario, SchemaError> {
        if self.schema_version != CURRENT_MANIFEST_SCHEMA_VERSION {
            return Err(SchemaError::InvalidNumericField {
                field: "CatalogManifest.schema_version",
                reason: "unsupported manifest schema_version (expected 1)",
            });
        }
        if self.templates.is_empty() && self.org_nodes.is_empty() {
            return Err(SchemaError::EmptyCollection {
                collection: "CatalogManifest",
                reason: "manifest must declare at least one template or org_node entry",
            });
        }

        let initial_camera = match self.initial_camera {
            Some(cam) => Some(cam.validate()?),
            None => None,
        };

        let mut compiled_templates = Vec::with_capacity(self.templates.len());
        for entry in self.templates {
            compiled_templates.push(entry.into_entity_template()?);
        }

        let registry = CatalogRegistry::try_from_parts(compiled_templates, self.org_nodes)?;

        let mut resolved_spawns = Vec::with_capacity(self.initial_entities.len());
        for spec in self.initial_entities {
            let tpl = match spec.version {
                Some(ver) => registry.get_template_by_version(&spec.logical_id, ver),
                None => registry.latest_template(&spec.logical_id),
            }
            .ok_or_else(|| SchemaError::DanglingReference {
                context: "InitialEntitySpec.logical_id",
                target: match spec.version {
                    Some(v) => format!("{}@v{v}", spec.logical_id.as_str()),
                    None => spec.logical_id.as_str().to_owned(),
                },
                reason: "referenced template is missing from catalog",
            })?;

            let tf_spec = tpl.components().transform().ok_or(
                SchemaError::IllegalComponentCombination {
                    context: "InitialEntitySpec",
                    reason: "spawned entity template must declare TransformSpec",
                },
            )?;
            if spec.is_c2_anchor && tpl.components().comms().is_none() {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "InitialEntitySpec.is_c2_anchor",
                    reason: "is_c2_anchor=true requires CommsSpec on template",
                });
            }

            let lla = LlaCoord::from_degrees(spec.lat_deg, spec.lon_deg, spec.alt_m)?;
            resolved_spawns.push(ResolvedEntitySpawn {
                template_hash: tpl.template_hash(),
                faction_id: spec.faction_id,
                space_zone: tf_spec.default_space_zone(),
                pos_ecef: lla_to_ecef(lla),
                is_c2_anchor: spec.is_c2_anchor,
            });
        }

        Ok(CompiledScenario {
            registry,
            initial_camera,
            initial_entities: resolved_spawns,
        })
    }

    /// Validate manifest envelope invariants and compile templates + organization hierarchy.
    pub fn into_registry(self) -> Result<CatalogRegistry, SchemaError> {
        self.into_scenario().map(|s| s.registry)
    }
}
