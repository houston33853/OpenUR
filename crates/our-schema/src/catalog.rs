//! Immutable content-addressed catalog & scenario registry (`CatalogRegistry`)
//! (`REQUIREMENTS.md §4.1`, `DOMAIN_AND_DATA_MODEL.md §3.1`, `ROADMAP.md §1.2a`, `AC-033`).
//!
//! Guarantees:
//! 1. **Content-Addressed Isolation (`AC-033`)**: `EntityTemplate`s are stored in a `BTreeMap`
//!    keyed by `ContentHash (SHA-256)`, allowing `v1` and `v2` of the same `logical_id` to
//!    coexist simultaneously in one engine process without overwriting each other.
//! 2. **Version Immutability**: Attempting to register two templates sharing `(logical_id, version)`
//!    with different `ContentHash`es fails fast (`TemplateVersionConflict`), while registering the
//!    identical template again is cleanly idempotent.
//! 3. **Cross-Domain Packaging**: Couples the versioned template catalog with the cycle-free
//!    `OrgHierarchy` for `scenario_hash` calculation and `1.2a.4` CLI manifest validation.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::dict::Identifier;
use crate::hash::ContentHash;
use crate::org::{OrgHierarchy, OrgNode};
use crate::template::EntityTemplate;
use crate::SchemaError;

/// Domain-separation prefix for deterministic `CatalogRegistry` SHA-256 computation.
const CATALOG_HASH_DOMAIN_TAG: &[u8] = b"OUR_CATALOG_REGISTRY_V1\0";

#[derive(Deserialize)]
struct RawCatalogRegistry {
    templates: Vec<EntityTemplate>,
    orgs: OrgHierarchy,
}

#[derive(Serialize)]
struct SerializedCatalogRegistry<'a> {
    templates: Vec<&'a EntityTemplate>,
    orgs: &'a OrgHierarchy,
}

#[derive(Serialize)]
struct CanonicalCatalogHashPayload<'a> {
    templates: &'a BTreeMap<ContentHash, EntityTemplate>,
    orgs: &'a OrgHierarchy,
}

/// Authoritative in-memory catalog storing content-addressed `EntityTemplate`s and validated `OrgHierarchy`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CatalogRegistry {
    templates_by_hash: BTreeMap<ContentHash, EntityTemplate>,
    by_logical_version: BTreeMap<(Identifier, u32), ContentHash>,
    orgs: OrgHierarchy,
}

impl Serialize for CatalogRegistry {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let payload = SerializedCatalogRegistry {
            templates: self.templates_by_hash.values().collect(),
            orgs: &self.orgs,
        };
        payload.serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for CatalogRegistry {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let raw = RawCatalogRegistry::deserialize(deserializer)?;
        let mut reg = Self::new();
        for tpl in raw.templates {
            reg.register_template(tpl).map_err(serde::de::Error::custom)?;
        }
        reg.set_orgs(raw.orgs);
        Ok(reg)
    }
}

impl CatalogRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn try_from_parts(
        templates: impl IntoIterator<Item = EntityTemplate>,
        org_nodes: impl IntoIterator<Item = OrgNode>,
    ) -> Result<Self, SchemaError> {
        let mut registry = Self::new();
        for tpl in templates {
            registry.register_template(tpl)?;
        }
        registry.orgs = OrgHierarchy::try_from_nodes(org_nodes)?;
        Ok(registry)
    }

    /// Register a verified `EntityTemplate`.
    ///
    /// - Re-registering the exact same immutable template (`same logical_id, version, hash`) is
    ///   idempotent (`Ok(hash)`).
    /// - Registering another version (`v1` alongside `v2`) succeeds cleanly without overwrite (`AC-033`).
    /// - Attempting to overwrite an existing `(logical_id, version)` with different bytes fails fast
    ///   with `SchemaError::TemplateVersionConflict`.
    pub fn register_template(&mut self, template: EntityTemplate) -> Result<ContentHash, SchemaError> {
        let key = (template.logical_id().clone(), template.version());
        let new_hash = template.template_hash();

        if let Some(&existing_hash) = self.by_logical_version.get(&key) {
            if existing_hash == new_hash {
                return Ok(existing_hash);
            }
            return Err(SchemaError::TemplateVersionConflict {
                logical_id: key.0.as_str().to_owned(),
                version: key.1,
                existing_hash,
                new_hash,
            });
        }

        self.by_logical_version.insert(key, new_hash);
        self.templates_by_hash.insert(new_hash, template);
        Ok(new_hash)
    }

    #[inline]
    pub fn set_orgs(&mut self, orgs: OrgHierarchy) {
        self.orgs = orgs;
    }

    pub fn replace_org_nodes(
        &mut self,
        nodes: impl IntoIterator<Item = OrgNode>,
    ) -> Result<(), SchemaError> {
        self.orgs = OrgHierarchy::try_from_nodes(nodes)?;
        Ok(())
    }

    #[inline]
    pub fn template_count(&self) -> usize {
        self.templates_by_hash.len()
    }

    #[inline]
    pub fn get_template_by_hash(&self, hash: &ContentHash) -> Option<&EntityTemplate> {
        self.templates_by_hash.get(hash)
    }

    #[inline]
    pub fn get_template_by_version(
        &self,
        logical_id: &Identifier,
        version: u32,
    ) -> Option<&EntityTemplate> {
        let hash = self
            .by_logical_version
            .get(&(logical_id.clone(), version))?;
        self.templates_by_hash.get(hash)
    }

    /// Return the highest published version of `logical_id`, if any.
    pub fn latest_template(&self, logical_id: &Identifier) -> Option<&EntityTemplate> {
        let (_, hash) = self
            .by_logical_version
            .range((logical_id.clone(), 0)..=(logical_id.clone(), u32::MAX))
            .next_back()?;
        self.templates_by_hash.get(hash)
    }

    /// List all registered `(version, ContentHash)` pairs for `logical_id` in ascending version order.
    pub fn versions_of(&self, logical_id: &Identifier) -> Vec<(u32, ContentHash)> {
        self.by_logical_version
            .range((logical_id.clone(), 0)..=(logical_id.clone(), u32::MAX))
            .map(|((_, v), &hash)| (*v, hash))
            .collect()
    }

    #[inline]
    pub fn templates(&self) -> impl Iterator<Item = &EntityTemplate> {
        self.templates_by_hash.values()
    }

    #[inline]
    pub const fn orgs(&self) -> &OrgHierarchy {
        &self.orgs
    }

    /// Deterministic SHA-256 fingerprint across all registered templates and organization nodes.
    pub fn catalog_hash(&self) -> Result<ContentHash, SchemaError> {
        let payload = CanonicalCatalogHashPayload {
            templates: &self.templates_by_hash,
            orgs: &self.orgs,
        };
        let mut buf = Vec::with_capacity(256);
        buf.extend_from_slice(CATALOG_HASH_DOMAIN_TAG);
        let body = postcard::to_allocvec(&payload).map_err(|_| {
            SchemaError::CanonicalEncodingFailed {
                context: "CatalogRegistry",
            }
        })?;
        buf.extend_from_slice(&body);
        Ok(ContentHash::compute(&buf))
    }
}
