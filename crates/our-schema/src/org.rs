//! Organizational command hierarchy (`OrgNode`, `OrgHierarchy`, `FactionId`, `OrgId`)
//! (`DOMAIN_AND_DATA_MODEL.md §3.3`, `REQUIREMENTS.md §3.1.3`, `ROADMAP.md §1.2a`).
//!
//! Invariants:
//! 1. **Org-Space Decoupling**: `OrgNode` holds zero physical coordinates; centroids are aggregated
//!    dynamically from live `direct_members` and descendant subtrees during projection.
//! 2. **Strict Forest/DAG Acyclicity**: Self-loops (`A -> A`) and multi-hop cycles (`A -> B -> C -> A`)
//!    are rejected Fail-Fast via 3-color DFS at `OrgHierarchy` construction and deserialization.
//! 3. **Referential & Faction Integrity**: Duplicate `org_id`, `OrgId(0)`, `EntityId(0)`, dangling
//!    `parent_org`, and cross-faction parent links fail fast.

use core::fmt;
use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use our_spatial::EntityId;

use crate::dict::{EchelonLevel, RoEPolicy};
use crate::hash::ContentHash;
use crate::SchemaError;

/// Domain-separation prefix for deterministic `OrgHierarchy` SHA-256 hashing.
const ORG_HIERARCHY_HASH_DOMAIN_TAG: &[u8] = b"OUR_ORG_HIERARCHY_V1\0";

/// Force / faction identifier matching `proto::ServerWelcome.faction_id: uint32`.
///
/// `0` denotes neutral / unaligned; combatant or custom scenario factions use `1..`.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub struct FactionId(pub u32);

impl FactionId {
    pub const NEUTRAL: Self = Self(0);

    #[inline]
    pub const fn new(id: u32) -> Self {
        Self(id)
    }

    #[inline]
    pub const fn as_u32(self) -> u32 {
        self.0
    }
}

impl fmt::Display for FactionId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

/// Persistent organization node identifier (`>= 1`), matching `proto::ClusterMotionRecord.org_id`
/// and `proto::MissionTaskCmd.org_ids: repeated uint64`. `0` is forbidden as an unset sentinel.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(try_from = "u64", into = "u64")]
pub struct OrgId(u64);

impl TryFrom<u64> for OrgId {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: u64) -> Result<Self, Self::Error> {
        Self::try_new(raw)
    }
}

impl From<OrgId> for u64 {
    #[inline]
    fn from(id: OrgId) -> Self {
        id.0
    }
}

impl OrgId {
    #[inline]
    pub fn try_new(raw: u64) -> Result<Self, SchemaError> {
        if raw == 0 {
            return Err(SchemaError::InvalidNumericField {
                field: "OrgId",
                reason: "organization id must be >= 1 (0 is reserved as unset sentinel)",
            });
        }
        Ok(Self(raw))
    }

    #[inline]
    pub const fn as_u64(self) -> u64 {
        self.0
    }
}

impl fmt::Display for OrgId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawOrgNode {
    org_id: OrgId,
    faction_id: FactionId,
    name: String,
    echelon: EchelonLevel,
    #[serde(default)]
    parent_org: Option<OrgId>,
    #[serde(default)]
    direct_members: BTreeSet<EntityId>,
    #[serde(default)]
    roe: RoEPolicy,
}

/// Single command organization node decoupled from physical coordinates (`DOMAIN_AND_DATA_MODEL.md §3.3`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(try_from = "RawOrgNode")]
pub struct OrgNode {
    org_id: OrgId,
    faction_id: FactionId,
    name: String,
    echelon: EchelonLevel,
    #[serde(default)]
    parent_org: Option<OrgId>,
    #[serde(default)]
    direct_members: BTreeSet<EntityId>,
    #[serde(default)]
    roe: RoEPolicy,
}

impl TryFrom<RawOrgNode> for OrgNode {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawOrgNode) -> Result<Self, Self::Error> {
        Self::try_new(
            raw.org_id,
            raw.faction_id,
            raw.name,
            raw.echelon,
            raw.parent_org,
            raw.direct_members,
            raw.roe,
        )
    }
}

impl OrgNode {
    pub fn try_new(
        org_id: OrgId,
        faction_id: FactionId,
        name: impl Into<String>,
        echelon: EchelonLevel,
        parent_org: Option<OrgId>,
        direct_members: impl IntoIterator<Item = EntityId>,
        roe: RoEPolicy,
    ) -> Result<Self, SchemaError> {
        let trimmed = name.into().trim().to_owned();
        if trimmed.is_empty() {
            return Err(SchemaError::MissingRequiredText {
                field: "OrgNode.name",
            });
        }
        if parent_org == Some(org_id) {
            return Err(SchemaError::OrgCycleDetected {
                cycle: vec![org_id, org_id],
            });
        }

        let mut member_set = BTreeSet::new();
        for entity_id in direct_members {
            if entity_id == 0 {
                return Err(SchemaError::InvalidNumericField {
                    field: "OrgNode.direct_members",
                    reason: "EntityId must be >= 1 (0 is reserved as unset sentinel)",
                });
            }
            member_set.insert(entity_id);
        }

        Ok(Self {
            org_id,
            faction_id,
            name: trimmed,
            echelon,
            parent_org,
            direct_members: member_set,
            roe,
        })
    }

    #[inline]
    pub const fn org_id(&self) -> OrgId {
        self.org_id
    }

    #[inline]
    pub const fn faction_id(&self) -> FactionId {
        self.faction_id
    }

    #[inline]
    pub fn name(&self) -> &str {
        &self.name
    }

    #[inline]
    pub const fn echelon(&self) -> EchelonLevel {
        self.echelon
    }

    #[inline]
    pub const fn parent_org(&self) -> Option<OrgId> {
        self.parent_org
    }

    #[inline]
    pub const fn direct_members(&self) -> &BTreeSet<EntityId> {
        &self.direct_members
    }

    #[inline]
    pub const fn roe(&self) -> RoEPolicy {
        self.roe
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum VisitState {
    Unvisited,
    Visiting,
    Visited,
}

#[derive(Deserialize)]
struct RawOrgHierarchy {
    nodes: BTreeMap<OrgId, OrgNode>,
}

/// Validated, cycle-free organizational command forest (`BTreeMap<OrgId, OrgNode>`).
///
/// Order-independent: inserting the same set of `OrgNode`s in any order yields identical
/// hierarchy maps, sorted child lists, and deterministic `ContentHash`.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(try_from = "RawOrgHierarchy")]
pub struct OrgHierarchy {
    nodes: BTreeMap<OrgId, OrgNode>,
    #[serde(skip)]
    children_by_parent: BTreeMap<OrgId, Vec<OrgId>>,
    #[serde(skip)]
    roots: Vec<OrgId>,
}

impl TryFrom<RawOrgHierarchy> for OrgHierarchy {
    type Error = SchemaError;

    fn try_from(raw: RawOrgHierarchy) -> Result<Self, Self::Error> {
        Self::build_validated(raw.nodes)
    }
}

impl OrgHierarchy {
    pub fn try_from_nodes(nodes: impl IntoIterator<Item = OrgNode>) -> Result<Self, SchemaError> {
        let mut by_id = BTreeMap::new();
        for node in nodes {
            let org_id = node.org_id();
            if by_id.insert(org_id, node).is_some() {
                return Err(SchemaError::DuplicateOrgId { org_id });
            }
        }
        Self::build_validated(by_id)
    }

    fn build_validated(nodes: BTreeMap<OrgId, OrgNode>) -> Result<Self, SchemaError> {
        let mut children_by_parent: BTreeMap<OrgId, Vec<OrgId>> = BTreeMap::new();
        let mut roots = Vec::new();

        // 1. Check referential integrity (map key alignment + existing parent_org), same-faction parent rule,
        //    and forbid the same EntityId from being claimed by multiple opposing factions.
        let mut member_factions: BTreeMap<EntityId, (FactionId, OrgId)> = BTreeMap::new();
        for (&map_id, node) in &nodes {
            if map_id != node.org_id() {
                return Err(SchemaError::IllegalComponentCombination {
                    context: "OrgHierarchy.nodes",
                    reason: "map key OrgId does not match OrgNode.org_id",
                });
            }
            for &entity_id in node.direct_members() {
                if let Some(&(prev_faction, prev_org)) = member_factions.get(&entity_id) {
                    if prev_faction != node.faction_id() {
                        return Err(SchemaError::CrossFactionMemberConflict {
                            entity_id,
                            first_org: prev_org,
                            first_faction: prev_faction,
                            second_org: map_id,
                            second_faction: node.faction_id(),
                        });
                    }
                } else {
                    member_factions.insert(entity_id, (node.faction_id(), map_id));
                }
            }
            match node.parent_org() {
                None => roots.push(map_id),
                Some(parent_id) => {
                    let parent = nodes.get(&parent_id).ok_or_else(|| {
                        SchemaError::DanglingReference {
                            context: "OrgNode.parent_org",
                            target: parent_id.as_u64().to_string(),
                            reason: "parent OrgId does not exist in OrgHierarchy",
                        }
                    })?;
                    if parent.faction_id() != node.faction_id() {
                        return Err(SchemaError::CrossFactionParent {
                            org_id: map_id,
                            child_faction: node.faction_id(),
                            parent_org: parent_id,
                            parent_faction: parent.faction_id(),
                        });
                    }
                    children_by_parent.entry(parent_id).or_default().push(map_id);
                }
            }
        }

        // 2. Cycle detection across all nodes (catches detached pure cycles such as A <-> B with
        //    no root in that connected component!). Walks upward via parent links in O(N).
        let mut state: BTreeMap<OrgId, VisitState> = nodes
            .keys()
            .map(|&id| (id, VisitState::Unvisited))
            .collect();

        for &start_id in nodes.keys() {
            if state[&start_id] != VisitState::Unvisited {
                continue;
            }
            let mut chain: Vec<OrgId> = Vec::new();
            let mut cur = Some(start_id);
            while let Some(id) = cur {
                match state[&id] {
                    VisitState::Visited => break,
                    VisitState::Visiting => {
                        let start_idx = chain.iter().position(|&x| x == id).unwrap_or(0);
                        let mut cycle = chain[start_idx..].to_vec();
                        cycle.push(id);
                        return Err(SchemaError::OrgCycleDetected { cycle });
                    }
                    VisitState::Unvisited => {
                        state.insert(id, VisitState::Visiting);
                        chain.push(id);
                        cur = nodes[&id].parent_org();
                    }
                }
            }
            for visited_id in chain {
                state.insert(visited_id, VisitState::Visited);
            }
        }

        Ok(Self {
            nodes,
            children_by_parent,
            roots,
        })
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    #[inline]
    pub fn get(&self, org_id: OrgId) -> Option<&OrgNode> {
        self.nodes.get(&org_id)
    }

    #[inline]
    pub fn nodes(&self) -> &BTreeMap<OrgId, OrgNode> {
        &self.nodes
    }

    #[inline]
    pub fn roots(&self) -> &[OrgId] {
        &self.roots
    }

    #[inline]
    pub fn children_of(&self, org_id: OrgId) -> &[OrgId] {
        self.children_by_parent
            .get(&org_id)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    /// Collect all `EntityId` members across `root_org_id` and its entire descendant subtree
    /// in strictly ascending `EntityId` order (`DOMAIN_AND_DATA_MODEL.md §3.3, §3.5`).
    pub fn collect_subtree_members(&self, root_org_id: OrgId) -> Result<BTreeSet<EntityId>, SchemaError> {
        if !self.nodes.contains_key(&root_org_id) {
            return Err(SchemaError::DanglingReference {
                context: "OrgHierarchy::collect_subtree_members",
                target: root_org_id.as_u64().to_string(),
                reason: "requested OrgId does not exist in OrgHierarchy",
            });
        }
        let mut members = BTreeSet::new();
        let mut stack = vec![root_org_id];
        while let Some(id) = stack.pop() {
            let node = &self.nodes[&id];
            members.extend(node.direct_members().iter().copied());
            for &child in self.children_of(id) {
                stack.push(child);
            }
        }
        Ok(members)
    }

    /// Compute canonical domain-prefixed `SHA-256` fingerprint over the sorted `OrgNode` map.
    pub fn canonical_hash(&self) -> Result<ContentHash, SchemaError> {
        let mut buf = Vec::with_capacity(128);
        buf.extend_from_slice(ORG_HIERARCHY_HASH_DOMAIN_TAG);
        let body = postcard::to_allocvec(&self.nodes).map_err(|_| {
            SchemaError::CanonicalEncodingFailed {
                context: "OrgHierarchy",
            }
        })?;
        buf.extend_from_slice(&body);
        Ok(ContentHash::compute(&buf))
    }
}
