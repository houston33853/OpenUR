//! Server-side authentication & 8-permission orthogonal authorization (`REQUIREMENTS.md §7.1`,
//! `ROADMAP.md §1.3b`, Step `1.3b.1`).
//!
//! Enforces:
//! 1. **Zero Client-Claimed Authority**: Faction membership and `PermissionMask` are resolved
//!    exclusively from server-side `RoomAuthConfig` tokens (never parsed from untrusted strings).
//! 2. **Single Canonical Gatekeeper**: Every incoming `DecodedWireCommand` maps deterministically
//!    to its required `PermissionMask`, and every faction-scoped `KernelCommand` verifies target
//!    entity / organization ownership before queuing into `SimWorld`.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use our_schema::FactionId;
use our_sim_kernel::{
    CommandRejectReason, ControlSlotSet, IdentityComponent, KernelCommand, SimWorld,
};

use crate::wire::{DecodedWireCommand, PermissionMask};
use crate::SessionError;

/// Named orthogonal permissions matching `REQUIREMENTS.md §7.1` & `PermissionMask` bits `0..=7`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PermissionKind {
    Observation,
    Interaction,
    Control,
    Authoring,
    Publishing,
    Directing,
    Analysis,
    Administration,
}

impl PermissionKind {
    #[inline]
    pub const fn to_mask(self) -> PermissionMask {
        match self {
            Self::Observation => PermissionMask::OBSERVATION,
            Self::Interaction => PermissionMask::INTERACTION,
            Self::Control => PermissionMask::CONTROL,
            Self::Authoring => PermissionMask::AUTHORING,
            Self::Publishing => PermissionMask::PUBLISHING,
            Self::Directing => PermissionMask::DIRECTING,
            Self::Analysis => PermissionMask::ANALYSIS,
            Self::Administration => PermissionMask::ADMINISTRATION,
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawTokenGrant {
    faction_id: u32,
    permissions: Vec<PermissionKind>,
}

/// Validated server-side credential grant binding an opaque `auth_token` to `(FactionId, PermissionMask)`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(try_from = "RawTokenGrant")]
pub struct TokenGrant {
    pub faction_id: FactionId,
    pub permissions: PermissionMask,
}

impl TryFrom<RawTokenGrant> for TokenGrant {
    type Error = SessionError;

    fn try_from(raw: RawTokenGrant) -> Result<Self, Self::Error> {
        if raw.permissions.is_empty() {
            return Err(SessionError::InvalidConfig {
                field: "auth.tokens.permissions",
                reason: "token grant must declare at least one permission".to_owned(),
            });
        }
        let mut bits = 0u32;
        for p in raw.permissions {
            bits |= p.to_mask().bits();
        }
        Ok(Self {
            faction_id: FactionId::new(raw.faction_id),
            permissions: PermissionMask::try_from_bits(bits)?,
        })
    }
}

/// Room authentication policy configured inside `server.toml` `[auth]`.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RoomAuthConfig {
    /// When `true` and `tokens` is empty, `--local-mode` style empty-token host access is allowed.
    #[serde(default)]
    pub local_open_host: bool,
    /// Optional read-only anonymous fallback (`PermissionMask::OBSERVATION` only, NEVER Control/Directing).
    #[serde(default)]
    pub allow_anonymous_observer: bool,
    /// Server-side token -> `(FactionId, PermissionMask)` registry.
    #[serde(default)]
    pub tokens: BTreeMap<String, TokenGrant>,
}

impl RoomAuthConfig {
    pub fn local_single_player() -> Self {
        Self {
            local_open_host: true,
            allow_anonymous_observer: false,
            tokens: BTreeMap::new(),
        }
    }

    pub fn validate(&self) -> Result<(), SessionError> {
        for token in self.tokens.keys() {
            if token.trim().is_empty() {
                return Err(SessionError::InvalidConfig {
                    field: "auth.tokens",
                    reason: "auth token key cannot be empty or whitespace".to_owned(),
                });
            }
        }
        if self.local_open_host && !self.tokens.is_empty() {
            return Err(SessionError::InvalidConfig {
                field: "auth.local_open_host",
                reason: "cannot combine local_open_host=true with explicit auth.tokens".to_owned(),
            });
        }
        Ok(())
    }

    /// Authenticate a `ClientHello.auth_token` Fail-Fast against server-side policy.
    pub fn authenticate(&self, auth_token: &str) -> Result<(FactionId, PermissionMask), SessionError> {
        if let Some(grant) = self.tokens.get(auth_token) {
            return Ok((grant.faction_id, grant.permissions));
        }
        if self.local_open_host {
            if auth_token == "observer" {
                return Ok((FactionId::new(1), PermissionMask::OBSERVATION));
            }
            if auth_token.is_empty() {
                return Ok((FactionId::new(1), PermissionMask::LOCAL_FULL));
            }
            return Err(SessionError::HandshakeRejected {
                reason: "unrecognized auth_token in local_open_host mode".to_owned(),
            });
        }
        if auth_token.is_empty() && self.allow_anonymous_observer {
            return Ok((FactionId::NEUTRAL, PermissionMask::OBSERVATION));
        }
        Err(SessionError::HandshakeRejected {
            reason: "invalid or missing auth_token".to_owned(),
        })
    }
}

/// Single canonical permission requirement lookup per wire command category (`REQUIREMENTS.md §7.1`).
pub fn required_permission_for_command(cmd: &DecodedWireCommand) -> PermissionMask {
    match cmd {
        DecodedWireCommand::Kernel(_) => PermissionMask::CONTROL,
        DecodedWireCommand::SetTimeScale { .. }
        | DecodedWireCommand::DirectorIntervention { .. } => PermissionMask::DIRECTING,
        DecodedWireCommand::ReplaySeek { .. } | DecodedWireCommand::ForkSession { .. } => {
            PermissionMask::ANALYSIS
        }
    }
}

/// Structured authority rejection returned before queuing commands into `SimWorld`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AuthorityReject {
    pub reason: CommandRejectReason,
    pub detail: &'static str,
}

/// Verify both faction ownership and session lease ownership before queueing `cmd` into `SimWorld`
/// (`AC-027` / `Step 1.3b.1`, prevents cross-faction spoofing and same-faction lease-token hijacking).
pub fn verify_command_authority(
    world: &SimWorld,
    session_id: u64,
    session_faction: FactionId,
    cmd: &KernelCommand,
) -> Result<(), AuthorityReject> {
    let check_entity = |eid: u64| -> Result<(), AuthorityReject> {
        let Some(handle) = world.ecs_handle(eid) else {
            // Missing EntityId will fail deterministically inside kernel Stage 1/3/6 with EntityNotFound.
            return Ok(());
        };
        let Ok(id) = world.ecs().get::<&IdentityComponent>(handle) else {
            return Err(AuthorityReject {
                reason: CommandRejectReason::CrossFactionCommand,
                detail: "target entity missing IdentityComponent",
            });
        };
        if id.faction_id != session_faction {
            return Err(AuthorityReject {
                reason: CommandRejectReason::CrossFactionCommand,
                detail: "cross-faction entity command forbidden",
            });
        }
        Ok(())
    };

    let check_lease_holder =
        |eid: u64, slot_id: &our_schema::Identifier| -> Result<(), AuthorityReject> {
            let Some(handle) = world.ecs_handle(eid) else {
                return Ok(());
            };
            if let Ok(slots) = world.ecs().get::<&ControlSlotSet>(handle) {
                if let Some(slot) = slots.slots.get(slot_id) {
                    if let Some(lease) = slot.active_lease {
                        if lease.holder_session_id != session_id {
                            return Err(AuthorityReject {
                                reason: CommandRejectReason::InvalidOrExpiredLease,
                                detail: "lease is held by a different session",
                            });
                        }
                    }
                }
            }
            Ok(())
        };

    match cmd {
        KernelCommand::SetMotionIntent { target_entity_id, .. }
        | KernelCommand::SetEmconLevel { target_entity_id, .. }
        | KernelCommand::AcquireControlLease { target_entity_id, .. }
        | KernelCommand::SetLocalControlMode { target_entity_id, .. }
        | KernelCommand::SetVisualMatching { target_entity_id, .. }
        | KernelCommand::SetPosture { target_entity_id, .. }
        | KernelCommand::TriggerEffector { target_entity_id, .. }
        | KernelCommand::SetTdlMemberships { target_entity_id, .. } => {
            check_entity(*target_entity_id)?;
        }
        KernelCommand::ReleaseControlLease {
            target_entity_id,
            slot_id,
            ..
        }
        | KernelCommand::LeaseHeartbeat {
            target_entity_id,
            slot_id,
            ..
        }
        | KernelCommand::ControlSlotInput {
            target_entity_id,
            slot_id,
            ..
        } => {
            check_entity(*target_entity_id)?;
            check_lease_holder(*target_entity_id, slot_id)?;
        }
        KernelCommand::MissionTask {
            entity_ids,
            org_ids,
            ..
        } => {
            for &eid in entity_ids {
                check_entity(eid)?;
            }
            for &org_id in org_ids {
                if let Some(org) = world.catalog().orgs().get(org_id) {
                    if org.faction_id() != session_faction {
                        return Err(AuthorityReject {
                            reason: CommandRejectReason::CrossFactionCommand,
                            detail: "cross-faction OrgNode MissionTask forbidden",
                        });
                    }
                }
            }
        }
        KernelCommand::DesignateTarget {
            sensor_entity_id,
            shooter_entity_ids,
            ..
        } => {
            check_entity(*sensor_entity_id)?;
            for &eid in shooter_entity_ids {
                check_entity(eid)?;
            }
        }
        KernelCommand::EmbarkControl {
            carrier_entity_id,
            child_entity_id,
            ..
        } => {
            check_entity(*carrier_entity_id)?;
            check_entity(*child_entity_id)?;
        }
        KernelCommand::SetGnssDenialZone { .. } | KernelCommand::ClearGnssDenialZone { .. } => {
            return Err(AuthorityReject {
                reason: CommandRejectReason::RemoteTakeoverDisallowed,
                detail: "GNSS denial zones require DirectorIntervention",
            });
        }
    }
    Ok(())
}
