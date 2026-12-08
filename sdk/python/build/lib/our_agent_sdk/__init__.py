"""OUR (Open Unmanned waR) pure-async QUIC external policy Agent SDK (`ROADMAP.md §1.4b.2`).

One isomorphic API for both agent roles (`REQUIREMENTS.md §5.1`):
- `AgentRole.ONBOARD_AI`: front-line onboard edge compute (own platform + local sensors only);
- `AgentRole.SIMULATED_OPERATOR_AI`: rear C2 simulated operator (faction tracks + C2 reports).
"""

from .session import AgentSession
from .state_frame import StateFrameDecodeError, decode_state_frame
from .types import (
    ActiveControlMode,
    AgentConnectConfig,
    AgentRole,
    AgentSdkError,
    BoundingSphereEcef,
    ConnectionClosedError,
    ControlFallbackReason,
    EcefPos,
    EffectAimTarget,
    EmconLevel,
    InfoKind,
    InvalidConfigError,
    LeaseRejectedError,
    LeaseRevokedError,
    LinkState,
    ObservationSnapshot,
    PerceivedOwnUnit,
    PerceivedTrackContact,
    PolicyDecision,
    PostureState,
    SlotBinding,
    SlotControlAction,
    SyncTier,
    TlsVerificationError,
    TransformEcef,
    compute_intercept_stick,
    ellipsoid_normal_ecef,
)

__all__ = [
    "ActiveControlMode",
    "AgentConnectConfig",
    "AgentRole",
    "AgentSdkError",
    "AgentSession",
    "BoundingSphereEcef",
    "ConnectionClosedError",
    "ControlFallbackReason",
    "EcefPos",
    "EffectAimTarget",
    "EmconLevel",
    "InfoKind",
    "InvalidConfigError",
    "LeaseRejectedError",
    "LeaseRevokedError",
    "LinkState",
    "ObservationSnapshot",
    "PerceivedOwnUnit",
    "PerceivedTrackContact",
    "PolicyDecision",
    "PostureState",
    "SlotBinding",
    "SlotControlAction",
    "StateFrameDecodeError",
    "SyncTier",
    "TlsVerificationError",
    "TransformEcef",
    "compute_intercept_stick",
    "decode_state_frame",
    "ellipsoid_normal_ecef",
]
