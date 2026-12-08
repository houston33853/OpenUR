"""Strongly-typed dual-role configuration, merged dual-channel `ObservationSnapshot`,
and WGS84 ellipsoid tangent-plane intercept guidance helpers (`ROADMAP.md §1.4b.2`).

Isomorphic Python counterpart to `crates/our-agent-sdk/src/types.rs`.
Strictly zero hardware flight-controller protocol dependencies (`REQUIREMENTS.md §8.2`).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from enum import Enum, IntEnum
import json
import math
import pathlib
import re
from typing import Any

from .state_frame import DecodedStateFrame

DEFAULT_HEARTBEAT_INTERVAL_SEC: float = 0.400
MAX_RECENT_AGENT_EVENTS: int = 128

# Canonical identifier syntax matching `our_schema::Identifier` (`1..=64` ASCII `[a-zA-Z0-9_.:/-]`).
_IDENT_RE = re.compile(r"^[A-Za-z0-9_.:/\-]{1,64}$")

# WGS84 ellipsoid constants matching `crates/our-spatial/src/coords.rs`.
WGS84_SEMI_MAJOR_M: float = 6_378_137.0
WGS84_INV_FLATTENING: float = 298.257_223_563
WGS84_FLATTENING: float = 1.0 / WGS84_INV_FLATTENING
WGS84_SEMI_MINOR_M: float = WGS84_SEMI_MAJOR_M * (1.0 - WGS84_FLATTENING)
WGS84_ECC_SQ: float = WGS84_FLATTENING * (2.0 - WGS84_FLATTENING)
WGS84_SECOND_ECC_SQ: float = WGS84_ECC_SQ / (1.0 - WGS84_ECC_SQ)
MIN_VALID_ALT_M: float = -100_000.0


class AgentSdkError(Exception):
    """Base fail-fast error type for `our_agent_sdk`."""


class InvalidConfigError(AgentSdkError):
    """Raised on invalid agent connection, identifier, or coordinate parameters."""


class TlsVerificationError(AgentSdkError):
    """Raised when the server's TLS certificate fails SHA-256 pinning or CA chain verification."""


class ConnectionClosedError(AgentSdkError):
    """Raised when the QUIC connection closes unexpectedly or is already shut down."""


class LeaseRejectedError(AgentSdkError):
    """Raised when `AcquireLeaseReq` is rejected by `our-server` or times out."""

    def __init__(self, entity_id: int, slot_id: str, reason: str) -> None:
        super().__init__(
            f"server rejected slot lease on entity {entity_id} slot '{slot_id}': {reason}"
        )
        self.entity_id = entity_id
        self.slot_id = slot_id
        self.reason = reason


class LeaseRevokedError(AgentSdkError):
    """Raised when an active slot lease is revoked (`CommsLost`, `LeaseTimeout`, preemption, etc.)."""

    def __init__(
        self,
        entity_id: int,
        slot_id: str,
        reason: ControlFallbackReason | None,
        fallback_mode: ActiveControlMode,
    ) -> None:
        super().__init__(
            f"slot lease on entity {entity_id} slot '{slot_id}' revoked "
            f"(reason={reason.value if reason else None}, fallback_mode={fallback_mode.name})"
        )
        self.entity_id = entity_id
        self.slot_id = slot_id
        self.reason = reason
        self.fallback_mode = fallback_mode


def validate_identifier(raw: str, field_name: str = "identifier") -> str:
    if not isinstance(raw, str) or not _IDENT_RE.match(raw):
        raise InvalidConfigError(f"invalid {field_name} {raw!r}")
    return raw


class SyncTier(IntEnum):
    STRATEGIC = 1
    OPERATIONAL = 2
    TACTICAL = 3
    UNIT = 4


class ActiveControlMode(IntEnum):
    SCRIPTED_BOT = 1
    ONBOARD_AI = 2
    SIMULATED_OPERATOR_AI = 3
    HUMAN_REMOTE = 4

    @classmethod
    def from_wire_or_name(cls, val: int | str | None) -> ActiveControlMode | None:
        if isinstance(val, int):
            return cls(val) if 1 <= val <= 4 else None
        if isinstance(val, str):
            mapping = {
                "ScriptedBot": cls.SCRIPTED_BOT,
                "OnboardAI": cls.ONBOARD_AI,
                "SimulatedOperatorAI": cls.SIMULATED_OPERATOR_AI,
                "HumanRemote": cls.HUMAN_REMOTE,
            }
            return mapping.get(val)
        return None


class AgentRole(Enum):
    """Physical & informational domain role of an external policy agent (`REQUIREMENTS.md §5.1`)."""

    ONBOARD_AI = ActiveControlMode.ONBOARD_AI
    SIMULATED_OPERATOR_AI = ActiveControlMode.SIMULATED_OPERATOR_AI

    def to_wire_pb(self) -> int:
        return int(self.value)


class LinkState(IntEnum):
    CONNECTED = 1
    DEGRADED = 2
    LOST = 3

    @classmethod
    def from_wire(cls, val: int) -> LinkState | None:
        return cls(val) if 1 <= val <= 3 else None


class InfoKind(IntEnum):
    ACTUAL = 1
    OBSERVED = 2
    REPORTED = 3
    ESTIMATED = 4
    HISTORICAL = 5
    ANNOTATION = 6

    @classmethod
    def from_wire(cls, val: int) -> InfoKind:
        return cls(val) if 1 <= val <= 6 else cls.OBSERVED


class PostureState(IntEnum):
    TRANSIT = 1
    COMBAT = 2
    STEALTH = 3
    DEPLOYING = 4

    @classmethod
    def from_wire(cls, val: int) -> PostureState | None:
        return cls(val) if 1 <= val <= 4 else None


class EmconLevel(IntEnum):
    ALPHA = 1
    BRAVO = 2
    CHARLIE = 3
    DELTA = 4


class ControlFallbackReason(Enum):
    COMMS_LOST = "CommsLost"
    LEASE_TIMEOUT = "LeaseTimeout"
    ENTITY_EMBARKED = "EntityEmbarked"

    @classmethod
    def from_json_str(cls, raw: str | None) -> ControlFallbackReason | None:
        for member in cls:
            if member.value == raw:
                return member
        return None


@dataclass(frozen=True, slots=True)
class EcefPos:
    x: float
    y: float
    z: float

    def __post_init__(self) -> None:
        if not (math.isfinite(self.x) and math.isfinite(self.y) and math.isfinite(self.z)):
            raise InvalidConfigError("EcefPos contains non-finite coordinate")

    def distance_sq_m2(self, other: EcefPos) -> float:
        dx = self.x - other.x
        dy = self.y - other.y
        dz = self.z - other.z
        return dx * dx + dy * dy + dz * dz

    def distance_m(self, other: EcefPos) -> float:
        return math.sqrt(self.distance_sq_m2(other))


@dataclass(frozen=True, slots=True)
class TransformEcef:
    space_zone_id: int
    pos_ecef: EcefPos
    ori_quat: tuple[float, float, float, float]


@dataclass(frozen=True, slots=True)
class BoundingSphereEcef:
    center: EcefPos
    radius_m: float
    space_zone_id: int = 0

    def __post_init__(self) -> None:
        if not math.isfinite(self.radius_m) or self.radius_m < 0.0:
            raise InvalidConfigError("BoundingSphereEcef.radius_m must be finite and >= 0")


@dataclass(frozen=True, slots=True)
class ImpactZone:
    center_ecef: EcefPos
    semi_major_m: float
    semi_minor_m: float
    orientation_rad: float


@dataclass(frozen=True, slots=True)
class AgentConnectConfig:
    host: str
    port: int
    client_id: str
    auth_token: str
    role: AgentRole
    pinned_cert_sha256: str | None = None
    ca_pem_path: pathlib.Path | None = None
    server_name: str = "localhost"
    sync_tier: SyncTier = SyncTier.UNIT
    focus_region: BoundingSphereEcef | None = None
    heartbeat_interval_sec: float = DEFAULT_HEARTBEAT_INTERVAL_SEC

    @classmethod
    def pinned(
        cls,
        server_addr: str | tuple[str, int],
        cert_sha256_hex: str,
        client_id: str,
        auth_token: str,
        role: AgentRole,
    ) -> AgentConnectConfig:
        host, port = _parse_addr(server_addr)
        return cls(
            host=host,
            port=port,
            client_id=client_id,
            auth_token=auth_token,
            role=role,
            pinned_cert_sha256=cert_sha256_hex.strip().lower(),
        )

    def validate(self) -> None:
        if not self.host.strip():
            raise InvalidConfigError("host must be non-empty")
        if not (1 <= self.port <= 65535):
            raise InvalidConfigError(f"port {self.port} outside [1, 65535]")
        if not self.client_id.strip():
            raise InvalidConfigError("client_id must be non-empty")
        if not self.server_name.strip():
            raise InvalidConfigError("server_name must be non-empty")
        if not math.isfinite(self.heartbeat_interval_sec) or self.heartbeat_interval_sec <= 0.0:
            raise InvalidConfigError("heartbeat_interval_sec must be finite and > 0")
        has_pin = self.pinned_cert_sha256 is not None
        has_ca = self.ca_pem_path is not None
        if has_pin == has_ca:
            raise InvalidConfigError(
                "specify exactly one of pinned_cert_sha256 or ca_pem_path (never insecure unverified TLS)"
            )
        if self.pinned_cert_sha256 is not None:
            pin = self.pinned_cert_sha256
            if len(pin) != 64 or any(c not in "0123456789abcdef" for c in pin.lower()):
                raise InvalidConfigError(
                    "pinned_cert_sha256 must be a 64-character hex SHA-256 digest"
                )
        if self.ca_pem_path is not None and not pathlib.Path(self.ca_pem_path).is_file():
            raise InvalidConfigError(f"ca_pem_path {self.ca_pem_path} does not exist")


def _parse_addr(addr: str | tuple[str, int]) -> tuple[str, int]:
    if isinstance(addr, tuple):
        return addr[0], int(addr[1])
    raw = addr.strip()
    if raw.startswith("["):
        end_bracket = raw.find("]")
        if end_bracket < 0 or not raw[end_bracket + 1 :].startswith(":"):
            raise InvalidConfigError(f"invalid IPv6 host:port {addr!r}")
        return raw[1:end_bracket], int(raw[end_bracket + 2 :])
    if ":" not in raw:
        raise InvalidConfigError(f"expected '<host>:<port>', got {addr!r}")
    host, port_s = raw.rsplit(":", 1)
    return host, int(port_s)


@dataclass(frozen=True, slots=True)
class SlotBinding:
    entity_id: int
    slot_id: str
    lease_token: int
    role: AgentRole


@dataclass(frozen=True, slots=True)
class SlotLeaseStatus:
    is_active: bool
    lease_token: int
    active_or_fallback_mode: ActiveControlMode
    revoke_reason: ControlFallbackReason | None = None


@dataclass(frozen=True, slots=True)
class SlotControlAction:
    desired_throttle: float
    desired_yaw_rate: float
    desired_pitch_or_climb: float
    gimbal_yaw: float = 0.0
    gimbal_pitch: float = 0.0
    requested_posture: PostureState | None = None

    def __post_init__(self) -> None:
        for name, val in (
            ("desired_throttle", self.desired_throttle),
            ("desired_yaw_rate", self.desired_yaw_rate),
            ("desired_pitch_or_climb", self.desired_pitch_or_climb),
            ("gimbal_yaw", self.gimbal_yaw),
            ("gimbal_pitch", self.gimbal_pitch),
        ):
            if not math.isfinite(val):
                raise InvalidConfigError(f"SlotControlAction.{name} must be finite, got {val!r}")

    @classmethod
    def flight(
        cls,
        throttle: float,
        yaw_rate: float,
        pitch_or_climb: float,
        posture: PostureState | None = None,
    ) -> SlotControlAction:
        return cls(
            desired_throttle=throttle,
            desired_yaw_rate=yaw_rate,
            desired_pitch_or_climb=pitch_or_climb,
            requested_posture=posture,
        )


@dataclass(frozen=True, slots=True)
class EffectAimTarget:
    point_ecef: EcefPos | None = None
    track_id: int | None = None
    target_entity_id: int | None = None

    def __post_init__(self) -> None:
        set_count = (
            (self.point_ecef is not None)
            + (self.track_id is not None)
            + (self.target_entity_id is not None)
        )
        if set_count != 1:
            raise InvalidConfigError(
                f"EffectAimTarget must specify exactly one of point_ecef, track_id, or target_entity_id (got {set_count})"
            )

    @classmethod
    def at_point(cls, pos: EcefPos) -> EffectAimTarget:
        return cls(point_ecef=pos)

    @classmethod
    def at_track(cls, track_id: int) -> EffectAimTarget:
        return cls(track_id=track_id)

    @classmethod
    def at_entity(cls, entity_id: int) -> EffectAimTarget:
        return cls(target_entity_id=entity_id)


class _DecisionKind(Enum):
    ACTUATE = 1
    HOLD_STANDBY = 2
    TRIGGER_EFFECTOR = 3
    SET_EMCON = 4
    RELEASE_AND_EXIT = 5


@dataclass(frozen=True, slots=True)
class PolicyDecision:
    _kind: _DecisionKind
    action: SlotControlAction | None = None
    effector_slot_id: str | None = None
    aim: EffectAimTarget | None = None
    emcon: EmconLevel | None = None

    @classmethod
    def actuate(cls, action: SlotControlAction) -> PolicyDecision:
        return cls(_kind=_DecisionKind.ACTUATE, action=action)

    @classmethod
    def hold_standby(cls) -> PolicyDecision:
        return cls(_kind=_DecisionKind.HOLD_STANDBY)

    @classmethod
    def trigger_effector(cls, effector_slot_id: str, aim: EffectAimTarget) -> PolicyDecision:
        return cls(
            _kind=_DecisionKind.TRIGGER_EFFECTOR,
            effector_slot_id=effector_slot_id,
            aim=aim,
        )

    @classmethod
    def set_emcon(cls, emcon: EmconLevel) -> PolicyDecision:
        return cls(_kind=_DecisionKind.SET_EMCON, emcon=emcon)

    @classmethod
    def release_and_exit(cls) -> PolicyDecision:
        return cls(_kind=_DecisionKind.RELEASE_AND_EXIT)


@dataclass(slots=True)
class PerceivedOwnUnit:
    entity_id: int
    info_kind: InfoKind
    observed_tick: int
    transform: TransformEcef
    vel_ecef: tuple[float, float, float]
    health_ratio: float
    link_state: LinkState | None
    control_mode: ActiveControlMode | None
    posture: PostureState | None
    embarked_in_parent: int | None
    pos_uncertainty: ImpactZone | None


@dataclass(slots=True)
class PerceivedTrackContact:
    track_id: int
    info_kind: InfoKind
    observed_tick: int
    confidence: float
    transform: TransformEcef
    vel_ecef: tuple[float, float, float]
    pos_uncertainty: ImpactZone | None
    function_code: str


@dataclass(frozen=True, slots=True)
class FactEventRecord:
    tick: int
    seq_in_tick: int
    min_tier: int
    source_kind: str
    event_type: str
    payload: dict[str, Any]


@dataclass
class ObservationSnapshot:
    session_id: int
    faction_id: int
    permission_mask: int
    fixed_dt_ms: int
    server_tick: int
    actual_speed: float
    is_paused: bool
    own_units: dict[int, PerceivedOwnUnit] = field(default_factory=dict)
    track_contacts: dict[int, PerceivedTrackContact] = field(default_factory=dict)
    leases: dict[tuple[int, str], SlotLeaseStatus] = field(default_factory=dict)
    recent_events: deque[FactEventRecord] = field(
        default_factory=lambda: deque(maxlen=MAX_RECENT_AGENT_EVENTS)
    )

    @classmethod
    def from_welcome(cls, welcome: Any) -> ObservationSnapshot:
        return cls(
            session_id=int(welcome.assigned_session_id),
            faction_id=int(welcome.faction_id),
            permission_mask=int(welcome.permission_mask),
            fixed_dt_ms=int(welcome.fixed_dt_ms),
            server_tick=int(welcome.current_tick),
            actual_speed=float(welcome.actual_speed),
            is_paused=bool(welcome.is_paused),
        )

    def copy_snapshot(self) -> ObservationSnapshot:
        return ObservationSnapshot(
            session_id=self.session_id,
            faction_id=self.faction_id,
            permission_mask=self.permission_mask,
            fixed_dt_ms=self.fixed_dt_ms,
            server_tick=self.server_tick,
            actual_speed=self.actual_speed,
            is_paused=self.is_paused,
            own_units={
                k: PerceivedOwnUnit(
                    entity_id=u.entity_id,
                    info_kind=u.info_kind,
                    observed_tick=u.observed_tick,
                    transform=u.transform,
                    vel_ecef=u.vel_ecef,
                    health_ratio=u.health_ratio,
                    link_state=u.link_state,
                    control_mode=u.control_mode,
                    posture=u.posture,
                    embarked_in_parent=u.embarked_in_parent,
                    pos_uncertainty=u.pos_uncertainty,
                )
                for k, u in self.own_units.items()
            },
            track_contacts={
                k: PerceivedTrackContact(
                    track_id=t.track_id,
                    info_kind=t.info_kind,
                    observed_tick=t.observed_tick,
                    confidence=t.confidence,
                    transform=t.transform,
                    vel_ecef=t.vel_ecef,
                    pos_uncertainty=t.pos_uncertainty,
                    function_code=t.function_code,
                )
                for k, t in self.track_contacts.items()
            },
            leases=dict(self.leases),
            recent_events=deque(self.recent_events, maxlen=MAX_RECENT_AGENT_EVENTS),
        )

    def own_unit(self, entity_id: int) -> PerceivedOwnUnit | None:
        return self.own_units.get(entity_id)

    def nearest_track_to(
        self, space_zone_id: int, origin: EcefPos
    ) -> PerceivedTrackContact | None:
        best: PerceivedTrackContact | None = None
        best_d2 = math.inf
        for contact in self.track_contacts.values():
            if contact.transform.space_zone_id != space_zone_id:
                continue
            d2 = origin.distance_sq_m2(contact.transform.pos_ecef)
            if d2 < best_d2:
                best_d2 = d2
                best = contact
        return best

    def apply_snapshot_batch(self, batch: Any) -> None:
        if batch.is_replay_frame or int(batch.server_tick) < self.server_tick:
            return
        self.server_tick = int(batch.server_tick)
        next_own: dict[int, PerceivedOwnUnit] = {}
        next_tracks: dict[int, PerceivedTrackContact] = {}

        for raw in batch.entities:
            if not raw.HasField("est_transform") or not raw.est_transform.HasField("pos_ecef"):
                continue
            tf_pb = raw.est_transform
            try:
                pos = EcefPos(tf_pb.pos_ecef.x, tf_pb.pos_ecef.y, tf_pb.pos_ecef.z)
            except InvalidConfigError:
                continue
            if tf_pb.HasField("ori_quat"):
                q = tf_pb.ori_quat
                ori = _normalize_quat(q.x, q.y, q.z, q.w)
            else:
                ori = (0.0, 0.0, 0.0, 1.0)
            if ori is None:
                continue
            tf = TransformEcef(int(tf_pb.space_zone_id), pos, ori)
            vel = (
                (raw.est_vel_ecef.x, raw.est_vel_ecef.y, raw.est_vel_ecef.z)
                if raw.HasField("est_vel_ecef")
                else (0.0, 0.0, 0.0)
            )
            unc: ImpactZone | None = None
            if raw.HasField("pos_uncertainty") and raw.pos_uncertainty.HasField("center_ecef"):
                u = raw.pos_uncertainty
                try:
                    cpos = EcefPos(u.center_ecef.x, u.center_ecef.y, u.center_ecef.z)
                    unc = ImpactZone(
                        center_ecef=cpos,
                        semi_major_m=float(u.semi_major_m),
                        semi_minor_m=float(u.semi_minor_m),
                        orientation_rad=float(u.orientation_rad),
                    )
                except InvalidConfigError:
                    unc = None

            info_kind = InfoKind.from_wire(int(raw.info_kind))
            has_sym = raw.HasField("symbol")
            # Friendly (`AFFILIATION_FRIENDLY = 1`) is ALWAYS an own-faction unit, including
            # `ESTIMATED` / `HISTORICAL` frozen C2 reports during radio silence (`1.4a.0b`).
            is_own = has_sym and int(raw.symbol.affiliation) == 1
            oid = int(raw.track_or_entity_id)

            if is_own:
                health = float(raw.symbol.health_ratio) if has_sym else 1.0
                link = LinkState.from_wire(int(raw.symbol.comms_state)) if has_sym else None
                mode = (
                    ActiveControlMode.from_wire_or_name(int(raw.symbol.control_mode))
                    if has_sym
                    else None
                )
                posture = PostureState.from_wire(int(raw.posture))
                embarked = int(raw.embarked_in_parent) if raw.embarked_in_parent != 0 else None
                next_own[oid] = PerceivedOwnUnit(
                    entity_id=oid,
                    info_kind=info_kind,
                    observed_tick=int(raw.observed_tick),
                    transform=tf,
                    vel_ecef=vel,
                    health_ratio=health,
                    link_state=link,
                    control_mode=mode,
                    posture=posture,
                    embarked_in_parent=embarked,
                    pos_uncertainty=unc,
                )
            else:
                fn_code = str(raw.symbol.function_code) if has_sym else "unknown"
                next_tracks[oid] = PerceivedTrackContact(
                    track_id=oid,
                    info_kind=info_kind,
                    observed_tick=int(raw.observed_tick),
                    confidence=float(raw.confidence),
                    transform=tf,
                    vel_ecef=vel,
                    pos_uncertainty=unc,
                    function_code=fn_code,
                )

        self.own_units = next_own
        self.track_contacts = next_tracks

    def apply_state_frame(self, frame: DecodedStateFrame) -> None:
        if frame.is_cluster or frame.is_replay_frame or frame.tick < self.server_tick:
            return
        self.server_tick = frame.tick

        for rec in frame.unit_records:
            pos = EcefPos(*rec.pos_ecef)
            tf = TransformEcef(rec.space_zone_u8, pos, rec.ori_quat)
            info_kind = InfoKind.from_wire(rec.info_kind_raw)
            # `ACTUAL (1)` or `REPORTED (3)` in StateFrame correspond exclusively to own-faction platforms.
            if info_kind in (InfoKind.ACTUAL, InfoKind.REPORTED):
                link = LinkState.from_wire(rec.link_state_raw)
                mode = ActiveControlMode.from_wire_or_name(rec.control_mode_raw)
                health = max(0.0, min(1.0, rec.health_u8 / 255.0))
                existing = self.own_units.get(rec.track_or_entity_id)
                if existing is not None:
                    existing.info_kind = info_kind
                    existing.observed_tick = frame.tick
                    existing.transform = tf
                    existing.vel_ecef = rec.vel_ecef_mps
                    existing.health_ratio = health
                    existing.link_state = link
                    existing.control_mode = mode
                    existing.pos_uncertainty = None
                else:
                    self.own_units[rec.track_or_entity_id] = PerceivedOwnUnit(
                        entity_id=rec.track_or_entity_id,
                        info_kind=info_kind,
                        observed_tick=frame.tick,
                        transform=tf,
                        vel_ecef=rec.vel_ecef_mps,
                        health_ratio=health,
                        link_state=link,
                        control_mode=mode,
                        posture=None,
                        embarked_in_parent=None,
                        pos_uncertainty=None,
                    )
            else:
                existing_t = self.track_contacts.get(rec.track_or_entity_id)
                if existing_t is not None:
                    existing_t.info_kind = info_kind
                    existing_t.observed_tick = frame.tick
                    existing_t.transform = tf
                    existing_t.vel_ecef = rec.vel_ecef_mps
                else:
                    self.track_contacts[rec.track_or_entity_id] = PerceivedTrackContact(
                        track_id=rec.track_or_entity_id,
                        info_kind=info_kind,
                        observed_tick=frame.tick,
                        confidence=0.75,
                        transform=tf,
                        vel_ecef=rec.vel_ecef_mps,
                        pos_uncertainty=None,
                        function_code="unknown",
                    )

    def apply_fact_events(self, batch: Any) -> None:
        if batch.is_replay_stream:
            return
        self.server_tick = max(self.server_tick, int(batch.to_tick))

        for raw in batch.events:
            try:
                decoded = json.loads(bytes(raw.payload_json).decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if not isinstance(decoded, dict) or len(decoded) != 1:
                continue
            variant_name, body = next(iter(decoded.items()))
            if not isinstance(body, dict):
                body = {"value": body}

            if variant_name == "ControlLeaseAcquired":
                key = (int(body["entity_id"]), str(body["slot_id"]))
                mode = (
                    ActiveControlMode.from_wire_or_name(body.get("active_mode"))
                    or ActiveControlMode.ONBOARD_AI
                )
                holder = int(body["holder_session_id"])
                tok = int(body["lease_token"])
                if holder == self.session_id:
                    self.leases[key] = SlotLeaseStatus(
                        is_active=True,
                        lease_token=tok,
                        active_or_fallback_mode=mode,
                    )
                else:
                    cur = self.leases.get(key)
                    if cur is not None and cur.is_active:
                        self.leases[key] = SlotLeaseStatus(
                            is_active=True,
                            lease_token=cur.lease_token,
                            active_or_fallback_mode=mode,
                        )
            elif variant_name == "ControlLeaseFallback":
                key = (int(body["entity_id"]), str(body["slot_id"]))
                cur = self.leases.get(key)
                if cur is not None and cur.is_active:
                    revoked_tok = int(body["revoked_token"])
                    fb_mode = (
                        ActiveControlMode.from_wire_or_name(body.get("fallback_mode"))
                        or ActiveControlMode.SCRIPTED_BOT
                    )
                    reason = ControlFallbackReason.from_json_str(body.get("reason"))
                    if cur.lease_token == revoked_tok:
                        self.leases[key] = SlotLeaseStatus(
                            is_active=False,
                            lease_token=revoked_tok,
                            active_or_fallback_mode=fb_mode,
                            revoke_reason=reason,
                        )
                    else:
                        self.leases[key] = SlotLeaseStatus(
                            is_active=True,
                            lease_token=cur.lease_token,
                            active_or_fallback_mode=fb_mode,
                        )
            elif variant_name == "ControlLeaseReleased":
                key = (int(body["entity_id"]), str(body["slot_id"]))
                cur = self.leases.get(key)
                if cur is not None and cur.is_active:
                    rel_tok = int(body["released_token"])
                    new_mode = (
                        ActiveControlMode.from_wire_or_name(body.get("new_mode"))
                        or ActiveControlMode.SCRIPTED_BOT
                    )
                    if cur.lease_token == rel_tok:
                        self.leases[key] = SlotLeaseStatus(
                            is_active=False,
                            lease_token=rel_tok,
                            active_or_fallback_mode=new_mode,
                            revoke_reason=None,
                        )
                    else:
                        self.leases[key] = SlotLeaseStatus(
                            is_active=True,
                            lease_token=cur.lease_token,
                            active_or_fallback_mode=new_mode,
                        )
            elif variant_name == "EntityDespawned":
                self.own_units.pop(int(body["entity_id"]), None)
            elif variant_name == "TrackDropped":
                self.track_contacts.pop(int(body["track_id"]), None)

            rec = FactEventRecord(
                tick=int(raw.tick),
                seq_in_tick=int(raw.seq_in_tick),
                min_tier=int(raw.min_tier),
                source_kind=str(raw.source_kind),
                event_type=str(raw.event_type),
                payload=body,
            )
            if variant_name == "MissingDemTile":
                tile_key = body.get("tile")
                replaced = False
                for idx, prev in enumerate(self.recent_events):
                    if prev.event_type == "missing_dem_tile" and prev.payload.get("tile") == tile_key:
                        self.recent_events[idx] = rec
                        replaced = True
                        break
                if replaced:
                    continue
            self.recent_events.append(rec)


def _normalize_quat(
    x: float, y: float, z: float, w: float
) -> tuple[float, float, float, float] | None:
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z) and math.isfinite(w)):
        return None
    norm_sq = x * x + y * y + z * z + w * w
    if norm_sq < 1e-12:
        return None
    inv = 1.0 / math.sqrt(norm_sq)
    return (x * inv, y * inv, z * inv, w * inv)


def ellipsoid_normal_ecef(pos: EcefPos) -> tuple[float, float, float]:
    """Compute exact outward WGS84 ellipsoid unit normal `up_ecef` (`our_spatial::ellipsoid_normal_ecef`)."""
    p = math.hypot(pos.x, pos.y)
    z = pos.z
    if p == 0.0:
        alt_m = abs(z) - WGS84_SEMI_MINOR_M
        if alt_m < MIN_VALID_ALT_M:
            raise InvalidConfigError(f"altitude {alt_m:.1f} m below minimum valid bound")
        return (0.0, 0.0, math.copysign(1.0, z))

    r = math.hypot(p, z)
    if r < WGS84_SEMI_MINOR_M + MIN_VALID_ALT_M - 50_000.0:
        raise InvalidConfigError("position deep inside WGS84 core/evolute")

    t_sin = WGS84_SEMI_MINOR_M * z * (1.0 + WGS84_SECOND_ECC_SQ * WGS84_SEMI_MINOR_M / r)
    t_cos = WGS84_SEMI_MAJOR_M * p
    sin_lat = 0.0
    cos_lat = 1.0
    for _ in range(2):
        hyp_b = math.hypot(t_sin, t_cos)
        sb = t_sin / hyp_b
        cb = t_cos / hyp_b
        num = z + WGS84_SECOND_ECC_SQ * WGS84_SEMI_MINOR_M * (sb * sb * sb)
        den = p - WGS84_ECC_SQ * WGS84_SEMI_MAJOR_M * (cb * cb * cb)
        hyp_phi = math.hypot(num, den)
        sin_lat = num / hyp_phi
        cos_lat = den / hyp_phi
        t_sin = (1.0 - WGS84_FLATTENING) * num
        t_cos = den

    alt_m = (
        p * cos_lat
        + z * sin_lat
        - WGS84_SEMI_MAJOR_M * math.sqrt(1.0 - WGS84_ECC_SQ * sin_lat * sin_lat)
    )
    if alt_m < MIN_VALID_ALT_M:
        raise InvalidConfigError(f"altitude {alt_m:.1f} m below minimum valid bound")

    if pos.y == 0.0 and pos.x < 0.0:
        sin_lon, cos_lon = 0.0, -1.0
    else:
        sin_lon, cos_lon = pos.y / p, pos.x / p
    return (cos_lat * cos_lon, cos_lat * sin_lon, sin_lat)


def compute_intercept_stick(
    current_tf: TransformEcef,
    goal_ecef: EcefPos,
    desired_throttle: float,
    max_yaw_rate_rps: float,
) -> SlotControlAction:
    """Compute proportional 3D WGS84 ellipsoid tangent-plane flight/helm stick inputs toward `goal_ecef`.

    Decomposes horizontal bearing and vertical climb along the true ellipsoid normal (`Lesson 17`),
    matching Rust `our_agent_sdk::compute_intercept_stick`.
    """
    pos = current_tf.pos_ecef
    dx = goal_ecef.x - pos.x
    dy = goal_ecef.y - pos.y
    dz = goal_ecef.z - pos.z
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    if dist <= 1.0:
        return SlotControlAction.flight(0.0, 0.0, 0.0)

    ux, uy, uz = ellipsoid_normal_ecef(pos)
    qx, qy, qz, qw = current_tf.ori_quat
    # Rotate FLU body `+X` `(1, 0, 0)` by unit quaternion `(qx, qy, qz, qw)`:
    fx = 1.0 - 2.0 * (qy * qy + qz * qz)
    fy = 2.0 * (qx * qy + qw * qz)
    fz = 2.0 * (qx * qz - qw * qy)

    f_dot_u = fx * ux + fy * uy + fz * uz
    fpx = fx - ux * f_dot_u
    fpy = fy - uy * f_dot_u
    fpz = fz - uz * f_dot_u
    fp_len = math.sqrt(fpx * fpx + fpy * fpy + fpz * fpz)
    if fp_len > 1e-9:
        fhx, fhy, fhz = fpx / fp_len, fpy / fp_len, fpz / fp_len
    else:
        rx, ry, rz = (0.0, 1.0, 0.0) if abs(uy) < 0.9 else (1.0, 0.0, 0.0)
        cx, cy, cz = _cross3(rx, ry, rz, ux, uy, uz)
        cl = math.sqrt(cx * cx + cy * cy + cz * cz)
        fhx, fhy, fhz = cx / cl, cy / cl, cz / cl

    lhx, lhy, lhz = _cross3(ux, uy, uz, fhx, fhy, fhz)

    d_dot_u = dx * ux + dy * uy + dz * uz
    hdx = dx - ux * d_dot_u
    hdy = dy - uy * d_dot_u
    hdz = dz - uz * d_dot_u
    hlen = math.sqrt(hdx * hdx + hdy * hdy + hdz * hdz)
    max_yaw = max(0.05, abs(float(max_yaw_rate_rps)))
    if hlen > 1e-3:
        dirx, diry, dirz = hdx / hlen, hdy / hlen, hdz / hlen
        left_err = lhx * dirx + lhy * diry + lhz * dirz
        fwd_cos = fhx * dirx + fhy * diry + fhz * dirz
        if fwd_cos < 0.0:
            yaw_cmd = max_yaw if left_err >= 0.0 else -max_yaw
        else:
            yaw_cmd = max(-max_yaw, min(max_yaw, 2.0 * left_err * max_yaw))
    else:
        yaw_cmd = 0.0

    desired_pitch_sin = max(-0.35, min(0.35, d_dot_u / dist))
    pitch_cmd = max(-1.0, min(1.0, (desired_pitch_sin - f_dot_u) * 2.5))
    throttle_cmd = max(-1.0, min(1.0, float(desired_throttle)))
    return SlotControlAction.flight(throttle_cmd, yaw_cmd, pitch_cmd)


def _cross3(
    ax: float, ay: float, az: float, bx: float, by: float, bz: float
) -> tuple[float, float, float]:
    return (
        ay * bz - az * by,
        az * bx - ax * bz,
        ax * by - ay * bx,
    )
