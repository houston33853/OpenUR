"""Pure-async dual-channel QUIC `AgentSession` and policy-coupled liveness loop
(`REQUIREMENTS.md §5.1–§5.2`, `ROADMAP.md §1.4b.2`).

Isomorphic Python counterpart to `crates/our-agent-sdk/src/session.rs`:
- Reliable ordered Protobuf envelopes over one QUIC bidirectional stream (`u32 LE` length prefix,
  `crates/our-session-net/src/transport.rs`);
- High-frequency compact `StateFrame` over QUIC unreliable `Datagram`;
- TLS: ALPN `our-v1`; server identity verified by SHA-256 pin over the leaf certificate DER
  (same digest as `PinnedSha256Verifier` in `tls.rs`) or by a PEM CA file.

Liveness design (`Lesson 24`): there is NO detached heartbeat task. `LeaseHeartbeat` / `ControlInput`
are only emitted by `run_slot_policy` after the user's policy returns, so a hung or blocked policy
(including `time.sleep()` freezing the whole event loop) lets `our-server` `Stage 3` revoke the lease.
"""

from __future__ import annotations

import asyncio
import contextlib
import hashlib
import hmac
import inspect
import ssl
import struct
import time
from collections.abc import Awaitable, Callable
from typing import Any

from aioquic.asyncio import connect as quic_connect
from aioquic.asyncio.protocol import QuicConnectionProtocol
from aioquic.quic.configuration import QuicConfiguration
from aioquic.quic.events import (
    ConnectionTerminated,
    DatagramFrameReceived,
    QuicEvent,
    StreamDataReceived,
    StreamReset,
)
from cryptography.hazmat.primitives.serialization import Encoding
from google.protobuf.message import DecodeError as ProtoDecodeError

from ._proto import load_pb2
from .state_frame import StateFrameDecodeError, decode_state_frame
from .types import (
    ActiveControlMode,
    AgentConnectConfig,
    AgentRole,
    ConnectionClosedError,
    EffectAimTarget,
    EmconLevel,
    InvalidConfigError,
    LeaseRejectedError,
    LeaseRevokedError,
    ObservationSnapshot,
    PolicyDecision,
    PostureState,
    SlotBinding,
    SlotControlAction,
    SlotLeaseStatus,
    TlsVerificationError,
    _DecisionKind,
    validate_identifier,
)

QUIC_ALPN_OUR_V1 = "our-v1"
PROTOCOL_VERSION = 1
MAX_CONTROL_FRAME_BYTES = 16 * 1024 * 1024
LEASE_ACK_TIMEOUT_SEC = 5.0
HANDSHAKE_TIMEOUT_SEC = 10.0
CLOSE_TIMEOUT_SEC = 0.5
_LEN_PREFIX = struct.Struct("<I")

PolicyFn = Callable[[ObservationSnapshot, SlotBinding], "PolicyDecision | Awaitable[PolicyDecision]"]


class _OurQuicProtocol(QuicConnectionProtocol):
    """Routes raw QUIC events of the single control stream and datagrams into `AgentSession`."""

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.on_stream_data: Callable[[int, bytes, bool], None] | None = None
        self.on_datagram: Callable[[bytes], None] | None = None
        self.on_terminated: Callable[[str], None] | None = None

    def quic_event_received(self, event: QuicEvent) -> None:
        if isinstance(event, StreamDataReceived) and self.on_stream_data is not None:
            self.on_stream_data(event.stream_id, event.data, event.end_stream)
        elif isinstance(event, DatagramFrameReceived) and self.on_datagram is not None:
            self.on_datagram(event.data)
        elif isinstance(event, StreamReset) and self.on_terminated is not None:
            self.on_terminated(f"control stream reset by server (code {event.error_code})")
        elif isinstance(event, ConnectionTerminated) and self.on_terminated is not None:
            self.on_terminated(
                f"QUIC connection terminated (code {event.error_code}): {event.reason_phrase}"
            )
        super().quic_event_received(event)


class AgentSession:
    """Async external policy agent session connected to an authoritative `our-server` room.

    Construct only through `await AgentSession.connect(config)` (Single Canonical Entry).
    """

    def __init__(self, *, _token: object) -> None:
        if _token is not _CONNECT_TOKEN:
            raise TypeError("use `await AgentSession.connect(config)`")
        self._pb = load_pb2()
        self._role: AgentRole = AgentRole.ONBOARD_AI
        self._heartbeat_interval_sec = 0.4
        self._exit_stack = contextlib.AsyncExitStack()
        self._protocol: _OurQuicProtocol | None = None
        self._stream_id = -1
        self._rx_buf = bytearray()
        self._welcome_fut: asyncio.Future[Any] | None = None
        self._obs: ObservationSnapshot | None = None
        # Generation event: set + replaced on every observation update (sync, no per-datagram tasks).
        self._tick_event = asyncio.Event()
        self._pending_leases: dict[tuple[int, str], asyncio.Future[Any]] = {}
        self._next_seq = 1
        self._closed_reason: str | None = None

    # ------------------------------------------------------------------ connect / close

    @classmethod
    async def connect(cls, config: AgentConnectConfig) -> AgentSession:
        """Connect, verify server TLS identity, authenticate, and subscribe (Fail-Fast)."""
        config.validate()
        self = cls(_token=_CONNECT_TOKEN)
        self._role = config.role
        self._heartbeat_interval_sec = config.heartbeat_interval_sec

        qcfg = QuicConfiguration(
            is_client=True,
            alpn_protocols=[QUIC_ALPN_OUR_V1],
            server_name=config.server_name,
            # Advertise datagram support so the server may push `StateFrame` datagrams (`<= 1,200 B`).
            max_datagram_frame_size=65536,
        )
        if config.pinned_cert_sha256 is not None:
            # CA chain validation is replaced by an exact SHA-256 leaf pin checked below, BEFORE any
            # application byte is sent. aioquic still verifies the TLS 1.3 CertificateVerify signature,
            # proving the peer holds the private key of the pinned certificate.
            qcfg.verify_mode = ssl.CERT_NONE
        else:
            qcfg.verify_mode = ssl.CERT_REQUIRED
            qcfg.load_verify_locations(cafile=str(config.ca_pem_path))

        try:
            protocol = await asyncio.wait_for(
                self._exit_stack.enter_async_context(
                    quic_connect(
                        config.host,
                        config.port,
                        configuration=qcfg,
                        create_protocol=_OurQuicProtocol,
                    )
                ),
                timeout=HANDSHAKE_TIMEOUT_SEC,
            )
        except Exception as exc:
            await self._exit_stack.aclose()
            raise ConnectionClosedError(f"QUIC handshake failed: {exc!r}") from exc
        if not isinstance(protocol, _OurQuicProtocol):
            await self._teardown("unexpected QUIC protocol instance")
            raise ConnectionClosedError("unexpected QUIC protocol instance")
        self._protocol = protocol

        if config.pinned_cert_sha256 is not None:
            peer_certs = protocol.quic_connection.tls.peer_certificates
            if not peer_certs:
                await self._teardown("server presented no certificate")
                raise TlsVerificationError("server presented no certificate")
            actual = hashlib.sha256(peer_certs[0].public_bytes(Encoding.DER)).hexdigest()
            if not hmac.compare_digest(actual, config.pinned_cert_sha256.lower()):
                await self._teardown("certificate pin mismatch")
                raise TlsVerificationError("server certificate SHA-256 fingerprint mismatch")

        loop = asyncio.get_running_loop()
        self._welcome_fut = loop.create_future()
        protocol.on_stream_data = self._on_stream_data
        protocol.on_datagram = self._on_datagram
        protocol.on_terminated = self._on_terminated
        self._stream_id = protocol.quic_connection.get_next_available_stream_id()

        pb = self._pb
        hello = pb.ClientEnvelope(
            hello=pb.ClientHello(
                protocol_version=PROTOCOL_VERSION,
                client_id=config.client_id,
                auth_token=config.auth_token,
                is_agent_client=True,
                agent_role=config.role.to_wire_pb(),
            )
        )
        self._write_envelope(hello)

        try:
            welcome = await asyncio.wait_for(self._welcome_fut, timeout=HANDSHAKE_TIMEOUT_SEC)
        except (asyncio.TimeoutError, ConnectionClosedError) as exc:
            await self._teardown("no ServerWelcome")
            raise ConnectionClosedError(f"handshake did not complete: {exc!r}") from exc
        if not welcome.accepted:
            await self._teardown("rejected")
            raise ConnectionClosedError(f"server rejected handshake: {welcome.reject_reason}")

        self._obs = ObservationSnapshot.from_welcome(welcome)
        self.update_subscription(config.sync_tier, config.focus_region)
        return self

    async def close(self) -> None:
        """Close the QUIC connection (idempotent, bounded by `CLOSE_TIMEOUT_SEC`)."""
        await self._teardown("agent shutdown")

    async def __aenter__(self) -> AgentSession:
        return self

    async def __aexit__(self, *exc: object) -> None:
        await self.close()

    async def _teardown(self, reason: str) -> None:
        """Single canonical teardown path (`CONNECTION_CLOSE` + bounded `CLOSE_TIMEOUT_SEC` drain)."""
        if self._closed_reason is None:
            self._closed_reason = reason
        if self._protocol is not None:
            self._protocol.close(error_code=0, reason_phrase=reason)
        with contextlib.suppress(asyncio.TimeoutError):
            await asyncio.wait_for(self._exit_stack.aclose(), timeout=CLOSE_TIMEOUT_SEC)
        self._notify_tick()

    # ------------------------------------------------------------------ properties

    @property
    def role(self) -> AgentRole:
        return self._role

    @property
    def is_closed(self) -> bool:
        return self._closed_reason is not None

    def latest_observation(self) -> ObservationSnapshot:
        """Snapshot the latest merged world observation (deep copy, never mutated by later I/O)."""
        if self._obs is None:
            raise ConnectionClosedError("AgentSession observation not initialized")
        return self._obs.copy_snapshot()

    async def wait_next_tick(self, last_seen_tick: int, max_wait_sec: float) -> ObservationSnapshot:
        """Wait until `server_tick > last_seen_tick` (or `max_wait_sec` elapses); return latest snapshot."""
        self._raise_if_closed()
        if self._obs is None:
            raise ConnectionClosedError("AgentSession observation not initialized")
        deadline = time.monotonic() + max_wait_sec
        while self._obs.server_tick <= last_seen_tick and not self.is_closed:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            with contextlib.suppress(asyncio.TimeoutError):
                await asyncio.wait_for(self._tick_event.wait(), timeout=remaining)
        self._raise_if_closed()
        return self.latest_observation()

    # ------------------------------------------------------------------ commands

    def update_subscription(self, sync_tier: Any, focus_region: Any) -> None:
        pb = self._pb
        sub = pb.SubscriptionUpdate(sync_tier=int(sync_tier))
        if focus_region is not None:
            sub.focus_region.center.x = focus_region.center.x
            sub.focus_region.center.y = focus_region.center.y
            sub.focus_region.center.z = focus_region.center.z
            sub.focus_region.radius_m = focus_region.radius_m
            sub.focus_region.space_zone_id = focus_region.space_zone_id
        self._write_envelope(pb.ClientEnvelope(subscription=sub))

    async def acquire_slot(self, entity_id: int, slot_id: str) -> SlotBinding:
        """Acquire possession / onboard binding on `(entity_id, slot_id)` and await `ControlLeaseAck`."""
        validate_identifier(slot_id, "slot_id")
        key = (int(entity_id), slot_id)
        if key in self._pending_leases:
            raise InvalidConfigError(f"lease request already pending for {key}")
        fut: asyncio.Future[Any] = asyncio.get_running_loop().create_future()
        self._pending_leases[key] = fut
        try:
            self._send_command(acquire_lease=self._pb.AcquireLeaseReq(entity_id=key[0], slot_id=slot_id))
            ack = await asyncio.wait_for(fut, timeout=LEASE_ACK_TIMEOUT_SEC)
        except asyncio.TimeoutError as exc:
            raise LeaseRejectedError(key[0], slot_id, "timed out waiting for server ControlLeaseAck") from exc
        finally:
            self._pending_leases.pop(key, None)

        if not ack.granted:
            raise LeaseRejectedError(key[0], slot_id, ack.reject_reason)
        mode = ActiveControlMode.from_wire_or_name(int(ack.active_mode)) or ActiveControlMode.ONBOARD_AI
        if self._obs is None:
            raise ConnectionClosedError("AgentSession observation not initialized")
        self._obs.leases[key] = SlotLeaseStatus(
            is_active=True, lease_token=int(ack.lease_token), active_or_fallback_mode=mode
        )
        return SlotBinding(key[0], slot_id, int(ack.lease_token), self._role)

    def release_slot(self, binding: SlotBinding) -> None:
        self._send_command(
            release_lease=self._pb.ReleaseLeaseReq(
                entity_id=binding.entity_id, slot_id=binding.slot_id, lease_token=binding.lease_token
            )
        )

    def send_heartbeat(self, binding: SlotBinding) -> None:
        self._send_command(
            lease_heartbeat=self._pb.LeaseHeartbeatReq(
                entity_id=binding.entity_id, slot_id=binding.slot_id, lease_token=binding.lease_token
            )
        )

    def send_control_input(self, binding: SlotBinding, action: SlotControlAction) -> None:
        self._send_command(
            control_input=self._pb.ControlInput(
                entity_id=binding.entity_id,
                slot_id=binding.slot_id,
                lease_token=binding.lease_token,
                desired_throttle=action.desired_throttle,
                desired_yaw_rate=action.desired_yaw_rate,
                desired_pitch_or_climb=action.desired_pitch_or_climb,
                gimbal_yaw=action.gimbal_yaw,
                gimbal_pitch=action.gimbal_pitch,
                trigger_effector_mask=0,
                requested_posture=int(action.requested_posture) if action.requested_posture else 0,
            )
        )

    def send_posture(self, entity_id: int, posture: PostureState) -> None:
        self._send_command(set_posture=self._pb.SetPostureCmd(entity_id=entity_id, posture=int(posture)))

    def send_emcon(self, entity_id: int, emcon: EmconLevel) -> None:
        self._send_command(set_emcon=self._pb.SetEmconLevelCmd(entity_id=entity_id, emcon_level=int(emcon)))

    def trigger_effector(self, entity_id: int, effector_slot_id: str, aim: EffectAimTarget) -> None:
        validate_identifier(effector_slot_id, "effector_slot_id")
        cmd = self._pb.TriggerEffectorCmd(entity_id=entity_id, slot_id=effector_slot_id)
        if aim.point_ecef is not None:
            cmd.point_ecef.x, cmd.point_ecef.y, cmd.point_ecef.z = (
                aim.point_ecef.x,
                aim.point_ecef.y,
                aim.point_ecef.z,
            )
        elif aim.track_id is not None:
            cmd.track_id = aim.track_id
        elif aim.target_entity_id is not None:
            cmd.target_entity_id = aim.target_entity_id
        else:
            raise InvalidConfigError("EffectAimTarget must specify exactly one aim")
        self._send_command(trigger_effector=cmd)

    # ------------------------------------------------------------------ policy loop

    async def run_slot_policy(self, entity_id: int, slot_id: str, policy: PolicyFn) -> None:
        """Run a closed-loop policy on `(entity_id, slot_id)` (`ROADMAP.md §1.4b.2`).

        - Acquires the slot; `policy(obs, binding)` may be sync or `async`;
        - Liveness is coupled strictly to policy progress (no background keep-alive);
        - `OnboardAI` stays in passive hot-standby while a remote operator holds `active_lease`;
        - Raises `LeaseRevokedError` on `CommsLost`, `LeaseTimeout`, preemption, or embarkation.
        """
        binding = await self.acquire_slot(entity_id, slot_id)
        key = (binding.entity_id, binding.slot_id)
        last_tick = 0
        last_liveness = time.monotonic()
        wait_quantum = max(0.025, self._heartbeat_interval_sec / 2.0)

        def heartbeat_if_due() -> None:
            nonlocal last_liveness
            if time.monotonic() - last_liveness >= self._heartbeat_interval_sec:
                self.send_heartbeat(binding)
                last_liveness = time.monotonic()

        while True:
            obs = await self.wait_next_tick(last_tick, wait_quantum)
            last_tick = obs.server_tick
            _check_lease_not_revoked(obs, key)

            result = policy(obs, binding)
            decision = await result if inspect.isawaitable(result) else result
            if not isinstance(decision, PolicyDecision):
                raise InvalidConfigError(f"policy must return PolicyDecision, got {type(decision)!r}")

            post_obs = self.latest_observation()
            _check_lease_not_revoked(post_obs, key)
            standby = self._role is AgentRole.ONBOARD_AI and _onboard_preempted(post_obs, key)

            kind = decision._kind
            if kind is _DecisionKind.ACTUATE:
                if decision.action is None:
                    raise InvalidConfigError("ACTUATE decision missing SlotControlAction")
                if standby:
                    heartbeat_if_due()
                else:
                    self.send_control_input(binding, decision.action)
                    last_liveness = time.monotonic()
            elif kind is _DecisionKind.HOLD_STANDBY:
                heartbeat_if_due()
            elif kind is _DecisionKind.TRIGGER_EFFECTOR:
                if decision.effector_slot_id is None or decision.aim is None:
                    raise InvalidConfigError("TRIGGER_EFFECTOR decision missing slot or aim")
                if not standby:
                    self.trigger_effector(binding.entity_id, decision.effector_slot_id, decision.aim)
                heartbeat_if_due()
            elif kind is _DecisionKind.SET_EMCON:
                if decision.emcon is None:
                    raise InvalidConfigError("SET_EMCON decision missing EmconLevel")
                if not standby:
                    self.send_emcon(binding.entity_id, decision.emcon)
                heartbeat_if_due()
            elif kind is _DecisionKind.RELEASE_AND_EXIT:
                self.release_slot(binding)
                return

    # ------------------------------------------------------------------ wire I/O

    def _raise_if_closed(self) -> None:
        if self._closed_reason is not None:
            raise ConnectionClosedError(self._closed_reason)

    def _send_command(self, **payload: Any) -> None:
        seq = self._next_seq
        self._next_seq += 1
        pb = self._pb
        self._write_envelope(
            pb.ClientEnvelope(command=pb.CommandEnvelope(client_seq=seq, target_tick=0, **payload))
        )

    def _write_envelope(self, env: Any) -> None:
        self._raise_if_closed()
        if self._protocol is None:
            raise ConnectionClosedError("QUIC protocol not connected")
        body = env.SerializeToString()
        if len(body) > MAX_CONTROL_FRAME_BYTES:
            raise InvalidConfigError(f"control frame {len(body)} B exceeds {MAX_CONTROL_FRAME_BYTES} B")
        self._protocol.quic_connection.send_stream_data(
            self._stream_id, _LEN_PREFIX.pack(len(body)) + body, end_stream=False
        )
        self._protocol.transmit()

    def _on_stream_data(self, stream_id: int, data: bytes, end_stream: bool) -> None:
        if stream_id != self._stream_id:
            return
        self._rx_buf.extend(data)
        pb = self._pb
        while len(self._rx_buf) >= 4:
            (length,) = _LEN_PREFIX.unpack_from(self._rx_buf, 0)
            if length > MAX_CONTROL_FRAME_BYTES:
                self._fail_protocol(f"server frame {length} B exceeds {MAX_CONTROL_FRAME_BYTES} B")
                return
            if len(self._rx_buf) < 4 + length:
                break
            env = pb.ServerEnvelope()
            try:
                env.ParseFromString(bytes(self._rx_buf[4 : 4 + length]))
            except ProtoDecodeError as exc:
                self._fail_protocol(f"malformed ServerEnvelope protobuf: {exc}")
                return
            del self._rx_buf[: 4 + length]
            self._handle_server_envelope(env)
        if end_stream:
            self._on_terminated("server closed control stream")

    def _fail_protocol(self, reason: str) -> None:
        if self._protocol is not None:
            self._protocol.close(error_code=1, reason_phrase=reason)
            self._protocol.transmit()
        self._on_terminated(reason)

    def _handle_server_envelope(self, env: Any) -> None:
        which = env.WhichOneof("payload")
        if which == "welcome":
            if self._welcome_fut is not None and not self._welcome_fut.done():
                self._welcome_fut.set_result(env.welcome)
            return
        if self._obs is None:
            return
        if which == "lease_ack":
            ack = env.lease_ack
            fut = self._pending_leases.get((int(ack.entity_id), str(ack.slot_id)))
            if fut is not None and not fut.done():
                fut.set_result(ack)
            return
        if which == "snapshot_batch":
            self._obs.apply_snapshot_batch(env.snapshot_batch)
        elif which == "fact_events":
            self._obs.apply_fact_events(env.fact_events)
        elif which == "time_scale_sync":
            sync = env.time_scale_sync
            self._obs.server_tick = max(self._obs.server_tick, int(sync.server_tick))
            self._obs.actual_speed = float(sync.actual_speed)
            self._obs.is_paused = bool(sync.is_paused)
        else:
            return
        self._notify_tick()

    def _on_datagram(self, data: bytes) -> None:
        if self._obs is None:
            return
        try:
            frame = decode_state_frame(data)
        except StateFrameDecodeError:
            # Unreliable channel: a malformed datagram is dropped (the reliable stream stays authoritative).
            return
        self._obs.apply_state_frame(frame)
        self._notify_tick()

    def _on_terminated(self, reason: str) -> None:
        if self._closed_reason is None:
            self._closed_reason = reason
        if self._welcome_fut is not None and not self._welcome_fut.done():
            self._welcome_fut.set_exception(ConnectionClosedError(reason))
        for fut in self._pending_leases.values():
            if not fut.done():
                fut.set_exception(ConnectionClosedError(reason))
        self._notify_tick()

    def _notify_tick(self) -> None:
        # Wake every current `wait_next_tick` waiter, then arm a fresh event for the next update.
        self._tick_event.set()
        self._tick_event = asyncio.Event()


_CONNECT_TOKEN = object()


def _check_lease_not_revoked(obs: ObservationSnapshot, key: tuple[int, str]) -> None:
    st = obs.leases.get(key)
    if st is not None and not st.is_active:
        raise LeaseRevokedError(key[0], key[1], st.revoke_reason, st.active_or_fallback_mode)


def _onboard_preempted(obs: ObservationSnapshot, key: tuple[int, str]) -> bool:
    unit = obs.own_unit(key[0])
    if unit is not None and unit.control_mode is not None:
        return unit.control_mode is not ActiveControlMode.ONBOARD_AI
    st = obs.leases.get(key)
    return st is not None and st.is_active and st.active_or_fallback_mode is not ActiveControlMode.ONBOARD_AI
