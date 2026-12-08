"""Fault-injection driver for `python_sdk_e2e_1_4b2.rs` (test fixture, not product code).

Usage: fault_policy_agent.py <host:port> <cert_sha256> <entity_id> <onboard|operator> <token> <stall|crash>
- `stall`: on policy step 2, `time.sleep(2.3)` freezes the WHOLE Python process/event loop (no QUIC I/O,
  no heartbeats), then prints the resulting `LeaseRevokedError` as one JSON line.
- `crash`: actuates forever after printing `{"event": "acquired"}`; the Rust test SIGKILLs this process.
"""

import asyncio
import json
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[4] / "sdk" / "python"))
from our_agent_sdk import (  # noqa: E402
    AgentConnectConfig,
    AgentRole,
    AgentSession,
    LeaseRevokedError,
    PolicyDecision,
    SlotControlAction,
)


def emit(**fields: object) -> None:
    print(json.dumps(fields), flush=True)


async def main() -> None:
    addr, cert, entity_s, role_s, token, mode = sys.argv[1:7]
    role = AgentRole.SIMULATED_OPERATOR_AI if role_s == "operator" else AgentRole.ONBOARD_AI
    cfg = AgentConnectConfig.pinned(addr, cert, f"py-fault-{mode}-{role_s}", token, role)
    session = await AgentSession.connect(cfg)
    step = 0

    def policy(obs, binding):
        nonlocal step
        step += 1
        if step == 1:
            emit(event="acquired", tick=obs.server_tick)
        if mode == "stall" and step == 2:
            emit(event="stall_begin", tick=obs.server_tick)
            time.sleep(2.3)  # Deliberately blocks the entire asyncio event loop.
        return PolicyDecision.actuate(SlotControlAction.flight(0.8, 0.1, 0.0))

    try:
        await session.run_slot_policy(int(entity_s), "flight_primary", policy)
        emit(event="exit_ok")
    except LeaseRevokedError as err:
        emit(
            event="lease_revoked",
            entity_id=err.entity_id,
            reason=err.reason.value if err.reason else None,
            fallback_mode=err.fallback_mode.name,
        )
    finally:
        t0 = time.monotonic()
        await session.close()
        emit(event="closed", close_ms=round((time.monotonic() - t0) * 1000))


if __name__ == "__main__":
    asyncio.run(main())
