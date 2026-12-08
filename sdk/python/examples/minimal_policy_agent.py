"""Minimal (<50 lines) isomorphic external policy agent (`ONBOARD_AI` or `SIMULATED_OPERATOR_AI`).

Usage: python minimal_policy_agent.py <host:port> <cert_sha256> <entity_id> [onboard|operator] [token]
"""

import asyncio
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from our_agent_sdk import (  # noqa: E402
    AgentConnectConfig, AgentRole, AgentSession, PolicyDecision, SlotControlAction,
    compute_intercept_stick,
)


def policy(obs, binding):
    me = obs.own_unit(binding.entity_id)
    if me is None:
        return PolicyDecision.hold_standby()
    contact = obs.nearest_track_to(me.transform.space_zone_id, me.transform.pos_ecef)
    if contact is not None:
        return PolicyDecision.actuate(
            compute_intercept_stick(me.transform, contact.transform.pos_ecef, 0.90, 0.55)
        )
    return PolicyDecision.actuate(SlotControlAction.flight(0.65, 0.20, 0.0))


async def main() -> None:
    if len(sys.argv) < 4:
        sys.exit(f"usage: {sys.argv[0]} <host:port> <cert_sha256> <entity_id> [onboard|operator] [token]")
    role = AgentRole.SIMULATED_OPERATOR_AI if sys.argv[4:5] == ["operator"] else AgentRole.ONBOARD_AI
    token = sys.argv[5] if len(sys.argv) > 5 else ""
    cfg = AgentConnectConfig.pinned(sys.argv[1], sys.argv[2], "py-minimal-agent", token, role)
    session = await AgentSession.connect(cfg)
    try:
        await session.run_slot_policy(int(sys.argv[3]), "flight_primary", policy)
    finally:
        await session.close()


if __name__ == "__main__":
    asyncio.run(main())
