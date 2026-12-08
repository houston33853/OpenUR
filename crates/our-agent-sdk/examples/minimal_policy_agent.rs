//! Minimal (<50 lines) isomorphic external policy agent (`OnboardAi` or `SimulatedOperatorAi`).
//! Usage: `cargo run -p our-agent-sdk --example minimal_policy_agent -- <addr> <sha256> <entity_id> [onboard|operator] [token]`

use our_agent_sdk::{
    compute_intercept_stick, AgentConnectConfig, AgentRole, AgentSession, PolicyDecision,
    SlotControlAction,
};

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!("usage: {} <quic_addr> <cert_sha256> <entity_id> [onboard|operator] [token]", args[0]);
        std::process::exit(2);
    }
    let addr = args[1].parse()?;
    let cert_sha256 = &args[2];
    let entity_id: u64 = args[3].parse()?;
    let role = match args.get(4).map(String::as_str) {
        Some("operator") => AgentRole::SimulatedOperatorAi,
        _ => AgentRole::OnboardAi,
    };
    let token = args.get(5).cloned().unwrap_or_default();

    let cfg = AgentConnectConfig::pinned(addr, cert_sha256, "rust-minimal-agent", token, role);
    let session = AgentSession::connect(cfg).await?;

    session
        .run_slot_policy(entity_id, "flight_primary", |obs, binding| async move {
            let Some(me) = obs.own_unit(binding.entity_id) else {
                return PolicyDecision::HoldStandby;
            };
            if let Some(contact) =
                obs.nearest_track_to(me.transform.space_zone(), me.transform.pos_ecef())
            {
                if let Ok(stick) =
                    compute_intercept_stick(me.transform, contact.transform.pos_ecef(), 0.90, 0.55)
                {
                    return PolicyDecision::Actuate(stick);
                }
            }
            PolicyDecision::Actuate(SlotControlAction::flight(0.65, 0.20, 0.0))
        })
        .await?;
    Ok(())
}
