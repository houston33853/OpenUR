//! Step `1.4b.1` automated verification for `crates/our-agent-sdk` (`M7b`, `ROADMAP.md §1.4b.1`,
//! `REQUIREMENTS.md §5.1–§5.2, §8.2`, `AC-020`, `AC-026`, `AC-027`):
//! 1. **Isomorphic Dual-Role Policy Loop**:
//!    - Exact same async policy closure runs on `AgentRole::SimulatedOperatorAi` (rear C2 radar track
//!      intercept) and `AgentRole::OnboardAi` (hot-standby during remote lease -> instant zero-delay
//!      takeover when `EM_JAMMING` cuts C2 link -> local EO sensor intercept under `LinkState::Lost`).
//! 2. **2-Second Policy Stall & Crash Fault Isolation**:
//!    - Intentionally blocking `SimulatedOperatorAi` policy for `2.30 s` causes `0` server clock stall,
//!      revokes remote lease (`LeaseTimeout -> OnboardAI`), and returns `AgentSdkError::LeaseRevoked`;
//!    - Intentionally blocking `OnboardAi` policy for `2.30 s` causes `0` server clock stall, revokes
//!      onboard lease (`LeaseTimeout -> ScriptedBot`), and returns `AgentSdkError::LeaseRevoked`;
//!    - Abruptly dropping an active `OnboardAi` `AgentSession` immediately degrades slot to `ScriptedBot`.
//! 3. **Compliance & `< 50`-Line Example Gate**:
//!    - Verifies `examples/minimal_policy_agent.rs` is strictly `< 50` lines;
//!    - Statically audits `crates/our-agent-sdk` (`Cargo.toml`, `src/`, `examples/`) for zero MAVLink,
//!      PX4, or ArduPilot hardware protocol dependencies or identifiers (`REQUIREMENTS.md §8.2`).

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::Duration;

use tokio::time::timeout;

use our_agent_sdk::{
    compute_intercept_stick, AgentConnectConfig, AgentRole, AgentSdkError, AgentSession,
    ObservationSnapshot, PolicyDecision, SlotBinding, SlotControlAction,
};
use our_schema::{CatalogManifest, CatalogRegistry, FactionId};
use our_session_net::state_frame::{StateFrame, WireControlMode};
use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{OurClient, OurServer, RoomAuthConfig, ServerConfig, TokenGrant};
use our_sim_kernel::{ActiveControlMode, ControlFallbackReason, FactPayload};
use our_spatial::{lla_to_ecef, EcefPos, LlaCoord};

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

fn load_starter_catalog() -> CatalogRegistry {
    let path = repo_root().join("crates/our-schema/examples/starter_catalog.toml");
    CatalogManifest::load_registry_from_toml_file(&path).unwrap()
}

fn build_server_config(fixed_dt_ms: u64, lease_timeout_ticks: u64) -> ServerConfig {
    let mut tokens = BTreeMap::new();
    tokens.insert(
        "director_tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::LOCAL_FULL,
        },
    );
    tokens.insert(
        "agent_tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::OPERATOR_DEFAULT,
        },
    );

    let mut cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    cfg.simulation.fixed_dt_ms = fixed_dt_ms;
    cfg.simulation.lease_timeout_ticks = lease_timeout_ticks;
    cfg.simulation.default_pause_on_start = true;
    cfg.auth = RoomAuthConfig {
        local_open_host: false,
        allow_anonymous_observer: false,
        tokens,
    };
    cfg
}

fn spawn_cmd(
    seq: u64,
    logical_id: &str,
    faction_id: u32,
    pos: EcefPos,
    is_c2_anchor: bool,
) -> pb::CommandEnvelope {
    let params = serde_json::to_vec(&serde_json::json!({
        "logical_id": logical_id,
        "version": 1,
        "faction_id": faction_id,
        "pos_ecef": [pos.x(), pos.y(), pos.z()],
        "is_c2_anchor": is_c2_anchor,
    }))
    .unwrap();
    pb::CommandEnvelope {
        client_seq: seq,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::DirectorCmd(
            pb::DirectorInterventionCmd {
                reason: format!("1.4b.1 spawn {logical_id}"),
                intervention_kind: "spawn_entity".to_owned(),
                params_json: params,
            },
        )),
    }
}

fn set_jamming_cmd(seq: u64, entity_id: u64, jamming_ratio: f32) -> pb::CommandEnvelope {
    let params = serde_json::to_vec(&serde_json::json!({
        "entity_id": entity_id,
        "jamming_ratio": jamming_ratio,
    }))
    .unwrap();
    pb::CommandEnvelope {
        client_seq: seq,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::DirectorCmd(
            pb::DirectorInterventionCmd {
                reason: "1.4b.1 ew jamming".to_owned(),
                intervention_kind: "set_entity_jamming".to_owned(),
                params_json: params,
            },
        )),
    }
}

async fn connect_director(server: &OurServer) -> OurClient {
    let ready = server.ready_info();
    OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: "director".to_owned(),
            auth_token: "director_tok".to_owned(),
            is_agent_client: false,
            agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
        },
    )
    .await
    .unwrap()
}

/// Shared isomorphic policy logic used unchanged by both `SimulatedOperatorAi` and `OnboardAi`!
fn shared_intercept_policy(
    obs: &ObservationSnapshot,
    binding: &SlotBinding,
    step_counter: &AtomicUsize,
    saw_contact: &AtomicBool,
) -> PolicyDecision {
    let Some(me) = obs.own_unit(binding.entity_id) else {
        return PolicyDecision::HoldStandby;
    };
    step_counter.fetch_add(1, Ordering::Relaxed);
    if let Some(contact) = obs.nearest_track_to(me.transform.space_zone(), me.transform.pos_ecef())
    {
        saw_contact.store(true, Ordering::Release);
        if let Ok(stick) =
            compute_intercept_stick(me.transform, contact.transform.pos_ecef(), 0.90, 0.55)
        {
            return PolicyDecision::Actuate(stick);
        }
    }
    PolicyDecision::Actuate(SlotControlAction::flight(0.70, 0.15, 0.0))
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn isomorphic_dual_mode_policy_standby_and_jamming_handoff() {
    let server = OurServer::start(build_server_config(25, 40), load_starter_catalog())
        .await
        .unwrap();
    let ready = server.ready_info().clone();
    let mut director = connect_director(&server).await;

    let pos_anchor = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.08, 1500.0).unwrap());
    let pos_radar = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.08, 120.0).unwrap());
    let pos_uav = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.00, 1500.0).unwrap());
    let pos_red_near = lla_to_ecef(LlaCoord::from_degrees(0.0, -89.94, 1500.0).unwrap());

    // Entity 1: Blue C2 Anchor; Entity 2: Blue EW Radar; Entity 3: Controlled Blue UAV; Entity 4: Red UAV ahead.
    director
        .send_command(spawn_cmd(1, "our:air/recon_uav", 1, pos_anchor, true))
        .await
        .unwrap();
    director
        .send_command(spawn_cmd(
            2,
            "our:ground/static_ew_radar",
            1,
            pos_radar,
            false,
        ))
        .await
        .unwrap();
    director
        .send_command(spawn_cmd(3, "our:air/recon_uav", 1, pos_uav, false))
        .await
        .unwrap();
    director
        .send_command(spawn_cmd(4, "our:air/recon_uav", 2, pos_red_near, true))
        .await
        .unwrap();

    // Unpause room at 1.0x.
    director
        .send_command(pb::CommandEnvelope {
            client_seq: 5,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::SetTimeScale(
                pb::SetTimeScaleCmd {
                    pause: false,
                    requested_speed: 1.0,
                },
            )),
        })
        .await
        .unwrap();

    let mut op_cfg = AgentConnectConfig::pinned(
        ready.quic_addr,
        &ready.cert_sha256,
        "sdk-sim-op",
        "agent_tok",
        AgentRole::SimulatedOperatorAi,
    );
    op_cfg.heartbeat_interval = Duration::from_millis(180);

    let mut ob_cfg = AgentConnectConfig::pinned(
        ready.quic_addr,
        &ready.cert_sha256,
        "sdk-onboard",
        "agent_tok",
        AgentRole::OnboardAi,
    );
    ob_cfg.heartbeat_interval = Duration::from_millis(180);

    let op_session = Arc::new(AgentSession::connect(op_cfg).await.unwrap());
    let ob_session = Arc::new(AgentSession::connect(ob_cfg).await.unwrap());

    let op_steps = Arc::new(AtomicUsize::new(0));
    let op_saw_contact = Arc::new(AtomicBool::new(false));
    let ob_steps = Arc::new(AtomicUsize::new(0));
    let ob_saw_contact = Arc::new(AtomicBool::new(false));
    let ob_exit = Arc::new(AtomicBool::new(false));

    // Launch `SimulatedOperatorAi` loop on UAV #3.
    let op_task = {
        let sess = Arc::clone(&op_session);
        let steps = Arc::clone(&op_steps);
        let saw = Arc::clone(&op_saw_contact);
        tokio::spawn(async move {
            sess.run_slot_policy(3, "flight_primary", move |obs, b| {
                let steps = Arc::clone(&steps);
                let saw = Arc::clone(&saw);
                async move { shared_intercept_policy(&obs, &b, &steps, &saw) }
            })
            .await
        })
    };

    // Launch `OnboardAi` loop on the SAME UAV #3 (stays in passive hot-standby while `SimulatedOperatorAi` flies!).
    let ob_task = {
        let sess = Arc::clone(&ob_session);
        let steps = Arc::clone(&ob_steps);
        let saw = Arc::clone(&ob_saw_contact);
        let exit = Arc::clone(&ob_exit);
        tokio::spawn(async move {
            sess.run_slot_policy(3, "flight_primary", move |obs, b| {
                let steps = Arc::clone(&steps);
                let saw = Arc::clone(&saw);
                let exit = Arc::clone(&exit);
                async move {
                    if exit.load(Ordering::Acquire) {
                        return PolicyDecision::ReleaseAndExit;
                    }
                    shared_intercept_policy(&obs, &b, &steps, &saw)
                }
            })
            .await
        })
    };

    // Wait until both agents have perceived the target and stepped >= 22 ticks (`>= 0.55 s` -> `> 11 m` flight).
    let settle_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < settle_deadline {
        if op_saw_contact.load(Ordering::Acquire)
            && ob_saw_contact.load(Ordering::Acquire)
            && op_steps.load(Ordering::Relaxed) >= 22
            && ob_steps.load(Ordering::Relaxed) >= 22
        {
            break;
        }
        tokio::time::sleep(Duration::from_millis(40)).await;
    }
    assert!(op_saw_contact.load(Ordering::Acquire));
    assert!(ob_saw_contact.load(Ordering::Acquire));

    let uav_pos_phase1 = ob_session
        .latest_observation()
        .own_unit(3)
        .unwrap()
        .transform
        .pos_ecef();
    assert!(uav_pos_phase1.distance_m(pos_uav) > 8.0);

    // Inject 100% EM jamming on UAV #3:
    // - `SimulatedOperatorAi` must fail fast with `AgentSdkError::LeaseRevoked { reason: Some(CommsLost), fallback_mode: OnboardAI }`;
    // - `OnboardAi` must seamlessly transition out of hot-standby and keep flying UAV #3 toward the local EO contact!
    director
        .send_command(set_jamming_cmd(6, 3, 1.0))
        .await
        .unwrap();

    let op_res = timeout(Duration::from_secs(3), op_task)
        .await
        .unwrap()
        .unwrap();
    match op_res {
        Err(AgentSdkError::LeaseRevoked {
            entity_id: 3,
            reason: Some(ControlFallbackReason::CommsLost),
            fallback_mode: ActiveControlMode::OnboardAI,
            ..
        }) => {}
        other => panic!("expected CommsLost LeaseRevoked on SimulatedOperatorAi, got {other:?}"),
    }

    // Let `OnboardAi` fly UAV #3 under full `LinkState::Lost` for 550 ms and verify continued forward progress!
    let pos_at_handoff = ob_session
        .latest_observation()
        .own_unit(3)
        .unwrap()
        .transform
        .pos_ecef();
    tokio::time::sleep(Duration::from_millis(550)).await;
    let pos_under_onboard = ob_session
        .latest_observation()
        .own_unit(3)
        .unwrap()
        .transform
        .pos_ecef();
    assert!(
        pos_under_onboard.distance_m(pos_at_handoff) > 10.0,
        "OnboardAi must keep driving UAV #3 smoothly under LinkState::Lost"
    );

    // Clean voluntary exit of `OnboardAi`.
    ob_exit.store(true, Ordering::Release);
    let ob_res = timeout(Duration::from_secs(3), ob_task)
        .await
        .unwrap()
        .unwrap();
    assert!(ob_res.is_ok(), "OnboardAi ReleaseAndExit failed: {ob_res:?}");

    server.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn two_second_policy_stall_and_crash_fault_isolation_zero_room_stall() {
    // Exact 20 Hz (`50 ms`) × `40 ticks` = `2.00 seconds` watchdog timeout (`ROADMAP.md §1.4b`).
    let server = OurServer::start(build_server_config(50, 40), load_starter_catalog())
        .await
        .unwrap();
    let ready = server.ready_info().clone();
    let mut director = connect_director(&server).await;

    let pos_peer = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.06, 1500.0).unwrap());
    let pos_uav = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.00, 1500.0).unwrap());

    director
        .send_command(spawn_cmd(1, "our:air/recon_uav", 1, pos_peer, true))
        .await
        .unwrap();
    director
        .send_command(spawn_cmd(2, "our:air/recon_uav", 1, pos_uav, false))
        .await
        .unwrap();
    director
        .send_command(pb::CommandEnvelope {
            client_seq: 3,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::SetTimeScale(
                pb::SetTimeScaleCmd {
                    pause: false,
                    requested_speed: 1.0,
                },
            )),
        })
        .await
        .unwrap();

    // 1. SimulatedOperatorAi intentionally blocks its policy function for `2.30 seconds`:
    //    No fake background heartbeats may mask the hang; server must advance >= 42 ticks with zero stall
    //    and revoke the remote lease back to `OnboardAI`!
    let op_session = AgentSession::connect(AgentConnectConfig::pinned(
        ready.quic_addr,
        &ready.cert_sha256,
        "stalling-sim-op",
        "agent_tok",
        AgentRole::SimulatedOperatorAi,
    ))
    .await
    .unwrap();

    let tick_before_op_stall = server.telemetry().snapshot().current_tick;
    let mut op_step = 0usize;
    let op_stall_res = op_session
        .run_slot_policy(2, "flight_primary", |_obs, _b| {
            op_step += 1;
            async move {
                if op_step == 2 {
                    tokio::time::sleep(Duration::from_millis(2300)).await;
                }
                PolicyDecision::Actuate(SlotControlAction::flight(0.8, 0.1, 0.0))
            }
        })
        .await;
    let tick_after_op_stall = server.telemetry().snapshot().current_tick;
    assert!(
        tick_after_op_stall.saturating_sub(tick_before_op_stall) >= 42,
        "room clock must advance at 20 Hz with ZERO stall while SimulatedOperatorAi hangs 2.3s"
    );
    match op_stall_res {
        Err(AgentSdkError::LeaseRevoked {
            entity_id: 2,
            reason: Some(ControlFallbackReason::LeaseTimeout),
            fallback_mode: ActiveControlMode::OnboardAI,
            ..
        }) => {}
        other => panic!("expected LeaseTimeout -> OnboardAI on stalled operator AI, got {other:?}"),
    }
    op_session.close();

    // 2. OnboardAi intentionally blocks its policy function for `2.30 seconds`:
    //    Server must advance >= 42 ticks with zero stall and degrade UAV #2 from `OnboardAI -> ScriptedBot`!
    let ob_session = AgentSession::connect(AgentConnectConfig::pinned(
        ready.quic_addr,
        &ready.cert_sha256,
        "stalling-onboard",
        "agent_tok",
        AgentRole::OnboardAi,
    ))
    .await
    .unwrap();

    let tick_before_ob_stall = server.telemetry().snapshot().current_tick;
    let mut ob_step = 0usize;
    let ob_stall_res = ob_session
        .run_slot_policy(2, "flight_primary", |_obs, _b| {
            ob_step += 1;
            async move {
                if ob_step == 2 {
                    tokio::time::sleep(Duration::from_millis(2300)).await;
                }
                PolicyDecision::Actuate(SlotControlAction::flight(0.8, -0.2, 0.0))
            }
        })
        .await;
    let tick_after_ob_stall = server.telemetry().snapshot().current_tick;
    assert!(
        tick_after_ob_stall.saturating_sub(tick_before_ob_stall) >= 42,
        "room clock must advance at 20 Hz with ZERO stall while OnboardAi hangs 2.3s"
    );
    match ob_stall_res {
        Err(AgentSdkError::LeaseRevoked {
            entity_id: 2,
            reason: Some(ControlFallbackReason::LeaseTimeout),
            fallback_mode: ActiveControlMode::ScriptedBot,
            ..
        }) => {}
        other => panic!("expected LeaseTimeout -> ScriptedBot on stalled onboard AI, got {other:?}"),
    }
    ob_session.close();

    // 3. Re-bind a fresh OnboardAi session and abruptly drop it (simulating agent crash):
    let crash_session = AgentSession::connect(AgentConnectConfig::pinned(
        ready.quic_addr,
        &ready.cert_sha256,
        "crashing-onboard",
        "agent_tok",
        AgentRole::OnboardAi,
    ))
    .await
    .unwrap();
    let binding = crash_session
        .acquire_slot(2, "flight_primary")
        .await
        .unwrap();
    crash_session
        .send_control_input(&binding, SlotControlAction::flight(0.75, 0.25, 0.0))
        .unwrap();
    tokio::time::sleep(Duration::from_millis(80)).await;
    drop(crash_session);

    let mut saw_bot_fallback = false;
    let crash_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < crash_deadline && !saw_bot_fallback {
        if let Ok(Ok(StateFrame::Unit { records, .. })) =
            timeout(Duration::from_millis(120), director.recv_state_frame()).await
        {
            if records
                .iter()
                .any(|r| r.track_or_entity_id == 2 && r.control_mode == WireControlMode::ScriptedBot)
            {
                saw_bot_fallback = true;
            }
        }
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(80), director.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for raw in &batch.events {
                    if let Ok(ev) = fact_event_from_pb(raw) {
                        if matches!(
                            ev.payload,
                            FactPayload::ControlLeaseReleased {
                                entity_id: 2,
                                new_mode: ActiveControlMode::ScriptedBot,
                                ..
                            }
                        ) {
                            saw_bot_fallback = true;
                        }
                    }
                }
            }
        }
    }
    assert!(
        saw_bot_fallback,
        "abruptly dropping OnboardAi AgentSession must immediately degrade UAV #2 to ScriptedBot"
    );

    server.shutdown().await;
}

fn collect_non_comment_rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in std::fs::read_dir(dir).unwrap() {
        let entry = entry.unwrap();
        let path = entry.path();
        if path.is_dir() {
            collect_non_comment_rust_files(&path, out);
        } else if path.extension().and_then(|s| s.to_str()) == Some("rs") {
            out.push(path);
        }
    }
}

#[test]
fn example_under_50_lines_and_hardware_protocol_isolation_audit() {
    let crate_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));

    // 1. Verify `< 50` lines example target (`ROADMAP.md §1.4b`).
    let example_path = crate_dir.join("examples/minimal_policy_agent.rs");
    let example_src = std::fs::read_to_string(&example_path).unwrap();
    let line_count = example_src.lines().count();
    assert!(
        line_count < 50,
        "minimal_policy_agent.rs must be < 50 lines (got {line_count} lines)"
    );

    // 2. Verify physical hardware protocol isolation (`REQUIREMENTS.md §8.2`):
    //    zero MAVLink, PX4, ArduPilot, or DroneKit dependencies/identifiers in Cargo.toml or code.
    let cargo_toml = std::fs::read_to_string(crate_dir.join("Cargo.toml"))
        .unwrap()
        .to_ascii_lowercase();
    for forbidden in ["mavlink", "px4", "ardupilot", "dronekit", "mavsdk"] {
        assert!(
            !cargo_toml.contains(forbidden),
            "forbidden real-world flight-controller dependency '{forbidden}' in Cargo.toml"
        );
    }

    let mut rs_files = Vec::new();
    collect_non_comment_rust_files(&crate_dir.join("src"), &mut rs_files);
    collect_non_comment_rust_files(&crate_dir.join("examples"), &mut rs_files);
    for file in rs_files {
        let content = std::fs::read_to_string(&file).unwrap();
        for (lineno, line) in content.lines().enumerate() {
            let trimmed = line.trim_start();
            if trimmed.starts_with("//") {
                continue;
            }
            let lower = trimmed.to_ascii_lowercase();
            for forbidden in ["mavlink", "px4", "ardupilot", "dronekit", "mavsdk"] {
                assert!(
                    !lower.contains(forbidden),
                    "forbidden hardware protocol token '{forbidden}' in {}:{}",
                    file.display(),
                    lineno + 1
                );
            }
        }
    }
}
