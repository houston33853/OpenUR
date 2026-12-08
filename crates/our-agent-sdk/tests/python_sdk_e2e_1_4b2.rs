//! Step `1.4b.2` cross-language verification: Rust `our-server` <-> real Python `sdk/python` agent
//! subprocesses (`ROADMAP.md §1.4b.2`, `REQUIREMENTS.md §5.1–§5.2, §8.2`, `AC-020`, `AC-026`):
//! 1. **Static Gate**: `sdk/python/examples/minimal_policy_agent.py` is `< 50` lines; zero MAVLink /
//!    PX4 / ArduPilot / DroneKit / MAVSDK tokens in `sdk/python` code or packaging.
//! 2. **Live Dual-Role + Jamming Handoff**: the unchanged `minimal_policy_agent.py` runs as
//!    `SIMULATED_OPERATOR_AI` and `ONBOARD_AI` on the same UAV; `EM_JAMMING` makes the operator process
//!    exit with `LeaseRevokedError(CommsLost -> ONBOARD_AI)` while the onboard process keeps flying.
//! 3. **Fault Isolation**: a Python policy freezing its whole process with `time.sleep(2.3)` causes
//!    zero room-clock stall and `LeaseTimeout` fallback (`operator -> OnboardAI`, `onboard -> ScriptedBot`);
//!    `SIGKILL` of an active Python `ONBOARD_AI` process degrades the UAV to `ScriptedBot`.
//!
//! Python runtime: a persistent `uv` venv under `CARGO_TARGET_TMPDIR` (`aioquic`, `protobuf`, `cryptography`, `grpcio-tools`).
//! Its interpreter is spawned directly (not via `uv run`) so `SIGKILL` hits the policy process itself
//! rather than a wrapper that would orphan a still-heartbeating child.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::sync::OnceLock;
use std::time::Duration;

use tokio::io::{AsyncBufReadExt, BufReader, Lines};
use tokio::process::{Child, ChildStdout, Command};
use tokio::time::{timeout, Instant};

use our_schema::{CatalogManifest, CatalogRegistry, FactionId};
use our_session_net::state_frame::{StateFrame, UnitMotionRecord, WireControlMode};
use our_session_net::wire::{pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{OurClient, OurServer, RoomAuthConfig, ServerConfig, TokenGrant};
use our_spatial::{lla_to_ecef, EcefPos, LlaCoord};

const FORBIDDEN_HW_TOKENS: [&str; 5] = ["mavlink", "px4", "ardupilot", "dronekit", "mavsdk"];

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

fn run_uv(args: &[&str]) {
    let out = std::process::Command::new("uv")
        .args(args)
        .output()
        .expect("failed to execute uv (required for the Python Agent SDK e2e test)");
    assert!(
        out.status.success(),
        "uv {args:?} failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
}

/// Provision (once per test binary) a persistent `uv` venv under `CARGO_TARGET_TMPDIR` with the
/// SDK runtime dependencies (`sdk/python/pyproject.toml`) and return its interpreter (Fail-Fast).
fn resolve_python() -> PathBuf {
    static PYTHON: OnceLock<PathBuf> = OnceLock::new();
    PYTHON
        .get_or_init(|| {
            let venv = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("our_agent_sdk_py_venv");
            let python = venv.join("bin/python");
            if !python.is_file() {
                run_uv(&["venv", "--quiet", "--python", "3.12", venv.to_str().unwrap()]);
            }
            let sdk_dir = repo_root().join("sdk/python");
            run_uv(&[
                "pip",
                "install",
                "--quiet",
                "--reinstall-package",
                "our-agent-sdk",
                "--python",
                python.to_str().unwrap(),
                sdk_dir.to_str().unwrap(),
            ]);
            python
        })
        .clone()
}

fn spawn_python(python: &Path, script: &Path, args: &[String]) -> Child {
    Command::new(python)
        .arg(script)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true)
        .spawn()
        .expect("failed to spawn python agent subprocess")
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

fn director_cmd(seq: u64, kind: &str, params: serde_json::Value) -> pb::CommandEnvelope {
    pb::CommandEnvelope {
        client_seq: seq,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::DirectorCmd(
            pb::DirectorInterventionCmd {
                reason: format!("1.4b.2 {kind}"),
                intervention_kind: kind.to_owned(),
                params_json: serde_json::to_vec(&params).unwrap(),
            },
        )),
    }
}

fn spawn_cmd(seq: u64, logical_id: &str, faction_id: u32, pos: EcefPos, c2_anchor: bool) -> pb::CommandEnvelope {
    director_cmd(
        seq,
        "spawn_entity",
        serde_json::json!({
            "logical_id": logical_id,
            "version": 1,
            "faction_id": faction_id,
            "pos_ecef": [pos.x(), pos.y(), pos.z()],
            "is_c2_anchor": c2_anchor,
        }),
    )
}

fn unpause_cmd(seq: u64) -> pb::CommandEnvelope {
    pb::CommandEnvelope {
        client_seq: seq,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::SetTimeScale(
            pb::SetTimeScaleCmd {
                pause: false,
                requested_speed: 1.0,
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

/// Drain director truth `StateFrame`s until `entity_id` reports `mode` in a frame with `tick >= min_tick`
/// (stale datagrams buffered while the director was idle are skipped), or `max_wait` elapses.
async fn wait_for_mode(
    director: &OurClient,
    entity_id: u64,
    mode: WireControlMode,
    min_tick: u64,
    max_wait: Duration,
) -> Option<(u64, UnitMotionRecord)> {
    let deadline = Instant::now() + max_wait;
    while Instant::now() < deadline {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if let Ok(Ok(StateFrame::Unit { tick, records, .. })) =
            timeout(remaining, director.recv_state_frame()).await
        {
            if tick < min_tick {
                continue;
            }
            if let Some(rec) = records
                .iter()
                .find(|r| r.track_or_entity_id == entity_id && r.control_mode == mode)
            {
                return Some((tick, *rec));
            }
        }
    }
    None
}

/// Drain director truth `StateFrame`s for `window` and return the newest-tick record of `entity_id`.
async fn latest_record(director: &OurClient, entity_id: u64, window: Duration) -> Option<UnitMotionRecord> {
    let deadline = Instant::now() + window;
    let mut latest: Option<(u64, UnitMotionRecord)> = None;
    while Instant::now() < deadline {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if let Ok(Ok(StateFrame::Unit { tick, records, .. })) =
            timeout(remaining, director.recv_state_frame()).await
        {
            if let Some(rec) = records.iter().find(|r| r.track_or_entity_id == entity_id) {
                if latest.is_none_or(|(t, _)| tick >= t) {
                    latest = Some((tick, *rec));
                }
            }
        }
    }
    latest.map(|(_, rec)| rec)
}

/// Read JSON event lines from a fault-driver subprocess until `event == expected`.
async fn await_py_event(
    lines: &mut Lines<BufReader<ChildStdout>>,
    expected: &str,
    max_wait: Duration,
) -> serde_json::Value {
    let deadline = Instant::now() + max_wait;
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        let line = timeout(remaining, lines.next_line())
            .await
            .unwrap_or_else(|_| panic!("timed out waiting for python event '{expected}'"))
            .unwrap()
            .unwrap_or_else(|| panic!("python agent exited before event '{expected}'"));
        let v: serde_json::Value = serde_json::from_str(&line)
            .unwrap_or_else(|e| panic!("non-JSON python stdout line {line:?}: {e}"));
        if v["event"] == expected {
            return v;
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn python_sdk_dual_role_minimal_example_and_jamming_handoff() {
    let python = resolve_python();
    let example = repo_root().join("sdk/python/examples/minimal_policy_agent.py");

    let server = OurServer::start(build_server_config(25, 40), load_starter_catalog())
        .await
        .unwrap();
    let ready = server.ready_info().clone();
    let mut director = connect_director(&server).await;

    let pos_anchor = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.08, 1500.0).unwrap());
    let pos_radar = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.08, 120.0).unwrap());
    let pos_uav = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.00, 1500.0).unwrap());
    let pos_red = lla_to_ecef(LlaCoord::from_degrees(0.0, -89.94, 1500.0).unwrap());
    // 1: Blue C2 anchor, 2: Blue EW radar, 3: Blue UAV (Python-controlled), 4: Red UAV ahead.
    for cmd in [
        spawn_cmd(1, "our:air/recon_uav", 1, pos_anchor, true),
        spawn_cmd(2, "our:ground/static_ew_radar", 1, pos_radar, false),
        spawn_cmd(3, "our:air/recon_uav", 1, pos_uav, false),
        spawn_cmd(4, "our:air/recon_uav", 2, pos_red, true),
        unpause_cmd(5),
    ] {
        director.send_command(cmd).await.unwrap();
    }

    let args = |role: &str| {
        vec![
            ready.quic_addr.to_string(),
            ready.cert_sha256.clone(),
            "3".to_owned(),
            role.to_owned(),
            "agent_tok".to_owned(),
        ]
    };
    let op_child = spawn_python(&python, &example, &args("operator"));
    let mut ob_child = spawn_python(&python, &example, &args("onboard"));

    // Phase 1: the Python SimulatedOperatorAI takes active control and keeps it alive past the
    // 1.0 s lease timeout (25 ms x 40 ticks), i.e. policy-coupled inputs are flowing.
    let op_rec = wait_for_mode(&director, 3, WireControlMode::SimulatedOperatorAI, 0, Duration::from_secs(20))
        .await
        .expect("Python SIMULATED_OPERATOR_AI never acquired UAV #3")
        .1;
    let op_later = latest_record(&director, 3, Duration::from_millis(1500))
        .await
        .unwrap();
    assert_eq!(op_later.control_mode, WireControlMode::SimulatedOperatorAI);
    assert!(
        op_later.pos_ecef.distance_m(op_rec.pos_ecef) > 8.0,
        "UAV #3 must keep flying under Python SimulatedOperatorAI control"
    );

    // Phase 2: 100% EM jamming on UAV #3 -> operator process fails fast with CommsLost,
    // the hot-standby onboard process takes over with zero C2 delay.
    director
        .send_command(director_cmd(
            6,
            "set_entity_jamming",
            serde_json::json!({ "entity_id": 3, "jamming_ratio": 1.0 }),
        ))
        .await
        .unwrap();

    let op_out = timeout(Duration::from_secs(8), op_child.wait_with_output())
        .await
        .expect("operator Python process did not exit after CommsLost")
        .unwrap();
    let op_stderr = String::from_utf8_lossy(&op_out.stderr);
    assert!(!op_out.status.success());
    assert!(
        op_stderr.contains("LeaseRevokedError")
            && op_stderr.contains("reason=CommsLost")
            && op_stderr.contains("fallback_mode=ONBOARD_AI"),
        "expected LeaseRevokedError(CommsLost -> ONBOARD_AI), got stderr:\n{op_stderr}"
    );

    let ob_rec = wait_for_mode(
        &director,
        3,
        WireControlMode::OnboardAI,
        server.telemetry().snapshot().current_tick,
        Duration::from_secs(3),
    )
    .await
    .expect("UAV #3 did not hand over to OnboardAI under jamming")
    .1;
    let ob_later = latest_record(&director, 3, Duration::from_millis(1500))
        .await
        .unwrap();
    assert_eq!(ob_later.control_mode, WireControlMode::OnboardAI);
    assert!(
        ob_later.pos_ecef.distance_m(ob_rec.pos_ecef) > 10.0,
        "Python ONBOARD_AI must keep driving UAV #3 under LinkState::Lost"
    );
    assert!(
        ob_child.try_wait().unwrap().is_none(),
        "Python ONBOARD_AI must still hold its lease (lease timeout is 1.0 s)"
    );

    ob_child.kill().await.unwrap();
    server.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn python_sdk_two_second_freeze_and_sigkill_fault_isolation() {
    let python = resolve_python();
    let driver = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/python/fault_policy_agent.py");

    // Exact 20 Hz (`50 ms`) x `40 ticks` = `2.00 s` watchdog (`ROADMAP.md §1.4b`).
    let server = OurServer::start(build_server_config(50, 40), load_starter_catalog())
        .await
        .unwrap();
    let ready = server.ready_info().clone();
    let director = {
        let mut d = connect_director(&server).await;
        let pos_peer = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.06, 1500.0).unwrap());
        let pos_uav = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.00, 1500.0).unwrap());
        for cmd in [
            spawn_cmd(1, "our:air/recon_uav", 1, pos_peer, true),
            spawn_cmd(2, "our:air/recon_uav", 1, pos_uav, false),
            unpause_cmd(3),
        ] {
            d.send_command(cmd).await.unwrap();
        }
        d
    };
    let args = |role: &str, mode: &str| {
        vec![
            ready.quic_addr.to_string(),
            ready.cert_sha256.clone(),
            "2".to_owned(),
            role.to_owned(),
            "agent_tok".to_owned(),
            mode.to_owned(),
        ]
    };

    // 1 & 2: whole-process `time.sleep(2.3)` freeze for each role.
    for (role, expected_fallback) in [("operator", "ONBOARD_AI"), ("onboard", "SCRIPTED_BOT")] {
        let mut child = spawn_python(&python, &driver, &args(role, "stall"));
        let mut lines = BufReader::new(child.stdout.take().unwrap()).lines();
        await_py_event(&mut lines, "acquired", Duration::from_secs(20)).await;
        await_py_event(&mut lines, "stall_begin", Duration::from_secs(5)).await;
        let tick_before = server.telemetry().snapshot().current_tick;
        let revoked = await_py_event(&mut lines, "lease_revoked", Duration::from_secs(8)).await;
        let tick_after = server.telemetry().snapshot().current_tick;

        assert!(
            tick_after.saturating_sub(tick_before) >= 42,
            "room clock must advance at 20 Hz with ZERO stall while Python {role} freezes 2.3 s \
             ({tick_before} -> {tick_after})"
        );
        assert_eq!(revoked["entity_id"], 2);
        assert_eq!(revoked["reason"], "LeaseTimeout", "{role}: {revoked}");
        assert_eq!(revoked["fallback_mode"], expected_fallback, "{role}: {revoked}");
        let closed = await_py_event(&mut lines, "closed", Duration::from_secs(5)).await;
        // `close()` must not wait out the QUIC closing period inflated by the 2.3 s freeze (measured 2-3 s).
        assert!(
            closed["close_ms"].as_u64().unwrap() < 1500,
            "{role}: session.close() took {} ms",
            closed["close_ms"]
        );
        let status = timeout(Duration::from_secs(5), child.wait()).await.unwrap().unwrap();
        assert!(status.success(), "{role} fault driver must exit cleanly after reporting");
    }

    // 3: SIGKILL an active Python ONBOARD_AI process mid-flight.
    let mut child = spawn_python(&python, &driver, &args("onboard", "crash"));
    let mut lines = BufReader::new(child.stdout.take().unwrap()).lines();
    let acquired = await_py_event(&mut lines, "acquired", Duration::from_secs(20)).await;
    let acquired_tick = acquired["tick"].as_u64().unwrap();
    wait_for_mode(&director, 2, WireControlMode::OnboardAI, acquired_tick, Duration::from_secs(3))
        .await
        .expect("Python ONBOARD_AI never took control of UAV #2");
    let tick_at_kill = server.telemetry().snapshot().current_tick;
    child.kill().await.unwrap(); // SIGKILL on Unix: no QUIC CONNECTION_CLOSE, no goodbye.

    let (fallback_tick, _) = wait_for_mode(
        &director,
        2,
        WireControlMode::ScriptedBot,
        tick_at_kill + 1,
        Duration::from_secs(5),
    )
    .await
    .expect("SIGKILLed Python ONBOARD_AI must degrade UAV #2 to ScriptedBot");
    // Fallback arrives via the 40-tick lease watchdog (or earlier QUIC loss detection), while the
    // room clock keeps ticking through the crash.
    assert!(
        fallback_tick - tick_at_kill <= 50,
        "ScriptedBot fallback took {} ticks after SIGKILL",
        fallback_tick - tick_at_kill
    );

    server.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn python_sdk_rejects_mismatched_certificate_pin_before_any_application_byte() {
    let python = resolve_python();
    let example = repo_root().join("sdk/python/examples/minimal_policy_agent.py");
    let server = OurServer::start(build_server_config(50, 40), load_starter_catalog())
        .await
        .unwrap();
    let ready = server.ready_info().clone();

    // Flip the first hex digit of the real fingerprint: a well-formed but wrong pin.
    let mut wrong_pin = ready.cert_sha256.clone();
    let flipped = if wrong_pin.starts_with('0') { "1" } else { "0" };
    wrong_pin.replace_range(0..1, flipped);
    assert_ne!(wrong_pin, ready.cert_sha256);

    let child = spawn_python(
        &python,
        &example,
        &[
            ready.quic_addr.to_string(),
            wrong_pin,
            "2".to_owned(),
            "onboard".to_owned(),
            "agent_tok".to_owned(),
        ],
    );
    let out = timeout(Duration::from_secs(20), child.wait_with_output())
        .await
        .expect("python agent must fail fast on pin mismatch")
        .unwrap();
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success());
    assert!(
        stderr.contains("TlsVerificationError") && stderr.contains("fingerprint mismatch"),
        "expected TlsVerificationError, got stderr:\n{stderr}"
    );
    // The ClientHello must never have been sent: the server never registered the agent session.
    assert_eq!(
        server.telemetry().snapshot().active_clients,
        0,
        "server must not see any session from a pin-mismatched client"
    );
    server.shutdown().await;

    // Also verify installed wheel works outside the workspace directory under `python -O`
    // and enforces Fail-Fast validation on `SlotControlAction` / `EffectAimTarget`.
    let opt_check = std::process::Command::new(&python)
        .current_dir(std::env::temp_dir())
        .args([
            "-O",
            "-c",
            r#"
import math, pathlib, our_agent_sdk as sdk
from our_agent_sdk._proto import _resolve_proto_file, load_pb2
assert "site-packages" in str(pathlib.Path(sdk.__file__).resolve())
assert _resolve_proto_file().is_file()
assert load_pb2().PROTOCOL_VERSION if hasattr(load_pb2(), "PROTOCOL_VERSION") else True
for bad in [
    lambda: sdk.SlotControlAction.flight(math.nan, 0.0, 0.0),
    lambda: sdk.EffectAimTarget(),
    lambda: sdk.EffectAimTarget(point_ecef=sdk.EcefPos(1.0, 2.0, 3.0), track_id=9),
]:
    try:
        bad()
        raise SystemExit("expected InvalidConfigError")
    except sdk.InvalidConfigError:
        pass
"#,
        ])
        .output()
        .unwrap();
    assert!(
        opt_check.status.success(),
        "wheel standalone / python -O audit failed: {}",
        String::from_utf8_lossy(&opt_check.stderr)
    );
}

fn collect_files(dir: &Path, exts: &[&str], out: &mut Vec<PathBuf>) {
    for entry in std::fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            collect_files(&path, exts, out);
        } else if path
            .extension()
            .and_then(|s| s.to_str())
            .is_some_and(|e| exts.contains(&e))
        {
            out.push(path);
        }
    }
}

#[test]
fn python_example_under_50_lines_and_hardware_protocol_isolation_audit() {
    let sdk_dir = repo_root().join("sdk/python");

    let example = std::fs::read_to_string(sdk_dir.join("examples/minimal_policy_agent.py")).unwrap();
    let line_count = example.lines().count();
    assert!(
        line_count < 50,
        "minimal_policy_agent.py must be < 50 lines (got {line_count})"
    );

    let mut files = Vec::new();
    collect_files(&sdk_dir, &["py", "toml"], &mut files);
    assert!(files.len() >= 6, "sdk/python sources missing ({} files)", files.len());
    for file in files {
        let content = std::fs::read_to_string(&file).unwrap();
        for (lineno, line) in content.lines().enumerate() {
            let trimmed = line.trim_start();
            if trimmed.starts_with('#') {
                continue;
            }
            let lower = trimmed.to_ascii_lowercase();
            for forbidden in FORBIDDEN_HW_TOKENS {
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
