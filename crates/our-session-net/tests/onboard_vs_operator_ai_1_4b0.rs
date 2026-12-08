//! Step `1.4b.0` end-to-end QUIC verification (`REQUIREMENTS.md §5.1–§5.2`, `DYNAMIC_ARCHITECTURE.md §3.1`,
//! `ROADMAP.md §1.4b.0`, `AC-020`, `AC-026`, `AC-027`):
//! 1. **Physical & Informational Domain Separation (`OnboardAI` vs `SimulatedOperatorAI`)**:
//!    - Least-privilege handshake strips `DIRECTING / ANALYSIS / ADMINISTRATION` from AI agent sessions;
//!    - `SimulatedOperatorAI` (rear C2) observes all C2-connected friendly units + faction-shared `TrackTable`,
//!      takes remote `active_lease`, and loses control (`CommsLost -> OnboardAI`) under `EM_JAMMING`;
//!    - `OnboardAI` (front-line edge) observes ONLY its bound platform + local onboard sensor contacts
//!      (with 256-bit room-salted opaque `track_id`s, zero truth `EntityId` leakage), stays in hot-standby
//!      while `SimulatedOperatorAI` holds `active_lease`, and drives the vehicle + local avionics posture
//!      with zero link delay right through `jamming_ratio = 1.0` (`LinkState::Lost`).
//! 2. **2-Second Stall & Abrupt Crash Fault Isolation (`OnboardAI -> ScriptedBot`)**:
//!    - Intentionally stalling `OnboardAI` for `> 2.0 seconds` (`40 ticks @ 50 ms`) causes `0` server
//!      tick stall for the room and peer units, revokes `onboard_ai_lease` (`LeaseTimeout`), degrades
//!      `OnboardAI -> ScriptedBot`, and permanently rejects stale `lease_token` packets;
//!    - Re-binding and abruptly dropping the `OnboardAI` QUIC connection degrades cleanly to `ScriptedBot`.

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::time::Duration;

use tokio::time::timeout;

use our_schema::{CatalogManifest, CatalogRegistry, FactionId};
use our_sim_kernel::{ActiveControlMode, CommandRejectReason, ControlFallbackReason, FactPayload};
use our_spatial::{lla_to_ecef, EcefPos, LlaCoord};

use our_session_net::state_frame::{StateFrame, WireControlMode, WireInfoKind};
use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{OurClient, OurServer, RoomAuthConfig, ServerConfig, TokenGrant};

fn load_starter_catalog() -> CatalogRegistry {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    CatalogManifest::load_registry_from_toml_file(&scenario_path).unwrap()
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
                reason: format!("1.4b.0 spawn {logical_id}"),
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
                reason: "1.4b.0 ew jamming".to_owned(),
                intervention_kind: "set_entity_jamming".to_owned(),
                params_json: params,
            },
        )),
    }
}

fn build_server_config(fixed_dt_ms: u64, lease_timeout_ticks: u64) -> ServerConfig {
    let mut tokens = BTreeMap::new();
    tokens.insert(
        "full_tok".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::LOCAL_FULL,
        },
    );
    tokens.insert(
        "blue_op_tok".to_owned(),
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

async fn connect_role(
    server: &OurServer,
    client_id: &str,
    auth_token: &str,
    is_agent_client: bool,
    agent_role: pb::ActiveControlMode,
) -> OurClient {
    let ready = server.ready_info();
    OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: client_id.to_owned(),
            auth_token: auth_token.to_owned(),
            is_agent_client,
            agent_role: agent_role as i32,
        },
    )
    .await
    .unwrap()
}

async fn recv_lease_ack(client: &mut OurClient) -> pb::ControlLeaseAck {
    let deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    while tokio::time::Instant::now() < deadline {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(250), client.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::LeaseAck(ack)) = env.payload {
                return ack;
            }
        }
    }
    panic!("timed out waiting for ControlLeaseAck");
}

async fn recv_latest_snapshot(
    client: &mut OurClient,
    min_tick: u64,
) -> pb::ObservedSnapshotBatch {
    let deadline = tokio::time::Instant::now() + Duration::from_secs(4);
    while tokio::time::Instant::now() < deadline {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(250), client.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::SnapshotBatch(batch)) = env.payload {
                if batch.server_tick >= min_tick && !batch.entities.is_empty() {
                    return batch;
                }
            }
        }
    }
    panic!("timed out waiting for ObservedSnapshotBatch >= tick {min_tick}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn onboard_ai_local_perception_zero_leakage_and_jamming_immunity() {
    let catalog = load_starter_catalog();
    let cfg = build_server_config(25, 40);
    let server = OurServer::start(cfg, catalog).await.unwrap();

    // At (0°N, -90°E), local East tangent aligns with ECEF +X (`Quat::IDENTITY` body forward = +X).
    let pos_c2_anchor = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.10, 1500.0).unwrap());
    let pos_ew_radar = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.10, 120.0).unwrap());
    let pos_front_uav = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.00, 1500.0).unwrap());
    // Red #4: 5.57 km directly East (+X) of front UAV #3 -> inside UAV #3's 25 km / 0.85 rad EO nose cone.
    let pos_red_near = lla_to_ecef(LlaCoord::from_degrees(0.0, -89.95, 1500.0).unwrap());
    // Red #5: 55.7 km West (-X) of front UAV #3 -> invisible to UAV #3's EO gimbal, but inside Blue EW radar #2's 240 km 360° beam!
    let pos_red_far = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.50, 1500.0).unwrap());

    let mut director = connect_role(
        &server,
        "director",
        "full_tok",
        false,
        pb::ActiveControlMode::ControlModeUnspecified,
    )
    .await;

    // Pre-start paused setup at tick == 0:
    // Entity 1: Blue C2 Anchor UAV
    // Entity 2: Blue Static EW Radar (240 km 360° ActiveRadar)
    // Entity 3: Blue Front-Line UAV (target controlled platform)
    // Entity 4: Red Near UAV (5.57 km ahead of Entity 3)
    // Entity 5: Red Far UAV (55.7 km behind Entity 3)
    director
        .send_command(spawn_cmd(1, "our:air/recon_uav", 1, pos_c2_anchor, true))
        .await
        .unwrap();
    director
        .send_command(spawn_cmd(
            2,
            "our:ground/static_ew_radar",
            1,
            pos_ew_radar,
            false,
        ))
        .await
        .unwrap();
    director
        .send_command(spawn_cmd(3, "our:air/recon_uav", 1, pos_front_uav, false))
        .await
        .unwrap();
    director
        .send_command(spawn_cmd(4, "our:air/recon_uav", 2, pos_red_near, true))
        .await
        .unwrap();
    director
        .send_command(spawn_cmd(5, "our:air/recon_uav", 2, pos_red_far, true))
        .await
        .unwrap();

    // Connect both AI roles even using `full_tok` to verify Least-Privilege stripping of DIRECTING/ANALYSIS!
    let mut sim_op_ai = connect_role(
        &server,
        "sim-operator-ai",
        "full_tok",
        true,
        pb::ActiveControlMode::ControlModeSimulatedOperatorAi,
    )
    .await;
    let mut onboard_ai = connect_role(
        &server,
        "onboard-edge-ai",
        "full_tok",
        true,
        pb::ActiveControlMode::ControlModeOnboardAi,
    )
    .await;

    let op_mask = PermissionMask::try_from_bits(sim_op_ai.welcome().permission_mask).unwrap();
    let ob_mask = PermissionMask::try_from_bits(onboard_ai.welcome().permission_mask).unwrap();
    assert!(!op_mask.contains(PermissionMask::DIRECTING));
    assert!(!op_mask.contains(PermissionMask::ANALYSIS));
    assert!(!ob_mask.contains(PermissionMask::DIRECTING));
    assert!(!ob_mask.contains(PermissionMask::ANALYSIS));

    // Unpause simulation at 1.0x.
    director
        .send_command(pb::CommandEnvelope {
            client_seq: 6,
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

    // Unbound `OnboardAI` attempting a theater-level `MissionTask` must be rejected Fail-Fast!
    onboard_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::MissionTask(
                pb::MissionTaskCmd {
                    entity_ids: vec![1, 3],
                    org_ids: Vec::new(),
                    task_verb: pb::TaskVerb::PatrolCap as i32,
                    target_posture: pb::PostureState::PostureCombat as i32,
                    waypoints_ecef: Vec::new(),
                    zone_radius_m: 100.0,
                    target_speed_mps: 35.0,
                    roe_policy: 0,
                    target_track_or_entity_id: 0,
                },
            )),
        })
        .await
        .unwrap();

    let mut saw_theater_reject = false;
    let reject_deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while tokio::time::Instant::now() < reject_deadline && !saw_theater_reject {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(200), onboard_ai.recv_server_envelope()).await
        {
            match env.payload {
                Some(pb::server_envelope::Payload::SnapshotBatch(b)) => {
                    assert!(
                        b.entities.is_empty(),
                        "unbound OnboardAI must NEVER spy on faction snapshot entities: {:?}",
                        b.entities
                    );
                }
                Some(pb::server_envelope::Payload::FactEvents(batch)) => {
                    for raw in &batch.events {
                        let ev = fact_event_from_pb(raw).unwrap();
                        if let FactPayload::CommandRejected {
                            reason: CommandRejectReason::RemoteTakeoverDisallowed,
                            ..
                        } = ev.payload
                        {
                            saw_theater_reject = true;
                        }
                    }
                }
                _ => {}
            }
        }
    }
    assert!(
        saw_theater_reject,
        "OnboardAI theater MissionTask must be rejected with RemoteTakeoverDisallowed"
    );

    // 1. Both `SimulatedOperatorAI` (rear C2) and `OnboardAI` (front-line edge) bind UAV #3 (`flight_primary`)!
    sim_op_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: 3,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();
    let op_ack = recv_lease_ack(&mut sim_op_ai).await;
    assert!(op_ack.granted, "SimulatedOperatorAI lease must succeed: {op_ack:?}");
    assert_eq!(
        op_ack.active_mode,
        pb::ActiveControlMode::ControlModeSimulatedOperatorAi as i32
    );

    onboard_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 2,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: 3,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();
    let ob_ack = recv_lease_ack(&mut onboard_ai).await;
    assert!(
        ob_ack.granted,
        "OnboardAI hot-standby binding must coexist orthogonally with SimulatedOperatorAI: {ob_ack:?}"
    );
    assert_ne!(ob_ack.lease_token, op_ack.lease_token);

    // Verify `OnboardAI` cannot simultaneously bind a SECOND distinct physical platform (`Entity 1`).
    onboard_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 3,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: 1,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();
    let second_entity_ack = recv_lease_ack(&mut onboard_ai).await;
    assert!(
        !second_entity_ack.granted,
        "single OnboardAI process cannot inhabit two separate aircraft simultaneously"
    );

    // 2. Compare perception boundaries of `SimulatedOperatorAI` vs `OnboardAI`:
    sim_op_ai
        .send_subscription(pb::SubscriptionUpdate {
            sync_tier: pb::SyncTier::Unit as i32,
            focus_region: None,
            visible_layer_ids: Vec::new(),
            enable_coverage_merge: false,
            max_bandwidth_kbps: 0,
        })
        .await
        .unwrap();
    onboard_ai
        .send_subscription(pb::SubscriptionUpdate {
            sync_tier: pb::SyncTier::Unit as i32,
            focus_region: None,
            visible_layer_ids: Vec::new(),
            enable_coverage_merge: false,
            max_bandwidth_kbps: 0,
        })
        .await
        .unwrap();

    let op_snap = recv_latest_snapshot(&mut sim_op_ai, 2).await;
    let ob_snap = recv_latest_snapshot(&mut onboard_ai, 2).await;

    // Rear `SimulatedOperatorAI` sees all 3 Blue units (1, 2, 3) + BOTH Red tracks (Near & Far from EW Radar #2).
    let op_own_ids: BTreeSet<u64> = op_snap
        .entities
        .iter()
        .filter(|e| e.info_kind == pb::InfoKind::Actual as i32 || e.info_kind == pb::InfoKind::Reported as i32)
        .map(|e| e.track_or_entity_id)
        .collect();
    let op_track_count = op_snap
        .entities
        .iter()
        .filter(|e| e.info_kind == pb::InfoKind::Observed as i32)
        .count();
    assert_eq!(op_own_ids, BTreeSet::from([1, 2, 3]));
    assert_eq!(
        op_track_count, 2,
        "SimulatedOperatorAI must see both near & far faction tracks via EW radar"
    );

    // Front-line `OnboardAI` sees ONLY its own UAV #3 + ONLY the 1 local EO nose-cone contact (Red Near)!
    let ob_own_ids: Vec<u64> = ob_snap
        .entities
        .iter()
        .filter(|e| e.info_kind == pb::InfoKind::Actual as i32)
        .map(|e| e.track_or_entity_id)
        .collect();
    let ob_tracks: Vec<&pb::ObservedEntity> = ob_snap
        .entities
        .iter()
        .filter(|e| e.info_kind == pb::InfoKind::Observed as i32)
        .collect();
    assert_eq!(
        ob_own_ids,
        vec![3],
        "OnboardAI must NEVER see other friendly units (1 or 2)"
    );
    assert_eq!(
        ob_tracks.len(),
        1,
        "OnboardAI must see ONLY its local EO sensor detection (never remote radar tracks)"
    );
    let salted_local_track_id = ob_tracks[0].track_or_entity_id;
    assert!(
        salted_local_track_id >= 0x4000_0000_0000_0000,
        "local onboard track_id {salted_local_track_id:#x} must be room-salted opaque (zero truth EntityId leakage)"
    );
    assert_ne!(salted_local_track_id, 4);
    assert_ne!(salted_local_track_id, 5);
    assert!(ob_tracks[0].asset_template_hash.is_empty());

    // Also verify 56B `StateFrame` datagrams sent to `OnboardAI` never leak Entity 1, 2, 4, or 5!
    let mut verified_dgram = false;
    let dgram_deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while tokio::time::Instant::now() < dgram_deadline && !verified_dgram {
        if let Ok(Ok(StateFrame::Unit { records, .. })) =
            timeout(Duration::from_millis(200), onboard_ai.recv_state_frame()).await
        {
            for rec in &records {
                if rec.info_kind == WireInfoKind::Actual {
                    assert_eq!(rec.track_or_entity_id, 3);
                } else {
                    assert_eq!(rec.info_kind, WireInfoKind::Observed);
                    assert_eq!(rec.track_or_entity_id, salted_local_track_id);
                }
            }
            verified_dgram = !records.is_empty();
        }
    }
    assert!(verified_dgram, "expected unit StateFrame datagram on OnboardAI");

    // 3. Inject 100% EM Jamming (`jamming_ratio = 1.0`) onto UAV #3 -> `LinkState::Lost`!
    // Keep both heartbeats fresh right before jamming so revocation is strictly `CommsLost`.
    sim_op_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 2,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::LeaseHeartbeat(
                pb::LeaseHeartbeatReq {
                    entity_id: 3,
                    slot_id: "flight_primary".to_owned(),
                    lease_token: op_ack.lease_token,
                },
            )),
        })
        .await
        .unwrap();
    onboard_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 4,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::LeaseHeartbeat(
                pb::LeaseHeartbeatReq {
                    entity_id: 3,
                    slot_id: "flight_primary".to_owned(),
                    lease_token: ob_ack.lease_token,
                },
            )),
        })
        .await
        .unwrap();

    director
        .send_command(set_jamming_cmd(7, 3, 1.0))
        .await
        .unwrap();

    // Wait for `ControlLeaseFallback { reason: CommsLost, fallback_mode: OnboardAI }`.
    let mut saw_comms_lost_fallback = false;
    let fb_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < fb_deadline && !saw_comms_lost_fallback {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(250), onboard_ai.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for raw in &batch.events {
                    let ev = fact_event_from_pb(raw).unwrap();
                    if let FactPayload::ControlLeaseFallback {
                        entity_id: 3,
                        revoked_token,
                        reason: ControlFallbackReason::CommsLost,
                        fallback_mode: ActiveControlMode::OnboardAI,
                        ..
                    } = ev.payload
                    {
                        assert_eq!(revoked_token, op_ack.lease_token);
                        saw_comms_lost_fallback = true;
                    }
                }
            }
        }
    }
    assert!(
        saw_comms_lost_fallback,
        "EM jamming must revoke SimulatedOperatorAI and immediately hand control to OnboardAI"
    );

    // 4. While UAV #3 is completely disconnected (`LinkState::Lost`), `OnboardAI` steers AND switches
    // local `Posture` to `Stealth` over the onboard avionics bus with ZERO C2 radio failure!
    onboard_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 5,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ControlInput(pb::ControlInput {
                entity_id: 3,
                slot_id: "flight_primary".to_owned(),
                lease_token: ob_ack.lease_token,
                desired_throttle: 0.85,
                desired_yaw_rate: 0.15,
                desired_pitch_or_climb: 0.0,
                gimbal_yaw: 0.0,
                gimbal_pitch: 0.0,
                requested_posture: pb::PostureState::PostureStealth as i32,
                trigger_effector_mask: 0,
            })),
        })
        .await
        .unwrap();

    let mut saw_onboard_motion = false;
    let mut saw_onboard_stealth = false;
    let mut saw_local_track_under_jamming = false;
    let act_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < act_deadline
        && !(saw_onboard_motion && saw_onboard_stealth && saw_local_track_under_jamming)
    {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(250), onboard_ai.recv_server_envelope()).await
        {
            match env.payload {
                Some(pb::server_envelope::Payload::FactEvents(batch)) => {
                    for raw in &batch.events {
                        let ev = fact_event_from_pb(raw).unwrap();
                        match ev.payload {
                            FactPayload::MotionIntentApplied {
                                target_entity_id: 3,
                                ..
                            } => {
                                saw_onboard_motion = true;
                            }
                            FactPayload::PostureChanged {
                                entity_id: 3,
                                current: our_schema::PostureState::Stealth,
                                ..
                            } => {
                                saw_onboard_stealth = true;
                            }
                            _ => {}
                        }
                    }
                }
                Some(pb::server_envelope::Payload::SnapshotBatch(snap)) => {
                    let still_sees_local_contact = snap.entities.iter().any(|e| {
                        e.info_kind == pb::InfoKind::Observed as i32
                            && e.track_or_entity_id == salted_local_track_id
                    });
                    if still_sees_local_contact {
                        saw_local_track_under_jamming = true;
                    }
                }
                _ => {}
            }
        }
    }
    assert!(
        saw_onboard_motion,
        "OnboardAI ControlInput must execute with zero link delay during LinkState::Lost"
    );
    assert!(
        saw_onboard_stealth,
        "OnboardAI local Posture switch must succeed over internal avionics bus during LinkState::Lost"
    );
    assert!(
        saw_local_track_under_jamming,
        "OnboardAI local EO sensor track must persist stably with identical salted track_id during LinkState::Lost"
    );

    // 5. Anti-leakage (`AC-027` blind-aiming oracle guard): attempting to probe/aim by raw enemy
    // `EntityId(4)` must be rejected Fail-Fast with `CrossFactionCommand`!
    onboard_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 6,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::TriggerEffector(
                pb::TriggerEffectorCmd {
                    entity_id: 3,
                    slot_id: "any_slot".to_owned(),
                    aim: Some(pb::trigger_effector_cmd::Aim::TargetEntityId(4)),
                },
            )),
        })
        .await
        .unwrap();
    let mut saw_blind_aim_reject = false;
    let aim_deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while tokio::time::Instant::now() < aim_deadline && !saw_blind_aim_reject {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(200), onboard_ai.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for raw in &batch.events {
                    let ev = fact_event_from_pb(raw).unwrap();
                    if let FactPayload::CommandRejected {
                        reason: CommandRejectReason::CrossFactionCommand,
                        ..
                    } = ev.payload
                    {
                        saw_blind_aim_reject = true;
                    }
                }
            }
        }
    }
    assert!(
        saw_blind_aim_reject,
        "raw enemy EntityId aiming must be blocked by AC-027 authority gatekeeper"
    );

    server.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn onboard_ai_2s_stall_and_disconnect_fallback_to_scripted_bot_zero_clock_stall() {
    let catalog = load_starter_catalog();
    // Exact 20 Hz (`fixed_dt_ms = 50`) × `lease_timeout_ticks = 40` = `2.00 seconds` watchdog!
    let cfg = build_server_config(50, 40);
    let server = OurServer::start(cfg, catalog).await.unwrap();

    let pos_peer = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.05, 1500.0).unwrap());
    let pos_uav = lla_to_ecef(LlaCoord::from_degrees(0.0, -90.00, 1500.0).unwrap());
    let wp_east = lla_to_ecef(LlaCoord::from_degrees(0.0, -89.80, 1500.0).unwrap());

    let mut director = connect_role(
        &server,
        "director",
        "full_tok",
        false,
        pb::ActiveControlMode::ControlModeUnspecified,
    )
    .await;

    // Entity 1: Peer C2 Anchor UAV; Entity 2: Target UAV with external OnboardAI.
    director
        .send_command(spawn_cmd(1, "our:air/recon_uav", 1, pos_peer, true))
        .await
        .unwrap();
    director
        .send_command(spawn_cmd(2, "our:air/recon_uav", 1, pos_uav, false))
        .await
        .unwrap();

    // Unpause at 1.0x (`20 Hz`) and assign both UAVs a `MoveWaypoints` mission order so `ScriptedBot`
    // immediately has a deterministic fallback mission when external `OnboardAI` stalls!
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
    director
        .send_command(pb::CommandEnvelope {
            client_seq: 4,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::MissionTask(
                pb::MissionTaskCmd {
                    entity_ids: vec![1, 2],
                    org_ids: Vec::new(),
                    task_verb: pb::TaskVerb::MoveWaypoints as i32,
                    target_posture: pb::PostureState::PostureCombat as i32,
                    waypoints_ecef: vec![pb::Vec3F64 {
                        x: wp_east.x(),
                        y: wp_east.y(),
                        z: wp_east.z(),
                    }],
                    zone_radius_m: 120.0,
                    target_speed_mps: 50.0,
                    roe_policy: 0,
                    target_track_or_entity_id: 0,
                },
            )),
        })
        .await
        .unwrap();

    let mut onboard_ai = connect_role(
        &server,
        "onboard-stall-test",
        "blue_op_tok",
        true,
        pb::ActiveControlMode::ControlModeOnboardAi,
    )
    .await;
    onboard_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: 2,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();
    let ack1 = recv_lease_ack(&mut onboard_ai).await;
    assert!(ack1.granted);

    // Send one active `ControlInput` from `OnboardAI`.
    onboard_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 2,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ControlInput(pb::ControlInput {
                entity_id: 2,
                slot_id: "flight_primary".to_owned(),
                lease_token: ack1.lease_token,
                desired_throttle: 0.9,
                desired_yaw_rate: -0.4,
                desired_pitch_or_climb: 0.0,
                gimbal_yaw: 0.0,
                gimbal_pitch: 0.0,
                requested_posture: pb::PostureState::PostureUnspecified as i32,
                trigger_effector_mask: 0,
            })),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(120)).await;

    // Record room tick & peer UAV #1 position BEFORE `OnboardAI` stalls for 2.35 seconds!
    let tick_before_stall = server.telemetry().snapshot().current_tick;
    tokio::time::sleep(Duration::from_millis(2350)).await;
    let tick_after_stall = server.telemetry().snapshot().current_tick;

    let elapsed_ticks = tick_after_stall.saturating_sub(tick_before_stall);
    assert!(
        elapsed_ticks >= 42,
        "server clock must advance smoothly with ZERO stall during 2.35s OnboardAI hang (advanced {elapsed_ticks} ticks)"
    );

    // Verify `ControlLeaseFallback { entity_id: 2, reason: LeaseTimeout, fallback_mode: ScriptedBot }` fired!
    let mut saw_onboard_timeout_to_bot = false;
    let drain_deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while tokio::time::Instant::now() < drain_deadline && !saw_onboard_timeout_to_bot {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(200), director.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for raw in &batch.events {
                    let ev = fact_event_from_pb(raw).unwrap();
                    if let FactPayload::ControlLeaseFallback {
                        entity_id: 2,
                        revoked_token,
                        reason: ControlFallbackReason::LeaseTimeout,
                        fallback_mode: ActiveControlMode::ScriptedBot,
                        ..
                    } = ev.payload
                    {
                        assert_eq!(revoked_token, ack1.lease_token);
                        saw_onboard_timeout_to_bot = true;
                    }
                }
            }
        }
    }
    assert!(
        saw_onboard_timeout_to_bot,
        "2-second OnboardAI stall must revoke onboard_ai_lease and degrade UAV #2 to ScriptedBot"
    );

    // Late packet from stalled `OnboardAI` carrying the old `lease_token` must be rejected!
    onboard_ai
        .send_command(pb::CommandEnvelope {
            client_seq: 3,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::ControlInput(pb::ControlInput {
                entity_id: 2,
                slot_id: "flight_primary".to_owned(),
                lease_token: ack1.lease_token,
                desired_throttle: 0.2,
                desired_yaw_rate: 0.5,
                desired_pitch_or_climb: 0.0,
                gimbal_yaw: 0.0,
                gimbal_pitch: 0.0,
                requested_posture: pb::PostureState::PostureUnspecified as i32,
                trigger_effector_mask: 0,
            })),
        })
        .await
        .unwrap();

    let mut saw_stale_reject = false;
    let stale_deadline = tokio::time::Instant::now() + Duration::from_secs(2);
    while tokio::time::Instant::now() < stale_deadline && !saw_stale_reject {
        if let Ok(Ok(Some(env))) =
            timeout(Duration::from_millis(200), onboard_ai.recv_server_envelope()).await
        {
            if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                for raw in &batch.events {
                    let ev = fact_event_from_pb(raw).unwrap();
                    if let FactPayload::CommandRejected {
                        reason: CommandRejectReason::InvalidOrExpiredLease,
                        ..
                    } = ev.payload
                    {
                        saw_stale_reject = true;
                    }
                }
            }
        }
    }
    assert!(
        saw_stale_reject,
        "late ControlInput with expired onboard lease_token must be permanently rejected"
    );

    // 2b. Connect a fresh `OnboardAI` session, re-acquire UAV #2 (restoring `OnboardAI` mode),
    // then abruptly drop/crash the client connection and verify instant `ScriptedBot` fallback!
    let mut onboard_ai_2 = connect_role(
        &server,
        "onboard-crash-test",
        "blue_op_tok",
        true,
        pb::ActiveControlMode::ControlModeOnboardAi,
    )
    .await;
    onboard_ai_2
        .send_command(pb::CommandEnvelope {
            client_seq: 1,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::AcquireLease(
                pb::AcquireLeaseReq {
                    entity_id: 2,
                    slot_id: "flight_primary".to_owned(),
                },
            )),
        })
        .await
        .unwrap();
    let ack2 = recv_lease_ack(&mut onboard_ai_2).await;
    assert!(ack2.granted);
    assert_eq!(
        ack2.active_mode,
        pb::ActiveControlMode::ControlModeOnboardAi as i32
    );

    // Abruptly close/drop the `OnboardAI` QUIC connection (simulating process crash).
    onboard_ai_2.close();

    let mut saw_disconnect_release_to_bot = false;
    let mut saw_bot_mode_in_dgram = false;
    let crash_deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < crash_deadline
        && !(saw_disconnect_release_to_bot && saw_bot_mode_in_dgram)
    {
        if !saw_disconnect_release_to_bot {
            if let Ok(Ok(Some(env))) =
                timeout(Duration::from_millis(80), director.recv_server_envelope()).await
            {
                if let Some(pb::server_envelope::Payload::FactEvents(batch)) = env.payload {
                    for raw in &batch.events {
                        let ev = fact_event_from_pb(raw).unwrap();
                        if let FactPayload::ControlLeaseReleased {
                            entity_id: 2,
                            released_token,
                            new_mode: ActiveControlMode::ScriptedBot,
                            ..
                        } = ev.payload
                        {
                            assert_eq!(released_token, ack2.lease_token);
                            saw_disconnect_release_to_bot = true;
                        }
                    }
                }
            }
        }
        if !saw_bot_mode_in_dgram {
            if let Ok(Ok(StateFrame::Unit { records, .. })) =
                timeout(Duration::from_millis(80), director.recv_state_frame()).await
            {
                if records.iter().any(|r| {
                    r.track_or_entity_id == 2 && r.control_mode == WireControlMode::ScriptedBot
                }) {
                    saw_bot_mode_in_dgram = true;
                }
            }
        }
    }
    assert!(
        saw_disconnect_release_to_bot,
        "abrupt OnboardAI disconnect must release onboard_ai_lease and degrade UAV #2 to ScriptedBot"
    );
    assert!(
        saw_bot_mode_in_dgram,
        "UAV #2 StateFrame must broadcast WireControlMode::ScriptedBot after OnboardAI crash"
    );

    server.shutdown().await;
}
