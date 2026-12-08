//! Step `1.3b.4` (Roadmap §1.3b Exit Criteria):
//! 1 Host + 16 Guests stress test over bidirectional UDP impairment proxy (`5%` random packet loss,
//! uniform `0..=80 ms` latency jitter) + mid-flight force-kill & reconnect:
//! - Concurrent `ControlSlot` contention across impaired guests yields zero dual-lock conflicts (`AC-026`).
//! - Force-killed lease holders trigger deterministic immediate slot release (`AC-010`, `AC-020`),
//!   allowing live peers to take over and reconnecting guests to resync via `ObservedSnapshotBatch`.
//! - All continuous guests per faction observe 100% identical `(tick, seq_in_tick, event_type, payload_json)`
//!   `FactEvent` histories despite genuine QUIC packet loss and out-of-order jitter.

use std::collections::{BTreeMap, HashMap};
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

use tokio::net::UdpSocket;
use tokio::sync::Mutex;
use tokio::task::JoinSet;
use tokio::time::timeout;

use our_schema::{CatalogManifest, CatalogRegistry, FactionId};
use our_sim_kernel::FactPayload;
use our_spatial::{lla_to_ecef, EcefPos, LlaCoord};

use our_session_net::tls::parse_sha256_hex;
use our_session_net::wire::{fact_event_from_pb, pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{OurClient, OurServer, RoomAuthConfig, ServerConfig, TokenGrant};

/// Deterministic fast PRNG (`SplitMix64`) for reproducible UDP impairment simulation.
#[derive(Clone)]
struct SplitMix64(u64);

impl SplitMix64 {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }
}

/// Bidirectional UDP impairment proxy injecting exact `loss_percent` drops and `0..=max_jitter_ms`
/// per-datagram delay without altering QUIC payload contents.
struct LossyJitterProxy {
    local_addr: SocketAddr,
    stop_flag: Arc<AtomicBool>,
    forwarded_pkts: Arc<AtomicU64>,
    dropped_pkts: Arc<AtomicU64>,
}

impl LossyJitterProxy {
    async fn spawn(
        server_addr: SocketAddr,
        seed: u64,
        loss_percent: u32,
        max_jitter_ms: u32,
    ) -> Self {
        let front_sock = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
        let back_sock = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
        let local_addr = front_sock.local_addr().unwrap();

        let stop_flag = Arc::new(AtomicBool::new(false));
        let forwarded_pkts = Arc::new(AtomicU64::new(0));
        let dropped_pkts = Arc::new(AtomicU64::new(0));
        let last_client_addr: Arc<Mutex<Option<SocketAddr>>> = Arc::new(Mutex::new(None));

        // Upstream: Client -> Proxy front -> Server
        {
            let front = Arc::clone(&front_sock);
            let back = Arc::clone(&back_sock);
            let stop = Arc::clone(&stop_flag);
            let fwd = Arc::clone(&forwarded_pkts);
            let drp = Arc::clone(&dropped_pkts);
            let client_slot = Arc::clone(&last_client_addr);
            let mut rng = SplitMix64(seed);
            tokio::spawn(async move {
                let mut buf = vec![0u8; 4096];
                while !stop.load(Ordering::Relaxed) {
                    let Ok((n, peer)) = front.recv_from(&mut buf).await else {
                        break;
                    };
                    *client_slot.lock().await = Some(peer);
                    if (rng.next_u32() % 100) < loss_percent {
                        drp.fetch_add(1, Ordering::Relaxed);
                        continue;
                    }
                    let delay_ms = if max_jitter_ms > 0 {
                        rng.next_u32() % (max_jitter_ms + 1)
                    } else {
                        0
                    };
                    let payload = buf[..n].to_vec();
                    let back_c = Arc::clone(&back);
                    let stop_c = Arc::clone(&stop);
                    let fwd_c = Arc::clone(&fwd);
                    tokio::spawn(async move {
                        if delay_ms > 0 {
                            tokio::time::sleep(Duration::from_millis(delay_ms as u64)).await;
                        }
                        if !stop_c.load(Ordering::Relaxed) && back_c.send_to(&payload, server_addr).await.is_ok() {
                            fwd_c.fetch_add(1, Ordering::Relaxed);
                        }
                    });
                }
            });
        }

        // Downstream: Server -> Proxy back -> Client
        {
            let front = Arc::clone(&front_sock);
            let back = Arc::clone(&back_sock);
            let stop = Arc::clone(&stop_flag);
            let fwd = Arc::clone(&forwarded_pkts);
            let drp = Arc::clone(&dropped_pkts);
            let client_slot = Arc::clone(&last_client_addr);
            let mut rng = SplitMix64(seed ^ 0xA5A5_5A5A_1234_5678);
            tokio::spawn(async move {
                let mut buf = vec![0u8; 4096];
                while !stop.load(Ordering::Relaxed) {
                    let Ok((n, _peer)) = back.recv_from(&mut buf).await else {
                        break;
                    };
                    let Some(client_peer) = *client_slot.lock().await else {
                        continue;
                    };
                    if (rng.next_u32() % 100) < loss_percent {
                        drp.fetch_add(1, Ordering::Relaxed);
                        continue;
                    }
                    let delay_ms = if max_jitter_ms > 0 {
                        rng.next_u32() % (max_jitter_ms + 1)
                    } else {
                        0
                    };
                    let payload = buf[..n].to_vec();
                    let front_c = Arc::clone(&front);
                    let stop_c = Arc::clone(&stop);
                    let fwd_c = Arc::clone(&fwd);
                    tokio::spawn(async move {
                        if delay_ms > 0 {
                            tokio::time::sleep(Duration::from_millis(delay_ms as u64)).await;
                        }
                        if !stop_c.load(Ordering::Relaxed) && front_c.send_to(&payload, client_peer).await.is_ok() {
                            fwd_c.fetch_add(1, Ordering::Relaxed);
                        }
                    });
                }
            });
        }

        Self {
            local_addr,
            stop_flag,
            forwarded_pkts,
            dropped_pkts,
        }
    }

    fn stats(&self) -> (u64, u64) {
        (
            self.forwarded_pkts.load(Ordering::Relaxed),
            self.dropped_pkts.load(Ordering::Relaxed),
        )
    }

    fn shutdown(&self) {
        self.stop_flag.store(true, Ordering::Release);
    }
}

impl Drop for LossyJitterProxy {
    fn drop(&mut self) {
        self.shutdown();
    }
}

fn load_starter_catalog() -> CatalogRegistry {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let scenario_path = repo_root.join("crates/our-schema/examples/starter_catalog.toml");
    CatalogManifest::load_registry_from_toml_file(&scenario_path).unwrap()
}

fn stress_server_config() -> ServerConfig {
    let mut tokens = BTreeMap::new();
    tokens.insert(
        "host_director".to_owned(),
        TokenGrant {
            faction_id: FactionId::new(1),
            permissions: PermissionMask::LOCAL_FULL,
        },
    );
    // Guests 0..14 -> Faction 1 Operators; Guests 14..16 -> Faction 2 Operators.
    for idx in 0..16u32 {
        let faction = if idx < 14 { 1 } else { 2 };
        tokens.insert(
            format!("guest_{idx}"),
            TokenGrant {
                faction_id: FactionId::new(faction),
                permissions: PermissionMask::OPERATOR_DEFAULT,
            },
        );
    }

    let mut cfg = ServerConfig::local_default(
        "127.0.0.1:0".parse().unwrap(),
        "127.0.0.1:0".parse().unwrap(),
    );
    cfg.network.max_clients = 32;
    cfg.network.stream_outbox_capacity = 512;
    cfg.simulation.fixed_dt_ms = 25;
    cfg.simulation.default_pause_on_start = true;
    cfg.simulation.lease_timeout_ticks = 30;
    cfg.auth = RoomAuthConfig {
        local_open_host: false,
        allow_anonymous_observer: false,
        tokens,
    };
    cfg
}

fn hello(client_id: &str, token: &str) -> pb::ClientHello {
    pb::ClientHello {
        protocol_version: PROTOCOL_VERSION,
        client_id: client_id.to_owned(),
        auth_token: token.to_owned(),
        is_agent_client: false,
        agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
    }
}

fn spawn_uav_cmd(seq: u64, faction: u32, pos: EcefPos) -> pb::CommandEnvelope {
    let params = serde_json::to_vec(&serde_json::json!({
        "logical_id": "our:air/recon_uav",
        "version": 1,
        "faction_id": faction,
        "pos_ecef": [pos.x(), pos.y(), pos.z()],
        "is_c2_anchor": true
    }))
    .unwrap();
    pb::CommandEnvelope {
        client_seq: seq,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::DirectorCmd(
            pb::DirectorInterventionCmd {
                reason: "1.3b.4 1+16 stress spawn".to_owned(),
                intervention_kind: "spawn_entity".to_owned(),
                params_json: params,
            },
        )),
    }
}

type CanonicalEventLog = BTreeMap<(u64, u64), pb::FactEvent>;

async fn drain_until_idle(
    client: &mut OurClient,
    idle_wait: Duration,
    max_total: Duration,
    log: &mut CanonicalEventLog,
) -> usize {
    let mut snapshots_seen = 0usize;
    let deadline = tokio::time::Instant::now() + max_total;
    while tokio::time::Instant::now() < deadline {
        match timeout(idle_wait, client.recv_server_envelope()).await {
            Ok(Ok(Some(msg))) => match msg.payload {
                Some(pb::server_envelope::Payload::FactEvents(batch)) => {
                    for ev in batch.events {
                        let key = (ev.tick, ev.seq_in_tick);
                        if let Some(existing) = log.insert(key, ev.clone()) {
                            assert_eq!(existing, ev, "duplicate FactEvent key {key:?} mismatched");
                        }
                    }
                }
                Some(pb::server_envelope::Payload::SnapshotBatch(_)) => {
                    snapshots_seen += 1;
                }
                _ => {}
            },
            Ok(Ok(None)) => {
                eprintln!(
                    "drain_until_idle: sid={} stream EOF!",
                    client.welcome().assigned_session_id
                );
                break;
            }
            Ok(Err(e)) => {
                eprintln!(
                    "drain_until_idle: sid={} stream error: {e}",
                    client.welcome().assigned_session_id
                );
                break;
            }
            Err(_) => break,
        }
    }
    snapshots_seen
}

#[tokio::test]
async fn host_plus_16_guests_5pct_loss_80ms_jitter_force_kill_reconnect() {
    let server = OurServer::start(stress_server_config(), load_starter_catalog())
        .await
        .unwrap();
    let ready = server.ready_info().clone();

    // 1. Connect Host (clean local link).
    let mut host = OurClient::connect_pinned(
        ready.quic_addr,
        "localhost",
        &ready.cert_sha256,
        hello("host", "host_director"),
    )
    .await
    .unwrap();

    // Host spawns 6 Faction 1 UAVs (eid 1..=6) and 2 Faction 2 UAVs (eid 7..=8) BEFORE guests join
    // so every continuous guest shares an identical initial observation timeline from spawn forward.
    for idx in 1..=8u64 {
        let faction = if idx <= 6 { 1 } else { 2 };
        let lat = 24.0 + (idx as f64) * 0.02;
        let pos = lla_to_ecef(LlaCoord::from_degrees(lat, 121.0, 2000.0).unwrap());
        host.send_command(spawn_uav_cmd(idx, faction, pos)).await.unwrap();
    }

    let mut host_log = CanonicalEventLog::new();
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline {
        drain_until_idle(&mut host, Duration::from_millis(40), Duration::from_millis(120), &mut host_log).await;
        let spawned_count = host_log
            .values()
            .filter(|ev| ev.event_type == "entity_spawned")
            .count();
        if spawned_count >= 8 {
            break;
        }
    }
    assert_eq!(
        host_log.values().filter(|ev| ev.event_type == "entity_spawned").count(),
        8,
        "expected all 8 UAVs spawned"
    );

    // 2. Connect 16 Guests concurrently through individual 5% packet loss + 0..=80ms jitter UDP proxies!
    let mut proxies: Vec<Option<LossyJitterProxy>> = Vec::with_capacity(16);
    for idx in 0..16u64 {
        proxies.push(Some(
            LossyJitterProxy::spawn(ready.quic_addr, 0x13B4_0000 + idx, 5, 80).await,
        ));
    }

    let mut join_set = JoinSet::new();
    for (idx, p) in proxies.iter().enumerate() {
        let addr = p.as_ref().unwrap().local_addr;
        let sha = ready.cert_sha256.clone();
        join_set.spawn(async move {
            let cid = format!("guest_{idx}");
            let client = timeout(
                Duration::from_secs(6),
                OurClient::connect_pinned(addr, "localhost", &sha, hello(&cid, &cid)),
            )
            .await
            .expect("impaired QUIC handshake timed out")
            .expect("impaired QUIC handshake failed");
            (idx, client)
        });
    }
    let mut guests: Vec<Option<OurClient>> = (0..16).map(|_| None).collect();
    while let Some(res) = join_set.join_next().await {
        let (idx, client) = res.unwrap();
        guests[idx] = Some(client);
    }
    assert_eq!(
        server.telemetry().snapshot().active_clients,
        17,
        "expected 1 Host + 16 Guests active simultaneously"
    );

    // Unpause authoritative room clock once all 16 Guests have joined so every continuous guest
    // starts from the identical timeline origin tick.
    host.send_command(pb::CommandEnvelope {
        client_seq: 9,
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

    let mut guest_logs: Vec<CanonicalEventLog> = (0..16).map(|_| CanonicalEventLog::new()).collect();
    // Guests start observing after all 8 spawns finished; track post-connect FactEvents on Host separately too.
    let mut host_post_connect_log = CanonicalEventLog::new();

    // 3. Wave 1: Guests 0..6 race for ControlSlot on UAV 2 (Faction 1) under 5% loss & 80ms jitter.
    for (idx, g_opt) in guests.iter_mut().enumerate().take(6) {
        let g = g_opt.as_mut().unwrap();
        g.send_command(pb::CommandEnvelope {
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
        let _ = idx;
    }

    // Drive EMCON / Posture activity while polling all 17 streams across ~700ms under loss+jitter.
    for seq in 10..=22u64 {
        let level = if seq % 2 == 0 {
            pb::EmconLevel::Alpha
        } else {
            pb::EmconLevel::Delta
        };
        host.send_command(pb::CommandEnvelope {
            client_seq: seq,
            target_tick: 0,
            payload: Some(pb::command_envelope::Payload::SetEmcon(
                pb::SetEmconLevelCmd {
                    entity_id: 3,
                    emcon_level: level as i32,
                },
            )),
        })
        .await
        .unwrap();
        guests[14]
            .as_mut()
            .unwrap()
            .send_command(pb::CommandEnvelope {
                client_seq: seq + 100,
                target_tick: 0,
                payload: Some(pb::command_envelope::Payload::SetEmcon(
                    pb::SetEmconLevelCmd {
                        entity_id: 7, // Faction 2 UAV event driven by Faction 2 Operator
                        emcon_level: level as i32,
                    },
                )),
            })
            .await
            .unwrap();

        tokio::time::sleep(Duration::from_millis(55)).await;
        drain_until_idle(
            &mut host,
            Duration::from_millis(10),
            Duration::from_millis(30),
            &mut host_post_connect_log,
        )
        .await;
        for (i, g_opt) in guests.iter_mut().enumerate() {
            if let Some(g) = g_opt {
                drain_until_idle(
                    g,
                    Duration::from_millis(2),
                    Duration::from_millis(8),
                    &mut guest_logs[i],
                )
                .await;
            }
        }
    }

    // Determine who won UAV 2's ControlLease from Host's FactEvent stream.
    let mut uav2_winner_sid: Option<u64> = None;
    for pb_ev in host_post_connect_log.values() {
        if pb_ev.event_type == "control_lease_acquired" {
            if let Ok(parsed) = fact_event_from_pb(pb_ev) {
                if let FactPayload::ControlLeaseAcquired {
                    entity_id: 2,
                    holder_session_id,
                    ..
                } = parsed.payload
                {
                    uav2_winner_sid = Some(holder_session_id);
                }
            }
        }
    }
    let winner_sid = uav2_winner_sid.expect("one of guests 0..6 must win UAV 2 lease");
    let winner_guest_idx = guests
        .iter()
        .position(|g| g.as_ref().is_some_and(|c| c.welcome().assigned_session_id == winner_sid))
        .expect("winner must be among connected guests 0..6");

    // 4. Force-kill the lease holder + Guest 10 + Guest 11 (and tear down their UDP proxies)!
    let killed_indices = [winner_guest_idx, 10, 11];
    for &k in &killed_indices {
        if let Some(client) = guests[k].take() {
            client.close();
        }
        if let Some(proxy) = proxies[k].take() {
            proxy.shutdown();
        }
    }

    // Allow disconnect cleanup & QUIC loss-recovery settling, then surviving Guest 12 acquires freed UAV 2!
    tokio::time::sleep(Duration::from_millis(250)).await;
    let contender_idx = if winner_guest_idx == 12 { 13 } else { 12 };
    guests[contender_idx]
        .as_mut()
        .unwrap()
        .send_command(pb::CommandEnvelope {
            client_seq: 5,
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

    // Reconnect killed guests through fresh 5%-loss + 80ms-jitter UDP proxies mid-flight!
    let mut reconnect_clients: Vec<(usize, OurClient, LossyJitterProxy)> = Vec::new();
    for (slot, &k) in killed_indices.iter().enumerate() {
        let proxy =
            LossyJitterProxy::spawn(ready.quic_addr, 0x9999_0000 + k as u64, 5, 80).await;
        let cid = format!("guest_{k}");
        let mut client = timeout(
            Duration::from_secs(6),
            OurClient::connect_pinned(proxy.local_addr, "localhost", &ready.cert_sha256, hello(&cid, &cid)),
        )
        .await
        .expect("reconnect handshake timed out")
        .expect("reconnect handshake failed");
        assert!(client.welcome().accepted);
        let expected_hash = parse_sha256_hex(&ready.scenario_hash).unwrap();
        assert_eq!(client.welcome().scenario_hash.as_slice(), &expected_hash);
        // Drain fresh baseline ObservedSnapshotBatch + initial datagram on reconnected peer.
        let mut temp_log = CanonicalEventLog::new();
        let snaps = drain_until_idle(
            &mut client,
            Duration::from_millis(120),
            Duration::from_millis(600),
            &mut temp_log,
        )
        .await;
        assert!(snaps >= 1 || !temp_log.is_empty(), "reconnected guest {k} slot {slot} must receive baseline snapshot/events");
        reconnect_clients.push((k, client, proxy));
    }

    // 5. Pause authoritative clock cleanly at an exact boundary tick so every continuous guest
    // converges to the identical terminal tick despite 5% loss & 80ms jitter, wait for QUIC
    // retransmissions to settle, then drain all streams in parallel.
    host.send_command(pb::CommandEnvelope {
        client_seq: 999,
        target_tick: 0,
        payload: Some(pb::command_envelope::Payload::SetTimeScale(
            pb::SetTimeScaleCmd {
                pause: true,
                requested_speed: 1.0,
            },
        )),
    })
    .await
    .unwrap();
    tokio::time::sleep(Duration::from_millis(600)).await;
    drain_until_idle(
        &mut host,
        Duration::from_millis(120),
        Duration::from_millis(800),
        &mut host_post_connect_log,
    )
    .await;

    let mut drain_set = JoinSet::new();
    for (i, g_opt) in guests.iter_mut().enumerate() {
        if let Some(mut g) = g_opt.take() {
            let mut log = std::mem::take(&mut guest_logs[i]);
            drain_set.spawn(async move {
                drain_until_idle(
                    &mut g,
                    Duration::from_millis(1200),
                    Duration::from_millis(5000),
                    &mut log,
                )
                .await;
                (i, g, log)
            });
        }
    }
    while let Some(res) = drain_set.join_next().await {
        let (i, g, log) = res.unwrap();
        guests[i] = Some(g);
        guest_logs[i] = log;
    }

    // 6. Verify strict zero slot conflicts chronologically across Host's authoritative FactEvent log.
    let mut active_holders: HashMap<(u64, String), u64> = HashMap::new();
    let mut acquire_count = 0usize;
    let mut release_after_kill = false;
    for pb_ev in host_post_connect_log.values() {
        if let Ok(parsed) = fact_event_from_pb(pb_ev) {
            match parsed.payload {
                FactPayload::ControlLeaseAcquired {
                    entity_id,
                    slot_id,
                    holder_session_id,
                    ..
                } => {
                    acquire_count += 1;
                    let key = (entity_id, slot_id.as_str().to_owned());
                    if let Some(prev) = active_holders.insert(key.clone(), holder_session_id) {
                        panic!("ControlSlot dual-grant conflict on {key:?}: prev={prev} new={holder_session_id}");
                    }
                }
                FactPayload::ControlLeaseReleased {
                    entity_id, slot_id, ..
                }
                | FactPayload::ControlLeaseFallback {
                    entity_id, slot_id, ..
                } => {
                    let key = (entity_id, slot_id.as_str().to_owned());
                    active_holders.remove(&key);
                    if entity_id == 2 {
                        release_after_kill = true;
                    }
                }
                _ => {}
            }
        }
    }
    assert!(acquire_count >= 2, "expected initial winner + post-kill re-acquisition ({acquire_count})");
    assert!(release_after_kill, "expected deterministic release of killed holder's UAV 2 lease");

    // 7. Verify 100% FactEvent stream consistency across all continuous Faction 1 guests (and across Faction 2 guests).
    // Filter out private `command_rejected` (sent per-session) since rejection messages are session-scoped.
    let strip_private = |log: &CanonicalEventLog| -> CanonicalEventLog {
        log.iter()
            .filter(|(_, ev)| ev.event_type != "command_rejected")
            .map(|(k, v)| (*k, v.clone()))
            .collect()
    };

    let f1_continuous: Vec<usize> = (0..14)
        .filter(|i| guests[*i].is_some())
        .collect();
    assert!(f1_continuous.len() >= 11);
    let baseline_f1 = strip_private(&guest_logs[f1_continuous[0]]);
    assert!(
        baseline_f1.len() >= 10,
        "continuous Faction 1 guests must observe rich EMCON/lease events (got {}, tel={:?}, keys={:?})",
        baseline_f1.len(),
        server.telemetry().snapshot(),
        baseline_f1.iter().map(|(k, v)| (k, v.event_type.as_str())).collect::<Vec<_>>()
    );
    for &idx in &f1_continuous[1..] {
        let peer_log = strip_private(&guest_logs[idx]);
        if peer_log != baseline_f1 {
            let b_keys: Vec<_> = baseline_f1.keys().copied().collect();
            let p_keys: Vec<_> = peer_log.keys().copied().collect();
            panic!(
                "Faction 1 Guest {idx} diverged from Guest {}: base_len={} ({:?}..{:?}), peer_len={} ({:?}..{:?}), tel={:?}",
                f1_continuous[0],
                b_keys.len(),
                b_keys.first(),
                b_keys.last(),
                p_keys.len(),
                p_keys.first(),
                p_keys.last(),
                server.telemetry().snapshot()
            );
        }
    }

    let f2_g14 = strip_private(&guest_logs[14]);
    let f2_g15 = strip_private(&guest_logs[15]);
    assert!(f2_g14.len() >= 10, "Faction 2 guests must observe Faction 2 EMCON events");
    assert_eq!(f2_g14, f2_g15, "continuous Faction 2 guests FactEvent history diverged");
    // Anti-leakage sanity even under loss+jitter stress: Faction 2 guests never receive Faction 1 EMCON events.
    assert_ne!(f2_g14, baseline_f1);

    // 8. Verify genuine 5% UDP loss actually dropped packets during the run (no mock proxy bypass).
    let (mut total_fwd, mut total_drp) = (0u64, 0u64);
    for p in proxies.iter().flatten() {
        let (f, d) = p.stats();
        total_fwd += f;
        total_drp += d;
    }
    for (_, _, p) in &reconnect_clients {
        let (f, d) = p.stats();
        total_fwd += f;
        total_drp += d;
    }
    assert!(total_fwd > 200 && total_drp > 0, "expected real UDP forwarding ({total_fwd}) and drops ({total_drp})");

    // 9. Verify zero unintended stream_resync on continuous healthy subscribers and clean server shutdown.
    let tel = server.telemetry().snapshot();
    assert_eq!(tel.stream_resync_count, 0, "unexpected stream resync under normal continuous load: {tel:?}");

    drop(reconnect_clients);
    drop(guests);
    drop(proxies);
    drop(host);
    server.shutdown().await;
}
