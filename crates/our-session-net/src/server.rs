//! Headless authoritative room server (`OurServer`):
//! - `S_SIM` thread: single-writer deterministic `SimWorld` loop with ZERO network/async locks
//!   (`DYNAMIC_ARCHITECTURE.md §1`: communicates strictly via bounded non-blocking queues).
//! - `S_NET` (`tokio`): `quinn` QUIC dual-channel acceptor, handshake gatekeeper, and async
//!   broadcaster (`BiStream` Protobuf + `Datagram` 56B `StateFrame`).

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle as ThreadJoinHandle};
use std::time::{Duration, Instant};

use glam::Quat;
use serde::{Deserialize, Serialize};
use tokio::sync::{mpsc, oneshot, Mutex, Notify, RwLock};
use tokio::task::JoinHandle;

use our_schema::{CatalogRegistry, CompiledScenario, ContentHash, FactionId, Identifier};
use our_sim_kernel::{
    CommandRejectReason, ControlSlotSet, EventSourceKind, FactEvent, FactPayload,
    KernelInputEnvelope, RemoteControlKind, SessionClock, SimWorld, SpawnParams, SyncTier,
};
use our_spatial::{EcefPos, EntityId, EnvProvider, SpaceZoneId, TransformEcef, Wgs84FallbackEnv};

use crate::auth::{
    required_permission_for_command, verify_command_authority, RoomAuthConfig,
};
use crate::config::ServerConfig;
use crate::projection::{
    build_observed_snapshot_batch_for_client, build_state_frames_for_client,
    build_tactical_graphics_batch_for_client, filter_fact_event_for_client, ClientSubscription,
    TickProjectionData,
};
use crate::telemetry::{spawn_metrics_server, ServerTelemetry};
use crate::tls::{build_ephemeral_server_config, build_pem_server_config};
use crate::transport::{send_state_frame_datagram, write_proto_frame, ProtoFrameReader};
use crate::wire::{
    bounding_sphere_from_pb, control_mode_to_pb, decode_command_envelope, fact_event_to_pb, pb,
    sync_tier_from_i32, DecodedWireCommand, PermissionMask, PROTOCOL_VERSION,
};
use crate::SessionError;

const SIM_STEP_POLL_INTERVAL: Duration = Duration::from_millis(10);
const MAX_TICKS_PER_FRAME: u32 = 64;
const SIM_INBOUND_CAPACITY: usize = 1024;
const SIM_OUTBOUND_CAPACITY: usize = 256;
/// Multiplier separating multi-command expansions (e.g. `ControlInput` + `SetPosture`) per `client_seq`.
const CLIENT_SEQ_EXPAND_STRIDE: u64 = 16;

struct OutboxInner {
    control_queue: VecDeque<pb::ServerEnvelope>,
    stream_queue: VecDeque<pb::ServerEnvelope>,
    resync_pending: bool,
    pending_resync_snapshot: Option<pb::ServerEnvelope>,
    closed: bool,
}

/// Per-client bounded async stream dispatcher supporting priority control replies and
/// Snapshot Resync backpressure reset (`DYNAMIC_ARCHITECTURE.md §4.1`).
struct ClientStreamOutbox {
    capacity: usize,
    inner: Mutex<OutboxInner>,
    notify: Notify,
}

impl ClientStreamOutbox {
    fn new(capacity: usize) -> Arc<Self> {
        Arc::new(Self {
            capacity: capacity.max(1),
            inner: Mutex::new(OutboxInner {
                control_queue: VecDeque::with_capacity(16),
                stream_queue: VecDeque::with_capacity(capacity.min(256)),
                resync_pending: false,
                pending_resync_snapshot: None,
                closed: false,
            }),
            notify: Notify::new(),
        })
    }

    async fn push_control(&self, msg: pb::ServerEnvelope) -> bool {
        let mut guard = self.inner.lock().await;
        if guard.closed || guard.control_queue.len() >= self.capacity.max(64).saturating_mul(4) {
            return false;
        }
        guard.control_queue.push_back(msg);
        self.notify.notify_one();
        true
    }

    async fn is_resync_pending(&self) -> bool {
        self.inner.lock().await.resync_pending
    }

    /// Enqueue a stream `FactEvents` or `SnapshotBatch` envelope; on watermark overflow, flushes
    /// stale incremental frames and arms a baseline `ObservedSnapshotBatch` resync.
    /// Returns `true` when the caller should request a fresh baseline snapshot from `S_SIM`.
    async fn push_stream(
        &self,
        msg: pb::ServerEnvelope,
        is_snapshot: bool,
        telemetry: &ServerTelemetry,
    ) -> bool {
        let mut guard = self.inner.lock().await;
        if guard.closed {
            return false;
        }
        if guard.resync_pending {
            if is_snapshot {
                guard.pending_resync_snapshot = Some(msg);
                self.notify.notify_one();
                return false;
            }
            return guard.pending_resync_snapshot.is_none();
        }
        if guard.stream_queue.len() >= self.capacity {
            guard.stream_queue.clear();
            guard.resync_pending = true;
            telemetry.inc_stream_resync(1);
            if is_snapshot {
                guard.pending_resync_snapshot = Some(msg);
                self.notify.notify_one();
                return false;
            }
            return true;
        }
        guard.stream_queue.push_back(msg);
        self.notify.notify_one();
        false
    }

    async fn pop_next(&self) -> Option<pb::ServerEnvelope> {
        loop {
            let notified = self.notify.notified();
            {
                let mut guard = self.inner.lock().await;
                if let Some(ctrl) = guard.control_queue.pop_front() {
                    return Some(ctrl);
                }
                if guard.resync_pending {
                    if let Some(snap) = guard.pending_resync_snapshot.take() {
                        guard.resync_pending = false;
                        return Some(snap);
                    }
                } else if let Some(msg) = guard.stream_queue.pop_front() {
                    return Some(msg);
                }
                if guard.closed {
                    return None;
                }
            }
            notified.await;
        }
    }

    async fn close(&self) {
        let mut guard = self.inner.lock().await;
        guard.closed = true;
        self.notify.notify_waiters();
    }
}

/// Machine-readable readiness banner emitted by `our-server` on stdout (single line JSON)
/// for single-machine auto-launch (`OPERATIONS_AND_CONFIG.md §1.1`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ServerReadyInfo {
    pub status: String,
    pub quic_addr: SocketAddr,
    pub metrics_addr: SocketAddr,
    pub cert_sha256: String,
    pub scenario_hash: String,
}

#[derive(Clone)]
struct ClientRegistration {
    session_id: u64,
    faction_id: FactionId,
    permissions: PermissionMask,
    subscription: ClientSubscription,
    conn: quinn::Connection,
    outbox: Arc<ClientStreamOutbox>,
}

enum SimMessage {
    HandshakeQuery {
        reply: oneshot::Sender<HandshakeWorldMeta>,
    },
    RequestSnapshot {
        session_id: u64,
    },
    ClientDisconnected {
        session_id: u64,
    },
    InboundCommand {
        session_id: u64,
        faction_id: FactionId,
        permissions: PermissionMask,
        lease_kind: RemoteControlKind,
        envelope: pb::CommandEnvelope,
    },
    Shutdown,
}

struct HandshakeWorldMeta {
    scenario_hash: Vec<u8>,
    fixed_dt_ms: u64,
    current_tick: u64,
    actual_speed: f32,
    is_paused: bool,
}

/// Pure value bundle emitted by `S_SIM` to `S_NET` broadcaster without holding any network locks.
struct OutboundTickOutput {
    had_ticks: bool,
    time_scale_sync: Option<pb::TimeScaleSync>,
    direct_replies: Vec<(u64, pb::ServerEnvelope)>,
    snapshot_sessions: Vec<u64>,
    events: Vec<FactEvent>,
    projection: Option<TickProjectionData>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SpawnEntityParams {
    #[serde(default)]
    template_hash: Option<String>,
    #[serde(default)]
    logical_id: Option<String>,
    #[serde(default)]
    version: Option<u32>,
    faction_id: u32,
    #[serde(default)]
    space_zone_id: u32,
    pos_ecef: [f64; 3],
    #[serde(default)]
    vel_ecef: Option<[f64; 3]>,
    #[serde(default)]
    is_c2_anchor: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SetJammingParams {
    entity_id: EntityId,
    jamming_ratio: f32,
}

/// Running headless `our-server` instance managing QUIC I/O, metrics HTTP, and the `S_SIM` thread.
pub struct OurServer {
    ready_info: ServerReadyInfo,
    telemetry: Arc<ServerTelemetry>,
    shutdown_flag: Arc<AtomicBool>,
    sim_tx: mpsc::Sender<SimMessage>,
    endpoint: quinn::Endpoint,
    accept_task: Option<JoinHandle<()>>,
    broadcaster_task: Option<JoinHandle<()>>,
    metrics_task: Option<JoinHandle<()>>,
    sim_thread: Option<ThreadJoinHandle<()>>,
}

impl OurServer {
    /// Start an authoritative `OurServer` backed by the default `Wgs84FallbackEnv`.
    pub async fn start(config: ServerConfig, catalog: CatalogRegistry) -> Result<Self, SessionError> {
        Self::start_scenario_with_env(
            config,
            CompiledScenario::from_registry(catalog),
            Arc::new(Wgs84FallbackEnv),
        )
        .await
    }

    /// Start an authoritative `OurServer` from a full `CompiledScenario` (spawning tick-0 initial entities).
    pub async fn start_scenario(
        config: ServerConfig,
        scenario: CompiledScenario,
    ) -> Result<Self, SessionError> {
        Self::start_scenario_with_env(config, scenario, Arc::new(Wgs84FallbackEnv)).await
    }

    /// Start an authoritative `OurServer` bound to `config.network.bind_addr` with an explicit
    /// authoritative `EnvProvider` (e.g. `DemTileStore` or `AnalyticalRidgeEnv`).
    pub async fn start_with_env(
        config: ServerConfig,
        catalog: CatalogRegistry,
        env: Arc<dyn EnvProvider>,
    ) -> Result<Self, SessionError> {
        Self::start_scenario_with_env(config, CompiledScenario::from_registry(catalog), env).await
    }

    /// Single canonical startup path initializing `SimWorld` and spawning all tick-0 scenario entities.
    pub async fn start_scenario_with_env(
        config: ServerConfig,
        scenario: CompiledScenario,
        env: Arc<dyn EnvProvider>,
    ) -> Result<Self, SessionError> {
        config.validate()?;

        let scenario_hash = scenario.registry.catalog_hash()?;
        let clock = SessionClock::try_new(
            config.simulation.fixed_dt_ms,
            1.0,
            config.simulation.default_pause_on_start,
        )?;
        let mut world = SimWorld::with_env(scenario.registry, clock, env);
        world.set_lease_timeout_ticks(config.simulation.lease_timeout_ticks)?;

        for sp in scenario.initial_entities {
            let tf = TransformEcef::try_new(sp.space_zone, sp.pos_ecef, Quat::IDENTITY)?;
            world.spawn_entity(SpawnParams {
                template_hash: sp.template_hash,
                faction_id: sp.faction_id,
                initial_transform: Some(tf),
                initial_vel_ecef: None,
                is_c2_anchor: sp.is_c2_anchor,
            })?;
        }

        let max_dgram_buf = 256 * 1024;
        let (quinn_server_cfg, cert_sha256) = if config.network.ephemeral_self_signed {
            build_ephemeral_server_config(max_dgram_buf)?
        } else {
            let cert = config.network.tls_cert_path.as_ref().ok_or_else(|| {
                SessionError::InvalidConfig {
                    field: "network.tls_cert_path",
                    reason: "missing tls_cert_path".to_owned(),
                }
            })?;
            let key = config.network.tls_key_path.as_ref().ok_or_else(|| {
                SessionError::InvalidConfig {
                    field: "network.tls_key_path",
                    reason: "missing tls_key_path".to_owned(),
                }
            })?;
            build_pem_server_config(cert, key, max_dgram_buf)?
        };

        let endpoint = quinn::Endpoint::server(quinn_server_cfg, config.network.bind_addr)
            .map_err(|source| SessionError::Io {
                context: "quinn::Endpoint::server",
                source,
            })?;
        let quic_addr = endpoint.local_addr().map_err(|source| SessionError::Io {
            context: "quinn::Endpoint::local_addr",
            source,
        })?;

        let telemetry = Arc::new(ServerTelemetry::new());
        telemetry.set_clock_state(
            0,
            world.entity_count() as u64,
            world.clock().requested_speed(),
            world.clock().actual_speed(),
            world.clock().is_paused(),
        );

        let (metrics_addr, metrics_task) =
            spawn_metrics_server(config.observability.metrics_listen_addr, Arc::clone(&telemetry))
                .await?;

        let clients: Arc<RwLock<HashMap<u64, ClientRegistration>>> =
            Arc::new(RwLock::new(HashMap::new()));
        let shutdown_flag = Arc::new(AtomicBool::new(false));
        let (sim_tx, sim_rx) = mpsc::channel::<SimMessage>(SIM_INBOUND_CAPACITY);
        let (out_tx, out_rx) = mpsc::channel::<OutboundTickOutput>(SIM_OUTBOUND_CAPACITY);

        let broadcaster_task = {
            let clients = Arc::clone(&clients);
            let sim_tx = sim_tx.clone();
            let telemetry = Arc::clone(&telemetry);
            tokio::spawn(async move {
                run_net_broadcaster(out_rx, clients, sim_tx, telemetry).await;
            })
        };

        let sim_thread = {
            let telemetry = Arc::clone(&telemetry);
            let shutdown_flag = Arc::clone(&shutdown_flag);
            let max_speed = config.simulation.max_requested_speed;
            thread::Builder::new()
                .name("our-sim-loop".to_owned())
                .spawn(move || {
                    run_sim_loop(world, max_speed, sim_rx, out_tx, telemetry, shutdown_flag);
                })
                .map_err(|source| SessionError::Io {
                    context: "spawn our-sim-loop thread",
                    source,
                })?
        };

        let next_session_id = Arc::new(AtomicU64::new(1));
        let auth_cfg = Arc::new(config.auth.clone());
        let accept_task = {
            let endpoint = endpoint.clone();
            let clients = Arc::clone(&clients);
            let telemetry = Arc::clone(&telemetry);
            let sim_tx = sim_tx.clone();
            let shutdown_flag = Arc::clone(&shutdown_flag);
            let max_clients = config.network.max_clients as usize;
            let stream_outbox_capacity = config.network.stream_outbox_capacity;
            let auth_cfg = Arc::clone(&auth_cfg);
            tokio::spawn(async move {
                while !shutdown_flag.load(Ordering::Relaxed) {
                    let Some(incoming) = endpoint.accept().await else {
                        break;
                    };
                    let clients = Arc::clone(&clients);
                    let telemetry = Arc::clone(&telemetry);
                    let sim_tx = sim_tx.clone();
                    let next_session_id = Arc::clone(&next_session_id);
                    let auth_cfg = Arc::clone(&auth_cfg);
                    tokio::spawn(async move {
                        if let Err(err) = handle_connection(
                            incoming,
                            max_clients,
                            stream_outbox_capacity,
                            auth_cfg,
                            next_session_id,
                            clients,
                            telemetry,
                            sim_tx,
                        )
                        .await
                        {
                            eprintln!("client session closed: {err}");
                        }
                    });
                }
            })
        };

        let ready_info = ServerReadyInfo {
            status: "ready".to_owned(),
            quic_addr,
            metrics_addr,
            cert_sha256,
            scenario_hash: scenario_hash.to_string(),
        };

        Ok(Self {
            ready_info,
            telemetry,
            shutdown_flag,
            sim_tx,
            endpoint,
            accept_task: Some(accept_task),
            broadcaster_task: Some(broadcaster_task),
            metrics_task: Some(metrics_task),
            sim_thread: Some(sim_thread),
        })
    }

    #[inline]
    pub fn ready_info(&self) -> &ServerReadyInfo {
        &self.ready_info
    }

    #[inline]
    pub fn telemetry(&self) -> &Arc<ServerTelemetry> {
        &self.telemetry
    }

    /// Gracefully shut down the QUIC endpoint, broadcaster, metrics server, and `S_SIM` thread.
    pub async fn shutdown(mut self) {
        self.shutdown_flag.store(true, Ordering::Release);
        let _ = self.sim_tx.send(SimMessage::Shutdown).await;
        self.endpoint.close(0u32.into(), b"server shutdown");

        if let Some(t) = self.accept_task.take() {
            t.abort();
        }
        if let Some(t) = self.broadcaster_task.take() {
            t.abort();
        }
        if let Some(t) = self.metrics_task.take() {
            t.abort();
        }
        if let Some(handle) = self.sim_thread.take() {
            let _ = tokio::task::spawn_blocking(move || {
                let _ = handle.join();
            })
            .await;
        }
    }
}

impl Drop for OurServer {
    fn drop(&mut self) {
        self.shutdown_flag.store(true, Ordering::Release);
        let _ = self.sim_tx.try_send(SimMessage::Shutdown);
        self.endpoint.close(0u32.into(), b"server dropped");
        if let Some(t) = self.accept_task.take() {
            t.abort();
        }
        if let Some(t) = self.broadcaster_task.take() {
            t.abort();
        }
        if let Some(t) = self.metrics_task.take() {
            t.abort();
        }
        if let Some(handle) = self.sim_thread.take() {
            let _ = handle.join();
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn handle_connection(
    incoming: quinn::Incoming,
    max_clients: usize,
    stream_outbox_capacity: usize,
    auth_cfg: Arc<RoomAuthConfig>,
    next_session_id: Arc<AtomicU64>,
    clients: Arc<RwLock<HashMap<u64, ClientRegistration>>>,
    telemetry: Arc<ServerTelemetry>,
    sim_tx: mpsc::Sender<SimMessage>,
) -> Result<(), SessionError> {
    let conn = incoming.await.map_err(|e| SessionError::Transport {
        reason: format!("QUIC incoming handshake failed: {e}"),
    })?;

    let (mut send, mut recv) = conn.accept_bi().await.map_err(|e| SessionError::Transport {
        reason: format!("QUIC accept_bi failed: {e}"),
    })?;

    let mut frame_reader = ProtoFrameReader::new();
    let Some(first_env) = frame_reader.read_frame::<pb::ClientEnvelope>(&mut recv).await? else {
        return Err(SessionError::HandshakeRejected {
            reason: "stream closed before ClientHello".to_owned(),
        });
    };

    let hello = match first_env.payload {
        Some(pb::client_envelope::Payload::Hello(h)) => h,
        _ => {
            let reject = make_reject_welcome("first message on control stream must be ClientHello");
            let _ = write_proto_frame(&mut send, &reject).await;
            return Err(SessionError::HandshakeRejected {
                reason: "first message was not ClientHello".to_owned(),
            });
        }
    };

    if hello.protocol_version != PROTOCOL_VERSION {
        let reject = make_reject_welcome(&format!(
            "unsupported protocol_version {} (expected {PROTOCOL_VERSION})",
            hello.protocol_version
        ));
        let _ = write_proto_frame(&mut send, &reject).await;
        return Err(SessionError::HandshakeRejected {
            reason: "protocol_version mismatch".to_owned(),
        });
    }

    if hello.client_id.trim().is_empty() {
        let reject = make_reject_welcome("client_id must be non-empty");
        let _ = write_proto_frame(&mut send, &reject).await;
        return Err(SessionError::HandshakeRejected {
            reason: "empty client_id".to_owned(),
        });
    }

    // Fail-Fast role validation: agent clients must declare an AI role (never HumanRemote/Unspecified).
    let lease_kind = if hello.is_agent_client {
        match pb::ActiveControlMode::try_from(hello.agent_role) {
            Ok(pb::ActiveControlMode::ControlModeSimulatedOperatorAi)
            | Ok(pb::ActiveControlMode::ControlModeOnboardAi) => {
                RemoteControlKind::SimulatedOperatorAI
            }
            _ => {
                let reject = make_reject_welcome(
                    "is_agent_client=true requires agent_role=SIMULATED_OPERATOR_AI or ONBOARD_AI",
                );
                let _ = write_proto_frame(&mut send, &reject).await;
                return Err(SessionError::HandshakeRejected {
                    reason: "invalid agent_role in ClientHello".to_owned(),
                });
            }
        }
    } else {
        RemoteControlKind::HumanRemote
    };

    let (faction_id, permissions) = match auth_cfg.authenticate(&hello.auth_token) {
        Ok(creds) => creds,
        Err(err) => {
            telemetry.inc_rejected_unauthorized_cmds(1);
            let reject = make_reject_welcome(&err.to_string());
            let _ = write_proto_frame(&mut send, &reject).await;
            return Err(err);
        }
    };

    {
        let guard = clients.read().await;
        if guard.len() >= max_clients {
            let reject = make_reject_welcome("server room capacity reached");
            let _ = write_proto_frame(&mut send, &reject).await;
            return Err(SessionError::HandshakeRejected {
                reason: "room full".to_owned(),
            });
        }
    }

    let (meta_tx, meta_rx) = oneshot::channel();
    sim_tx
        .send(SimMessage::HandshakeQuery { reply: meta_tx })
        .await
        .map_err(|_| SessionError::Transport {
            reason: "simulation loop unavailable during handshake".to_owned(),
        })?;
    let meta = meta_rx.await.map_err(|_| SessionError::Transport {
        reason: "simulation loop dropped handshake query".to_owned(),
    })?;

    let session_id = next_session_id.fetch_add(1, Ordering::Relaxed);
    let welcome = pb::ServerEnvelope {
        payload: Some(pb::server_envelope::Payload::Welcome(pb::ServerWelcome {
            accepted: true,
            reject_reason: String::new(),
            assigned_session_id: session_id,
            faction_id: faction_id.as_u32(),
            permission_mask: permissions.bits(),
            scenario_hash: meta.scenario_hash,
            fixed_dt_ms: meta.fixed_dt_ms,
            current_tick: meta.current_tick,
            actual_speed: meta.actual_speed,
            is_paused: meta.is_paused,
        })),
    };
    write_proto_frame(&mut send, &welcome).await?;

    let outbox = ClientStreamOutbox::new(stream_outbox_capacity);
    let reg = ClientRegistration {
        session_id,
        faction_id,
        permissions,
        subscription: ClientSubscription::default(),
        conn: conn.clone(),
        outbox: Arc::clone(&outbox),
    };
    {
        let mut guard = clients.write().await;
        guard.insert(session_id, reg);
        telemetry.set_active_clients(guard.len() as u64);
    }
    if permissions.contains(PermissionMask::OBSERVATION) {
        let _ = sim_tx.send(SimMessage::RequestSnapshot { session_id }).await;
    }

    let writer_outbox = Arc::clone(&outbox);
    let writer_task = tokio::spawn(async move {
        while let Some(msg) = writer_outbox.pop_next().await {
            if write_proto_frame(&mut send, &msg).await.is_err() {
                break;
            }
        }
        writer_outbox.close().await;
    });

    while let Ok(Some(env)) = frame_reader.read_frame::<pb::ClientEnvelope>(&mut recv).await {
        match env.payload {
            Some(pb::client_envelope::Payload::Command(cmd_env)) => {
                if sim_tx
                    .send(SimMessage::InboundCommand {
                        session_id,
                        faction_id,
                        permissions,
                        lease_kind,
                        envelope: cmd_env,
                    })
                    .await
                    .is_err()
                {
                    break;
                }
            }
            Some(pb::client_envelope::Payload::Subscription(sub)) => {
                if !permissions.contains(PermissionMask::OBSERVATION) {
                    telemetry.inc_rejected_unauthorized_cmds(1);
                    continue;
                }
                let tier_res = sync_tier_from_i32(sub.sync_tier);
                let focus_res = sub
                    .focus_region
                    .as_ref()
                    .map(bounding_sphere_from_pb)
                    .transpose();
                match (tier_res, focus_res) {
                    (Ok(tier), Ok(focus_region)) => {
                        let mut guard = clients.write().await;
                        if let Some(entry) = guard.get_mut(&session_id) {
                            entry.subscription = ClientSubscription {
                                max_tier: tier,
                                focus_region,
                                visible_layer_ids: sub.visible_layer_ids,
                                enable_coverage_merge: sub.enable_coverage_merge,
                            };
                        }
                        drop(guard);
                        let _ = sim_tx.send(SimMessage::RequestSnapshot { session_id }).await;
                    }
                    _ => {
                        telemetry.inc_rejected_unauthorized_cmds(1);
                    }
                }
            }
            Some(pb::client_envelope::Payload::Hello(_)) => {
                telemetry.inc_rejected_unauthorized_cmds(1);
                break;
            }
            None => {}
        }
    }

    outbox.close().await;
    writer_task.abort();
    {
        let mut guard = clients.write().await;
        guard.remove(&session_id);
        telemetry.set_active_clients(guard.len() as u64);
    }
    let _ = sim_tx
        .send(SimMessage::ClientDisconnected { session_id })
        .await;
    Ok(())
}

fn make_reject_welcome(reason: &str) -> pb::ServerEnvelope {
    pb::ServerEnvelope {
        payload: Some(pb::server_envelope::Payload::Welcome(pb::ServerWelcome {
            accepted: false,
            reject_reason: reason.to_owned(),
            assigned_session_id: 0,
            faction_id: 0,
            permission_mask: 0,
            scenario_hash: Vec::new(),
            fixed_dt_ms: 0,
            current_tick: 0,
            actual_speed: 0.0,
            is_paused: false,
        })),
    }
}

/// Exclusive single-writer simulation loop (`S_SIM`). Contains zero async/network locks.
fn run_sim_loop(
    mut world: SimWorld,
    max_requested_speed: f32,
    mut sim_rx: mpsc::Receiver<SimMessage>,
    out_tx: mpsc::Sender<OutboundTickOutput>,
    telemetry: Arc<ServerTelemetry>,
    shutdown_flag: Arc<AtomicBool>,
) {
    let mut last_wall = Instant::now();
    // Track `(expanded_seq, session_id) -> (target_entity_id, slot_id)` for Stage 3 lease rejections.
    let mut pending_lease_reqs: BTreeMap<(u64, u64), (EntityId, String)> = BTreeMap::new();

    while !shutdown_flag.load(Ordering::Relaxed) {
        let mut time_scale_sync = None;
        let mut direct_replies: Vec<(u64, pb::ServerEnvelope)> = Vec::new();
        let mut snapshot_sessions: Vec<u64> = Vec::new();

        while let Ok(msg) = sim_rx.try_recv() {
            match msg {
                SimMessage::Shutdown => return,
                SimMessage::RequestSnapshot { session_id } => {
                    snapshot_sessions.push(session_id);
                }
                SimMessage::ClientDisconnected { session_id } => {
                    pending_lease_reqs.retain(|&(_, sid), _| sid != session_id);
                    release_leases_on_disconnect(&mut world, session_id);
                }
                SimMessage::HandshakeQuery { reply } => {
                    let scenario_hash = world
                        .catalog()
                        .catalog_hash()
                        .map(|h| h.as_bytes().to_vec())
                        .unwrap_or_default();
                    let _ = reply.send(HandshakeWorldMeta {
                        scenario_hash,
                        fixed_dt_ms: world.clock().fixed_dt_ms(),
                        current_tick: world.clock().current_tick(),
                        actual_speed: world.clock().actual_speed(),
                        is_paused: world.clock().is_paused(),
                    });
                }
                SimMessage::InboundCommand {
                    session_id,
                    faction_id,
                    permissions,
                    lease_kind,
                    envelope,
                } => {
                    if let Some(sync) = process_inbound_command(
                        &mut world,
                        max_requested_speed,
                        session_id,
                        faction_id,
                        permissions,
                        lease_kind,
                        &envelope,
                        &mut pending_lease_reqs,
                        &mut direct_replies,
                        &telemetry,
                    ) {
                        time_scale_sync = Some(sync);
                    }
                }
            }
        }

        let now = Instant::now();
        let wall_dt_ns = now.saturating_duration_since(last_wall).as_nanos() as u64;
        last_wall = now;

        let step_start = Instant::now();
        let reports = match world.step_wall_frame(wall_dt_ns, MAX_TICKS_PER_FRAME) {
            Ok(r) => r,
            Err(err) => {
                eprintln!("fatal SimWorld::step_wall_frame error: {err}");
                return;
            }
        };
        let step_dur_us = step_start.elapsed().as_micros() as u64;

        let mut drained_events = world.drain_fact_events();
        let had_ticks = !reports.is_empty();
        for rep in &reports {
            for rej in &rep.rejected_commands {
                if let Some((entity_id, slot_id)) =
                    pending_lease_reqs.remove(&(rej.client_seq, rej.source_entity_id))
                {
                    direct_replies.push((
                        rej.source_entity_id,
                        make_lease_reject(entity_id, &slot_id, &format!("{:?}", rej.reason)),
                    ));
                }
            }
            for ev in &rep.events {
                if let FactPayload::ControlLeaseAcquired {
                    entity_id,
                    slot_id,
                    holder_session_id,
                    active_mode,
                    lease_token,
                    ..
                } = &ev.payload
                {
                    pending_lease_reqs.retain(|&(_, sid), (eid, sl)| {
                        !(sid == *holder_session_id && *eid == *entity_id && sl == slot_id.as_str())
                    });
                    direct_replies.push((
                        *holder_session_id,
                        pb::ServerEnvelope {
                            payload: Some(pb::server_envelope::Payload::LeaseAck(
                                pb::ControlLeaseAck {
                                    granted: true,
                                    entity_id: *entity_id,
                                    slot_id: slot_id.as_str().to_owned(),
                                    lease_token: *lease_token,
                                    active_mode: control_mode_to_pb(*active_mode) as i32,
                                    reject_reason: String::new(),
                                },
                            )),
                        },
                    ));
                }
            }
            drained_events.extend(rep.events.iter().cloned());
        }

        let clk = world.clock();
        if had_ticks {
            telemetry.record_tick(
                clk.current_tick(),
                world.entity_count() as u64,
                step_dur_us / (reports.len() as u64).max(1),
                clk.requested_speed(),
                clk.actual_speed(),
                clk.is_paused(),
            );
        } else {
            telemetry.set_clock_state(
                clk.current_tick(),
                world.entity_count() as u64,
                clk.requested_speed(),
                clk.actual_speed(),
                clk.is_paused(),
            );
        }

        update_telemetry_from_world(&world, &drained_events, &telemetry);

        if had_ticks
            || !drained_events.is_empty()
            || !direct_replies.is_empty()
            || !snapshot_sessions.is_empty()
            || time_scale_sync.is_some()
        {
            let needs_projection =
                had_ticks || !drained_events.is_empty() || !snapshot_sessions.is_empty();
            let projection = if needs_projection {
                Some(TickProjectionData::capture(&world))
            } else {
                None
            };

            let bundle = OutboundTickOutput {
                had_ticks,
                time_scale_sync,
                direct_replies,
                snapshot_sessions,
                events: drained_events,
                projection,
            };
            if out_tx.try_send(bundle).is_err() {
                telemetry.inc_stream_resync(1);
                telemetry.inc_datagram_dropped(1);
            }
        }

        thread::sleep(SIM_STEP_POLL_INTERVAL);
    }
}

#[allow(clippy::too_many_arguments)]
fn process_inbound_command(
    world: &mut SimWorld,
    max_requested_speed: f32,
    session_id: u64,
    faction_id: FactionId,
    permissions: PermissionMask,
    lease_kind: RemoteControlKind,
    envelope: &pb::CommandEnvelope,
    pending_lease_reqs: &mut BTreeMap<(u64, u64), (EntityId, String)>,
    direct_replies: &mut Vec<(u64, pb::ServerEnvelope)>,
    telemetry: &ServerTelemetry,
) -> Option<pb::TimeScaleSync> {
    let decoded = match decode_command_envelope(envelope, session_id, lease_kind) {
        Ok(d) => d,
        Err(err) => {
            telemetry.inc_rejected_unauthorized_cmds(1);
            direct_replies.push((
                session_id,
                make_lease_reject(0, "", &err.to_string()),
            ));
            return None;
        }
    };

    // Single canonical permission gatekeeper across all command variants.
    let required = required_permission_for_command(&decoded);
    if !permissions.contains(required) {
        telemetry.inc_rejected_unauthorized_cmds(1);
        let reply = match &decoded {
            DecodedWireCommand::Kernel(_) => {
                make_lease_reject(0, "", &format!("missing required permission {required}"))
            }
            _ => make_command_rejected_batch(
                world.clock().current_tick(),
                session_id,
                envelope.client_seq,
                CommandRejectReason::RemoteTakeoverDisallowed,
            ),
        };
        direct_replies.push((session_id, reply));
        return None;
    }

    match decoded {
        DecodedWireCommand::Kernel(cmds) => {
            debug_assert!(cmds.len() <= CLIENT_SEQ_EXPAND_STRIDE as usize);
            let base_tick = world.clock().current_tick();
            let target_tick = if envelope.target_tick <= base_tick {
                base_tick.saturating_add(1)
            } else {
                envelope.target_tick
            };
            for (idx, cmd) in cmds.into_iter().enumerate() {
                let seq = envelope
                    .client_seq
                    .saturating_mul(CLIENT_SEQ_EXPAND_STRIDE)
                    .saturating_add(idx as u64 + 1);
                let lease_meta = match &cmd {
                    our_sim_kernel::KernelCommand::AcquireControlLease {
                        target_entity_id,
                        slot_id,
                        ..
                    } => Some((*target_entity_id, slot_id.as_str().to_owned())),
                    _ => None,
                };

                if let Err(auth_err) =
                    verify_command_authority(world, session_id, faction_id, &cmd)
                {
                    telemetry.inc_rejected_unauthorized_cmds(1);
                    if let Some((eid, sid)) = lease_meta {
                        direct_replies.push((
                            session_id,
                            make_lease_reject(eid, &sid, auth_err.detail),
                        ));
                    } else {
                        direct_replies.push((
                            session_id,
                            make_command_rejected_batch(
                                base_tick,
                                session_id,
                                envelope.client_seq,
                                auth_err.reason,
                            ),
                        ));
                    }
                    continue;
                }

                let env = KernelInputEnvelope {
                    target_tick,
                    client_seq: seq,
                    source_entity_id: session_id,
                    command: cmd,
                };
                match world.submit_input(env) {
                    Ok(()) => {
                        if let Some((eid, sid)) = lease_meta {
                            pending_lease_reqs.insert((seq, session_id), (eid, sid));
                        }
                    }
                    Err(err) => {
                        telemetry.inc_rejected_unauthorized_cmds(1);
                        direct_replies.push((
                            session_id,
                            make_lease_reject(
                                lease_meta.as_ref().map_or(0, |(eid, _)| *eid),
                                lease_meta.as_ref().map_or("", |(_, sid)| sid.as_str()),
                                &err.to_string(),
                            ),
                        ));
                    }
                }
            }
            None
        }
        DecodedWireCommand::SetTimeScale {
            pause,
            requested_speed,
        } => {
            if requested_speed > max_requested_speed
                || world.clock_mut().set_time_scale(pause, requested_speed).is_err()
            {
                telemetry.inc_rejected_unauthorized_cmds(1);
                direct_replies.push((
                    session_id,
                    make_command_rejected_batch(
                        world.clock().current_tick(),
                        session_id,
                        envelope.client_seq,
                        CommandRejectReason::InvalidMissionOrder,
                    ),
                ));
                return None;
            }
            Some(pb::TimeScaleSync {
                server_tick: world.clock().current_tick(),
                requested_speed: world.clock().requested_speed(),
                actual_speed: world.clock().actual_speed(),
                is_paused: world.clock().is_paused(),
            })
        }
        DecodedWireCommand::DirectorIntervention {
            intervention_kind,
            params_json,
            ..
        } => {
            if let Err(err) = apply_director_intervention(world, &intervention_kind, &params_json) {
                telemetry.inc_rejected_unauthorized_cmds(1);
                eprintln!("director intervention '{intervention_kind}' rejected: {err}");
                direct_replies.push((
                    session_id,
                    make_command_rejected_batch(
                        world.clock().current_tick(),
                        session_id,
                        envelope.client_seq,
                        CommandRejectReason::InvalidMissionOrder,
                    ),
                ));
            }
            None
        }
        DecodedWireCommand::ReplaySeek { .. } | DecodedWireCommand::ForkSession { .. } => {
            telemetry.inc_rejected_unauthorized_cmds(1);
            direct_replies.push((
                session_id,
                make_command_rejected_batch(
                    world.clock().current_tick(),
                    session_id,
                    envelope.client_seq,
                    CommandRejectReason::InvalidMissionOrder,
                ),
            ));
            None
        }
    }
}

fn apply_director_intervention(
    world: &mut SimWorld,
    intervention_kind: &str,
    params_json: &[u8],
) -> Result<(), SessionError> {
    match intervention_kind {
        "spawn_entity" => {
            let params: SpawnEntityParams =
                serde_json::from_slice(params_json).map_err(|e| SessionError::JsonPayload {
                    context: "DirectorIntervention.spawn_entity",
                    reason: e.to_string(),
                })?;
            let hash = resolve_template_hash(world, &params)?;
            let pos = EcefPos::try_new(params.pos_ecef[0], params.pos_ecef[1], params.pos_ecef[2])?;
            let tf = TransformEcef::try_new(
                SpaceZoneId(params.space_zone_id),
                pos,
                Quat::IDENTITY,
            )?;
            world.spawn_entity(SpawnParams {
                template_hash: hash,
                faction_id: FactionId::new(params.faction_id),
                initial_transform: Some(tf),
                initial_vel_ecef: params.vel_ecef,
                is_c2_anchor: params.is_c2_anchor,
            })?;
            Ok(())
        }
        "set_entity_jamming" => {
            let params: SetJammingParams =
                serde_json::from_slice(params_json).map_err(|e| SessionError::JsonPayload {
                    context: "DirectorIntervention.set_entity_jamming",
                    reason: e.to_string(),
                })?;
            world.set_entity_jamming_ratio(params.entity_id, params.jamming_ratio)?;
            Ok(())
        }
        other => Err(SessionError::InvalidWirePayload {
            context: "DirectorInterventionCmd.intervention_kind",
            reason: format!("unsupported intervention_kind '{other}'"),
        }),
    }
}

fn resolve_template_hash(
    world: &SimWorld,
    params: &SpawnEntityParams,
) -> Result<ContentHash, SessionError> {
    if let Some(hex) = &params.template_hash {
        let bytes = crate::tls::parse_sha256_hex(hex)?;
        return Ok(ContentHash::from_bytes(bytes));
    }
    if let Some(lid_str) = &params.logical_id {
        let lid = Identifier::try_new(lid_str.clone())?;
        let tpl = match params.version {
            Some(v) => world.catalog().get_template_by_version(&lid, v),
            None => world.catalog().latest_template(&lid),
        }
        .ok_or_else(|| SessionError::InvalidWirePayload {
            context: "DirectorIntervention.spawn_entity",
            reason: format!("unknown template logical_id '{lid_str}'"),
        })?;
        return Ok(tpl.template_hash());
    }
    Err(SessionError::InvalidWirePayload {
        context: "DirectorIntervention.spawn_entity",
        reason: "must supply either template_hash or logical_id".to_owned(),
    })
}

fn make_lease_reject(entity_id: u64, slot_id: &str, reason: &str) -> pb::ServerEnvelope {
    pb::ServerEnvelope {
        payload: Some(pb::server_envelope::Payload::LeaseAck(pb::ControlLeaseAck {
            granted: false,
            entity_id,
            slot_id: slot_id.to_owned(),
            lease_token: 0,
            active_mode: pb::ActiveControlMode::ControlModeUnspecified as i32,
            reject_reason: reason.to_owned(),
        })),
    }
}

fn make_command_rejected_batch(
    tick: u64,
    session_id: u64,
    client_seq: u64,
    reason: CommandRejectReason,
) -> pb::ServerEnvelope {
    // High bit isolates gateway-synthesized private rejections from SimWorld's `1..N` seq_in_tick.
    static NEXT_GATEWAY_SEQ: AtomicU64 = AtomicU64::new(1u64 << 63);
    let seq_in_tick = NEXT_GATEWAY_SEQ.fetch_add(1, Ordering::Relaxed);
    let ev = FactEvent {
        tick,
        seq_in_tick,
        min_tier: SyncTier::Tactical,
        source_kind: EventSourceKind::Rule,
        payload: FactPayload::CommandRejected {
            source_entity_id: session_id,
            target_entity_id: 0,
            client_seq,
            reason,
        },
    };
    let pb_ev = fact_event_to_pb(&ev).expect("CommandRejected serialization cannot fail");
    pb::ServerEnvelope {
        payload: Some(pb::server_envelope::Payload::FactEvents(
            pb::FactEventBatch {
                from_tick: tick,
                to_tick: tick,
                is_replay_stream: false,
                events: vec![pb_ev],
            },
        )),
    }
}

fn update_telemetry_from_world(
    world: &SimWorld,
    events: &[FactEvent],
    telemetry: &ServerTelemetry,
) {
    let mut active_leases = 0u64;
    for eid in world.entity_ids() {
        if let Some(h) = world.ecs_handle(eid) {
            if let Ok(slots) = world.ecs().get::<&ControlSlotSet>(h) {
                active_leases += slots.slots.values().filter(|s| s.active_lease.is_some()).count() as u64;
            }
        }
    }
    telemetry.set_active_control_leases(active_leases);

    for ev in events {
        if let FactPayload::ControlLeaseFallback {
            reason: our_sim_kernel::ControlFallbackReason::CommsLost,
            ..
        } = ev.payload
        {
            telemetry.inc_comms_link_loss_fallbacks(1);
        }
    }
}

/// Deterministic cleanup of any `ControlLease` still held by a disconnected client session.
fn release_leases_on_disconnect(world: &mut SimWorld, session_id: u64) {
    let mut held_slots = Vec::new();
    for entity_id in world.entity_ids() {
        let Some(handle) = world.ecs_handle(entity_id) else {
            continue;
        };
        if let Ok(slots) = world.ecs().get::<&ControlSlotSet>(handle) {
            for slot in slots.slots.values() {
                if let Some(lease) = slot.active_lease {
                    if lease.holder_session_id == session_id {
                        held_slots.push((entity_id, slot.slot_id.clone(), lease.lease_token));
                    }
                }
            }
        }
    }
    let target_tick = world.clock().current_tick().saturating_add(1);
    // Ordered at `client_seq = idx` (starting at 0) so disconnect cleanups sort deterministically
    // before subsequent inbound remote commands (`client_seq >= 1` -> expanded `>= 17`).
    for (idx, (target_entity_id, slot_id, lease_token)) in held_slots.into_iter().enumerate() {
        let _ = world.submit_input(KernelInputEnvelope {
            target_tick,
            client_seq: idx as u64,
            source_entity_id: session_id,
            command: our_sim_kernel::KernelCommand::ReleaseControlLease {
                target_entity_id,
                slot_id,
                lease_token,
            },
        });
    }
}

/// Async `S_NET` broadcaster fan-out consuming pure `OutboundTickOutput` bundles from `S_SIM`.
async fn run_net_broadcaster(
    mut out_rx: mpsc::Receiver<OutboundTickOutput>,
    clients: Arc<RwLock<HashMap<u64, ClientRegistration>>>,
    sim_tx: mpsc::Sender<SimMessage>,
    telemetry: Arc<ServerTelemetry>,
) {
    let mut per_client_seq: HashMap<u64, u32> = HashMap::new();

    while let Some(bundle) = out_rx.recv().await {
        let snapshot_clients: Vec<ClientRegistration> =
            clients.read().await.values().cloned().collect();
        if snapshot_clients.is_empty() {
            per_client_seq.clear();
            continue;
        }
        per_client_seq.retain(|sid, _| snapshot_clients.iter().any(|c| c.session_id == *sid));

        let by_session: HashMap<u64, &ClientRegistration> = snapshot_clients
            .iter()
            .map(|c| (c.session_id, c))
            .collect();

        for (target_sid, reply) in bundle.direct_replies {
            if let Some(client) = by_session.get(&target_sid) {
                let _ = client.outbox.push_control(reply).await;
            }
        }

        let empty_factions = BTreeMap::new();
        let entity_factions = bundle
            .projection
            .as_ref()
            .map_or(&empty_factions, |p| &p.entity_factions);

        for client in &snapshot_clients {
            if !client.permissions.contains(PermissionMask::OBSERVATION) {
                continue;
            }

            if let Some(ref sync) = bundle.time_scale_sync {
                let msg = pb::ServerEnvelope {
                    payload: Some(pb::server_envelope::Payload::TimeScaleSync(*sync)),
                };
                let _ = client.outbox.push_control(msg).await;
            }

            let mut request_snapshot = false;
            if !bundle.events.is_empty() {
                let mut pb_events = Vec::new();
                let mut min_tick = u64::MAX;
                let mut max_tick = 0u64;
                for ev in &bundle.events {
                    if (ev.min_tier as u8) <= (client.subscription.max_tier as u8)
                        && filter_fact_event_for_client(
                            ev,
                            client.session_id,
                            client.faction_id,
                            client.permissions,
                            entity_factions,
                        )
                    {
                        if let Ok(pe) = fact_event_to_pb(ev) {
                            min_tick = min_tick.min(ev.tick);
                            max_tick = max_tick.max(ev.tick);
                            pb_events.push(pe);
                        }
                    }
                }
                if !pb_events.is_empty() {
                    let batch = pb::ServerEnvelope {
                        payload: Some(pb::server_envelope::Payload::FactEvents(
                            pb::FactEventBatch {
                                from_tick: min_tick,
                                to_tick: max_tick,
                                is_replay_stream: false,
                                events: pb_events,
                            },
                        )),
                    };
                    if client.outbox.push_stream(batch, false, &telemetry).await {
                        request_snapshot = true;
                    }
                }
            }

            if let Some(ref proj) = bundle.projection {
                let explicit_snapshot = bundle.snapshot_sessions.contains(&client.session_id);
                let resync_needed = request_snapshot || client.outbox.is_resync_pending().await;
                let periodic_snapshot =
                    bundle.had_ticks && (proj.current_tick % 10 == 0 || !bundle.events.is_empty());

                if explicit_snapshot || resync_needed || periodic_snapshot {
                    let obs_batch = build_observed_snapshot_batch_for_client(
                        proj,
                        client.faction_id,
                        &client.subscription,
                    )
                    .unwrap_or(pb::ObservedSnapshotBatch {
                        server_tick: proj.current_tick,
                        is_replay_frame: false,
                        entities: Vec::new(),
                    });
                    if resync_needed || !obs_batch.entities.is_empty() {
                        let env = pb::ServerEnvelope {
                            payload: Some(pb::server_envelope::Payload::SnapshotBatch(obs_batch)),
                        };
                        let _ = client.outbox.push_stream(env, true, &telemetry).await;
                    }
                    if let Some(tg_batch) = build_tactical_graphics_batch_for_client(
                        proj,
                        client.faction_id,
                        &client.subscription,
                    ) {
                        let env = pb::ServerEnvelope {
                            payload: Some(pb::server_envelope::Payload::TacticalGraphics(tg_batch)),
                        };
                        let _ = client.outbox.push_stream(env, false, &telemetry).await;
                    }
                }

                if bundle.had_ticks {
                    let seq_ref = per_client_seq.entry(client.session_id).or_insert(1);
                    let frames = build_state_frames_for_client(
                        proj,
                        client.faction_id,
                        &client.subscription,
                        seq_ref,
                    );
                    for frame in frames {
                        if send_state_frame_datagram(&client.conn, &frame).is_err() {
                            telemetry.inc_datagram_dropped(1);
                        }
                    }
                }
            } else if request_snapshot {
                let _ = sim_tx.try_send(SimMessage::RequestSnapshot {
                    session_id: client.session_id,
                });
            }
        }
    }
}
