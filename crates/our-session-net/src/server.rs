//! Headless authoritative room server (`OurServer`):
//! - `S_SIM` thread: single-writer deterministic `SimWorld` loop with ZERO network/async locks
//!   (`DYNAMIC_ARCHITECTURE.md §1`: communicates strictly via bounded non-blocking queues).
//! - `S_NET` (`tokio`): `quinn` QUIC dual-channel acceptor, handshake gatekeeper, and async
//!   broadcaster (`BiStream` Protobuf + `Datagram` 56B `StateFrame`).

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, RwLock as StdRwLock};
use std::thread::{self, JoinHandle as ThreadJoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use glam::Quat;
use serde::{Deserialize, Serialize};
use tokio::sync::{mpsc, oneshot, Mutex, Notify, RwLock};
use tokio::task::JoinHandle;

use our_replay_sdk::{
    ReplayBufferConfig, ReplayCursor, RollingReplayBuffer, DEFAULT_MAX_REPLAY_MEMORY_BYTES,
};
use our_schema::{
    CatalogRegistry, CompiledScenario, ContentHash, FactionId, Identifier, SubsystemMask,
};
use our_sim_kernel::{
    CommandRejectReason, ControlSlotSet, EventSourceKind, FactEvent, FactPayload, KernelCommand,
    KernelInputEnvelope, SessionClock, SimWorld, SpawnParams, SyncTier,
};
use our_spatial::{
    BoundingSphereEcef, EcefPos, EntityId, EnvProvider, LlaCoord, SpaceZoneId, TransformEcef,
    Wgs84FallbackEnv,
};

use crate::auth::{
    required_permission_for_command, verify_command_authority, RoomAuthConfig,
};
use crate::config::ServerConfig;
use crate::projection::{
    build_observed_snapshot_batch_for_client, build_state_frames_for_client,
    build_tactical_graphics_batch_for_client, filter_fact_event_for_client, ClientSubscription,
    ClientViewerContext, TickProjectionData,
};
use crate::telemetry::{spawn_metrics_server, ServerTelemetry};
use crate::tls::{build_ephemeral_server_config, build_pem_server_config};
use crate::transport::{send_state_frame_datagram, write_proto_frame, ProtoFrameReader};
use crate::wire::{
    bounding_sphere_from_pb, catalog_presentations_to_pb, control_mode_to_pb,
    decode_command_envelope, fact_event_to_pb, initial_camera_to_pb, pb, sync_tier_from_i32,
    ClientSessionRole, DecodedWireCommand, PermissionMask, PROTOCOL_VERSION,
};
use crate::SessionError;

const SIM_STEP_POLL_INTERVAL: Duration = Duration::from_millis(10);
const REPLAY_STEP_POLL_INTERVAL: Duration = Duration::from_millis(25);
const MAX_TICKS_PER_FRAME: u32 = 64;
const SIM_INBOUND_CAPACITY: usize = 1024;
const SIM_OUTBOUND_CAPACITY: usize = 256;
const REPLAY_INBOUND_CAPACITY: usize = 256;
const MAX_FORKED_SESSIONS: usize = 16;
/// Multiplier separating multi-command expansions (e.g. `ControlInput` + `SetPosture`) per `client_seq`.
const CLIENT_SEQ_EXPAND_STRIDE: u64 = 16;

type SharedReplayBuffer = Arc<StdRwLock<Option<RollingReplayBuffer>>>;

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
    role: ClientSessionRole,
    subscription: ClientSubscription,
    in_replay_mode: Arc<AtomicBool>,
    conn: quinn::Connection,
    outbox: Arc<ClientStreamOutbox>,
}

enum ReplayWorkerMsg {
    Seek {
        session_id: u64,
        enter_replay: bool,
        target_tick: u64,
        replay_speed: f32,
    },
    Fork {
        session_id: u64,
        checkpoint_tick: u64,
        new_session_name: String,
    },
    RefreshView {
        session_id: u64,
    },
    ClientDisconnected {
        session_id: u64,
    },
    Shutdown,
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
        role: ClientSessionRole,
        in_replay_mode: Arc<AtomicBool>,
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
    #[serde(default)]
    pos_ecef: Option<[f64; 3]>,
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

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct DespawnEntityParams {
    entity_id: EntityId,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SetSubsystemDamageParams {
    entity_id: EntityId,
    subsystem_bits: u8,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SetGnssDenialZoneParams {
    zone_id: u64,
    #[serde(default)]
    space_zone_id: u32,
    center_ecef: [f64; 3],
    radius_m: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ClearGnssDenialZoneParams {
    zone_id: u64,
}

/// Running headless `our-server` instance managing QUIC I/O, metrics HTTP, `S_REPLAY`, and the `S_SIM` thread.
pub struct OurServer {
    ready_info: ServerReadyInfo,
    telemetry: Arc<ServerTelemetry>,
    shutdown_flag: Arc<AtomicBool>,
    sim_tx: mpsc::Sender<SimMessage>,
    replay_tx: mpsc::Sender<ReplayWorkerMsg>,
    forked_children: Arc<Mutex<Vec<OurServer>>>,
    endpoint: quinn::Endpoint,
    accept_task: Option<JoinHandle<()>>,
    broadcaster_task: Option<JoinHandle<()>>,
    replay_task: Option<JoinHandle<()>>,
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

    /// Single canonical scenario startup path initializing `SimWorld` and spawning all tick-0 scenario entities.
    pub async fn start_scenario_with_env(
        config: ServerConfig,
        scenario: CompiledScenario,
        env: Arc<dyn EnvProvider>,
    ) -> Result<Self, SessionError> {
        config.validate()?;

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

        Self::start_from_world_with_camera(config, world, scenario.initial_camera).await
    }

    /// Single canonical room server launcher hosting an already-constructed `SimWorld`
    /// (shared by fresh `tick = 0` startups and online time-travel `Fork` rooms, `AC-024`).
    pub async fn start_from_world(
        config: ServerConfig,
        world: SimWorld,
    ) -> Result<Self, SessionError> {
        Self::start_from_world_with_camera(config, world, None).await
    }

    /// Canonical room server launcher carrying optional scenario `[initial_camera]` metadata so both
    /// `--local-mode` and remote `--connect` viewport clients receive unified room presentation metadata.
    pub async fn start_from_world_with_camera(
        config: ServerConfig,
        world: SimWorld,
        initial_camera: Option<(LlaCoord, f64)>,
    ) -> Result<Self, SessionError> {
        config.validate()?;

        let scenario_hash = world.catalog().catalog_hash()?;
        let initial_camera_pb =
            initial_camera.map(|(lla, half_ext)| initial_camera_to_pb(lla, half_ext));
        let template_catalog_pb = Arc::new(catalog_presentations_to_pb(world.catalog()));
        let catalog_for_replay = world.catalog().clone();
        let env_for_replay = Arc::clone(world.env_arc());

        let initial_replay_buf = if config.replay.enable_rolling_buffer {
            let snap_interval = config.replay.snapshot_interval_ticks as u64;
            let raw_window_ticks = ((config.replay.rolling_window_minutes as u64)
                .saturating_mul(60_000))
                / config.simulation.fixed_dt_ms.max(1);
            let max_window_ticks = raw_window_ticks.max(snap_interval);
            let r_cfg = ReplayBufferConfig::try_new(
                snap_interval,
                max_window_ticks,
                DEFAULT_MAX_REPLAY_MEMORY_BYTES,
            )?;
            Some(RollingReplayBuffer::from_world(r_cfg, &world)?)
        } else {
            None
        };
        let shared_replay: SharedReplayBuffer = Arc::new(StdRwLock::new(initial_replay_buf));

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
            world.clock().current_tick(),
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
        let forked_children: Arc<Mutex<Vec<OurServer>>> = Arc::new(Mutex::new(Vec::new()));
        let shutdown_flag = Arc::new(AtomicBool::new(false));
        let (sim_tx, sim_rx) = mpsc::channel::<SimMessage>(SIM_INBOUND_CAPACITY);
        let (out_tx, out_rx) = mpsc::channel::<OutboundTickOutput>(SIM_OUTBOUND_CAPACITY);
        let (replay_tx, replay_rx) = mpsc::channel::<ReplayWorkerMsg>(REPLAY_INBOUND_CAPACITY);

        let broadcaster_task = {
            let clients = Arc::clone(&clients);
            let sim_tx = sim_tx.clone();
            let telemetry = Arc::clone(&telemetry);
            tokio::spawn(async move {
                run_net_broadcaster(out_rx, clients, sim_tx, telemetry).await;
            })
        };

        let replay_task = {
            let clients = Arc::clone(&clients);
            let sim_tx = sim_tx.clone();
            let telemetry = Arc::clone(&telemetry);
            let shared_replay = Arc::clone(&shared_replay);
            let forked_children = Arc::clone(&forked_children);
            let base_config = config.clone();
            tokio::spawn(async move {
                run_replay_worker(
                    replay_rx,
                    shared_replay,
                    catalog_for_replay,
                    env_for_replay,
                    base_config,
                    clients,
                    sim_tx,
                    telemetry,
                    forked_children,
                    initial_camera,
                )
                .await;
            })
        };

        let sim_thread = {
            let telemetry = Arc::clone(&telemetry);
            let shutdown_flag = Arc::clone(&shutdown_flag);
            let shared_replay = Arc::clone(&shared_replay);
            let replay_tx_for_sim = replay_tx.clone();
            let max_speed = config.simulation.max_requested_speed;
            let now_nanos = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_or(0u128, |d| d.as_nanos());
            let mut salt_seed = Vec::with_capacity(96);
            salt_seed.extend_from_slice(b"OUR_ROOM_ONBOARD_SALT_V1::");
            salt_seed.extend_from_slice(cert_sha256.as_bytes());
            salt_seed.extend_from_slice(&quic_addr.port().to_le_bytes());
            salt_seed.extend_from_slice(&now_nanos.to_le_bytes());
            let onboard_track_salt = *ContentHash::compute(&salt_seed).as_bytes();
            thread::Builder::new()
                .name("our-sim-loop".to_owned())
                .spawn(move || {
                    run_sim_loop(
                        world,
                        max_speed,
                        onboard_track_salt,
                        sim_rx,
                        out_tx,
                        shared_replay,
                        replay_tx_for_sim,
                        telemetry,
                        shutdown_flag,
                    );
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
            let replay_tx = replay_tx.clone();
            let shutdown_flag = Arc::clone(&shutdown_flag);
            let max_clients = config.network.max_clients as usize;
            let stream_outbox_capacity = config.network.stream_outbox_capacity;
            let auth_cfg = Arc::clone(&auth_cfg);
            let template_catalog_pb = Arc::clone(&template_catalog_pb);
            tokio::spawn(async move {
                while !shutdown_flag.load(Ordering::Relaxed) {
                    let Some(incoming) = endpoint.accept().await else {
                        break;
                    };
                    let clients = Arc::clone(&clients);
                    let telemetry = Arc::clone(&telemetry);
                    let sim_tx = sim_tx.clone();
                    let replay_tx = replay_tx.clone();
                    let next_session_id = Arc::clone(&next_session_id);
                    let auth_cfg = Arc::clone(&auth_cfg);
                    let template_catalog_pb = Arc::clone(&template_catalog_pb);
                    let initial_camera_pb = initial_camera_pb;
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
                            replay_tx,
                            initial_camera_pb,
                            template_catalog_pb,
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
            replay_tx,
            forked_children,
            endpoint,
            accept_task: Some(accept_task),
            broadcaster_task: Some(broadcaster_task),
            replay_task: Some(replay_task),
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

    /// Gracefully shut down the QUIC endpoint, broadcaster, replay worker, forked child rooms, metrics server, and `S_SIM` thread.
    pub async fn shutdown(mut self) {
        self.shutdown_flag.store(true, Ordering::Release);
        let _ = self.sim_tx.send(SimMessage::Shutdown).await;
        let _ = self.replay_tx.send(ReplayWorkerMsg::Shutdown).await;
        self.endpoint.close(0u32.into(), b"server shutdown");

        if let Some(t) = self.accept_task.take() {
            t.abort();
        }
        if let Some(t) = self.broadcaster_task.take() {
            t.abort();
        }
        if let Some(t) = self.replay_task.take() {
            let _ = t.await;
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
        let children: Vec<OurServer> = {
            let mut guard = self.forked_children.lock().await;
            std::mem::take(&mut *guard)
        };
        for child in children {
            Box::pin(child.shutdown()).await;
        }
    }
}

impl Drop for OurServer {
    fn drop(&mut self) {
        self.shutdown_flag.store(true, Ordering::Release);
        let _ = self.sim_tx.try_send(SimMessage::Shutdown);
        let _ = self.replay_tx.try_send(ReplayWorkerMsg::Shutdown);
        self.endpoint.close(0u32.into(), b"server dropped");
        if let Some(t) = self.accept_task.take() {
            t.abort();
        }
        if let Some(t) = self.broadcaster_task.take() {
            t.abort();
        }
        if let Some(t) = self.replay_task.take() {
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
    replay_tx: mpsc::Sender<ReplayWorkerMsg>,
    initial_camera_pb: Option<pb::InitialCameraHint>,
    template_catalog_pb: Arc<Vec<pb::TemplatePresentationMeta>>,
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

    // Fail-Fast role validation (`REQUIREMENTS.md §5.1`, Step `1.4b.0`):
    // - `is_agent_client = true` must declare `SIMULATED_OPERATOR_AI` (rear C2) or `ONBOARD_AI` (front-line edge);
    // - `is_agent_client = false` must NOT claim an AI agent role.
    let role = if hello.is_agent_client {
        match pb::ActiveControlMode::try_from(hello.agent_role) {
            Ok(pb::ActiveControlMode::ControlModeSimulatedOperatorAi) => {
                ClientSessionRole::SimulatedOperatorAi
            }
            Ok(pb::ActiveControlMode::ControlModeOnboardAi) => ClientSessionRole::OnboardAi,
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
        match pb::ActiveControlMode::try_from(hello.agent_role) {
            Ok(pb::ActiveControlMode::ControlModeUnspecified)
            | Ok(pb::ActiveControlMode::ControlModeHumanRemote) => ClientSessionRole::HumanRemote,
            _ => {
                let reject = make_reject_welcome(
                    "is_agent_client=false cannot specify an AI agent_role",
                );
                let _ = write_proto_frame(&mut send, &reject).await;
                return Err(SessionError::HandshakeRejected {
                    reason: "mismatched agent_role for non-agent ClientHello".to_owned(),
                });
            }
        }
    };

    let (faction_id, raw_permissions) = match auth_cfg.authenticate(&hello.auth_token) {
        Ok(creds) => creds,
        Err(err) => {
            telemetry.inc_rejected_unauthorized_cmds(1);
            let reject = make_reject_welcome(&err.to_string());
            let _ = write_proto_frame(&mut send, &reject).await;
            return Err(err);
        }
    };
    // Principle of Least Privilege (`1.4b.0`): automated AI agent sessions never inherit
    // `DIRECTING`, `ANALYSIS`, `ADMINISTRATION`, `AUTHORING`, or `PUBLISHING` privileges
    // (even in `local_open_host` mode with an empty token).
    let permissions = if hello.is_agent_client {
        raw_permissions.intersection(PermissionMask::AGENT_MAX)
    } else {
        raw_permissions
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
    let include_presentation_meta =
        permissions.contains(PermissionMask::OBSERVATION) && !hello.is_agent_client;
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
            initial_camera: if include_presentation_meta {
                initial_camera_pb
            } else {
                None
            },
            template_catalog: if include_presentation_meta {
                (*template_catalog_pb).clone()
            } else {
                Vec::new()
            },
        })),
    };
    write_proto_frame(&mut send, &welcome).await?;

    let outbox = ClientStreamOutbox::new(stream_outbox_capacity);
    let in_replay_mode = Arc::new(AtomicBool::new(false));
    let reg = ClientRegistration {
        session_id,
        faction_id,
        permissions,
        role,
        subscription: ClientSubscription::default(),
        in_replay_mode: Arc::clone(&in_replay_mode),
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
                        role,
                        in_replay_mode: Arc::clone(&in_replay_mode),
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
                        if in_replay_mode.load(Ordering::Acquire) {
                            let _ = replay_tx
                                .send(ReplayWorkerMsg::RefreshView { session_id })
                                .await;
                        } else {
                            let _ = sim_tx.send(SimMessage::RequestSnapshot { session_id }).await;
                        }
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
    let _ = replay_tx
        .send(ReplayWorkerMsg::ClientDisconnected { session_id })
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
            initial_camera: None,
            template_catalog: Vec::new(),
        })),
    }
}

/// Exclusive single-writer simulation loop (`S_SIM`). Contains zero async/network locks.
#[allow(clippy::too_many_arguments)]
fn run_sim_loop(
    mut world: SimWorld,
    max_requested_speed: f32,
    onboard_track_salt: [u8; 32],
    mut sim_rx: mpsc::Receiver<SimMessage>,
    out_tx: mpsc::Sender<OutboundTickOutput>,
    shared_replay: SharedReplayBuffer,
    replay_tx: mpsc::Sender<ReplayWorkerMsg>,
    telemetry: Arc<ServerTelemetry>,
    shutdown_flag: Arc<AtomicBool>,
) {
    let mut last_wall = Instant::now();
    // Track `(expanded_seq, session_id) -> (target_entity_id, slot_id)` for Stage 3 lease rejections.
    let mut pending_lease_reqs: BTreeMap<(u64, u64), (EntityId, String)> = BTreeMap::new();
    // Remember last onboard entity per `OnboardAi` session so terminal fallback/release events arrive cleanly.
    let mut last_onboard_entity_by_session: BTreeMap<u64, EntityId> = BTreeMap::new();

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
                    last_onboard_entity_by_session.remove(&session_id);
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
                    role,
                    in_replay_mode,
                    envelope,
                } => {
                    if let Some(sync) = process_inbound_command(
                        &mut world,
                        max_requested_speed,
                        session_id,
                        faction_id,
                        permissions,
                        role,
                        &in_replay_mode,
                        &envelope,
                        &shared_replay,
                        &replay_tx,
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
        if had_ticks {
            if let Ok(mut guard) = shared_replay.write() {
                if let Some(buf) = guard.as_mut() {
                    for rep in &reports {
                        if let Err(err) = buf.record_tick(&world, rep) {
                            eprintln!("fatal RollingReplayBuffer::record_tick error: {err}");
                        }
                    }
                }
            }
        }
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
                    if world.onboard_bound_entity_for_session(*holder_session_id)
                        == Some(*entity_id)
                    {
                        last_onboard_entity_by_session.insert(*holder_session_id, *entity_id);
                        snapshot_sessions.push(*holder_session_id);
                    }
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
                let captured = TickProjectionData::capture_with_onboard_salt(
                    &world,
                    &onboard_track_salt,
                    last_onboard_entity_by_session.clone(),
                );
                // Prune any revoked/released sessions after capturing tick T's terminal event context
                // so unbound `OnboardAi` sessions receive zero future slot events on ticks T+1..∞.
                last_onboard_entity_by_session
                    .retain(|&sid, _| world.onboard_bound_entity_for_session(sid).is_some());
                Some(captured)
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
    role: ClientSessionRole,
    in_replay_mode: &AtomicBool,
    envelope: &pb::CommandEnvelope,
    shared_replay: &SharedReplayBuffer,
    replay_tx: &mpsc::Sender<ReplayWorkerMsg>,
    pending_lease_reqs: &mut BTreeMap<(u64, u64), (EntityId, String)>,
    direct_replies: &mut Vec<(u64, pb::ServerEnvelope)>,
    telemetry: &ServerTelemetry,
) -> Option<pb::TimeScaleSync> {
    let decoded = match decode_command_envelope(envelope, session_id, role) {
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

    // Causal safety guard (`AC-023`): while a client is viewing historical `ReplayTime`,
    // reject live battlefield commands (`Kernel` / `SetTimeScale` / `DirectorIntervention`)
    // so historical map clicks never blindly mutate the live battlefield; client must Catch-up or Fork first.
    if in_replay_mode.load(Ordering::Acquire)
        && !matches!(
            decoded,
            DecodedWireCommand::ReplaySeek { .. } | DecodedWireCommand::ForkSession { .. }
        )
    {
        telemetry.inc_rejected_unauthorized_cmds(1);
        let reply = match &decoded {
            DecodedWireCommand::Kernel(_) => {
                make_lease_reject(0, "", "cannot issue live commands while viewing ReplayTime; catch up or fork first")
            }
            _ => make_command_rejected_batch(
                world.clock().current_tick(),
                session_id,
                envelope.client_seq,
                CommandRejectReason::InvalidMissionOrder,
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
                    }
                    | our_sim_kernel::KernelCommand::AcquireOnboardAiLease {
                        target_entity_id,
                        slot_id,
                        ..
                    } => Some((*target_entity_id, slot_id.as_str().to_owned())),
                    _ => None,
                };

                if let Err(auth_err) =
                    verify_command_authority(world, session_id, faction_id, role, &cmd)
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
            reason,
            intervention_kind,
            params_json,
        } => {
            let cmd = match decode_director_intervention_command(
                world,
                reason,
                &intervention_kind,
                &params_json,
            ) {
                Ok(cmd) => cmd,
                Err(err) => {
                    telemetry.inc_rejected_unauthorized_cmds(1);
                    eprintln!("director intervention '{intervention_kind}' rejected: {err}");
                    direct_replies.push((
                        session_id,
                        make_command_rejected_batch(
                            world.clock().current_tick(),
                            session_id,
                            envelope.client_seq,
                            CommandRejectReason::InvalidDirectorParams,
                        ),
                    ));
                    return None;
                }
            };
            let seq = envelope
                .client_seq
                .saturating_mul(CLIENT_SEQ_EXPAND_STRIDE)
                .saturating_add(1);
            let base_tick = world.clock().current_tick();
            if base_tick == 0 && world.clock().is_paused() && envelope.target_tick == 0 {
                match world.apply_prestart_director_command(seq, session_id, cmd) {
                    Ok(_) => {
                        if let Ok(mut guard) = shared_replay.write() {
                            if let Some(buf) = guard.as_mut() {
                                let _ = buf.refresh_prestart_baseline(world);
                            }
                        }
                    }
                    Err(err) => {
                        telemetry.inc_rejected_unauthorized_cmds(1);
                        eprintln!("pre-start director intervention '{intervention_kind}' failed: {err}");
                        direct_replies.push((
                            session_id,
                            make_command_rejected_batch(
                                base_tick,
                                session_id,
                                envelope.client_seq,
                                CommandRejectReason::InvalidDirectorParams,
                            ),
                        ));
                    }
                }
            } else {
                let target_tick = if envelope.target_tick <= base_tick {
                    base_tick.saturating_add(1)
                } else {
                    envelope.target_tick
                };
                let env = KernelInputEnvelope {
                    target_tick,
                    client_seq: seq,
                    source_entity_id: session_id,
                    command: cmd,
                };
                if let Err(err) = world.submit_input(env) {
                    telemetry.inc_rejected_unauthorized_cmds(1);
                    eprintln!("director intervention '{intervention_kind}' queue error: {err}");
                    direct_replies.push((
                        session_id,
                        make_command_rejected_batch(
                            base_tick,
                            session_id,
                            envelope.client_seq,
                            CommandRejectReason::InvalidDirectorParams,
                        ),
                    ));
                }
            }
            None
        }
        DecodedWireCommand::ReplaySeek {
            enter_replay,
            target_tick,
            replay_speed,
        } => {
            if enter_replay {
                pending_lease_reqs.retain(|&(_, sid), _| sid != session_id);
                release_leases_on_disconnect(world, session_id);
            }
            if replay_tx
                .try_send(ReplayWorkerMsg::Seek {
                    session_id,
                    enter_replay,
                    target_tick,
                    replay_speed,
                })
                .is_err()
            {
                telemetry.inc_rejected_unauthorized_cmds(1);
                direct_replies.push((
                    session_id,
                    pb::ServerEnvelope {
                        payload: Some(pb::server_envelope::Payload::ReplayStatus(
                            pb::ReplayStatusAck {
                                accepted: false,
                                reject_reason: "replay worker queue busy".to_owned(),
                                in_replay_mode: in_replay_mode.load(Ordering::Acquire),
                                replay_tick: world.clock().current_tick(),
                                replay_speed: 0.0,
                                earliest_available_tick: 0,
                                latest_available_tick: world.clock().current_tick(),
                            },
                        )),
                    },
                ));
            }
            None
        }
        DecodedWireCommand::ForkSession {
            checkpoint_tick,
            new_session_name,
        } => {
            if replay_tx
                .try_send(ReplayWorkerMsg::Fork {
                    session_id,
                    checkpoint_tick,
                    new_session_name: new_session_name.clone(),
                })
                .is_err()
            {
                telemetry.inc_rejected_unauthorized_cmds(1);
                direct_replies.push((
                    session_id,
                    pb::ServerEnvelope {
                        payload: Some(pb::server_envelope::Payload::ForkAck(
                            pb::ForkSessionAck {
                                accepted: false,
                                reject_reason: "replay worker queue busy".to_owned(),
                                session_name: new_session_name,
                                forked_tick: checkpoint_tick,
                                quic_addr: String::new(),
                                cert_sha256: String::new(),
                                state_hash: Vec::new(),
                            },
                        )),
                    },
                ));
            }
            None
        }
    }
}

/// Decode and validate a wire `DirectorInterventionCmd` into its canonical `Stage 1` [`KernelCommand`]
/// (`SCENARIO_AND_DIRECTOR_OPS.md §三`: strict `deny_unknown_fields`, zero side-door ECS mutation).
fn decode_director_intervention_command(
    world: &SimWorld,
    reason: String,
    intervention_kind: &str,
    params_json: &[u8],
) -> Result<KernelCommand, SessionError> {
    match intervention_kind {
        "spawn_entity" => {
            let params: SpawnEntityParams =
                serde_json::from_slice(params_json).map_err(|e| SessionError::JsonPayload {
                    context: "DirectorIntervention.spawn_entity",
                    reason: e.to_string(),
                })?;
            let hash = resolve_template_hash(world, &params)?;
            let tpl = world.catalog().get_template_by_hash(&hash).ok_or_else(|| {
                SessionError::InvalidWirePayload {
                    context: "DirectorIntervention.spawn_entity",
                    reason: format!("template_hash {hash} is not registered in catalog"),
                }
            })?;
            let initial_transform = match (tpl.components().transform().is_some(), params.pos_ecef)
            {
                (true, Some(raw_pos)) => {
                    let pos = EcefPos::try_new(raw_pos[0], raw_pos[1], raw_pos[2])?;
                    Some(TransformEcef::try_new(
                        SpaceZoneId(params.space_zone_id),
                        pos,
                        Quat::IDENTITY,
                    )?)
                }
                (true, None) => {
                    return Err(SessionError::InvalidWirePayload {
                        context: "DirectorIntervention.spawn_entity",
                        reason: "pos_ecef is required when template mounts TransformSpec"
                            .to_owned(),
                    });
                }
                (false, Some(_)) => {
                    return Err(SessionError::InvalidWirePayload {
                        context: "DirectorIntervention.spawn_entity",
                        reason: "pos_ecef must be omitted when template omits TransformSpec"
                            .to_owned(),
                    });
                }
                (false, None) => None,
            };
            if params.is_c2_anchor && tpl.components().comms().is_none() {
                return Err(SessionError::InvalidWirePayload {
                    context: "DirectorIntervention.spawn_entity",
                    reason: "is_c2_anchor=true requires CommsSpec on template".to_owned(),
                });
            }
            if params.vel_ecef.is_some() && tpl.components().kinematics().is_none() {
                return Err(SessionError::InvalidWirePayload {
                    context: "DirectorIntervention.spawn_entity",
                    reason: "vel_ecef supplied for non-kinematic template".to_owned(),
                });
            }
            Ok(KernelCommand::DirectorSpawnEntity {
                params: SpawnParams {
                    template_hash: hash,
                    faction_id: FactionId::new(params.faction_id),
                    initial_transform,
                    initial_vel_ecef: params.vel_ecef,
                    is_c2_anchor: params.is_c2_anchor,
                },
                reason,
            })
        }
        "despawn_entity" => {
            let params: DespawnEntityParams =
                serde_json::from_slice(params_json).map_err(|e| SessionError::JsonPayload {
                    context: "DirectorIntervention.despawn_entity",
                    reason: e.to_string(),
                })?;
            Ok(KernelCommand::DirectorDespawnEntity {
                target_entity_id: params.entity_id,
                reason,
            })
        }
        "set_entity_jamming" => {
            let params: SetJammingParams =
                serde_json::from_slice(params_json).map_err(|e| SessionError::JsonPayload {
                    context: "DirectorIntervention.set_entity_jamming",
                    reason: e.to_string(),
                })?;
            if !params.jamming_ratio.is_finite() || !(0.0..=1.0).contains(&params.jamming_ratio) {
                return Err(SessionError::InvalidWirePayload {
                    context: "DirectorIntervention.set_entity_jamming",
                    reason: "jamming_ratio must be finite in [0.0, 1.0]".to_owned(),
                });
            }
            Ok(KernelCommand::DirectorSetEntityJamming {
                target_entity_id: params.entity_id,
                jamming_ratio: params.jamming_ratio,
                reason,
            })
        }
        "set_subsystem_damage" => {
            let params: SetSubsystemDamageParams =
                serde_json::from_slice(params_json).map_err(|e| SessionError::JsonPayload {
                    context: "DirectorIntervention.set_subsystem_damage",
                    reason: e.to_string(),
                })?;
            let subsystem_flags = SubsystemMask::try_from_bits(params.subsystem_bits)?;
            Ok(KernelCommand::DirectorSetSubsystemDamage {
                target_entity_id: params.entity_id,
                subsystem_flags,
                reason,
            })
        }
        "set_gnss_denial_zone" => {
            let params: SetGnssDenialZoneParams =
                serde_json::from_slice(params_json).map_err(|e| SessionError::JsonPayload {
                    context: "DirectorIntervention.set_gnss_denial_zone",
                    reason: e.to_string(),
                })?;
            let center = EcefPos::try_new(
                params.center_ecef[0],
                params.center_ecef[1],
                params.center_ecef[2],
            )?;
            let area = BoundingSphereEcef::try_new(
                SpaceZoneId(params.space_zone_id),
                center,
                params.radius_m,
            )?;
            Ok(KernelCommand::SetGnssDenialZone {
                zone_id: params.zone_id,
                area,
                reason,
            })
        }
        "clear_gnss_denial_zone" => {
            let params: ClearGnssDenialZoneParams =
                serde_json::from_slice(params_json).map_err(|e| SessionError::JsonPayload {
                    context: "DirectorIntervention.clear_gnss_denial_zone",
                    reason: e.to_string(),
                })?;
            Ok(KernelCommand::ClearGnssDenialZone {
                zone_id: params.zone_id,
                reason,
            })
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
                active_leases += slots
                    .slots
                    .values()
                    .filter(|s| s.active_lease.is_some() || s.onboard_ai_lease.is_some())
                    .count() as u64;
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

/// Deterministic cleanup of any remote or onboard `ControlLease` still held by a disconnected client session.
fn release_leases_on_disconnect(world: &mut SimWorld, session_id: u64) {
    let mut held_commands = Vec::new();
    for entity_id in world.entity_ids() {
        let Some(handle) = world.ecs_handle(entity_id) else {
            continue;
        };
        if let Ok(slots) = world.ecs().get::<&ControlSlotSet>(handle) {
            for slot in slots.slots.values() {
                if let Some(lease) = slot.active_lease {
                    if lease.holder_session_id == session_id {
                        held_commands.push(our_sim_kernel::KernelCommand::ReleaseControlLease {
                            target_entity_id: entity_id,
                            slot_id: slot.slot_id.clone(),
                            lease_token: lease.lease_token,
                        });
                    }
                }
                if let Some(ob_lease) = slot.onboard_ai_lease {
                    if ob_lease.holder_session_id == session_id {
                        held_commands.push(our_sim_kernel::KernelCommand::ReleaseOnboardAiLease {
                            target_entity_id: entity_id,
                            slot_id: slot.slot_id.clone(),
                            lease_token: ob_lease.lease_token,
                        });
                    }
                }
            }
        }
    }
    let target_tick = world.clock().current_tick().saturating_add(1);
    // Ordered at `client_seq = idx` (starting at 0) so disconnect cleanups sort deterministically
    // before subsequent inbound remote commands (`client_seq >= 1` -> expanded `>= 17`).
    for (idx, command) in held_commands.into_iter().enumerate() {
        let _ = world.submit_input(KernelInputEnvelope {
            target_tick,
            client_seq: idx as u64,
            source_entity_id: session_id,
            command,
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

            // Clients currently viewing independent `ReplayTime` do not receive live world frames
            // (`AC-023`); their streams are driven exclusively by `run_replay_worker` (`is_replay_frame=true`).
            if client.in_replay_mode.load(Ordering::Acquire) {
                continue;
            }

            let viewer = ClientViewerContext {
                session_id: client.session_id,
                faction_id: client.faction_id,
                permissions: client.permissions,
                role: client.role,
                last_onboard_entity: bundle
                    .projection
                    .as_ref()
                    .and_then(|p| p.onboard_last_bound_by_session.get(&client.session_id).copied()),
            };

            let mut request_snapshot = false;
            if let (Some(ref proj), true) = (&bundle.projection, !bundle.events.is_empty()) {
                let mut pb_events = Vec::new();
                let mut min_tick = u64::MAX;
                let mut max_tick = 0u64;
                for ev in &bundle.events {
                    if (ev.min_tier as u8) <= (client.subscription.max_tier as u8)
                        && filter_fact_event_for_client(ev, viewer, proj)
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
                    !bundle.events.is_empty() || (bundle.had_ticks && proj.current_tick % 10 == 0);

                if explicit_snapshot || resync_needed || periodic_snapshot {
                    let obs_batch = build_observed_snapshot_batch_for_client(
                        proj,
                        viewer,
                        &client.subscription,
                        false,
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
                        viewer,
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
                        viewer,
                        &client.subscription,
                        false,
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

/// Push a leak-safe `ReplayTime` frame (`is_replay_frame = true` / `is_replay_stream = true`)
/// for a single client viewing `cursor`.
async fn push_replay_projection_to_client(
    client: &ClientRegistration,
    cursor: &ReplayCursor,
    events: &[FactEvent],
    earliest_tick: u64,
    latest_tick: u64,
    frame_seq: &mut u32,
    telemetry: &ServerTelemetry,
) {
    if !client.permissions.contains(PermissionMask::OBSERVATION) {
        return;
    }

    let proj = TickProjectionData::capture(cursor.world());
    let viewer = ClientViewerContext {
        session_id: client.session_id,
        faction_id: client.faction_id,
        permissions: client.permissions,
        role: client.role,
        last_onboard_entity: None,
    };
    if !events.is_empty() {
        let mut pb_events = Vec::new();
        let mut min_tick = u64::MAX;
        let mut max_tick = 0u64;
        for ev in events {
            if (ev.min_tier as u8) <= (client.subscription.max_tier as u8)
                && filter_fact_event_for_client(ev, viewer, &proj)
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
                        is_replay_stream: true,
                        events: pb_events,
                    },
                )),
            };
            let _ = client.outbox.push_stream(batch, false, telemetry).await;
        }
    }

    let obs_batch = build_observed_snapshot_batch_for_client(
        &proj,
        viewer,
        &client.subscription,
        true,
    )
    .unwrap_or(pb::ObservedSnapshotBatch {
        server_tick: proj.current_tick,
        is_replay_frame: true,
        entities: Vec::new(),
    });
    let snap_env = pb::ServerEnvelope {
        payload: Some(pb::server_envelope::Payload::SnapshotBatch(obs_batch)),
    };
    let _ = client.outbox.push_stream(snap_env, true, telemetry).await;

    if let Some(tg_batch) = build_tactical_graphics_batch_for_client(
        &proj,
        viewer,
        &client.subscription,
    ) {
        let tg_env = pb::ServerEnvelope {
            payload: Some(pb::server_envelope::Payload::TacticalGraphics(tg_batch)),
        };
        let _ = client.outbox.push_stream(tg_env, false, telemetry).await;
    }

    let frames = build_state_frames_for_client(
        &proj,
        viewer,
        &client.subscription,
        true,
        frame_seq,
    );
    for frame in frames {
        if send_state_frame_datagram(&client.conn, &frame).is_err() {
            telemetry.inc_datagram_dropped(1);
        }
    }

    let status_speed = if cursor.is_paused() {
        0.0
    } else {
        cursor.replay_speed()
    };
    let status_env = pb::ServerEnvelope {
        payload: Some(pb::server_envelope::Payload::ReplayStatus(
            pb::ReplayStatusAck {
                accepted: true,
                reject_reason: String::new(),
                in_replay_mode: true,
                replay_tick: cursor.current_tick(),
                replay_speed: status_speed,
                earliest_available_tick: earliest_tick,
                latest_available_tick: latest_tick,
            },
        )),
    };
    let _ = client.outbox.push_control(status_env).await;
}

/// Dedicated `S_REPLAY` worker driving independent `ReplayTime` cursors and online `Fork` rooms
/// completely off the `S_SIM` thread (`DYNAMIC_ARCHITECTURE.md §1, §3.4`, `AC-023`, `AC-024`).
#[allow(clippy::too_many_arguments)]
async fn run_replay_worker(
    mut replay_rx: mpsc::Receiver<ReplayWorkerMsg>,
    shared_replay: SharedReplayBuffer,
    catalog: CatalogRegistry,
    env: Arc<dyn EnvProvider>,
    base_config: ServerConfig,
    clients: Arc<RwLock<HashMap<u64, ClientRegistration>>>,
    sim_tx: mpsc::Sender<SimMessage>,
    telemetry: Arc<ServerTelemetry>,
    forked_children: Arc<Mutex<Vec<OurServer>>>,
    initial_camera: Option<(LlaCoord, f64)>,
) {
    let mut cursors: HashMap<u64, (ReplayCursor, u32)> = HashMap::new();
    let mut step_interval = tokio::time::interval(REPLAY_STEP_POLL_INTERVAL);
    step_interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    let mut last_wall = Instant::now();

    let clone_buffer = || -> Option<RollingReplayBuffer> {
        shared_replay.read().ok().and_then(|g| g.clone())
    };

    loop {
        tokio::select! {
            msg_opt = replay_rx.recv() => {
                let Some(msg) = msg_opt else {
                    break;
                };
                match msg {
                    ReplayWorkerMsg::Shutdown => break,
                    ReplayWorkerMsg::ClientDisconnected { session_id } => {
                        cursors.remove(&session_id);
                    }
                    ReplayWorkerMsg::RefreshView { session_id } => {
                        let client_opt = clients.read().await.get(&session_id).cloned();
                        let buf_opt = clone_buffer();
                        if let (Some(client), Some(buf), Some((cursor, seq))) =
                            (client_opt, buf_opt, cursors.get_mut(&session_id))
                        {
                            let _ = cursor.clamp_to_window(&buf);
                            push_replay_projection_to_client(
                                &client,
                                cursor,
                                &[],
                                buf.earliest_tick(),
                                buf.latest_tick(),
                                seq,
                                &telemetry,
                            )
                            .await;
                        }
                    }
                    ReplayWorkerMsg::Seek {
                        session_id,
                        enter_replay,
                        target_tick,
                        replay_speed,
                    } => {
                        let Some(client) = clients.read().await.get(&session_id).cloned() else {
                            cursors.remove(&session_id);
                            continue;
                        };
                        let buf_opt = clone_buffer();
                        let (earliest, latest) = buf_opt
                            .as_ref()
                            .map_or((0, 0), |b| (b.earliest_tick(), b.latest_tick()));

                        if !enter_replay {
                            cursors.remove(&session_id);
                            client.in_replay_mode.store(false, Ordering::Release);
                            let ack = pb::ServerEnvelope {
                                payload: Some(pb::server_envelope::Payload::ReplayStatus(
                                    pb::ReplayStatusAck {
                                        accepted: true,
                                        reject_reason: String::new(),
                                        in_replay_mode: false,
                                        replay_tick: latest,
                                        replay_speed: 1.0,
                                        earliest_available_tick: earliest,
                                        latest_available_tick: latest,
                                    },
                                )),
                            };
                            let _ = client.outbox.push_control(ack).await;
                            let _ = sim_tx.send(SimMessage::RequestSnapshot { session_id }).await;
                            continue;
                        }

                        let Some(buf) = buf_opt else {
                            let ack = pb::ServerEnvelope {
                                payload: Some(pb::server_envelope::Payload::ReplayStatus(
                                    pb::ReplayStatusAck {
                                        accepted: false,
                                        reject_reason: "rolling replay buffer is disabled on this server".to_owned(),
                                        in_replay_mode: client.in_replay_mode.load(Ordering::Acquire),
                                        replay_tick: 0,
                                        replay_speed: 0.0,
                                        earliest_available_tick: 0,
                                        latest_available_tick: 0,
                                    },
                                )),
                            };
                            let _ = client.outbox.push_control(ack).await;
                            continue;
                        };

                        if replay_speed > base_config.simulation.max_requested_speed {
                            let ack = pb::ServerEnvelope {
                                payload: Some(pb::server_envelope::Payload::ReplayStatus(
                                    pb::ReplayStatusAck {
                                        accepted: false,
                                        reject_reason: format!(
                                            "replay_speed {replay_speed} exceeds server max_requested_speed {}",
                                            base_config.simulation.max_requested_speed
                                        ),
                                        in_replay_mode: client.in_replay_mode.load(Ordering::Acquire),
                                        replay_tick: cursors
                                            .get(&session_id)
                                            .map_or(latest, |(c, _)| c.current_tick()),
                                        replay_speed: 0.0,
                                        earliest_available_tick: earliest,
                                        latest_available_tick: latest,
                                    },
                                )),
                            };
                            let _ = client.outbox.push_control(ack).await;
                            continue;
                        }

                        let paused = replay_speed == 0.0;
                        let seek_res = match cursors.get_mut(&session_id) {
                            Some((cursor, _)) => cursor
                                .set_replay_speed(replay_speed)
                                .and_then(|()| cursor.seek_to_tick(&buf, target_tick)),
                            None => ReplayCursor::open_at(
                                &buf,
                                target_tick,
                                catalog.clone(),
                                Arc::clone(&env),
                                replay_speed,
                                paused,
                            )
                            .map(|c| {
                                cursors.insert(session_id, (c, 1));
                            }),
                        };

                        match seek_res {
                            Ok(()) => {
                                client.in_replay_mode.store(true, Ordering::Release);
                                if let Some((cursor, seq)) = cursors.get_mut(&session_id) {
                                    let tick_events = buf
                                        .events_at(target_tick)
                                        .map(|s| s.to_vec())
                                        .unwrap_or_default();
                                    push_replay_projection_to_client(
                                        &client,
                                        cursor,
                                        &tick_events,
                                        earliest,
                                        latest,
                                        seq,
                                        &telemetry,
                                    )
                                    .await;
                                }
                            }
                            Err(err) => {
                                let ack = pb::ServerEnvelope {
                                    payload: Some(pb::server_envelope::Payload::ReplayStatus(
                                        pb::ReplayStatusAck {
                                            accepted: false,
                                            reject_reason: err.to_string(),
                                            in_replay_mode: client
                                                .in_replay_mode
                                                .load(Ordering::Acquire),
                                            replay_tick: cursors
                                                .get(&session_id)
                                                .map_or(latest, |(c, _)| c.current_tick()),
                                            replay_speed: 0.0,
                                            earliest_available_tick: earliest,
                                            latest_available_tick: latest,
                                        },
                                    )),
                                };
                                let _ = client.outbox.push_control(ack).await;
                            }
                        }
                    }
                    ReplayWorkerMsg::Fork {
                        session_id,
                        checkpoint_tick,
                        new_session_name,
                    } => {
                        let Some(client) = clients.read().await.get(&session_id).cloned() else {
                            continue;
                        };
                        let session_label = if new_session_name.trim().is_empty() {
                            format!("fork-t{checkpoint_tick}")
                        } else {
                            new_session_name.trim().to_owned()
                        };

                        if forked_children.lock().await.len() >= MAX_FORKED_SESSIONS {
                            let ack = pb::ServerEnvelope {
                                payload: Some(pb::server_envelope::Payload::ForkAck(
                                    pb::ForkSessionAck {
                                        accepted: false,
                                        reject_reason: format!(
                                            "maximum forked sessions ({MAX_FORKED_SESSIONS}) reached"
                                        ),
                                        session_name: session_label,
                                        forked_tick: checkpoint_tick,
                                        quic_addr: String::new(),
                                        cert_sha256: String::new(),
                                        state_hash: Vec::new(),
                                    },
                                )),
                            };
                            let _ = client.outbox.push_control(ack).await;
                            continue;
                        }

                        let Some(buf) = clone_buffer() else {
                            let ack = pb::ServerEnvelope {
                                payload: Some(pb::server_envelope::Payload::ForkAck(
                                    pb::ForkSessionAck {
                                        accepted: false,
                                        reject_reason: "rolling replay buffer is disabled on this server".to_owned(),
                                        session_name: session_label,
                                        forked_tick: checkpoint_tick,
                                        quic_addr: String::new(),
                                        cert_sha256: String::new(),
                                        state_hash: Vec::new(),
                                    },
                                )),
                            };
                            let _ = client.outbox.push_control(ack).await;
                            continue;
                        };

                        let fork_world_res = buf.fork_world_at(
                            checkpoint_tick,
                            catalog.clone(),
                            Arc::clone(&env),
                            1.0,
                            true,
                        );
                        let forked_world = match fork_world_res {
                            Ok(w) => w,
                            Err(err) => {
                                let ack = pb::ServerEnvelope {
                                    payload: Some(pb::server_envelope::Payload::ForkAck(
                                        pb::ForkSessionAck {
                                            accepted: false,
                                            reject_reason: err.to_string(),
                                            session_name: session_label,
                                            forked_tick: checkpoint_tick,
                                            quic_addr: String::new(),
                                            cert_sha256: String::new(),
                                            state_hash: Vec::new(),
                                        },
                                    )),
                                };
                                let _ = client.outbox.push_control(ack).await;
                                continue;
                            }
                        };

                        let state_hash = match forked_world.compute_state_hash() {
                            Ok(h) => h.as_bytes().to_vec(),
                            Err(err) => {
                                let ack = pb::ServerEnvelope {
                                    payload: Some(pb::server_envelope::Payload::ForkAck(
                                        pb::ForkSessionAck {
                                            accepted: false,
                                            reject_reason: err.to_string(),
                                            session_name: session_label,
                                            forked_tick: checkpoint_tick,
                                            quic_addr: String::new(),
                                            cert_sha256: String::new(),
                                            state_hash: Vec::new(),
                                        },
                                    )),
                                };
                                let _ = client.outbox.push_control(ack).await;
                                continue;
                            }
                        };

                        let mut child_cfg = base_config.clone();
                        child_cfg.network.bind_addr =
                            SocketAddr::new(base_config.network.bind_addr.ip(), 0);
                        child_cfg.network.ephemeral_self_signed = true;
                        child_cfg.network.tls_cert_path = None;
                        child_cfg.network.tls_key_path = None;
                        child_cfg.observability.metrics_listen_addr =
                            SocketAddr::new(base_config.observability.metrics_listen_addr.ip(), 0);
                        child_cfg.simulation.default_pause_on_start = true;

                        match spawn_forked_server_boxed(child_cfg, forked_world, initial_camera)
                            .await
                        {
                            Ok(child_server) => {
                                let ready = child_server.ready_info().clone();
                                forked_children.lock().await.push(child_server);
                                let ack = pb::ServerEnvelope {
                                    payload: Some(pb::server_envelope::Payload::ForkAck(
                                        pb::ForkSessionAck {
                                            accepted: true,
                                            reject_reason: String::new(),
                                            session_name: session_label,
                                            forked_tick: checkpoint_tick,
                                            quic_addr: ready.quic_addr.to_string(),
                                            cert_sha256: ready.cert_sha256,
                                            state_hash,
                                        },
                                    )),
                                };
                                let _ = client.outbox.push_control(ack).await;
                            }
                            Err(err) => {
                                let ack = pb::ServerEnvelope {
                                    payload: Some(pb::server_envelope::Payload::ForkAck(
                                        pb::ForkSessionAck {
                                            accepted: false,
                                            reject_reason: err.to_string(),
                                            session_name: session_label,
                                            forked_tick: checkpoint_tick,
                                            quic_addr: String::new(),
                                            cert_sha256: String::new(),
                                            state_hash: Vec::new(),
                                        },
                                    )),
                                };
                                let _ = client.outbox.push_control(ack).await;
                            }
                        }
                    }
                }
            }
            _ = step_interval.tick() => {
                let now = Instant::now();
                let wall_dt_ns = now.saturating_duration_since(last_wall).as_nanos() as u64;
                last_wall = now;

                if cursors.is_empty() {
                    continue;
                }
                let Some(buf) = clone_buffer() else {
                    continue;
                };
                let earliest = buf.earliest_tick();
                let latest = buf.latest_tick();

                let active_sids: Vec<u64> = cursors.keys().copied().collect();
                for sid in active_sids {
                    let Some(client) = clients.read().await.get(&sid).cloned() else {
                        cursors.remove(&sid);
                        continue;
                    };
                    let Some((cursor, seq)) = cursors.get_mut(&sid) else {
                        continue;
                    };
                    let clamped = cursor.clamp_to_window(&buf).unwrap_or(false);
                    match cursor.step_wall_frame(&buf, wall_dt_ns, MAX_TICKS_PER_FRAME) {
                        Ok(reps) if !reps.is_empty() || clamped => {
                            let mut all_events = Vec::new();
                            for r in reps {
                                all_events.extend(r.events);
                            }
                            push_replay_projection_to_client(
                                &client,
                                cursor,
                                &all_events,
                                earliest,
                                latest,
                                seq,
                                &telemetry,
                            )
                            .await;
                        }
                        _ => {}
                    }
                }
            }
        }
    }
}

fn spawn_forked_server_boxed(
    config: ServerConfig,
    world: SimWorld,
    initial_camera: Option<(LlaCoord, f64)>,
) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<OurServer, SessionError>> + Send>> {
    Box::pin(OurServer::start_from_world_with_camera(
        config,
        world,
        initial_camera,
    ))
}
