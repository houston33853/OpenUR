//! Asynchronous QUIC dual-channel session bridge (`DebugSessionBridge`, `ROADMAP.md §1.3c`,
//! Step `1.3c.2`).
//!
//! Connects to `our-server` strictly via the Single Canonical Entry (`OurClient` + optional
//! `EmbeddedServerHandle` for `--local-mode`), continuously pumps `ServerEnvelope` & `StateFrame`
//! updates into `Arc<RwLock<SandboxViewState>>` even while local `PresentationTime` is frozen,
//! and submits `CommandEnvelope` / `SubscriptionUpdate` requests asynchronously with monotonic `client_seq`.

use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, RwLock};
use std::thread::{self, JoinHandle};

use std::time::Duration;

use our_session_net::transport::{recv_state_frame_datagram, write_proto_frame};
use our_session_net::wire::{pb, PermissionMask, PROTOCOL_VERSION};
use our_session_net::{EmbeddedServerHandle, OurClient, SessionError};
use our_spatial::LlaCoord;
use tokio::sync::mpsc;

use crate::state::SandboxViewState;

const OUTBOUND_QUEUE_CAPACITY: usize = 256;

/// Fail-Fast errors in the 2D debugging client session bridge.
#[derive(Debug, thiserror::Error)]
pub enum DebugError {
    #[error("session-net error: {0}")]
    Session(#[from] SessionError),

    #[error("spatial error: {0}")]
    Spatial(#[from] our_spatial::SpatialError),

    #[error("JSON serialization error: {0}")]
    Json(#[from] serde_json::Error),

    #[error("I/O error in `{context}`: {source}")]
    Io {
        context: &'static str,
        #[source]
        source: std::io::Error,
    },

    #[error("session channel closed")]
    ChannelClosed,

    #[error("invalid configuration or CLI argument: {reason}")]
    InvalidArg { reason: String },
}

/// How `our-debug-2d` attaches to its authoritative `our-server` room.
#[derive(Debug, Clone)]
pub enum ConnectMode {
    /// Auto-launch a local headless `our-server --local-mode` child process over loopback QUIC.
    LocalAutoLaunch {
        server_bin: PathBuf,
        scenario_path: Option<PathBuf>,
        client_id: String,
    },
    /// Connect to a running room verified by certificate SHA-256 hex fingerprint.
    RemotePinned {
        server_addr: SocketAddr,
        server_name: String,
        cert_sha256_hex: String,
        auth_token: String,
        client_id: String,
    },
    /// Connect to a dedicated TLS room verified by CA/self-signed PEM certificate.
    RemoteCa {
        server_addr: SocketAddr,
        server_name: String,
        ca_pem_path: PathBuf,
        auth_token: String,
        client_id: String,
    },
}

/// Immutable room identity metadata negotiated during `ClientHello <-> ServerWelcome`.
#[derive(Debug, Clone)]
pub struct SessionMeta {
    pub session_id: u64,
    pub faction_id: u32,
    pub permissions: PermissionMask,
    pub fixed_dt_ms: u64,
    pub server_addr: SocketAddr,
    pub client_id: String,
    pub auth_token: String,
}

enum OutboundReq {
    Command(pb::CommandEnvelope),
    Subscription(pb::SubscriptionUpdate),
    Shutdown,
}

/// Headless QUIC bridge driving `SandboxViewState` in the background (`Send + Sync`).
pub struct DebugSessionBridge {
    meta: SessionMeta,
    state: Arc<RwLock<SandboxViewState>>,
    tx: mpsc::Sender<OutboundReq>,
    next_seq: Arc<AtomicU64>,
    alive: Arc<AtomicBool>,
    _embedded: Option<EmbeddedServerHandle>,
    worker_task: Option<tokio::task::JoinHandle<()>>,
    runtime_shutdown: Option<tokio::sync::oneshot::Sender<()>>,
    runtime_thread: Option<JoinHandle<()>>,
}

impl DebugSessionBridge {
    /// Connect asynchronously on an active Tokio runtime (headless tests & async callers).
    pub async fn connect(
        mode: ConnectMode,
        initial_anchor_lla: LlaCoord,
        initial_half_extent_m: f64,
    ) -> Result<Self, DebugError> {
        let (embedded, mut client, server_addr, meta_client_id, meta_auth_token) = match mode {
            ConnectMode::LocalAutoLaunch {
                server_bin,
                scenario_path,
                client_id,
            } => {
                if !server_bin.is_file() {
                    return Err(DebugError::InvalidArg {
                        reason: format!(
                            "our-server binary not found at {}; build it with `cargo build -p our-session-net --bin our-server`",
                            server_bin.display()
                        ),
                    });
                }
                let handle = EmbeddedServerHandle::spawn_local(
                    &server_bin,
                    scenario_path.as_deref(),
                )
                .await?;
                let ready = handle.ready_info().clone();
                let client = OurClient::connect_pinned(
                    ready.quic_addr,
                    "localhost",
                    &ready.cert_sha256,
                    pb::ClientHello {
                        protocol_version: PROTOCOL_VERSION,
                        client_id: client_id.clone(),
                        auth_token: String::new(),
                        is_agent_client: false,
                        agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
                    },
                )
                .await?;
                (Some(handle), client, ready.quic_addr, client_id, String::new())
            }
            ConnectMode::RemotePinned {
                server_addr,
                server_name,
                cert_sha256_hex,
                auth_token,
                client_id,
            } => {
                let client = OurClient::connect_pinned(
                    server_addr,
                    &server_name,
                    &cert_sha256_hex,
                    pb::ClientHello {
                        protocol_version: PROTOCOL_VERSION,
                        client_id: client_id.clone(),
                        auth_token: auth_token.clone(),
                        is_agent_client: false,
                        agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
                    },
                )
                .await?;
                (None, client, server_addr, client_id, auth_token)
            }
            ConnectMode::RemoteCa {
                server_addr,
                server_name,
                ca_pem_path,
                auth_token,
                client_id,
            } => {
                let client = OurClient::connect_with_ca(
                    server_addr,
                    &server_name,
                    &ca_pem_path,
                    pb::ClientHello {
                        protocol_version: PROTOCOL_VERSION,
                        client_id: client_id.clone(),
                        auth_token: auth_token.clone(),
                        is_agent_client: false,
                        agent_role: pb::ActiveControlMode::ControlModeUnspecified as i32,
                    },
                )
                .await?;
                (None, client, server_addr, client_id, auth_token)
            }
        };

        let welcome = client.welcome().clone();
        let permissions = PermissionMask::try_from_bits(welcome.permission_mask)?;
        let meta = SessionMeta {
            session_id: welcome.assigned_session_id,
            faction_id: welcome.faction_id,
            permissions,
            fixed_dt_ms: welcome.fixed_dt_ms,
            server_addr,
            client_id: meta_client_id,
            auth_token: meta_auth_token,
        };

        let mut view_state = SandboxViewState::new(initial_anchor_lla, initial_half_extent_m);
        view_state.apply_welcome(&welcome);
        let initial_sub = view_state.current_subscription();
        let state = Arc::new(RwLock::new(view_state));

        // Synchronize initial subscription view immediately upon join.
        client.send_subscription(initial_sub).await?;

        let (tx, rx) = mpsc::channel::<OutboundReq>(OUTBOUND_QUEUE_CAPACITY);
        let alive = Arc::new(AtomicBool::new(true));
        let next_seq = Arc::new(AtomicU64::new(1));
        let worker_task = tokio::spawn(run_client_pump(
            client,
            rx,
            Arc::clone(&state),
            Arc::clone(&next_seq),
            Arc::clone(&alive),
        ));

        Ok(Self {
            meta,
            state,
            tx,
            next_seq,
            alive,
            _embedded: embedded,
            worker_task: Some(worker_task),
            runtime_shutdown: None,
            runtime_thread: None,
        })
    }

    /// Blocking convenience launcher creating an isolated Tokio runtime thread for synchronous UIs
    /// such as `eframe::App`.
    pub fn connect_blocking(
        mode: ConnectMode,
        initial_anchor_lla: LlaCoord,
        initial_half_extent_m: f64,
    ) -> Result<Self, DebugError> {
        let (init_tx, init_rx) = std::sync::mpsc::channel::<Result<Self, DebugError>>();
        let (shut_tx, shut_rx) = tokio::sync::oneshot::channel::<()>();

        let thread_handle = thread::Builder::new()
            .name("our-debug-2d-net".to_owned())
            .spawn(move || {
                let rt = match tokio::runtime::Builder::new_multi_thread()
                    .enable_all()
                    .worker_threads(2)
                    .build()
                {
                    Ok(rt) => rt,
                    Err(source) => {
                        let _ = init_tx.send(Err(DebugError::Io {
                            context: "tokio runtime build",
                            source,
                        }));
                        return;
                    }
                };
                rt.block_on(async move {
                    let res =
                        Self::connect(mode, initial_anchor_lla, initial_half_extent_m).await;
                    match res {
                        Ok(mut bridge) => {
                            let worker = bridge.worker_task.take();
                            let _ = init_tx.send(Ok(bridge));
                            // Wait cleanly for shutdown signal, then await worker pump exit so QUIC close flushes.
                            let _ = shut_rx.await;
                            if let Some(w) = worker {
                                let _ = tokio::time::timeout(Duration::from_millis(250), w).await;
                            }
                        }
                        Err(err) => {
                            let _ = init_tx.send(Err(err));
                        }
                    }
                });
            })
            .map_err(|source| DebugError::Io {
                context: "spawn our-debug-2d-net thread",
                source,
            })?;

        let mut bridge = init_rx.recv().map_err(|_| DebugError::ChannelClosed)??;
        bridge.runtime_shutdown = Some(shut_tx);
        bridge.runtime_thread = Some(thread_handle);
        Ok(bridge)
    }

    #[inline]
    pub fn meta(&self) -> &SessionMeta {
        &self.meta
    }

    #[inline]
    pub fn state(&self) -> &Arc<RwLock<SandboxViewState>> {
        &self.state
    }

    #[inline]
    pub fn is_alive(&self) -> bool {
        self.alive.load(Ordering::Relaxed)
    }

    pub fn send_subscription(&self, sub: pb::SubscriptionUpdate) -> Result<(), DebugError> {
        self.tx
            .try_send(OutboundReq::Subscription(sub))
            .map_err(|_| DebugError::ChannelClosed)
    }

    pub fn sync_subscription_from_state(&self) -> Result<(), DebugError> {
        let sub = self
            .state
            .read()
            .expect("SandboxViewState lock poisoned")
            .current_subscription();
        self.send_subscription(sub)
    }

    pub fn send_command(&self, payload: pb::command_envelope::Payload) -> Result<u64, DebugError> {
        let client_seq = self.next_seq.fetch_add(1, Ordering::Relaxed);
        let env = pb::CommandEnvelope {
            client_seq,
            target_tick: 0,
            payload: Some(payload),
        };
        self.tx
            .try_send(OutboundReq::Command(env))
            .map_err(|_| DebugError::ChannelClosed)?;
        Ok(client_seq)
    }

    pub fn set_time_scale(&self, pause: bool, requested_speed: f32) -> Result<u64, DebugError> {
        self.send_command(pb::command_envelope::Payload::SetTimeScale(
            pb::SetTimeScaleCmd {
                pause,
                requested_speed,
            },
        ))
    }

    pub fn acquire_lease(&self, entity_id: u64, slot_id: &str) -> Result<u64, DebugError> {
        self.send_command(pb::command_envelope::Payload::AcquireLease(
            pb::AcquireLeaseReq {
                entity_id,
                slot_id: slot_id.to_owned(),
            },
        ))
    }

    pub fn release_lease(
        &self,
        entity_id: u64,
        slot_id: &str,
        lease_token: u64,
    ) -> Result<u64, DebugError> {
        self.send_command(pb::command_envelope::Payload::ReleaseLease(
            pb::ReleaseLeaseReq {
                entity_id,
                slot_id: slot_id.to_owned(),
                lease_token,
            },
        ))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn send_control_input(
        &self,
        entity_id: u64,
        slot_id: &str,
        lease_token: u64,
        desired_throttle: f32,
        desired_yaw_rate: f32,
        desired_pitch_or_climb: f32,
    ) -> Result<u64, DebugError> {
        self.send_command(pb::command_envelope::Payload::ControlInput(
            pb::ControlInput {
                entity_id,
                slot_id: slot_id.to_owned(),
                lease_token,
                desired_throttle,
                desired_yaw_rate,
                desired_pitch_or_climb,
                gimbal_yaw: 0.0,
                gimbal_pitch: 0.0,
                trigger_effector_mask: 0,
                requested_posture: pb::PostureState::PostureUnspecified as i32,
            },
        ))
    }

    pub fn set_emcon(&self, entity_id: u64, level: pb::EmconLevel) -> Result<u64, DebugError> {
        self.send_command(pb::command_envelope::Payload::SetEmcon(
            pb::SetEmconLevelCmd {
                entity_id,
                emcon_level: level as i32,
            },
        ))
    }

    pub fn set_posture(&self, entity_id: u64, posture: pb::PostureState) -> Result<u64, DebugError> {
        self.send_command(pb::command_envelope::Payload::SetPosture(
            pb::SetPostureCmd {
                entity_id,
                posture: posture as i32,
            },
        ))
    }

    pub fn mission_task_waypoints(
        &self,
        entity_ids: Vec<u64>,
        verb: pb::TaskVerb,
        waypoints_ecef: Vec<[f64; 3]>,
        zone_radius_m: f64,
        target_speed_mps: f32,
    ) -> Result<u64, DebugError> {
        let waypoints_pb = waypoints_ecef
            .into_iter()
            .map(|[x, y, z]| pb::Vec3F64 { x, y, z })
            .collect();
        self.send_command(pb::command_envelope::Payload::MissionTask(
            pb::MissionTaskCmd {
                entity_ids,
                org_ids: Vec::new(),
                task_verb: verb as i32,
                target_posture: pb::PostureState::PostureUnspecified as i32,
                waypoints_ecef: waypoints_pb,
                zone_radius_m,
                target_speed_mps,
                roe_policy: 0,
                target_track_or_entity_id: 0,
            },
        ))
    }

    pub fn trigger_effector_track(
        &self,
        entity_id: u64,
        slot_id: &str,
        track_id: u64,
    ) -> Result<u64, DebugError> {
        self.send_command(pb::command_envelope::Payload::TriggerEffector(
            pb::TriggerEffectorCmd {
                entity_id,
                slot_id: slot_id.to_owned(),
                aim: Some(pb::trigger_effector_cmd::Aim::TrackId(track_id)),
            },
        ))
    }

    pub fn set_jamming_director(&self, entity_id: u64, jamming_ratio: f32) -> Result<u64, DebugError> {
        let params_json = serde_json::to_vec(&serde_json::json!({
            "entity_id": entity_id,
            "jamming_ratio": jamming_ratio,
        }))?;
        self.send_command(pb::command_envelope::Payload::DirectorCmd(
            pb::DirectorInterventionCmd {
                reason: "our-debug-2d director jamming".to_owned(),
                intervention_kind: "set_entity_jamming".to_owned(),
                params_json,
            },
        ))
    }

    pub fn spawn_entity_director(
        &self,
        logical_id: &str,
        faction_id: u32,
        pos_ecef: [f64; 3],
        is_c2_anchor: bool,
    ) -> Result<u64, DebugError> {
        self.spawn_entity_director_version(logical_id, None, faction_id, pos_ecef, is_c2_anchor)
    }

    pub fn spawn_entity_director_version(
        &self,
        logical_id: &str,
        version: Option<u32>,
        faction_id: u32,
        pos_ecef: [f64; 3],
        is_c2_anchor: bool,
    ) -> Result<u64, DebugError> {
        let params_json = serde_json::to_vec(&serde_json::json!({
            "logical_id": logical_id,
            "version": version,
            "faction_id": faction_id,
            "pos_ecef": pos_ecef,
            "is_c2_anchor": is_c2_anchor,
        }))?;
        self.send_command(pb::command_envelope::Payload::DirectorCmd(
            pb::DirectorInterventionCmd {
                reason: "our-debug-2d spawn".to_owned(),
                intervention_kind: "spawn_entity".to_owned(),
                params_json,
            },
        ))
    }

    /// Enter, scrub, change speed (`0.0` = paused scrub), or Catch-up (`enter_replay = false`)
    /// on this session's independent `ReplayTime` stream (`1.4a.2`, `AC-023`).
    pub fn replay_seek(
        &self,
        enter_replay: bool,
        target_tick: u64,
        replay_speed: f32,
    ) -> Result<u64, DebugError> {
        self.send_command(pb::command_envelope::Payload::ReplaySeek(
            pb::ReplaySeekReq {
                enter_replay,
                target_tick,
                replay_speed,
            },
        ))
    }

    /// Request online spawning of an isolated `Fork` room server at `checkpoint_tick` (`1.4a.2`, `AC-024`).
    pub fn fork_session(
        &self,
        checkpoint_tick: u64,
        new_session_name: &str,
    ) -> Result<u64, DebugError> {
        self.send_command(pb::command_envelope::Payload::ForkSession(
            pb::ForkSessionReq {
                checkpoint_tick,
                new_session_name: new_session_name.to_owned(),
            },
        ))
    }

    /// Transfer ownership of an auto-launched local `our-server` process across a Fork room switch
    /// so dropping the parent client connection does not kill the OS child process hosting the fork.
    pub fn take_embedded_server(&mut self) -> Option<EmbeddedServerHandle> {
        self._embedded.take()
    }

    pub fn attach_embedded_server(&mut self, handle: EmbeddedServerHandle) {
        self._embedded = Some(handle);
    }

    pub fn shutdown(&mut self) {
        self.alive.store(false, Ordering::Release);
        let _ = self.tx.try_send(OutboundReq::Shutdown);
        if let Some(shut_tx) = self.runtime_shutdown.take() {
            let _ = shut_tx.send(());
            if let Some(th) = self.runtime_thread.take() {
                let _ = th.join();
            }
        } else if let Some(task) = self.worker_task.take() {
            task.abort();
        }
    }
}

impl Drop for DebugSessionBridge {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// Locate sibling `our-server` executable alongside current binary (Fail-Fast if absent).
pub fn resolve_sibling_server_bin(explicit: Option<&Path>) -> Result<PathBuf, DebugError> {
    if let Some(p) = explicit {
        return Ok(p.to_path_buf());
    }
    let exe = std::env::current_exe().map_err(|source| DebugError::Io {
        context: "std::env::current_exe",
        source,
    })?;
    let exe_name = if cfg!(windows) {
        "our-server.exe"
    } else {
        "our-server"
    };
    let dir = exe.parent().ok_or_else(|| DebugError::InvalidArg {
        reason: "cannot resolve parent directory of current executable".to_owned(),
    })?;
    Ok(dir.join(exe_name))
}

async fn run_client_pump(
    client: OurClient,
    mut rx: mpsc::Receiver<OutboundReq>,
    state: Arc<RwLock<SandboxViewState>>,
    next_seq: Arc<AtomicU64>,
    alive: Arc<AtomicBool>,
) {
    let (endpoint, conn, mut send, mut recv, mut frame_reader, _) = client.into_parts();
    let mut hb_interval = tokio::time::interval(Duration::from_millis(500));
    hb_interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

    loop {
        tokio::select! {
            outbound = rx.recv() => {
                match outbound {
                    Some(OutboundReq::Command(cmd)) => {
                        let env = pb::ClientEnvelope {
                            payload: Some(pb::client_envelope::Payload::Command(cmd)),
                        };
                        if write_proto_frame(&mut send, &env).await.is_err() {
                            break;
                        }
                    }
                    Some(OutboundReq::Subscription(sub)) => {
                        let env = pb::ClientEnvelope {
                            payload: Some(pb::client_envelope::Payload::Subscription(sub)),
                        };
                        if write_proto_frame(&mut send, &env).await.is_err() {
                            break;
                        }
                    }
                    Some(OutboundReq::Shutdown) | None => {
                        conn.close(0u32.into(), b"client disconnect");
                        endpoint.close(0u32.into(), b"client disconnect");
                        alive.store(false, Ordering::Release);
                        return;
                    }
                }
            }
            _ = hb_interval.tick() => {
                let active_leases: Vec<((u64, String), u64)> = state
                    .read()
                    .map(|g| {
                        if g.is_in_replay_mode() {
                            Vec::new()
                        } else {
                            g.live.active_leases.iter().map(|(k, v)| (k.clone(), *v)).collect()
                        }
                    })
                    .unwrap_or_default();
                for ((entity_id, slot_id), lease_token) in active_leases {
                    let seq = next_seq.fetch_add(1, Ordering::Relaxed);
                    let hb = pb::ClientEnvelope {
                        payload: Some(pb::client_envelope::Payload::Command(pb::CommandEnvelope {
                            client_seq: seq,
                            target_tick: 0,
                            payload: Some(pb::command_envelope::Payload::LeaseHeartbeat(
                                pb::LeaseHeartbeatReq {
                                    entity_id,
                                    slot_id,
                                    lease_token,
                                },
                            )),
                        })),
                    };
                    if write_proto_frame(&mut send, &hb).await.is_err() {
                        conn.close(0u32.into(), b"heartbeat write failed");
                        endpoint.close(0u32.into(), b"heartbeat write failed");
                        alive.store(false, Ordering::Release);
                        return;
                    }
                }
            }
            stream_msg = frame_reader.read_frame::<pb::ServerEnvelope>(&mut recv) => {
                match stream_msg {
                    Ok(Some(env)) => {
                        if let Ok(mut guard) = state.write() {
                            guard.apply_server_envelope(env);
                        }
                    }
                    Ok(None) | Err(_) => break,
                }
            }
            dgram_res = recv_state_frame_datagram(&conn) => {
                match dgram_res {
                    Ok(frame) => {
                        if let Ok(mut guard) = state.write() {
                            guard.apply_state_frame(frame);
                        }
                    }
                    Err(_) => break,
                }
            }
        }
    }
    conn.close(0u32.into(), b"client pump exit");
    endpoint.close(0u32.into(), b"client pump exit");
    alive.store(false, Ordering::Release);
}
