//! Non-blocking dual-channel QUIC `AgentSession` (`S_AGENT_RX` / `S_AGENT_TX`) and
//! policy-coupled liveness loop (`REQUIREMENTS.md §5.1–§5.2`, `ROADMAP.md §1.4b.1`).

use std::collections::BTreeMap;
use std::future::Future;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex as StdMutex, RwLock as StdRwLock};
use std::time::{Duration, Instant};

use tokio::sync::{mpsc, oneshot, watch};
use tokio::task::JoinHandle;
use tokio::time::timeout;

use our_schema::{EmconLevel, Identifier, PostureState};
use our_session_net::transport::{recv_state_frame_datagram, write_proto_frame};
use our_session_net::wire::{
    bounding_sphere_to_pb, emcon_to_pb, pb, posture_to_pb, sync_tier_to_pb, vec3_from_ecef,
    PROTOCOL_VERSION,
};
use our_session_net::OurClient;
use our_sim_kernel::{ActiveControlMode, EffectAimTarget, SyncTier};
use our_spatial::{BoundingSphereEcef, EntityId};

use crate::types::{
    AgentConnectConfig, AgentRole, AgentTlsVerification, ObservationSnapshot, PolicyDecision,
    SlotBinding, SlotControlAction, SlotLeaseStatus,
};
use crate::AgentSdkError;

const AGENT_OUTBOUND_QUEUE_CAPACITY: usize = 128;
const LEASE_ACK_TIMEOUT: Duration = Duration::from_secs(5);

type PendingLeaseMap =
    Arc<StdMutex<BTreeMap<(EntityId, String), oneshot::Sender<pb::ControlLeaseAck>>>>;

/// Async external policy agent session connected to an authoritative `our-server` room.
pub struct AgentSession {
    role: AgentRole,
    welcome: pb::ServerWelcome,
    heartbeat_interval: Duration,
    obs_state: Arc<StdRwLock<ObservationSnapshot>>,
    tick_rx: watch::Receiver<u64>,
    out_tx: mpsc::Sender<pb::ClientEnvelope>,
    next_seq: AtomicU64,
    pending_leases: PendingLeaseMap,
    closed_flag: Arc<AtomicBool>,
    endpoint: quinn::Endpoint,
    conn: quinn::Connection,
    rx_task: Option<JoinHandle<()>>,
    tx_task: Option<JoinHandle<()>>,
}

impl AgentSession {
    /// Connect and authenticate an external policy agent (`OnboardAi` or `SimulatedOperatorAi`),
    /// subscribe to the configured `SyncTier`, and spawn non-blocking QUIC stream/datagram workers.
    pub async fn connect(config: AgentConnectConfig) -> Result<Self, AgentSdkError> {
        config.validate()?;

        let hello = pb::ClientHello {
            protocol_version: PROTOCOL_VERSION,
            client_id: config.client_id.clone(),
            auth_token: config.auth_token.clone(),
            is_agent_client: true,
            agent_role: config.role.to_wire_pb() as i32,
        };

        let client = match &config.tls {
            AgentTlsVerification::PinnedSha256(hex) => {
                OurClient::connect_pinned(config.server_addr, &config.server_name, hex, hello)
                    .await?
            }
            AgentTlsVerification::CaPemPath(ca_path) => {
                OurClient::connect_with_ca(config.server_addr, &config.server_name, ca_path, hello)
                    .await?
            }
        };

        let (endpoint, conn, mut send, mut recv, mut frame_reader, welcome) = client.into_parts();
        let initial_obs = ObservationSnapshot::from_welcome(&welcome);
        let initial_tick = initial_obs.server_tick;
        let obs_state = Arc::new(StdRwLock::new(initial_obs));
        let (tick_tx, tick_rx) = watch::channel(initial_tick);
        let (out_tx, mut out_rx) =
            mpsc::channel::<pb::ClientEnvelope>(AGENT_OUTBOUND_QUEUE_CAPACITY);
        let pending_leases: PendingLeaseMap = Arc::new(StdMutex::new(BTreeMap::new()));
        let closed_flag = Arc::new(AtomicBool::new(false));

        let tx_closed = Arc::clone(&closed_flag);
        let tx_task = tokio::spawn(async move {
            while let Some(msg) = out_rx.recv().await {
                if write_proto_frame(&mut send, &msg).await.is_err() {
                    break;
                }
            }
            tx_closed.store(true, Ordering::Release);
        });

        let rx_obs = Arc::clone(&obs_state);
        let rx_pending = Arc::clone(&pending_leases);
        let rx_closed = Arc::clone(&closed_flag);
        let rx_conn = conn.clone();
        let rx_task = tokio::spawn(async move {
            loop {
                tokio::select! {
                    biased;
                    stream_res = frame_reader.read_frame::<pb::ServerEnvelope>(&mut recv) => {
                        match stream_res {
                            Ok(Some(env)) => {
                                handle_inbound_envelope(env, &rx_obs, &rx_pending, &tick_tx);
                            }
                            Ok(None) | Err(_) => break,
                        }
                    }
                    dgram_res = recv_state_frame_datagram(&rx_conn) => {
                        match dgram_res {
                            Ok(frame) => {
                                let new_tick = if let Ok(mut guard) = rx_obs.write() {
                                    guard.apply_state_frame(frame);
                                    Some(guard.server_tick)
                                } else {
                                    None
                                };
                                if let Some(t) = new_tick {
                                    let _ = tick_tx.send(t);
                                }
                            }
                            Err(_) => {
                                if rx_conn.close_reason().is_some() {
                                    break;
                                }
                            }
                        }
                    }
                }
            }
            rx_closed.store(true, Ordering::Release);
            if let Ok(mut map) = rx_pending.lock() {
                map.clear();
            }
        });

        let session = Self {
            role: config.role,
            welcome,
            heartbeat_interval: config.heartbeat_interval,
            obs_state,
            tick_rx,
            out_tx,
            next_seq: AtomicU64::new(1),
            pending_leases,
            closed_flag,
            endpoint,
            conn,
            rx_task: Some(rx_task),
            tx_task: Some(tx_task),
        };
        session.update_subscription(config.sync_tier, config.focus_region)?;
        Ok(session)
    }

    #[inline]
    pub const fn role(&self) -> AgentRole {
        self.role
    }

    #[inline]
    pub const fn welcome(&self) -> &pb::ServerWelcome {
        &self.welcome
    }

    #[inline]
    pub fn is_closed(&self) -> bool {
        self.closed_flag.load(Ordering::Acquire)
    }

    /// Snapshot the latest merged world observation without blocking on network I/O.
    pub fn latest_observation(&self) -> ObservationSnapshot {
        self.obs_state
            .read()
            .expect("AgentSession observation lock poisoned")
            .clone()
    }

    /// Wait until `server_tick > last_seen_tick` (or `max_wait` elapses), returning the latest snapshot.
    pub async fn wait_next_tick(
        &self,
        last_seen_tick: u64,
        max_wait: Duration,
    ) -> Result<ObservationSnapshot, AgentSdkError> {
        if self.is_closed() {
            return Err(AgentSdkError::ConnectionClosed {
                reason: "QUIC session closed".to_owned(),
            });
        }
        {
            let cur = self.latest_observation();
            if cur.server_tick > last_seen_tick {
                return Ok(cur);
            }
        }
        let mut rx = self.tick_rx.clone();
        let _ = timeout(max_wait, async {
            while *rx.borrow_and_update() <= last_seen_tick {
                if rx.changed().await.is_err() {
                    break;
                }
            }
        })
        .await;

        if self.is_closed() {
            return Err(AgentSdkError::ConnectionClosed {
                reason: "QUIC session closed while awaiting next tick".to_owned(),
            });
        }
        Ok(self.latest_observation())
    }

    /// Update the agent's `SyncTier` and spatial `focus_region` filter non-blockingly.
    pub fn update_subscription(
        &self,
        sync_tier: SyncTier,
        focus_region: Option<BoundingSphereEcef>,
    ) -> Result<(), AgentSdkError> {
        let env = pb::ClientEnvelope {
            payload: Some(pb::client_envelope::Payload::Subscription(
                pb::SubscriptionUpdate {
                    sync_tier: sync_tier_to_pb(sync_tier) as i32,
                    focus_region: focus_region.map(bounding_sphere_to_pb),
                    visible_layer_ids: Vec::new(),
                    enable_coverage_merge: false,
                    max_bandwidth_kbps: 0,
                },
            )),
        };
        self.enqueue_envelope(env)
    }

    /// Acquire possession / onboard binding on `(entity_id, slot_id)` and await authoritative `ControlLeaseAck`.
    pub async fn acquire_slot(
        &self,
        entity_id: EntityId,
        slot_id: &str,
    ) -> Result<SlotBinding, AgentSdkError> {
        let validated_slot = Identifier::try_new(slot_id.to_owned())?;
        let key = (entity_id, validated_slot.as_str().to_owned());
        let (tx, rx) = oneshot::channel();
        {
            let mut guard = self
                .pending_leases
                .lock()
                .expect("pending_leases lock poisoned");
            guard.insert(key.clone(), tx);
        }

        let send_res = self.enqueue_command(pb::command_envelope::Payload::AcquireLease(
            pb::AcquireLeaseReq {
                entity_id,
                slot_id: validated_slot.as_str().to_owned(),
            },
        ));
        if let Err(err) = send_res {
            if let Ok(mut guard) = self.pending_leases.lock() {
                guard.remove(&key);
            }
            return Err(err);
        }

        let ack = match timeout(LEASE_ACK_TIMEOUT, rx).await {
            Ok(Ok(a)) => a,
            Ok(Err(_)) => {
                return Err(AgentSdkError::ConnectionClosed {
                    reason: "connection closed while waiting for ControlLeaseAck".to_owned(),
                });
            }
            Err(_) => {
                if let Ok(mut guard) = self.pending_leases.lock() {
                    guard.remove(&key);
                }
                return Err(AgentSdkError::LeaseRejected {
                    entity_id,
                    slot_id: slot_id.to_owned(),
                    reason: "timed out waiting for server ControlLeaseAck".to_owned(),
                });
            }
        };

        if !ack.granted {
            return Err(AgentSdkError::LeaseRejected {
                entity_id,
                slot_id: slot_id.to_owned(),
                reason: ack.reject_reason,
            });
        }

        if let Ok(mut obs) = self.obs_state.write() {
            let mode = match pb::ActiveControlMode::try_from(ack.active_mode) {
                Ok(pb::ActiveControlMode::ControlModeHumanRemote) => ActiveControlMode::HumanRemote,
                Ok(pb::ActiveControlMode::ControlModeSimulatedOperatorAi) => {
                    ActiveControlMode::SimulatedOperatorAI
                }
                Ok(pb::ActiveControlMode::ControlModeScriptedBot) => ActiveControlMode::ScriptedBot,
                _ => ActiveControlMode::OnboardAI,
            };
            obs.leases.insert(
                key,
                SlotLeaseStatus::Active {
                    lease_token: ack.lease_token,
                    active_mode: mode,
                },
            );
        }

        Ok(SlotBinding {
            entity_id,
            slot_id: validated_slot.as_str().to_owned(),
            lease_token: ack.lease_token,
            role: self.role,
        })
    }

    /// Voluntarily release a bound `ControlSlot`.
    pub fn release_slot(&self, binding: &SlotBinding) -> Result<(), AgentSdkError> {
        self.enqueue_command(pb::command_envelope::Payload::ReleaseLease(
            pb::ReleaseLeaseReq {
                entity_id: binding.entity_id,
                slot_id: binding.slot_id.clone(),
                lease_token: binding.lease_token,
            },
        ))
    }

    /// Submit a policy-coupled `LeaseHeartbeat` without altering kinematic intent.
    pub fn send_heartbeat(&self, binding: &SlotBinding) -> Result<(), AgentSdkError> {
        self.enqueue_command(pb::command_envelope::Payload::LeaseHeartbeat(
            pb::LeaseHeartbeatReq {
                entity_id: binding.entity_id,
                slot_id: binding.slot_id.clone(),
                lease_token: binding.lease_token,
            },
        ))
    }

    /// Submit non-blocking `ControlInput` for `binding`.
    pub fn send_control_input(
        &self,
        binding: &SlotBinding,
        action: SlotControlAction,
    ) -> Result<(), AgentSdkError> {
        let posture_i32 = action
            .requested_posture
            .map_or(pb::PostureState::PostureUnspecified as i32, |p| {
                posture_to_pb(p) as i32
            });
        self.enqueue_command(pb::command_envelope::Payload::ControlInput(
            pb::ControlInput {
                entity_id: binding.entity_id,
                slot_id: binding.slot_id.clone(),
                lease_token: binding.lease_token,
                desired_throttle: action.desired_throttle,
                desired_yaw_rate: action.desired_yaw_rate,
                desired_pitch_or_climb: action.desired_pitch_or_climb,
                gimbal_yaw: action.gimbal_yaw,
                gimbal_pitch: action.gimbal_pitch,
                requested_posture: posture_i32,
                trigger_effector_mask: 0,
            },
        ))
    }

    /// Switch tactical `PostureState` on `entity_id`.
    pub fn send_posture(
        &self,
        entity_id: EntityId,
        posture: PostureState,
    ) -> Result<(), AgentSdkError> {
        self.enqueue_command(pb::command_envelope::Payload::SetPosture(
            pb::SetPostureCmd {
                entity_id,
                posture: posture_to_pb(posture) as i32,
            },
        ))
    }

    /// Switch `EmconLevel` (`Alpha..=Delta`) on `entity_id`.
    pub fn send_emcon(
        &self,
        entity_id: EntityId,
        emcon: EmconLevel,
    ) -> Result<(), AgentSdkError> {
        self.enqueue_command(pb::command_envelope::Payload::SetEmcon(
            pb::SetEmconLevelCmd {
                entity_id,
                emcon_level: emcon_to_pb(emcon) as i32,
            },
        ))
    }

    /// Trigger an effector slot on `entity_id` (`PointEcef` for `OnboardAi`, `TrackId` or `PointEcef` for `SimulatedOperatorAi`).
    pub fn trigger_effector(
        &self,
        entity_id: EntityId,
        effector_slot_id: &str,
        aim: EffectAimTarget,
    ) -> Result<(), AgentSdkError> {
        let validated_slot = Identifier::try_new(effector_slot_id.to_owned())?;
        let pb_aim = match aim {
            EffectAimTarget::PointEcef(pos) => {
                pb::trigger_effector_cmd::Aim::PointEcef(vec3_from_ecef(pos))
            }
            EffectAimTarget::TrackId(tid) => pb::trigger_effector_cmd::Aim::TrackId(tid),
            EffectAimTarget::EntityId(eid) => pb::trigger_effector_cmd::Aim::TargetEntityId(eid),
        };
        self.enqueue_command(pb::command_envelope::Payload::TriggerEffector(
            pb::TriggerEffectorCmd {
                entity_id,
                slot_id: validated_slot.as_str().to_owned(),
                aim: Some(pb_aim),
            },
        ))
    }

    /// Run a complete async closed-loop policy on `(entity_id, slot_id)` (`ROADMAP.md §1.4b.1`).
    ///
    /// - Automatically acquires `(entity_id, slot_id)`;
    /// - Couples liveness heartbeats strictly to policy loop progress (so a hung/blocked policy
    ///   triggers server-side `Stage 3` `LeaseTimeout` fallback instead of faking keepalives!);
    /// - For `AgentRole::OnboardAi`, automatically stays in passive hot-standby heartbeat mode
    ///   while a higher-priority remote operator (`HumanRemote` / `SimulatedOperatorAI`) holds
    ///   `active_lease`, resuming zero-delay onboard stick control the instant the remote lease ends;
    /// - Fails fast with [`AgentSdkError::LeaseRevoked`] if the lease is revoked by `CommsLost`,
    ///   `LeaseTimeout`, preemption, or embarkation.
    pub async fn run_slot_policy<P, Fut>(
        &self,
        entity_id: EntityId,
        slot_id: &str,
        mut policy: P,
    ) -> Result<(), AgentSdkError>
    where
        P: FnMut(ObservationSnapshot, SlotBinding) -> Fut,
        Fut: Future<Output = PolicyDecision>,
    {
        let binding = self.acquire_slot(entity_id, slot_id).await?;
        let lease_key = (binding.entity_id, binding.slot_id.clone());
        let mut last_tick = 0u64;
        let mut last_liveness = Instant::now();
        let wait_quantum = (self.heartbeat_interval / 2).max(Duration::from_millis(25));

        loop {
            let obs = self.wait_next_tick(last_tick, wait_quantum).await?;
            last_tick = obs.server_tick;
            check_lease_not_revoked(&obs, &lease_key)?;

            let decision = policy(obs, binding.clone()).await;

            // Re-check immediately after `policy().await` so if `policy` blocked past `lease_timeout_ticks`,
            // we surface `AgentSdkError::LeaseRevoked` right away rather than emitting stale commands.
            let post_obs = self.latest_observation();
            check_lease_not_revoked(&post_obs, &lease_key)?;

            let onboard_in_standby = self.role == AgentRole::OnboardAi
                && is_onboard_currently_preempted(&post_obs, &lease_key, binding.entity_id);

            match decision {
                PolicyDecision::Actuate(action) => {
                    if onboard_in_standby {
                        if last_liveness.elapsed() >= self.heartbeat_interval {
                            self.send_heartbeat(&binding)?;
                            last_liveness = Instant::now();
                        }
                    } else {
                        self.send_control_input(&binding, action)?;
                        last_liveness = Instant::now();
                    }
                }
                PolicyDecision::HoldStandby => {
                    if last_liveness.elapsed() >= self.heartbeat_interval {
                        self.send_heartbeat(&binding)?;
                        last_liveness = Instant::now();
                    }
                }
                PolicyDecision::TriggerEffector {
                    effector_slot_id,
                    aim,
                } => {
                    if !onboard_in_standby {
                        self.trigger_effector(binding.entity_id, &effector_slot_id, aim)?;
                    }
                    if last_liveness.elapsed() >= self.heartbeat_interval {
                        self.send_heartbeat(&binding)?;
                        last_liveness = Instant::now();
                    }
                }
                PolicyDecision::SetEmcon(emcon) => {
                    if !onboard_in_standby {
                        self.send_emcon(binding.entity_id, emcon)?;
                    }
                    if last_liveness.elapsed() >= self.heartbeat_interval {
                        self.send_heartbeat(&binding)?;
                        last_liveness = Instant::now();
                    }
                }
                PolicyDecision::ReleaseAndExit => {
                    self.release_slot(&binding)?;
                    return Ok(());
                }
            }
        }
    }

    /// Close the underlying QUIC connection and terminate background I/O tasks.
    pub fn close(mut self) {
        self.shutdown_inner();
    }

    fn shutdown_inner(&mut self) {
        self.closed_flag.store(true, Ordering::Release);
        self.conn.close(0u32.into(), b"agent shutdown");
        self.endpoint.close(0u32.into(), b"agent shutdown");
        if let Some(t) = self.rx_task.take() {
            t.abort();
        }
        if let Some(t) = self.tx_task.take() {
            t.abort();
        }
    }

    fn enqueue_command(
        &self,
        payload: pb::command_envelope::Payload,
    ) -> Result<(), AgentSdkError> {
        let seq = self.next_seq.fetch_add(1, Ordering::Relaxed);
        let env = pb::ClientEnvelope {
            payload: Some(pb::client_envelope::Payload::Command(
                pb::CommandEnvelope {
                    client_seq: seq,
                    target_tick: 0,
                    payload: Some(payload),
                },
            )),
        };
        self.enqueue_envelope(env)
    }

    fn enqueue_envelope(&self, env: pb::ClientEnvelope) -> Result<(), AgentSdkError> {
        if self.is_closed() {
            return Err(AgentSdkError::ConnectionClosed {
                reason: "QUIC session already closed".to_owned(),
            });
        }
        match self.out_tx.try_send(env) {
            Ok(()) => Ok(()),
            Err(mpsc::error::TrySendError::Full(_)) => Err(AgentSdkError::OutboundQueueFull {
                capacity: AGENT_OUTBOUND_QUEUE_CAPACITY,
            }),
            Err(mpsc::error::TrySendError::Closed(_)) => Err(AgentSdkError::ConnectionClosed {
                reason: "outbound QUIC writer closed".to_owned(),
            }),
        }
    }
}

impl Drop for AgentSession {
    fn drop(&mut self) {
        self.shutdown_inner();
    }
}

fn check_lease_not_revoked(
    obs: &ObservationSnapshot,
    lease_key: &(EntityId, String),
) -> Result<(), AgentSdkError> {
    if let Some(SlotLeaseStatus::Revoked {
        reason,
        fallback_mode,
        ..
    }) = obs.leases.get(lease_key)
    {
        return Err(AgentSdkError::LeaseRevoked {
            entity_id: lease_key.0,
            slot_id: lease_key.1.clone(),
            reason: *reason,
            fallback_mode: *fallback_mode,
        });
    }
    Ok(())
}

fn is_onboard_currently_preempted(
    obs: &ObservationSnapshot,
    lease_key: &(EntityId, String),
    entity_id: EntityId,
) -> bool {
    if let Some(unit) = obs.own_unit(entity_id) {
        if let Some(mode) = unit.control_mode {
            return mode != ActiveControlMode::OnboardAI;
        }
    }
    matches!(
        obs.leases.get(lease_key),
        Some(SlotLeaseStatus::Active { active_mode, .. }) if *active_mode != ActiveControlMode::OnboardAI
    )
}

fn handle_inbound_envelope(
    env: pb::ServerEnvelope,
    obs_state: &Arc<StdRwLock<ObservationSnapshot>>,
    pending_leases: &PendingLeaseMap,
    tick_tx: &watch::Sender<u64>,
) {
    let mut notify_tick = None;
    match env.payload {
        Some(pb::server_envelope::Payload::LeaseAck(ack)) => {
            let key = (ack.entity_id, ack.slot_id.clone());
            if let Ok(mut map) = pending_leases.lock() {
                if let Some(tx) = map.remove(&key) {
                    let _ = tx.send(ack);
                }
            }
        }
        Some(pb::server_envelope::Payload::SnapshotBatch(batch)) => {
            if let Ok(mut guard) = obs_state.write() {
                guard.apply_snapshot_batch(batch);
                notify_tick = Some(guard.server_tick);
            }
        }
        Some(pb::server_envelope::Payload::FactEvents(batch)) => {
            if let Ok(mut guard) = obs_state.write() {
                guard.apply_fact_events(batch);
                notify_tick = Some(guard.server_tick);
            }
        }
        Some(pb::server_envelope::Payload::TimeScaleSync(sync)) => {
            if let Ok(mut guard) = obs_state.write() {
                guard.server_tick = guard.server_tick.max(sync.server_tick);
                guard.actual_speed = sync.actual_speed;
                guard.is_paused = sync.is_paused;
                notify_tick = Some(guard.server_tick);
            }
        }
        _ => {}
    }

    if let Some(t) = notify_tick {
        let _ = tick_tx.send(t);
    }
}
