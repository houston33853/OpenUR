//! Real-time server telemetry & lightweight HTTP `/health` + `/metrics` endpoint
//! (`OPERATIONS_AND_CONFIG.md §4`, `ROADMAP.md §1.3a`).

use std::collections::VecDeque;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use serde::Serialize;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpListener;
use tokio::task::JoinHandle;

use crate::SessionError;

const TICK_DURATION_WINDOW: usize = 256;

/// Lock-free / minimal-lock telemetry store shared between `S_SIM`, `S_NET`, and HTTP `/metrics`.
pub struct ServerTelemetry {
    current_tick: AtomicU64,
    entity_count: AtomicU64,
    requested_speed_milli: AtomicU32,
    actual_speed_milli: AtomicU32,
    is_paused: AtomicBool,
    active_clients: AtomicU64,
    active_control_leases: AtomicU64,
    datagram_dropped_count: AtomicU64,
    stream_resync_count: AtomicU64,
    comms_link_loss_fallbacks: AtomicU64,
    rejected_unauthorized_cmds: AtomicU64,
    tick_durations_us: Mutex<VecDeque<u64>>,
}

/// Point-in-time serializable snapshot of all required observability metrics.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TelemetrySnapshot {
    pub current_tick: u64,
    pub entity_count: u64,
    pub requested_speed: f32,
    pub actual_speed: f32,
    pub is_paused: bool,
    pub sim_tick_duration_p99_ms: f64,
    pub active_clients: u64,
    pub active_control_leases: u64,
    pub datagram_dropped_count: u64,
    pub stream_resync_count: u64,
    pub comms_link_loss_fallbacks: u64,
    pub rejected_unauthorized_cmds: u64,
}

impl Default for ServerTelemetry {
    fn default() -> Self {
        Self::new()
    }
}

impl ServerTelemetry {
    pub fn new() -> Self {
        Self {
            current_tick: AtomicU64::new(0),
            entity_count: AtomicU64::new(0),
            requested_speed_milli: AtomicU32::new(1000),
            actual_speed_milli: AtomicU32::new(1000),
            is_paused: AtomicBool::new(false),
            active_clients: AtomicU64::new(0),
            active_control_leases: AtomicU64::new(0),
            datagram_dropped_count: AtomicU64::new(0),
            stream_resync_count: AtomicU64::new(0),
            comms_link_loss_fallbacks: AtomicU64::new(0),
            rejected_unauthorized_cmds: AtomicU64::new(0),
            tick_durations_us: Mutex::new(VecDeque::with_capacity(TICK_DURATION_WINDOW)),
        }
    }

    pub fn record_tick(&self, tick: u64, entity_count: u64, duration_us: u64, requested_speed: f32, actual_speed: f32, is_paused: bool) {
        self.current_tick.store(tick, Ordering::Relaxed);
        self.entity_count.store(entity_count, Ordering::Relaxed);
        self.requested_speed_milli
            .store((requested_speed.max(0.0) * 1000.0).round() as u32, Ordering::Relaxed);
        self.actual_speed_milli
            .store((actual_speed.max(0.0) * 1000.0).round() as u32, Ordering::Relaxed);
        self.is_paused.store(is_paused, Ordering::Relaxed);

        if let Ok(mut ring) = self.tick_durations_us.lock() {
            if ring.len() >= TICK_DURATION_WINDOW {
                ring.pop_front();
            }
            ring.push_back(duration_us);
        }
    }

    #[inline]
    pub fn set_clock_state(&self, current_tick: u64, entity_count: u64, requested_speed: f32, actual_speed: f32, is_paused: bool) {
        self.current_tick.store(current_tick, Ordering::Relaxed);
        self.entity_count.store(entity_count, Ordering::Relaxed);
        self.requested_speed_milli
            .store((requested_speed.max(0.0) * 1000.0).round() as u32, Ordering::Relaxed);
        self.actual_speed_milli
            .store((actual_speed.max(0.0) * 1000.0).round() as u32, Ordering::Relaxed);
        self.is_paused.store(is_paused, Ordering::Relaxed);
    }

    #[inline]
    pub fn set_active_clients(&self, count: u64) {
        self.active_clients.store(count, Ordering::Relaxed);
    }

    #[inline]
    pub fn set_active_control_leases(&self, count: u64) {
        self.active_control_leases.store(count, Ordering::Relaxed);
    }

    #[inline]
    pub fn inc_datagram_dropped(&self, delta: u64) {
        self.datagram_dropped_count
            .fetch_add(delta, Ordering::Relaxed);
    }

    #[inline]
    pub fn inc_stream_resync(&self, delta: u64) {
        self.stream_resync_count.fetch_add(delta, Ordering::Relaxed);
    }

    #[inline]
    pub fn inc_comms_link_loss_fallbacks(&self, delta: u64) {
        self.comms_link_loss_fallbacks
            .fetch_add(delta, Ordering::Relaxed);
    }

    #[inline]
    pub fn inc_rejected_unauthorized_cmds(&self, delta: u64) {
        self.rejected_unauthorized_cmds
            .fetch_add(delta, Ordering::Relaxed);
    }

    pub fn snapshot(&self) -> TelemetrySnapshot {
        let p99_ms = match self.tick_durations_us.lock() {
            Ok(ring) if !ring.is_empty() => {
                let mut sorted: Vec<u64> = ring.iter().copied().collect();
                sorted.sort_unstable();
                let idx = ((sorted.len() * 99) / 100).min(sorted.len() - 1);
                (sorted[idx] as f64) / 1000.0
            }
            _ => 0.0,
        };

        TelemetrySnapshot {
            current_tick: self.current_tick.load(Ordering::Relaxed),
            entity_count: self.entity_count.load(Ordering::Relaxed),
            requested_speed: (self.requested_speed_milli.load(Ordering::Relaxed) as f32) / 1000.0,
            actual_speed: (self.actual_speed_milli.load(Ordering::Relaxed) as f32) / 1000.0,
            is_paused: self.is_paused.load(Ordering::Relaxed),
            sim_tick_duration_p99_ms: p99_ms,
            active_clients: self.active_clients.load(Ordering::Relaxed),
            active_control_leases: self.active_control_leases.load(Ordering::Relaxed),
            datagram_dropped_count: self.datagram_dropped_count.load(Ordering::Relaxed),
            stream_resync_count: self.stream_resync_count.load(Ordering::Relaxed),
            comms_link_loss_fallbacks: self.comms_link_loss_fallbacks.load(Ordering::Relaxed),
            rejected_unauthorized_cmds: self.rejected_unauthorized_cmds.load(Ordering::Relaxed),
        }
    }

    pub fn format_prometheus(&self) -> String {
        let s = self.snapshot();
        format!(
            "# TYPE our_sim_current_tick counter\n\
             our_sim_current_tick {}\n\
             # TYPE our_sim_entity_count gauge\n\
             our_sim_entity_count {}\n\
             # TYPE our_sim_tick_duration_p99_ms gauge\n\
             our_sim_tick_duration_p99_ms {:.3}\n\
             # TYPE our_sim_requested_speed gauge\n\
             our_sim_requested_speed {:.3}\n\
             # TYPE our_sim_actual_speed gauge\n\
             our_sim_actual_speed {:.3}\n\
             # TYPE our_net_active_clients gauge\n\
             our_net_active_clients {}\n\
             # TYPE our_net_datagram_dropped_count counter\n\
             our_net_datagram_dropped_count {}\n\
             # TYPE our_net_stream_resync_count counter\n\
             our_net_stream_resync_count {}\n\
             # TYPE our_control_active_leases gauge\n\
             our_control_active_leases {}\n\
             # TYPE our_control_comms_link_loss_fallbacks counter\n\
             our_control_comms_link_loss_fallbacks {}\n\
             # TYPE our_security_rejected_unauthorized_cmds counter\n\
             our_security_rejected_unauthorized_cmds {}\n",
            s.current_tick,
            s.entity_count,
            s.sim_tick_duration_p99_ms,
            s.requested_speed,
            s.actual_speed,
            s.active_clients,
            s.datagram_dropped_count,
            s.stream_resync_count,
            s.active_control_leases,
            s.comms_link_loss_fallbacks,
            s.rejected_unauthorized_cmds,
        )
    }
}

/// Spawn a lightweight HTTP/1.1 observability server serving `/health`, `/metrics`, and `/metrics.json`.
pub async fn spawn_metrics_server(
    bind_addr: SocketAddr,
    telemetry: Arc<ServerTelemetry>,
) -> Result<(SocketAddr, JoinHandle<()>), SessionError> {
    let listener = TcpListener::bind(bind_addr)
        .await
        .map_err(|source| SessionError::MetricsBind {
            addr: bind_addr,
            source,
        })?;
    let local_addr = listener
        .local_addr()
        .map_err(|source| SessionError::MetricsBind {
            addr: bind_addr,
            source,
        })?;

    let handle = tokio::spawn(async move {
        loop {
            let Ok((mut stream, _)) = listener.accept().await else {
                break;
            };
            let tel = Arc::clone(&telemetry);
            tokio::spawn(async move {
                let mut buf = [0u8; 1024];
                let Ok(n) = stream.read(&mut buf).await else {
                    return;
                };
                if n == 0 {
                    return;
                }
                let req = String::from_utf8_lossy(&buf[..n]);
                let first_line = req.lines().next().unwrap_or("");
                let path = first_line.split_whitespace().nth(1).unwrap_or("/");

                let (status, content_type, body) = match path {
                    "/health" | "/metrics.json" => {
                        let json = serde_json::to_string(&tel.snapshot())
                            .unwrap_or_else(|_| "{}".to_owned());
                        ("200 OK", "application/json", json)
                    }
                    "/metrics" => (
                        "200 OK",
                        "text/plain; version=0.0.4; charset=utf-8",
                        tel.format_prometheus(),
                    ),
                    _ => (
                        "404 Not Found",
                        "text/plain; charset=utf-8",
                        "not found\n".to_owned(),
                    ),
                };

                let resp = format!(
                    "HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                    body.len()
                );
                let _ = stream.write_all(resp.as_bytes()).await;
            });
        }
    });

    Ok((local_addr, handle))
}
