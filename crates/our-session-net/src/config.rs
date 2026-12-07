//! Fail-Fast server configuration (`server.toml`, `OPERATIONS_AND_CONFIG.md §2.1, §3.3`).
//!
//! Enforces `#[serde(deny_unknown_fields)]` and rejects any invalid step size, speed ceiling,
//! ambiguous or missing TLS certificate paths, or empty cache directories at startup with zero
//! silent fallbacks.

use std::fs;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use our_sim_kernel::{MAX_FIXED_DT_MS, MIN_FIXED_DT_MS};

use crate::auth::RoomAuthConfig;
use crate::SessionError;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LogLevel {
    Trace,
    Debug,
    #[default]
    Info,
    Warn,
    Error,
}

pub const DEFAULT_STREAM_OUTBOX_CAPACITY: usize = 256;
pub const DEFAULT_LEASE_TIMEOUT_TICKS: u64 = 40;

const fn default_stream_outbox_capacity() -> usize {
    DEFAULT_STREAM_OUTBOX_CAPACITY
}

const fn default_lease_timeout_ticks() -> u64 {
    DEFAULT_LEASE_TIMEOUT_TICKS
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NetworkConfig {
    pub bind_addr: SocketAddr,
    pub max_clients: u32,
    pub ephemeral_self_signed: bool,
    #[serde(default)]
    pub tls_cert_path: Option<PathBuf>,
    #[serde(default)]
    pub tls_key_path: Option<PathBuf>,
    /// Bounded reliable stream queue watermark per client before Snapshot Resync triggers.
    #[serde(default = "default_stream_outbox_capacity")]
    pub stream_outbox_capacity: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SimulationConfig {
    pub fixed_dt_ms: u64,
    pub max_requested_speed: f32,
    pub adaptive_speed_throttle: bool,
    pub default_pause_on_start: bool,
    /// Consecutive ticks a `ControlLease` may remain silent before Stage 3 auto-fallback.
    #[serde(default = "default_lease_timeout_ticks")]
    pub lease_timeout_ticks: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TerrainAndAssetsConfig {
    pub dem_cache_dir: String,
    pub dem_cache_quota_mb: u64,
    #[serde(default)]
    pub asset_registry_urls: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReplayConfig {
    pub enable_rolling_buffer: bool,
    pub rolling_window_minutes: u32,
    pub snapshot_interval_ticks: u32,
    pub replay_output_dir: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ObservabilityConfig {
    pub log_level: LogLevel,
    pub metrics_listen_addr: SocketAddr,
    pub audit_director_events: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawServerConfig {
    network: NetworkConfig,
    simulation: SimulationConfig,
    terrain_and_assets: TerrainAndAssetsConfig,
    replay: ReplayConfig,
    observability: ObservabilityConfig,
    #[serde(default)]
    auth: RoomAuthConfig,
}

/// Validated `our-server` configuration loaded via single canonical `TryFrom` / `validate()` gatekeeper.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawServerConfig")]
pub struct ServerConfig {
    pub network: NetworkConfig,
    pub simulation: SimulationConfig,
    pub terrain_and_assets: TerrainAndAssetsConfig,
    pub replay: ReplayConfig,
    pub observability: ObservabilityConfig,
    pub auth: RoomAuthConfig,
}

impl TryFrom<RawServerConfig> for ServerConfig {
    type Error = SessionError;

    fn try_from(raw: RawServerConfig) -> Result<Self, Self::Error> {
        let cfg = Self {
            network: raw.network,
            simulation: raw.simulation,
            terrain_and_assets: raw.terrain_and_assets,
            replay: raw.replay,
            observability: raw.observability,
            auth: raw.auth,
        };
        cfg.validate()?;
        Ok(cfg)
    }
}

impl ServerConfig {
    /// Construct a validated local single-machine config (`127.0.0.1:0`, ephemeral TLS, `50 ms` tick).
    pub fn local_default(bind_addr: SocketAddr, metrics_listen_addr: SocketAddr) -> Self {
        Self {
            network: NetworkConfig {
                bind_addr,
                max_clients: 16,
                ephemeral_self_signed: true,
                tls_cert_path: None,
                tls_key_path: None,
                stream_outbox_capacity: DEFAULT_STREAM_OUTBOX_CAPACITY,
            },
            simulation: SimulationConfig {
                fixed_dt_ms: our_sim_kernel::DEFAULT_FIXED_DT_MS,
                max_requested_speed: 60.0,
                adaptive_speed_throttle: true,
                default_pause_on_start: false,
                lease_timeout_ticks: DEFAULT_LEASE_TIMEOUT_TICKS,
            },
            terrain_and_assets: TerrainAndAssetsConfig {
                dem_cache_dir: "~/.cache/our/dem".to_owned(),
                dem_cache_quota_mb: 4096,
                asset_registry_urls: Vec::new(),
            },
            replay: ReplayConfig {
                enable_rolling_buffer: true,
                rolling_window_minutes: 60,
                snapshot_interval_ticks: 200,
                replay_output_dir: "./replays".to_owned(),
            },
            observability: ObservabilityConfig {
                log_level: LogLevel::Info,
                metrics_listen_addr,
                audit_director_events: true,
            },
            auth: RoomAuthConfig::local_single_player(),
        }
    }

    pub fn from_toml_str(src: &str) -> Result<Self, SessionError> {
        let raw: RawServerConfig = toml::from_str(src).map_err(|e| SessionError::InvalidConfig {
            field: "server.toml",
            reason: e.to_string(),
        })?;
        Self::try_from(raw)
    }

    pub fn from_toml_file(path: &Path) -> Result<Self, SessionError> {
        let src = fs::read_to_string(path).map_err(|source| SessionError::Io {
            context: "ServerConfig::from_toml_file",
            source,
        })?;
        Self::from_toml_str(&src)
    }

    /// Fail-Fast validation of all operational, simulation, TLS, and observability invariants.
    pub fn validate(&self) -> Result<(), SessionError> {
        if self.network.max_clients == 0 || self.network.max_clients > 4096 {
            return Err(SessionError::InvalidConfig {
                field: "network.max_clients",
                reason: "must be in 1..=4096".to_owned(),
            });
        }
        if self.network.stream_outbox_capacity == 0 || self.network.stream_outbox_capacity > 65_536
        {
            return Err(SessionError::InvalidConfig {
                field: "network.stream_outbox_capacity",
                reason: "must be in 1..=65536".to_owned(),
            });
        }
        if self.network.ephemeral_self_signed {
            if self.network.tls_cert_path.is_some() || self.network.tls_key_path.is_some() {
                return Err(SessionError::InvalidConfig {
                    field: "network.ephemeral_self_signed",
                    reason: "cannot combine ephemeral_self_signed=true with explicit tls_cert_path/tls_key_path".to_owned(),
                });
            }
        } else {
            let cert_path = self.network.tls_cert_path.as_ref().ok_or_else(|| {
                SessionError::InvalidConfig {
                    field: "network.tls_cert_path",
                    reason: "required when ephemeral_self_signed=false".to_owned(),
                }
            })?;
            let key_path = self.network.tls_key_path.as_ref().ok_or_else(|| {
                SessionError::InvalidConfig {
                    field: "network.tls_key_path",
                    reason: "required when ephemeral_self_signed=false".to_owned(),
                }
            })?;
            if !cert_path.is_file() {
                return Err(SessionError::InvalidConfig {
                    field: "network.tls_cert_path",
                    reason: format!("certificate file does not exist: {}", cert_path.display()),
                });
            }
            if !key_path.is_file() {
                return Err(SessionError::InvalidConfig {
                    field: "network.tls_key_path",
                    reason: format!("private key file does not exist: {}", key_path.display()),
                });
            }
        }

        if !(MIN_FIXED_DT_MS..=MAX_FIXED_DT_MS).contains(&self.simulation.fixed_dt_ms) {
            return Err(SessionError::InvalidConfig {
                field: "simulation.fixed_dt_ms",
                reason: format!("must be in {MIN_FIXED_DT_MS}..={MAX_FIXED_DT_MS}"),
            });
        }
        if self.simulation.lease_timeout_ticks == 0 {
            return Err(SessionError::InvalidConfig {
                field: "simulation.lease_timeout_ticks",
                reason: "must be >= 1 tick".to_owned(),
            });
        }
        if !self.simulation.max_requested_speed.is_finite()
            || self.simulation.max_requested_speed <= 0.0
            || self.simulation.max_requested_speed > 1000.0
        {
            return Err(SessionError::InvalidConfig {
                field: "simulation.max_requested_speed",
                reason: "must be finite and in (0.0, 1000.0]".to_owned(),
            });
        }

        if self.terrain_and_assets.dem_cache_dir.trim().is_empty() {
            return Err(SessionError::InvalidConfig {
                field: "terrain_and_assets.dem_cache_dir",
                reason: "cannot be empty".to_owned(),
            });
        }
        if self.terrain_and_assets.dem_cache_quota_mb == 0 {
            return Err(SessionError::InvalidConfig {
                field: "terrain_and_assets.dem_cache_quota_mb",
                reason: "must be >= 1 MB".to_owned(),
            });
        }

        if self.replay.enable_rolling_buffer {
            if self.replay.rolling_window_minutes == 0 {
                return Err(SessionError::InvalidConfig {
                    field: "replay.rolling_window_minutes",
                    reason: "must be >= 1 when enable_rolling_buffer=true".to_owned(),
                });
            }
            if self.replay.snapshot_interval_ticks == 0 {
                return Err(SessionError::InvalidConfig {
                    field: "replay.snapshot_interval_ticks",
                    reason: "must be >= 1 when enable_rolling_buffer=true".to_owned(),
                });
            }
        }
        if self.replay.replay_output_dir.trim().is_empty() {
            return Err(SessionError::InvalidConfig {
                field: "replay.replay_output_dir",
                reason: "cannot be empty".to_owned(),
            });
        }

        self.auth.validate()?;

        Ok(())
    }
}
