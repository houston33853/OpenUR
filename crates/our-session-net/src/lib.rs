//! M4: `our-session-net` — QUIC dual-channel transport, 56B `StateFrame` & Protobuf wire codecs,
//! single-machine auto-launch & dedicated room host (`our-server`), Fail-Fast `server.toml`,
//! and observability telemetry (`ROADMAP.md §1.3a`, `ARCHITECTURE.md §2, §4`).

#![forbid(unsafe_code)]

pub mod auth;
pub mod client;
pub mod config;
pub mod projection;
pub mod server;
pub mod state_frame;
pub mod telemetry;
pub mod tls;
pub mod transport;
pub mod wire;

pub use auth::{PermissionKind, RoomAuthConfig, TokenGrant};

pub use client::{EmbeddedServerHandle, OurClient};
pub use config::{LogLevel, NetworkConfig, ObservabilityConfig, ReplayConfig, ServerConfig, SimulationConfig, TerrainAndAssetsConfig};
pub use server::{OurServer, ServerReadyInfo};
pub use state_frame::{
    ClusterMotionRecord, StateFrame, StateFrameHeader, UnitMotionRecord, WireControlMode,
    WireEchelonLevel, WireInfoKind, WireLinkState, MAX_DATAGRAM_BYTES, MAX_RECORDS_PER_FRAME,
    STATE_FRAME_HEADER_BYTES, STATE_FRAME_MAGIC_BYTES, STATE_FRAME_MAGIC_LE_U32,
    STATE_FRAME_RECORD_BYTES,
};
pub use telemetry::{ServerTelemetry, TelemetrySnapshot};
pub use wire::{pb, ClientSessionRole, PermissionMask, PROTOCOL_VERSION};

use std::net::SocketAddr;

/// Unified Fail-Fast errors across wire codecs, configuration, TLS, QUIC transport, and session handshake.
#[derive(Debug, thiserror::Error)]
pub enum SessionError {
    #[error("spatial constraint violation: {0}")]
    Spatial(#[from] our_spatial::SpatialError),

    #[error("schema constraint violation: {0}")]
    Schema(#[from] our_schema::SchemaError),

    #[error("simulation kernel error: {0}")]
    Kernel(#[from] our_sim_kernel::KernelError),

    #[error("rolling replay / fork error: {0}")]
    Replay(#[from] our_replay_sdk::ReplayError),

    #[error("invalid StateFrame packet: {reason}")]
    InvalidStateFrame { reason: &'static str },

    #[error("invalid wire Protobuf payload in `{context}`: {reason}")]
    InvalidWirePayload { context: &'static str, reason: String },

    #[error("protobuf decode error: {0}")]
    ProtobufDecode(#[from] prost::DecodeError),

    #[error("protobuf encode error: {0}")]
    ProtobufEncode(#[from] prost::EncodeError),

    #[error("JSON payload error in `{context}`: {reason}")]
    JsonPayload { context: &'static str, reason: String },

    #[error("server configuration error (`{field}`): {reason}")]
    InvalidConfig { field: &'static str, reason: String },

    #[error("I/O error in `{context}`: {source}")]
    Io {
        context: &'static str,
        #[source]
        source: std::io::Error,
    },

    #[error("TLS certificate error: {reason}")]
    Tls { reason: String },

    #[error("QUIC transport error: {reason}")]
    Transport { reason: String },

    #[error("session handshake rejected: {reason}")]
    HandshakeRejected { reason: String },

    #[error("control stream frame length {len} exceeds maximum {max}")]
    FrameTooLarge { len: usize, max: usize },

    #[error("metrics server bind failed on {addr}: {source}")]
    MetricsBind {
        addr: SocketAddr,
        #[source]
        source: std::io::Error,
    },
}
