//! QUIC dual-channel client (`OurClient`) and single-machine auto-launch handle
//! (`EmbeddedServerHandle`, `OPERATIONS_AND_CONFIG.md §1.1`, `ROADMAP.md §1.3a`).

use std::net::SocketAddr;
use std::path::Path;
use std::process::Stdio;
use std::time::Duration;

use tokio::io::{AsyncBufReadExt, BufReader};
use tokio::process::{Child, Command};
use tokio::time::timeout;

use crate::server::ServerReadyInfo;
use crate::state_frame::StateFrame;
use crate::tls::{build_ca_client_config, build_pinned_client_config};
use crate::transport::{
    recv_state_frame_datagram, write_proto_frame, ProtoFrameReader,
};
use crate::wire::{pb, PROTOCOL_VERSION};
use crate::SessionError;

const AUTO_LAUNCH_READY_TIMEOUT: Duration = Duration::from_secs(10);

/// Handle owning a locally spawned `our-server --local-mode` child process (`Drop` kills cleanly).
pub struct EmbeddedServerHandle {
    child: Child,
    ready_info: ServerReadyInfo,
}

impl EmbeddedServerHandle {
    /// Spawn `server_bin` in `--local-mode` on `127.0.0.1:0` and wait for its readiness JSON line.
    pub async fn spawn_local(
        server_bin: &Path,
        scenario_path: Option<&Path>,
    ) -> Result<Self, SessionError> {
        let mut cmd = Command::new(server_bin);
        cmd.arg("--local-mode")
            .arg("--bind")
            .arg("127.0.0.1:0")
            .arg("--metrics-bind")
            .arg("127.0.0.1:0");
        if let Some(scenario) = scenario_path {
            cmd.arg("--scenario").arg(scenario);
        }
        Self::spawn_and_await_ready(cmd).await
    }

    /// Spawn `server_bin` in dedicated `--config <server.toml>` mode and wait for readiness JSON.
    pub async fn spawn_with_config(
        server_bin: &Path,
        config_path: &Path,
        scenario_path: Option<&Path>,
    ) -> Result<Self, SessionError> {
        let mut cmd = Command::new(server_bin);
        cmd.arg("--config").arg(config_path);
        if let Some(scenario) = scenario_path {
            cmd.arg("--scenario").arg(scenario);
        }
        Self::spawn_and_await_ready(cmd).await
    }

    async fn spawn_and_await_ready(mut cmd: Command) -> Result<Self, SessionError> {
        cmd.stdout(Stdio::piped()).stderr(Stdio::piped());

        let mut child = cmd.spawn().map_err(|source| SessionError::Io {
            context: "spawn our-server",
            source,
        })?;

        let stdout = child.stdout.take().ok_or_else(|| SessionError::Transport {
            reason: "failed to capture our-server stdout pipe".to_owned(),
        })?;
        let mut reader = BufReader::new(stdout);
        let mut line = String::new();

        let read_res = timeout(AUTO_LAUNCH_READY_TIMEOUT, reader.read_line(&mut line))
            .await
            .map_err(|_| SessionError::Transport {
                reason: "timed out waiting for our-server readiness JSON".to_owned(),
            })?;
        let bytes_read = read_res.map_err(|source| SessionError::Io {
            context: "read our-server readiness line",
            source,
        })?;
        if bytes_read == 0 {
            let _ = child.kill().await;
            return Err(SessionError::Transport {
                reason: "our-server exited before printing readiness JSON".to_owned(),
            });
        }

        let ready_info: ServerReadyInfo =
            serde_json::from_str(line.trim()).map_err(|e| SessionError::JsonPayload {
                context: "ServerReadyInfo",
                reason: format!("{e} (raw line: {line:?})"),
            })?;
        if ready_info.status != "ready" {
            let _ = child.kill().await;
            return Err(SessionError::Transport {
                reason: format!("unexpected server readiness status '{}'", ready_info.status),
            });
        }

        Ok(Self { child, ready_info })
    }

    #[inline]
    pub fn ready_info(&self) -> &ServerReadyInfo {
        &self.ready_info
    }

    pub async fn shutdown(mut self) {
        let _ = self.child.kill().await;
        let _ = self.child.wait().await;
    }
}

impl Drop for EmbeddedServerHandle {
    fn drop(&mut self) {
        let _ = self.child.start_kill();
    }
}

/// Dual-channel QUIC session client connected to `our-server`.
pub struct OurClient {
    endpoint: quinn::Endpoint,
    conn: quinn::Connection,
    send: quinn::SendStream,
    recv: quinn::RecvStream,
    frame_reader: ProtoFrameReader,
    welcome: pb::ServerWelcome,
}

impl OurClient {
    /// Connect to an `our-server` instance using its pinned SHA-256 certificate fingerprint
    /// and complete the `ClientHello <-> ServerWelcome` handshake.
    pub async fn connect_pinned(
        server_addr: SocketAddr,
        server_name: &str,
        cert_sha256_hex: &str,
        hello: pb::ClientHello,
    ) -> Result<Self, SessionError> {
        let client_cfg = build_pinned_client_config(cert_sha256_hex)?;
        Self::connect_with_config(server_addr, server_name, client_cfg, hello).await
    }

    /// Connect to a dedicated `our-server` using a trusted CA/self-signed PEM certificate.
    pub async fn connect_with_ca(
        server_addr: SocketAddr,
        server_name: &str,
        ca_pem_path: &Path,
        hello: pb::ClientHello,
    ) -> Result<Self, SessionError> {
        let client_cfg = build_ca_client_config(ca_pem_path)?;
        Self::connect_with_config(server_addr, server_name, client_cfg, hello).await
    }

    /// Connect to `our-server` with an explicit caller-supplied `quinn::ClientConfig` (allowing
    /// custom `TransportConfig` windows/congestion control alongside pinned TLS verification).
    pub async fn connect_with_config(
        server_addr: SocketAddr,
        server_name: &str,
        client_cfg: quinn::ClientConfig,
        mut hello: pb::ClientHello,
    ) -> Result<Self, SessionError> {
        let bind_addr: SocketAddr = "127.0.0.1:0".parse().expect("valid loopback addr");
        let mut endpoint = quinn::Endpoint::client(bind_addr).map_err(|source| SessionError::Io {
            context: "quinn::Endpoint::client",
            source,
        })?;
        endpoint.set_default_client_config(client_cfg);

        let conn = endpoint
            .connect(server_addr, server_name)
            .map_err(|e| SessionError::Transport {
                reason: format!("quinn connect init failed: {e}"),
            })?
            .await
            .map_err(|e| SessionError::Transport {
                reason: format!("QUIC handshake failed: {e}"),
            })?;

        let (mut send, mut recv) = conn.open_bi().await.map_err(|e| SessionError::Transport {
            reason: format!("QUIC open_bi failed: {e}"),
        })?;

        if hello.protocol_version == 0 {
            hello.protocol_version = PROTOCOL_VERSION;
        }
        let req = pb::ClientEnvelope {
            payload: Some(pb::client_envelope::Payload::Hello(hello)),
        };
        write_proto_frame(&mut send, &req).await?;

        let mut frame_reader = ProtoFrameReader::new();
        let resp = frame_reader
            .read_frame::<pb::ServerEnvelope>(&mut recv)
            .await?
            .ok_or_else(|| SessionError::HandshakeRejected {
                reason: "server closed stream without ServerWelcome".to_owned(),
            })?;

        let welcome = match resp.payload {
            Some(pb::server_envelope::Payload::Welcome(w)) => w,
            _ => {
                return Err(SessionError::HandshakeRejected {
                    reason: "unexpected non-welcome message from server".to_owned(),
                });
            }
        };
        if !welcome.accepted {
            return Err(SessionError::HandshakeRejected {
                reason: welcome.reject_reason,
            });
        }

        Ok(Self {
            endpoint,
            conn,
            send,
            recv,
            frame_reader,
            welcome,
        })
    }

    #[inline]
    pub fn welcome(&self) -> &pb::ServerWelcome {
        &self.welcome
    }

    #[inline]
    pub fn connection(&self) -> &quinn::Connection {
        &self.conn
    }

    pub async fn send_command(&mut self, command: pb::CommandEnvelope) -> Result<(), SessionError> {
        let env = pb::ClientEnvelope {
            payload: Some(pb::client_envelope::Payload::Command(command)),
        };
        write_proto_frame(&mut self.send, &env).await
    }

    pub async fn send_subscription(
        &mut self,
        sub: pb::SubscriptionUpdate,
    ) -> Result<(), SessionError> {
        let env = pb::ClientEnvelope {
            payload: Some(pb::client_envelope::Payload::Subscription(sub)),
        };
        write_proto_frame(&mut self.send, &env).await
    }

    pub async fn recv_server_envelope(&mut self) -> Result<Option<pb::ServerEnvelope>, SessionError> {
        self.frame_reader.read_frame(&mut self.recv).await
    }

    pub async fn recv_state_frame(&self) -> Result<StateFrame, SessionError> {
        recv_state_frame_datagram(&self.conn).await
    }

    pub fn close(self) {
        self.conn.close(0u32.into(), b"client disconnect");
        self.endpoint.close(0u32.into(), b"client disconnect");
    }

    /// Decompose `OurClient` into its underlying QUIC handles so async callers can drive
    /// concurrent `tokio::select!` loops over reliable stream writes, stream reads, and datagrams.
    pub fn into_parts(
        self,
    ) -> (
        quinn::Endpoint,
        quinn::Connection,
        quinn::SendStream,
        quinn::RecvStream,
        ProtoFrameReader,
        pb::ServerWelcome,
    ) {
        (
            self.endpoint,
            self.conn,
            self.send,
            self.recv,
            self.frame_reader,
            self.welcome,
        )
    }
}
