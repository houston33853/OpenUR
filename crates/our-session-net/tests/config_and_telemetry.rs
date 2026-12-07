//! Fail-Fast `server.toml` config validation & `/health` + `/metrics` telemetry endpoint tests.

use std::path::PathBuf;
use std::sync::Arc;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

use our_session_net::telemetry::spawn_metrics_server;
use our_session_net::{ServerConfig, ServerTelemetry};

#[test]
fn server_example_toml_parses_and_validates() {
    let example_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .join("config/server.example.toml");
    let cfg = ServerConfig::from_toml_file(&example_path).unwrap();
    assert_eq!(cfg.simulation.fixed_dt_ms, 50);
    assert_eq!(cfg.network.max_clients, 64);
    assert!(cfg.network.ephemeral_self_signed);
}

#[test]
fn server_toml_fail_fast_rejects_invalid_configs() {
    let base = include_str!("../../../config/server.example.toml");

    // 1. Unknown key rejected
    let unknown_key = format!("{base}\nunknown_extra_field = 123\n");
    assert!(ServerConfig::from_toml_str(&unknown_key).is_err());

    // 2. fixed_dt_ms = 0 rejected
    let zero_dt = base.replace("fixed_dt_ms = 50", "fixed_dt_ms = 0");
    assert!(ServerConfig::from_toml_str(&zero_dt).is_err());

    // 3. max_requested_speed <= 0 rejected
    let zero_speed = base.replace("max_requested_speed = 60.0", "max_requested_speed = 0.0");
    assert!(ServerConfig::from_toml_str(&zero_speed).is_err());

    // 4. ephemeral_self_signed = false without cert/key rejected
    let no_tls = base.replace(
        "ephemeral_self_signed = true",
        "ephemeral_self_signed = false",
    );
    assert!(ServerConfig::from_toml_str(&no_tls).is_err());

    // 5. ephemeral_self_signed = false with non-existent cert file rejected
    let missing_cert = base.replace(
        "ephemeral_self_signed = true\n# tls_cert_path = \"/etc/our/cert.pem\"\n# tls_key_path = \"/etc/our/key.pem\"",
        "ephemeral_self_signed = false\ntls_cert_path = \"/nonexistent/our_cert.pem\"\ntls_key_path = \"/nonexistent/our_key.pem\"",
    );
    assert!(ServerConfig::from_toml_str(&missing_cert).is_err());

    // 6. max_clients = 0 rejected
    let zero_clients = base.replace("max_clients = 64", "max_clients = 0");
    assert!(ServerConfig::from_toml_str(&zero_clients).is_err());
}

#[tokio::test]
async fn telemetry_http_endpoints_expose_metrics_and_health() {
    let tel = Arc::new(ServerTelemetry::new());
    tel.record_tick(10, 4, 420, 2.0, 2.0, false);
    tel.inc_datagram_dropped(3);
    tel.inc_rejected_unauthorized_cmds(1);

    let (addr, task) = spawn_metrics_server("127.0.0.1:0".parse().unwrap(), Arc::clone(&tel))
        .await
        .unwrap();

    let mut stream = TcpStream::connect(addr).await.unwrap();
    stream
        .write_all(b"GET /metrics HTTP/1.1\r\nHost: localhost\r\n\r\n")
        .await
        .unwrap();
    let mut resp = String::new();
    stream.read_to_string(&mut resp).await.unwrap();
    assert!(resp.contains("200 OK"));
    assert!(resp.contains("our_sim_current_tick 10"));
    assert!(resp.contains("our_net_datagram_dropped_count 3"));
    assert!(resp.contains("our_security_rejected_unauthorized_cmds 1"));

    let mut health_stream = TcpStream::connect(addr).await.unwrap();
    health_stream
        .write_all(b"GET /health HTTP/1.1\r\nHost: localhost\r\n\r\n")
        .await
        .unwrap();
    let mut hresp = String::new();
    health_stream.read_to_string(&mut hresp).await.unwrap();
    assert!(hresp.contains("200 OK"));
    assert!(hresp.contains("\"current_tick\":10"));

    task.abort();
}
