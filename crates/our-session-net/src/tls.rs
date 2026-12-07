//! TLS certificate generation, PEM loading, and SHA-256 certificate fingerprint pinning
//! (`OPERATIONS_AND_CONFIG.md §1.1, §2.1`).
//!
//! Ensures local auto-launched `our-server --local-mode` connections NEVER use insecure
//! "accept any certificate" verifiers: the server prints its ephemeral cert's SHA-256 digest and
//! the client pins that exact 32-byte digest during the QUIC TLS 1.3 handshake.

use std::path::Path;
use std::sync::Arc;

use rustls::client::danger::{HandshakeSignatureValid, ServerCertVerified, ServerCertVerifier};
use rustls::pki_types::pem::PemObject;
use rustls::pki_types::{CertificateDer, PrivateKeyDer, ServerName, UnixTime};
use rustls::{DigitallySignedStruct, Error as RustlsError, RootCertStore, SignatureScheme};
use sha2::{Digest, Sha256};

use crate::SessionError;

const QUIC_ALPN_OUR_V1: &[u8] = b"our-v1";

#[allow(deprecated)]
fn ensure_ring_provider() {
    let _ = rustls::crypto::ring::default_provider().install_default();
}

/// Compute lowercase 64-char SHA-256 hex fingerprint over DER certificate bytes.
pub fn cert_sha256_hex(cert_der: &CertificateDer<'_>) -> String {
    let digest: [u8; 32] = Sha256::digest(cert_der.as_ref()).into();
    let mut out = String::with_capacity(64);
    for b in digest {
        use core::fmt::Write;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

pub fn parse_sha256_hex(hex: &str) -> Result<[u8; 32], SessionError> {
    if hex.len() != 64 {
        return Err(SessionError::Tls {
            reason: format!("expected 64-char SHA-256 cert fingerprint, got {}", hex.len()),
        });
    }
    let mut out = [0u8; 32];
    let (chunks, rem) = hex.as_bytes().as_chunks::<2>();
    debug_assert!(rem.is_empty());
    for (i, chunk) in chunks.iter().enumerate() {
        let s = std::str::from_utf8(chunk).map_err(|_| SessionError::Tls {
            reason: "non-UTF8 fingerprint".to_owned(),
        })?;
        out[i] = u8::from_str_radix(s, 16).map_err(|_| SessionError::Tls {
            reason: format!("invalid hex byte '{s}' in SHA-256 cert fingerprint"),
        })?;
    }
    Ok(out)
}

/// Generate an ephemeral self-signed certificate for `localhost` / `127.0.0.1` plus its `quinn::ServerConfig`.
pub fn build_ephemeral_server_config(
    max_datagram_receive_size: usize,
) -> Result<(quinn::ServerConfig, String), SessionError> {
    ensure_ring_provider();

    let mut params = rcgen::CertificateParams::new(vec![
        "localhost".to_owned(),
        "127.0.0.1".to_owned(),
    ])
    .map_err(|e| SessionError::Tls {
        reason: format!("rcgen params error: {e}"),
    })?;
    params.distinguished_name = rcgen::DistinguishedName::new();
    let key_pair = rcgen::KeyPair::generate().map_err(|e| SessionError::Tls {
        reason: format!("rcgen keypair error: {e}"),
    })?;
    let cert = params
        .self_signed(&key_pair)
        .map_err(|e| SessionError::Tls {
            reason: format!("rcgen self_signed error: {e}"),
        })?;

    let cert_der = CertificateDer::from(cert.der().to_vec());
    let fingerprint = cert_sha256_hex(&cert_der);
    let key_der = PrivateKeyDer::try_from(key_pair.serialize_der()).map_err(|e| SessionError::Tls {
        reason: format!("private key DER error: {e}"),
    })?;

    let server_cfg = build_quinn_server_config(vec![cert_der], key_der, max_datagram_receive_size)?;
    Ok((server_cfg, fingerprint))
}

/// Load PEM certificate chain and private key from disk and build `quinn::ServerConfig` (Fail-Fast).
pub fn build_pem_server_config(
    cert_path: &Path,
    key_path: &Path,
    max_datagram_receive_size: usize,
) -> Result<(quinn::ServerConfig, String), SessionError> {
    ensure_ring_provider();

    let certs: Vec<CertificateDer<'static>> = CertificateDer::pem_file_iter(cert_path)
        .map_err(|e| SessionError::Tls {
            reason: format!("failed to open TLS cert {}: {e}", cert_path.display()),
        })?
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| SessionError::Tls {
            reason: format!("failed to parse TLS cert {}: {e}", cert_path.display()),
        })?;

    let leaf = certs.first().ok_or_else(|| SessionError::Tls {
        reason: format!("no certificate found in {}", cert_path.display()),
    })?;
    let fingerprint = cert_sha256_hex(leaf);

    let key = PrivateKeyDer::from_pem_file(key_path).map_err(|e| SessionError::Tls {
        reason: format!("failed to load TLS private key {}: {e}", key_path.display()),
    })?;

    let server_cfg = build_quinn_server_config(certs, key, max_datagram_receive_size)?;
    Ok((server_cfg, fingerprint))
}

fn build_quinn_server_config(
    certs: Vec<CertificateDer<'static>>,
    key: PrivateKeyDer<'static>,
    max_datagram_receive_size: usize,
) -> Result<quinn::ServerConfig, SessionError> {
    let mut tls_config = rustls::ServerConfig::builder()
        .with_no_client_auth()
        .with_single_cert(certs, key)
        .map_err(|e| SessionError::Tls {
            reason: format!("rustls ServerConfig error: {e}"),
        })?;
    tls_config.alpn_protocols = vec![QUIC_ALPN_OUR_V1.to_vec()];

    let quic_tls = quinn::crypto::rustls::QuicServerConfig::try_from(tls_config).map_err(|e| {
        SessionError::Tls {
            reason: format!("quinn QuicServerConfig error: {e}"),
        }
    })?;

    let mut server_config = quinn::ServerConfig::with_crypto(Arc::new(quic_tls));
    let mut transport = quinn::TransportConfig::default();
    transport.datagram_receive_buffer_size(Some(max_datagram_receive_size));
    transport.datagram_send_buffer_size(max_datagram_receive_size);
    server_config.transport_config(Arc::new(transport));
    Ok(server_config)
}

fn wrap_quinn_client_config(mut tls_config: rustls::ClientConfig) -> Result<quinn::ClientConfig, SessionError> {
    tls_config.alpn_protocols = vec![QUIC_ALPN_OUR_V1.to_vec()];
    let quic_tls = quinn::crypto::rustls::QuicClientConfig::try_from(tls_config).map_err(|e| {
        SessionError::Tls {
            reason: format!("quinn QuicClientConfig error: {e}"),
        }
    })?;
    let mut client_config = quinn::ClientConfig::new(Arc::new(quic_tls));
    let mut transport = quinn::TransportConfig::default();
    transport.datagram_receive_buffer_size(Some(256 * 1024));
    transport.datagram_send_buffer_size(256 * 1024);
    client_config.transport_config(Arc::new(transport));
    Ok(client_config)
}

/// Build a `quinn::ClientConfig` pinned strictly to the server certificate's SHA-256 fingerprint.
pub fn build_pinned_client_config(expected_sha256_hex: &str) -> Result<quinn::ClientConfig, SessionError> {
    ensure_ring_provider();
    let expected = parse_sha256_hex(expected_sha256_hex)?;
    #[allow(deprecated)]
    let verifier = Arc::new(PinnedSha256Verifier {
        expected,
        supported: rustls::crypto::ring::default_provider().signature_verification_algorithms,
    });

    let tls_config = rustls::ClientConfig::builder()
        .dangerous()
        .with_custom_certificate_verifier(verifier)
        .with_no_client_auth();
    wrap_quinn_client_config(tls_config)
}

/// Build a `quinn::ClientConfig` trusting a provided CA/self-signed PEM file (for dedicated rooms).
pub fn build_ca_client_config(ca_pem_path: &Path) -> Result<quinn::ClientConfig, SessionError> {
    ensure_ring_provider();
    let mut roots = RootCertStore::empty();
    let certs: Vec<CertificateDer<'static>> = CertificateDer::pem_file_iter(ca_pem_path)
        .map_err(|e| SessionError::Tls {
            reason: format!("failed to open CA cert {}: {e}", ca_pem_path.display()),
        })?
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| SessionError::Tls {
            reason: format!("failed to parse CA cert {}: {e}", ca_pem_path.display()),
        })?;
    for cert in certs {
        roots.add(cert).map_err(|e| SessionError::Tls {
            reason: format!("failed to add CA cert: {e}"),
        })?;
    }

    let tls_config = rustls::ClientConfig::builder()
        .with_root_certificates(roots)
        .with_no_client_auth();
    wrap_quinn_client_config(tls_config)
}

#[derive(Debug)]
struct PinnedSha256Verifier {
    expected: [u8; 32],
    supported: rustls::crypto::WebPkiSupportedAlgorithms,
}

impl ServerCertVerifier for PinnedSha256Verifier {
    fn verify_server_cert(
        &self,
        end_entity: &CertificateDer<'_>,
        _intermediates: &[CertificateDer<'_>],
        _server_name: &ServerName<'_>,
        _ocsp_response: &[u8],
        _now: UnixTime,
    ) -> Result<ServerCertVerified, RustlsError> {
        let actual: [u8; 32] = Sha256::digest(end_entity.as_ref()).into();
        if actual == self.expected {
            Ok(ServerCertVerified::assertion())
        } else {
            Err(RustlsError::General(
                "server certificate SHA-256 fingerprint mismatch".to_owned(),
            ))
        }
    }

    fn verify_tls12_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, RustlsError> {
        rustls::crypto::verify_tls12_signature(message, cert, dss, &self.supported)
    }

    fn verify_tls13_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, RustlsError> {
        rustls::crypto::verify_tls13_signature(message, cert, dss, &self.supported)
    }

    fn supported_verify_schemes(&self) -> Vec<SignatureScheme> {
        self.supported.supported_schemes()
    }
}
