//! Dual-channel QUIC framing helpers:
//! - Reliable ordered Protobuf envelopes over QUIC Bidirectional `Stream` (4-byte LE length prefix).
//! - High-frequency `StateFrame` packets over QUIC Unreliable `Datagram` (`<= 1,200 B`).

use bytes::{Buf, Bytes, BytesMut};
use prost::Message;

use crate::state_frame::{StateFrame, MAX_DATAGRAM_BYTES};
use crate::SessionError;

/// Maximum single reliable Protobuf control/event envelope frame (`16 MiB`).
pub const MAX_CONTROL_FRAME_BYTES: usize = 16 * 1024 * 1024;

/// Write one length-prefixed Protobuf message (`u32 LE len` + body) to a QUIC `SendStream`.
pub async fn write_proto_frame<M: Message>(
    send: &mut quinn::SendStream,
    msg: &M,
) -> Result<(), SessionError> {
    let encoded_len = msg.encoded_len();
    if encoded_len > MAX_CONTROL_FRAME_BYTES {
        return Err(SessionError::FrameTooLarge {
            len: encoded_len,
            max: MAX_CONTROL_FRAME_BYTES,
        });
    }
    let mut buf = Vec::with_capacity(4 + encoded_len);
    buf.extend_from_slice(&(encoded_len as u32).to_le_bytes());
    msg.encode(&mut buf)?;
    send.write_all(&buf)
        .await
        .map_err(|e| SessionError::Transport {
            reason: format!("QUIC stream write failed: {e}"),
        })
}

/// Cancel-safe buffered reader for length-prefixed Protobuf frames over a QUIC `RecvStream`.
///
/// Safe to wrap in `tokio::time::timeout` or `select!`: partial frames remain in [`BytesMut`]
/// rather than corrupting the 4-byte length prefix across cancellations (`advance` avoids shifts).
#[derive(Default)]
pub struct ProtoFrameReader {
    buf: BytesMut,
}

impl ProtoFrameReader {
    #[inline]
    pub fn new() -> Self {
        Self {
            buf: BytesMut::with_capacity(4096),
        }
    }

    pub async fn read_frame<M: Message + Default>(
        &mut self,
        recv: &mut quinn::RecvStream,
    ) -> Result<Option<M>, SessionError> {
        loop {
            if self.buf.len() >= 4 {
                let len = u32::from_le_bytes([
                    self.buf[0],
                    self.buf[1],
                    self.buf[2],
                    self.buf[3],
                ]) as usize;
                if len > MAX_CONTROL_FRAME_BYTES {
                    return Err(SessionError::FrameTooLarge {
                        len,
                        max: MAX_CONTROL_FRAME_BYTES,
                    });
                }
                if self.buf.len() >= 4 + len {
                    let msg = M::decode(&self.buf[4..4 + len])?;
                    self.buf.advance(4 + len);
                    return Ok(Some(msg));
                }
            }

            let mut chunk = [0u8; 4096];
            match recv.read(&mut chunk).await.map_err(|e| SessionError::Transport {
                reason: format!("QUIC stream read failed: {e}"),
            })? {
                Some(0) => {}
                Some(n) => self.buf.extend_from_slice(&chunk[..n]),
                None => {
                    if self.buf.is_empty() {
                        return Ok(None);
                    }
                    return Err(SessionError::Transport {
                        reason: "QUIC stream closed mid-frame".to_owned(),
                    });
                }
            }
        }
    }
}

/// Send one `StateFrame` over QUIC Unreliable `Datagram` (`<= 1,200 B`).
pub fn send_state_frame_datagram(
    conn: &quinn::Connection,
    frame: &StateFrame,
) -> Result<(), SessionError> {
    let bytes = frame.to_bytes()?;
    debug_assert!(bytes.len() <= MAX_DATAGRAM_BYTES);
    conn.send_datagram(Bytes::from(bytes))
        .map_err(|e| SessionError::Transport {
            reason: format!("QUIC datagram send failed: {e}"),
        })
}

/// Receive and decode one `StateFrame` from QUIC Unreliable `Datagram`.
pub async fn recv_state_frame_datagram(
    conn: &quinn::Connection,
) -> Result<StateFrame, SessionError> {
    let bytes = conn
        .read_datagram()
        .await
        .map_err(|e| SessionError::Transport {
            reason: format!("QUIC datagram recv failed: {e}"),
        })?;
    StateFrame::from_bytes(&bytes)
}
