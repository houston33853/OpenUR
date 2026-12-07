//! Deterministic floating-point canonicalization and bit-pattern hashing.
//!
//! Why this exists:
//! IEEE-754 represents `+0.0` (`0x0000_0000_0000_0000`) and `-0.0` (`0x8000_0000_0000_0000`)
//! with distinct sign bits even though `+0.0 == -0.0`. Furthermore, `NaN` bit payloads can vary
//! across architectures. Before feeding floating-point state into any simulation `state_hash` or
//! cross-platform golden verification digest, all floats MUST pass through canonicalization and
//! be serialized in explicit little-endian byte order.

use sha2::{Digest, Sha256};

/// Canonicalize an `f64` for deterministic bit-hashing and trigonometric sign stability:
/// - `-0.0` is normalized to `+0.0`;
/// - any `NaN` is normalized to a single canonical quiet `NaN` bit pattern (`0x7ff8_0000_0000_0000`).
#[inline]
pub fn canonicalize_f64(value: f64) -> f64 {
    if value == 0.0 {
        0.0
    } else if value.is_nan() {
        f64::from_bits(0x7ff8_0000_0000_0000)
    } else {
        value
    }
}

/// Canonicalize an `f32` for deterministic bit-hashing:
/// - `-0.0` is normalized to `+0.0`;
/// - any `NaN` is normalized to a single canonical quiet `NaN` bit pattern (`0x7fc0_0000`).
#[inline]
pub fn canonicalize_f32(value: f32) -> f32 {
    if value == 0.0 {
        0.0
    } else if value.is_nan() {
        f32::from_bits(0x7fc0_0000)
    } else {
        value
    }
}

/// Deterministic SHA-256 hasher for spatial coordinates and simulation state verification.
///
/// Feeds all primitives in explicit little-endian byte order after float canonicalization,
/// guaranteeing identical digests on `arm64` and `x86_64`.
#[derive(Debug, Clone, Default)]
pub struct DeterministicHasher {
    inner: Sha256,
}

impl DeterministicHasher {
    #[inline]
    pub fn new() -> Self {
        Self {
            inner: Sha256::new(),
        }
    }

    #[inline]
    pub fn write_u32(&mut self, v: u32) {
        self.inner.update(v.to_le_bytes());
    }

    #[inline]
    pub fn write_u64(&mut self, v: u64) {
        self.inner.update(v.to_le_bytes());
    }

    #[inline]
    pub fn write_f64(&mut self, v: f64) {
        let bits = canonicalize_f64(v).to_bits();
        self.inner.update(bits.to_le_bytes());
    }

    #[inline]
    pub fn write_f32(&mut self, v: f32) {
        let bits = canonicalize_f32(v).to_bits();
        self.inner.update(bits.to_le_bytes());
    }

    #[inline]
    pub fn finish_bytes(self) -> [u8; 32] {
        self.inner.finalize().into()
    }

    pub fn finish_hex(self) -> String {
        let bytes = self.finish_bytes();
        let mut out = String::with_capacity(64);
        for b in bytes {
            use core::fmt::Write as _;
            let _ = write!(&mut out, "{b:02x}");
        }
        out
    }
}
