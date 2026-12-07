//! Compact Chunked Authoritative DEM/Bathymetry Format (`.ourdem` v1), SHA-256 Fail-Fast
//! Integrity Verification, Hierarchical Min-Max Mipmap Pyramid, Bilinear Elevation/Slope
//! Interpolation, and Fixed-Quota LRU Tile Store (`OPERATIONS_AND_CONFIG.md §2.1 & §3`,
//! `ROADMAP.md §1.1c`, Steps `1.1c.2` & `1.1c.3`).
//!
//! ### `.ourdem` v1 Binary Wire Layout (Little-Endian, 72-Byte Header)
//!
//! | Offset | Size | Field | Type | Invariant / Meaning |
//! |---|---|---|---|---|
//! | `0..8` | 8 | `magic` | `[u8; 8]` | Fixed `b"OURDEM01"` |
//! | `8` | 1 | `level` | `u8` | `0..=8` (`0` = `1° × 1°` standard geocell) |
//! | `9` | 1 | `flags` | `u8` | `bit 0`: `ALL_WATER`; `bit 1`: `HAS_WATER_MASK`; `bits 2..7` must be `0` |
//! | `10..12` | 2 | `lat_deg_floor` | `i16` | Tile South boundary index |
//! | `12..14` | 2 | `lon_deg_floor` | `i16` | Tile West boundary index |
//! | `14..16` | 2 | `reserved0` | `u16` | Must be `0` |
//! | `16..20` | 4 | `rows` | `u32` | South-to-North sample count (`2..=8192`; `3601` for `30 m` `1°` tile) |
//! | `20..24` | 4 | `cols` | `u32` | West-to-East sample count (`2..=8192`; `3601` for `30 m` `1°` tile) |
//! | `24..28` | 4 | `base_offset_m` | `f32` | Midpoint elevation offset (`alt_m = base_offset_m + q_i16 * scale_m`) |
//! | `28..32` | 4 | `scale_m` | `f32` | Quantization step (`>= 0.0`) |
//! | `32..36` | 4 | `water_surface_m` | `f32` | Water surface height when `ALL_WATER` or `HAS_WATER_MASK` (`0.0` if dry) |
//! | `36..40` | 4 | `reserved1` | `u32` | Must be `0` |
//! | `40..72` | 32 | `content_sha256` | `[u8; 32]` | SHA-256 over `header[0..40] || payload[72..end]` |
//! | `72..` | `2*R*C` | `samples_i16` | `[i16; R*C]` | Row-major (`row 0 = min_lat`, `col 0 = min_lon`) little-endian `i16` |
//! | `72+2RC..` | `ceil(RC/8)` | `water_mask` | `[u8]` | Present iff `HAS_WATER_MASK`: bit `i % 8` of byte `i / 8` is `1` for water (trailing unused bits must be `0`) |

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;

use sha2::{Digest, Sha256};

use crate::coords::{ecef_to_lla, EcefPos, LlaCoord, MIN_VALID_ALT_M, WGS84_SEMI_MAJOR_M};
use crate::env::{DemTileKey, ElevationSource, EnvProvider, EnvSample, LosResult};
use crate::hash::{canonicalize_f32, canonicalize_f64};
use crate::los::query_los_quadtree;
use crate::{SpaceZoneId, SpatialError};

/// Fixed 8-byte magic header for `.ourdem` version 1 files.
pub const OURDEM_MAGIC_V1: &[u8; 8] = b"OURDEM01";

/// Fixed header byte size of `.ourdem` v1.
pub const OURDEM_HEADER_BYTES: usize = 72;

/// Maximum allowed raster dimension (`rows` or `cols`) per tile (`8192 × 8192` = 128 MB max).
pub const MAX_DEM_AXIS_POSTS: u32 = 8_192;

/// Maximum physically plausible terrestrial elevation ceiling (`20,000 m`, > 2x Mt. Everest).
pub const MAX_PLAUSIBLE_DEM_ALT_M: f64 = 20_000.0;

pub(crate) const FLAG_ALL_WATER: u8 = 0b0000_0001;
pub(crate) const FLAG_HAS_WATER_MASK: u8 = 0b0000_0010;
const KNOWN_FLAGS_MASK: u8 = FLAG_ALL_WATER | FLAG_HAS_WATER_MASK;

/// Water coverage specification when encoding a `.ourdem` tile.
#[derive(Debug, Clone, PartialEq)]
pub enum DemWaterSpec<'a> {
    /// Entire tile is dry land (including below-sea-level dry basins such as Turpan `-154 m`).
    AllDry,
    /// Entire tile is open water with surface at `water_surface_m` (typically `0.0` for sea level).
    AllWater { water_surface_m: f32 },
    /// Mixed coastal/lake tile: `is_water.len() == rows * cols` marks wet posts at `water_surface_m`.
    CoastalMask {
        water_surface_m: f32,
        is_water: &'a [bool],
    },
}

/// Encode a `rows × cols` grid of `f32` elevations (`row 0 = min_lat` South, `col 0 = min_lon` West)
/// into a compact, SHA-256-sealed `.ourdem` v1 byte buffer, returning `(bytes, content_sha256)`.
pub fn encode_ourdem_v1(
    key: DemTileKey,
    rows: u32,
    cols: u32,
    elevations_m: &[f32],
    water: DemWaterSpec<'_>,
) -> Result<(Vec<u8>, [u8; 32]), SpatialError> {
    if !(2..=MAX_DEM_AXIS_POSTS).contains(&rows) || !(2..=MAX_DEM_AXIS_POSTS).contains(&cols) {
        return Err(SpatialError::InvalidDemTile {
            reason: "DEM rows and cols must each be in 2..=8192",
        });
    }
    let count = (rows as usize) * (cols as usize);
    if elevations_m.len() != count {
        return Err(SpatialError::InvalidDemTile {
            reason: "elevations_m slice length does not match rows * cols",
        });
    }

    let mut min_e = f32::INFINITY;
    let mut max_e = f32::NEG_INFINITY;
    for &h in elevations_m {
        if !h.is_finite()
            || (h as f64) < MIN_VALID_ALT_M
            || (h as f64) > MAX_PLAUSIBLE_DEM_ALT_M
        {
            return Err(SpatialError::InvalidDemTile {
                reason: "DEM sample is non-finite or outside [-100,000 m, +20,000 m]",
            });
        }
        if h < min_e {
            min_e = h;
        }
        if h > max_e {
            max_e = h;
        }
    }

    let base_offset_m = canonicalize_f32(0.5 * (min_e + max_e));
    let half_span = 0.5 * (max_e - min_e);
    let scale_m = if half_span <= 0.0 {
        0.0_f32
    } else {
        canonicalize_f32(half_span / 32_767.0)
    };

    let (flags, water_surface_m, mask_bytes_len) = match &water {
        DemWaterSpec::AllDry => (0u8, 0.0_f32, 0usize),
        DemWaterSpec::AllWater { water_surface_m } => {
            if !water_surface_m.is_finite() {
                return Err(SpatialError::InvalidDemTile {
                    reason: "water_surface_m must be finite",
                });
            }
            (FLAG_ALL_WATER, canonicalize_f32(*water_surface_m), 0usize)
        }
        DemWaterSpec::CoastalMask {
            water_surface_m,
            is_water,
        } => {
            if !water_surface_m.is_finite() || is_water.len() != count {
                return Err(SpatialError::InvalidDemTile {
                    reason: "coastal water mask length mismatch or non-finite water_surface_m",
                });
            }
            (
                FLAG_HAS_WATER_MASK,
                canonicalize_f32(*water_surface_m),
                count.div_ceil(8),
            )
        }
    };

    let total_len = OURDEM_HEADER_BYTES + count * 2 + mask_bytes_len;
    let mut buf = Vec::with_capacity(total_len);

    // Header bytes `0..40`:
    buf.extend_from_slice(OURDEM_MAGIC_V1);
    buf.push(key.level());
    buf.push(flags);
    buf.extend_from_slice(&key.lat_deg_floor().to_le_bytes());
    buf.extend_from_slice(&key.lon_deg_floor().to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes()); // reserved0
    buf.extend_from_slice(&rows.to_le_bytes());
    buf.extend_from_slice(&cols.to_le_bytes());
    buf.extend_from_slice(&base_offset_m.to_bits().to_le_bytes());
    buf.extend_from_slice(&scale_m.to_bits().to_le_bytes());
    buf.extend_from_slice(&water_surface_m.to_bits().to_le_bytes());
    buf.extend_from_slice(&0u32.to_le_bytes()); // reserved1
    debug_assert_eq!(buf.len(), 40);

    // Reserve `40..72` for `content_sha256` (filled after writing payload):
    buf.extend_from_slice(&[0u8; 32]);
    debug_assert_eq!(buf.len(), OURDEM_HEADER_BYTES);

    // Payload `samples_i16`:
    let inv_scale = if scale_m > 0.0 { 1.0 / scale_m } else { 0.0 };
    for &h in elevations_m {
        let q = if scale_m == 0.0 {
            0i16
        } else {
            libm::roundf(((h - base_offset_m) * inv_scale).clamp(-32_767.0, 32_767.0)) as i16
        };
        buf.extend_from_slice(&q.to_le_bytes());
    }

    // Optional `water_mask`:
    if let DemWaterSpec::CoastalMask { is_water, .. } = water {
        for chunk in is_water.chunks(8) {
            let mut byte = 0u8;
            for (bit, &wet) in chunk.iter().enumerate() {
                if wet {
                    byte |= 1u8 << bit;
                }
            }
            buf.push(byte);
        }
    }
    debug_assert_eq!(buf.len(), total_len);

    // Compute SHA-256 over `header[0..40] || payload[72..end]` and write into `40..72`:
    let mut hasher = Sha256::new();
    hasher.update(&buf[0..40]);
    hasher.update(&buf[OURDEM_HEADER_BYTES..]);
    let digest: [u8; 32] = hasher.finalize().into();
    buf[40..72].copy_from_slice(&digest);

    Ok((buf, digest))
}

/// Compact hierarchical `(min_q, max_q)` mipmap pyramid over a `DemTile`'s `(rows - 1) × (cols - 1)`
/// bilinear cells (`Step 1.1c.3` Min-Max Quadtree).
///
/// - Level `0` groups `4 × 4` bilinear cells (`5 × 5` corner posts);
/// - Level `k` groups `2 × 2` blocks of Level `k - 1` (`block_cells = 4 << k`).
/// - Any arbitrary cell rectangle `[r0..=r1, c0..=c1]` is tightly covered in `O(1)` time by
///   at most `2 × 2 = 4` mipmap blocks!
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct MinMaxPyramid {
    levels: Vec<MipLevel>,
}

#[derive(Debug, Clone, PartialEq)]
struct MipLevel {
    /// Log2 of base bilinear cells per block axis (`2 + k`, so `block_cells == 1 << shift`).
    shift: u32,
    grid_rows: u32,
    grid_cols: u32,
    /// Interleaved `(min_q, max_q)` pairs (`4 bytes` per block).
    nodes: Vec<(i16, i16)>,
}

impl MinMaxPyramid {
    fn build(rows: u32, cols: u32, samples_i16: &[i16]) -> Self {
        let cell_rows = rows - 1;
        let cell_cols = cols - 1;
        if cell_rows < 4 && cell_cols < 4 {
            return Self { levels: Vec::new() };
        }

        let mut levels = Vec::new();
        // Level 0: each block covers `[br*4 .. min((br+1)*4, cell_rows)]` cells,
        // i.e. `[br*4 ..= min((br+1)*4, cell_rows)]` sample posts!
        let l0_rows = cell_rows.div_ceil(4);
        let l0_cols = cell_cols.div_ceil(4);
        let mut l0_nodes = Vec::with_capacity((l0_rows * l0_cols) as usize);
        let cols_usize = cols as usize;

        for br in 0..l0_rows {
            let pr_start = (br * 4) as usize;
            let pr_end = ((br + 1) * 4).min(cell_rows) as usize;
            for bc in 0..l0_cols {
                let pc_start = (bc * 4) as usize;
                let pc_end = ((bc + 1) * 4).min(cell_cols) as usize;
                let mut lo = i16::MAX;
                let mut hi = i16::MIN;
                for pr in pr_start..=pr_end {
                    let row_slice = &samples_i16[pr * cols_usize..pr * cols_usize + cols_usize];
                    for &q in &row_slice[pc_start..=pc_end] {
                        if q < lo {
                            lo = q;
                        }
                        if q > hi {
                            hi = q;
                        }
                    }
                }
                l0_nodes.push((lo, hi));
            }
        }
        levels.push(MipLevel {
            shift: 2,
            grid_rows: l0_rows,
            grid_cols: l0_cols,
            nodes: l0_nodes,
        });

        // Coarser quadtree levels (`8×8`, `16×16`, ..., until `1×1` root):
        while let Some(prev) = levels.last() {
            if prev.grid_rows <= 1 && prev.grid_cols <= 1 {
                break;
            }
            let next_rows = prev.grid_rows.div_ceil(2);
            let next_cols = prev.grid_cols.div_ceil(2);
            let mut next_nodes = Vec::with_capacity((next_rows * next_cols) as usize);
            let p_cols = prev.grid_cols as usize;

            for nr in 0..next_rows {
                let r0 = (nr * 2) as usize;
                let r1 = ((nr * 2 + 1).min(prev.grid_rows - 1)) as usize;
                for nc in 0..next_cols {
                    let c0 = (nc * 2) as usize;
                    let c1 = ((nc * 2 + 1).min(prev.grid_cols - 1)) as usize;
                    let (a_lo, a_hi) = prev.nodes[r0 * p_cols + c0];
                    let (b_lo, b_hi) = prev.nodes[r0 * p_cols + c1];
                    let (c_lo, c_hi) = prev.nodes[r1 * p_cols + c0];
                    let (d_lo, d_hi) = prev.nodes[r1 * p_cols + c1];
                    let lo = a_lo.min(b_lo).min(c_lo.min(d_lo));
                    let hi = a_hi.max(b_hi).max(c_hi.max(d_hi));
                    next_nodes.push((lo, hi));
                }
            }
            levels.push(MipLevel {
                shift: prev.shift + 1,
                grid_rows: next_rows,
                grid_cols: next_cols,
                nodes: next_nodes,
            });
        }

        Self { levels }
    }

    #[inline]
    fn resident_bytes(&self) -> usize {
        self.levels
            .iter()
            .map(|l| core::mem::size_of::<MipLevel>() + l.nodes.len() * 4)
            .sum()
    }
}

/// Verified in-memory authoritative DEM/bathymetry tile loaded from `.ourdem` v1, equipped with a
/// prebuilt hierarchical `MinMaxPyramid` for `O(1)` region elevation bounds (`Step 1.1c.3`).
#[derive(Debug, Clone, PartialEq)]
pub struct DemTile {
    key: DemTileKey,
    rows: u32,
    cols: u32,
    min_lat_deg: f64,
    max_lat_deg: f64,
    min_lon_deg: f64,
    max_lon_deg: f64,
    inv_lat_span: f64,
    inv_lon_span: f64,
    post_dy_m: f64,
    post_dlon_rad_a: f64,
    base_offset_m: f64,
    scale_m: f64,
    min_alt_m: f64,
    max_alt_m: f64,
    flags: u8,
    water_surface_m: f64,
    content_sha256: [u8; 32],
    samples_i16: Vec<i16>,
    water_mask: Vec<u8>,
    pyramid: MinMaxPyramid,
}

impl DemTile {
    /// Parse and strictly verify a `.ourdem` v1 binary buffer, building its `MinMaxPyramid`.
    ///
    /// Fails fast on bad magic, unknown flags, non-zero reserved/padding bits, out-of-bounds
    /// dimensions, truncated/trailing bytes, embedded SHA-256 mismatch, or `expected_sha256` mismatch!
    pub fn from_ourdem_bytes(
        bytes: &[u8],
        expected_sha256: Option<[u8; 32]>,
    ) -> Result<Self, SpatialError> {
        if bytes.len() < OURDEM_HEADER_BYTES {
            return Err(SpatialError::InvalidDemTile {
                reason: "buffer shorter than 72-byte .ourdem header",
            });
        }
        if &bytes[0..8] != OURDEM_MAGIC_V1 {
            return Err(SpatialError::InvalidDemTile {
                reason: "invalid .ourdem magic bytes (expected OURDEM01)",
            });
        }

        let level = bytes[8];
        let flags = bytes[9];
        if (flags & !KNOWN_FLAGS_MASK) != 0 || (flags & KNOWN_FLAGS_MASK) == KNOWN_FLAGS_MASK {
            return Err(SpatialError::InvalidDemTile {
                reason: "unknown or mutually exclusive .ourdem water flags",
            });
        }

        let lat_deg_floor = i16::from_le_bytes([bytes[10], bytes[11]]);
        let lon_deg_floor = i16::from_le_bytes([bytes[12], bytes[13]]);
        let reserved0 = u16::from_le_bytes([bytes[14], bytes[15]]);
        if reserved0 != 0 {
            return Err(SpatialError::InvalidDemTile {
                reason: "non-zero reserved0 field in .ourdem header",
            });
        }
        let key = DemTileKey::try_new(level, lat_deg_floor, lon_deg_floor)?;

        let rows = u32::from_le_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);
        let cols = u32::from_le_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
        if !(2..=MAX_DEM_AXIS_POSTS).contains(&rows) || !(2..=MAX_DEM_AXIS_POSTS).contains(&cols) {
            return Err(SpatialError::InvalidDemTile {
                reason: "rows or cols outside valid range 2..=8192",
            });
        }

        let base_offset_f32 = f32::from_bits(u32::from_le_bytes([
            bytes[24], bytes[25], bytes[26], bytes[27],
        ]));
        let scale_f32 = f32::from_bits(u32::from_le_bytes([
            bytes[28], bytes[29], bytes[30], bytes[31],
        ]));
        let water_surface_f32 = f32::from_bits(u32::from_le_bytes([
            bytes[32], bytes[33], bytes[34], bytes[35],
        ]));
        let reserved1 = u32::from_le_bytes([bytes[36], bytes[37], bytes[38], bytes[39]]);
        if reserved1 != 0 {
            return Err(SpatialError::InvalidDemTile {
                reason: "non-zero reserved1 field in .ourdem header",
            });
        }
        if !base_offset_f32.is_finite()
            || !scale_f32.is_finite()
            || scale_f32 < 0.0
            || !water_surface_f32.is_finite()
        {
            return Err(SpatialError::InvalidDemTile {
                reason: "non-finite or negative scale/offset in .ourdem header",
            });
        }

        let count = (rows as usize) * (cols as usize);
        let mask_len = if (flags & FLAG_HAS_WATER_MASK) != 0 {
            count.div_ceil(8)
        } else {
            0
        };
        let expected_len = OURDEM_HEADER_BYTES + count * 2 + mask_len;
        if bytes.len() != expected_len {
            return Err(SpatialError::InvalidDemTile {
                reason: "exact byte length mismatch in .ourdem payload",
            });
        }

        // Fail-Fast SHA-256 integrity check BEFORE reading samples!
        let mut header_sha = [0u8; 32];
        header_sha.copy_from_slice(&bytes[40..72]);
        if let Some(exp) = expected_sha256 {
            if header_sha != exp {
                return Err(SpatialError::DemChecksumMismatch);
            }
        }

        let mut hasher = Sha256::new();
        hasher.update(&bytes[0..40]);
        hasher.update(&bytes[OURDEM_HEADER_BYTES..]);
        let actual_sha: [u8; 32] = hasher.finalize().into();
        if actual_sha != header_sha {
            return Err(SpatialError::DemChecksumMismatch);
        }

        // Enforce canonical zero padding on trailing bits of `water_mask` (`1.1c.2` audit fix!):
        let water_mask_slice = &bytes[OURDEM_HEADER_BYTES + count * 2..];
        let rem_bits = count & 7;
        if !water_mask_slice.is_empty() && rem_bits != 0 {
            let valid_mask = (1u8 << rem_bits) - 1;
            if (water_mask_slice[water_mask_slice.len() - 1] & !valid_mask) != 0 {
                return Err(SpatialError::InvalidDemTile {
                    reason: "non-zero trailing padding bits in .ourdem water_mask",
                });
            }
        }

        let base_offset_m = base_offset_f32 as f64;
        let scale_m = scale_f32 as f64;

        let mut samples_i16 = Vec::with_capacity(count);
        let mut min_q = i16::MAX;
        let mut max_q = i16::MIN;
        let sample_bytes = &bytes[OURDEM_HEADER_BYTES..OURDEM_HEADER_BYTES + count * 2];
        for &pair in sample_bytes.as_chunks::<2>().0 {
            let q = i16::from_le_bytes(pair);
            if q < min_q {
                min_q = q;
            }
            if q > max_q {
                max_q = q;
            }
            samples_i16.push(q);
        }

        let min_alt_m = canonicalize_f64(base_offset_m + (min_q as f64) * scale_m);
        let max_alt_m = canonicalize_f64(base_offset_m + (max_q as f64) * scale_m);
        if min_alt_m < MIN_VALID_ALT_M || max_alt_m > MAX_PLAUSIBLE_DEM_ALT_M {
            return Err(SpatialError::InvalidDemTile {
                reason: "decoded DEM elevation exceeds physical bounds [-100,000 m, +20,000 m]",
            });
        }

        let (min_lat_deg, max_lat_deg, min_lon_deg, max_lon_deg) = key.bounds_deg();
        let lat_span = max_lat_deg - min_lat_deg;
        let lon_span = max_lon_deg - min_lon_deg;
        let dlat_rad = (lat_span / ((rows - 1) as f64)).to_radians();
        let dlon_rad = (lon_span / ((cols - 1) as f64)).to_radians();
        let post_dy_m = (dlat_rad * WGS84_SEMI_MAJOR_M).max(0.01);
        let post_dlon_rad_a = dlon_rad * WGS84_SEMI_MAJOR_M;

        let pyramid = MinMaxPyramid::build(rows, cols, &samples_i16);

        Ok(Self {
            key,
            rows,
            cols,
            min_lat_deg,
            max_lat_deg,
            min_lon_deg,
            max_lon_deg,
            inv_lat_span: 1.0 / lat_span,
            inv_lon_span: 1.0 / lon_span,
            post_dy_m,
            post_dlon_rad_a,
            base_offset_m: canonicalize_f64(base_offset_m),
            scale_m: canonicalize_f64(scale_m),
            min_alt_m,
            max_alt_m,
            flags,
            water_surface_m: canonicalize_f64(water_surface_f32 as f64),
            content_sha256: actual_sha,
            samples_i16,
            water_mask: water_mask_slice.to_vec(),
            pyramid,
        })
    }

    #[inline]
    pub fn key(&self) -> DemTileKey {
        self.key
    }

    #[inline]
    pub fn rows(&self) -> u32 {
        self.rows
    }

    #[inline]
    pub fn cols(&self) -> u32 {
        self.cols
    }

    #[inline]
    pub fn min_alt_m(&self) -> f64 {
        self.min_alt_m
    }

    #[inline]
    pub fn max_alt_m(&self) -> f64 {
        self.max_alt_m
    }

    #[inline]
    pub fn content_sha256(&self) -> [u8; 32] {
        self.content_sha256
    }

    #[inline]
    pub(crate) fn flags(&self) -> u8 {
        self.flags
    }

    #[inline]
    pub(crate) fn water_surface_m(&self) -> f64 {
        self.water_surface_m
    }

    /// Approximate horizontal post spacing in meters (minimum of meridional and mid-latitude zonal spacing).
    #[inline]
    pub fn approx_post_spacing_m(&self) -> f64 {
        let mid_lat_rad = (0.5 * (self.min_lat_deg + self.max_lat_deg)).to_radians();
        let dx_m = (self.post_dlon_rad_a * libm::cos(mid_lat_rad).max(0.05)).max(0.01);
        self.post_dy_m.min(dx_m)
    }

    /// Resident heap footprint in bytes (including `samples_i16`, `water_mask`, and `MinMaxPyramid`).
    #[inline]
    pub fn resident_bytes(&self) -> usize {
        core::mem::size_of::<Self>()
            + self.samples_i16.len() * 2
            + self.water_mask.len()
            + self.pyramid.resident_bytes()
    }

    #[inline]
    pub(crate) fn post_alt_m(&self, row: u32, col: u32) -> f64 {
        let idx = (row as usize) * (self.cols as usize) + (col as usize);
        self.base_offset_m + (self.samples_i16[idx] as f64) * self.scale_m
    }

    #[inline]
    fn post_is_water(&self, row: u32, col: u32) -> bool {
        if (self.flags & FLAG_ALL_WATER) != 0 {
            return true;
        }
        if (self.flags & FLAG_HAS_WATER_MASK) == 0 {
            return false;
        }
        let idx = (row as usize) * (self.cols as usize) + (col as usize);
        (self.water_mask[idx >> 3] & (1u8 << (idx & 7))) != 0
    }

    /// `O(1)` hierarchical Min-Max Quadtree query returning conservative `(min_terrain_alt_m, max_terrain_alt_m)`
    /// over any geodetic sub-rectangle `[lat_lo_deg..=lat_hi_deg, lon_lo_deg..=lon_hi_deg]` within this tile!
    pub fn region_min_max_alt_m(
        &self,
        lat_lo_deg: f64,
        lat_hi_deg: f64,
        lon_lo_deg: f64,
        lon_hi_deg: f64,
    ) -> (f64, f64) {
        let max_cell_r = self.rows - 2;
        let max_cell_c = self.cols - 2;

        let v0 = ((lat_lo_deg.clamp(self.min_lat_deg, self.max_lat_deg) - self.min_lat_deg)
            * self.inv_lat_span)
            .clamp(0.0, 1.0)
            * ((self.rows - 1) as f64);
        let v1 = ((lat_hi_deg.clamp(self.min_lat_deg, self.max_lat_deg) - self.min_lat_deg)
            * self.inv_lat_span)
            .clamp(0.0, 1.0)
            * ((self.rows - 1) as f64);
        let u0 = ((lon_lo_deg.clamp(self.min_lon_deg, self.max_lon_deg) - self.min_lon_deg)
            * self.inv_lon_span)
            .clamp(0.0, 1.0)
            * ((self.cols - 1) as f64);
        let u1 = ((lon_hi_deg.clamp(self.min_lon_deg, self.max_lon_deg) - self.min_lon_deg)
            * self.inv_lon_span)
            .clamp(0.0, 1.0)
            * ((self.cols - 1) as f64);

        let r0 = (libm::floor(v0) as u32).min(max_cell_r);
        let r1 = (libm::floor(v1) as u32).min(max_cell_r);
        let c0 = (libm::floor(u0) as u32).min(max_cell_c);
        let c1 = (libm::floor(u1) as u32).min(max_cell_c);

        let span = (r1 - r0).max(c1 - c0);

        // Direct small-footprint cell scan (`<= 2×2` cells = `<= 3×3` posts):
        if span <= 1 || self.pyramid.levels.is_empty() {
            let mut lo = i16::MAX;
            let mut hi = i16::MIN;
            let cols_usize = self.cols as usize;
            for pr in (r0 as usize)..=((r1 + 1) as usize) {
                let row_slice = &self.samples_i16[pr * cols_usize..pr * cols_usize + cols_usize];
                for &q in &row_slice[(c0 as usize)..=((c1 + 1) as usize)] {
                    if q < lo {
                        lo = q;
                    }
                    if q > hi {
                        hi = q;
                    }
                }
            }
            return (
                canonicalize_f64(self.base_offset_m + (lo as f64) * self.scale_m),
                canonicalize_f64(self.base_offset_m + (hi as f64) * self.scale_m),
            );
        }

        // Branchless `O(1)` mipmap level selection via hardware `ilog2`:
        // Level `idx` has `block_cells = 4 << idx`, so smallest `4 << idx >= span` (`span >= 2`)
        // is `(span - 1).ilog2().saturating_sub(1)`.
        let last_idx = self.pyramid.levels.len() - 1;
        let chosen = ((span - 1).ilog2().saturating_sub(1) as usize).min(last_idx);
        let lvl = &self.pyramid.levels[chosen];
        let br0 = (r0 >> lvl.shift).min(lvl.grid_rows - 1) as usize;
        let br1 = (r1 >> lvl.shift).min(lvl.grid_rows - 1) as usize;
        let bc0 = (c0 >> lvl.shift).min(lvl.grid_cols - 1) as usize;
        let bc1 = (c1 >> lvl.shift).min(lvl.grid_cols - 1) as usize;
        let gcols = lvl.grid_cols as usize;

        let mut lo = i16::MAX;
        let mut hi = i16::MIN;
        for br in br0..=br1 {
            for bc in bc0..=bc1 {
                let (n_lo, n_hi) = lvl.nodes[br * gcols + bc];
                if n_lo < lo {
                    lo = n_lo;
                }
                if n_hi > hi {
                    hi = n_hi;
                }
            }
        }

        (
            canonicalize_f64(self.base_offset_m + (lo as f64) * self.scale_m),
            canonicalize_f64(self.base_offset_m + (hi as f64) * self.scale_m),
        )
    }

    /// Bilinearly sample elevation, local surface slope (`rad`), and water presence at `lla`.
    pub fn sample_lla(&self, zone: SpaceZoneId, lla: LlaCoord) -> EnvSample {
        let lat_deg = lla.lat_deg().clamp(self.min_lat_deg, self.max_lat_deg);
        let mut lon_deg = lla.lon_deg();
        if lon_deg == 180.0 && self.max_lon_deg <= 180.0 && self.min_lon_deg < 0.0 {
            lon_deg = -180.0;
        }
        let lon_clamped = lon_deg.clamp(self.min_lon_deg, self.max_lon_deg);

        let max_r = self.rows - 1;
        let max_c = self.cols - 1;
        let v = ((lat_deg - self.min_lat_deg) * self.inv_lat_span).clamp(0.0, 1.0) * (max_r as f64);
        let u =
            ((lon_clamped - self.min_lon_deg) * self.inv_lon_span).clamp(0.0, 1.0) * (max_c as f64);

        let r0 = (libm::floor(v) as u32).min(max_r - 1);
        let c0 = (libm::floor(u) as u32).min(max_c - 1);
        let fy = (v - (r0 as f64)).clamp(0.0, 1.0);
        let fx = (u - (c0 as f64)).clamp(0.0, 1.0);

        let h00 = self.post_alt_m(r0, c0);
        let h10 = self.post_alt_m(r0, c0 + 1);
        let h01 = self.post_alt_m(r0 + 1, c0);
        let h11 = self.post_alt_m(r0 + 1, c0 + 1);

        let h_south = h00 + fx * (h10 - h00);
        let h_north = h01 + fx * (h11 - h01);
        let terrain_alt_m = canonicalize_f64(h_south + fy * (h_north - h_south));

        let cos_lat = libm::cos(lla.lat_rad()).max(1e-4);
        let dx_m = (self.post_dlon_rad_a * cos_lat).max(0.01);

        let dh_du = (1.0 - fy) * (h10 - h00) + fy * (h11 - h01);
        let dh_dv = (1.0 - fx) * (h01 - h00) + fx * (h11 - h10);
        let grad_mag = libm::hypot(dh_du / dx_m, dh_dv / self.post_dy_m);
        let surface_slope_rad = canonicalize_f32(libm::atan(grad_mag) as f32);

        let near_r = if fy < 0.5 { r0 } else { r0 + 1 };
        let near_c = if fx < 0.5 { c0 } else { c0 + 1 };
        let water_surface_alt_m = if self.post_is_water(near_r, near_c) {
            Some(self.water_surface_m)
        } else {
            None
        };

        let gnss_available = zone == SpaceZoneId::GLOBAL
            && water_surface_alt_m.is_none_or(|w| lla.alt_m() >= w - 0.5);

        EnvSample {
            terrain_alt_m,
            water_surface_alt_m,
            surface_slope_rad,
            visibility_factor: if water_surface_alt_m.is_some_and(|w| lla.alt_m() < w) {
                0.85
            } else {
                1.0
            },
            gnss_available,
            source: ElevationSource::AuthoritativeDem,
        }
    }
}

#[derive(Debug, Clone)]
struct MountedEntry {
    tile: Arc<DemTile>,
    lru_stamp: u64,
}

/// Multi-tile authoritative DEM store with strict byte-quota LRU eviction, hierarchical Min-Max
/// Quadtree LOS acceleration, and on-demand local cache directory loading.
#[derive(Debug)]
pub struct DemTileStore {
    tile_level: u8,
    max_quota_bytes: usize,
    resident_bytes: usize,
    clock_stamp: u64,
    tiles: BTreeMap<DemTileKey, MountedEntry>,
}

impl DemTileStore {
    /// Create an empty `DemTileStore` at geocell `tile_level` (`0` = `1° × 1°`) bounded by `max_quota_bytes`.
    pub fn try_new(tile_level: u8, max_quota_bytes: usize) -> Result<Self, SpatialError> {
        if tile_level > DemTileKey::MAX_LEVEL {
            return Err(SpatialError::InvalidDemTile {
                reason: "DemTileStore tile_level exceeds MAX_LEVEL (8)",
            });
        }
        if max_quota_bytes == 0 {
            return Err(SpatialError::DemQuotaExceeded {
                tile_bytes: 1,
                max_quota_bytes: 0,
            });
        }
        Ok(Self {
            tile_level,
            max_quota_bytes,
            resident_bytes: 0,
            clock_stamp: 0,
            tiles: BTreeMap::new(),
        })
    }

    #[inline]
    pub fn tile_level(&self) -> u8 {
        self.tile_level
    }

    #[inline]
    pub fn max_quota_bytes(&self) -> usize {
        self.max_quota_bytes
    }

    #[inline]
    pub fn resident_bytes(&self) -> usize {
        self.resident_bytes
    }

    #[inline]
    pub fn mounted_tile_count(&self) -> usize {
        self.tiles.len()
    }

    #[inline]
    pub fn contains_tile(&self, key: DemTileKey) -> bool {
        self.tiles.contains_key(&key)
    }

    #[inline]
    pub fn get_tile(&self, key: DemTileKey) -> Option<&Arc<DemTile>> {
        self.tiles.get(&key).map(|e| &e.tile)
    }

    /// Touch a mounted tile's LRU timestamp (call at tick boundaries for active theater tiles).
    pub fn touch_tile(&mut self, key: DemTileKey) -> bool {
        if let Some(entry) = self.tiles.get_mut(&key) {
            self.clock_stamp += 1;
            entry.lru_stamp = self.clock_stamp;
            true
        } else {
            false
        }
    }

    /// Mount an already-verified `DemTile`, evicting least-recently-used tiles to stay strictly
    /// within `max_quota_bytes`. Returns the list of evicted `DemTileKey`s.
    pub fn mount_tile(&mut self, tile: DemTile) -> Result<Vec<DemTileKey>, SpatialError> {
        if tile.key().level() != self.tile_level {
            return Err(SpatialError::InvalidDemTile {
                reason: "DemTile level does not match DemTileStore tile_level",
            });
        }
        let needed = tile.resident_bytes();
        if needed > self.max_quota_bytes {
            return Err(SpatialError::DemQuotaExceeded {
                tile_bytes: needed,
                max_quota_bytes: self.max_quota_bytes,
            });
        }

        if let Some(old) = self.tiles.remove(&tile.key()) {
            self.resident_bytes -= old.tile.resident_bytes();
        }

        let mut evicted = Vec::new();
        while self.resident_bytes + needed > self.max_quota_bytes {
            let victim_key = self
                .tiles
                .iter()
                .min_by_key(|(_, entry)| entry.lru_stamp)
                .map(|(&k, _)| k)
                .expect("resident_bytes > 0 implies non-empty tiles map");
            let removed = self.tiles.remove(&victim_key).unwrap();
            self.resident_bytes -= removed.tile.resident_bytes();
            evicted.push(victim_key);
        }

        self.clock_stamp += 1;
        let key = tile.key();
        self.resident_bytes += needed;
        self.tiles.insert(
            key,
            MountedEntry {
                tile: Arc::new(tile),
                lru_stamp: self.clock_stamp,
            },
        );
        Ok(evicted)
    }

    /// Verify and mount raw `.ourdem` bytes in one step.
    pub fn mount_ourdem_bytes(
        &mut self,
        bytes: &[u8],
        expected_sha256: Option<[u8; 32]>,
    ) -> Result<(DemTileKey, Vec<DemTileKey>), SpatialError> {
        let tile = DemTile::from_ourdem_bytes(bytes, expected_sha256)?;
        let key = tile.key();
        let evicted = self.mount_tile(tile)?;
        Ok((key, evicted))
    }

    /// On-demand local disk cache loader (called outside the hot tick loop): reads
    /// `{cache_dir}/{key.canonical_filename()}`, verifies SHA-256 integrity, and mounts into LRU.
    pub fn load_tile_from_cache_dir(
        &mut self,
        cache_dir: &Path,
        key: DemTileKey,
        expected_sha256: Option<[u8; 32]>,
    ) -> Result<bool, SpatialError> {
        if key.level() != self.tile_level {
            return Err(SpatialError::InvalidDemTile {
                reason: "requested DemTileKey level does not match DemTileStore tile_level",
            });
        }
        let path = cache_dir.join(key.canonical_filename());
        let bytes = match std::fs::read(&path) {
            Ok(b) => b,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(false),
            Err(_) => {
                return Err(SpatialError::InvalidDemTile {
                    reason: "I/O error reading .ourdem file from local cache directory",
                });
            }
        };
        let tile = DemTile::from_ourdem_bytes(&bytes, expected_sha256)?;
        if tile.key() != key {
            return Err(SpatialError::InvalidDemTile {
                reason: ".ourdem header DemTileKey does not match cache filename key",
            });
        }
        self.mount_tile(tile)?;
        Ok(true)
    }
}

impl EnvProvider for DemTileStore {
    fn query_env(
        &self,
        zone: SpaceZoneId,
        pos_ecef: EcefPos,
        sim_time_sec: f64,
    ) -> Result<EnvSample, SpatialError> {
        if !sim_time_sec.is_finite() {
            return Err(SpatialError::NonFiniteCoordinate);
        }
        let lla = ecef_to_lla(pos_ecef)?;
        let key = DemTileKey::from_lla(lla, self.tile_level)?;

        if let Some(entry) = self.tiles.get(&key) {
            Ok(entry.tile.sample_lla(zone, lla))
        } else {
            Ok(EnvSample {
                terrain_alt_m: 0.0,
                water_surface_alt_m: Some(0.0),
                surface_slope_rad: 0.0,
                visibility_factor: 1.0,
                gnss_available: zone == SpaceZoneId::GLOBAL,
                source: ElevationSource::FallbackContour { missing_tile: key },
            })
        }
    }

    fn query_los(
        &self,
        zone_a: SpaceZoneId,
        origin_ecef: EcefPos,
        zone_b: SpaceZoneId,
        target_ecef: EcefPos,
        sim_time_sec: f64,
    ) -> Result<LosResult, SpatialError> {
        query_los_quadtree(self, zone_a, origin_ecef, zone_b, target_ecef, sim_time_sec)
    }
}
