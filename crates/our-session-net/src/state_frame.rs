//! Compact little-endian 56B `StateFrame` binary codec for QUIC Unreliable `Datagram`
//! (`proto/README.md §2`, `DESIGN_RATIONALE_AND_VERIFICATION.md §2.1`, `ROADMAP.md §1.3a`).
//!
//! Layout invariants:
//! - Header: 24 bytes (`magic = b"OURS"` = `0x5352_554F` LE, `flags`, `record_count <= 20`,
//!   `tick`, `frame_seq`, `reserved_crc32`).
//! - Record: 56 bytes (`UnitMotionRecord` when `flags & 1 == 0`, `ClusterMotionRecord` when
//!   `flags & 1 == 1`).
//! - Total datagram size: `24 + record_count * 56 <= 1,144 bytes < 1,200 bytes` (zero IP fragmentation).
//! - Zero `unsafe`: all encoding/decoding uses explicit slice indexing and `from_le_bytes` / `to_le_bytes`.

use glam::Quat;

use our_schema::{EchelonLevel, OrgId};
use our_sim_kernel::{ActiveControlMode, InfoKind, LinkState, ProjectedTrackObservation};
use our_spatial::{
    canonicalize_f32, canonicalize_f64, pack_quat_i16, unpack_quat_i16, EcefPos, SpaceZoneId,
};

use crate::SessionError;

/// Exact 4-byte ASCII wire magic `b"OURS"` (`[0x4F, 0x55, 0x52, 0x53]`).
pub const STATE_FRAME_MAGIC_BYTES: [u8; 4] = *b"OURS";

/// Little-endian `u32` representation of `b"OURS"` (`0x5352_554F`).
pub const STATE_FRAME_MAGIC_LE_U32: u32 = u32::from_le_bytes(STATE_FRAME_MAGIC_BYTES);

/// Fixed `StateFrameHeader` byte length (`proto/README.md §2.1`).
pub const STATE_FRAME_HEADER_BYTES: usize = 24;

/// Fixed `UnitMotionRecord` / `ClusterMotionRecord` byte length (`proto/README.md §2.2–§2.3`).
pub const STATE_FRAME_RECORD_BYTES: usize = 56;

/// Maximum records per `StateFrame` datagram (`24 + 20 * 56 = 1144 < 1200 B`).
pub const MAX_RECORDS_PER_FRAME: usize = 20;

/// Strict IP-fragmentation-free QUIC Datagram ceiling (`proto/README.md §2`).
pub const MAX_DATAGRAM_BYTES: usize = 1_200;

const FLAG_IS_CLUSTER: u16 = 1 << 0;
const FLAG_IS_REPLAY: u16 = 1 << 1;
const FLAGS_KNOWN_MASK: u16 = FLAG_IS_CLUSTER | FLAG_IS_REPLAY;

/// Wire `LinkState` values matching `proto::LinkState` (`0..=3`, 2 bits in `packed_status`).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WireLinkState {
    Unspecified = 0,
    Connected = 1,
    Degraded = 2,
    Lost = 3,
}

impl WireLinkState {
    #[inline]
    pub const fn from_kernel(opt: Option<LinkState>) -> Self {
        match opt {
            None => Self::Unspecified,
            Some(LinkState::Connected) => Self::Connected,
            Some(LinkState::Degraded) => Self::Degraded,
            Some(LinkState::Lost) => Self::Lost,
        }
    }

    #[inline]
    pub const fn to_kernel(self) -> Option<LinkState> {
        match self {
            Self::Unspecified => None,
            Self::Connected => Some(LinkState::Connected),
            Self::Degraded => Some(LinkState::Degraded),
            Self::Lost => Some(LinkState::Lost),
        }
    }

    #[inline]
    fn try_from_bits(bits: u32) -> Result<Self, SessionError> {
        match bits {
            0 => Ok(Self::Unspecified),
            1 => Ok(Self::Connected),
            2 => Ok(Self::Degraded),
            3 => Ok(Self::Lost),
            _ => Err(SessionError::InvalidStateFrame {
                reason: "invalid LinkState bits in UnitMotionRecord.packed_status",
            }),
        }
    }
}

/// Wire `ActiveControlMode` values matching `proto::ActiveControlMode` (`0..=4`, 3 bits).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WireControlMode {
    Unspecified = 0,
    ScriptedBot = 1,
    OnboardAI = 2,
    SimulatedOperatorAI = 3,
    HumanRemote = 4,
}

impl WireControlMode {
    #[inline]
    pub const fn from_kernel(opt: Option<ActiveControlMode>) -> Self {
        match opt {
            None => Self::Unspecified,
            Some(ActiveControlMode::ScriptedBot) => Self::ScriptedBot,
            Some(ActiveControlMode::OnboardAI) => Self::OnboardAI,
            Some(ActiveControlMode::SimulatedOperatorAI) => Self::SimulatedOperatorAI,
            Some(ActiveControlMode::HumanRemote) => Self::HumanRemote,
        }
    }

    #[inline]
    pub const fn to_kernel(self) -> Option<ActiveControlMode> {
        match self {
            Self::Unspecified => None,
            Self::ScriptedBot => Some(ActiveControlMode::ScriptedBot),
            Self::OnboardAI => Some(ActiveControlMode::OnboardAI),
            Self::SimulatedOperatorAI => Some(ActiveControlMode::SimulatedOperatorAI),
            Self::HumanRemote => Some(ActiveControlMode::HumanRemote),
        }
    }

    #[inline]
    fn try_from_bits(bits: u32) -> Result<Self, SessionError> {
        match bits {
            0 => Ok(Self::Unspecified),
            1 => Ok(Self::ScriptedBot),
            2 => Ok(Self::OnboardAI),
            3 => Ok(Self::SimulatedOperatorAI),
            4 => Ok(Self::HumanRemote),
            _ => Err(SessionError::InvalidStateFrame {
                reason: "invalid ActiveControlMode bits in UnitMotionRecord.packed_status",
            }),
        }
    }
}

/// Wire `InfoKind` values matching `proto::InfoKind` (`0..=6`, 3 bits).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WireInfoKind {
    Unspecified = 0,
    Actual = 1,
    Observed = 2,
    Reported = 3,
    Estimated = 4,
    Historical = 5,
    Annotation = 6,
}

impl WireInfoKind {
    #[inline]
    pub const fn from_kernel(kind: InfoKind) -> Self {
        match kind {
            InfoKind::Actual => Self::Actual,
            InfoKind::Observed => Self::Observed,
            InfoKind::Reported => Self::Reported,
            InfoKind::Estimated => Self::Estimated,
            InfoKind::Historical => Self::Historical,
            InfoKind::Annotation => Self::Annotation,
        }
    }

    #[inline]
    pub const fn to_kernel(self) -> Option<InfoKind> {
        match self {
            Self::Unspecified => None,
            Self::Actual => Some(InfoKind::Actual),
            Self::Observed => Some(InfoKind::Observed),
            Self::Reported => Some(InfoKind::Reported),
            Self::Estimated => Some(InfoKind::Estimated),
            Self::Historical => Some(InfoKind::Historical),
            Self::Annotation => Some(InfoKind::Annotation),
        }
    }

    #[inline]
    fn try_from_bits(bits: u32) -> Result<Self, SessionError> {
        match bits {
            0 => Ok(Self::Unspecified),
            1 => Ok(Self::Actual),
            2 => Ok(Self::Observed),
            3 => Ok(Self::Reported),
            4 => Ok(Self::Estimated),
            5 => Ok(Self::Historical),
            6 => Ok(Self::Annotation),
            _ => Err(SessionError::InvalidStateFrame {
                reason: "invalid InfoKind bits in packed status",
            }),
        }
    }
}

/// Wire `EchelonLevel` values matching `proto::EchelonLevel` (`0..=10`, 4 bits).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WireEchelonLevel {
    Unspecified = 0,
    Individual = 1,
    Squad = 2,
    Platoon = 3,
    Company = 4,
    Battalion = 5,
    Regiment = 6,
    Brigade = 7,
    Division = 8,
    Corps = 9,
    Theater = 10,
}

impl WireEchelonLevel {
    #[inline]
    pub const fn from_schema(level: EchelonLevel) -> Self {
        match level {
            EchelonLevel::Individual => Self::Individual,
            EchelonLevel::Squad => Self::Squad,
            EchelonLevel::Platoon => Self::Platoon,
            EchelonLevel::Company => Self::Company,
            EchelonLevel::Battalion => Self::Battalion,
            EchelonLevel::Regiment => Self::Regiment,
            EchelonLevel::Brigade => Self::Brigade,
            EchelonLevel::Division => Self::Division,
            EchelonLevel::Corps => Self::Corps,
            EchelonLevel::Theater => Self::Theater,
        }
    }

    #[inline]
    pub const fn to_schema(self) -> Option<EchelonLevel> {
        match self {
            Self::Unspecified => None,
            Self::Individual => Some(EchelonLevel::Individual),
            Self::Squad => Some(EchelonLevel::Squad),
            Self::Platoon => Some(EchelonLevel::Platoon),
            Self::Company => Some(EchelonLevel::Company),
            Self::Battalion => Some(EchelonLevel::Battalion),
            Self::Regiment => Some(EchelonLevel::Regiment),
            Self::Brigade => Some(EchelonLevel::Brigade),
            Self::Division => Some(EchelonLevel::Division),
            Self::Corps => Some(EchelonLevel::Corps),
            Self::Theater => Some(EchelonLevel::Theater),
        }
    }

    #[inline]
    fn try_from_bits(bits: u32) -> Result<Self, SessionError> {
        match bits {
            0 => Ok(Self::Unspecified),
            1 => Ok(Self::Individual),
            2 => Ok(Self::Squad),
            3 => Ok(Self::Platoon),
            4 => Ok(Self::Company),
            5 => Ok(Self::Battalion),
            6 => Ok(Self::Regiment),
            7 => Ok(Self::Brigade),
            8 => Ok(Self::Division),
            9 => Ok(Self::Corps),
            10 => Ok(Self::Theater),
            _ => Err(SessionError::InvalidStateFrame {
                reason: "invalid EchelonLevel bits in ClusterMotionRecord.packed_summary",
            }),
        }
    }
}

/// Fixed 24-byte `StateFrameHeader` (`proto/README.md §2.1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StateFrameHeader {
    pub is_cluster: bool,
    pub is_replay_frame: bool,
    pub record_count: u16,
    pub tick: u64,
    pub frame_seq: u32,
    pub reserved_crc32: u32,
}

impl StateFrameHeader {
    #[inline]
    pub const fn flags(self) -> u16 {
        let mut f = 0u16;
        if self.is_cluster {
            f |= FLAG_IS_CLUSTER;
        }
        if self.is_replay_frame {
            f |= FLAG_IS_REPLAY;
        }
        f
    }

    pub fn write_to(&self, dst: &mut [u8]) -> Result<(), SessionError> {
        if dst.len() < STATE_FRAME_HEADER_BYTES {
            return Err(SessionError::InvalidStateFrame {
                reason: "buffer smaller than 24-byte StateFrameHeader",
            });
        }
        if (self.record_count as usize) > MAX_RECORDS_PER_FRAME {
            return Err(SessionError::InvalidStateFrame {
                reason: "StateFrameHeader.record_count exceeds MAX_RECORDS_PER_FRAME (20)",
            });
        }
        dst[0..4].copy_from_slice(&STATE_FRAME_MAGIC_BYTES);
        dst[4..6].copy_from_slice(&self.flags().to_le_bytes());
        dst[6..8].copy_from_slice(&self.record_count.to_le_bytes());
        dst[8..16].copy_from_slice(&self.tick.to_le_bytes());
        dst[16..20].copy_from_slice(&self.frame_seq.to_le_bytes());
        dst[20..24].copy_from_slice(&self.reserved_crc32.to_le_bytes());
        Ok(())
    }

    pub fn read_from(src: &[u8]) -> Result<Self, SessionError> {
        if src.len() < STATE_FRAME_HEADER_BYTES {
            return Err(SessionError::InvalidStateFrame {
                reason: "datagram shorter than 24-byte StateFrameHeader",
            });
        }
        let magic = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        if magic != STATE_FRAME_MAGIC_LE_U32 {
            return Err(SessionError::InvalidStateFrame {
                reason: "invalid StateFrameHeader magic (expected ASCII OURS)",
            });
        }
        let flags = u16::from_le_bytes([src[4], src[5]]);
        if (flags & !FLAGS_KNOWN_MASK) != 0 {
            return Err(SessionError::InvalidStateFrame {
                reason: "unknown reserved flag bits set in StateFrameHeader",
            });
        }
        let record_count = u16::from_le_bytes([src[6], src[7]]);
        if (record_count as usize) > MAX_RECORDS_PER_FRAME {
            return Err(SessionError::InvalidStateFrame {
                reason: "StateFrameHeader.record_count exceeds MAX_RECORDS_PER_FRAME (20)",
            });
        }
        let tick = u64::from_le_bytes([
            src[8], src[9], src[10], src[11], src[12], src[13], src[14], src[15],
        ]);
        let frame_seq = u32::from_le_bytes([src[16], src[17], src[18], src[19]]);
        let reserved_crc32 = u32::from_le_bytes([src[20], src[21], src[22], src[23]]);

        Ok(Self {
            is_cluster: (flags & FLAG_IS_CLUSTER) != 0,
            is_replay_frame: (flags & FLAG_IS_REPLAY) != 0,
            record_count,
            tick,
            frame_seq,
            reserved_crc32,
        })
    }
}

/// Fixed 56-byte individual unit motion record (`proto/README.md §2.2`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UnitMotionRecord {
    pub track_or_entity_id: u64,
    pub pos_ecef: EcefPos,
    pub vel_ecef_mps: [f32; 3],
    pub ori_quat_i16: [i16; 4],
    pub health_u8: u8,
    pub link_state: WireLinkState,
    pub control_mode: WireControlMode,
    pub info_kind: WireInfoKind,
    pub space_zone_u8: u8,
}

impl UnitMotionRecord {
    /// Construct and validate a `UnitMotionRecord` from canonical components.
    ///
    /// Fails fast if `track_or_entity_id == 0`, velocity has `NaN/Inf`, or `space_zone.0 > 255`.
    #[allow(clippy::too_many_arguments)]
    pub fn try_new(
        track_or_entity_id: u64,
        pos_ecef: EcefPos,
        vel_ecef_mps: [f32; 3],
        ori_quat: Quat,
        health_ratio: f32,
        link_state: WireLinkState,
        control_mode: WireControlMode,
        info_kind: WireInfoKind,
        space_zone: SpaceZoneId,
    ) -> Result<Self, SessionError> {
        if track_or_entity_id == 0 {
            return Err(SessionError::InvalidStateFrame {
                reason: "UnitMotionRecord.track_or_entity_id must be >= 1",
            });
        }
        if !vel_ecef_mps.iter().all(|v| v.is_finite()) {
            return Err(SessionError::InvalidStateFrame {
                reason: "UnitMotionRecord velocity contains NaN or Infinity",
            });
        }
        if !health_ratio.is_finite() {
            return Err(SessionError::InvalidStateFrame {
                reason: "UnitMotionRecord health_ratio must be finite",
            });
        }
        let space_zone_u8 = u8::try_from(space_zone.0).map_err(|_| SessionError::InvalidStateFrame {
            reason: "SpaceZoneId exceeds 8-bit UnitMotionRecord packed_status range (0..=255)",
        })?;
        let health_u8 = libm::roundf(health_ratio.clamp(0.0, 1.0) * 255.0) as u8;
        let ori_quat_i16 = pack_quat_i16(ori_quat);

        Ok(Self {
            track_or_entity_id,
            pos_ecef,
            vel_ecef_mps: [
                canonicalize_f32(vel_ecef_mps[0]),
                canonicalize_f32(vel_ecef_mps[1]),
                canonicalize_f32(vel_ecef_mps[2]),
            ],
            ori_quat_i16,
            health_u8,
            link_state,
            control_mode,
            info_kind,
            space_zone_u8,
        })
    }

    /// Construct a leak-safe `UnitMotionRecord` from a per-faction [`ProjectedTrackObservation`]
    /// (`AC-027` — `truth_entity_id` is physically absent from `ProjectedTrackObservation`).
    pub fn from_projected_track(obs: &ProjectedTrackObservation) -> Result<Self, SessionError> {
        let vel = [
            obs.est_vel_ecef[0] as f32,
            obs.est_vel_ecef[1] as f32,
            obs.est_vel_ecef[2] as f32,
        ];
        Self::try_new(
            obs.track_or_entity_id,
            obs.est_transform.pos_ecef(),
            vel,
            obs.est_transform.ori_quat(),
            // Non-actual enemy tracks never leak internal structural health/comms/control state.
            0.0,
            WireLinkState::Unspecified,
            WireControlMode::Unspecified,
            WireInfoKind::from_kernel(obs.info_kind),
            obs.est_transform.space_zone(),
        )
    }

    /// Unpack the quantized attitude back into a canonical unit `Quat`.
    #[inline]
    pub fn unpack_ori_quat(&self) -> Result<Quat, SessionError> {
        Ok(unpack_quat_i16(self.ori_quat_i16)?)
    }

    /// Pack bitfields into the 32-bit `packed_status` word (`proto/README.md §2.2`).
    #[inline]
    pub const fn packed_status(&self) -> u32 {
        (self.health_u8 as u32)
            | ((self.link_state as u32) << 8)
            | ((self.control_mode as u32) << 10)
            | ((self.info_kind as u32) << 13)
            | ((self.space_zone_u8 as u32) << 16)
    }

    pub fn write_to(&self, dst: &mut [u8]) -> Result<(), SessionError> {
        if dst.len() < STATE_FRAME_RECORD_BYTES {
            return Err(SessionError::InvalidStateFrame {
                reason: "buffer smaller than 56-byte UnitMotionRecord",
            });
        }
        dst[0..8].copy_from_slice(&self.track_or_entity_id.to_le_bytes());
        dst[8..16].copy_from_slice(&canonicalize_f64(self.pos_ecef.x()).to_le_bytes());
        dst[16..24].copy_from_slice(&canonicalize_f64(self.pos_ecef.y()).to_le_bytes());
        dst[24..32].copy_from_slice(&canonicalize_f64(self.pos_ecef.z()).to_le_bytes());
        dst[32..36].copy_from_slice(&canonicalize_f32(self.vel_ecef_mps[0]).to_le_bytes());
        dst[36..40].copy_from_slice(&canonicalize_f32(self.vel_ecef_mps[1]).to_le_bytes());
        dst[40..44].copy_from_slice(&canonicalize_f32(self.vel_ecef_mps[2]).to_le_bytes());
        dst[44..46].copy_from_slice(&self.ori_quat_i16[0].to_le_bytes());
        dst[46..48].copy_from_slice(&self.ori_quat_i16[1].to_le_bytes());
        dst[48..50].copy_from_slice(&self.ori_quat_i16[2].to_le_bytes());
        dst[50..52].copy_from_slice(&self.ori_quat_i16[3].to_le_bytes());
        dst[52..56].copy_from_slice(&self.packed_status().to_le_bytes());
        Ok(())
    }

    pub fn read_from(src: &[u8]) -> Result<Self, SessionError> {
        if src.len() < STATE_FRAME_RECORD_BYTES {
            return Err(SessionError::InvalidStateFrame {
                reason: "slice shorter than 56-byte UnitMotionRecord",
            });
        }
        let track_or_entity_id = u64::from_le_bytes(slice8(src, 0));
        if track_or_entity_id == 0 {
            return Err(SessionError::InvalidStateFrame {
                reason: "UnitMotionRecord.track_or_entity_id cannot be 0",
            });
        }
        let pos_ecef = EcefPos::try_new(
            f64::from_le_bytes(slice8(src, 8)),
            f64::from_le_bytes(slice8(src, 16)),
            f64::from_le_bytes(slice8(src, 24)),
        )?;
        let vx = f32::from_le_bytes(slice4(src, 32));
        let vy = f32::from_le_bytes(slice4(src, 36));
        let vz = f32::from_le_bytes(slice4(src, 40));
        if !vx.is_finite() || !vy.is_finite() || !vz.is_finite() {
            return Err(SessionError::InvalidStateFrame {
                reason: "decoded UnitMotionRecord velocity is non-finite",
            });
        }
        let ori_quat_i16 = [
            i16::from_le_bytes([src[44], src[45]]),
            i16::from_le_bytes([src[46], src[47]]),
            i16::from_le_bytes([src[48], src[49]]),
            i16::from_le_bytes([src[50], src[51]]),
        ];
        // Validate quaternion is non-degenerate upon decode.
        let _ = unpack_quat_i16(ori_quat_i16)?;

        let packed = u32::from_le_bytes(slice4(src, 52));
        if (packed >> 24) != 0 {
            return Err(SessionError::InvalidStateFrame {
                reason: "non-zero reserved bits 24..31 in UnitMotionRecord.packed_status",
            });
        }
        let health_u8 = (packed & 0xFF) as u8;
        let link_state = WireLinkState::try_from_bits((packed >> 8) & 0x03)?;
        let control_mode = WireControlMode::try_from_bits((packed >> 10) & 0x07)?;
        let info_kind = WireInfoKind::try_from_bits((packed >> 13) & 0x07)?;
        let space_zone_u8 = ((packed >> 16) & 0xFF) as u8;

        Ok(Self {
            track_or_entity_id,
            pos_ecef,
            vel_ecef_mps: [canonicalize_f32(vx), canonicalize_f32(vy), canonicalize_f32(vz)],
            ori_quat_i16,
            health_u8,
            link_state,
            control_mode,
            info_kind,
            space_zone_u8,
        })
    }
}

/// Fixed 56-byte organizational cluster motion record (`proto/README.md §2.3`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClusterMotionRecord {
    pub org_id: OrgId,
    pub centroid_ecef: EcefPos,
    pub mean_vel_ecef_mps: [f32; 3],
    pub dispersion_radius_m: f32,
    pub active_member_count: u32,
    pub avg_health_u8: u8,
    pub echelon: WireEchelonLevel,
    pub info_kind: WireInfoKind,
}

impl ClusterMotionRecord {
    #[allow(clippy::too_many_arguments)]
    pub fn try_new(
        org_id: OrgId,
        centroid_ecef: EcefPos,
        mean_vel_ecef_mps: [f32; 3],
        dispersion_radius_m: f32,
        active_member_count: u32,
        avg_health_ratio: f32,
        echelon: WireEchelonLevel,
        info_kind: WireInfoKind,
    ) -> Result<Self, SessionError> {
        if !mean_vel_ecef_mps.iter().all(|v| v.is_finite()) {
            return Err(SessionError::InvalidStateFrame {
                reason: "ClusterMotionRecord mean velocity contains NaN or Infinity",
            });
        }
        if !dispersion_radius_m.is_finite() || dispersion_radius_m < 0.0 {
            return Err(SessionError::InvalidStateFrame {
                reason: "ClusterMotionRecord.dispersion_radius_m must be finite and >= 0",
            });
        }
        if !avg_health_ratio.is_finite() {
            return Err(SessionError::InvalidStateFrame {
                reason: "ClusterMotionRecord avg_health_ratio must be finite",
            });
        }
        Ok(Self {
            org_id,
            centroid_ecef,
            mean_vel_ecef_mps: [
                canonicalize_f32(mean_vel_ecef_mps[0]),
                canonicalize_f32(mean_vel_ecef_mps[1]),
                canonicalize_f32(mean_vel_ecef_mps[2]),
            ],
            dispersion_radius_m: canonicalize_f32(dispersion_radius_m),
            active_member_count,
            avg_health_u8: libm::roundf(avg_health_ratio.clamp(0.0, 1.0) * 255.0) as u8,
            echelon,
            info_kind,
        })
    }

    #[inline]
    pub const fn packed_summary(&self) -> u32 {
        (self.avg_health_u8 as u32)
            | ((self.echelon as u32) << 8)
            | ((self.info_kind as u32) << 12)
    }

    pub fn write_to(&self, dst: &mut [u8]) -> Result<(), SessionError> {
        if dst.len() < STATE_FRAME_RECORD_BYTES {
            return Err(SessionError::InvalidStateFrame {
                reason: "buffer smaller than 56-byte ClusterMotionRecord",
            });
        }
        dst[0..8].copy_from_slice(&self.org_id.as_u64().to_le_bytes());
        dst[8..16].copy_from_slice(&canonicalize_f64(self.centroid_ecef.x()).to_le_bytes());
        dst[16..24].copy_from_slice(&canonicalize_f64(self.centroid_ecef.y()).to_le_bytes());
        dst[24..32].copy_from_slice(&canonicalize_f64(self.centroid_ecef.z()).to_le_bytes());
        dst[32..36].copy_from_slice(&canonicalize_f32(self.mean_vel_ecef_mps[0]).to_le_bytes());
        dst[36..40].copy_from_slice(&canonicalize_f32(self.mean_vel_ecef_mps[1]).to_le_bytes());
        dst[40..44].copy_from_slice(&canonicalize_f32(self.mean_vel_ecef_mps[2]).to_le_bytes());
        dst[44..48].copy_from_slice(&canonicalize_f32(self.dispersion_radius_m).to_le_bytes());
        dst[48..52].copy_from_slice(&self.active_member_count.to_le_bytes());
        dst[52..56].copy_from_slice(&self.packed_summary().to_le_bytes());
        Ok(())
    }

    pub fn read_from(src: &[u8]) -> Result<Self, SessionError> {
        if src.len() < STATE_FRAME_RECORD_BYTES {
            return Err(SessionError::InvalidStateFrame {
                reason: "slice shorter than 56-byte ClusterMotionRecord",
            });
        }
        let org_id = OrgId::try_new(u64::from_le_bytes(slice8(src, 0)))?;
        let centroid_ecef = EcefPos::try_new(
            f64::from_le_bytes(slice8(src, 8)),
            f64::from_le_bytes(slice8(src, 16)),
            f64::from_le_bytes(slice8(src, 24)),
        )?;
        let vx = f32::from_le_bytes(slice4(src, 32));
        let vy = f32::from_le_bytes(slice4(src, 36));
        let vz = f32::from_le_bytes(slice4(src, 40));
        let dispersion_radius_m = f32::from_le_bytes(slice4(src, 44));
        if !vx.is_finite()
            || !vy.is_finite()
            || !vz.is_finite()
            || !dispersion_radius_m.is_finite()
            || dispersion_radius_m < 0.0
        {
            return Err(SessionError::InvalidStateFrame {
                reason: "decoded ClusterMotionRecord velocity or dispersion_radius_m is invalid",
            });
        }
        let active_member_count = u32::from_le_bytes(slice4(src, 48));
        let packed = u32::from_le_bytes(slice4(src, 52));
        if (packed >> 15) != 0 {
            return Err(SessionError::InvalidStateFrame {
                reason: "non-zero reserved bits 15..31 in ClusterMotionRecord.packed_summary",
            });
        }
        let avg_health_u8 = (packed & 0xFF) as u8;
        let echelon = WireEchelonLevel::try_from_bits((packed >> 8) & 0x0F)?;
        let info_kind = WireInfoKind::try_from_bits((packed >> 12) & 0x07)?;

        Ok(Self {
            org_id,
            centroid_ecef,
            mean_vel_ecef_mps: [canonicalize_f32(vx), canonicalize_f32(vy), canonicalize_f32(vz)],
            dispersion_radius_m: canonicalize_f32(dispersion_radius_m),
            active_member_count,
            avg_health_u8,
            echelon,
            info_kind,
        })
    }
}

/// Complete high-frequency `StateFrame` QUIC Datagram payload (`<= 1,144 bytes`).
#[derive(Debug, Clone, PartialEq)]
pub enum StateFrame {
    Unit {
        is_replay_frame: bool,
        tick: u64,
        frame_seq: u32,
        reserved_crc32: u32,
        records: Vec<UnitMotionRecord>,
    },
    Cluster {
        is_replay_frame: bool,
        tick: u64,
        frame_seq: u32,
        reserved_crc32: u32,
        records: Vec<ClusterMotionRecord>,
    },
}

impl StateFrame {
    pub fn encode_into(&self, out: &mut Vec<u8>) -> Result<(), SessionError> {
        let (is_cluster, is_replay_frame, tick, frame_seq, reserved_crc32, count) = match self {
            Self::Unit {
                is_replay_frame,
                tick,
                frame_seq,
                reserved_crc32,
                records,
            } => (
                false,
                *is_replay_frame,
                *tick,
                *frame_seq,
                *reserved_crc32,
                records.len(),
            ),
            Self::Cluster {
                is_replay_frame,
                tick,
                frame_seq,
                reserved_crc32,
                records,
            } => (
                true,
                *is_replay_frame,
                *tick,
                *frame_seq,
                *reserved_crc32,
                records.len(),
            ),
        };
        if count > MAX_RECORDS_PER_FRAME {
            return Err(SessionError::InvalidStateFrame {
                reason: "StateFrame record count exceeds MAX_RECORDS_PER_FRAME (20)",
            });
        }
        let header = StateFrameHeader {
            is_cluster,
            is_replay_frame,
            record_count: count as u16,
            tick,
            frame_seq,
            reserved_crc32,
        };
        let total = STATE_FRAME_HEADER_BYTES + count * STATE_FRAME_RECORD_BYTES;
        debug_assert!(total <= MAX_DATAGRAM_BYTES);

        out.clear();
        out.resize(total, 0);
        header.write_to(&mut out[..STATE_FRAME_HEADER_BYTES])?;

        match self {
            Self::Unit { records, .. } => {
                for (i, rec) in records.iter().enumerate() {
                    let start = STATE_FRAME_HEADER_BYTES + i * STATE_FRAME_RECORD_BYTES;
                    rec.write_to(&mut out[start..start + STATE_FRAME_RECORD_BYTES])?;
                }
            }
            Self::Cluster { records, .. } => {
                for (i, rec) in records.iter().enumerate() {
                    let start = STATE_FRAME_HEADER_BYTES + i * STATE_FRAME_RECORD_BYTES;
                    rec.write_to(&mut out[start..start + STATE_FRAME_RECORD_BYTES])?;
                }
            }
        }
        Ok(())
    }

    pub fn to_bytes(&self) -> Result<Vec<u8>, SessionError> {
        let mut buf = Vec::new();
        self.encode_into(&mut buf)?;
        Ok(buf)
    }

    pub fn from_bytes(src: &[u8]) -> Result<Self, SessionError> {
        if src.len() > MAX_DATAGRAM_BYTES {
            return Err(SessionError::InvalidStateFrame {
                reason: "datagram exceeds 1200-byte StateFrame ceiling",
            });
        }
        let header = StateFrameHeader::read_from(src)?;
        let expected_len =
            STATE_FRAME_HEADER_BYTES + (header.record_count as usize) * STATE_FRAME_RECORD_BYTES;
        if src.len() != expected_len {
            return Err(SessionError::InvalidStateFrame {
                reason: "datagram length does not match 24 + record_count * 56",
            });
        }

        if header.is_cluster {
            let mut records = Vec::with_capacity(header.record_count as usize);
            for i in 0..(header.record_count as usize) {
                let start = STATE_FRAME_HEADER_BYTES + i * STATE_FRAME_RECORD_BYTES;
                records.push(ClusterMotionRecord::read_from(
                    &src[start..start + STATE_FRAME_RECORD_BYTES],
                )?);
            }
            Ok(Self::Cluster {
                is_replay_frame: header.is_replay_frame,
                tick: header.tick,
                frame_seq: header.frame_seq,
                reserved_crc32: header.reserved_crc32,
                records,
            })
        } else {
            let mut records = Vec::with_capacity(header.record_count as usize);
            for i in 0..(header.record_count as usize) {
                let start = STATE_FRAME_HEADER_BYTES + i * STATE_FRAME_RECORD_BYTES;
                records.push(UnitMotionRecord::read_from(
                    &src[start..start + STATE_FRAME_RECORD_BYTES],
                )?);
            }
            Ok(Self::Unit {
                is_replay_frame: header.is_replay_frame,
                tick: header.tick,
                frame_seq: header.frame_seq,
                reserved_crc32: header.reserved_crc32,
                records,
            })
        }
    }
}

#[inline]
fn slice4(src: &[u8], offset: usize) -> [u8; 4] {
    [
        src[offset],
        src[offset + 1],
        src[offset + 2],
        src[offset + 3],
    ]
}

#[inline]
fn slice8(src: &[u8], offset: usize) -> [u8; 8] {
    [
        src[offset],
        src[offset + 1],
        src[offset + 2],
        src[offset + 3],
        src[offset + 4],
        src[offset + 5],
        src[offset + 6],
        src[offset + 7],
    ]
}
