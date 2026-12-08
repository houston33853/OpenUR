"""Compact binary POD `StateFrame` decoder (`24B` header + `56B` records, `proto/README.md §2`).

Matches `crates/our-session-net/src/state_frame.rs` byte-for-byte:
- `flags & 0x0001 == 0` -> `UnitMotionRecord` (`56B`), `flags & 0x0001 == 1` -> `ClusterMotionRecord` (`56B`)
- `flags & 0x0002 != 0` -> `is_replay_frame = True`
- `record_count <= 20` (`24 + 20 * 56 = 1,144 B < 1,200 B` IP-fragmentation-free ceiling)
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct

STATE_FRAME_MAGIC = b"OURS"
HEADER_STRUCT = struct.Struct("<4sHHQII")
UNIT_RECORD_STRUCT = struct.Struct("<Qdddfff4hI")
CLUSTER_RECORD_STRUCT = struct.Struct("<QdddffffII")

FLAG_IS_CLUSTER = 1 << 0
FLAG_IS_REPLAY = 1 << 1
FLAGS_KNOWN_MASK = FLAG_IS_CLUSTER | FLAG_IS_REPLAY

MAX_RECORDS_PER_FRAME = 20
MAX_DATAGRAM_BYTES = 1200


class StateFrameDecodeError(ValueError):
    """Raised on malformed, out-of-range, or truncated `StateFrame` datagrams."""


@dataclass(frozen=True, slots=True)
class DecodedUnitMotionRecord:
    track_or_entity_id: int
    pos_ecef: tuple[float, float, float]
    vel_ecef_mps: tuple[float, float, float]
    ori_quat: tuple[float, float, float, float]
    health_u8: int
    link_state_raw: int
    control_mode_raw: int
    info_kind_raw: int
    space_zone_u8: int


@dataclass(frozen=True, slots=True)
class DecodedClusterMotionRecord:
    org_id: int
    centroid_ecef: tuple[float, float, float]
    vel_ecef_mps: tuple[float, float, float]
    footprint_radius_m: float
    member_count: int
    aggregate_health_u8: int
    echelon_u4: int
    info_kind_raw: int


@dataclass(frozen=True, slots=True)
class DecodedStateFrame:
    is_cluster: bool
    is_replay_frame: bool
    tick: int
    frame_seq: int
    reserved_crc32: int
    unit_records: tuple[DecodedUnitMotionRecord, ...]
    cluster_records: tuple[DecodedClusterMotionRecord, ...]


def unpack_quat_i16(qx: int, qy: int, qz: int, qw: int) -> tuple[float, float, float, float]:
    """Unpack quantized `[i16; 4]` quaternion into canonical positive-hemisphere unit `(x, y, z, w)`."""
    inv_scale = 1.0 / 32767.0
    x = qx * inv_scale
    y = qy * inv_scale
    z = qz * inv_scale
    w = qw * inv_scale
    norm_sq = x * x + y * y + z * z + w * w
    if not math.isfinite(norm_sq) or norm_sq < 1e-12:
        raise StateFrameDecodeError(f"degenerate quantized quaternion norm_sq={norm_sq}")
    inv_norm = 1.0 / math.sqrt(norm_sq)
    x *= inv_norm
    y *= inv_norm
    z *= inv_norm
    w *= inv_norm
    negate = (
        (w < 0.0)
        or (w == 0.0 and x < 0.0)
        or (w == 0.0 and x == 0.0 and y < 0.0)
        or (w == 0.0 and x == 0.0 and y == 0.0 and z < 0.0)
    )
    if negate:
        return (-x, -y, -z, -w)
    return (x, y, z, w)


def decode_state_frame(raw: bytes) -> DecodedStateFrame:
    """Decode a compact binary `StateFrame` datagram Fail-Fast."""
    if len(raw) > MAX_DATAGRAM_BYTES:
        raise StateFrameDecodeError(
            f"datagram ({len(raw)} B) exceeds {MAX_DATAGRAM_BYTES}B StateFrame ceiling"
        )
    if len(raw) < HEADER_STRUCT.size:
        raise StateFrameDecodeError(f"StateFrame shorter than 24B header ({len(raw)} B)")

    magic, flags, count, tick, seq, reserved_crc32 = HEADER_STRUCT.unpack_from(raw, 0)
    if magic != STATE_FRAME_MAGIC:
        raise StateFrameDecodeError(f"invalid StateFrame magic {magic!r} (expected b'OURS')")
    if (flags & ~FLAGS_KNOWN_MASK) != 0:
        raise StateFrameDecodeError(f"unknown reserved flag bits in StateFrameHeader: 0x{flags:04x}")
    if count > MAX_RECORDS_PER_FRAME:
        raise StateFrameDecodeError(
            f"StateFrame record_count ({count}) exceeds MAX_RECORDS_PER_FRAME ({MAX_RECORDS_PER_FRAME})"
        )

    expected_len = HEADER_STRUCT.size + count * 56
    if len(raw) != expected_len:
        raise StateFrameDecodeError(
            f"StateFrame byte length mismatch: expected {expected_len}, got {len(raw)}"
        )

    is_cluster = bool(flags & FLAG_IS_CLUSTER)
    is_replay = bool(flags & FLAG_IS_REPLAY)

    if not is_cluster:
        units: list[DecodedUnitMotionRecord] = []
        offset = HEADER_STRUCT.size
        for _ in range(count):
            (
                tid,
                px,
                py,
                pz,
                vx,
                vy,
                vz,
                qx,
                qy,
                qz,
                qw,
                packed,
            ) = UNIT_RECORD_STRUCT.unpack_from(raw, offset)
            offset += UNIT_RECORD_STRUCT.size
            if not (
                math.isfinite(px)
                and math.isfinite(py)
                and math.isfinite(pz)
                and math.isfinite(vx)
                and math.isfinite(vy)
                and math.isfinite(vz)
            ):
                raise StateFrameDecodeError("non-finite coordinate/velocity in UnitMotionRecord")
            link_raw = (packed >> 8) & 0x03
            mode_raw = (packed >> 10) & 0x07
            kind_raw = (packed >> 13) & 0x07
            if mode_raw > 4 or kind_raw > 6:
                raise StateFrameDecodeError("invalid enum bits in UnitMotionRecord.packed_status")
            ori = unpack_quat_i16(qx, qy, qz, qw)
            units.append(
                DecodedUnitMotionRecord(
                    track_or_entity_id=tid,
                    pos_ecef=(px, py, pz),
                    vel_ecef_mps=(vx, vy, vz),
                    ori_quat=ori,
                    health_u8=packed & 0xFF,
                    link_state_raw=link_raw,
                    control_mode_raw=mode_raw,
                    info_kind_raw=kind_raw,
                    space_zone_u8=(packed >> 16) & 0xFF,
                )
            )
        return DecodedStateFrame(
            is_cluster=False,
            is_replay_frame=is_replay,
            tick=tick,
            frame_seq=seq,
            reserved_crc32=reserved_crc32,
            unit_records=tuple(units),
            cluster_records=(),
        )

    clusters: list[DecodedClusterMotionRecord] = []
    offset = HEADER_STRUCT.size
    for _ in range(count):
        (
            org_id,
            cx,
            cy,
            cz,
            vx,
            vy,
            vz,
            radius_m,
            member_count,
            summary,
        ) = CLUSTER_RECORD_STRUCT.unpack_from(raw, offset)
        offset += CLUSTER_RECORD_STRUCT.size
        if not (
            math.isfinite(cx)
            and math.isfinite(cy)
            and math.isfinite(cz)
            and math.isfinite(vx)
            and math.isfinite(vy)
            and math.isfinite(vz)
            and math.isfinite(radius_m)
            and radius_m >= 0.0
        ):
            raise StateFrameDecodeError("non-finite or negative value in ClusterMotionRecord")
        echelon_u4 = (summary >> 8) & 0x0F
        kind_raw = (summary >> 12) & 0x07
        if echelon_u4 > 10 or kind_raw > 6:
            raise StateFrameDecodeError("invalid enum bits in ClusterMotionRecord.packed_summary")
        clusters.append(
            DecodedClusterMotionRecord(
                org_id=org_id,
                centroid_ecef=(cx, cy, cz),
                vel_ecef_mps=(vx, vy, vz),
                footprint_radius_m=radius_m,
                member_count=member_count,
                aggregate_health_u8=summary & 0xFF,
                echelon_u4=echelon_u4,
                info_kind_raw=kind_raw,
            )
        )
    return DecodedStateFrame(
        is_cluster=True,
        is_replay_frame=is_replay,
        tick=tick,
        frame_seq=seq,
        reserved_crc32=reserved_crc32,
        unit_records=(),
        cluster_records=tuple(clusters),
    )
