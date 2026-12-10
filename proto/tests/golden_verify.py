"""Python Cross-Language Golden-Byte Verifier for OUR Wire Protocol (`proto/README.md §3`).

Verifies 24B StateFrameHeader (`<4sHHQII`), 56B UnitMotionRecord (`<Qdddfff4hI`),
56B ClusterMotionRecord (`<QdddffffII`), and `our_protocol_pb2` Protobuf round-trips.
"""

from __future__ import annotations

import pathlib
import struct
import sys

HEADER_STRUCT = struct.Struct("<4sHHQII")
UNIT_STRUCT = struct.Struct("<Qdddfff4hI")
CLUSTER_STRUCT = struct.Struct("<QdddffffII")

assert HEADER_STRUCT.size == 24
assert UNIT_STRUCT.size == 56
assert CLUSTER_STRUCT.size == 56


def main() -> int:
    if len(sys.argv) != 3:
        print("Usage: golden_verify.py <pb2_dir> <golden_dir>", file=sys.stderr)
        return 2

    pb2_dir = pathlib.Path(sys.argv[1])
    golden_dir = pathlib.Path(sys.argv[2])
    sys.path.insert(0, str(pb2_dir))

    import our_protocol_pb2  # type: ignore

    # 1. Verify UnitMotionRecord StateFrame
    unit_raw = (golden_dir / "unit_frame.bin").read_bytes()
    assert len(unit_raw) == 24 + 2 * 56
    magic, flags, count, tick, seq, crc32 = HEADER_STRUCT.unpack_from(unit_raw, 0)
    assert magic == b"OURS", f"bad magic: {magic!r}"
    assert flags == 0x0002
    assert count == 2
    assert tick == 4200
    assert seq == 77
    assert crc32 == 0

    u0 = UNIT_STRUCT.unpack_from(unit_raw, 24)
    u1 = UNIT_STRUCT.unpack_from(unit_raw, 24 + 56)

    assert u0[0] == 1001
    assert u0[1:4] == (-2400000.5, 4500000.25, 3800000.75)
    assert u0[4:7] == (12.5, -3.25, 0.5)
    assert u0[7:11] == (0, 0, 0, 32767)
    packed0 = u0[11]
    assert (packed0 & 0xFF) == 255
    assert ((packed0 >> 8) & 0x03) == 1
    assert ((packed0 >> 10) & 0x07) == 4
    assert ((packed0 >> 13) & 0x07) == 1
    assert ((packed0 >> 16) & 0xFF) == 3
    assert (packed0 >> 24) == 0

    assert u1[0] == 900001
    packed1 = u1[11]
    assert (packed1 & 0xFF) == 0
    assert ((packed1 >> 8) & 0x03) == 0
    assert ((packed1 >> 10) & 0x07) == 0
    assert ((packed1 >> 13) & 0x07) == 2
    assert ((packed1 >> 16) & 0xFF) == 0

    unit_rt = (
        HEADER_STRUCT.pack(magic, flags, count, tick, seq, crc32)
        + UNIT_STRUCT.pack(*u0)
        + UNIT_STRUCT.pack(*u1)
    )
    assert unit_rt == unit_raw
    (golden_dir / "unit_frame_py_roundtrip.bin").write_bytes(unit_rt)

    # 2. Verify ClusterMotionRecord StateFrame
    cluster_raw = (golden_dir / "cluster_frame.bin").read_bytes()
    assert len(cluster_raw) == 24 + 56
    cmagic, cflags, ccount, ctick, cseq, ccrc = HEADER_STRUCT.unpack_from(cluster_raw, 0)
    assert cmagic == b"OURS"
    assert cflags == 0x0001
    assert ccount == 1
    assert ctick == 4201
    assert cseq == 78
    assert ccrc == 0

    c0 = CLUSTER_STRUCT.unpack_from(cluster_raw, 24)
    assert c0[0] == 100
    assert c0[1] == -2400100.0
    assert c0[7] == 1250.5
    assert c0[8] == 24
    csum = c0[9]
    assert (csum & 0xFF) == 204
    assert ((csum >> 8) & 0x0F) == 7
    assert ((csum >> 12) & 0x07) == 1
    assert (csum >> 15) == 0

    cluster_rt = HEADER_STRUCT.pack(cmagic, cflags, ccount, ctick, cseq, ccrc) + CLUSTER_STRUCT.pack(*c0)
    assert cluster_rt == cluster_raw
    (golden_dir / "cluster_frame_py_roundtrip.bin").write_bytes(cluster_rt)

    # 3. Verify Protobuf ClientEnvelope & ServerEnvelope round-trips
    ce = our_protocol_pb2.ClientEnvelope()
    ce.ParseFromString((golden_dir / "client_envelope.pb").read_bytes())
    assert ce.WhichOneof("payload") == "command"
    assert ce.command.client_seq == 99
    assert ce.command.target_tick == 4205
    assert ce.command.WhichOneof("payload") == "trigger_effector"
    assert ce.command.trigger_effector.entity_id == 1001
    assert ce.command.trigger_effector.slot_id == "ew_pod_1"
    assert ce.command.trigger_effector.track_id == 777
    (golden_dir / "client_envelope_py_roundtrip.pb").write_bytes(ce.SerializeToString())

    se = our_protocol_pb2.ServerEnvelope()
    se.ParseFromString((golden_dir / "server_envelope.pb").read_bytes())
    assert se.WhichOneof("payload") == "welcome"
    assert se.welcome.accepted is True
    assert se.welcome.assigned_session_id == 7
    assert se.welcome.faction_id == 2
    assert se.welcome.permission_mask == 0xFF
    assert len(se.welcome.scenario_hash) == 32
    assert se.welcome.fixed_dt_ms == 50
    assert se.welcome.HasField("initial_camera")
    assert abs(se.welcome.initial_camera.lat_deg - 24.02) < 1e-12
    assert abs(se.welcome.initial_camera.lon_deg - 121.02) < 1e-12
    assert abs(se.welcome.initial_camera.half_extent_m - 45000.0) < 1e-9
    assert len(se.welcome.template_catalog) == 1
    tm = se.welcome.template_catalog[0]
    assert len(tm.template_hash) == 32
    assert tm.logical_id == "our:air/recon_uav"
    assert tm.version == 1
    assert tm.symbol.function_code == "uav_recon"
    assert abs(tm.proxy_box_half_extents_m.x - 2.4) < 1e-6
    assert len(tm.glb_asset_hash) == 32
    assert len(tm.camera_mounts) == 1 and tm.camera_mounts[0].mount_id == "eo_nose"
    (golden_dir / "server_envelope_py_roundtrip.pb").write_bytes(se.SerializeToString())

    print("PYTHON_GOLDEN_OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
