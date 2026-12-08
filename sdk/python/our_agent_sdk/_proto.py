"""Canonical Protobuf schema loader for `proto/our_protocol.proto`.

Single path (no host `protoc`, no stale generated files): `grpcio-tools` (a declared dependency,
ships `protoc` as a wheel) compiles the schema into a content-addressed cache directory on first use.
Resolves `our_protocol.proto` from either an installed wheel (`our_agent_sdk/our_protocol.proto`,
embedded at wheel build time by `setup.py`) or the workspace root (`../../proto/our_protocol.proto`).
"""

from __future__ import annotations

import hashlib
import importlib
import os
import pathlib
import sys
import tempfile
from types import ModuleType

_CACHED_PB2: ModuleType | None = None


class ProtoLoadError(RuntimeError):
    """Raised when `our_protocol_pb2` cannot be compiled or imported."""


def _resolve_proto_file() -> pathlib.Path:
    here = pathlib.Path(__file__).resolve()
    bundled = here.with_name("our_protocol.proto")
    if bundled.is_file():
        return bundled
    workspace_proto = here.parents[3] / "proto" / "our_protocol.proto"
    if workspace_proto.is_file():
        return workspace_proto
    raise ProtoLoadError(
        f"cannot locate canonical our_protocol.proto (checked {bundled} and {workspace_proto})"
    )


def load_pb2() -> ModuleType:
    """Return the loaded `our_protocol_pb2` module (Single Canonical Entry, Fail-Fast)."""
    global _CACHED_PB2
    if _CACHED_PB2 is not None:
        return _CACHED_PB2

    import google.protobuf  # type: ignore[import-untyped]
    from grpc_tools import protoc  # type: ignore[import-untyped]

    proto_file = _resolve_proto_file()
    rt_ver = ".".join(google.protobuf.__version__.split(".")[:2])
    digest = hashlib.sha256(proto_file.read_bytes() + f"|{rt_ver}".encode()).hexdigest()[:16]
    cache_dir = pathlib.Path(tempfile.gettempdir()) / "our_agent_sdk_pb2_cache" / digest
    target_py = cache_dir / "our_protocol_pb2.py"

    if not target_py.is_file():
        cache_dir.mkdir(parents=True, exist_ok=True)
        # Compile into a private temp dir, then atomically publish: concurrent agent processes
        # never observe a half-written module.
        with tempfile.TemporaryDirectory(dir=str(cache_dir)) as tmp_out:
            rc = protoc.main(
                ["protoc", f"-I{proto_file.parent}", f"--python_out={tmp_out}", str(proto_file)]
            )
            built = pathlib.Path(tmp_out) / "our_protocol_pb2.py"
            if rc != 0 or not built.is_file():
                raise ProtoLoadError(f"protoc (grpcio-tools) failed with exit code {rc}")
            os.replace(built, target_py)

    if str(cache_dir) not in sys.path:
        sys.path.insert(0, str(cache_dir))
    _CACHED_PB2 = importlib.import_module("our_protocol_pb2")
    return _CACHED_PB2
