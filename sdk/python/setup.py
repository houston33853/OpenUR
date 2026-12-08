"""Build hook embedding canonical `proto/our_protocol.proto` into built wheels (DRY, zero source duplication)."""

from __future__ import annotations

import pathlib
import shutil
from setuptools import setup
from setuptools.command.build_py import build_py


class _BuildPyWithProto(build_py):
    """Copy `../../proto/our_protocol.proto` into wheel build dir so installed wheels work standalone."""

    def run(self) -> None:
        super().run()
        repo_proto = pathlib.Path(__file__).resolve().parents[2] / "proto" / "our_protocol.proto"
        if not repo_proto.is_file():
            raise FileNotFoundError(f"canonical wire schema missing at {repo_proto}")
        dest_dir = pathlib.Path(self.build_lib) / "our_agent_sdk"
        dest_dir.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(repo_proto, dest_dir / "our_protocol.proto")


setup(cmdclass={"build_py": _BuildPyWithProto})
