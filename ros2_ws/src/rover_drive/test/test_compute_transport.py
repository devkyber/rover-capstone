"""Production launch pins the Fast DDS config and small-matrix thread budget."""
from pathlib import Path
from unittest.mock import patch

import pytest

pytest.importorskip("launch")
pytest.importorskip("launch_ros")
from launch import LaunchContext

from rover_drive import bringup


def test_runtime_environment_keeps_the_inherited_middleware(monkeypatch):
    share = Path(__file__).resolve().parents[1]
    monkeypatch.setattr(bringup, "get_package_share_directory", lambda _: str(share))
    with patch.dict("os.environ", {"RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp"}):
        context = LaunchContext()
        for action in bringup.runtime_environment():
            action.execute(context)
        assert context.environment["RMW_IMPLEMENTATION"] == "rmw_cyclonedds_cpp"
        assert context.environment["FASTRTPS_DEFAULT_PROFILES_FILE"] == str(share / "config/fastdds_udp.xml")
        for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):
            assert context.environment[name] == "1"
