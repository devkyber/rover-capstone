"""Check the production camera and Layer 0 graphs without starting hardware."""
import importlib.util
from pathlib import Path
from unittest.mock import patch

import pytest

pytest.importorskip("launch_ros")
pytest.importorskip("nav2_common.launch")
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, TimerAction
from launch_ros.utilities import evaluate_parameters, normalize_parameters

from rover_drive import bringup

SRC = Path(__file__).resolve().parents[2]


def load(name):
    spec = importlib.util.spec_from_file_location(name, SRC / "rover_drive" / "launch" / f"{name}.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def autonomy_bringup(monkeypatch):
    source = SRC / "rover_autonomy"
    if not (source / "rover_autonomy" / "bringup.py").is_file():
        pytest.skip("full launch graph requires rover_autonomy source")
    monkeypatch.syspath_prepend(str(source))
    from rover_autonomy import bringup as autonomy
    monkeypatch.setattr(autonomy, "get_package_share_directory", lambda name: str(SRC / name))


@pytest.mark.usefixtures("autonomy_bringup")
def test_vehicle_profiles_keep_the_native_viewer_pair_and_record_camera_imu(monkeypatch):
    launch = load("drive")
    share = lambda name: str(SRC / name)
    monkeypatch.setattr(bringup, "get_package_share_directory", share)
    monkeypatch.setattr(launch, "get_package_share_directory", share)
    context = LaunchContext()
    description = launch.generate_launch_description()
    assert {a.name for a in description.entities if isinstance(a, DeclareLaunchArgument)} == {
        "profile", "map", "world"}
    with patch.object(launch, "Node", wraps=launch.Node) as nodes:
        launch._vehicle(context, "")
    camera = next(c.kwargs for c in nodes.call_args_list if c.kwargs["package"] == "realsense2_camera")
    params, = evaluate_parameters(context, normalize_parameters(camera["parameters"]))
    for key in ("enable_color", "enable_depth", "enable_gyro", "enable_accel"):
        assert params[key] is True
    # Unfiltered Z16 floor noise marked the whole floor 0.7-1.5 m ahead as
    # obstacles (vehicle E3, 2026-12-12): keep spatial and temporal filtering.
    assert params["spatial_filter.enable"] is True and params["temporal_filter.enable"] is True
    for key in ("enable_sync", "align_depth.enable", "hole_filling_filter.enable",
                "decimation_filter.enable", "colorizer.enable", "pointcloud.enable",
                "enable_infra1", "enable_infra2"):
        assert params[key] is False
    assert params["unite_imu_method"] == 2
    assert params["depth_module.depth_profile"] == "640,480,15"
    assert params["rgb_camera.color_profile"] == "640,360,15"
    assert params["depth_module.visual_preset"] == 4


def test_layer_zero_stands_alone(monkeypatch):
    launch = load("layer0")

    def share(name):
        if name != "rover_drive":
            raise LookupError(name)
        return str(SRC / name)

    monkeypatch.setattr(bringup, "get_package_share_directory", share)
    actions = launch.generate_launch_description().entities
    assert {a.node_executable for a in actions if hasattr(a, "node_executable")} == {
        "drive_node_cpp", "imu_node", "station_link"}


@pytest.mark.parametrize("profile", ["vehicle", "sim"])
@pytest.mark.usefixtures("autonomy_bringup")
def test_scan_relay_starts_once_with_estimator_before_autonomy(profile, monkeypatch):
    launch = load("drive")
    for module in (launch, bringup):
        monkeypatch.setattr(module, "get_package_share_directory", lambda name: str(SRC / name))
    if profile == "sim":
        source = SRC / "rover_sim"
        if not (source / "rover_sim" / "bringup.py").is_file():
            pytest.skip("simulation launch graph requires rover_sim source")
        monkeypatch.syspath_prepend(str(source))
        from rover_sim import bringup as sim
        monkeypatch.setattr(sim, "get_package_share_directory", lambda name: str(SRC / name))
    context = LaunchContext()
    context.launch_configurations.update(profile=profile, world="lab", map="")
    with patch.object(bringup, "ComposableNode", wraps=bringup.ComposableNode) as components, \
            patch.object(bringup, "ComposableNodeContainer", wraps=bringup.ComposableNodeContainer) as containers:
        actions = launch._bringup(context)
    container, = [action for action in actions if isinstance(action, bringup.ComposableNodeContainer)]
    timer, = [action for action in actions if isinstance(action, TimerAction)]
    assert actions.index(container) < actions.index(timer)
    assert containers.call_count == 1
    estimator, relay, *adapters = [call.kwargs for call in components.call_args_list]
    assert (estimator["plugin"], relay["plugin"]) == (
        "rover_estimation::EstimatorNode", "rover_lidar::ScanUpright")
    assert estimator["extra_arguments"] == relay["extra_arguments"] == [{"use_intra_process_comms": True}]
    assert relay["remappings"] == [("/scan", "/scan_external")]
    if profile == "sim":
        assert not adapters
        assert estimator["parameters"][-1]["instantaneous_scans"] is True
    else:
        lidar, = adapters
        assert lidar["plugin"] == "rover_lidar::LidarNode"
        assert lidar["extra_arguments"] == estimator["extra_arguments"]
        assert len(estimator["parameters"]) == 1
    executables = [getattr(a, "node_executable", None) for a in actions]
    assert executables.count("drive_node_cpp") == 1
    # Station and recording share one host. One owns mission and map, while
    # the existing depth and escape processes still guard its requests.
    for exe in ("companion_nodes", "one_pilot", "depth_obstacles", "escape"):
        assert executables.count(exe) == 1
    assert actions.index(container) < executables.index("one_pilot")
    assert not {"backup_selector", "controller_server", "async_slam_toolbox_node"} & set(executables)
    managed = [getattr(action, "node_executable", None) for action in timer.actions]
    assert sorted(managed) == ["collision_monitor", "lifecycle_manager", "velocity_smoother"]
