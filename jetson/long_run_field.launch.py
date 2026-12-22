"""Parked field evaluation on the installed One hardware release.

Launch under the installed release environment. Only the nested Nav2
process loads the adjacent long-run autonomy overlay. Never run a second
driver alongside the vehicle service. Simulation is the default.
"""
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
import shlex
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, OpaqueFunction,
                            SetEnvironmentVariable,
                            SetLaunchConfiguration, TimerAction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
from rover_drive.bringup import config_path, runtime_environment
from rover_autonomy.one.front import monitor_geometry
from rover_autonomy.terrain import SWEEP_PADDING_M


def stack(context):
    profile = LaunchConfiguration("profile").perform(context)
    overlay = Path(__file__).resolve().parent / "install" / "local_setup.bash"
    if not overlay.is_file():
        raise RuntimeError("missing field autonomy overlay")
    geometry = yaml.safe_load(config_path().read_text())["drive"]["ros__parameters"]
    x, y = geometry["footprint_half"]
    nav = Path(get_package_share_directory("rover_autonomy")) / "config" / "nav2.yaml"
    approach = yaml.safe_load(nav.read_text())["collision_monitor"]["ros__parameters"]["FootprintApproach"]
    (sx, sy), _ = monitor_geometry(approach["points"])
    sweep = math.hypot(max(x, sx), max(y, sy)) + SWEEP_PADDING_M
    lidar = Path(get_package_share_directory("rover_lidar")) / "config" / "lidar.yaml"
    lx, ly, _ = yaml.safe_load(lidar.read_text())["lidar"]["ros__parameters"]["mount_xyz"]
    if profile == "vehicle":
        if os.environ.get("ROVER_START_ESTOP") != "1":
            raise RuntimeError("vehicle launch requires parked startup")
        state = subprocess.check_output(["systemctl", "show", "rover-capstone.service",
                                         "--property=ActiveState", "--value"], text=True).strip()
        if state != "inactive":
            raise RuntimeError("vehicle service must be stopped before parked evaluation")
        path = Path(get_package_share_directory("rover_drive")) / "launch" / "drive.launch.py"
        spec = importlib.util.spec_from_file_location("installed_drive", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        # The physical depth consumer requires an aligned CameraInfo
        # with the exact native exposure stamp. Keep all hardware settings
        # from the frozen release and enable the matching RGB-D producer.
        camera_parameters = module.camera_parameters

        def paired_camera(video):
            return {**camera_parameters(video), "enable_sync": True, "align_depth.enable": True}

        module.camera_parameters = paired_camera
        actions = module._vehicle(context, "")
        expected = ["drive_node_cpp", "imu_node", "component_container", "realsense2_camera_node"]
    else:
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or int(os.environ.get("ROS_DOMAIN_ID", 0)) <= 0:
            raise RuntimeError("use an isolated, non-default localhost domain")
        from rover_sim.bringup import simulation_nodes
        actions = simulation_nodes(context, world="lab", fixture={"record": False})
        expected = ["world_node", "drive_node_cpp", "component_container"]
    # The existing selector consumes the live Nav2 footprint in odom and
    # publishes the swept collision polygon for the installed monitor.
    names = [getattr(node, "node_executable", None) for node in actions]
    if (names != expected + ["escape", "one_pilot", "companion_nodes", "depth_obstacles", None]
            or not isinstance(actions[-1], TimerAction)):
        raise RuntimeError(f"unexpected installed graph: {names}")
    nodes = []
    for name, node in zip(names, actions):
        if name == "one_pilot" or (profile == "sim" and name == "companion_nodes"):
            continue
        if name == "depth_obstacles":
            adapter = overlay.parent.parent / "long_run_depth.py"
            if not adapter.is_file():
                raise RuntimeError("missing terrain adapter")
            node = GroupAction(actions=[
                SetLaunchConfiguration("launch-prefix", shlex.join([sys.executable, str(adapter)])),
                SetLaunchConfiguration("launch-prefix-filter", "^depth_obstacles$"), node])
        if name == "escape":
            # Scope the adapter to the installed selector, keeping its exact ROS
            # parameters and the downstream monitor in the installed environment.
            adapter = overlay.parent.parent / "long_run_escape.py"
            if not adapter.is_file():
                raise RuntimeError("missing recovery adapter")
            node = GroupAction(actions=[
                SetLaunchConfiguration("launch-prefix", shlex.join([sys.executable, str(adapter)])),
                SetLaunchConfiguration("launch-prefix-filter", "^escape$"),
                SetRemap(src="/rover/pilot_footprint", dst="/local_costmap/published_footprint"), node])
        nodes.append(node)
    # Battery supervision is a separate systemd user unit. It must survive
    # stopping this entire launch tree to release the motor bus.
    mission = ExecuteProcess(
        cmd=["/bin/bash", "-ec", 'source "$1"; shift; exec ros2 launch rover_autonomy autonomy.launch.py "$@"',
             "long-run", str(overlay), "external_vehicle_io:=true", "axis_motion:=true",
             "drop_sweep:=" + str(sweep),
             "footprint_override:=" + json.dumps([[x, y], [x, -y], [-x, -y], [-x, y]]),
             "min_mapping_range:=" + str(math.hypot(x + abs(lx), y + abs(ly))),
             "footprint_padding:=0.0", "local_inflation:=0.4", "global_inflation:=0.0"],
        output="screen")
    if profile == "vehicle":
        # Keep UDP discovery and the independent battery monitor reachable.
        # Local participants can exchange camera frames via shared memory.
        transport = overlay.parent.parent / "field_transport.xml"
        if not transport.is_file():
            raise RuntimeError("field transport profile missing")
        nodes.insert(0, SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(transport)))
    return nodes + [TimerAction(period=6., actions=[mission])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="sim", choices=["sim", "vehicle"]),
        *runtime_environment(), OpaqueFunction(function=stack)])
