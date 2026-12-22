"""Rover One production graph. Shared by the vehicle and the world adapter."""
import json
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction
from launch_ros.actions import Node
from rover_drive.controller import VEL_TO_RADS, configured_steering_limits, steering_limits_required

from .bringup import RESPAWN, _python_processes
from .controller_profile import smoother_input_topic
from .one.front import monitor_geometry


def autonomy_nodes(context, geometry, *, physical_camera, scan_topic, saved_map="", fixture=None,
                   companion_parameters=None, parameter_files=(), startup_delay=0.):
    if saved_map:
        raise ValueError("One uses session maps. Remove the saved map argument.")
    fixture = fixture or {}
    cfg = Path(get_package_share_directory("rover_autonomy")) / "config"
    # Humble rcl rejects aliases in the unrelated planner sections. Resolve
    # them in Python and pass only each managed node's own parameters.
    nav = yaml.safe_load((cfg / "nav2.yaml").read_text())
    monitor = nav["collision_monitor"]["ros__parameters"]
    smoother = nav["velocity_smoother"]["ros__parameters"]
    approach = monitor["FootprintApproach"]
    (sx, sy), cut = monitor_geometry(approach["points"])
    native = yaml.safe_load((cfg / "depth.yaml").read_text())["depth_obstacles"]["ros__parameters"]
    radius = float(geometry["wheel_radius"])
    limited = steering_limits_required(radius, geometry.get("steer_asymmetric_limits", False)
                                       or geometry.get("steer_outward_only", False))
    wheels = configured_steering_limits(geometry) if limited else []
    x, y = geometry["footprint_half"]
    depth = fixture.get("depth_enabled", True)
    footprint = "/rover/pilot_footprint"
    selector = Node(package="rover_autonomy", executable="escape", name="escape",
                    **RESPAWN, output="screen", parameters=[*parameter_files, {
                        "half_length": x, "half_width": y, "footprint_padding": 0.,
                        "swept_half_length": float(sx),
                        "swept_half_width": float(sy), "swept_corner_cut": cut,
                        "footprint_topic": footprint, "collision_footprint_topic": approach["footprint_topic"],
                        "monitored_velocity_topic": monitor["cmd_vel_out_topic"],
                        "reobserve_camera_info": native["info_topic"],
                        "reobserve_min_range": native["min_range"], "reobserve_voxel": native["voxel"],
                        "reobserve_monitor_timeout": monitor["source_timeout"],
                        "reobserve_horizon": approach["time_before_collision"],
                        "axis_motion": limited, "steer_geometry_json": json.dumps(wheels),
                        "front_camera_only": physical_camera,
                        "pilot_timeout_s": geometry["nav_timeout_s"],
                        "use_depth_guard": depth, **fixture.get("selector", {})}])
    # A restart would silently rebase Station coordinates and HOME.
    pilot = Node(package="rover_autonomy", executable="one_pilot", output="screen",
                 parameters=[{"half": [x, y], "footprint_topic": footprint,
                              "front_camera_only": physical_camera,
                              "max_speed": geometry["max_drive_raw"] * radius * VEL_TO_RADS,
                              "deadline": geometry["nav_timeout_s"]}])
    companions = dict(companion_parameters or {})
    if physical_camera and "run_recorder" in companions:
        companions["run_recorder"] = {**companions["run_recorder"], "log_root": "~/rover-capstone/logs/one"}
    immediate = [selector, pilot, *_python_processes(companions, parameter_files)]
    if depth:
        immediate.append(Node(package="rover_autonomy", executable="depth_obstacles", **RESPAWN,
                              output="screen", sigterm_timeout="9", parameters=[*parameter_files, {
                                  **native, "base_height": radius, "corridor_half_width": y,
                                  "hold_footprint_half": [x, y], "require_rgbd_pair": physical_camera,
                                  "decimation": native["decimation"] if physical_camera else 1}]))
    managed = [
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
             **RESPAWN, output="screen", parameters=[{**smoother, "velocity_timeout": geometry["nav_timeout_s"]}],
             remappings=[("cmd_vel", smoother_input_topic(limited)), ("cmd_vel_smoothed", "cmd_vel_smoothed")]),
        Node(package="nav2_collision_monitor", executable="collision_monitor", name="collision_monitor",
             **RESPAWN, output="screen", parameters=[monitor, *([] if depth else [{"observation_sources": ["scan"]}])]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             **RESPAWN, output="screen", parameters=[{"autostart": True, "bond_timeout": 8.,
                 "node_names": ["velocity_smoother", "collision_monitor"]}])]
    return [*immediate, TimerAction(period=startup_delay, actions=managed)] if startup_delay else [
        *immediate, *managed]
