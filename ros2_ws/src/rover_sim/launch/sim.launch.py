"""Software-in-the-loop run: the real rover nodes against the simulated world.

  drive_node (port: sim -> SimBus servo models)    rover_drive, unchanged logic
  estimator_node                                   rover_estimation, unchanged
  station_link, run_recorder                       Station on port 8000, run logs
  world_node                                       chassis, IMU, LiDAR, battery
  autonomy.launch.py                               SLAM, Nav2, mission manager

  ros2 launch rover_sim sim.launch.py world:=lab        (or warehouse, or a .yaml path)
"""
import json
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_drive.controller import steering_intervals, steering_limits_required


def _nodes(context):
    cfg = os.path.join(get_package_share_directory("rover_drive"), "config", "rover.yaml")
    est = os.path.join(get_package_share_directory("rover_estimation"), "config", "estimation.yaml")
    sim = os.path.join(get_package_share_directory("rover_sim"), "config", "sim.yaml")
    autonomy = os.path.join(get_package_share_directory("rover_autonomy"), "launch", "autonomy.launch.py")
    world = LaunchConfiguration("world")
    log_root = LaunchConfiguration("log_root")
    drive_geometry, drive_steering, world_geometry, autonomy_geometry = {}, {}, {}, {}
    with open(cfg) as stream:
        geometry = yaml.safe_load(stream)["drive"]["ros__parameters"]
    if LaunchConfiguration("vehicle").perform(context) == "d200":
        path = os.path.join(get_package_share_directory("rover_sim"), "config", "d200_geometry.yaml")
        with open(path) as stream:
            geometry = {**geometry, **yaml.safe_load(stream)}
        drive_steering = {"steer_outward_only": True}
    axis_motion = LaunchConfiguration("axis_motion").perform(context)
    if axis_motion == "auto":
        limited_steering = steering_limits_required(geometry["wheel_radius"],
            geometry.get("steer_asymmetric_limits", False) or geometry.get("steer_outward_only", False))
        axis_motion = "true" if limited_steering else "false"
    if "footprint_half" in geometry:
        radius = geometry["wheel_radius"]
        x, y = geometry["footprint_half"]
        drive_geometry = {"wheel_radius": radius}
        world_geometry = {**drive_geometry, "footprint_half": [x, y], "chassis_height": radius}
        autonomy_geometry = {"footprint_override": json.dumps([[x, y], [x, -y], [-x, -y], [-x, y]]),
                             "base_height_override": str(radius)}
    if axis_motion.lower() in ("true", "1"):
        autonomy_geometry["steer_geometry"] = json.dumps(steering_intervals(geometry))
    return [
        Node(package="rover_sim", executable="world_node", name="sim_world", output="screen",
             parameters=[sim, {**world_geometry, "world": world, "seed": LaunchConfiguration("seed"),
                               "depth_enabled": LaunchConfiguration("use_depth"),
                               "battery_start_soc": LaunchConfiguration("battery_start_soc")}]),
        Node(package="rover_drive", executable="drive_node", name="drive", output="screen",
             parameters=[cfg, {**drive_geometry, "port": "sim", **drive_steering}]),
        Node(package="rover_estimation", executable="estimator_node", name="estimator",
             output="screen", parameters=[est, drive_geometry]),
        Node(package="rover_drive", executable="station_link", name="station_link",
             output="screen", parameters=[cfg], condition=IfCondition(LaunchConfiguration("station"))),
        Node(package="rover_drive", executable="run_recorder", name="run_recorder", output="screen",
             parameters=[cfg, {"log_root": log_root}], condition=IfCondition(LaunchConfiguration("record"))),
        Node(package="rover_drive", executable="clip_recorder", name="clip_recorder", output="screen",
             parameters=[cfg], condition=IfCondition(LaunchConfiguration("record"))),
        # Nav2 and SLAM start once the estimator has aligned (1 s at rest) and odom exists.
        TimerAction(period=4.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(autonomy), launch_arguments={**autonomy_geometry, "depth_decimation": "1", "map": LaunchConfiguration("map"),
                              "axis_motion": axis_motion,
                              **{k: LaunchConfiguration(k) for k in ("use_depth_costmap", "footprint_padding",
                                                                     "local_inflation", "global_inflation")}}.items(),
            condition=IfCondition(LaunchConfiguration("use_autonomy")))]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="lab"),
        DeclareLaunchArgument("seed", default_value="7"),
        DeclareLaunchArgument("use_depth", default_value="true"),   # false: no D455 (A/B tests)
        DeclareLaunchArgument("map", default_value=""),             # saved map: localisation only
        DeclareLaunchArgument("battery_start_soc", default_value="0.9"),
        DeclareLaunchArgument("log_root", default_value="~/rover-capstone/logs/sim_runs"),
        DeclareLaunchArgument("use_autonomy", default_value="true"),
        DeclareLaunchArgument("axis_motion", default_value="auto"),
        DeclareLaunchArgument("record", default_value="true"),
        DeclareLaunchArgument("station", default_value="true"),
        # Nav2 overrides passed through to autonomy.launch.py (defaults = nav2.yaml);
        # sim/run_scenarios.sh SIM_PROFILE=vehicle sets the rover's values.
        DeclareLaunchArgument("use_depth_costmap", default_value="true"),
        DeclareLaunchArgument("footprint_padding", default_value="0.02"),
        DeclareLaunchArgument("local_inflation", default_value="0.5"),
        DeclareLaunchArgument("global_inflation", default_value="0.6"),
        DeclareLaunchArgument("vehicle", default_value="configured", choices=["configured", "d200"]),
        OpaqueFunction(function=_nodes),
    ])
