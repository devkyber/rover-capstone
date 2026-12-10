"""Rover bring-up: drive node, Station link, MPU-9250 driver, estimator, LiDAR, D455.

The IMU and estimator are optional for driving: if the MPU-9250 is missing
the IMU node keeps retrying, no flip state is published, and the drive node
uses the Station's INVERTED button. The LiDAR node likewise retries until
/dev/lidar appears. The D455 publishes colour at the Station video size and depth at 640x480 30 Hz;
its IMU stays off (the Jetson kernel has no HID sensor support for it).

use_autonomy (default true) adds rover_autonomy (slam_toolbox, Nav2, mission
manager); it only moves the rover when a mission is sent, and teleop wins;
map:=<maps_dir>/<name> with it localises on a saved map instead of mapping;
it needs the IMU/estimator and the LiDAR, and the LiDAR mount in lidar.yaml.
"""
import json
import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rover_drive.controller import SwerveDrive, WheelConfig, steering_limits_required


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("rover_drive"), "config", "rover.yaml")
    est = os.path.join(get_package_share_directory("rover_estimation"), "config", "estimation.yaml")
    # The D455 colour profile follows the Station video size in rover.yaml.
    with open(cfg) as f:
        config = yaml.safe_load(f)
    link = config["video_link"]["ros__parameters"]
    vehicle = config["drive"]["ros__parameters"]
    limited_steering = steering_limits_required(vehicle["wheel_radius"],
        vehicle.get("steer_asymmetric_limits", False) or vehicle.get("steer_outward_only", False))
    autonomy_geometry = {}
    if "footprint_half" in vehicle:
        x, y = vehicle["footprint_half"]
        autonomy_geometry = {"footprint_override": json.dumps([[x, y], [x, -y], [-x, -y], [-x, y]]),
                             "base_height_override": str(vehicle["wheel_radius"])}
    color_profile = f"{link['video_width']},{link['video_height']},{link['camera_fps']}"
    lidar = os.path.join(get_package_share_directory("rover_lidar"), "config", "lidar.yaml")
    use_imu = LaunchConfiguration("use_imu")
    use_lidar = LaunchConfiguration("use_lidar")
    use_camera = LaunchConfiguration("use_camera")
    wheel_model = {}
    navigation_scan = "/scan"
    if limited_steering:
        modules = [[name, w["x"], w["y"], w["offset"]] for name, w in vehicle["wheels"].items()]
        wheel_model = {"wheel_geometry_json": ParameterValue(json.dumps(modules), value_type=str),
                       "wheel_radius": vehicle["wheel_radius"]}
        # Steering intervals as the drive computes them, so autonomy sends only
        # twists the wheels can reach (rover_core/swerve.py limit_twist).
        limits = SwerveDrive([WheelConfig(name=n, **w) for n, w in vehicle["wheels"].items()],
                             vehicle["wheel_radius"], vehicle.get("max_drive_raw", 135),
                             steer_asymmetric_limits=True).geometry
        autonomy_geometry["steer_geometry"] = json.dumps(
            [[w.name, w.x, w.y, w.offset, w.steer_min, w.steer_max] for w in limits])
        navigation_scan = PythonExpression(
            ["'/scan_external' if '", use_lidar, "'.lower() in ('true', '1') else '/scan'"])
        if "footprint_half" in vehicle:
            with open(lidar) as stream:
                lx, ly, _ = yaml.safe_load(stream)["lidar"]["ros__parameters"]["mount_xyz"]
            hx, hy = vehicle["footprint_half"]
            autonomy_geometry["min_mapping_range"] = str(math.hypot(hx + abs(lx), hy + abs(ly)))
    try:   # optional package: Layer 0 must launch without the layers above it
        autonomy = os.path.join(get_package_share_directory("rover_autonomy"), "launch", "autonomy.launch.py")
    except LookupError:
        autonomy = None
    return LaunchDescription([
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", os.path.join(os.path.dirname(cfg), "fastdds_udp.xml")),
        # numpy's OpenBLAS busy-waits its worker threads between the estimator's
        # small matrix products: two cores spun at 100 % on the Orin Nano and
        # starved video and Nav2 (2026-12-09). One thread is faster for 15x15.
        *[SetEnvironmentVariable(k, "1") for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")],
        DeclareLaunchArgument("use_imu", default_value="true"),
        DeclareLaunchArgument("use_lidar", default_value="true"),
        DeclareLaunchArgument("use_camera", default_value="true"),
        DeclareLaunchArgument("use_autonomy", default_value="true"),
        DeclareLaunchArgument("axis_motion", default_value="true" if limited_steering else "false"),
        DeclareLaunchArgument("map", default_value=""),   # saved map: localise on it (docs/06)
        # D455 in the costmaps. It was off after marks on the shiny lab floor never
        # cleared (2026-12-09, 2026-12-10); back on with drops off, 2-of-3 frame
        # persistence and view clearing (depth.yaml, depth_filter.view_clear).
        DeclareLaunchArgument("use_depth_costmap", default_value="true"),
        # Cluttered lab (2026-12-09): with inflation 0.5/0.6 the chair legs, cables and
        # bags left no plannable floor ("start in lethal space"); 0.35/0.4 without
        # padding scraped walls 63 times in the lab simulation. 0.45/0.5 with 0.02
        # padding: 2 contacts in exploration, go-and-return passed (sim, 2026-12-09).
        # Vehicle, 2026-12-10: with the swept footprint and 0.02 padding a 0.7 m door had
        # no plannable cell; it passed with the straight-tyre footprint and no padding.
        # 0.4/0.45 is not yet tried on the vehicle as a default.
        DeclareLaunchArgument("footprint_padding", default_value="0.0"),
        DeclareLaunchArgument("local_inflation", default_value="0.4"),
        DeclareLaunchArgument("global_inflation", default_value="0.45"),
        Node(package="rover_drive", executable="drive_node", name="drive",
             parameters=[cfg], output="screen"),
        Node(package="rover_drive", executable="station_link", name="station_link",
             parameters=[cfg], output="screen"),
        Node(package="rover_drive", executable="video_link", name="video_link",
             parameters=[cfg], output="screen", condition=IfCondition(use_camera)),
        Node(package="rover_drive", executable="run_recorder", name="run_recorder",
             parameters=[cfg], output="screen"),
        Node(package="rover_drive", executable="clip_recorder", name="clip_recorder",
             parameters=[cfg], output="screen"),
        Node(package="rover_drive", executable="pico_battery", name="pico_battery",
             parameters=[cfg], output="screen"),
        Node(package="rover_imu", executable="imu_node", name="imu_mpu",
             output="screen", condition=IfCondition(use_imu)),
        Node(package="rover_estimation", executable="estimator_node", name="estimator",
             parameters=[est], remappings=[("/scan", navigation_scan)], output="screen", condition=IfCondition(use_imu)),
        Node(package="rover_lidar", executable="lidar_node", name="lidar",
             parameters=[lidar, wheel_model], output="screen", condition=IfCondition(use_lidar)),
        Node(package="realsense2_camera", executable="realsense2_camera_node",
             namespace="camera", name="camera", output="screen",
             condition=IfCondition(use_camera),
             parameters=[{
                 "enable_color": True, "enable_depth": True,
                 "enable_infra1": False, "enable_infra2": False,
                 "enable_gyro": False, "enable_accel": False,
                 "rgb_camera.color_profile": color_profile,
                 "depth_module.depth_profile": "640,480,30",
                 "pointcloud.enable": False, "align_depth.enable": False,
             }]),
    ] + ([
        # SLAM/Nav2 start after the estimator has aligned (1 s at rest) and odom exists.
        TimerAction(period=6.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(autonomy), launch_arguments={**autonomy_geometry, "map": LaunchConfiguration("map"),
                              "axis_motion": LaunchConfiguration("axis_motion"),
                              "scan_topic": navigation_scan,
                              "use_depth_costmap": LaunchConfiguration("use_depth_costmap"),
                              "footprint_padding": LaunchConfiguration("footprint_padding"),
                              "local_inflation": LaunchConfiguration("local_inflation"),
                              "global_inflation": LaunchConfiguration("global_inflation")}.items(),
            condition=IfCondition(LaunchConfiguration("use_autonomy")))]),
    ] if autonomy else []))
