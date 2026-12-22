"""Production bring-up. The profile selects physical or simulation adapters."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

from rover_drive.bringup import config_path, drive_node, imu_node, localization_container, recording, runtime_environment
from rover_drive.controller import steering_limits_required


def camera_parameters(video):
    profile = f"{video['video_width']},{video['video_height']},{video['camera_fps']}"
    return {
        "enable_color": True, "enable_depth": True,
        "enable_gyro": True, "enable_accel": True, "unite_imu_method": 2,
        "rgb_camera.color_profile": profile,
        "depth_module.depth_profile": f"640,480,{video['camera_fps']}",
        "depth_module.visual_preset": 4, "depth_module.emitter_enabled": 1,
        # Publish native Z16 directly. Station's 3D preview comes from the
        # depth node, and video and people detection use the RGB stream.
        "enable_sync": False, "align_depth.enable": False,
        "spatial_filter.enable": True, "temporal_filter.enable": True,
        "hole_filling_filter.enable": False, "decimation_filter.enable": False,
        "enable_infra1": False, "enable_infra2": False,  # full-rate IR is an offline trial
        "colorizer.enable": False, "pointcloud.enable": False,
    }


def _vehicle(context, saved_map):
    from rover_autonomy.bringup import autonomy_nodes

    cfg = config_path()
    with cfg.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    geometry = config["drive"]["ros__parameters"]
    estimator_share = Path(get_package_share_directory("rover_estimation"))
    lidar = Path(get_package_share_directory("rover_lidar")) / "config" / "lidar.yaml"
    limited = steering_limits_required(geometry["wheel_radius"],
        geometry.get("steer_asymmetric_limits", False) or geometry.get("steer_outward_only", False))
    wheel_model, scan_topic = {}, "/scan"
    if limited:
        modules = [[name, w["x"], w["y"], w["offset"]] for name, w in geometry["wheels"].items()]
        wheel_model = {"wheel_geometry_json": ParameterValue(json.dumps(modules), value_type=str),
                       "wheel_radius": geometry["wheel_radius"],
                       "tyre_outer_radius": geometry.get("tyre_outer_radius", 0.0),
                       "tyre_width": geometry.get("tyre_width", 0.0)}
        scan_topic = "/scan_external"
    companions = {"station_link": {}, "video_link": {}, "pico_battery": {},
                  **recording("rover_drive/drive.launch.py", {"profile": "vehicle", "map": saved_map})}
    return [
        drive_node(cfg),
        imu_node(),
        localization_container([str(estimator_share / "config" / "estimation.yaml")], scan_topic,
                               [str(lidar), wheel_model]),
        Node(package="realsense2_camera", executable="realsense2_camera_node", name="camera",
             namespace="camera", output="screen", respawn=True, respawn_delay=2.0,
             parameters=[camera_parameters(config["video_link"]["ros__parameters"])]),
        *autonomy_nodes(context, geometry, physical_camera=True, scan_topic=scan_topic, saved_map=saved_map,
                        companion_parameters=companions, parameter_files=[str(cfg)], startup_delay=6.),
    ]


def _bringup(context):
    profile = LaunchConfiguration("profile").perform(context)
    saved_map = LaunchConfiguration("map").perform(context)
    if profile == "vehicle":
        return _vehicle(context, saved_map)
    from rover_sim.bringup import simulation_nodes

    return simulation_nodes(context, saved_map=saved_map, world=LaunchConfiguration("world").perform(context))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="vehicle", choices=["vehicle", "sim"]),
        DeclareLaunchArgument("map", default_value="", description="Saved map pose graph for localization."),
        DeclareLaunchArgument("world", default_value="lab", description="World input for the sim adapter."),
        *runtime_environment(),
        OpaqueFunction(function=_bringup),
    ])
