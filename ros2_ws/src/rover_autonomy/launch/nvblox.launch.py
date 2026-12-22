"""Run Isaac ROS release-3.2 local mapping and its independent costmap."""
from pathlib import Path

import yaml
from ament_index_python.packages import (
    PackageNotFoundError, get_package_prefix, get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rover_autonomy.nvblox_runtime import unavailable_reason


def _nodes(context):
    if reason := unavailable_reason():
        return [LogInfo(msg=f"GPU depth map unavailable ({reason}). See docs/03_setup.md.")]

    config = Path(get_package_share_directory("rover_autonomy")) / "config"
    with (config / "depth.yaml").open(encoding="utf8") as stream:
        depth = yaml.safe_load(stream)["depth_obstacles"]["ros__parameters"]
    mapper = yaml.safe_load((config / "nvblox.yaml").read_text(encoding="utf8"))["nvblox_node"]["ros__parameters"]
    clock = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
    height = LaunchConfiguration("base_height_override").perform(context)
    if height:
        # Translate the configured slab if the chassis/axle height differs from the default.
        offset = depth["base_height"] - float(height)
        heights = {f"static_mapper.{key}": mapper["static_mapper"][key] + offset for key in
                   ("esdf_slice_height", "esdf_slice_min_height", "esdf_slice_max_height")}
    else:
        heights = {}
    nodes = [
        Node(package="nvblox_ros", executable="nvblox_node", name="nvblox_node",
             parameters=[str(config / "nvblox.yaml"), clock, heights], output="screen",
             remappings=[("camera_0/depth/image", depth["depth_topic"]),
                         ("camera_0/depth/camera_info", depth["info_topic"])]),
    ]
    try:
        get_package_prefix("nvblox_nav2")
    except PackageNotFoundError:
        return [*nodes, LogInfo(msg="nvblox_nav2 is missing. The ESDF slice is available to subscribers.")]
    return [*nodes,
            # Humble's standalone Costmap2DROS fixes its node name to /costmap/costmap.
            Node(package="nav2_costmap_2d", executable="nav2_costmap_2d",
                 parameters=[str(config / "nvblox_costmap.yaml"), clock, {"resolution": mapper["voxel_size"]}],
                 remappings=[("/costmap/costmap", "/nvblox_shadow/costmap"),
                             ("/costmap/costmap_updates", "/nvblox_shadow/costmap_updates")],
                 output="screen"),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager",
                 namespace="nvblox_shadow", parameters=[clock, {
                     "autostart": True, "node_names": ["/costmap/costmap"], "bond_timeout": 0.0}],
                 output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("base_height_override", default_value=""),
        OpaqueFunction(function=_nodes),
    ])
