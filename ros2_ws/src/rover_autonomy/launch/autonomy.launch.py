"""Start the autonomy graph and upright scan relay with external odometry and sensors."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from rover_autonomy.bringup import RESPAWN, autonomy_nodes
from rover_drive.bringup import config_path


def _external(context):
    with config_path().open(encoding="utf-8") as stream:
        geometry = yaml.safe_load(stream)["drive"]["ros__parameters"]
    return [
        Node(package="rover_lidar", executable="scan_upright", name="scan_upright",
             output="screen", **RESPAWN),
        *autonomy_nodes(context, geometry, physical_camera=False, scan_topic="/scan",
                        saved_map=LaunchConfiguration("map").perform(context)),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("map", default_value=""), OpaqueFunction(function=_external)])
