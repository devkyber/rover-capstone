"""Independent drive and Station service for Layer 0 bring-up."""
from launch import LaunchDescription
from launch_ros.actions import Node
from rover_drive.bringup import config_path, drive_node, imu_node, runtime_environment


def generate_launch_description():
    config = config_path()
    return LaunchDescription([
        *runtime_environment(), drive_node(config), imu_node(),
        Node(package="rover_drive", executable="station_link", name="station_link",
             parameters=[str(config)], output="screen"),
    ])
