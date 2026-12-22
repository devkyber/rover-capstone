"""Compatibility entry point for the production sim adapter."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from rover_drive.bringup import runtime_environment
from rover_sim.bringup import simulation_nodes


def _simulation(context):
    return simulation_nodes(context, world=LaunchConfiguration("world").perform(context),
                            saved_map=LaunchConfiguration("map").perform(context))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="lab"),
        DeclareLaunchArgument("map", default_value=""),
        *runtime_environment(),
        OpaqueFunction(function=_simulation),
    ])
