"""Light ESS for an existing rectified D455 IR pair, including rosbag playback."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

from rover_autonomy.ess_stereo import HEIGHT, WIDTH


def _nodes(context):
    get_package_share_directory("isaac_ros_ess")
    engine = Path(LaunchConfiguration("ess_engine_file").perform(context)).expanduser()
    if not engine.is_file():
        raise RuntimeError("Set ess_engine_file to the target-built Light ESS TensorRT engine (docs/03_setup.md)")
    threshold = float(LaunchConfiguration("ess_confidence").perform(context))
    if not 0 < threshold <= 1:
        raise ValueError("ess_confidence must be in (0, 1]")
    share = Path(get_package_share_directory("rover_autonomy"))
    with (share / "config" / "depth.yaml").open() as stream:
        params = yaml.safe_load(stream)["depth_obstacles"]["ros__parameters"]
    height = LaunchConfiguration("base_height_override").perform(context)
    if height:
        params["base_height"] = float(height)
    params["decimation"] = int(LaunchConfiguration("depth_decimation").perform(context))
    clock = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
    component = ComposableNode(
        package="isaac_ros_ess", plugin="nvidia::isaac_ros::dnn_stereo_depth::ESSDisparityNode",
        namespace="depth/ess", name="inference", remappings=[("camera_info", "inference_camera_info")],
        parameters=[clock, {
            "engine_file_path": str(engine), "input_layer_width": WIDTH, "input_layer_height": HEIGHT,
            "image_type": "RGB_U8", "threshold": threshold}])
    return [ComposableNodeContainer(
                name="ess_container", namespace="", package="rclcpp_components",
                executable="component_container_mt", composable_node_descriptions=[component], output="screen"),
            Node(package="rover_autonomy", executable="ess_stereo", name="ess_stereo",
                 parameters=[params, clock], output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ess_engine_file", default_value=""),
        DeclareLaunchArgument("ess_confidence", default_value="0.4"),
        DeclareLaunchArgument("depth_decimation", default_value="4"),
        DeclareLaunchArgument("base_height_override", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_nodes)])
