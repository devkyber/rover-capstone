"""Layer 0 launch helpers shared by physical and simulated bring-up."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def config_path():
    return Path(get_package_share_directory("rover_drive")) / "config" / "rover.yaml"


def runtime_environment():
    # Keep NumPy nodes from busy-waiting BLAS worker threads on the Orin.
    return [
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(config_path().with_name("fastdds_udp.xml"))),
        *[SetEnvironmentVariable(name, "1") for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")],
    ]


def drive_node(config, overrides=None):
    return Node(package="rover_drive", executable="drive_node_cpp", name="drive",
                parameters=[str(config), overrides or {}], output="screen")


def imu_node():
    return Node(package="rover_imu", executable="imu_node", name="imu_mpu", output="screen")


def localization_container(estimator_parameters, scan_topic, lidar_parameters=None):
    intra_process = [{"use_intra_process_comms": True}]
    components = [
        ComposableNode(package="rover_estimation", plugin="rover_estimation::EstimatorNode",
                       name="estimator", parameters=estimator_parameters, extra_arguments=intra_process),
        ComposableNode(package="rover_lidar", plugin="rover_lidar::ScanUpright",
                       name="scan_upright", remappings=[("/scan", scan_topic)], extra_arguments=intra_process),
    ]
    if lidar_parameters is not None:
        components.append(ComposableNode(package="rover_lidar", plugin="rover_lidar::LidarNode",
                                         name="lidar", parameters=lidar_parameters,
                                         extra_arguments=intra_process))
    return ComposableNodeContainer(
        package="rclcpp_components", executable="component_container",
        name="rover_localization", namespace="", output="screen",
        composable_node_descriptions=components,
    )


def recording(launch_file, launch_data, overrides=None):
    return {"run_recorder": {**(overrides or {}), "launch_file": launch_file,
                             "launch_arguments_json": json.dumps(launch_data)}, "clip_recorder": {}}
