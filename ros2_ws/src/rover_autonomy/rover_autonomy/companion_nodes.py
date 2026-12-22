"""Host the Python nodes on one executor while preserving their ROS node names."""
import sys

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformListener


def factories(tf):
    from rover_drive.clip_recorder import ClipRecorder
    from rover_drive.pico_battery import PicoBattery
    from rover_drive.run_recorder import RunRecorder
    from rover_drive.station_link import StationLink
    from rover_drive.video_link import VideoLink

    from .depth_obstacles import DepthObstacles
    from .flip_localization_node import FlipLocalization
    from .mission_node import MissionNode
    from .people import create_people_node

    return {
        "station_link": lambda: StationLink(tf),
        "pico_battery": PicoBattery,
        "video_link": VideoLink,
        "run_recorder": RunRecorder,
        "clip_recorder": ClipRecorder,
        "flip_localization": lambda: FlipLocalization(tf),
        "mission": lambda: MissionNode(tf),
        "depth_obstacles": lambda: DepthObstacles(tf),
        "people": lambda: create_people_node(tf),
    }


def main():
    names = remove_ros_args(args=sys.argv)[1:]
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=4)
    nodes = []
    try:
        owner = Node("rover_python_" + (names[0] if names else "empty"), start_parameter_services=False)
        nodes.append(owner)
        buffer = Buffer()
        listener = TransformListener(buffer, owner)
        make = factories(buffer)
        executor.add_node(owner)
        for name in names:
            node = make[name]()
            nodes.append(node)
            executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            try:
                node.destroy_node()
            except Exception as exc:
                print(f"Could not close {node.get_name()}: {exc}", file=sys.stderr)
        if rclpy.ok():
            rclpy.shutdown()
