"""Resolve both costmap child scopes and the exploration footprint in Humble."""
import math
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import pytest
import yaml


def test_merged_navigation_child_parameters_and_exploration_turn_envelope(tmp_path, monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("nav2_common.launch")
    from launch import LaunchContext
    from launch.substitutions import TextSubstitution
    from launch.utilities import perform_substitutions
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    src = Path(__file__).resolve().parents[2]
    from rover_autonomy import bringup
    monkeypatch.setattr(bringup, "get_package_share_directory", lambda name: str(src / name))
    monkeypatch.setattr(tempfile, "tempdir", str(tmp_path))
    ctx = LaunchContext()
    with (src / "rover_drive/config/rover.yaml").open(encoding="utf-8") as f:
        geometry = yaml.safe_load(f)["drive"]["ros__parameters"]
    actions = bringup.reference_nodes(ctx, geometry, physical_camera=True, scan_topic="/scan_external")
    by_exec = {action.node_executable: action for action in actions if hasattr(action, "node_executable")}
    # Python companions run as several role processes; find each node's host.
    hosts = {}
    for action in actions:
        if getattr(action, "node_executable", None) == "companion_nodes":
            action._perform_substitutions(ctx)
            for part in action.cmd:
                if len(part) == 1 and isinstance(part[0], TextSubstitution):
                    hosts[part[0].text] = action
    health = by_exec["localization_health"]
    slam = by_exec["async_slam_toolbox_node"]
    assert "backup_selector" in by_exec
    assert not {"escape", "backup_selector", "depth_obstacles"} & hosts.keys()
    assert hosts["mission"] is hosts["flip_localization"]
    assert hosts["people"] is not hosts["mission"]
    ros = Context()
    rclpy.init(args=[],context=ros)
    try:
        def check(action, name, namespace, expected, read_string=None):
            action._perform_substitutions(ctx)
            args = ["--ros-args"]
            for i, part in enumerate(action.cmd):
                if len(part)==1 and isinstance(part[0],TextSubstitution) and part[0].text=="--params-file":
                    args += ["--params-file",perform_substitutions(ctx,action.cmd[i+1])]
            child = Node(name, namespace=namespace, cli_args=args,context=ros,
                         enable_rosout=False,start_parameter_services=False)
            try:
                for key, value in expected.items():
                    assert child.declare_parameter(key,Parameter.Type.from_parameter_value(value)).value == value
                if read_string:
                    return child.declare_parameter(read_string, Parameter.Type.STRING).value
            finally:
                child.destroy_node()
        check(slam, "slam_toolbox", "/", {"transform_publish_period": 0.05})
        # Humble adds the ROS argument context in Node.execute. The expanded
        # remap is already a literal token, so inspect it without starting SLAM.
        assert "slam_toolbox:/tf:=/slam_toolbox/native_tf" in [
            part[0].text for part in slam.cmd
            if len(part) == 1 and isinstance(part[0], TextSubstitution)]
        frontier_path = check(hosts["mission"], "mission", "/", {"frontier_footprint_radius": math.hypot(.32, .30),
                                                         "frontier_view_radius": math.hypot(*geometry["footprint_half"]),
                                                         "final_period_s": .125}, read_string="frontier_tree")
        frontier_tree = ET.parse(frontier_path)
        assert frontier_tree.find(".//ComputePathToPose").get("planner_id") == "KnownSpace"
        assert frontier_tree.find(".//BackUp") is not None
        check(by_exec["planner_server"], "planner_server", "/", {
            "KnownSpace.allow_unknown": False, "KnownSpace.tolerance": 0.,
            "KnownSpace.max_iterations": 20000, "KnownSpace.max_planning_time": .25})
        check(hosts["flip_localization"], "flip_localization", "/", {"scan_topic": "/scan_upright", "publish_period": 0.05})
        check(health, "localization_health", "/", {"raw_laser_frame": "laser", "base_height": float(geometry["wheel_radius"])})
        check(by_exec["depth_obstacles"], "depth_obstacles", "/",
              {"require_rgbd_pair": True, "process_hz": 15.0,
               "hold_footprint_half": geometry["footprint_half"]})
        for server,scope,inflation in (("controller_server","local_costmap",.30),
                                       ("planner_server","global_costmap",.30)):
            action = next(a for a in actions if getattr(a,"node_executable",None) == server)
            layers = (["static_layer"] if scope == "global_costmap" else [])+["obstacle_layer","depth_objects","terrain_caution"]
            check(action,scope,"/"+scope,{"depth_objects.enabled": True, "terrain_caution.enabled": False,
                                          "plugins":[*layers,"inflation_layer","depth_drops"], "footprint_padding": 0.0,
                                          "inflation_layer.inflation_radius":inflation})
        controller = next(a for a in actions if getattr(a, "node_executable", None) == "controller_server")
        check(controller, "local_costmap", "/local_costmap", {
            "width": 3, "height": 3, "update_frequency": 8., "publish_frequency": 2.})
        check(controller, "controller_server", "/", {
            "controller_frequency": 8.,
            "FollowPath.plugin": "nav2_mppi_controller::MPPIController",
            "FollowPath.batch_size": 320, "FollowPath.time_steps": 40, "FollowPath.model_dt": .125})
    finally:
        ros.shutdown()
