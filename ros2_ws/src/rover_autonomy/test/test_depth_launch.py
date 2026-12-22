"""Resolve the deployed flags with Humble launch and real child-node parameter lookup."""
import math
from pathlib import Path
import tempfile

import pytest
import yaml

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("nav2_common.launch")
from launch import LaunchContext
from launch.substitutions import TextSubstitution
from launch.utilities import perform_substitutions
from rclpy.context import Context
from rclpy.node import Node
from rclpy.parameter import Parameter


def parameter_arguments(action, context):
    # Exercise launch_ros's actual dict -> YAML namespace and file precedence.
    # Preparing substitutions is sufficient; no Nav2 process or actuator starts.
    action._perform_substitutions(context)
    args = ["--ros-args"]
    for i, part in enumerate(action.cmd):
        if len(part) == 1 and isinstance(part[0], TextSubstitution) and part[0].text == "--params-file":
            args += ["--params-file", perform_substitutions(context, action.cmd[i+1])]
    return args


@pytest.mark.parametrize("depth_enabled", [True, False])
@pytest.mark.parametrize("strict", [True, False])
@pytest.mark.parametrize("recovery,executable", [(None, "backup_selector"), ("standard", "escape")])
def test_costmap_and_selector_policies_are_independent(depth_enabled, strict, recovery, executable,
                                                      tmp_path, monkeypatch):
    src = Path(__file__).resolve().parents[2]
    from rover_autonomy import bringup
    monkeypatch.setattr(bringup, "get_package_share_directory", lambda pkg: str(src / pkg))
    monkeypatch.setattr(tempfile, "tempdir", str(tmp_path))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    ctx = LaunchContext()
    with (src / "rover_drive/config/rover.yaml").open(encoding="utf-8") as f:
        geometry = yaml.safe_load(f)["drive"]["ros__parameters"]
    geometry["footprint_half"] = [.31, .27]
    fixture = {"depth_enabled": depth_enabled, "recovery": recovery or "early_backup",
               "footprint_padding": .013, "local_inflation": .37, "global_inflation": .45,
               "selector": {"require_floor_support": strict, "unknown_floor_speed": .087}}
    actions = [a for a in bringup.reference_nodes(
        ctx, geometry, physical_camera=False, scan_topic="/scan_external", fixture=fixture)
               if hasattr(a, "node_executable")]
    active = {a.node_executable: a for a in actions}

    def companion_argv(action):
        return [part[0].text for part in action.cmd
                if len(part) == 1 and isinstance(part[0], TextSubstitution)]
    ros = Context()
    rclpy.init(args=[], context=ros, domain_id=41)
    try:
        def check(executable, name, namespace, expected):
            args = parameter_arguments(active[executable], ctx)
            node = Node(name, namespace=namespace, cli_args=args, context=ros,
                        enable_rosout=False, start_parameter_services=False)
            try:
                for key, value in expected.items():
                    assert node.declare_parameter(key, Parameter.Type.from_parameter_value(value)).value == value
            finally:
                node.destroy_node()

        for server, scope, radius in (("controller_server", "local_costmap", 0.37),
                                      ("planner_server", "global_costmap", 0.45)):
            layers = ["obstacle_layer", "depth_objects", "terrain_caution"]
            if scope == "global_costmap":
                layers.insert(0, "static_layer")
            layers.extend(("inflation_layer", "depth_drops"))
            check(server, scope, "/" + scope, {"plugins": layers})
            check(server, scope, "/" + scope, {"depth_objects.enabled": depth_enabled, "footprint_padding": 0.013,
                                               "terrain_caution.enabled": False,
                                               "inflation_layer.inflation_radius": radius,
                                               "depth_drops.enabled": depth_enabled,
                                               "depth_drops.topic": "/depth/drop_lips",
                                               "depth_drops.mark_radius": (0.30 - (0.27 + 0.013)
                                                   if scope == "local_costmap" else math.hypot(0.31 + 0.013, 0.30)),
                                               "obstacle_layer.enabled": True})
        check("controller_server", "local_costmap", "/local_costmap",
              {"depth_objects.mark_radius": 0.30 - (0.27 + 0.013)})
        companions = {}
        for action in actions:
            if action.node_executable == "companion_nodes":
                parameter_arguments(action, ctx)
                for name in companion_argv(action):
                    companions[name] = action
        assert not {"backup_selector", "escape", "depth_obstacles"} & companions.keys()
        assert {"backup_selector", "escape"} & active.keys() == {executable}
        check(executable, "escape", "/", {"half_length": 0.31, "half_width": 0.27,
              "footprint_padding": 0.013, "swept_half_length": 0.32, "swept_half_width": 0.30,
              "monitored_velocity_topic": "/cmd_vel/nav",
              "require_floor_support": strict, "unknown_floor_speed": 0.087,
              "collision_footprint_topic": "/rover/collision_footprint",
              "footprint_topic": "/local_costmap/published_footprint"})
        check("collision_monitor", "collision_monitor", "/",
              {"observation_sources": ["scan", "depth"] if depth_enabled else ["scan"],
               "depth.topic": "/depth/collision",
               "FootprintApproach.footprint_topic": "/rover/collision_footprint"})
        check("depth_obstacles", "depth_obstacles", "/", {"hold_footprint_half": [0.31, 0.27],
              "require_rgbd_pair": False, "decimation": 1})
    finally:
        ros.shutdown()
