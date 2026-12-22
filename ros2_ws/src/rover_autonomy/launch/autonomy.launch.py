"""Layers 2-4: slam_toolbox mapping, Nav2 (swerve MPPI + collision monitor), D455 depth
obstacles, mission manager.

Needs odom -> base_link (rover_estimation), /scan (rover_lidar or rover_sim; SLAM
and Nav2 read /scan_upright, which scan_upright makes from it) and,
for the depth layer, the D455 depth image (realsense2_camera or rover_sim). Without
depth the depth layer stays empty and Nav2 runs on the LiDAR alone.

map:=<maps_dir>/<name> (saved with the mission command save_map) starts
slam_toolbox in localisation mode on that pose graph instead of mapping. The
rover must start at the saved home pose (<name>.home.json), which becomes
both the localisation start pose and the mission home.
Final velocity goes to /cmd_vel/nav; drive_node gives operator teleop priority.
"""
import json
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

NAV2_NODES = ["controller_server", "smoother_server", "planner_server", "behavior_server",
              "bt_navigator", "waypoint_follower", "velocity_smoother", "collision_monitor"]


def _slam_and_mission(context, slam):
    path = os.path.expanduser(LaunchConfiguration("map").perform(context))
    params = [slam]
    minimum = LaunchConfiguration("min_mapping_range").perform(context)
    if minimum:
        params.append({"min_laser_range": float(minimum)})
    if not path:
        return [Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
                     parameters=params, output="screen", condition=IfCondition(LaunchConfiguration("use_slam"))),
                Node(package="rover_autonomy", executable="mission_node", name="mission", output="screen")]
    with open(path + ".home.json") as f:
        home = [float(v) for v in json.load(f)["home"]]
    return [Node(package="slam_toolbox", executable="localization_slam_toolbox_node", name="slam_toolbox",
                 parameters=[*params, {"mode": "localization", "map_file_name": path, "map_start_pose": home}],
                 output="screen"),
            Node(package="rover_autonomy", executable="mission_node", name="mission", output="screen",
                 parameters=[{"home_pose": home}])]


def _nodes(context):
    share = get_package_share_directory("rover_autonomy")
    nav2 = os.path.join(share, "config", "nav2.yaml")
    with open(nav2) as f:
        config = yaml.safe_load(f)
    footprint = yaml.safe_load(config["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
    footprint_text = LaunchConfiguration("footprint_override").perform(context)
    if footprint_text:
        footprint = yaml.safe_load(footprint_text)
        nav2 = RewrittenYaml(source_file=nav2, root_key="", param_rewrites={"footprint": footprint_text},
                             convert_types=False).perform(context)
    height = LaunchConfiguration("base_height_override").perform(context)
    depth_geometry = {"base_height": float(height)} if height else {}
    approach = config["collision_monitor"]["ros__parameters"]["FootprintApproach"]
    recovery_size = {"half_length": max(abs(x) for x, _ in footprint),
                     "half_width": max(abs(y) for _, y in footprint),
                     "footprint_topic": approach.get("footprint_topic") or "/local_costmap/published_footprint"}
    slam = os.path.join(share, "config", "slam.yaml")
    depth = os.path.join(share, "config", "depth.yaml")
    axis_motion = IfCondition(LaunchConfiguration("axis_motion")).evaluate(context)
    controller_config = [nav2]
    if axis_motion:
        controller_config.append(os.path.join(share, "config", "axis_controller.yaml"))
    smoother_input = "cmd_vel/axis_requested" if axis_motion else "cmd_vel_nav"
    cmd = [("cmd_vel", "cmd_vel_nav")]
    # use_depth_costmap:=false keeps the D455 out of Nav2 (costmaps and the
    # collision monitor); depth_obstacles still runs and is recorded.
    depth_on = {"depth_layer.enabled": ParameterValue(LaunchConfiguration("use_depth_costmap"), value_type=bool)}
    # SmacPlanner2D searches centre cells. Keep a body-sized exclusion even
    # when the vehicle requests no additional cost band. Numeric simulation
    # overrides still specify the total radius in metres.
    def clearance(which):
        padding = float(LaunchConfiguration("footprint_padding").perform(context))
        value = LaunchConfiguration(which).perform(context)
        radius = max(recovery_size["half_length"], recovery_size["half_width"]) + padding
        return {"footprint_padding": padding,
                "inflation_layer.inflation_radius": radius if value == "footprint" else float(value)}
    return [
        OpaqueFunction(function=_slam_and_mission, args=[slam]),
        Node(package="nav2_controller", executable="controller_server", output="screen",
             parameters=[*controller_config, depth_on, clearance("local_inflation")], remappings=cmd),
        Node(package="nav2_smoother", executable="smoother_server", name="smoother_server",
             output="screen", parameters=[nav2]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             output="screen", parameters=[nav2, depth_on, clearance("global_inflation")]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server",
             output="screen", parameters=[nav2], remappings=cmd),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             output="screen", parameters=[nav2, {"default_nav_to_pose_bt_xml": os.path.join(
                 share, "behavior_trees", "navigate_rover.xml")}]),
        Node(package="nav2_waypoint_follower", executable="waypoint_follower", name="waypoint_follower",
             output="screen", parameters=[nav2]),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
             output="screen", parameters=[nav2],
             remappings=[("cmd_vel", smoother_input), ("cmd_vel_smoothed", "cmd_vel_smoothed")]),
        Node(package="nav2_collision_monitor", executable="collision_monitor", name="collision_monitor",
             output="screen", parameters=[nav2], condition=IfCondition(LaunchConfiguration("use_depth_costmap"))),
        Node(package="nav2_collision_monitor", executable="collision_monitor", name="collision_monitor",
             output="screen", parameters=[nav2, {"observation_sources": ["scan"]}],
             condition=UnlessCondition(LaunchConfiguration("use_depth_costmap"))),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen", parameters=[{"autostart": True, "node_names": NAV2_NODES, "bond_timeout": 8.0}]),
        Node(package="rover_autonomy", executable="scan_upright", name="scan_upright", output="screen",
             remappings=[("/scan", LaunchConfiguration("scan_topic"))]),
        Node(package="rover_autonomy", executable="escape", name="escape", output="screen",
             parameters=[recovery_size, {"axis_motion": axis_motion, "steer_geometry_json":
                         LaunchConfiguration("steer_geometry").perform(context)}]),
        Node(package="rover_autonomy", executable="people", name="people", output="screen",
             condition=IfCondition(LaunchConfiguration("use_people"))),
        Node(package="rover_autonomy", executable="depth_obstacles", name="depth_obstacles",
             parameters=[depth, {**depth_geometry, "decimation": ParameterValue(
                 LaunchConfiguration("depth_decimation"), value_type=int)}], output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_depth_costmap", default_value="true"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("min_mapping_range", default_value=""),
        # People detection (rover_autonomy/people.py): needs an ONNX model on the
        # Jetson (~/rover-capstone/models/yolov8n_320.onnx); off until one is installed.
        DeclareLaunchArgument("use_people", default_value="false"),
        DeclareLaunchArgument("footprint_padding", default_value="0.02"),
        DeclareLaunchArgument("local_inflation", default_value="0.5"),
        DeclareLaunchArgument("global_inflation", default_value="0.6"),
        DeclareLaunchArgument("use_slam", default_value="true"),
        # The simulator renders a 128x96 depth image and passes 1; the D455 at 640x480 uses 4.
        DeclareLaunchArgument("depth_decimation", default_value="4"),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("footprint_override", default_value=""),
        DeclareLaunchArgument("base_height_override", default_value=""),
        DeclareLaunchArgument("axis_motion", default_value="false"),
        DeclareLaunchArgument("steer_geometry", default_value=""),   # drive.launch.py: limited steering
        OpaqueFunction(function=_nodes),
    ])
