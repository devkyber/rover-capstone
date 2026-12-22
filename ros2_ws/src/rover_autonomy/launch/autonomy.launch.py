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
import tempfile
import xml.etree.ElementTree as ET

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
    mission = {"active_explore": IfCondition(LaunchConfiguration("external_vehicle_io")).evaluate(context)}
    mission["retry_home_via_trail"] = mission["active_explore"]
    if mission["active_explore"]:
        with open(os.path.join(os.path.dirname(slam), "nav2.yaml"), encoding="utf8") as file:
            checker = yaml.safe_load(file)["controller_server"]["ros__parameters"]["goal_checker"]
        mission["home_xy_tolerance"] = float(checker["xy_goal_tolerance"])
    minimum = LaunchConfiguration("min_mapping_range").perform(context)
    if minimum:
        params.append({"min_laser_range": float(minimum)})
    if not path:
        return [Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
                     parameters=params, output="screen", condition=IfCondition(LaunchConfiguration("use_slam"))),
                Node(package="rover_autonomy", executable="mission_node", name="mission", output="screen",
                     parameters=[mission])]
    with open(path + ".home.json") as f:
        home = [float(v) for v in json.load(f)["home"]]
    return [Node(package="slam_toolbox", executable="localization_slam_toolbox_node", name="slam_toolbox",
                 parameters=[*params, {"mode": "localization", "map_file_name": path, "map_start_pose": home}],
                 output="screen"),
            Node(package="rover_autonomy", executable="mission_node", name="mission", output="screen",
                 parameters=[mission, {"home_pose": home}])]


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
    external = IfCondition(LaunchConfiguration("external_vehicle_io")).evaluate(context)
    tree = os.path.join(share, "behavior_trees", "navigate_rover.xml")
    if external:
        rate = 3.0
        nav2 = RewrittenYaml(source_file=nav2, root_key="", param_rewrites={
            "local_costmap.local_costmap.ros__parameters.obstacle_layer.plugin":
                "rover_route::ScanLayer",
            "local_costmap.local_costmap.ros__parameters.depth_layer.plugin":
                "rover_route::DepthLayer",
            "planner_server.ros__parameters.GridBased.plugin": "rover_route/SmoothPlanner",
            "planner_server.ros__parameters.expected_planner_frequency": str(rate),
            "global_costmap.global_costmap.ros__parameters.update_frequency": str(rate),
            "global_costmap.global_costmap.ros__parameters.static_layer.map_topic":
                "/rover/planning_map"}, convert_types=True).perform(context)
        behavior = ET.parse(tree)
        behavior.find(".//RateController").set("hz", str(rate))
        # The mission already selects a different approach while blocked.
        # Nav2 can retain an old recovery wait across a goal preemption.
        behavior.find(".//RoundRobin/Wait").set("wait_duration", "1")
        with tempfile.NamedTemporaryFile(suffix=".xml", delete=False) as f:
            behavior.write(f)
            tree = f.name
    controller_config = [nav2]
    if axis_motion:
        controller_config.append(os.path.join(share, "config", "axis_controller.yaml"))
    smoother_input = "cmd_vel/axis_requested" if axis_motion else "cmd_vel_nav"
    cmd = [("cmd_vel", "cmd_vel_nav")]
    # use_depth_costmap:=false keeps the D455 out of Nav2 (costmaps and the
    # collision monitor); depth_obstacles still runs and is recorded.
    depth_on = {"depth_layer.enabled": ParameterValue(LaunchConfiguration("use_depth_costmap"), value_type=bool)}
    # Clearance overrides (defaults = nav2.yaml, the simulated values); the vehicle
    # passes smaller ones for a cluttered lab (drive.launch.py).
    def clearance(which):
        radius = float(LaunchConfiguration(which).perform(context))
        settings = {"footprint_padding": ParameterValue(LaunchConfiguration("footprint_padding"), value_type=float),
                    "inflation_layer.inflation_radius": radius}
        if radius == 0.0:
            # Humble checks even a disabled plugin's radius against the inscribed
            # radius. Omit that plugin entirely without changing sensor layers.
            name = which.replace("_inflation", "_costmap")
            plugins = config[name][name]["ros__parameters"]["plugins"]
            settings["plugins"] = [p for p in plugins if p != "inflation_layer"]
        return settings
    planner = [nav2, depth_on, clearance("global_inflation")]
    if external:
        planner.append({"GridBased.drop_sweep": float(LaunchConfiguration("drop_sweep").perform(context))})
    navigation = [
        OpaqueFunction(function=_slam_and_mission, args=[slam]),
        Node(package="nav2_controller", executable="controller_server", output="screen",
             parameters=[*controller_config, depth_on, clearance("local_inflation")], remappings=cmd),
        Node(package="nav2_smoother", executable="smoother_server", name="smoother_server",
             output="screen", parameters=[nav2]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             output="screen", parameters=planner),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server",
             output="screen", parameters=[nav2], remappings=cmd),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             output="screen", parameters=[nav2, {"default_nav_to_pose_bt_xml": tree}]),
        Node(package="nav2_waypoint_follower", executable="waypoint_follower", name="waypoint_follower",
             output="screen", parameters=[nav2]),
    ]
    if external:
        # The installed vehicle owns the sensors, velocity selector, smoother,
        # collision monitor and drive. Nav2 outputs only /cmd_vel_nav requests.
        planners = [s for s in NAV2_NODES if s not in ("velocity_smoother", "collision_monitor")]
        return navigation + [
            Node(package="rover_autonomy", executable="planning_map", output="screen",
                 parameters=[{"half": [recovery_size["half_length"], recovery_size["half_width"]]}]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                 name="lifecycle_manager_long_run", output="screen",
                 parameters=[{"autostart": True, "node_names": planners, "bond_timeout": 8.0}])]
    return navigation + [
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
                         ParameterValue(LaunchConfiguration("steer_geometry"), value_type=str)}]),
        Node(package="rover_autonomy", executable="people", name="people", output="screen",
             condition=IfCondition(LaunchConfiguration("use_people"))),
        Node(package="rover_autonomy", executable="depth_obstacles", name="depth_obstacles",
             parameters=[depth, {**depth_geometry, "decimation": ParameterValue(
                 LaunchConfiguration("depth_decimation"), value_type=int)}], output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_depth_costmap", default_value="true"),
        DeclareLaunchArgument("external_vehicle_io", default_value="false"),
        DeclareLaunchArgument("drop_sweep", default_value="0.0"),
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
