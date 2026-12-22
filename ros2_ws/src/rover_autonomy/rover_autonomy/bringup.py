"""Construct the common autonomy graph from adapter and chassis data."""
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import uuid
from xml.etree import ElementTree

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString, RewrittenYaml
from rover_drive.controller import configured_steering_limits, steering_limits_required

from .backup import BT_REPLACEMENTS
from .controller_profile import controller_profile, smoother_input_topic
from .flip_recovery import SLAM_NATIVE_TF_TOPIC

NAV2_NODES = ["controller_server", "smoother_server", "planner_server", "behavior_server",
              "bt_navigator", "waypoint_follower", "velocity_smoother", "collision_monitor"]


# A9 robustness (docs/08): an upper-layer node that crashes comes back after
# 2 s. The Nav2 lifecycle manager notices the broken bond, waits up to 20 s
# for the respawned server and brings the stack up again; the mission node
# continues from its checkpoint (mission_recovery.py). slam_toolbox is not
# respawned: a new process starts a new map frame, so home and the map would
# no longer match. Layer 0 (drive, safety) has its own launch and does
# not depend on any of these.
RESPAWN = {"respawn": True, "respawn_delay": 2.0}
LAUNCH_ID = uuid.uuid4().hex


def _slam_and_mission(slam, swept_radius, view_radius, final_approach, retreat_tree, frontier_tree,
                      saved_map, minimum, base_height, laser_frame, mission_overrides):
    path = os.path.expanduser(saved_map)
    with open(slam, encoding="utf-8") as stream:
        slam_params = yaml.safe_load(stream)["slam_toolbox"]["ros__parameters"]
    frames = {key: slam_params[key] for key in ("map_frame", "odom_frame")}
    mission_profile = {"frontier_footprint_radius": swept_radius, "frontier_view_radius": view_radius,
                       # A respawned mission node keeps the checkpoint for this SLAM map.
                       "launch_id": LAUNCH_ID, "retreat_tree": retreat_tree, "frontier_tree": frontier_tree,
                       "base_frame": slam_params["base_frame"], **frames,
                       **final_approach, **mission_overrides}
    # The adapter owns map -> odom for normal SLAM poses and landing corrections.
    adapter = {key: slam_params[key] for key in (*frames, "base_frame", "scan_topic",
                                                "max_laser_range", "transform_timeout")}
    adapter["publish_period"] = slam_params["transform_publish_period"]
    # Remap the broadcaster on the SLAM node only. Humble's dedicated
    # TransformListener node still receives the public odometry TF.
    native_tf = [("slam_toolbox:/tf", SLAM_NATIVE_TF_TOPIC)]
    slam_overrides = {}
    if minimum is not None:
        adapter["min_laser_range"] = slam_overrides["min_laser_range"] = minimum
    params = [slam, slam_overrides]
    health = Node(package="rover_autonomy", **RESPAWN, executable="localization_health", output="screen",
             parameters=[{**frames, "base_frame": slam_params["base_frame"],
                          "scan_topic": slam_params["scan_topic"], "base_height": base_height,
                          "raw_laser_frame": laser_frame,
                          "minimum_travel_distance": slam_params["minimum_travel_distance"],
                          "minimum_travel_heading": slam_params["minimum_travel_heading"]}])
    executable = "async_slam_toolbox_node"
    if path:
        with open(path + ".home.json", encoding="utf-8") as f:
            home = [float(v) for v in json.load(f)["home"]]
        executable = "localization_slam_toolbox_node"
        params.append({"mode": "localization", "map_file_name": path, "map_start_pose": home})
        mission_profile["home_pose"] = home
    slam_node = Node(package="slam_toolbox", executable=executable, name="slam_toolbox",
                     parameters=params, remappings=native_tf, output="screen")
    return [health, slam_node], {"flip_localization": adapter, "mission": mission_profile}


# One rclpy process runs Python on one core at a time (GIL). A single
# companion saturated at 1.07 cores on the Jetson and delivered scans late
# to the mission (vehicle 2026-12-12 00:30). Keep mission/localization,
# people detection and station/recording in separate Python processes,
# with one TF buffer per role. The native depth and selector own their buffers.
PYTHON_GROUPS = (
    ("mission", "flip_localization"),
    ("people",),
)


def _python_processes(parameters, parameter_files):
    groups = [{n: parameters[n] for n in g if n in parameters} for g in PYTHON_GROUPS]
    rest = {n: v for n, v in parameters.items() if not any(n in g for g in PYTHON_GROUPS)}
    return [_python_process(g, parameter_files) for g in (*groups, rest) if g]


def _python_process(parameters, parameter_files):
    # Node launch renaming would rename every rclpy node in the process.
    # Use fully qualified YAML sections so each keeps its own overrides.
    with NamedTemporaryFile(mode="w", encoding="utf-8", suffix=".yaml", delete=False) as stream:
        yaml.safe_dump({f"/{name}": {"ros__parameters": specs}
                        for name, specs in parameters.items() if specs}, stream)
        overlay = stream.name
    return Node(package="rover_autonomy", executable="companion_nodes", **RESPAWN,
                parameters=[*parameter_files, overlay], arguments=list(parameters),
                output="screen", sigterm_timeout="9")


def autonomy_nodes(*args, **kwargs):
    # External test fixtures also import this entry point.
    from .one_launch import autonomy_nodes as production
    return production(*args, **kwargs)


def reference_nodes(context, geometry, *, physical_camera, scan_topic, saved_map="", fixture=None,
                   companion_parameters=None, parameter_files=(), startup_delay=0.):
    # Only the test harness supplies ablation overlays. The public entry points
    # resolve adapter data and always call the same production graph.
    fixture = fixture or {}
    limited = steering_limits_required(geometry["wheel_radius"],
        geometry.get("steer_asymmetric_limits", False) or geometry.get("steer_outward_only", False))
    wheels = configured_steering_limits(geometry) if limited else []
    steer_geometry = json.dumps(wheels)
    depth_enabled = fixture.get("depth_enabled", True)
    share = get_package_share_directory("rover_autonomy")
    nav2 = os.path.join(share, "config", "nav2.yaml")
    with open(nav2, encoding="utf-8") as f:
        config = yaml.safe_load(f)
    footprint = yaml.safe_load(config["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
    depth = os.path.join(share, "config", "depth.yaml")
    with open(depth, encoding="utf-8") as stream:
        native = yaml.safe_load(stream)["depth_obstacles"]["ros__parameters"]
    lidar = Path(get_package_share_directory("rover_lidar")) / "config" / "lidar.yaml"
    with lidar.open(encoding="utf-8") as stream:
        laser = yaml.safe_load(stream)["lidar"]["ros__parameters"]
    base_height = float(geometry["wheel_radius"])
    rewrites = {}
    min_mapping_range = None
    if "footprint_half" in geometry:
        x, y = geometry["footprint_half"]
        footprint = [[x, y], [x, -y], [-x, -y], [-x, y]]
        rewrites["footprint"] = json.dumps(footprint)
        if scan_topic == "/scan_external":
            lx, ly, _ = laser["mount_xyz"]
            min_mapping_range = math.hypot(x + abs(lx), y + abs(ly))
    nav2 = RewrittenYaml(source_file=nav2, root_key="", param_rewrites=rewrites,
                         convert_types=True).perform(context)
    approach = config["collision_monitor"]["ros__parameters"]["FootprintApproach"]
    recovery_size = {"half_length": max(abs(x) for x, _ in footprint),
                     "half_width": max(abs(y) for _, y in footprint),
                     "reobserve_camera_info": native["info_topic"],
                     "reobserve_min_range": native["min_range"],
                     "reobserve_voxel": native["voxel"],
                     "reobserve_monitor_timeout": config["collision_monitor"]["ros__parameters"]["source_timeout"],
                     "footprint_topic": "/local_costmap/published_footprint",
                     "collision_footprint_topic": approach["footprint_topic"]}
    vertices = approach.get("points", [])
    if vertices:
        recovery_size.update(swept_half_length=max(map(abs, vertices[::2])),
                             swept_half_width=max(map(abs, vertices[1::2])))
    local_costmap = config["local_costmap"]["local_costmap"]["ros__parameters"]
    padding = fixture.get("footprint_padding", local_costmap["footprint_padding"])
    recovery_size["footprint_padding"] = padding
    recovery_size["monitored_velocity_topic"] = config["collision_monitor"]["ros__parameters"]["cmd_vel_out_topic"]
    # Match the rectangle actually published to the Humble collision monitor.
    # The padded active footprint and the swept tyres can determine different axes.
    padded_half = (recovery_size["half_length"] + padding, recovery_size["half_width"] + padding)
    swept_half = tuple(max(half, recovery_size.get(key, 0.)) for half, key in
                       zip(padded_half, ("swept_half_length", "swept_half_width")))
    swept_radius = math.hypot(*swept_half)
    view_radius = math.hypot(*padded_half)
    # MPPI checks the steering-neutral footprint. Add the excess tyre
    # sweep to retained depth cells so a turn cannot cut across them.
    # The global centre-cell planner needs the full swept radius at lips.
    local_depth_padding = math.dist(swept_half, padded_half)
    slam = os.path.join(share, "config", "slam.yaml")
    planner_config = [nav2]
    retreat_tree = os.path.join(share, "behavior_trees", "retreat_known_space.xml")
    nav_tree = os.path.join(share, "behavior_trees", "navigate_rover.xml")
    early_backup = fixture.get("recovery", "early_backup") == "early_backup"
    if early_backup:
        nav_tree = ReplaceString(source_file=nav_tree, replacements=BT_REPLACEMENTS).perform(context)
        backups = ElementTree.parse(nav_tree).findall(".//BackUp")
        recovery_size["nav2_backup_distance"] = max(float(node.attrib["backup_dist"]) for node in backups)
    frontier_tree = ReplaceString(source_file=nav_tree,
                                  replacements={'planner_id="GridBased"': 'planner_id="KnownSpace"'}).perform(context)
    planner = config["planner_server"]["ros__parameters"]["GridBased"].copy()
    hybrid = fixture.get("planner_overlay")
    if hybrid:
        planner_config.append(hybrid)
        with open(hybrid, encoding="utf-8") as stream:
            planner.update(yaml.safe_load(stream)["planner_server"]["ros__parameters"]["GridBased"])
    planner_config.append({"planner_plugins": ["GridBased", "KnownSpace"],
                           "KnownSpace": {**planner, "allow_unknown": False, "tolerance": 0.,
                                          # Long lab detours exhausted 5,000 expansions.
                                          # Keep the same wall-clock planning budget.
                                          "max_iterations": 20000, "max_planning_time": .25}})
    overlays, axis_motion = controller_profile(os.path.join(share, "config"), wheels)
    pursuit = fixture.get("pursuit_overlay")
    if pursuit:
        overlays = [pursuit]
    axis_motion = fixture.get("axis_motion", axis_motion)
    recovery_size["reobserve_rpp_arc"] = bool(pursuit)
    controller_config = [nav2, *overlays]
    smoother = config["velocity_smoother"]["ros__parameters"]
    final_approach = {
        "final_velocity_limits": smoother["min_velocity"] + smoother["max_velocity"] + smoother["deadband_velocity"],
        "final_period_s": 1.0 / config["controller_server"]["ros__parameters"]["controller_frequency"],
        "final_steer_geometry": steer_geometry,
        "final_steer_hold_speed": geometry["steer_hold_speed"],
        "final_independent_axes": axis_motion,
    }
    cmd = [("cmd_vel", "cmd_vel_nav")]
    depth_on = {f"{name}.enabled": depth_enabled for name in ("depth_objects", "depth_drops")}
    if "terrain_caution" in fixture:
        depth_on["terrain_caution.enabled"] = fixture["terrain_caution"]
    # Only the scenario fixture can deliberately remove native depth evidence.
    def clearance(scope):
        local = scope == "local_costmap"
        params = {"footprint_padding": padding,
                  "depth_drops.mark_radius": local_depth_padding if local else swept_radius}
        if local:
            params["depth_objects.mark_radius"] = local_depth_padding
        key = "local_inflation" if local else "global_inflation"
        if key in fixture:
            params["inflation_layer.inflation_radius"] = fixture[key]
        return params

    localization, python_localization = _slam_and_mission(
        slam, swept_radius, view_radius, final_approach, retreat_tree, frontier_tree, saved_map,
        min_mapping_range, base_height, laser["frame_id"], fixture.get("mission", {}))
    python_nodes = {
        **(companion_parameters or {}), **python_localization,
        "people": {},
    }
    selector = Node(package="rover_autonomy", executable="backup_selector" if early_backup else "escape",
                    name="escape", **RESPAWN, output="screen",
                    parameters=[*parameter_files, {**recovery_size, "axis_motion": axis_motion,
                                "use_depth_guard": depth_enabled, "steer_geometry_json": steer_geometry,
                                **fixture.get("selector", {})}])
    depth_parameters = {**native, "base_height": base_height,
                        "corridor_half_width": recovery_size["half_width"],
                        "hold_footprint_half": [float(recovery_size["half_length"]),
                                                float(recovery_size["half_width"])],
                        "require_rgbd_pair": physical_camera,
                        "process_hz": 15.0 if physical_camera else native["process_hz"],
                        "decimation": native["decimation"] if physical_camera else 1}
    depth_node = Node(package="rover_autonomy", executable="depth_obstacles", **RESPAWN,
                      parameters=[*parameter_files, depth_parameters], output="screen",
                      sigterm_timeout="9")
    native_nodes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "nvblox.launch.py")),
            launch_arguments={"base_height_override": str(base_height)}.items()),
        *localization,
        Node(package="nav2_controller", **RESPAWN, executable="controller_server", output="screen",
             parameters=[*controller_config, depth_on, clearance("local_costmap")], remappings=cmd),
        Node(package="nav2_smoother", **RESPAWN, executable="smoother_server", name="smoother_server",
             output="screen", parameters=[nav2]),
        Node(package="nav2_planner", **RESPAWN, executable="planner_server", name="planner_server",
             output="screen", parameters=[*planner_config, depth_on, clearance("global_costmap")]),
        Node(package="nav2_behaviors", **RESPAWN, executable="behavior_server", name="behavior_server",
             output="screen", parameters=[nav2],
             remappings=[("cmd_vel", "/cmd_vel/behavior_requested")] if early_backup else cmd),
        Node(package="nav2_bt_navigator", **RESPAWN, executable="bt_navigator", name="bt_navigator",
             output="screen", parameters=[nav2, {"default_nav_to_pose_bt_xml": nav_tree}]),
        Node(package="nav2_waypoint_follower", **RESPAWN, executable="waypoint_follower", name="waypoint_follower",
             output="screen", parameters=[nav2]),
        Node(package="nav2_velocity_smoother", **RESPAWN, executable="velocity_smoother", name="velocity_smoother",
             output="screen", parameters=[nav2],
             remappings=[("cmd_vel", smoother_input_topic(axis_motion)), ("cmd_vel_smoothed", "cmd_vel_smoothed")]),
        Node(package="nav2_collision_monitor", **RESPAWN, executable="collision_monitor", name="collision_monitor",
             output="screen", parameters=[nav2, *([] if depth_enabled else [{"observation_sources": ["scan"]}])]),
        Node(package="nav2_lifecycle_manager", **RESPAWN, executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen", parameters=[{"autostart": True, "node_names": NAV2_NODES, "bond_timeout": 8.0,
                                     "attempt_respawn_reconnection": True,
                                     "bond_respawn_max_duration": 20.0}]),
    ]
    immediate = [selector, *_python_processes(python_nodes, parameter_files), depth_node]
    return [*immediate, TimerAction(period=startup_delay, actions=native_nodes)] if startup_delay else [
        *immediate, *native_nodes]
