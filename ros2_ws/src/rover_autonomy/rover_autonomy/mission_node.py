"""Layer 4 ROS executor for behavior_trees/mission.xml (see docs/06)."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from datetime import datetime
import json
import math
import os
import signal
import time
import uuid

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID
from rover_drive.sensor_qos import sensor_input_qos

try:
    from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph
except ImportError:          # slam_toolbox not installed: save_map is unavailable
    DeserializePoseGraph = SerializePoseGraph = None

from rover_interfaces.msg import Decision, FlipState
from rover_core.mission_command import normalize_mission_command
from rover_core.swerve import Twist2D, Wheel

from .mission_state import ACTIVE, FINAL_VELOCITY_TOPIC, PRECISION_MISSIONS, drive_deadline
from .final_approach import ApproachConfig, PoseController
from .mission_recovery import (AutoResume, GoalRetry, NavigationRecovery, drive_reports_battery_critical,
                               drive_reports_estop, drive_reports_wheel_motion, load as load_checkpoint, same_content,
                               save as save_checkpoint, snapshot)
from .frontier_gain import LOW_REMAINING_M2
from .frontier_progress import FrontierProgress
from .frontier_costmap import FrontierCostmap
from .exploration_localization import ExplorationLocalization
from .localization_health import TOPIC as LOCALIZATION_HEALTH_TOPIC
from .explore_budget import BudgetDefaults, GainWindow, PlannedLeg, TravelledReturn
from .breadcrumbs import Breadcrumbs, InvertedReturn
from .flip_recovery import FlipGoalWait, LANDING_TIMEOUT_S, RECOVERY_DECIDER
from .flip_match import compose, inverse
from . import mission_home
from .mission_policy import MissionPolicy
from .mission_tree import installed_tree_paths
from .goal_integrity import GoalGrid


ACTION_ACK_TIMEOUT_S = 3.0
ACTION_SETTLE_TIMEOUT_S = 10.0


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _planar(position, rotation):
    return position.x, position.y, _yaw(rotation)


@dataclass(frozen=True)
class HomeSample:
    stamp: int
    scan: LaserScan
    odom: tuple
    laser: tuple
    pose: tuple | None


class MissionNode(MissionPolicy, Node):
    def __init__(self, shared_tf=None):
        super().__init__("mission")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.stall_s = p("stall_s", 40.0).value
        self.odom_frame = p("odom_frame", "odom").value
        # EXPLORE only. A frontier goal that brings the rover no closer by
        # explore_progress_m within explore_progress_s is dropped (and blacklisted):
        # an unreachable frontier planned through unknown space sent the rover down
        # the corridor and round in circles for 3 min (2026-12-10). Within
        # explore_reach_m the frontier counts as reached and the next one is chosen,
        # without the slow final approach and turn to the goal heading.
        self.explore_progress_s = p("explore_progress_s", 25.0).value
        self.explore_progress_m = p("explore_progress_m", 0.3).value
        self.explore_reach = p("explore_reach_m", 0.5).value
        self.reached = []                   # [x, y, until]: frontiers just reached, skipped a while
        self.low_cell_v = p("low_cell_v", 3.55).value
        self.low_soc = p("low_soc", 0.2).value
        self.explore_policy = p("explore_policy", "budget_and_gain").value
        self.explore_alt_viewpoints = p("explore_alt_viewpoints", False).value
        self.retreat_tree = p("retreat_tree", "").value
        self.frontier_tree = p("frontier_tree", "").value
        self.localization = ExplorationLocalization()
        self.localization_state = None
        self.last_speed_limit = None
        # Provisional range coefficients above the existing low-pack reserve.
        budget = BudgetDefaults()
        self.range_per_soc = p("explore_m_per_full_soc", budget.metres_per_soc).value
        self.range_per_volt = p("explore_m_per_cell_volt", budget.metres_per_volt).value
        self.detour_factor = max(1., p("explore_return_detour_factor", budget.detour_factor).value)
        self.route_grace = p("explore_route_grace_s", budget.route_grace_s).value
        self.gain_window_s = p("explore_gain_window_s", budget.gain_window_s).value
        self.gain_m2 = p("explore_min_gain_m2", budget.minimum_gain_m2).value
        self.low_remaining_m2 = p("explore_low_remaining_m2", LOW_REMAINING_M2).value
        self.battery_timeout = p("battery_timeout_s", 1.5).value
        self.frontier_min_length = p("frontier_min_length", 0.45).value
        self.frontier_clearance = p("frontier_clearance", 0.3).value
        self.frontier_selection = p("frontier_selection", "cluster_tour").value
        if self.frontier_selection not in ("legacy", "cluster_tour"):
            raise ValueError(f"unknown frontier_selection {self.frontier_selection!r}")
        self.frontier_footprint_radius = p("frontier_footprint_radius", .445).value
        self.frontier_view_radius = p("frontier_view_radius", self.frontier_footprint_radius).value
        self.frontier_gain = p("frontier_gain", 1.0).value
        self.replan_s = p("explore_replan_s", 8.0).value
        self.blacklist_s = p("blacklist_s", 90.0).value
        self.blacklist_max = p("blacklist_max", 2).value
        self.maps_dir = os.path.expanduser(p("maps_dir", "~/rover-capstone/maps").value)
        home_pose = [float(v) for v in p("home_pose", [0.0]).value]
        # Recovery (mission_recovery.py): resume after a drive dropout, continue after a respawn.
        self.launch_id = str(p("launch_id", "").value)
        self.checkpoint_path = os.path.expanduser(
            p("checkpoint_path", "~/.ros/rover_mission_checkpoint.json").value)
        self.checkpoint_max_age_s = float(p("checkpoint_max_age_s", 600.0).value)
        self.auto_resume = AutoResume(p("auto_resume_s", 3.0).value, p("auto_resume_max", 5).value)
        self.drive_estop = False
        self.wheel_motion = None
        self.battery_critical = False
        self.goal_retry = GoalRetry()
        self.navigation_recovery = NavigationRecovery()
        self.navigation_cancel = None
        self.pose_stamp_ns = None
        self.goal_sent_at = None
        self.result_time = None
        self.saved = None
        self.saved_at = -math.inf
        self.saver = (self.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
                      if SerializePoseGraph else None)
        self.map_saved = None

        self.tf = Buffer() if shared_tf is None else shared_tf
        self.tf_listener = TransformListener(self.tf, self) if shared_tf is None else None
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.follow = ActionClient(self, FollowPath, "follow_path")
        self.nav_cancel_client = self.create_client(CancelGoal, "navigate_to_pose/_action/cancel_goal")
        self.follow_cancel_client = self.create_client(CancelGoal, "follow_path/_action/cancel_goal")
        self.nav_result_client = self.create_client(
            NavigateToPose.Impl.GetResultService, "navigate_to_pose/_action/get_result")
        self.follow_result_client = self.create_client(
            FollowPath.Impl.GetResultService, "follow_path/_action/get_result")
        self.pending_goal_ids = {}
        self.action_queries = {}
        self.goal_grid_message = None
        self.nav_destination = None
        self.nav_intermediate = False
        self.flip_wait = FlipGoalWait()
        self.inverted_since = self.inverted_health = self.retrace = None
        self.rejected_native_landing = None
        self.inverted_deadline = 0.
        self.breadcrumbs = Breadcrumbs()
        self.inverted_return = InvertedReturn()
        self.pending_actions = set()
        self.bt_node = None
        self.final_phase = "nav"
        self.final_controller = None
        limits = p("final_velocity_limits", [0.0]).value
        if len(limits) == 9:
            config = ApproachConfig(**{k: p("final_" + k, v).value for k, v in vars(ApproachConfig()).items()})
            wheels = [Wheel(*row) for row in json.loads(p("final_steer_geometry", "[]").value)]
            self.final_controller = PoseController(
                config, limits[:3], limits[3:6], limits[6:], wheels,
                p("final_steer_hold_speed", 0.0).value, p("final_independent_axes", False).value)
            self.final_velocity = self.create_publisher(TwistStamped, FINAL_VELOCITY_TOPIC, 1)
            self.final_timer = self.create_timer(min(.05, p("final_period_s", 0.1).value),
                                                 lambda: self._run_tree("precision"))
            self.final_timer.cancel()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/rover/mission/command", self._on_command, 10)
        self.create_subscription(String, LOCALIZATION_HEALTH_TOPIC, self._on_localization, 1)
        self.pub_speed_limit = self.create_publisher(SpeedLimit, "speed_limit", 1)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        self.navigation_obstacles = FrontierCostmap()
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, 1)
        self.create_subscription(Path, "/plan", self._on_plan, 1)
        self.create_subscription(LaserScan, "/scan_upright", self._on_navigation_scan, sensor_input_qos)
        self.create_subscription(String, "/rover/battery", self._on_battery, 10)
        self.create_subscription(String, "/rover/drive_status", self._on_drive,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Bool, "/rover/estop", self._on_estop, latched)
        self.create_subscription(FlipState, "/rover/flip_state", self._on_flip, 10)
        self.create_subscription(Decision, "/rover/decision", self._on_flip_result, 10)
        self.pub_status = self.create_publisher(String, "/rover/mission_status", 10)
        self.pub_decision = self.create_publisher(Decision, "/rover/decision", 10)

        self.state = "IDLE"
        self.mission = None                 # dict describing the mission in force
        self.paused_from = None
        self.detail = "waiting for a mission"
        self.goal = None                    # (x, y, yaw) sent to Nav2
        self.goal_stamp_ns = 0
        self.goal_handle = None
        self.goal_seq = 0
        self.result = None                  # (seq, status) from the last finished goal
        self.home = tuple(home_pose) if len(home_pose) == 3 else None
        self.pose = None
        self.map = None
        self.free_m2 = None
        self.frontiers = []
        self.reach_map = None
        self.reach_component = None
        self.frontier_viewpoints = None
        self.frontier_component = None
        self.frontier_route_component = None
        self.frontier_live_component = None
        self.frontier_live_interior = None
        self.map_frontiers = []
        self.frontier_tour = None
        self.component_area = 0.
        self.visible_unknown_m2 = None
        self.used_alternates = {}
        self.active_alternate = self.alternate_cache_key = None
        self.alternate_options = {}
        self.routes = self.routes_map = self.unpriced_route = None
        self.return_trail = TravelledReturn()
        self.nav_plan = None
        self.gain_history = GainWindow()
        self.frontier_visits = []
        self.return_budget = {}
        self.blacklist = []                 # [x, y, until (monotonic), count]
        self.no_frontier_ticks = 0
        self.last_replan = 0.0
        self.progress = (time.monotonic(), None)
        self.battery = None
        self.battery_until = -math.inf
        self.battery_rtb = False
        self.drive_until = -math.inf
        self.estop = False
        self.events = []
        self.started = None
        self.goals_reached = 0
        self.goals_failed = 0
        checkpoint = load_checkpoint(self.checkpoint_path, self.launch_id, self.checkpoint_max_age_s)
        self._restore(checkpoint)
        self._init_home_session(checkpoint, len(home_pose) == 3)
        self.mission_tree = self._create_mission_tree(*installed_tree_paths())
        self.create_timer(0.5, self._tick)
        self.get_logger().info("mission manager ready: goto, patrol, explore, home")

    def destroy_node(self):
        if self.home_worker is not None:
            self.home_worker.shutdown(wait=False, cancel_futures=True)
        self.mission_tree.close()
        return super().destroy_node()

    # ── helpers ───────────────────────────────────────────────────────
    def event(self, text):
        self.events = (self.events + [f"{datetime.now():%H:%M:%S} {text}"])[-10:]
        self.get_logger().info(text)

    def decide(self, action, reason, goal=None, inputs=None):
        d = Decision()
        d.header.stamp = self.get_clock().now().to_msg()
        d.header.frame_id = self.map_frame
        d.decider = f"mission_node/{self.state.lower()}"
        d.action = action
        d.reason = reason
        if goal is not None:
            d.goal.header = d.header
            d.goal.pose.position.x, d.goal.pose.position.y = float(goal[0]), float(goal[1])
            d.goal.pose.orientation.z = math.sin(goal[2] / 2)
            d.goal.pose.orientation.w = math.cos(goal[2] / 2)
        data = dict(inputs or {})
        if self.bt_node is not None:
            data["bt_node"] = self.bt_node
        d.inputs_json = json.dumps(data)
        self.pub_decision.publish(d)

    def _lookup_pose(self, timeout=0.05):
        try:
            t = self.tf.lookup_transform(self.map_frame, self.base_frame, Time(),
                                         timeout=Duration(seconds=timeout))
        except TransformException:
            self.pose_stamp_ns = None
            return None
        self.pose_stamp_ns = Time.from_msg(t.header.stamp).nanoseconds
        tr = t.transform
        return (tr.translation.x, tr.translation.y, _yaw(tr.rotation))

    def _map_correction(self):
        try:
            tf = self.tf.lookup_transform(self.map_frame, self.odom_frame, Time())
        except TransformException:
            return None, None
        tr = tf.transform
        return Time.from_msg(tf.header.stamp).nanoseconds, (tr.translation.x, tr.translation.y, _yaw(tr.rotation))

    def _confirm_landing_reference(self):
        if self.goal is None or self.navigation_recovery.scan_stamp is None:
            return
        applied = self.flip_wait.correction_to_check(self.bt.now, self.pose_stamp_ns)
        if applied is None:
            return
        try:
            matched = self.tf.lookup_transform(self.map_frame, self.odom_frame,
                                               Time(nanoseconds=applied)).transform
        except TransformException:
            return  # TF and the landing decision arrive independently.
        self.navigation_recovery.confirm_flip_reference(
            (matched.translation.x, matched.translation.y, _yaw(matched.rotation)))
        self.flip_wait.checked = self.flip_wait.pending

    def _progress_odom(self):
        try:
            tf = self.tf.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException:
            return None
        age = (self.get_clock().now().nanoseconds - Time.from_msg(tf.header.stamp).nanoseconds) * 1e-9
        point = tf.transform.translation
        if -.05 <= age <= .5 and math.isfinite(point.x) and math.isfinite(point.y):
            return point.x, point.y
        return None

    def _breadcrumb_poses(self, clock, map_pose, healthy):
        try:
            tf = self.tf.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException:
            return None
        stamp = Time.from_msg(tf.header.stamp)
        if not 0 <= clock.nanoseconds - stamp.nanoseconds <= self.navigation_recovery.max_age:
            return None
        odom = tf.transform
        mapped = None
        if healthy and map_pose is not None:
            try:
                transform = self.tf.lookup_transform(self.map_frame, self.base_frame, stamp).transform
                mapped = (transform.translation.x, transform.translation.y, _yaw(transform.rotation))
            except TransformException:
                pass
        return stamp.nanoseconds, (odom.translation.x, odom.translation.y, _yaw(odom.rotation)), mapped

    # ── inputs ────────────────────────────────────────────────────────
    def _on_map(self, m):
        self.map = m
        self.free_m2 = None

    def _on_localization(self, msg):
        try:
            report = json.loads(msg.data)
        except ValueError:
            return
        self.localization.observe(report, self.get_clock().now().nanoseconds * 1e-9)
        if (isinstance(report, dict) and self.localization.report is not None
                and report.get("stamp_s") == self.localization.report[0]):
            self.inverted_health = report["stamp_s"], report.get("inverted")

    def _on_flip(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.flip_wait.landing.stamp:
            return
        face = msg.inverted if msg.state in (FlipState.UPRIGHT, FlipState.INVERTED) else None
        now = time.monotonic()
        self.flip_wait.observe(stamp, face, now)
        if face and (self.inverted_since is None or self.flip_wait.pending == stamp):
            self.inverted_since, self.inverted_deadline = stamp, now + LANDING_TIMEOUT_S
        elif not face:
            self.inverted_since = None

    def _on_flip_result(self, msg):
        if msg.decider == RECOVERY_DECIDER:
            try:
                inputs = json.loads(msg.inputs_json)
                landing = inputs["landing_stamp_ns"]
                if msg.action in ("native_rejected", "native_accepted"):
                    if landing == self.inverted_since:
                        self.rejected_native_landing = landing if msg.action == "native_rejected" else None
                else:
                    self.flip_wait.result(landing, inputs["tf_stamp_ns"])
            except (ValueError, TypeError, KeyError):
                return

    def _on_navigation_scan(self, scan):
        stamp = Time.from_msg(scan.header.stamp).nanoseconds
        if stamp > (self.navigation_recovery.scan_stamp or 0):
            self.home_scans.appendleft(scan)
        self.navigation_recovery.scan(stamp)

    def _on_costmap(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        old = self.goal_grid_message
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        old_stamp = (old.header.stamp.sec * 1_000_000_000 + old.header.stamp.nanosec) if old is not None else 0
        if stamp < old_stamp and now_ns >= old_stamp - 50_000_000:
            return  # delayed pre-resize geometry cannot replace the newer grid
        self.navigation_obstacles.receive(msg, self.map_frame, now_ns)
        # Keep the latest message even if unusable: a malformed resize or frame
        # must not silently leave the previous bounds authorizing a new goal.
        self.goal_grid_message = msg
        grid = GoalGrid.from_message(msg, self.map_frame, now_ns)
        # Missing/stale data is not evidence of a resize. It prevents new
        # dispatch; the BT obtains live bounds before allowing FollowPath.
        if self.goal is not None and self.retrace is None and grid is not None and grid.cell(self.goal) is None:
            self.decide("invalidate_goal", "current costmap no longer contains dispatched goal", goal=self.goal)
            self._cancel_goal()

    def _on_plan(self, m):
        self.nav_plan = None
        stamp = Time.from_msg(m.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if (self.state == "EXPLORE" and self.goal is not None and stamp >= self.goal_stamp_ns
                and m.header.frame_id == self.map_frame and -.05 <= age <= 2.5):
            points = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
            self.nav_plan = PlannedLeg.from_points(points, time.monotonic() - max(0., age))

    def _on_battery(self, m):
        self.battery, self.battery_until = None, -math.inf
        try:
            report = json.loads(m.data)
        except (TypeError, ValueError):
            return
        if not isinstance(report, dict) or report.get("status", "ok") != "ok":
            return
        battery = report.get("battery")
        age_ms = report.get("age_ms", 0)
        if not isinstance(battery, dict) or type(age_ms) not in (int, float) or not math.isfinite(age_ms):
            return
        if 0 <= age_ms < 1000 * self.battery_timeout:
            self.battery = battery
            self.battery_until = time.monotonic() + self.battery_timeout - age_ms / 1000

    def _on_drive(self, m):
        self.drive_until = drive_deadline(m.data)
        self.drive_estop = drive_reports_estop(m.data)
        if self.drive_estop:
            self.home_command = None
        self.battery_critical = drive_reports_battery_critical(m.data)
        self.wheel_motion = drive_reports_wheel_motion(m.data)
        self._run_tree("drive")

    def _on_estop(self, m):
        self.estop = bool(m.data)
        if self.estop:
            self.home_command = None
            self._run_tree("estop")

    def _on_command(self, m):
        try:
            cmd = normalize_mission_command(json.loads(m.data))
        except ValueError:
            return
        if cmd is not None:
            if getattr(self, "home_waiting", False) and cmd["action"] not in ("cancel", "pause", "save_map"):
                self.home_command = cmd
                return
            if cmd["action"] in ("cancel", "pause"):
                self.home_command = None
            self._run_tree("command", cmd)

    def _tick(self):
        self._reconcile_actions()
        if getattr(self, "home_waiting", False):
            self._restore_session_home()
            if self.home_waiting:
                self._publish_status()
                return
        if getattr(self, "home_command", None) is not None and self._can_start():
            command, self.home_command = self.home_command, None
            self._run_tree("command", command)
        if getattr(self, "home_unconfirmed", False):
            self._recheck_home_reference()
        self._run_tree("tick")
        if getattr(self, "home_store", None) is not None:
            self._save_session_home()

    def _init_home_session(self, checkpoint, explicit_map):
        self.home_scans = deque(maxlen=3)
        self.home_note = ""
        self.home_waiting = False
        self.home_command = None
        self.home_unconfirmed = False
        self.home_recheck = None
        self.home_live_work = None
        self.home_store = self.home_worker = self.home_loader = None
        self.home_snapshot = self.home_candidate = None
        self.home_work = self.home_service = self.home_staging = None
        self.home_seed = self.home_fit = None
        self.home_retry_at = 0.
        self.home_probe_stamp = 0
        boot = mission_home.boot_id()
        if explicit_map or not boot or DeserializePoseGraph is None:
            return
        domain = self.context.get_domain_id()
        self.home_store = mission_home.HomeStore(os.path.join(self.maps_dir, f".mission-home-{domain}"),
                                                boot, (self.map_frame, self.odom_frame, self.base_frame))
        self.home_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="mission-home")
        try:
            saved = self.home_store.load()
        except ValueError as exc:
            if checkpoint is None:
                self._home_fallback(str(exc))
            return
        if checkpoint is not None or saved is None:
            self.home_snapshot = saved
            return
        self.home_candidate = saved
        self.home = saved.home
        self.home_waiting = True
        self.home_note = "checking saved HOME against a live scan"
        self.home_deadline = time.monotonic() + mission_home.RESTORE_S
        self.home_loader = self.create_client(DeserializePoseGraph, "/slam_toolbox/deserialize_map")
        self.create_subscription(PoseWithCovarianceStamped, "pose", self._on_home_fit, 10)

    def _home_inputs(self, *, mapped=True):
        now = self.get_clock().now().nanoseconds
        for scan in self.home_scans:
            stamp = Time.from_msg(scan.header.stamp)
            if not 0 < stamp.nanoseconds <= now <= stamp.nanoseconds + NavigationRecovery.max_age:
                continue
            try:
                odom = self.tf.lookup_transform(self.odom_frame, self.base_frame, stamp).transform
                laser = self.tf.lookup_transform(self.base_frame, scan.header.frame_id, stamp).transform
                base = self.tf.lookup_transform(self.map_frame, self.base_frame, stamp).transform if mapped else None
            except TransformException:
                continue  # A slightly earlier scan may already have all its transforms.
            odom, laser = (_planar(t.translation, t.rotation) for t in (odom, laser))
            pose = _planar(base.translation, base.rotation) if base is not None else None
            if all(map(math.isfinite, (*odom, *laser, *(pose or ())))):
                return HomeSample(stamp.nanoseconds, scan, odom, laser, pose)
        return None

    def _on_home_fit(self, msg):
        if self.home_seed is not None and msg.header.frame_id == self.map_frame:
            stamp = Time.from_msg(msg.header.stamp)
            if stamp.nanoseconds > self.home_seed[2] and (self.home_fit is None or stamp > self.home_fit[0]):
                pose = msg.pose.pose
                fitted = _planar(pose.position, pose.orientation)
                if all(map(math.isfinite, fitted)):
                    self.home_fit = stamp, fitted

    def _home_map_ready(self, since=0, home=None):
        m = self.map
        if (m is None or m.header.frame_id != self.map_frame or not m.data
                or Time.from_msg(m.header.stamp).nanoseconds <= since):
            return False
        if home is None:
            return True
        info = m.info
        origin = _planar(info.origin.position, info.origin.orientation)
        x, y, _ = compose(inverse(origin), home)
        return 0 <= x < info.width * info.resolution and 0 <= y < info.height * info.resolution

    def _home_fallback(self, reason):
        # Never silently replace the original HOME with the restart location.
        self.home_work = None
        self.home_waiting = True
        self.home_deadline = time.monotonic() + mission_home.RESTORE_S
        self.home_note = f"Saved HOME retained: {reason}; retrying restoration"

    def _restore_session_home(self):
        saved, now = self.home_candidate, time.monotonic()
        if saved is None:
            return

        if self.home_service is not None:
            if not self.home_service.done():
                # A request that may still change map frames must settle before a goal uses either frame.
                if now >= self.home_deadline:
                    self.home_note = "waiting for SLAM to finish loading the HOME map"
                return
            future, self.home_service = self.home_service, None
            # Humble DeserializePoseGraph has an empty response. Transport
            # completion is followed by the map/pose checks, not a result code.
            if future.exception() is not None or future.result() is None:
                self.home_seed = None
                self._home_fallback("SLAM graph service failed")
                return
            self.home_deadline = now + mission_home.RESTORE_S
            if self.home_unconfirmed:
                self._finish_home_restore(saved, self.home_seed[0], self.home_seed[1], self.home_seed[2])
                return
        if now >= self.home_deadline:
            if (self.home_seed is not None and saved.stationary and saved.odom is not None
                    and saved.breadcrumbs):
                sample = self._home_inputs(mapped=False)
                if sample is not None:
                    odom, seed, _ = self.home_seed
                    self.home_unconfirmed = True
                    self._finish_home_restore(saved, sample.odom,
                                              mission_home.carry_pose(seed, odom, sample.odom), sample.stamp)
                    return
            reason = "live SLAM pose disagreed with saved map" if self.home_seed else "no supported restart scan fit"
            self.home_seed = self.home_fit = None
            self._home_fallback(reason)
            return

        if self.home_seed is not None:
            sample = self._home_inputs()
            odom, seed, requested = self.home_seed
            if (sample is None or self.home_fit is None or sample.stamp <= self.home_fit[0].nanoseconds
                    or not self._home_map_ready(requested, saved.home)):
                return
            fit_stamp, fitted = self.home_fit
            try:
                fit_tf = self.tf.lookup_transform(self.odom_frame, self.base_frame, fit_stamp).transform
            except TransformException:
                return
            expected = mission_home.carry_pose(seed, odom, sample.odom)
            native = mission_home.carry_pose(fitted, _planar(fit_tf.translation, fit_tf.rotation), sample.odom)
            if all(mission_home.near(pose, expected, mission_home.FIT_SHIFT_M, mission_home.FIT_TURN_RAD)
                   for pose in (sample.pose, native)):
                self._finish_home_restore(saved, sample.odom, expected, sample.stamp)
            return

        sample = self._home_inputs(mapped=False)
        if (sample is not None and self.home_loader.service_is_ready()
                and saved.stationary and self._home_parked()
                and saved.odom is not None and saved.breadcrumbs):
            # Parked dead reckoning is independent of scan observability. Load
            # immediately, including while E-STOP inhibits drive readiness.
            trail = Breadcrumbs()
            if trail.restore(saved.breadcrumbs) and trail.points:
                if self.home_work is not None:
                    self.home_work.cancel()
                    self.home_work = None
                req = DeserializePoseGraph.Request()
                req.filename, req.match_type = str(saved.prefix), req.START_AT_GIVEN_POSE
                req.initial_pose.x, req.initial_pose.y, req.initial_pose.theta = saved.anchor
                self.home_seed = sample.odom, saved.anchor, sample.stamp
                self.home_unconfirmed = True
                self.home_service = self.home_loader.call_async(req)
                self.home_note = "loading saved HOME graph for parked odometry retrace"
                return
        if self.home_work is not None:
            if not self.home_work.done():
                return
            work, self.home_work = self.home_work, None
            try:
                seed = work.result()
            except (OSError, ValueError):
                self._home_fallback("saved match grid could not be read")
                return
            if (seed is not None and sample is not None and self.home_loader.service_is_ready()
                    and mission_home.near(self.home_probe_odom, sample.odom,
                                          mission_home.PARKED_SHIFT_M, mission_home.PARKED_TURN_RAD)):
                seed = mission_home.carry_pose(seed, self.home_probe_odom, sample.odom)
                req = DeserializePoseGraph.Request()
                req.filename, req.match_type = str(saved.prefix), req.START_AT_GIVEN_POSE
                req.initial_pose.x, req.initial_pose.y, req.initial_pose.theta = seed
                self.home_seed = sample.odom, seed, self.get_clock().now().nanoseconds
                self.home_service = self.home_loader.call_async(req)
                self.home_note = "checking SLAM's loaded HOME map and pose"
            return
        if (sample is not None and sample.stamp > self.home_probe_stamp and now >= self.home_retry_at
                and self.home_loader.service_is_ready()):
            self.home_probe_stamp, self.home_probe_odom = sample.stamp, sample.odom
            self.home_retry_at = now + 1.
            self.home_work = self.home_worker.submit(mission_home.register, saved, sample.laser, sample.scan)

    def _finish_home_restore(self, saved, odom, mapped, stamp):
        trail = Breadcrumbs()
        if saved.odom is not None and saved.breadcrumbs and trail.restore(saved.breadcrumbs):
            trail.rebase(saved.odom, saved.anchor, odom, mapped, stamp)
            self.breadcrumbs = trail
        self.home, self.home_snapshot, self.home_waiting = saved.home, replace(saved, odom=odom, anchor=mapped), False
        self.home_candidate = self.home_seed = None
        self.home_note = ("restored original HOME, map and trail; retracing without a confirmed map fit"
                          if self.home_unconfirmed else "restored original HOME, map and trail after LiDAR confirmation")
        self.event(self.home_note)

    def _recheck_home_reference(self):
        """Recover map navigation while following odometry; never wait for a fit."""
        sample = self._home_inputs()
        if self.home_recheck is not None:
            if not self.home_recheck.done():
                return
            work, self.home_recheck = self.home_recheck, None
            try:
                fit = work.result()
            except (OSError, ValueError):
                return
            if fit is not None and sample is not None:
                expected = mission_home.carry_pose(fit, self.home_probe_odom, sample.odom)
                if mission_home.near(expected, sample.pose, mission_home.FIT_SHIFT_M, mission_home.FIT_TURN_RAD):
                    self.home_unconfirmed = False
                    self.home_note = "saved map fit recovered; normal localization policy resumed"
                    self.event(self.home_note)
            return
        if sample is not None and sample.stamp > self.home_probe_stamp and time.monotonic() >= self.home_retry_at:
            saved = self.home_snapshot
            prior = mission_home.carry_pose(saved.anchor, saved.odom, sample.odom)
            self.home_probe_stamp, self.home_probe_odom = sample.stamp, sample.odom
            self.home_retry_at = time.monotonic() + 1.
            self.home_recheck = self.home_worker.submit(mission_home.register, replace(saved, anchor=prior),
                                                        sample.laser, sample.scan)

    def _can_start(self):
        if getattr(self, "home_waiting", False):
            return False
        return super()._can_start()

    def _session_trail(self, sample):
        """Save only the remaining return, without mutating the live cursor."""
        trail = self.breadcrumbs.snapshot()
        route = self.retrace
        cursor = route.get("cursor", route.get("saved_cursor")) if route is not None else None
        if cursor is None and route is not None:
            cursor = route.get("saved_cursor")
        if type(cursor) is int and cursor >= 0:
            saved = Breadcrumbs()
            if saved.restore(trail) and saved.points:
                saved.begin()
                cursor = saved.recent_cursor(min(cursor, len(saved.points) - 1), sample.odom)
                saved.points = saved.points[:cursor + 1]
                saved.record(sample.stamp, sample.odom, None)
                trail = saved.snapshot()
        return trail

    def _home_parked(self):
        # E-STOP makes drive_deadline expire; it does not mean the rover moved.
        # An explicit moving-wheel report still takes precedence.
        return self.wheel_motion is not True and (
            self.estop or self.drive_estop
            or (self.wheel_motion is False and time.monotonic() < self.drive_until))

    def _save_session_home(self):
        now = time.monotonic()
        parked = self._home_parked()
        if self.home_service is not None:
            if not self.home_service.done():
                return
            future, self.home_service = self.home_service, None
            snapshot = self.home_staging
            ok = future.exception() is None and future.result() is not None and future.result().result == 0
            if ok:
                self.home_work = self.home_worker.submit(self.home_store.commit, snapshot)
            else:
                self.home_staging = None
                self.home_store.discard(snapshot)
                self.event("HOME snapshot could not be serialized by SLAM")
            return
        if self.home_work is not None:
            if not self.home_work.done():
                return
            work, self.home_work = self.home_work, None
            committing = self.home_staging is not None
            self.home_staging = None
            try:
                snapshot = work.result()
            except (OSError, ValueError) as exc:
                self.event(f"HOME snapshot could not be saved ({exc})")
                return
            if snapshot is None:
                self.event("HOME snapshot deferred: the parked scan did not match the map")
                return
            if committing:
                self.home_snapshot = snapshot
                self.event("HOME and SLAM graph saved for a stack restart")
                return
            if not self.saver.service_is_ready():
                self.home_store.discard(snapshot)
                return
            req = SerializePoseGraph.Request()
            req.filename = str(snapshot.prefix)
            self.home_staging, self.home_service = snapshot, self.saver.call_async(req)
            return

        sample = self._home_inputs(mapped=not self.home_unconfirmed)
        if (sample is not None and self.home_snapshot is not None
                and self.home == self.home_snapshot.home):
            if self.home_live_work is not None and self.home_live_work.done():
                try:
                    self.home_live_work.result()
                except (OSError, ValueError) as exc:
                    self.event(f"HOME trail could not be saved ({exc})")
                self.home_live_work = None
            if self.home_live_work is None:
                saved = self.home_snapshot
                anchor = (sample.pose if not self.home_unconfirmed and
                          (self.localization_state == "ok" or saved.odom is None) else
                          mission_home.carry_pose(saved.anchor, saved.odom, sample.odom))
                self.home_live_work = self.home_worker.submit(self.home_store.save_trail, saved, anchor, sample.odom,
                                                              self._session_trail(sample), parked)
        if (self.home_unconfirmed or now < self.home_retry_at or self.home is None
                or not self.saver.service_is_ready() or not self._home_map_ready(home=self.home)):
            return
        if sample is None:
            return
        m, prev = self.map, self.home_snapshot
        info = m.info
        origin = _planar(info.origin.position, info.origin.orientation)
        extent = (info.height, info.width, *origin[:2])
        if (prev is not None and prev.home == self.home and prev.extent == extent
                and mission_home.near(prev.anchor, sample.pose, mission_home.FIT_SHIFT_M, mission_home.FIT_TURN_RAD)):
            return
        if len(m.data) != info.height * info.width or not all(map(math.isfinite, origin)):
            return
        self.home_retry_at = now + mission_home.SAVE_RETRY_S
        grid = np.asarray(m.data, dtype=np.int8).reshape(info.height, info.width)
        self.home_work = self.home_worker.submit(self.home_store.prepare, self.home, sample.pose,
                                                 grid, info.resolution, origin, sample.laser, sample.scan,
                                                 sample.odom, self.breadcrumbs.snapshot(), parked)

    def _save_map(self, name):
        name = "".join(c for c in name if c.isalnum() or c in "-_")[:40] or "map"
        if self.saver is None or not self.saver.service_is_ready() or self.home is None:
            self.event("save_map: slam_toolbox or home pose not available")
            return
        os.makedirs(self.maps_dir, exist_ok=True)
        path = os.path.join(self.maps_dir, name)
        with open(path + ".home.json", "w") as f:
            json.dump({"home": list(self.home)}, f)
        req = SerializePoseGraph.Request()
        req.filename = path

        def done(fut):
            ok = fut.result() is not None and fut.result().result == 0
            self.map_saved = path if ok else None
            self.event(f"map saved to {path}" if ok else f"map save failed ({path})")
        self.saver.call_async(req).add_done_callback(done)

    # ── Nav2 goals ────────────────────────────────────────────────────
    def _send_nav_goal(self, x, y, yaw, *, behavior_tree=""):
        self.dispatch_exhausted = False
        if (self.state not in ACTIVE or self.pending_actions or self.estop or self.drive_estop
                or time.monotonic() >= self.drive_until):
            return False
        now_ns = self.get_clock().now().nanoseconds
        grid = GoalGrid.from_message(self.goal_grid_message, self.map_frame, now_ns)
        if grid is None or self.pose is None or grid.cell(self.pose) is None:
            self.detail = "navigation awaiting current global grid and in-map pose"
            return False
        if not all(math.isfinite(v) for v in (x, y)) or (yaw is not None and not math.isfinite(yaw)):
            self.detail = "navigation rejected non-finite destination"
            return False
        destination = (x, y, yaw)
        intermediate = grid.cell((x, y)) is None
        if intermediate:
            point = grid.intermediate(self.pose, (x, y), self.frontier_footprint_radius)
            if point is None:
                self.dispatch_exhausted = True
                self.detail = "distant destination has no checked in-map intermediate"
                return False
            x, y = point
            yaw = None
        if yaw is None and self.pose is not None:     # face the direction of travel
            yaw = math.atan2(y - self.pose[1], x - self.pose[0])
        yaw = 0.0 if yaw is None else yaw
        g = NavigateToPose.Goal()
        if not behavior_tree and self.state == "EXPLORE" and self.frontier_selection == "cluster_tour":
            behavior_tree = self.frontier_tree
        g.behavior_tree = behavior_tree
        g.pose = PoseStamped()
        g.pose.header.frame_id = self.map_frame
        stamp = self.get_clock().now()
        g.pose.header.stamp = stamp.to_msg()
        self.goal_stamp_ns = stamp.nanoseconds
        self.nav_plan = None
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.nav_destination, self.nav_intermediate = destination, intermediate
        self._dispatch(self.nav, g, (x, y, yaw))
        self.decide("nav_dispatch", "checked intermediate" if intermediate else "checked destination",
                    goal=self.goal, inputs={"requested": destination, "bounds": grid.bounds,
                    "grid_stamp_ns": grid.stamp_ns, "frame": grid.frame,
                    "goal_stamp_ns": self.goal_stamp_ns, "seq": self.goal_seq,
                    "goal_id": bytes(self.pending_goal_ids[self.goal_seq][1].uuid).hex()})
        return True

    def _send_breadcrumb_path(self, points):
        if not self.follow.server_is_ready():
            return False
        goal = FollowPath.Goal()
        goal.controller_id = "FollowPath"
        goal.path.header.frame_id = self.odom_frame
        goal.path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in points:
            pose = PoseStamped()
            pose.header = goal.path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.path.poses.append(pose)
        self.nav_destination, self.nav_intermediate = None, False
        self.final_phase = "nav"
        self._dispatch(self.follow, goal, points[-1])
        return True

    def _dispatch(self, client, message, goal):
        self.goal_seq += 1
        seq = self.goal_seq
        self.goal = goal
        if self.mission is not None:
            self.mission.pop("arrival", None)
            self.mission.pop("dispatch_wait", None)
        if self.retrace is not None:
            self.retrace.pop("arrival", None)
            self.retrace.pop("dispatch_wait", None)
        self.goal_sent_at = time.monotonic()
        self.goal_handle = None
        self.result = None
        self.navigation_cancel = None
        self.navigation_recovery.begin_leg()
        self.progress = (time.monotonic(), self._retrace_pose() if client is self.follow else self.pose)
        self.frontier_progress = FrontierProgress(seq, time.monotonic())
        self.pending_actions.add(seq)
        goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        cancel_client = self.nav_cancel_client if client is self.nav else self.follow_cancel_client
        self.pending_goal_ids[seq] = cancel_client, goal_id
        result_client, service = ((self.nav_result_client, NavigateToPose.Impl.GetResultService)
                                  if client is self.nav else
                                  (self.follow_result_client, FollowPath.Impl.GetResultService))
        self.action_queries[seq] = {"client": result_client, "service": service, "future": None,
                                    "sent": time.monotonic(), "cancel_at": None,
                                    "query_at": -math.inf, "accepted": False}
        if self.final_controller is not None and self.state in PRECISION_MISSIONS:
            self.final_timer.reset()  # prepare while Nav2 is still moving
        fut = client.send_goal_async(message, goal_uuid=goal_id)
        fut.add_done_callback(lambda f, s=seq: self._accepted(f, s))

    def _accepted(self, fut, seq):
        handle = fut.result()
        pending = self.pending_goal_ids.get(seq)
        self.decide("nav_accepted", "action response", inputs={"seq": seq,
                    "goal_id": bytes(pending[1].uuid).hex() if pending else None,
                    "accepted": handle.accepted, "current": seq == self.goal_seq})
        if not handle.accepted:
            self._action_terminal(seq, GoalStatus.STATUS_ABORTED)
            return
        if seq not in self.pending_actions:
            handle.cancel_goal_async()  # already reconciled via this UUID's result
            return
        self.action_queries[seq]["accepted"] = True
        if seq == self.goal_seq:
            self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, s=seq: self._finished(f, s))
        if seq != self.goal_seq:
            handle.cancel_goal_async()

    def _finished(self, fut, seq):
        self._action_terminal(seq, fut.result().status)

    def _action_terminal(self, seq, status):
        if seq not in self.pending_actions:
            return  # duplicate GetResult/normal callback must not replace a newer result
        self.pending_actions.discard(seq)
        self.action_queries.pop(seq, None)
        pending = self.pending_goal_ids.pop(seq, None)
        self.decide("nav_result", "action terminal", inputs={"seq": seq, "status": status,
                    "goal_id": bytes(pending[1].uuid).hex() if pending else None,
                    "current": seq == self.goal_seq})
        if seq == self.goal_seq:
            self.goal_handle = None
            self.result = (seq, status, time.monotonic())
            if self.final_controller is not None:
                self._drive_final_approach()  # no mission-tick + timer wait
        if getattr(self, "bt", None) is None and hasattr(self, "mission_tree") and self.state in ACTIVE:
            self._run_tree("tick")  # intermediate/retrace successors need the same fast handover

    def _reconcile_actions(self):
        """Resolve UUID ownership, including a restarted server's UNKNOWN reply."""
        now = time.monotonic()
        for seq, query in list(self.action_queries.items()):
            if now - query["sent"] < ACTION_ACK_TIMEOUT_S and query["cancel_at"] is None:
                continue
            future = query["future"]
            if (future is not None and not future.done()
                    and now - query["query_at"] >= ACTION_ACK_TIMEOUT_S):
                # A restart can strand a GetResult request at the old server.
                # Renew the query, retaining UUID ownership until a reply.
                future.cancel()
                query["future"] = None
            if future is not None and future.done():
                try:
                    status = future.result().status
                except Exception:
                    status = None  # transport failure is not the server's UNKNOWN
                query["future"] = None
                if status == GoalStatus.STATUS_UNKNOWN:
                    # GetResult replies UNKNOWN when this server has no record
                    # of the UUID (e.g. after respawn). It cannot hold new goals
                    # hostage. A delayed acceptance is still cancelled by _accepted.
                    self.event(f"navigation server no longer knows action {seq}: releasing UUID")
                    self._action_terminal(seq, GoalStatus.STATUS_ABORTED)
                    continue
                if status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                    self._action_terminal(seq, status)
                    continue
            # GetResult may itself remain pending until the server terminates.
            if query["future"] is None and now - query["query_at"] >= 1.0 and query["client"].service_is_ready():
                request = query["service"].Request()
                request.goal_id = self.pending_goal_ids[seq][1]
                query["future"] = query["client"].call_async(request)
                query["query_at"] = now
            if not query["accepted"] or query["cancel_at"] is not None:
                if query["cancel_at"] is None:
                    query["cancel_at"] = now
                self._cancel_action_uuid(seq)
                if now - query["cancel_at"] >= ACTION_SETTLE_TIMEOUT_S and self.state in ACTIVE:
                    self._cancel_goal()
                    self.state = "FAILED"
                    self.detail = "navigation action UUID did not settle: no replacement dispatched"
                    self.event(self.detail)
                    self.decide("fail", self.detail, inputs={"seq": seq})

    def _cancel_action_uuid(self, seq):
        cancel_client, goal_id = self.pending_goal_ids[seq]
        if seq in self.action_queries:
            query = self.action_queries[seq]
            if query["cancel_at"] is None:
                query["cancel_at"] = time.monotonic()
        if cancel_client.service_is_ready():
            request = CancelGoal.Request()
            request.goal_info.goal_id = goal_id
            future = cancel_client.call_async(request)
            future.add_done_callback(lambda f, s=seq: self._cancel_response(f, s))
            self.decide("nav_cancel", "invalidate pending action", inputs={
                "seq": seq, "goal_id": bytes(goal_id.uuid).hex()})

    def _cancel_goal(self):
        phase = getattr(self, "final_phase", "nav")
        if phase in ("handoff", "pose"):
            self._stop_final_approach("normal")
        elif phase != "nav":
            self.final_phase = "normal"
        if self.final_controller is not None:
            self.final_timer.cancel()
        self.goal_seq += 1               # late results of the old goal are ignored
        # Cancellation cannot wait for the acceptance callback: under load the
        # server may already have accepted a queued retry while our future is
        # still unresolved (B, 2026-12-12 04:46:39). Address it by its known UUID.
        for seq in list(self.pending_goal_ids):
            self._cancel_action_uuid(seq)
        self.goal_retry.reset()
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        self.nav_plan = None
        self.goal = None
        self.result = None
        if self.mission is not None:
            self.mission.pop("arrival", None)
        if self.retrace is not None:
            self.retrace.pop("arrival", None)
        self.navigation_cancel = None
        self.nav_destination, self.nav_intermediate = None, False

    def _cancel_response(self, future, seq):
        try:
            response = future.result()
            self.decide("nav_cancel_response", "action cancel acknowledgement", inputs={
                "seq": seq, "return_code": response.return_code,
                "goals_canceling": [bytes(g.goal_id.uuid).hex() for g in response.goals_canceling]})
        except Exception as error:
            self.get_logger().warn(f"cancel response unavailable for action {seq}: {error}")

    def _take_result(self):
        if self.result is None or self.result[0] != self.goal_seq:
            return None
        status = self.result[1]
        # When the goal finished, not when the tick consumed it, decides
        # whether the abort was immediate (GoalRetry). The time travels with
        # its own result, so a discarded result cannot lend it to the next.
        self.result_time = self.result[2] if len(self.result) > 2 else time.monotonic()
        self.result = None
        completed_goal = self.goal
        self.goal = None
        if self.nav_intermediate and status == GoalStatus.STATUS_SUCCEEDED:
            self.nav_intermediate = False
            if (not self._fresh_final_pose(self.pose) or completed_goal is None
                    or math.dist(self.pose[:2], completed_goal[:2]) > ApproachConfig().radius_m):
                self.event("unconfirmed intermediate success: replanning the requested destination")
                return GoalStatus.STATUS_ABORTED
            self.goal_retry.reset()
            self.event("in-map intermediate reached: continuing to requested destination")
            return None
        self.nav_intermediate = False
        return status

    def _request_navigation_cancel(self):
        for seq in list(self.pending_goal_ids):
            self._cancel_action_uuid(seq)
        cancel = self.navigation_cancel
        if cancel is not None and cancel.done() and not cancel.result().goals_canceling:
            self.navigation_cancel = None
        if self.goal_handle is not None and self.navigation_cancel is None:
            self.navigation_cancel = self.goal_handle.cancel_goal_async()

    def _fresh_final_pose(self, pose):
        stamp, scan = self.pose_stamp_ns, self.navigation_recovery.scan_stamp
        if pose is None or not stamp or not scan or self.flip_wait.blocks_dispatch(time.monotonic(), stamp):
            return False
        now = self.get_clock().now().nanoseconds
        return (all(map(math.isfinite, pose)) and 0 <= now - stamp <= NavigationRecovery.max_age
                and 0 <= now - scan <= NavigationRecovery.max_age)

    def _publish_final_twist(self, twist):
        msg = TwistStamped()
        msg.header.frame_id = self.base_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = twist.vx, twist.vy, twist.wz
        self.final_velocity.publish(msg)

    def _stop_final_approach(self, phase):
        self.final_timer.cancel()
        self._publish_final_twist(Twist2D())
        self.final_phase = phase

    def _publish_localization_speed(self):
        use_cap = self.state == "EXPLORE" and not self.bt.flip_context
        cap = self.localization.speed_limit(self.localization_state) if use_cap else 0.
        if cap or self.last_speed_limit != cap:
            self.pub_speed_limit.publish(SpeedLimit(percentage=True, speed_limit=cap))
            if self.pub_speed_limit.get_subscription_count():
                self.last_speed_limit = cap

    # ── main loop ─────────────────────────────────────────────────────
    # ── recovery ──────────────────────────────────────────────────────
    def _checkpoint(self):
        """Write the mission record when it changes, and every 30 s so it stays fresh."""
        if not self.launch_id:
            return
        now = time.monotonic()
        elapsed = round(now - self.started, 1) if self.started and self.state in ACTIVE + ("PAUSED",) else None
        record = snapshot(self.launch_id, self.state, self.paused_from, self.auto_resume.cause, self.mission,
                          self.home, self.battery_rtb, self.goals_reached, self.goals_failed,
                          self.blacklist, elapsed, now)
        record["breadcrumbs"] = self.breadcrumbs.snapshot()
        record["pending_actions"] = [
            {"seq": seq, "uuid": list(goal_id.uuid),
             "kind": "nav" if client is self.nav_cancel_client else "follow"}
            for seq, (client, goal_id) in self.pending_goal_ids.items()]
        if self.retrace is not None:
            record["breadcrumb_return"] = True
            record["retrace"] = {"resume": self.retrace.get("resume"), "failures": self.retrace["failures"],
                                 "cursor": self.retrace.get("saved_cursor", self.retrace["cursor"]),
                                 "alternatives": self.retrace["alternatives"].snapshot()}
        if same_content(record, self.saved) and now - self.saved_at < 30.0:
            return
        try:
            save_checkpoint(self.checkpoint_path, record)
        except (OSError, TypeError, ValueError) as e:
            self.get_logger().warn(f"mission checkpoint not written: {e}", throttle_duration_sec=60)
            return
        self.saved, self.saved_at = record, now

    def _restore_actions(self, records):
        """Cancel the previous mission process's UUIDs before replacing a leg."""
        now = time.monotonic()
        for record in records:
            seq, goal_id = record["seq"], UUID(uuid=record["uuid"])
            nav = record["kind"] == "nav"
            cancel = self.nav_cancel_client if nav else self.follow_cancel_client
            client = self.nav_result_client if nav else self.follow_result_client
            service = (NavigateToPose if nav else FollowPath).Impl.GetResultService
            self.goal_seq = max(self.goal_seq, seq + 1)
            self.pending_actions.add(seq)
            self.pending_goal_ids[seq] = cancel, goal_id
            self.action_queries[seq] = {"client": client, "service": service, "future": None,
                                        "sent": now, "cancel_at": now, "query_at": -math.inf,
                                        "accepted": True}

    def _grid(self):
        m = self.map
        g = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        return g, m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y)

    def _publish_status(self):
        fr = sorted(self.frontiers, key=lambda f: f.distance)[:12] if self.state == "EXPLORE" else []
        m = self.mission or {}
        if self.map is not None and self.free_m2 is None:
            g, res, _ = self._grid()
            self.free_m2 = round(float(np.count_nonzero((g >= 0) & (g <= 25))) * res * res, 1)
        st = {
            "state": self.state, "detail": self.detail,
            "pause_cause": self.auto_resume.cause if self.state == "PAUSED" else None,
            "goal": [round(v, 2) for v in self.goal[:2]] if self.goal and self.retrace is None else None,
            "waypoints": [[round(a, 2), round(b, 2)] for a, b, _ in m.get("points", [])],
            "index": m.get("index"), "loop": m.get("loop"),
            "frontiers": [[round(f.x, 2), round(f.y, 2), round(f.length, 1)] for f in fr],
            "blacklist": [[round(b[0], 2), round(b[1], 2)] for b in self.blacklist
                          if b[3] >= self.blacklist_max or b[2] > time.monotonic()],
            "home": [round(v, 2) for v in self.home] if self.home else None,
            "pose": [round(v, 3) for v in self.pose] if self.pose else None,
            "nav_ready": self.nav.server_is_ready(),
            "drive_ready": not self.estop and time.monotonic() < self.drive_until,
            "free_m2": self.free_m2, "estop": self.estop, "battery_rtb": self.battery_rtb,
            "return_budget": self.return_budget,
            "retrace_home": self.retrace is not None,
            "home_restore": self.home_note,
            "goal_settling": self.final_phase == "pose" and self.final_controller.settled_since is not None,
            "localization_health": self.localization_state if self.state == "EXPLORE" else None,
            "elapsed_s": round(time.monotonic() - self.started, 1) if self.started and self.state in ACTIVE else None,
            "reached": self.goals_reached, "failed": self.goals_failed, "map_saved": self.map_saved,
            "events": self.events,
        }
        self.pub_status.publish(String(data=json.dumps(st)))


def main():
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node._cancel_goal()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
