"""Layer 4 mission manager: turns operator missions into Nav2 goals.

Missions (JSON on /rover/mission/command, sent by station_link):
  {"action": "goto", "x": m, "y": m, "yaw": rad (optional)}   one goal, map frame
  {"action": "patrol", "points": [[x, y], ...], "loop": true}  waypoints in order
  {"action": "explore"}     frontier exploration until the map is closed, then home
  {"action": "home"}        return to where the mission manager started
  {"action": "pause"} / {"action": "resume"} / {"action": "cancel"}
  {"action": "save_map", "name": "lab"}   keep the SLAM pose graph and home pose
            in maps_dir/<name>.posegraph/.data/.home.json; launch with map:=<that
            path> to localise on it instead of building a new map

With `home_pose` set (localisation on a saved map) home is that pose, not
the first pose seen.

Rules applied on every tick (2 Hz):
  * E-STOP (/rover/estop true) cancels the Nav2 goal and pauses the mission;
    RESUME continues it. Operator drive input still overrides Nav2 inside
    drive_node (teleop priority), so the operator can always take over.
  * Low battery (cell voltage or state of charge) aborts the mission and
    returns home once.
  * A goal that makes no progress for `stall_s` is cancelled; in EXPLORE the
    frontier is blacklisted for `blacklist_s` (a person or a closing door may
    have blocked it) and tried again later; after `blacklist_max` failures it
    stays out. Exploration ends when no frontier is left; the report says how
    many were given up as unreachable.
  * RETURN may rejoin a checked outbound segment during a local stall.
    After a failed leg it may also retry HOME via one earlier pose.
    Exhausted GOTO and RETURN end in FAILED, not DONE; a
    PATROL fails when a whole loop reaches no waypoint.
  * Every choice is published as rover_interfaces/Decision (recorded in the
    run bag) with the inputs that drove it.

Publishes /rover/mission_status (JSON, 2 Hz) for the Station.
"""
import json
import math
import os
import signal
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

try:
    from slam_toolbox.srv import SerializePoseGraph
except ImportError:          # slam_toolbox not installed: save_map is unavailable
    SerializePoseGraph = None

from rover_interfaces.msg import Decision
from rover_core.mission_command import normalize_mission_command

from .mission_state import ACTIVE, drive_deadline
from .frontier import (ExploreProgress, approach_grid, choose, choose_exploration, find_frontiers,
                       following_detour, obstructed_leg, open_exit, passage_plan, repeated_approach, side_approach)
from .return_trail import HomeProgress, ReturnTrail
from .side_trial import Trials


def baseline(node):
    return (node.state == "GOTO" and
            (getattr(node, "mission", None) or {}).get("side_trial") == "A")


def trial(node, method, *args):
    recorder = getattr(node, "trials", None)
    if recorder is not None:
        try:
            return getattr(recorder, method)(*args)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            node.get_logger().error(f"Trial logging unavailable: {exc}")
            node.trials = None


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def goal_yaw(goal, pose):
    """A deferred frontier has no yaw until dispatch. Use the same convention in logs."""
    x, y, yaw = goal
    if yaw is not None:
        return yaw
    return math.atan2(y-pose[1], x-pose[0]) if pose is not None else 0.


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.stall_s = p("stall_s", 40.0).value
        # EXPLORE only. A frontier goal that brings the rover no closer by
        # explore_progress_m within explore_progress_s is dropped (and blacklisted):
        # an unreachable frontier planned through unknown space sent the rover down
        # the corridor and round in circles for 3 min (2026-12-10). Within
        # explore_reach_m the frontier counts as reached and the next one is chosen,
        # without the slow final approach and turn to the goal heading.
        self.explore_progress_s = p("explore_progress_s", 25.0).value
        self.explore_progress_m = p("explore_progress_m", 0.3).value
        self.explore_reach = p("explore_reach_m", 0.5).value
        self.goal_best = (math.inf, time.monotonic())
        self.reached = []                   # [x, y, until]: frontiers just reached, skipped a while
        self.low_cell_v = p("low_cell_v", 3.55).value
        self.low_soc = p("low_soc", 0.2).value
        self.battery_timeout = p("battery_timeout_s", 1.5).value
        self.frontier_min_length = p("frontier_min_length", 0.45).value
        self.frontier_clearance = p("frontier_clearance", 0.3).value
        self.frontier_gain = p("frontier_gain", 1.0).value
        self.replan_s = p("explore_replan_s", 8.0).value
        self.blacklist_s = p("blacklist_s", 90.0).value
        self.blacklist_max = p("blacklist_max", 2).value
        self.retry_opening = p("retry_opening", True).value
        self.active_explore = p("active_explore", False).value
        self.home_radius = p("home_xy_tolerance", 0.).value
        p("home_require_yaw", not self.active_explore)
        self._home_sample = None
        self._pose_stamp = None
        self.alternate_active = False
        self.trail = ReturnTrail()
        # The field overlay opts in to map-checked return hints.
        self.retry_home_via_trail = p("retry_home_via_trail", False).value
        self.maps_dir = os.path.expanduser(p("maps_dir", "~/rover-capstone/maps").value)
        home_pose = [float(v) for v in p("home_pose", [0.0]).value]
        self.saver = (self.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
                      if SerializePoseGraph else None)
        self.map_saved = None

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/rover/mission/command", self._on_command, 10)
        self.pose_invalid = False
        self.goto_arrival = None
        self.review_pending = False
        self.grade_heading = None
        self.grade_until = -math.inf
        map_topic = "/rover/planning_map" if self.active_explore else "/map"
        self.create_subscription(OccupancyGrid, map_topic, self._on_map, latched)
        self._plan = None
        self._depth_samples = []
        if self.active_explore:
            self.create_subscription(Path, "/plan", self._observe_plan, qos_profile_sensor_data)
            self.create_subscription(PointCloud2, "/depth/guard", self._observe_guard, qos_profile_sensor_data)
            self.create_subscription(Bool, "/rover/pose_invalid", self._invalidate, latched)
            self.create_subscription(String, "/rover/flip_review", self._flip_review, latched)
            self.create_subscription(String, "/rover/terrain", self._terrain, 1)
        self.create_subscription(String, "/rover/battery", self._on_battery, 10)
        self.create_subscription(String, "/rover/drive_status", self._on_drive, 1)
        self.create_subscription(Bool, "/rover/estop", self._on_estop, latched)
        self.pub_status = self.create_publisher(String, "/rover/mission_status", 10)
        self.pub_decision = self.create_publisher(Decision, "/rover/decision", 10)

        self.state = "IDLE"
        self.mission = None                 # dict describing the mission in force
        self.paused_from = None
        self.detail = "waiting for a mission"
        self.goal = None                    # (x, y, yaw) sent to Nav2
        self.goal_handle = None
        self.goal_seq = 0
        self._nav_result = self._draining = None
        self._bypass = None
        self._sides = []
        self._passages = []
        self._failed_legs = []
        self._short_holds = []
        self.explore_progress = ExploreProgress()
        self._last_exit = -math.inf
        self._aborts = []
        self._no_exit = None
        self._origin_block = None
        self._recovery_until = -math.inf
        self.create_subscription(String, "/rover/escape_event", self._on_escape, 10)
        self.result = None                  # (seq, status) from the last finished goal
        self.home = tuple(home_pose) if len(home_pose) == 3 else None
        self.pose = None
        self.map = None
        self.frontiers = []
        self.blacklist = []                 # [x, y, until (monotonic), count]
        self.no_frontier_ticks = 0
        self.last_replan = 0.0
        self.progress = (time.monotonic(), None)
        self.explore_motion = self._translation = self.progress
        self.battery = None
        self.battery_until = -math.inf
        self.battery_rtb = False
        self.drive_until = -math.inf
        self.estop = False
        self.events = []
        self.started = None
        self.goals_reached = 0
        self.goals_failed = 0
        self.trials = None
        if self.active_explore and os.environ.get("ROVER_SIDE_TRIAL") == "1":
            try:
                self.trials = Trials()
            except OSError as exc:
                self.get_logger().error(f"Trial folder unavailable: {exc}")
        self.create_timer(0.5, self._tick)
        self.get_logger().info("mission manager ready: goto, patrol, explore, home")

    # ── helpers ───────────────────────────────────────────────────────
    def event(self, text):
        self.events = (self.events + [f"{time.strftime('%H:%M:%S')} {text}"])[-10:]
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
            yaw = goal_yaw(goal, self.pose)
            d.goal.pose.orientation.z = math.sin(yaw / 2)
            d.goal.pose.orientation.w = math.cos(yaw / 2)
        d.inputs_json = json.dumps(inputs or {})
        self.pub_decision.publish(d)

    def _lookup_pose(self):
        try:
            t = self.tf.lookup_transform(self.map_frame, self.base_frame, Time(),
                                         timeout=Duration(seconds=0.05))
        except TransformException:
            return None
        self._pose_stamp = Time.from_msg(t.header.stamp).nanoseconds*1.e-9
        tr = t.transform
        return (tr.translation.x, tr.translation.y, _yaw(tr.rotation))

    # ── inputs ────────────────────────────────────────────────────────
    def _on_map(self, m):
        self.map = m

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

    def _pause_motion(self, reason):
        if self.state in ACTIVE:
            trial(self, "finish", "PAUSED", time.monotonic())
            self.paused_from = self.state
            self._cancel_goal()
            self.state = "PAUSED"
            self.detail = reason + ": mission paused, press RESUME when the drive is ready"
            self.event(self.detail)
            self.decide("stop", reason)

    def _on_drive(self, m):
        self.drive_until = drive_deadline(m.data)
        if time.monotonic() >= self.drive_until:
            self._pause_motion("drive status reports unavailable or E-STOP")

    def _on_estop(self, m):
        self.estop = bool(m.data)
        if self.estop:
            self._pause_motion("operator E-STOP")

    def _observe_plan(self, msg):
        self._plan = None
        if msg.header.frame_id != self.map_frame or self.goal is None:
            return
        age = (self.get_clock().now().nanoseconds-Time.from_msg(msg.header.stamp).nanoseconds)*1.e-9
        if -.05 <= age < .75:
            self._plan = (time.monotonic()-max(age, 0.),
                          [(p.pose.position.x, p.pose.position.y) for p in msg.poses])

    def _observe_guard(self, msg):
        if msg.header.frame_id != self.base_frame or not (msg.header.stamp.sec or msg.header.stamp.nanosec):
            return
        stamp = Time.from_msg(msg.header.stamp)
        t = stamp.nanoseconds*1.e-9
        age = self.get_clock().now().nanoseconds*1.e-9-t
        if not -.05 <= age <= .35 or (self._depth_samples and t <= self._depth_samples[-1][0]):
            return
        try:
            tf = self.tf.lookup_transform(self.map_frame, self.base_frame, stamp).transform
        except TransformException:
            return
        try:
            xy = point_cloud2.read_points_numpy(msg, field_names=["x", "y"])
        except (AssertionError, ValueError, TypeError, IndexError, KeyError):
            self._depth_samples = []
            return
        xy = xy[np.isfinite(xy).all(axis=1) & (np.linalg.norm(xy, axis=1) < 2.)]
        angle = _yaw(tf.rotation)
        c, s = math.cos(angle), math.sin(angle)
        points = xy @ np.array([[c, s], [-s, c]]) + [tf.translation.x, tf.translation.y]
        self._depth_samples = self._depth_samples[-2:] + [(t, points)]

    def _terrain(self, msg):
        info = json.loads(msg.data)
        now = time.monotonic()
        age = self.get_clock().now().nanoseconds*1.e-9-info["t"]
        if (self.pose and info["confirmed"] and info["ramp"] and -.05 <= age < .45):
            if now >= self.grade_until:
                self.grade_heading = self.pose[2]
            self.grade_until = now+.45-age
        elif info["kind"] not in ("clear", "ramp"):
            self.grade_until = -math.inf

    def _flip_review(self, msg):
        if self.pose_invalid or not self.goto_arrival or self.state != "DONE":
            return
        try:
            report = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(report, dict) or report.get("arrival") != self.goto_arrival:
            return
        if report.get("phase") == "pending":
            self.review_pending = True
            self.detail = "Checking flip location · keep E-STOP on"
        elif report.get("phase") == "verified" and self.review_pending:
            self.review_pending = False
            self.detail = "Flip verified · HOME retained · release E-STOP then press HOME"
        else:
            return
        self.event(self.detail)

    def _invalidate(self, msg):
        if not msg.data or self.pose_invalid:
            return
        self.pose_invalid = True
        self.goto_arrival = None
        self.review_pending = False
        self._cancel_goal()
        self.home = self.pose = self.mission = self.paused_from = None
        self.blacklist, self.reached, self.frontiers = [], [], []
        self.trail = ReturnTrail()
        self.state = "FAILED"
        self.detail = "possible relocation: park and restart mapping before navigation"
        self.event(self.detail)
        self.decide("stop", self.detail)

    def _can_start(self):
        if getattr(self, "review_pending", False):
            self.detail = "Checking flip location · wait for verification"
            return False
        if getattr(self, "pose_invalid", False):
            self.detail = "position invalid: restart mapping before navigation"
            return False
        if self.estop or time.monotonic() >= self.drive_until:
            self.detail = "release E-STOP and wait for a ready drive before starting or resuming"
            self.event(self.detail)
            return False
        return True

    def _on_command(self, m):
        try:
            cmd = normalize_mission_command(json.loads(m.data))
        except ValueError:
            return
        if cmd is None:
            return
        action = cmd["action"]
        if action == "goto":
            x, y = cmd["x"], cmd["y"]
            self._start("GOTO", {"points": [[x, y, cmd.get("yaw")]], "loop": False}, f"go to ({x:.2f}, {y:.2f})")
        elif action == "patrol":
            pts = [[x, y, None] for x, y in cmd["points"]]
            self._start("PATROL", {"points": pts, "loop": bool(cmd.get("loop", True))},
                        f"patrol {len(pts)} waypoints" + (" (loop)" if cmd.get("loop", True) else ""))
        elif action == "explore":
            self.blacklist = []
            self.reached = []
            self.last_target = None
            self.alternate_active = False
            self.no_frontier_ticks = 0
            self._start("EXPLORE", {}, "explore: map until no frontier is left, then return home")
        elif action == "home":
            # Repeated HOME presses must not cancel the live return leg,
            # including an intermediate that is clearing an obstacle.
            if self.state != "RETURN" or self.mission is None:
                self._go_home("operator request")
        elif action == "save_map":
            self._save_map(str(cmd.get("name") or "map"))
        elif action == "cancel":
            trial(self, "finish", "CANCELLED", time.monotonic())
            self._cancel_goal()
            self.state, self.mission, self.goal = "IDLE", None, None
            self.detail = "cancelled by the operator"
            self.event("mission cancelled")
            self.decide("cancel", "operator")
        elif action == "pause" and self.state in ACTIVE:
            self.paused_from = self.state
            self._cancel_goal()
            self.state = "PAUSED"
            self.detail = "paused by the operator"
            self.event("mission paused")
        elif action == "resume" and self.state == "PAUSED":
            if not self._can_start():
                return
            self.state = self.paused_from or "IDLE"
            self.goal = None            # resend on the next tick
            self.event(f"mission resumed ({self.state})")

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

    def _start(self, state, mission, text):
        if not self._can_start():
            return
        trial(self, "finish", "REPLACED", time.monotonic())
        mode = trial(self, "consume", state, getattr(self, "pose", None),
                     mission["points"][0] if state == "GOTO" else None, time.monotonic())
        if mode:
            mission["side_trial"] = mode
            text += f" [A/B {mode}]"
        self._cancel_goal()
        self._sides = []
        self._passages = []
        self._short_holds = []
        self._failed_legs = []
        self._last_exit, self._no_exit, self._aborts = -math.inf, None, []
        self.explore_progress = ExploreProgress()
        self.state, self.mission, self.goal = state, dict(mission, index=0), None
        self.goto_arrival = None
        self.started = time.monotonic()
        self.battery_rtb = False if state != "RETURN" else self.battery_rtb
        self.detail = text
        self.event(text)
        self.decide("start", text, inputs=mission)

    def _go_home(self, reason, inputs=None):
        if not self._can_start():
            return False
        if self.home is None:
            self.detail = "home unknown (no map pose yet)"
            return False
        hx, hy, hyaw = self.home
        self.goto_arrival = None
        trial(self, "finish", "RETURN", time.monotonic())
        trial(self, "consume", "RETURN", None, None, time.monotonic())
        self._cancel_goal()
        self._sides, self._passages = [], []
        self._failed_legs = []
        self._last_exit, self._no_exit, self._aborts = -math.inf, None, []
        self.state, self.mission, self.goal = "RETURN", {"points": [[hx, hy, hyaw]], "loop": False, "index": 0}, None
        self._home_progress = HomeProgress()
        self.detail = f"returning home: {reason}"
        self.event(self.detail)
        self.decide("go", f"return home: {reason}", goal=self.home, inputs=inputs)
        return True

    # ── Nav2 goals ────────────────────────────────────────────────────
    def _send(self, x, y, yaw):
        if self._draining is not None:
            result, deadline = self._draining
            if not result.done() and time.monotonic() < deadline:
                self.detail = "waiting for previous navigation to finish"
                return False
            self._draining = None
        if not self.nav.server_is_ready():
            self.detail = "waiting for Nav2 (navigate_to_pose)"
            return False
        yaw = goal_yaw((x, y, yaw), self.pose)
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = self.map_frame
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_seq += 1
        seq = self.goal_seq
        self._plan = None
        self.goal = (x, y, yaw)
        if self.state == "EXPLORE" and self.pose is not None:
            self.explore_progress.dispatch(time.monotonic(), self.pose, self.goal)
        self.goal_handle = None
        self._nav_result = None
        self.progress = (time.monotonic(), self.pose)
        self.explore_motion = self.progress
        self._translation = self.progress
        self.goal_best = (math.inf, time.monotonic())
        fut = self.nav.send_goal_async(g)
        fut.add_done_callback(lambda f, s=seq: self._accepted(f, s))
        return True

    def _accepted(self, fut, seq):
        handle = fut.result()
        if seq != self.goal_seq:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.result = (seq, GoalStatus.STATUS_UNKNOWN)
            return
        self.goal_handle = handle
        self._nav_result = handle.get_result_async()
        self._nav_result.add_done_callback(lambda f, s=seq: self._finished(f, s))

    def _finished(self, fut, seq):
        if seq == self.goal_seq:
            self.result = (seq, fut.result().status)

    def _position_home(self, pose):
        """Only ordinary final HOME may finish on two independent map fixes."""
        previous, self._home_sample = self._home_sample, None
        if (self.state != "RETURN" or self.battery_rtb or not self.active_explore
                or self.get_parameter("home_require_yaw").value or self.home_radius <= 0.
                or self.estop or not self.mission or self.mission.get("via")
                or self._bypass is not None or self.goal is None or self.home is None
                or self.goal_handle is None or self.result is not None
                or self.mission["index"] != len(self.mission["points"])-1
                or math.dist(self.goal[:2], self.home[:2]) > 1.e-5
                or pose is None or not math.dist(pose[:2], self.home[:2]) <= self.home_radius
                or self._pose_stamp is None):
            return False
        age = self.get_clock().now().nanoseconds*1.e-9 - self._pose_stamp
        if not -.05 <= age <= .45:
            return False
        self._home_sample = self.goal_seq, self._pose_stamp
        if (previous is None or previous[0] != self.goal_seq
                or not .15 <= self._pose_stamp-previous[1] <= .85):
            return False
        self._cancel_goal()
        self.goals_reached += 1
        self.state, self.mission = "DONE", None
        self.detail = "home reached (position)"
        self.event(self.detail)
        self.decide("done", self.detail, inputs={"distance": math.dist(pose[:2], self.home[:2])})
        return True

    def _cancel_goal(self):
        self._origin_block = None
        self.goal_seq += 1               # late results of the old goal are ignored
        self._bypass = None
        if self.goal_handle is not None:
            result = getattr(self, "_nav_result", None)
            if result is not None and not result.done():
                self._draining = result, time.monotonic()+1.5
            self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        self.goal = None
        self.result = None

    def _take_result(self):
        if self.result is None or self.result[0] != self.goal_seq:
            return None
        status = self.result[1]
        self.result = None
        self.goal_handle = None
        self._nav_result = None
        self.goal = None
        return status

    def _on_escape(self, msg):
        # Repeated refusal at the same pose is a departure problem. Cycling
        # through distant goals cannot change the local wheel clearance.
        persist = False
        if msg.data.endswith("no free direction") and self.pose is not None:
            now = time.monotonic()
            previous = getattr(self, "_no_exit", None)
            if (previous is None or now-previous[2] > 1.5 or
                    math.dist(previous[0], self.pose[:2]) >= .10):
                self._no_exit = (self.pose[:2], now, now)
            else:
                self._no_exit = (*previous[:2], now)
                persist = now-previous[1] >= 3.
        else:
            self._no_exit = None
        if ((msg.data.startswith("blocked start") or persist) and self.active_explore
                and self.state in ("GOTO", "EXPLORE", "RETURN")
                and self.pose is not None and self.goal is not None):
            now = time.monotonic()
            if (self._origin_block is None
                    or math.dist(self._origin_block[0], self.pose[:2]) >= .10):
                target = self._bypass[0] if self._bypass else self.goal
                self._origin_block = (self.pose[:2], now, target, now)
                self.decide("recover", "local footprint conflict", goal=target)
            else:
                self._origin_block = (*self._origin_block[:3], now)
        if msg.data.startswith("turn clearance: braking"):
            self._recovery_until = time.monotonic()+1.
        if "sliding " in msg.data:
            trial(self, "avoid", "slides", self.pose, time.monotonic())
            self._recovery_until = time.monotonic()+6.
            self._slide_start = (self.pose, getattr(self, "goal", None))
        elif msg.data.startswith("escape ended"):
            self._recovery_until = -math.inf
            start, goal = getattr(self, "_slide_start", (None, None))
            self._slide_start = None, None
            if (start and self.pose and goal == self.goal
                    and math.dist(start[:2], self.pose[:2]) < .05
                    and ("obstacle in remaining slide" in msg.data or "monitor veto" in msg.data)):
                self._aborts = getattr(self, "_aborts", [])[-4:] + [(time.monotonic(),self.pose[:2])]
            if (msg.data == "escape ended: distance reached" and start and self.pose and goal
                    and self.goal == goal and math.dist(start[:2], self.pose[:2]) >= .05
                    and getattr(self, "_bypass", None) and self.result is None):
                # A lateral clearance move need not reduce range. Let the
                # controller try the new lane once, within the original deadline.
                now = time.monotonic()
                self._bypass_motion = self.pose[2], math.dist(self.pose[:2], goal[:2]), now
                self._translation = self.explore_motion = (now, self.pose)

    def _recover_origin(self, now):
        """One stalled departure is never a series of unreachable destinations."""
        if getattr(self, "_origin_block", None) is None:
            return False
        point, since, target, last = self._origin_block
        if self.state not in ("EXPLORE", "GOTO", "RETURN") or self.pose is None:
            self._origin_block = None
            return False
        moved = math.dist(point, self.pose[:2]) >= .10
        active = now < self._recovery_until
        if not active and (moved or now-last > 3.):
            self._origin_block = None
            self._translation = self.explore_motion = (now, self.pose)
            if self.result is None and self.goal is not None:
                self.progress = (now, self.pose)
                self.goal_best = (math.inf, now)
                self.detail = "departure recovered: continuing navigation"
                return False
        elif not active and now-since >= 16.:
            self._pause_motion("local departure blocked, check surroundings")
            return True
        # Keep the controller and its live observation stream running.
        # An aborted departure belongs to the start, not the frontier.
        if self.result is not None:
            if self.result[1] == GoalStatus.STATUS_SUCCEEDED:
                self._origin_block = None
                return False
            self._take_result()
            self._bypass = None
        if self.goal is None and not active:
            if not self._send(*target):
                self._origin_block = point, since, target, last
                return True
        self.detail = "local departure: checking a way out before retrying the same target"
        return True

    def _route_around(self, now):
        """Bounded intermediate Nav2 goal. Only the final target counts."""
        if (not self.active_explore or self.state not in ("GOTO", "EXPLORE", "RETURN")
                or self.map is None or self.pose is None):
            return False
        # Keep the final approach, battery return and trail fallback intact.
        # A side waypoint never replaces the return mission's destination.
        if self.state == "RETURN" and self._bypass is None and (
                self.battery_rtb or self.mission is None or self.mission.get("via")
                or self.home is None or math.dist(self.pose[:2], self.home[:2]) < .8):
            return False
        # No navigation request exists during the first mission tick or
        # between frontiers. A completed intermediate still needs handling.
        if self._bypass is None and (self.goal is None or self.result is not None or self.goal_handle is None):
            return False
        def routing_grid():
            samples = getattr(self, "_depth_samples", ())
            if not samples:
                return self._grid()
            return approach_grid(self._grid(), samples, self.get_clock().now().nanoseconds*1.e-9)

        # Share local failures across passage and side selectors, including
        # goal changes. Never blacklist the actual user goal or stop Nav2.
        self._failed_legs = [(t, start, end) for t, start, end in getattr(self, "_failed_legs", ())
                             if now-t < 40. and math.dist(start, self.pose[:2]) < .50]
        failed = [end for _, _, end in self._failed_legs]
        # Side goals and clearance slides reset the local timers. Only the
        # RETURN mission owns the longer window, never _send or _on_escape.
        watch = getattr(self, "_home_progress", None)
        if (self.state == "RETURN" and watch is not None and self.retry_home_via_trail
                and self.mission and not self.mission.get("via") and not self.battery_rtb
                and self.home and self.goal and self.goal_handle is not None and self.result is None
                and now >= max(self._recovery_until, self.grade_until) and self._origin_block is None
                and math.dist(self.pose[:2], self.home[:2]) >= .8 and watch.stalled(now)):
            target = self._bypass[0] if self._bypass else self.goal
            if math.dist(target[:2], self.home[:2]) < 1.e-5:
                avoid = failed + [xy for t, xy in self._passages if now-t < 24.]
                if self._bypass:
                    avoid.append(self.goal[:2])
                leg = watch.candidate(now, self.trail.points, self.pose, self.home,
                                      *routing_grid(), self.frontier_clearance, avoid)
                if leg and self._send(*leg):
                    watch.attempts.append((now, self.pose[:2]))
                    self._passages.append((now, leg[:2]))
                    self._passage_handoff = .30
                    self._bypass = target, now+15.
                    self._bypass_motion = self.pose[2], math.dist(self.pose[:2], leg[:2]), now
                    self.detail = "return: rejoining outbound route"
                    self.decide("recover", self.detail, goal=self.goal, inputs={"target":target})
                    return True
        since_move, position = self._translation
        if position is None or math.dist(self.pose[:2], position[:2]) >= .10:
            since_move = now
            self._translation = now, self.pose
        circling = now-since_move >= 4.
        if self._bypass is not None:
            target, until = self._bypass
            if self.result is None and self.goal is not None and now < self._recovery_until:
                return True
            crossing = (self.goal is not None and bool(getattr(self, "_passages", None))
                        and self._passages[-1][1] == self.goal[:2])
            if crossing and self.result is None:
                # A long crossing can still be closing at the 15 s deadline.
                # Renew only on measured range gain, never on yaw or a timer.
                # The ordinary no-motion checks below remain in force.
                distance = math.dist(self.pose[:2], self.goal[:2])
                _, best, _ = self._bypass_motion
                limit = self._passages[-1][0] + 25.
                if best-distance >= .03 and now < limit:
                    until = max(until, min(limit, now+2.5))
                    self._bypass = target, until
                # Complete a handoff even on the tick the budget expires.
                if distance <= getattr(self, "_passage_handoff", .17):
                    if self._send(*target):
                        self._bypass = None
                        self.last_replan = now
                        self.detail = "passage cleared: continuing original route"
                    return True
            if self.result is None and self.goal is not None and now < until:
                distance = math.dist(self.pose[:2], self.goal[:2])
                anchor, best, since = self._bypass_motion
                turned = abs(math.remainder(self.pose[2]-anchor, math.tau)) >= .15
                if best-distance >= .03 or turned:
                    since = now
                    self._bypass_motion = self.pose[2], min(best, distance), now
                if crossing and distance > .17 and now-since_move < 5. and now-since < 3.:
                    return True
                # Retain a working detour through wheel alignment and travel.
                # Release a stalled one without spending its whole time budget.
                if distance > .17 and ((not circling and now-since < 2.) or now < self._recovery_until):
                    return True
            if (self.goal and math.dist(self.pose[:2], self.goal[:2]) > .17
                    and (self.result is None or self.result[1] != GoalStatus.STATUS_SUCCEEDED)
                    and self.goal[:2] not in failed):
                self._failed_legs.append((now, self.pose[:2], self.goal[:2]))
                failed.append(self.goal[:2])
            # Do not turn a stalled crossing into a sideways excursion
            # followed by the same blocked target on the next tick.
            if (getattr(self, "_passages", None) and self.goal is not None
                    and self._passages[-1][1] == self.goal[:2]
                    and math.dist(self.pose[:2], self.goal[:2]) > .17
                    and self.state == "EXPLORE"
                    and (self.result is None or self.result[1] != GoalStatus.STATUS_SUCCEEDED)):
                self.explore_progress.defer(now, target)
                self._short_holds.append((*target[:2], now))
                self._cancel_goal()
                self.detail = "passage stalled: selecting a different approach"
                return True
            # If the first detour stalled, try one distinct, known-free
            # continuation without steering back into the blocked approach.
            failed_side = self.result is not None and self.result[1] in (
                GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_UNKNOWN)
            if (not baseline(self) and getattr(self, "_sides", None) and self.goal is not None and now < until
                    and not (getattr(self, "_passages", None) and self._passages[-1][1] == self.goal[:2])
                    and math.dist(self.pose[:2], self.goal[:2]) > .17
                    and (self.result is None or failed_side) and now >= self._recovery_until):
                recent = [s for s in self._sides if now-s[0]<25.
                          and math.dist(s[3], target[:2])<.6]
                if len(recent) == 1:
                    option = side_approach(*routing_grid(), self.pose, target,
                                           self.frontier_clearance, failed=failed, tried=[recent[0][2]],
                                           avoid=[recent[0][4], recent[0][1]])
                    if option and not failed_side and not circling:
                        # An early side goal can stall while still rolling
                        # forward. Don't turn back past the previous position
                        # just to try the opposite side. A genuinely stuck
                        # departure can still use a checked retreat.
                        xy = option[0]
                        dx, dy = xy[0]-self.pose[0], xy[1]-self.pose[1]
                        along = dx*math.cos(self.pose[2]) + dy*math.sin(self.pose[2])
                        if along < 0. and math.dist(xy, target[:2]) > math.dist(self.pose[:2], target[:2]):
                            option = None
                    if option:
                        xy, sign = option
                        yaw = math.atan2(target[1]-xy[1], target[0]-xy[0])
                        if failed_side:
                            self._take_result()
                        if self._send(*xy, yaw):
                            self._sides.append((now,self.pose[:2],sign,target[:2],xy))
                            trial(self, "avoid", "side_waypoints", self.pose, now)
                            self._bypass_motion = self.pose[2],math.dist(self.pose[:2],xy),now
                            self._bypass = target, now+15.
                            self.detail = "blocked approach: trying the other side"
                            self.decide("recover", "alternate side approach", goal=self.goal)
                            return True
            # Let Nav2 preempt a still-active intermediate. Don't count
            # its result as a success or failure of the actual target.
            self._take_result()
            if self._send(*target):
                self._bypass = None
                self.last_replan = now
                self.detail = "resuming original target after side approach"
            return True
        start, anchor = self.explore_motion
        translating = anchor is not None and math.dist(self.pose[:2], anchor[:2]) >= .04
        changed = anchor is None or translating or abs(math.remainder(self.pose[2]-anchor[2], math.tau)) >= .15
        if not circling and changed:
            self.explore_motion = (now, self.pose)
        if now < self._recovery_until:
            return False
        early = not circling and (changed or now-start < 2.)
        # A fresh Nav2 bend already solves the straight-line obstruction.
        # Defer only speculative goals, never a recovery after a real stall.
        if early and following_detour(getattr(self, "_plan", None), self.pose, self.goal, now):
            return False
        if early and now < getattr(self, "grade_until", -math.inf):
            return False  # no speculative side waypoint across a supported slope
        if (hasattr(self, "_passages") and now >= getattr(self, "grade_until", -math.inf)
                and (translating or now-since_move >= .5)):
            self._passages = [(t, xy) for t, xy in self._passages if now-t < 24.]
            crossing = passage_plan(*routing_grid(), self.pose, self.goal, self.frontier_clearance)
            if crossing and crossing.aligned and translating:
                return False
            leg = crossing.leg if crossing else None
            if (leg and not repeated_approach(self.pose, leg, failed)
                    and not any(math.dist(leg[:2], xy) < .65 for _, xy in self._passages)
                    and math.dist(self.pose[:2],leg[:2]) > .55):
                target = self.goal
                if self._send(*leg):
                    self._passages.append((now,leg[:2]))
                    self._passage_handoff = crossing.handoff
                    self._bypass = target, now+15.
                    self._bypass_motion = self.pose[2], math.dist(self.pose[:2], leg[:2]), now
                    self.detail = "approach: aligning through passage"
                    self.decide("go", "centred passage", goal=self.goal, inputs={"target":target})
                    return True
        if baseline(self):
            return False
        if early and (not translating or any(now-s[0] < 6. or
                (now-s[0] < 25. and math.dist(s[1], self.pose[:2]) < .85) for s in self._sides)):
            return False
        self._sides = [s for s in self._sides if now-s[0] < 25.]
        nearby = [s for s in self._sides if math.dist(s[1], self.pose[:2]) < .4
                  and math.dist(s[3], self.goal[:2]) < .6]
        if len(nearby) >= 3:
            return False
        args = (*routing_grid(), self.pose, self.goal, self.frontier_clearance)
        # Changing frontier IDs must not send us straight back to the
        # previous blocked origin or to the same failed side waypoint.
        avoid = [xy for s in self._sides if now-s[0] < 12.
                 and math.dist(s[1], self.pose[:2]) < 1.1 for xy in (s[1],s[4])]
        option = side_approach(*args, tried=[s[2] for s in nearby], avoid=avoid, early=early, failed=failed)
        if not option and nearby and not early:
            option = side_approach(*args, avoid=avoid, failed=failed)
        if option is None:
            return False
        xy, sign = option
        target = self.goal
        # Stay aligned with the open leg until past the obstacle. Facing
        # the final frontier here would turn back into the inside corner.
        yaw = (math.atan2(xy[1]-self.pose[1], xy[0]-self.pose[0]) if early else
               math.atan2(target[1]-xy[1], target[0]-xy[0]))
        if not self._send(*xy, yaw):
            return False
        self._sides.append((now, self.pose[:2], sign, target[:2], xy))
        trial(self, "avoid", "side_waypoints", self.pose, now)
        self._bypass = target, now+15.
        self._bypass_motion = self.pose[2], math.dist(self.pose[:2], xy), now
        self.detail = ("approach: taking the open side" if early else
                       "blocked approach: moving to a free side waypoint")
        self.decide("go" if early else "recover", "early side approach" if early else "side approach",
                    goal=self.goal, inputs={"target": target})
        return True

    # ── main loop ─────────────────────────────────────────────────────
    def _try_local_exit(self, now):
        """One checked change of first leg before rotating distant goals."""
        if baseline(self):
            return False
        if (not self.active_explore or self.state not in ("EXPLORE", "GOTO", "RETURN")
                or self.goal is None or self.goal_handle is None or self.result is not None
                or self.map is None or self._origin_block is not None
                or now < max(self._recovery_until, self.grade_until)
                or self.battery_rtb or (self.mission and self.mission.get("via"))
                or now-self._last_exit < 6.):
            return False
        target = self._bypass[0] if self._bypass else self.goal
        if math.dist(self.pose[:2], target[:2]) < .8:
            return False
        stuck = (self._no_exit and self._no_exit[2]-self._no_exit[1] >= .7
                 and now-self._no_exit[2] < 1. and math.dist(self._no_exit[0],self.pose[:2]) < .10)
        aborts = sum(now-t < 6. and math.dist(p,self.pose[:2]) < .14 for t,p in self._aborts)
        urgent = stuck or aborts >= 2
        stamp = self.get_clock().now().nanoseconds*1.e-9
        line = obstructed_leg(self.pose, self.goal, self._plan, self._depth_samples,
                              now, stamp, self.frontier_clearance)
        if line is None and not urgent:
            return False
        # A bend heading away from the obstacle is already a valid response.
        # After repeated vetoes, also consider shorter checked alternatives.
        if not urgent and following_detour(self._plan, self.pose, self.goal, now):
            return False
        avoid = [xy for t, start, xy in self._failed_legs
                 if now-t < 40. and math.dist(start,self.pose[:2]) < .5]
        if line is not None:
            avoid.append(line)
        if urgent or line is None:
            avoid.append(self.goal[:2])
        grid = approach_grid(self._grid(), self._depth_samples, stamp)
        option = side_approach(*grid, self.pose, target, self.frontier_clearance,
                               failed=avoid, early=not urgent)
        if not option:
            return False
        xy, sign = option
        if math.dist(xy,self.goal[:2]) < .30:
            return False
        yaw = math.atan2(xy[1]-self.pose[1], xy[0]-self.pose[0])
        previous = self.goal[:2]
        if not self._send(*xy, yaw):
            return False
        if urgent:
            self._failed_legs.append((now,self.pose[:2],previous))
        self._last_exit, self._no_exit, self._aborts = now, None, []
        self._sides.append((now,self.pose[:2],sign,target[:2],xy))
        trial(self, "avoid", "side_waypoints", self.pose, now)
        self._bypass = target, now+15.
        self._bypass_motion = self.pose[2], math.dist(self.pose[:2], xy), now
        self.detail = "approach: alternate lane after vetoes" if urgent else "approach: avoid obstacle ahead"
        self.decide("recover" if urgent else "go", self.detail, goal=self.goal, inputs={"target":target})
        return True

    def _change_branch(self, now):
        """Leave a stalled branch even if repeated bypasses reset Nav2 timers."""
        if (self.state != "EXPLORE" or not self.active_explore or self.map is None
                or getattr(self, "_origin_block", None) is not None
                or not self.explore_progress.observe(now,self.pose)
                or self.goal is None or self.goal_handle is None or self.result is not None
                or now < self._recovery_until):
            return False
        # The stall history spans multiple goals. Do not use those old
        # samples to abort a just-dispatched or actively closing detour.
        if self._bypass is not None and hasattr(self, "_bypass_motion"):
            # A newly chosen detour has its own bounded progress check.
            # Do not reapply the previous branch's stall history to it.
            if now-getattr(self, "_last_exit", -math.inf) < 3.:
                return False
            _, best, since = self._bypass_motion
            distance = math.dist(self.pose[:2], self.goal[:2])
            if (getattr(self, "_passages", None) and self._passages[-1][1] == self.goal[:2]
                    and now-self._translation[0] < 5. and now-since < 3.):
                return False
            if distance <= .17 or best-distance >= .03 or now-since < 1.5:
                return False
        original = self._bypass[0] if self._bypass else self.goal
        if math.dist(original[:2],self.pose[:2]) <= self.explore_reach:
            return False
        blocked = [b[:2] for b in self.blacklist if b[3]>=self.blacklist_max or b[2]>now]
        blocked += [r[:2] for r in self.reached if r[2]>now]
        blocked += [s[:2] for s in self._short_holds if now-s[2]<2.]
        g,res,origin = self._grid()
        choices = find_frontiers(g,res,origin,self.pose[:2],self.frontier_min_length,
                                 self.frontier_clearance,blocked,stalled_at=original)
        choices = [f for f in choices if f.distance>self.explore_reach]
        if not choices:
            return False
        # Check all alternatives together. A hard bearing filter can discard
        # the only connected forward branch in favour of a remote island.
        best = choose_exploration(choices, g, res, origin, self.pose,
                                  self.trail.points, self.frontier_gain,
                                  reach=self.explore_reach, home=self.home,
                                  held=[p for _, p in self.explore_progress.held],
                                  clearance=self.frontier_clearance, stalled_at=original)
        if self.explore_progress.churning:
            # Try a local clear leg instead of preempting one distant
            # frontier with another that uses the same blocked first metre.
            target = original if best is None else (best.x, best.y, None)
            exit_xy = open_exit(g, res, origin, self.pose, target, self.frontier_clearance,
                                self.explore_progress.exits)
            if exit_xy and self._send(*exit_xy, None):
                self.explore_progress.exits.append((now+36., exit_xy))
                self.explore_progress.defer(now, original)
                self._bypass = target, now+15.
                self._bypass_motion = self.pose[2], math.dist(self.pose[:2], exit_xy), now
                self.last_target = target[:2]
                self.detail = "explore: leaving repeated approaches via clear local passage"
                self.decide("recover", "local exit after repeated goals", goal=self.goal)
                return True
        if best is None or not self._send(best.x,best.y,None):
            return False
        self.explore_progress.defer(now,original)
        self._bypass = self._origin_block = None
        self.last_target = (best.x,best.y)
        self.last_replan = now
        self.alternate_active = False
        self.no_frontier_ticks = 0
        self.frontiers = choices
        self.detail = "explore: switched branch after repeated local maneuvers"
        self.decide("recover","switch stalled branch",goal=self.goal,
                    inputs={"previous":original,"candidates":len(choices)})
        return True

    def _tick(self):
        if time.monotonic() >= self.drive_until:
            self._pause_motion("drive status deadline expired")
        if getattr(self, "pose_invalid", False):
            self._publish_status()
            return
        pose = self._lookup_pose()
        self._trial_pose = pose
        if pose is not None:
            self.pose = pose
            if self.home is None:
                self.home = pose
                self.event(f"home set at ({pose[0]:.2f}, {pose[1]:.2f})")
            if self.retry_home_via_trail and self.state in ("GOTO", "EXPLORE", "PATROL"):
                self.trail.observe(pose, time.monotonic())
            if (self.state == "RETURN" and self.home is not None
                    and getattr(self, "_home_progress", None) is not None):
                self._home_progress.observe(time.monotonic(), pose, self.home)
        if self.state in ACTIVE:
            self._check_battery()
        if self._position_home(pose):
            self._publish_status()
            return
        if pose is not None and self._try_local_exit(time.monotonic()):
            self._publish_status()
            return
        if pose is not None and self._change_branch(time.monotonic()):
            self._publish_status()
            return
        if pose is not None and self._recover_origin(time.monotonic()):
            self._publish_status()
            return
        if pose is not None and self._route_around(time.monotonic()):
            self._publish_status()
            return
        if self._bypass is not None:
            self._publish_status()
            return
        if self.state in ACTIVE:
            self._check_stall()
        if self.state in ("GOTO", "PATROL", "RETURN"):
            self._run_points()
        elif self.state == "EXPLORE":
            self._check_explore_goal()
            self._run_explore()
        self._publish_status()

    def _check_battery(self):
        if self.battery_rtb or self.state == "RETURN" or time.monotonic() >= self.battery_until:
            return
        b = self.battery or {}
        cell, soc = b.get("cell_v"), b.get("soc")
        low_voltage = type(cell) in (int, float) and math.isfinite(cell) and cell < self.low_cell_v
        low_charge = type(soc) in (int, float) and 0 <= soc < self.low_soc
        if low_voltage or low_charge:
            reason = f"low battery ({cell} V/cell)" if low_voltage else f"low battery ({soc:.0%} charge)"
            self.battery_rtb = self._go_home(reason, inputs={"battery": b})

    def _check_stall(self):
        if self.goal is None or self.pose is None:
            return
        t0, p0 = self.progress
        if p0 is None or math.hypot(self.pose[0] - p0[0], self.pose[1] - p0[1]) > 0.15:
            self.progress = (time.monotonic(), self.pose)
            return
        if time.monotonic() - t0 > self.stall_s:
            self.event(f"no progress for {self.stall_s:.0f} s: goal dropped")
            self.decide("recover", "stalled", goal=self.goal)
            self._cancel_goal()
            self.result = (self.goal_seq, GoalStatus.STATUS_ABORTED)

    def _check_explore_goal(self):
        """EXPLORE: frontier reached within explore_reach_m, or dropped when the
        rover gets no closer to it (see explore_progress_s)."""
        if self.goal is None or self.pose is None:
            return
        now = time.monotonic()
        d = math.hypot(self.goal[0] - self.pose[0], self.goal[1] - self.pose[1])
        if d <= self.explore_reach:
            # Its cells may not be mapped yet; skip it for a while so it is not chosen again at once.
            self.reached = [r for r in self.reached if r[2] > now] + [[self.goal[0], self.goal[1], now + 30.0]]
            self._cancel_goal()
            self.result = (self.goal_seq, GoalStatus.STATUS_SUCCEEDED)
            return
        if getattr(self, "active_explore", False):
            # Leave moving detours and in-place steering on the long-run
            # deadline. Give a stationary recovery one cycle before moving on.
            start, anchor = self.explore_motion
            last_move, position = getattr(self, "_translation", (now, self.pose))
            circling = position is not None and now-last_move >= 4. and math.dist(self.pose[:2], position[:2]) < .10
            if not circling and (anchor is None or math.dist(self.pose[:2], anchor[:2]) >= .05
                    or abs(math.remainder(self.pose[2] - anchor[2], math.tau)) >= .15):
                self.explore_motion = (now, self.pose)
            elif (circling or now-start >= 4.) and now >= getattr(self, "_recovery_until", -math.inf):
                self.event("explore: stationary, trying another approach")
                self.decide("recover", "stationary frontier", goal=self.goal)
                if hasattr(self, "_short_holds"):
                    self._short_holds = [s for s in self._short_holds if now-s[2] < 30.]
                    if not any(math.dist(s[:2], self.goal[:2]) < .6 for s in self._short_holds):
                        self._short_holds.append((*self.goal[:2], now))
                        self._cancel_goal()
                        return
                self._cancel_goal()
                self.result = (self.goal_seq, GoalStatus.STATUS_ABORTED)
                return
        best, since = self.goal_best
        if d < best - self.explore_progress_m or best == math.inf:
            self.goal_best = (d, now)
        elif now - since > self.explore_progress_s:
            self.event(f"frontier ({self.goal[0]:.1f}, {self.goal[1]:.1f}) no closer in "
                       f"{self.explore_progress_s:.0f} s: dropped")
            self.decide("recover", "no progress to frontier", goal=self.goal)
            self._cancel_goal()
            self.result = (self.goal_seq, GoalStatus.STATUS_ABORTED)

    def _run_points(self):
        m = self.mission
        status = self._take_result()
        if status is not None:
            pts = m["points"]
            if m.pop("via", False):
                # The intermediate is never HOME. Always retry the real
                # destination once, even if the intermediate was rejected.
                self.event(f"return intermediate status {status}, retrying home")
                m["index"] += 1
            elif status == GoalStatus.STATUS_SUCCEEDED:
                self.goals_reached += 1
                self.event(f"reached waypoint {m['index'] + 1}/{len(pts)}")
                m["index"] += 1
                m["fails"] = 0
                m["reached_in_loop"] = m.get("reached_in_loop", 0) + 1
            else:
                self.goals_failed += 1
                m["fails"] = m.get("fails", 0) + 1
                self.event(f"waypoint {m['index'] + 1} failed (status {status}), try {m['fails']}")
                early_trail = (self.state == "RETURN" and getattr(self, "active_explore", False)
                               and self.retry_home_via_trail and m["fails"] == 1)
                if m["fails"] >= 3 or early_trail:
                    if (self.state == "RETURN" and self.retry_home_via_trail
                            and not self.battery_rtb and not m.get("trail_tried")
                            and self.map is not None and self.pose is not None):
                        via = self.trail.intermediate(self.pose, self.home, *self._grid())
                        if via is not None:
                            m["via"] = m["trail_tried"] = True
                            pts.insert(m["index"], [*via, None])
                            self.decide("recover", "return via trail", goal=self.home,
                                        inputs={"intermediate": via})
                            self.detail = "return: retry via a previous map pose"
                            return
                    if m["fails"] < 3:
                        return
                    if self.state in ("GOTO", "RETURN"):
                        what = "home" if self.state == "RETURN" else "the goal"
                        self.state, self.mission, self.goal = "FAILED", None, None
                        self.detail = f"could not reach {what} after {m['fails']} tries: drive manually or send a new goal"
                        self.event(self.detail)
                        self.decide("fail", f"goal failed {m['fails']} times")
                        return
                    self.decide("skip", "waypoint failed 3 times", inputs={"index": m["index"]})
                    m["skipped_in_loop"] = m.get("skipped_in_loop", 0) + 1
                    m["index"] += 1
                    m["fails"] = 0
            if m["index"] >= len(pts):
                if self.state == "PATROL" and not m.get("reached_in_loop"):
                    self.state, self.mission, self.goal = "FAILED", None, None
                    self.detail = "patrol failed: no waypoint reached in a whole loop"
                    self.event(self.detail)
                    self.decide("fail", self.detail)
                    return
                if m.get("loop") and self.state == "PATROL":
                    m["index"] = 0
                    m["reached_in_loop"] = 0
                else:
                    done = self.state
                    self.goto_arrival = str(time.monotonic_ns()) if done == "GOTO" else None
                    self.state, self.mission = "DONE", None
                    self.detail = {"RETURN": "home reached", "GOTO": "goal reached"}.get(done, "patrol finished")
                    if self.battery_rtb:
                        self.detail = "home reached on low battery: charge before the next mission"
                    self.event(self.detail)
                    self.decide("done", self.detail)
                    return
        if self.goal is None and self.state in ("GOTO", "PATROL", "RETURN"):
            x, y, yaw = m["points"][m["index"]]
            if self._send(x, y, yaw):
                self.detail = f"{self.state.lower()}: waypoint {m['index'] + 1}/{len(m['points'])} ({x:.2f}, {y:.2f})"

    def _grid(self):
        m = self.map
        g = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        return g, m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y)

    def _run_explore(self):
        if self.map is None or self.pose is None:
            self.detail = "explore: waiting for the first map"
            return
        status = self._take_result()
        if status is not None:
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.goals_reached += 1
            elif status in (GoalStatus.STATUS_UNKNOWN, GoalStatus.STATUS_CANCELED):
                self.event("navigation did not start or was canceled, retrying without a frontier failure")
                return
            else:
                self.goals_failed += 1
                if self.last_target is not None:
                    self._blacklist(self.last_target)
        g, res, origin = self._grid()
        now = time.monotonic()
        if (self.goal is not None and getattr(self, "active_explore", False)
                and now < getattr(self, "_recovery_until", -math.inf)):
            # Never redirect a working slide because one centroid moved.
            return
        active = [(b[0], b[1]) for b in self.blacklist if b[3] >= self.blacklist_max or b[2] > now]
        failed = list(active)
        active += [(r[0], r[1]) for r in self.reached if r[2] > now]
        holds = [s[:2] for s in getattr(self, "_short_holds", ()) if now-s[2] < 2.]
        active += holds
        self.frontiers = find_frontiers(g, res, origin, self.pose[:2], self.frontier_min_length,
                                        self.frontier_clearance, active)
        # Keep the original candidates and replan rules whenever they have
        # a solution. A suppressed centroid need not close the whole opening.
        proactive = getattr(self, "active_explore", False)
        if (self.alternate_active or proactive) and self.goal is not None and not self.frontiers:
            return  # same reach, progress and stall deadlines as any frontier
        alternate = False
        if (not proactive and self.retry_opening and not self.frontiers and self.goal is None
                and failed and not self.alternate_active and status is not None
                and status != GoalStatus.STATUS_SUCCEEDED):
            self.frontiers = find_frontiers(
                g, res, origin, self.pose[:2], self.frontier_min_length,
                self.frontier_clearance, active, alternate_min_distance=self.explore_reach,
                failed_centres=failed)
            alternate = bool(self.frontiers)
        retry = []
        if proactive and not self.frontiers and self.goal is None and active:
            # Try a distinct point on a wide opening, including reached
            # centroids. Do not spend a cooldown waiting on the entire map.
            self.frontiers = find_frontiers(
                g, res, origin, self.pose[:2], self.frontier_min_length,
                self.frontier_clearance, active, alternate_min_distance=self.explore_reach,
                failed_centres=active)
            alternate = bool(self.frontiers)
            if not self.frontiers:
                # Recompute against this map. Never dispatch a stale coordinate.
                # Keep final failures and reached points suppressed.
                excluded = [b[:2] for b in self.blacklist if b[3] >= self.blacklist_max]
                excluded += [r[:2] for r in self.reached if r[2] > now] + holds
                candidates = find_frontiers(g, res, origin, self.pose[:2], self.frontier_min_length,
                                             self.frontier_clearance, excluded)
                other = [f for f in candidates if self.last_target is None or
                         math.dist((f.x, f.y), self.last_target) >= .6]
                if other:
                    self.frontiers = other
                    alternate = True
                elif candidates:
                    # Only the just-failed opening remains. Let one SLAM
                    # update arrive, then allow the bounded second attempt.
                    for b in self.blacklist:
                        if b[3] < self.blacklist_max and any(
                                math.dist(b[:2], (f.x, f.y)) < .6 for f in candidates):
                            b[2] = min(b[2], now + 2.)
                            retry.append(b)
        if not self.frontiers:
            if proactive:
                waiting = retry + [[x, y, stamp+2., 0] for x, y, stamp in
                                   getattr(self, "_short_holds", ()) if now-stamp < 2.]
            else:
                waiting = [b for b in self.blacklist if b[3] < self.blacklist_max and b[2] > now]
                waiting += [[r[0], r[1], r[2], 0] for r in self.reached if r[2] > now]
            if waiting:                              # blocked ones come back when they expire
                self.no_frontier_ticks = 0
                self.detail = f"explore: {len(waiting)} blocked frontier(s), retrying in {min(b[2] for b in waiting) - now:.0f} s"
                return
            self.no_frontier_ticks += 1
            if self.no_frontier_ticks >= 6:          # 3 s with nothing left: the map is closed
                area = float(((g >= 0) & (g <= 25)).sum()) * res * res
                given_up = sum(1 for b in self.blacklist if b[3] >= self.blacklist_max)
                text = f"exploration complete: {area:.1f} m^2 free mapped" + (
                    f", {given_up} frontier(s) unreachable" if given_up else "")
                self.event(text)
                self.decide("done", "no frontier left", inputs={"free_m2": area, "unreachable": given_up})
                self._go_home("exploration complete")
            else:
                self.detail = "explore: checking for remaining frontiers"
            return
        self.no_frontier_ticks = 0
        now = time.monotonic()
        prev = self.goal[:2] if self.goal else None
        target_gone = prev is not None and all(math.hypot(f.x - prev[0], f.y - prev[1]) > 0.6 for f in self.frontiers)
        if (proactive and prev and hasattr(self, "explore_progress")
                and self.explore_progress.committed(now, self.pose, prev, g, res, origin)):
            return
        if self.goal is None or target_gone or now - self.last_replan > self.replan_s:
            if proactive and hasattr(self,"explore_progress"):
                best = choose_exploration(self.frontiers,g,res,origin,self.pose,
                                          self.trail.points,self.frontier_gain,prev,
                                          [p for end,p in self.explore_progress.held if end>now],
                                          self.explore_reach, home=self.home,
                                          clearance=self.frontier_clearance,
                                          grade_heading=(self.grade_heading if now < getattr(
                                              self, "grade_until", -math.inf) else None))
            else:
                best = choose(self.frontiers, self.frontier_gain, prev)
            self.last_replan = now
            # Hysteresis: on the periodic check keep the current target unless the
            # new one is less than half as far. Every new goal resets Nav2's
            # progress checker and the controller's approach; switching every 8 s
            # hid a wedged rover from both (simulation, 2026-12-10).
            if prev is not None and not target_gone and self.pose is not None:
                d_now = math.hypot(prev[0] - self.pose[0], prev[1] - self.pose[1])
                d_new = math.hypot(best.x - self.pose[0], best.y - self.pose[1])
                if d_new > 0.5 * d_now:
                    return
            if prev is None or math.hypot(best.x - prev[0], best.y - prev[1]) > 0.3:
                self.last_target = (best.x, best.y)
                if self._send(best.x, best.y, None):
                    self.alternate_active = alternate
                    self.detail = f"explore: frontier {best.length:.1f} m wide at ({best.x:.1f}, {best.y:.1f}), {len(self.frontiers)} left"
                    self.decide("go", "alternate frontier" if alternate else "frontier", goal=self.goal,
                                inputs={"length": best.length, "distance": best.distance,
                                        "candidates": len(self.frontiers)})

    last_target = None

    def _blacklist(self, xy):
        for b in self.blacklist:
            if math.hypot(b[0] - xy[0], b[1] - xy[1]) < 0.6:
                b[2] = time.monotonic() + self.blacklist_s
                b[3] += 1
                break
        else:
            b = [xy[0], xy[1], time.monotonic() + self.blacklist_s, 1]
            self.blacklist.append(b)
        final = b[3] >= self.blacklist_max
        self.event(f"frontier ({xy[0]:.1f}, {xy[1]:.1f}) not reached: " +
                   ("given up" if final else f"retry after {self.blacklist_s:.0f} s"))

    def _publish_status(self):
        trial(self, "tick", self.state, getattr(self, "_trial_pose", None),
              time.monotonic(), getattr(self, "pose_invalid", False))
        fr = sorted(self.frontiers, key=lambda f: f.distance)[:12] if self.state == "EXPLORE" else []
        m = self.mission or {}
        free_m2 = None
        if self.map is not None:
            g, res, _ = self._grid()
            free_m2 = round(float(((g >= 0) & (g <= 25)).sum()) * res * res, 1)
        st = {
            "state": self.state, "detail": self.detail,
            "side_trial": m.get("side_trial"),
            "goal": [round(v, 2) for v in self.goal[:2]] if self.goal else None,
            "waypoints": [[round(a, 2), round(b, 2)] for a, b, _ in m.get("points", [])],
            "index": m.get("index"), "loop": m.get("loop"),
            "frontiers": [[round(f.x, 2), round(f.y, 2), round(f.length, 1)] for f in fr],
            "blacklist": [[round(b[0], 2), round(b[1], 2)] for b in self.blacklist
                          if b[3] >= self.blacklist_max or b[2] > time.monotonic()],
            "home": [round(v, 2) for v in self.home] if self.home else None,
            "pose": [round(v, 3) for v in self.pose] if self.pose else None,
            "goto_arrival": self.goto_arrival if self.state == "DONE" else None,
            "review_pose": (self._trial_pose if self.goto_arrival and self._pose_stamp is not None
                            and -.05 <= self.get_clock().now().nanoseconds*1.e-9-self._pose_stamp <= .85
                            else None),
            "nav_ready": not self.pose_invalid and not self.review_pending and self.nav.server_is_ready(),
            "drive_ready": not self.estop and time.monotonic() < self.drive_until,
            "free_m2": free_m2, "estop": self.estop, "battery_rtb": self.battery_rtb,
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
