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
  * GOTO and RETURN end in FAILED, not DONE, when the goal fails 3 times; a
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
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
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
from .frontier import choose, find_frontiers


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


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
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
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
        self.result = None                  # (seq, status) from the last finished goal
        self.home = tuple(home_pose) if len(home_pose) == 3 else None
        self.pose = None
        self.map = None
        self.frontiers = []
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
            d.goal.pose.orientation.z = math.sin(goal[2] / 2)
            d.goal.pose.orientation.w = math.cos(goal[2] / 2)
        d.inputs_json = json.dumps(inputs or {})
        self.pub_decision.publish(d)

    def _lookup_pose(self):
        try:
            t = self.tf.lookup_transform(self.map_frame, self.base_frame, Time(),
                                         timeout=Duration(seconds=0.05))
        except TransformException:
            return None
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
            self.paused_from = self.state
            self._cancel_goal()
            self.state = "PAUSED"
            self.detail = reason + ": mission paused, press RESUME when the drive is ready"
            self.event(self.detail)
            self.decide("stop", reason)

    def _on_drive(self, m):
        self.drive_until = drive_deadline(m.data)
        if time.monotonic() >= self.drive_until:
            self._pause_motion("drive unavailable")

    def _on_estop(self, m):
        self.estop = bool(m.data)
        if self.estop:
            self._pause_motion("operator E-STOP")

    def _can_start(self):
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
            self.no_frontier_ticks = 0
            self._start("EXPLORE", {}, "explore: map until no frontier is left, then return home")
        elif action == "home":
            self._go_home("operator request")
        elif action == "save_map":
            self._save_map(str(cmd.get("name") or "map"))
        elif action == "cancel":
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
        self._cancel_goal()
        self.state, self.mission, self.goal = state, dict(mission, index=0), None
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
        self._cancel_goal()
        self.state, self.mission, self.goal = "RETURN", {"points": [[hx, hy, hyaw]], "loop": False, "index": 0}, None
        self.detail = f"returning home: {reason}"
        self.event(self.detail)
        self.decide("go", f"return home: {reason}", goal=self.home, inputs=inputs)
        return True

    # ── Nav2 goals ────────────────────────────────────────────────────
    def _send(self, x, y, yaw):
        if not self.nav.server_is_ready():
            self.detail = "waiting for Nav2 (navigate_to_pose)"
            return False
        if yaw is None and self.pose is not None:     # face the direction of travel
            yaw = math.atan2(y - self.pose[1], x - self.pose[0])
        yaw = 0.0 if yaw is None else yaw
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = self.map_frame
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_seq += 1
        seq = self.goal_seq
        self.goal = (x, y, yaw)
        self.goal_handle = None
        self.progress = (time.monotonic(), self.pose)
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
            self.result = (seq, GoalStatus.STATUS_ABORTED)
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, s=seq: self._finished(f, s))

    def _finished(self, fut, seq):
        if seq == self.goal_seq:
            self.result = (seq, fut.result().status)

    def _cancel_goal(self):
        self.goal_seq += 1               # late results of the old goal are ignored
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        self.goal = None
        self.result = None

    def _take_result(self):
        if self.result is None or self.result[0] != self.goal_seq:
            return None
        status = self.result[1]
        self.result = None
        self.goal = None
        return status

    # ── main loop ─────────────────────────────────────────────────────
    def _tick(self):
        if time.monotonic() >= self.drive_until:
            self._pause_motion("drive unavailable")
        pose = self._lookup_pose()
        if pose is not None:
            self.pose = pose
            if self.home is None:
                self.home = pose
                self.event(f"home set at ({pose[0]:.2f}, {pose[1]:.2f})")
        if self.state in ACTIVE:
            self._check_battery()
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
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.goals_reached += 1
                self.event(f"reached waypoint {m['index'] + 1}/{len(pts)}")
                m["index"] += 1
                m["fails"] = 0
                m["reached_in_loop"] = m.get("reached_in_loop", 0) + 1
            else:
                self.goals_failed += 1
                m["fails"] = m.get("fails", 0) + 1
                self.event(f"waypoint {m['index'] + 1} failed (status {status}), try {m['fails']}")
                if m["fails"] >= 3:
                    if self.state in ("GOTO", "RETURN"):
                        what = "home" if self.state == "RETURN" else "the goal"
                        self.state, self.mission, self.goal = "FAILED", None, None
                        self.detail = f"could not reach {what} after 3 tries: drive manually or send a new goal"
                        self.event(self.detail)
                        self.decide("fail", "goal failed 3 times")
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
            else:
                self.goals_failed += 1
                if self.last_target is not None:
                    self._blacklist(self.last_target)
        g, res, origin = self._grid()
        now = time.monotonic()
        active = [(b[0], b[1]) for b in self.blacklist if b[3] >= self.blacklist_max or b[2] > now]
        active += [(r[0], r[1]) for r in self.reached if r[2] > now]
        self.frontiers = find_frontiers(g, res, origin, self.pose[:2], self.frontier_min_length,
                                        self.frontier_clearance, active)
        if not self.frontiers:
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
        if self.goal is None or target_gone or now - self.last_replan > self.replan_s:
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
                    self.detail = f"explore: frontier {best.length:.1f} m wide at ({best.x:.1f}, {best.y:.1f}), {len(self.frontiers)} left"
                    self.decide("go", "frontier", goal=self.goal,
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
        fr = sorted(self.frontiers, key=lambda f: f.distance)[:12] if self.state == "EXPLORE" else []
        m = self.mission or {}
        free_m2 = None
        if self.map is not None:
            g, res, _ = self._grid()
            free_m2 = round(float(((g >= 0) & (g <= 25)).sum()) * res * res, 1)
        st = {
            "state": self.state, "detail": self.detail,
            "goal": [round(v, 2) for v in self.goal[:2]] if self.goal else None,
            "waypoints": [[round(a, 2), round(b, 2)] for a, b, _ in m.get("points", [])],
            "index": m.get("index"), "loop": m.get("loop"),
            "frontiers": [[round(f.x, 2), round(f.y, 2), round(f.length, 1)] for f in fr],
            "blacklist": [[round(b[0], 2), round(b[1], 2)] for b in self.blacklist
                          if b[3] >= self.blacklist_max or b[2] > time.monotonic()],
            "home": [round(v, 2) for v in self.home] if self.home else None,
            "pose": [round(v, 3) for v in self.pose] if self.pose else None,
            "nav_ready": self.nav.server_is_ready(),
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
