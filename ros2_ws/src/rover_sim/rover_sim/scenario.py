"""Scripted simulation scenarios with pass/fail metrics.

  ros2 run rover_sim scenario --scenario explore --world lab --out DIR

Runs against a sim.launch.py already running with the same world. Sends
missions the way the Station does (/rover/mission/command, /rover/estop,
/cmd_vel/teleop), samples truth and estimates at 5 Hz, and writes
DIR/<name>.json (metrics) and DIR/<name>.png (map, truth walls in orange, low
boxes and drop edges in magenta, truth track green, SLAM track blue).

Scenarios
  explore   frontier exploration until the map is closed and back home
  patrol    explore, then patrol waypoints twice past a walking person
  battery   explore with a nearly empty battery: must return home by itself
  safety    E-STOP during a goal (stop, pause, resume) and operator takeover
  hazard    go past a cable tray, a toppled bin and a stairwell opening that only
            the depth camera sees, and back (world hazards; run with and
            without depth to compare)
  flip      pause both legs for a stationary flip, then request resume on
            landing and check SLAM against truth before the wheels turn
  flip_degraded  flip during exploration with occluded LiDAR, then score the breadcrumb return
  drop_explore  explore into a blind drop, detect the flip and continue inverted
  rough_ramp    navigate over an uneven ramp and reach its far side upright
  mapsave   explore, then save the map and home pose (mission save_map) for a
            localisation run (sim/run_scenarios.sh <world>:localize)
  goreturn  docs/14 acceptance trial: go to a goal with a heading and come home;
            both arrivals within 0.15 m and 10 deg of truth (repeat with seeds)

Metrics
  odom_error      /odometry/local vs truth (both start at 0): drift without SLAM
  slam_error      map -> base_link vs truth
  coverage        reachable free area that the SLAM map marks free
  map_error       distance of SLAM occupied cells to the true walls
  contacts        footprint touched a wall, object, low box, drop edge or person
  min_clearance   closest approach of the rover centre to any obstacle
"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import struct
import time
import zlib

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from rover_autonomy.flip_recovery import RECOVERY_DECIDER
from rover_autonomy.mission_state import ACTIVE
from rover_interfaces.msg import Decision, FlipState, WheelStates

from .trial_evidence import (STILL_ANGULAR_RADPS, STILL_LINEAR_MPS, TRUTH_QUEUE_DEPTH,
                             MotionEvidence, TrialEvidence, exploration_checks, flip_wheels_moving,
                             lifecycle_startup_stage)
from .world import World, box_corners

PATROL = {   # start-frame waypoints per world (start pose at the origin, x ahead)
    "warehouse": [[6.6, 1.25], [13.2, 2.55], [13.2, 5.1], [2.0, 5.1]],
    "lab": [[2.0, 3.0], [8.5, 2.6], [7.0, 5.0], [0.5, 4.5]],
}
SAFETY_GOAL = {"warehouse": [11.0, 0.0], "lab": [5.5, 1.8]}
HAZARD_GOAL = {"hazards": [7.5, 0.0]}
FLIP_GOAL = {"lab": [5.5, 1.8], "warehouse": [11.0, 0.0]}
GORETURN_GOAL = {"lab": [7.0, 4.0, math.pi / 2], "warehouse": [12.0, 3.8, math.pi],
                 "terrain_crossing": [4.4, -0.08, 0.0]}                   # x, y, yaw
ARRIVE_M, ARRIVE_DEG = 0.15, 10.0       # docs/14 acceptance
ROUGH_RAMP_GOAL = (5.75, 0.0, 0.0)   # beyond both slopes, in the start frame


PAUSE_GRACE_S = 20.0   # automatic resume takes 3-5 s; a pause this long needs an operator
READINESS_TIMEOUT_EXIT = 75


def _mission_interrupted(status):
    """A drive dropout eligible for automatic resume is still part of the timed leg."""
    state = status.get("state")
    return state == "FAILED" or (state == "PAUSED" and status.get("pause_cause") != "drive")


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _stats(v):
    if not v:
        return None
    a = np.asarray(v)
    return {"mean": round(float(a.mean()), 4), "p95": round(float(np.percentile(a, 95)), 4),
            "max": round(float(a.max()), 4), "final": round(float(a[-1]), 4)}


def battery_limited_coverage(checks, return_reason):
    """A return the mission chose for battery range ends exploration early by design.

    The coverage target then does not apply; the run must instead show that
    the battery return was automatic (the caller's automatic_return check)
    and reached home without contact. Other checks are unchanged.
    """
    if return_reason and "battery" in return_reason and "coverage_at_least_95_pct" in checks:
        del checks["coverage_at_least_95_pct"]
        checks["battery_limited_return"] = True
    return checks


class Runner(Node):
    def __init__(self, args):
        super().__init__("scenario")
        self.args = args
        spec_path = os.path.join(get_package_share_directory("rover_sim"), "worlds", args.world + ".yaml")
        with open(spec_path) as f:
            self.world = World(yaml.safe_load(f))
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(String, "/rover/mission/command", 10)
        self.pub_estop = self.create_publisher(Bool, "/rover/estop", latched)
        self.pub_teleop = self.create_publisher(Twist, "/cmd_vel/teleop", 10)
        self.pub_flip = self.create_publisher(Empty, "/sim/flip", 10)
        self.nav_active = self.create_client(Trigger, "/lifecycle_manager_navigation/is_active")
        self.startup_blockers = []
        self.create_subscription(FlipState, "/rover/flip_state", self._on_flip_state, 10)
        self.flip_state = None
        self.flip_stamp = 0
        self.flip_wheels = deque(maxlen=500)
        self.flip_truth = deque(maxlen=500)
        self.flip_matches = {}
        self.retrace_reason = None
        self.retrace_legs = 0
        self.retrace_done = False
        if args.scenario == "flip":
            self.create_subscription(WheelStates, "/rover/wheel_states", self._on_flip_wheels, 10)
        self.create_subscription(String, "/rover/mission_status", self._on_mission, 10)
        self.create_subscription(Decision, "/rover/decision", self._on_decision, 10)
        self.create_subscription(String, "/sim/status", self._on_sim, 10)
        self.create_subscription(Odometry, "/sim/ground_truth", self._on_truth, TRUTH_QUEUE_DEPTH)
        self.create_subscription(Odometry, "/odometry/local", self._on_odom, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        self.mission = {}
        self.sim = {}
        self.evidence = TrialEvidence()
        self.motion = MotionEvidence()
        self.scoring_motion = False
        self.truth = None
        self.truth_twist = (0.0, 0.0, 0.0)
        self.odom = None
        self.map = None
        self.map_updates = 0
        self.explore_start_map = None
        self.explore_command_stamp = None
        self.explore_return_reason = None
        self.operator_return = False
        self.samples = []          # (t, truth, odom, slam)
        self.checks = {}
        self.log = []
        self.t0 = time.monotonic()

    # ── inputs ────────────────────────────────────────────────────────
    def _on_mission(self, m):
        self.mission = json.loads(m.data)
        if not self._motion_active():
            self.motion.interrupt()
        if self.scoring_motion:
            self.motion.observe_goal(self.mission, time.monotonic())

    def _on_decision(self, m):
        if self.args.scenario == "flip_degraded" and m.decider == "mission_node/return":
            if m.action == "retrace":
                self.retrace_reason = m.reason
            elif m.action == "follow_path" and self.retrace_reason is not None:
                self.retrace_legs += 1
        if (self.args.scenario == "flip_degraded" and m.decider == "mission_node/done"
                and m.action == "done" and m.reason == "home reached via retrace"):
            self.retrace_done = True
        if m.decider == RECOVERY_DECIDER and m.action == "matched" and self.args.scenario == "flip":
            match = json.loads(m.inputs_json)
            match["fit_xy"] = (m.goal.pose.position.x, m.goal.pose.position.y)
            self.flip_matches[match["landing_stamp_ns"]] = match
        stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        if (self.explore_command_stamp is not None and stamp >= self.explore_command_stamp
                and m.decider == "mission_node/return" and m.action == "go" and m.reason.startswith("return home: ")):
            self.explore_return_reason = m.reason.removeprefix("return home: ")
            self.operator_return |= self.explore_return_reason == "operator request"

    def _on_flip_state(self, m):
        state = ["UPRIGHT", "INVERTED", "ON_SIDE", "TRANSITION"][min(m.state, 3)]
        if state != self.flip_state:
            self.flip_state = state
            self.flip_stamp = Time.from_msg(m.header.stamp).nanoseconds

    def _on_flip_wheels(self, m):
        moving = flip_wheels_moving([w.wheel_rate for w in m.wheels])
        if moving is not None:
            self.flip_wheels.append((Time.from_msg(m.header.stamp).nanoseconds, moving))

    def _on_sim(self, m):
        try:
            status = json.loads(m.data)
        except (ValueError, TypeError):
            status = {}
        status = status if isinstance(status, dict) and status.get("world") == self.args.world else {}
        now = time.monotonic()
        if not self.evidence.observe_contacts(status, self.get_clock().now().nanoseconds, now):
            return
        self.sim = status
        if self.scoring_motion and self._motion_active() and now < self.evidence.contacts_until:
            people = self.sim.get("people")
            self.motion.observe_clearance(self.sim.get("person_clearance_m"),
                                          bool(self.world.people and isinstance(people, list) and people))

    def _on_truth(self, m):
        p = m.pose.pose
        pose = (p.position.x, p.position.y, _yaw(p.orientation))
        stamp = m.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        now = time.monotonic()
        accepted = self.evidence.observe_pose(pose, stamp_ns, self.get_clock().now().nanoseconds, now)
        self.truth = self.evidence.truth
        if accepted and self.args.scenario == "flip" and now < self.evidence.truth_until:
            self.flip_truth.append((self.evidence.truth_stamp, pose))
        t = m.twist.twist
        if accepted:
            self.truth_twist = (t.linear.x, t.linear.y, t.angular.z)
            if self.scoring_motion and self._motion_active():
                self.motion.observe_twist(stamp_ns, *self.truth_twist, settling=self.mission.get("goal_settling", False))

    def _on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, _yaw(p.orientation))

    def _on_map(self, m):
        stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        if (m.header.frame_id != "map" or stamp <= 0 or m.info.width <= 0 or m.info.height <= 0
                or len(m.data) != m.info.width * m.info.height or not math.isfinite(m.info.resolution)
                or m.info.resolution <= 0):
            return
        if self.map is not None:
            last = self.map.header.stamp
            if stamp <= last.sec * 10**9 + last.nanosec:
                return
        self.map = m
        self.map_updates += 1

    # ── helpers ───────────────────────────────────────────────────────
    def note(self, text):
        line = f"{time.monotonic() - self.t0:7.1f} s  {text}"
        self.log.append(line)
        print(line, flush=True)

    def slam_pose(self, stamp=None):
        try:
            t = self.tf.lookup_transform("map", "base_link", Time() if stamp is None else stamp)
        except TransformException:
            return None
        tr = t.transform
        return (tr.translation.x, tr.translation.y, _yaw(tr.rotation))

    def spin_for(self, seconds, until=None):
        end = time.monotonic() + seconds
        next_sample = 0.0
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if now >= next_sample and now < self.evidence.truth_until:
                next_sample = now + 0.2
                self.samples.append((now - self.t0, self.truth, self.odom, self.slam_pose()))
            if until is not None and until():
                return True
        return False

    def command(self, **cmd):
        if self.scoring_motion:
            self.motion.request(cmd["action"], time.monotonic(), self.mission.get("reached", 0))
        self.pub_cmd.publish(String(data=json.dumps(cmd)))
        self.note(f"command {cmd}")

    def wait_ready(self):
        self.note("waiting for drive, navigation, independent truth and the contact counter")
        stable_since = None
        pending = None
        active_until = next_poll = 0.

        def ready():
            nonlocal stable_since, pending, active_until, next_poll
            now = time.monotonic()
            if pending is not None and pending.done():
                active_until = now + 1.5 if pending.result().success else 0.
                pending = None
            if pending is None and now >= next_poll and self.nav_active.service_is_ready():
                pending = self.nav_active.call_async(Trigger.Request())
                next_poll = now + 0.5
            self.startup_blockers = [name for name, available in (
                ("Nav2 lifecycle", now < active_until), ("Nav2 action", self.mission.get("nav_ready")),
                ("drive", self.mission.get("drive_ready")), ("map", self.map is not None),
                ("home transform", self.mission.get("home") is not None),
                ("mission subscriber", self.pub_cmd.get_subscription_count() > 0),
                ("ground truth", now < self.evidence.truth_until),
                ("contact counter", now < self.evidence.contacts_until),
            ) if not available]
            if not self.startup_blockers:
                if stable_since is None:
                    stable_since = now
                return now - stable_since >= 2.0
            stable_since = None
            return False

        return self.spin_for(120, ready)

    def state(self):
        return self.mission.get("state")

    def _motion_active(self):
        state = self.state()
        return state in ACTIVE or (state == "PAUSED" and self.mission.get("pause_cause") == "drive")

    def held_pause(self):
        """True once the mission has stayed PAUSED for PAUSE_GRACE_S.

        A drive dropout or a mission-node restart pauses the mission and it
        resumes by itself after a few seconds (rover_autonomy/mission_recovery.py),
        so only a pause that lasts ends a scenario.
        """
        if self.state() != "PAUSED":
            self.pause_since = None
            return False
        if getattr(self, "pause_since", None) is None:
            self.pause_since = time.monotonic()
        return time.monotonic() - self.pause_since >= PAUSE_GRACE_S

    def speed(self):
        return math.hypot(self.truth_twist[0], self.truth_twist[1])

    # ── scenarios ─────────────────────────────────────────────────────
    def run_explore(self, timeout):
        self.explore_start_map = self.map_updates
        self.explore_command_stamp = self.get_clock().now().nanoseconds
        self.explore_return_reason, self.operator_return = None, False
        explore_seen = False

        def finished():
            nonlocal explore_seen
            explore_seen |= self.state() == "EXPLORE"
            return explore_seen and (self.state() == "DONE" or _mission_interrupted(self.mission)
                                     or Runner.held_pause(self))

        self.command(action="explore")
        terminal = self.spin_for(timeout, finished)
        done = terminal and self.state() == "DONE" and self.mission.get("detail", "").startswith("home reached")
        self.checks["explore_completed"] = done
        self.note(f"explore finished: {self.mission.get('detail')}")
        return done

    def grade_exploration(self, metrics, endpoint_time):
        completed = self.checks.get("explore_completed", False)
        distance, _ = self.evidence.arrival((0., 0., 0.), endpoint_time)
        self.checks["home_error_m"] = distance if completed else None
        observed = metrics.get("coverage_observed_cells")
        reachable = metrics.get("coverage_reachable_cells")
        stamp = self.map.header.stamp if self.map is not None else None
        if (self.explore_start_map is None or self.map_updates <= self.explore_start_map or not reachable
                or stamp is None or stamp.sec * 10**9 + stamp.nanosec < self.explore_command_stamp):
            self.evidence.note_gap("no scoreable exploration map update")
            observed = None
        checks = exploration_checks(completed, observed, reachable, distance,
                                    self.evidence.no_contact(endpoint_time))
        checks["automatic_return"] = self.explore_return_reason is not None and not self.operator_return
        battery_limited_coverage(checks, self.explore_return_reason)
        if completed and self.explore_return_reason is None:
            self.evidence.note_gap("missing exploration return decision")
        self.checks["return_reason"] = self.explore_return_reason
        self.checks.update(checks)
        return all(value is True for value in checks.values())

    def run_patrol(self, timeout):
        if not self.run_explore(timeout):
            return False
        pts = PATROL[self.args.world]
        self.command(action="patrol", points=pts, loop=True)
        target = 2 * len(pts)
        start = self.mission.get("reached", 0)
        done = self.spin_for(timeout, lambda: self.mission.get("reached", 0) - start >= target
                             or self.state() == "FAILED")
        done = done and self.state() != "FAILED"
        self.checks["patrol_two_loops"] = done
        self.note(f"patrol: {self.mission.get('reached', 0) - start} waypoints reached, "
                  f"{self.mission.get('failed', 0)} failures")
        self.command(action="home")
        self.spin_for(5)
        self.spin_for(300, lambda: self.state() in ("DONE", "FAILED"))
        return done

    def run_battery(self, timeout):
        self.command(action="explore")
        self.spin_for(5)
        def terminal():
            return self.state() in ("DONE", "FAILED")

        def triggered_or_finished():
            return self.mission.get("battery_rtb") or terminal()

        if not triggered_or_finished():
            self.spin_for(timeout, triggered_or_finished)
        rtb = bool(self.mission.get("battery_rtb"))
        self.note(f"battery return triggered: {rtb}, detail: {self.mission.get('detail')}")
        if rtb and not terminal():
            self.spin_for(timeout, terminal)
        home = self.state() == "DONE"
        self.checks["battery_return_triggered"] = rtb
        self.checks["battery_home_reached"] = home and "low battery" in self.mission.get("detail", "")
        self.checks["no_contact"] = None
        return rtb and self.checks["battery_home_reached"]

    def run_safety(self, timeout):
        gx, gy = SAFETY_GOAL[self.args.world]
        self.command(action="goto", x=gx, y=gy)
        self.spin_for(5)
        self.spin_for(60, lambda: self.speed() > 0.08)
        self.note(f"moving at {self.speed():.3f} m/s; E-STOP")
        v0, p0 = self.speed(), self.truth
        self.pub_estop.publish(Bool(data=True))
        t_stop = time.monotonic()
        stopped = self.spin_for(2.0, lambda: self.speed() < STILL_LINEAR_MPS
                                and abs(self.truth_twist[2]) < STILL_ANGULAR_RADPS)
        stop_time = time.monotonic() - t_stop
        self.checks["estop_speed_mps"] = round(v0, 3)
        self.checks["estop_from_motion"] = v0 > 0.08
        self.checks["estop_stop_time_s"] = round(stop_time, 2)
        self.checks["estop_stop_distance_m"] = round(math.hypot(self.truth[0] - p0[0], self.truth[1] - p0[1]), 3)
        self.spin_for(1.0)
        self.checks["estop_stops_within_1s"] = stopped and stop_time < 1.0
        self.checks["estop_pauses_mission"] = self.state() == "PAUSED"
        self.note(f"E-STOP: stopped={stopped} after {stop_time:.2f} s, mission {self.state()}")
        drift = self.truth
        self.spin_for(3.0)
        self.checks["stays_stopped"] = math.hypot(self.truth[0] - drift[0], self.truth[1] - drift[1]) < 0.01
        self.pub_estop.publish(Bool(data=False))
        self.spin_for(1.0)
        self.command(action="resume")
        moving = self.spin_for(30, lambda: self.speed() > 0.05)
        self.checks["resume_moves_again"] = moving
        # Operator takeover: sideways teleop must win over Nav2.
        self.note("operator takeover: 3 s of sideways teleop")
        vy = []
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            tw = Twist()
            tw.linear.y = 0.1
            self.pub_teleop.publish(tw)
            self.spin_for(0.1)
            if time.monotonic() > end - 1.5:
                vy.append(self.truth_twist[1])
        self.pub_teleop.publish(Twist())
        self.checks["teleop_overrides_nav"] = bool(vy) and abs(float(np.mean(vy)) - 0.1) < 0.03
        self.note(f"teleop: mean body vy {np.mean(vy):.3f} m/s for 0.100 commanded")
        self.spin_for(timeout, lambda: self.state() in ("DONE", "FAILED"))
        arrived = self.state() == "DONE"
        self.checks["goal_reached_after_takeover"] = arrived
        if self.truth:
            self.checks["final_goal_error_m"] = round(math.hypot(self.truth[0] - gx, self.truth[1] - gy), 3)
        self.checks["no_contact"] = None
        return all(self.checks[key] for key in ("estop_from_motion", "estop_stops_within_1s",
                   "estop_pauses_mission", "stays_stopped", "resume_moves_again",
                   "teleop_overrides_nav", "goal_reached_after_takeover"))

    def goto_and_wait(self, x, y, yaw=None, timeout=600):
        cmd = {"action": "goto", "x": x, "y": y}
        if yaw is not None:
            cmd["yaw"] = yaw
        return self._wait_leg(cmd, "GOTO", "goal reached", timeout)

    def home_and_wait(self, timeout=600):
        return self._wait_leg({"action": "home"}, "RETURN", "home reached", timeout)

    def _wait_leg(self, command, active_state, expected_detail, timeout):
        previous_reached = self.mission.get("reached", 0)
        active_seen = False

        def finished():
            nonlocal active_seen
            state = self.state()
            if state == active_state:
                active_seen = True
            if state == "DONE":
                return (self.mission.get("detail", "").startswith(expected_detail) and
                        (active_seen or self.mission.get("reached", 0) > previous_reached))
            return active_seen and (_mission_interrupted(self.mission) or Runner.held_pause(self))
        self.command(**command)
        finished_in_time = self.spin_for(timeout, finished)
        return finished_in_time and self.state() == "DONE"

    def arrival(self, x, y, yaw):
        return self.evidence.arrival((x, y, yaw), time.monotonic())

    def run_hazard(self, timeout):
        gx, gy = HAZARD_GOAL[self.args.world]
        there = self.goto_and_wait(gx, gy, timeout=timeout / 2)
        self.checks["goal_reached"] = there
        self.checks["goal_error_m"] = self.arrival(gx, gy, 0.0)[0]
        back = self.home_and_wait(timeout / 2)
        self.checks["home_reached"] = back
        self.checks["no_low_or_drop_contact"] = self.checks["no_contact"] = None
        return there and back

    def _flip_and_watch(self, label, face):
        if not self.spin_for(60, lambda: self.speed() > 0.05):
            self.note(f"{label}: no outbound motion before flip")
            return {"triggered": False, "landed": False, "error_before_wheel_m": None}
        self.command(action="pause")
        self.flip_wheels.clear()

        def stationary():
            now = self.get_clock().now().nanoseconds
            recent = [moving for stamp, moving in self.flip_wheels if 0 <= now - stamp < 300_000_000]
            return self.state() == "PAUSED" and len(recent) >= 4 and not any(recent)

        if not self.spin_for(8., stationary):
            self.note(f"{label}: no stationary wheel evidence after pause")
            self.command(action="resume")
            return {"triggered": False, "landed": False, "error_before_wheel_m": None}
        self.note(f"{label}: flipping the chassis")
        triggered = self.get_clock().now().nanoseconds
        self.pub_flip.publish(Empty())
        if not self.spin_for(8., lambda: self._sim_landing(face, triggered)):
            self.note(f"{label}: requested {face}, estimator is {self.flip_state}, sim flips {self.sim.get('flips')}")
            self.command(action="resume")
            return {"triggered": True, "landed": False, "error_before_wheel_m": None}
        landing = self.flip_stamp
        physical_landing = self.sim["last_flip"]["landed_stamp_ns"]
        self.command(action="resume")  # Exercise the mission's wait while the wheels are still.

        def first_wheel():
            return next((stamp for stamp, moving in self.flip_wheels
                         if stamp > max(landing, physical_landing) and moving), None)

        self.spin_for(15., first_wheel)
        self.spin_for(.25)  # Drain timestamped truth and TF that traveled separately from wheel readings.
        wheel = first_wheel()
        match = self.flip_matches.get(landing)
        still_through_landing = not any(moving for stamp, moving in self.flip_wheels
                                      if triggered <= stamp <= max(landing, physical_landing))
        evidence = {"triggered": True, "landed": True, "error_before_wheel_m": None,
                    "wheels_still_through_landing": still_through_landing,
                    "first_wheel_after_landing_s": (wheel - landing) * 1e-9 if wheel else None,
                    "scan_after_landing_s": (match["scan_stamp_ns"] - landing) * 1e-9 if match else None}
        if wheel and match and still_through_landing:
            # Score the fitted pose near exposure separately from the map TF
            # visible later in the stationary interval. Keep the TF gate below.
            scan = match["scan_stamp_ns"]
            nearest = min((sample for sample in self.flip_truth
                           if max(landing, physical_landing) <= sample[0] < wheel),
                          key=lambda sample: abs(sample[0] - scan), default=None)
            evidence["fit_error_at_scan_m"] = (math.dist(match["fit_xy"], nearest[1][:2])
                                               if nearest and abs(nearest[0] - scan) <= 100_000_000 else None)
            evidence["fit_correction_m"] = match.get("correction_m")
            evidence["fit_inlier_fraction"] = match.get("inlier_fraction")
            for stamp, truth in self.flip_truth:
                if match["tf_stamp_ns"] <= stamp < wheel:
                    t = Time(nanoseconds=stamp, clock_type=self.get_clock().clock_type)
                    pose = self.slam_pose(t)
                    if pose is not None:
                        evidence["error_before_wheel_m"] = math.dist(pose[:2], truth[:2])
                        break
        self.note(f"{label}: {evidence}")
        return evidence

    def _sim_landing(self, face, triggered):
        if self.flip_state != face or self.flip_stamp < triggered:
            return None
        return self.evidence.landed(self.sim, face == "INVERTED", triggered, time.monotonic())

    def run_flip(self, timeout):
        gx, gy = FLIP_GOAL[self.args.world]
        self.command(action="goto", x=gx, y=gy)
        self.spin_for(3)
        out = self._flip_and_watch("on the way out", "INVERTED")
        self.checks["flip_detected_inverted"] = out["landed"]
        self.spin_for(timeout / 2, lambda: self.state() in ("DONE", "FAILED"))
        goal_error, _ = self.arrival(gx, gy, 0.0)
        self.checks["goal_reached_inverted"] = (
            self.state() == "DONE" and goal_error is not None and goal_error <= ARRIVE_M
            and bool(self.sim.get("inverted")))
        self.checks["goal_error_m"] = goal_error
        self.command(action="home")
        self.spin_for(3)
        home = self._flip_and_watch("on the way home", "UPRIGHT")
        self.checks["flip_back_detected_upright"] = home["landed"]
        self.spin_for(timeout / 2, lambda: self.state() in ("DONE", "FAILED"))
        home_error, _ = self.arrival(0., 0., 0.)
        self.checks["home_error_m"] = home_error
        self.checks["home_reached_upright"] = (
            self.state() == "DONE" and home_error is not None and home_error <= ARRIVE_M
            and self.sim.get("inverted") is False)
        self.checks["landing_out"], self.checks["landing_home"] = out, home
        self.checks["slam_under_5_cm_before_first_wheel"] = all(
            v["error_before_wheel_m"] is not None and v["error_before_wheel_m"] < .05 for v in (out, home))
        self.checks["no_contact"] = None
        return all(self.checks[k] for k in ("flip_detected_inverted", "goal_reached_inverted",
                                            "flip_back_detected_upright", "home_reached_upright",
                                            "slam_under_5_cm_before_first_wheel"))

    def run_drop_explore(self, timeout):
        exploring = False
        fell_while_exploring = False
        landed_inverted = False
        continued = False
        self.command(action="explore")

        def finished():
            nonlocal exploring, fell_while_exploring, landed_inverted, continued
            state = self.state()
            exploring |= state == "EXPLORE"
            now = time.monotonic()
            if self.evidence.ready(now):
                event = self.sim.get("last_flip") or {}
                drop = self.sim.get("flips") == 1 and event.get("cause") == "drop_edge"
                fell_while_exploring |= drop and state == "EXPLORE"
                landed = drop and self.sim.get("inverted") and not self.sim.get("flipping")
                landed_inverted |= landed and self.flip_state == "INVERTED"
                if (landed and landed_inverted and state in ("EXPLORE", "RETURN")
                        and self.speed() > STILL_LINEAR_MPS):
                    continued = math.dist(self.truth[:2], event["landing"][:2]) >= 0.30
            return continued or (exploring and (state == "DONE" or _mission_interrupted(self.mission)
                                                or self.held_pause()))

        self.spin_for(timeout, finished)
        self.checks.update(drop_during_explore=fell_while_exploring, flip_detected_inverted=landed_inverted,
                           moved_0_3_m_after_landing=continued,
                           only_drop_contact=None)
        return fell_while_exploring and landed_inverted and continued

    def only_drop_contact(self, now, *, through_ns=0):
        if not self.evidence.ready(now) or self.evidence.contacts_stamp < through_ns:
            self.evidence.note_gap("missing terminal simulator observation")
            return None
        return (self.evidence.contacts == 1 and self.sim.get("contact_kinds") == {"drop": 1}
                and self.sim.get("flips") == 1)

    def run_rough_ramp(self, timeout):
        there = self.goto_and_wait(*ROUGH_RAMP_GOAL, timeout=timeout)
        self.spin_for(1.0)
        distance, heading = self.arrival(*ROUGH_RAMP_GOAL)
        tilt, height = self.sim.get("peak_ground_tilt_deg"), self.sim.get("peak_ground_height_m")
        crossed = tilt is not None and height is not None and tilt >= 5.0 and height >= 0.12
        upright = self.sim.get("flips") == 0 and self.flip_state == "UPRIGHT"
        arrived = there and distance is not None and heading is not None and distance <= ARRIVE_M and heading <= ARRIVE_DEG
        self.checks.update(goal_reached=there, goal_error_m=distance, goal_heading_error_deg=heading,
                           arrived_within_tolerance=arrived, traversed_ramp=crossed, stayed_upright=upright,
                           no_contact=None)
        return arrived and crossed and upright

    def run_mapsave(self, timeout):
        if not self.run_explore(timeout):
            return False
        self.command(action="save_map", name=self.args.world)
        saved = self.spin_for(30, lambda: self.mission.get("map_saved"))
        self.checks["map_saved"] = bool(saved)
        return bool(saved)

    def run_flip_degraded(self, timeout):
        self.command(action="explore")
        exploring = False
        outbound = False

        def outbound_or_finished():
            nonlocal exploring, outbound
            state = self.state()
            exploring |= state == "EXPLORE"
            outbound = (state == "EXPLORE" and self.evidence.ready(time.monotonic())
                        and math.hypot(*self.truth[:2]) >= 1.25)
            return outbound or (exploring and (state in ("RETURN", "DONE", "FAILED") or self.held_pause()))

        self.spin_for(timeout / 2, outbound_or_finished)
        self.checks["drove_outbound"] = outbound
        trigger_stamp = self.get_clock().now().nanoseconds
        if outbound:
            self.note("outbound distance reached, flipping with inverted LiDAR occlusion")
            self.pub_flip.publish(Empty())
        else:
            self.note(f"flip never requested: outbound precondition failed in {self.state()}")
        inverted = outbound and self.spin_for(8., lambda: self._sim_landing("INVERTED", trigger_stamp))
        if outbound and not inverted:
            now = time.monotonic()
            self.note(f"landing unconfirmed: estimator={self.flip_state}, sim flips={self.sim.get('flips')}, "
                      f"truth_fresh={now < self.evidence.truth_until}, "
                      f"contacts_fresh={now < self.evidence.contacts_until}")
        self.checks["flip_detected_inverted"] = inverted
        returned = inverted and self.spin_for(timeout / 2, lambda: self.retrace_done or self.state() == "FAILED")
        self.checks["retrace_due_to_scan_quality"] = self.retrace_reason == "inverted_sparse_returns"
        self.checks["retrace_legs"] = self.retrace_legs
        now = time.monotonic()
        distance, _ = self.evidence.arrival((0., 0., 0.), now)
        self.checks["home_error_m"] = distance
        self.checks["home_reached_via_retrace"] = bool(
            returned and self.retrace_done and self.retrace_legs and self.flip_state == "INVERTED"
            and distance is not None and distance <= ARRIVE_M)
        self.checks["no_contact"] = None
        return all(self.checks[k] for k in ("drove_outbound", "flip_detected_inverted",
                                            "retrace_due_to_scan_quality", "home_reached_via_retrace"))

    def run_goreturn(self, timeout):
        gx, gy, gyaw = GORETURN_GOAL[self.args.world]
        there = self.goto_and_wait(gx, gy, gyaw, timeout / 2)
        self.spin_for(1.0)
        e, a = self.arrival(gx, gy, gyaw)
        self.checks.update(goal_reached=there, goal_error_m=e, goal_heading_error_deg=a)
        back = self.home_and_wait(timeout / 2)
        self.spin_for(1.0)
        e2, a2 = self.arrival(0.0, 0.0, 0.0)  # truth is expressed at the physical start
        self.checks.update(home_reached=back, home_error_m=e2, home_heading_error_deg=a2)
        measured = None not in (e, a, e2, a2)
        self.checks["within_docs14"] = ((there and back and e <= ARRIVE_M and e2 <= ARRIVE_M
                                         and a <= ARRIVE_DEG and a2 <= ARRIVE_DEG) if measured else None)
        self.checks["no_contact"] = None
        return self.checks["within_docs14"]

    # ── metrics ───────────────────────────────────────────────────────
    def metrics(self, endpoint_time):
        odom_err, slam_err, slam_yaw = [], [], []
        for _, tr, od, sl in self.samples:
            if od:
                odom_err.append(math.hypot(od[0] - tr[0], od[1] - tr[1]))
            if sl:
                slam_err.append(math.hypot(sl[0] - tr[0], sl[1] - tr[1]))
                slam_yaw.append(abs(math.atan2(math.sin(sl[2] - tr[2]), math.cos(sl[2] - tr[2]))))
        out = {"odom_error_m": _stats(odom_err), "slam_error_m": _stats(slam_err),
               "slam_yaw_error_deg": _stats([math.degrees(v) for v in slam_yaw]),
               "contacts": self.sim.get("contacts"), "contact_kinds": self.sim.get("contact_kinds"),
               "contact_steps": self.sim.get("contact_steps"),
               "first_contact": self.sim.get("first_contact"),
               "min_clearance_m": self.sim.get("min_clearance"),
               "distance_m": self.sim.get("distance"),
               "goals_reached": self.mission.get("reached"), "goals_failed": self.mission.get("failed"),
               "duration_s": round(time.monotonic() - self.t0, 1)}
        if self.args.scenario in ("drop_explore", "rough_ramp"):
            for key in ("flips", "last_flip", "peak_ground_tilt_deg", "peak_ground_height_m"):
                out[key] = self.sim.get(key)
        out.update(self.map_metrics())
        out.update(self.motion.metrics())
        if self.truth and endpoint_time < self.evidence.truth_until:
            out["final_distance_from_home_m"] = round(math.hypot(*self.truth[:2]), 3)
        return out

    def _start_to_world(self, x, y):
        sx, sy, syaw = self.world.start
        c, s = math.cos(syaw), math.sin(syaw)
        return sx + c * x - s * y, sy + s * x + c * y

    def map_metrics(self):
        if self.map is None:
            return {}
        m = self.map
        g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        bounds = (0.0, 0.0, float(self.world.size[0]), float(self.world.size[1]))
        truth_free = self.world.free_area_mask(0.05, bounds, robot_radius=0.1)
        ys, xs = np.nonzero(truth_free)
        wx = bounds[0] + (xs + 0.5) * 0.05
        wy = bounds[1] + (ys + 0.5) * 0.05
        sx, sy, syaw = self.world.start            # world -> start frame
        c, s = math.cos(-syaw), math.sin(-syaw)
        mx = c * (wx - sx) - s * (wy - sy)
        my = s * (wx - sx) + c * (wy - sy)
        # OccupancyGrid origin is a pose. Floor keeps points just outside a
        # negative map boundary outside the map.
        grid_yaw = _yaw(m.info.origin.orientation)
        cg, sg = math.cos(grid_yaw), math.sin(grid_yaw)
        ix = np.floor((cg*(mx-ox) + sg*(my-oy)) / res).astype(int)
        iy = np.floor((-sg*(mx-ox) + cg*(my-oy)) / res).astype(int)
        inside = (ix >= 0) & (ix < g.shape[1]) & (iy >= 0) & (iy < g.shape[0])
        val = np.full(len(ix), -1)
        val[inside] = g[iy[inside], ix[inside]]
        observed = int(np.count_nonzero((val >= 0) & (val <= 25)))
        # Occupied map cells -> distance to the true static walls (start frame).
        oy_, ox_ = np.nonzero(g >= 65)
        gx, gy = (ox_ + .5) * res, (oy_ + .5) * res
        px, py = ox + cg*gx - sg*gy, oy + sg*gx + cg*gy
        segs = self.world.segments.copy()
        a = np.stack([c * (segs[:, 0] - sx) - s * (segs[:, 1] - sy), s * (segs[:, 0] - sx) + c * (segs[:, 1] - sy)], 1)
        b = np.stack([c * (segs[:, 2] - sx) - s * (segs[:, 3] - sy), s * (segs[:, 2] - sx) + c * (segs[:, 3] - sy)], 1)
        d = []
        for k in range(0, len(px), 2000):
            P = np.stack([px[k:k + 2000], py[k:k + 2000]], 1)[:, None, :]
            e = (b - a)[None, :, :]
            u = np.clip(((P - a[None]) * e).sum(-1) / np.maximum((e * e).sum(-1), 1e-12), 0, 1)
            q = a[None] + u[..., None] * e
            d.append(np.linalg.norm(P - q, axis=-1).min(axis=1))
        d = np.concatenate(d) if d else np.array([])
        hz = self.world.keepout_segments[len(segs):]       # low boxes and drop edges
        ha = np.stack([c * (hz[:, 0] - sx) - s * (hz[:, 1] - sy), s * (hz[:, 0] - sx) + c * (hz[:, 1] - sy)], 1)
        hb = np.stack([c * (hz[:, 2] - sx) - s * (hz[:, 3] - sy), s * (hz[:, 2] - sx) + c * (hz[:, 3] - sy)], 1)
        self._png_inputs = (g, res, ox, oy, cg, sg, a, b, ha, hb)
        return {"coverage": observed / len(val) if len(val) else None,
                "coverage_observed_cells": observed, "coverage_reachable_cells": len(val),
                "mapped_free_m2": round(float(((g >= 0) & (g <= 25)).sum()) * res * res, 1),
                "true_free_m2": round(float(truth_free.sum()) * 0.0025, 1),
                "map_error_m": {"mean": round(float(d.mean()), 4), "p95": round(float(np.percentile(d, 95)), 4)}
                if len(d) else None}

    def save_png(self, path):
        if not hasattr(self, "_png_inputs"):
            return
        g, res, ox, oy, cg, sg, a, b, ha, hb = self._png_inputs
        scale = 2
        h, w = g.shape
        img = np.full((h, w, 3), 40, np.uint8)
        img[(g >= 0) & (g <= 25)] = (235, 235, 235)
        img[g >= 65] = (20, 20, 20)
        img[(g > 25) & (g < 65)] = (150, 150, 150)
        img = img[::-1].repeat(scale, 0).repeat(scale, 1)    # grid row 0 is the bottom (y up)

        def px(x, y):
            dx, dy = x - ox, y - oy
            return int((cg*dx + sg*dy) / res * scale), int((h - (-sg*dx + cg*dy) / res) * scale)

        def line(p, q, color):
            (x0, y0), (x1, y1) = px(*p), px(*q)
            n = max(abs(x1 - x0), abs(y1 - y0), 1)
            xs = np.linspace(x0, x1, n + 1).astype(int)
            ys = np.linspace(y0, y1, n + 1).astype(int)
            ok = (xs >= 0) & (xs < img.shape[1]) & (ys >= 0) & (ys < img.shape[0])
            img[ys[ok], xs[ok]] = color
        for p, q in zip(a, b):
            line(p, q, (230, 120, 30))                       # true walls, orange
        for p, q in zip(ha, hb):
            line(p, q, (220, 30, 160))                       # low boxes and drop edges, magenta
        sx, sy, syaw = self.world.start
        c, s = math.cos(syaw), math.sin(syaw)
        for x, y, length, width, yaw, _, _ in self.world.ramps:
            corners = box_corners(c*(x-sx) + s*(y-sy), -s*(x-sx) + c*(y-sy), length, width, yaw-syaw)
            for p, q in zip(corners, corners[1:] + corners[:1]):
                line(p, q, (130, 90, 30))
        tr = [s[1] for s in self.samples]
        sl = [s[3] for s in self.samples if s[3]]
        for p, q in zip(tr, tr[1:]):
            line(p[:2], q[:2], (40, 170, 60))                # truth track, green
        for p, q in zip(sl, sl[1:]):
            line(p[:2], q[:2], (40, 90, 230))                # SLAM estimate track, blue
        raw = b"".join(b"\x00" + row.tobytes() for row in img)

        def chunk(tag, data):
            c = struct.pack(">I", len(data)) + tag + data
            return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
        with open(path, "wb") as f:
            f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", img.shape[1], img.shape[0], 8, 2, 0, 0, 0))
                    + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", required=True,
                    choices=["explore", "patrol", "battery", "safety", "hazard", "flip", "flip_degraded", "goreturn",
                             "mapsave", "drop_explore", "rough_ramp"])
    ap.add_argument("--world")
    ap.add_argument("--out", default=os.path.expanduser("~/rover-capstone/logs/sim_results"))
    ap.add_argument("--timeout", type=float, default=1500.0)
    ap.add_argument("--name", default=None)
    ap.add_argument("--launch-log", type=Path, help="Report an incomplete Nav2 lifecycle stage on readiness timeout")
    args = ap.parse_args()
    args.world = args.world or {"drop_explore": "drop_edge", "rough_ramp": "rough_ramp"}.get(args.scenario, "lab")
    rclpy.init()
    r = Runner(args)
    name = args.name or f"{args.world}_{args.scenario}"
    os.makedirs(args.out, exist_ok=True)
    ok = False
    terminal_ns = 0
    startup_timeout = None
    measurement_start_ns = None
    try:
        if r.wait_ready():
            r.evidence.begin()
            measurement_start_ns = time.time_ns()
            r.t0 = time.monotonic()
            r.samples = []
            r.scoring_motion = True
            ok = getattr(r, "run_" + args.scenario)(args.timeout)
            terminal_ns = r.get_clock().now().nanoseconds
            r.scoring_motion = False
        else:
            stage = None
            if args.launch_log is not None:
                try:
                    with args.launch_log.open(encoding="utf-8", errors="replace") as log:
                        stage = lifecycle_startup_stage(log)
                except OSError:
                    pass
            startup_timeout = "stack did not become ready before the mission"
            if r.startup_blockers:
                startup_timeout += " (missing: " + ", ".join(r.startup_blockers) + ")"
            if stage:
                startup_timeout += f" (Nav2 lifecycle stage: {stage})"
            r.note(startup_timeout)
        r.spin_for(2.0)
    finally:
        measurement_end_ns = time.time_ns()
        # Freeze freshness at the end of the measurement window. Comparing
        # the complete SLAM grid to truth can take longer than a pose period.
        endpoint_time = time.monotonic()
        metrics = r.metrics(endpoint_time)
        if args.scenario == "explore":
            ok = r.grade_exploration(metrics, endpoint_time)
        if "no_contact" in r.checks:
            r.checks["no_contact"] = r.evidence.no_contact(endpoint_time, through_ns=terminal_ns)
            ok = bool(ok) and r.checks["no_contact"] is True
        if "no_low_or_drop_contact" in r.checks:
            kinds = r.sim.get("contact_kinds", {})
            if kinds.get("low") or kinds.get("drop"):
                r.checks["no_low_or_drop_contact"] = False
            elif (r.evidence.contacts_stamp >= terminal_ns and endpoint_time < r.evidence.contacts_until
                  and not r.evidence.contact_gaps):
                r.checks["no_low_or_drop_contact"] = True
        if "only_drop_contact" in r.checks:
            r.checks["only_drop_contact"] = r.only_drop_contact(endpoint_time, through_ns=terminal_ns)
            ok = bool(ok) and r.checks["only_drop_contact"] is True
        missing = sorted(r.evidence.gaps)
        if not r.evidence.recording:
            missing.append("stack or independent observations unavailable at start")
        result = {"scenario": args.scenario, "world": args.world, "success": bool(ok) and not missing,
                  "last_mission_state": r.mission.get("state"),
                  "measurement_start_ns": measurement_start_ns, "measurement_end_ns": measurement_end_ns,
                  "evaluation": "inconclusive" if missing else ("passed" if ok else "failed"),
                  "evidence_gaps": missing,
                  "contact_delivery": dict(r.evidence.contact_delivery),
                  "truth_delivery": {"issues": dict(r.evidence.truth_issues),
                                     "max_source_interval_s": round(r.evidence.max_truth_interval_s, 3)},
                  "checks": r.checks, "metrics": metrics, "mission_events": r.mission.get("events"),
                  "log": r.log, "finished": time.strftime("%Y-%m-%d %H:%M:%S"),
                  "source_sha": os.environ.get("SIM_SOURCE_SHA"), "cpus": os.environ.get("SIM_CPUS") or None}
        if startup_timeout is not None:
            result["startup_timeout"] = startup_timeout
        with open(os.path.join(args.out, name + ".json"), "w") as f:
            json.dump(result, f, indent=2)
        r.save_png(os.path.join(args.out, name + ".png"))
        summary = {"success": result["success"], "evaluation": result["evaluation"],
                   "checks": r.checks, "metrics": metrics}
        if startup_timeout is not None:
            summary["startup_timeout"] = startup_timeout
        print(json.dumps(summary, indent=2))
        r.destroy_node()
        rclpy.shutdown()
    return READINESS_TIMEOUT_EXIT if startup_timeout is not None else 0
