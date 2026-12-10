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
  flip      the chassis turns over on the way to a goal and again on the way
            home: the flip must be detected and both goals still reached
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
import json
import math
import os
import struct
import time
import zlib

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_interfaces.msg import FlipState

from .trial_evidence import TrialEvidence
from .world import World

PATROL = {   # start-frame waypoints per world (start pose at the origin, x ahead)
    "warehouse": [[6.6, 1.25], [13.2, 2.55], [13.2, 5.1], [2.0, 5.1]],
    "lab": [[2.0, 3.0], [8.5, 2.6], [7.0, 5.0], [0.5, 4.5]],
}
SAFETY_GOAL = {"warehouse": [11.0, 0.0], "lab": [5.5, 1.8]}
HAZARD_GOAL = {"hazards": [7.5, 0.0]}
FLIP_GOAL = {"lab": [5.5, 1.8], "warehouse": [11.0, 0.0]}
GORETURN_GOAL = {"lab": [7.0, 4.0, math.pi / 2], "warehouse": [12.0, 3.8, math.pi]}   # x, y, yaw
ARRIVE_M, ARRIVE_DEG = 0.15, 10.0       # docs/14 acceptance


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _stats(v):
    if not v:
        return None
    a = np.asarray(v)
    return {"mean": round(float(a.mean()), 4), "p95": round(float(np.percentile(a, 95)), 4),
            "max": round(float(a.max()), 4), "final": round(float(a[-1]), 4)}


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
        self.create_subscription(FlipState, "/rover/flip_state", self._on_flip_state, 10)
        self.flip_state = None
        self.create_subscription(String, "/rover/mission_status", self._on_mission, 10)
        self.create_subscription(String, "/sim/status", self._on_sim, 10)
        self.create_subscription(Odometry, "/sim/ground_truth", self._on_truth, 10)
        self.create_subscription(Odometry, "/odometry/local", self._on_odom, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        self.mission = {}
        self.sim = {}
        self.evidence = TrialEvidence()
        self.truth = None
        self.truth_twist = (0.0, 0.0, 0.0)
        self.odom = None
        self.map = None
        self.samples = []          # (t, truth, odom, slam)
        self.checks = {}
        self.log = []
        self.t0 = time.monotonic()

    # ── inputs ────────────────────────────────────────────────────────
    def _on_mission(self, m):
        self.mission = json.loads(m.data)

    def _on_flip_state(self, m):
        self.flip_state = ["UPRIGHT", "INVERTED", "ON_SIDE", "TRANSITION"][min(m.state, 3)]

    def _on_sim(self, m):
        try:
            status = json.loads(m.data)
        except (ValueError, TypeError):
            status = {}
        self.sim = status if isinstance(status, dict) and status.get("world") == self.args.world else {}
        self.evidence.observe_contacts(self.sim, self.get_clock().now().nanoseconds, time.monotonic())

    def _on_truth(self, m):
        p = m.pose.pose
        pose = (p.position.x, p.position.y, _yaw(p.orientation))
        stamp = m.header.stamp
        self.evidence.observe_pose(pose, stamp.sec * 1_000_000_000 + stamp.nanosec,
                                   self.get_clock().now().nanoseconds, time.monotonic())
        self.truth = self.evidence.truth
        t = m.twist.twist
        self.truth_twist = (t.linear.x, t.linear.y, t.angular.z)

    def _on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, _yaw(p.orientation))

    def _on_map(self, m):
        self.map = m

    # ── helpers ───────────────────────────────────────────────────────
    def note(self, text):
        line = f"{time.monotonic() - self.t0:7.1f} s  {text}"
        self.log.append(line)
        print(line, flush=True)

    def slam_pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_link", Time(), timeout=Duration(seconds=0.0))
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
        self.pub_cmd.publish(String(data=json.dumps(cmd)))
        self.note(f"command {cmd}")

    def wait_ready(self):
        self.note("waiting for drive, navigation, independent truth and the contact counter")
        stable_since = None

        def ready():
            nonlocal stable_since
            now = time.monotonic()
            if (self.mission.get("nav_ready") and self.mission.get("drive_ready") and self.map is not None
                    and self.mission.get("home") is not None and self.evidence.ready(now)):
                if stable_since is None:
                    stable_since = now
                return now - stable_since >= 2.0
            stable_since = None
            return False

        return self.spin_for(120, ready)

    def state(self):
        return self.mission.get("state")

    def speed(self):
        return math.hypot(self.truth_twist[0], self.truth_twist[1])

    # ── scenarios ─────────────────────────────────────────────────────
    def run_explore(self, timeout):
        self.command(action="explore")
        self.spin_for(5)
        self.spin_for(timeout, lambda: self.state() in ("DONE", "FAILED"))
        done = self.state() == "DONE"
        self.checks["explore_completed"] = done and "home reached" in self.mission.get("detail", "")
        self.note(f"explore finished: {self.mission.get('detail')}")
        return done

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
        rtb = self.spin_for(timeout, lambda: self.mission.get("battery_rtb"))
        self.note(f"battery return triggered: {rtb}, detail: {self.mission.get('detail')}")
        self.spin_for(timeout, lambda: self.state() in ("DONE", "FAILED"))
        home = self.state() == "DONE"
        self.checks["battery_return_triggered"] = rtb
        self.checks["battery_home_reached"] = home and "low battery" in self.mission.get("detail", "")
        return rtb and home

    def run_safety(self, timeout):
        gx, gy = SAFETY_GOAL[self.args.world]
        self.command(action="goto", x=gx, y=gy)
        self.spin_for(5)
        self.spin_for(60, lambda: self.speed() > 0.08)
        self.note(f"moving at {self.speed():.3f} m/s; E-STOP")
        v0, p0 = self.speed(), self.truth
        self.pub_estop.publish(Bool(data=True))
        t_stop = time.monotonic()
        stopped = self.spin_for(2.0, lambda: self.speed() < 0.005)
        stop_time = time.monotonic() - t_stop
        self.checks["estop_speed_mps"] = round(v0, 3)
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
        return arrived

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
            return active_seen and state in ("FAILED", "PAUSED")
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
        kinds = self.sim.get("contact_kinds")
        self.checks["no_low_or_drop_contact"] = (not kinds.get("low") and not kinds.get("drop")
                                                  if isinstance(kinds, dict) else None)
        self.checks["no_contact"] = self.evidence.no_contact(time.monotonic())
        return there and back and self.checks["no_contact"]

    def _flip_and_watch(self, label):
        self.spin_for(60, lambda: self.speed() > 0.05)
        self.note(f"{label}: flipping the chassis")
        self.pub_flip.publish(Empty())
        seen = set()
        self.spin_for(8.0, lambda: seen.add(self.flip_state) or False)
        return seen

    def run_flip(self, timeout):
        gx, gy = FLIP_GOAL[self.args.world]
        self.command(action="goto", x=gx, y=gy)
        self.spin_for(3)
        seen = self._flip_and_watch("on the way out")
        self.checks["flip_detected_inverted"] = "INVERTED" in seen
        self.note(f"flip states seen: {sorted(s for s in seen if s)}")
        self.spin_for(timeout / 2, lambda: self.state() in ("DONE", "FAILED"))
        there = self.state() == "DONE"
        self.checks["goal_reached_inverted"] = there and bool(self.sim.get("inverted"))
        self.checks["goal_error_m"] = self.arrival(gx, gy, 0.0)[0]
        self.command(action="home")
        self.spin_for(3)
        seen = self._flip_and_watch("on the way home")
        self.checks["flip_back_detected_upright"] = "UPRIGHT" in seen
        self.spin_for(timeout / 2, lambda: self.state() in ("DONE", "FAILED"))
        back = self.state() == "DONE"
        self.checks["home_reached_upright"] = back and not self.sim.get("inverted")
        self.checks["no_contact"] = self.evidence.no_contact(time.monotonic())
        return all(self.checks[k] for k in ("flip_detected_inverted", "goal_reached_inverted",
                                            "flip_back_detected_upright", "home_reached_upright", "no_contact"))

    def run_mapsave(self, timeout):
        if not self.run_explore(timeout):
            return False
        self.command(action="save_map", name=self.args.world)
        saved = self.spin_for(30, lambda: self.mission.get("map_saved"))
        self.checks["map_saved"] = bool(saved)
        return bool(saved)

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
        self.checks["no_contact"] = self.evidence.no_contact(time.monotonic())
        return self.checks["within_docs14"] and self.checks["no_contact"]

    # ── metrics ───────────────────────────────────────────────────────
    def metrics(self):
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
               "min_clearance_m": self.sim.get("min_clearance"),
               "distance_m": self.sim.get("distance"),
               "goals_reached": self.mission.get("reached"), "goals_failed": self.mission.get("failed"),
               "duration_s": round(time.monotonic() - self.t0, 1)}
        out.update(self.map_metrics())
        if self.truth and time.monotonic() < self.evidence.truth_until:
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
        ix = ((mx - ox) / res).astype(int)
        iy = ((my - oy) / res).astype(int)
        inside = (ix >= 0) & (ix < g.shape[1]) & (iy >= 0) & (iy < g.shape[0])
        val = np.full(len(ix), -1)
        val[inside] = g[iy[inside], ix[inside]]
        coverage = float(((val >= 0) & (val <= 25)).mean()) if len(val) else 0.0
        # Occupied map cells -> distance to the true static walls (start frame).
        oy_, ox_ = np.nonzero(g >= 65)
        px = ox + (ox_ + 0.5) * res
        py = oy + (oy_ + 0.5) * res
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
        self._png_inputs = (g, res, ox, oy, a, b, ha, hb)
        return {"coverage": round(coverage, 3),
                "mapped_free_m2": round(float(((g >= 0) & (g <= 25)).sum()) * res * res, 1),
                "true_free_m2": round(float(truth_free.sum()) * 0.0025, 1),
                "map_error_m": {"mean": round(float(d.mean()), 4), "p95": round(float(np.percentile(d, 95)), 4)}
                if len(d) else None}

    def save_png(self, path):
        if not hasattr(self, "_png_inputs"):
            return
        g, res, ox, oy, a, b, ha, hb = self._png_inputs
        scale = 2
        h, w = g.shape
        img = np.full((h, w, 3), 40, np.uint8)
        img[(g >= 0) & (g <= 25)] = (235, 235, 235)
        img[g >= 65] = (20, 20, 20)
        img[(g > 25) & (g < 65)] = (150, 150, 150)
        img = img[::-1].repeat(scale, 0).repeat(scale, 1)    # grid row 0 is the bottom (y up)

        def px(x, y):
            return int((x - ox) / res * scale), int((h - (y - oy) / res) * scale)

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
                    choices=["explore", "patrol", "battery", "safety", "hazard", "flip", "goreturn",
                             "mapsave"])
    ap.add_argument("--world", default="lab")
    ap.add_argument("--out", default=os.path.expanduser("~/rover-capstone/logs/sim_results"))
    ap.add_argument("--timeout", type=float, default=1500.0)
    ap.add_argument("--name", default=None)
    args = ap.parse_args()
    rclpy.init()
    r = Runner(args)
    name = args.name or f"{args.world}_{args.scenario}"
    os.makedirs(args.out, exist_ok=True)
    ok = False
    try:
        if r.wait_ready():
            r.evidence.begin()
            r.t0 = time.monotonic()
            r.samples = []
            ok = getattr(r, "run_" + args.scenario)(args.timeout)
        else:
            r.note("stack did not become ready")
        r.spin_for(2.0)
    finally:
        if "no_contact" in r.checks:
            r.checks["no_contact"] = r.evidence.no_contact(time.monotonic())
            ok = bool(ok) and r.checks["no_contact"] is True
        missing = sorted(r.evidence.gaps)
        if not r.evidence.recording:
            missing.append("stack or independent observations unavailable at start")
        result = {"scenario": args.scenario, "world": args.world, "success": bool(ok) and not missing,
                  "evaluation": "inconclusive" if missing else ("passed" if ok else "failed"),
                  "evidence_gaps": missing,
                  "checks": r.checks, "metrics": r.metrics(), "mission_events": r.mission.get("events"),
                  "log": r.log, "finished": time.strftime("%Y-%m-%d %H:%M:%S"),
                  "source_sha": os.environ.get("SIM_SOURCE_SHA"), "cpus": os.environ.get("SIM_CPUS") or None}
        with open(os.path.join(args.out, name + ".json"), "w") as f:
            json.dump(result, f, indent=2)
        r.save_png(os.path.join(args.out, name + ".png"))
        print(json.dumps({"success": result["success"], "evaluation": result["evaluation"],
                          "checks": r.checks, "metrics": result["metrics"]}, indent=2))
        r.destroy_node()
        rclpy.shutdown()
