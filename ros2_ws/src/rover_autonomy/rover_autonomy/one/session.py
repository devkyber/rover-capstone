"""Scan-time state shared by ROS and offline recording replay."""
from math import hypot, isfinite

import numpy as np
from scipy.spatial import cKDTree
from rover_core.mission_command import normalize_mission_command

from ..flip_match import compose, inverse
from .drive import Twist
from .mapping import RES, ORIGIN, Scan, outside_body, rotate
from .pilot import Pilot
from .motion import Motion


class UprightScan(Scan):
    """The driver's relay has already handled the choice of face."""

    def __init__(self, msg, mount):
        r = np.asarray(msg.ranges, float)
        angles = msg.angle_min + np.arange(len(r)) * msg.angle_increment + mount[2]
        valid = (r >= msg.range_min) & (r <= msg.range_max)
        super().__init__(angles, np.where(valid, r, np.nan), min(8., msg.range_max))
        self.offset = mount[:2]

    def hits(self, inverted):
        points, hits = super().hits(False)
        return points + self.offset, hits

    def range_window(self, point, inverted=False):
        return super().range_window(np.asarray(point)-self.offset, False)


def occupancy(grid):
    region = grid.crop()
    ev = grid.evidence[region]
    values = np.where((ev >= 3) | grid.low[region], 100, np.where(ev < 0, 0, -1))
    # x-major cells are centred on multiples of RES. ROS uses lower-left corners.
    origin = tuple((axis.start - ORIGIN - .5) * RES for axis in region)
    return origin, np.ascontiguousarray(values.T, dtype=np.int8)


# Allow the 10 s side leg, 8 s straight staging and several replans.
BLOCKED_TIMEOUT = 25.
HARD_HOLDS = ("turn blocked", "waiting for D455 floor", "footprint")


class Session:
    def __init__(self, speed, deadline):
        self.pilot = Pilot(speed)
        self.deadline = deadline
        self.correction = None
        self.match_odom = None
        self.previous_scan = None
        self.stamp = -float("inf")
        self.paused = None
        self.reached = self.failed = 0
        self.detail = "waiting for scan and odometry"
        self.battery_rtb = False
        self.marks = {}
        self.motion = Motion()
        self.held_goal = None
        self.pending_until = None

    def fresh(self, now):
        return self.correction is not None and 0 <= now - self.stamp < self.deadline

    def request(self, message, drive_ready, now):
        # A command can arrive between two valid scans. Keep the intent
        # briefly in an established frame. No old velocity is reused.
        if self.pilot.mode == "explore":
            cmd = normalize_mission_command(message)
            if cmd and cmd["action"] == "explore":
                # Retransmission must not reset visits, entry observations
                # or the deadline for the first fresh scan.
                return drive_ready and self.correction is not None
        if not self.command(message, drive_ready and self.correction is not None):
            return False
        if self.pilot.mode in ("goto", "explore", "home") and not self.fresh(now):
            self.pending_until = now + 2.
            self.pilot.last = Twist()
            self.detail = "waiting for fresh scan and odometry"
        return True

    def expire_request(self, now):
        if self.pending_until is not None and now >= self.pending_until:
            self.command({"action": "cancel"}, False)
            self.pilot.mode = "failed"
            self.failed += 1
            self.detail = "no fresh scan and odometry within 2 s"

    def command(self, message, ready):
        cmd = normalize_mission_command(message)
        if not cmd:
            return False
        action = cmd["action"]
        p = self.pilot
        if action in ("cancel", "pause"):
            self.held_goal = None
            self.pending_until = None
            if action == "cancel":
                self.paused = None
            elif p.mode in ("goto", "explore", "home"):
                self.paused = (p.mode, p.goal)
            p.command("idle")
            p.last = Twist()
            self.detail = action
            return True
        if not ready:
            return False
        if action == "resume" and self.paused:
            action, goal = self.paused
        elif action in ("goto", "explore", "home"):
            goal = tuple(cmd[k] for k in ("x", "y", "yaw") if k in cmd)
        else:
            return False
        if action == "goto" and any(abs(v) >= (ORIGIN - 2)*RES for v in goal[:2]):
            return False
        self.paused = None
        self.battery_rtb = False
        self.pending_until = None
        self.held_goal = None
        p.command(action, goal)
        self.detail = action
        return True

    def goal_blocked(self, stamp, odom, v):
        """Bound a stationary guarded goal, including retries with changing blockers."""
        p = self.pilot
        if self.held_goal is not None:
            mode, _, origin = self.held_goal
            # A scan match can change the map pose while parked. Count measured
            # translation or rotation, including a detour away from the target.
            delta = compose(inverse(origin), odom)
            if mode != p.mode or hypot(*delta[:2]) >= RES or abs(delta[2]) >= .08:
                self.held_goal = None
        # Evaluate after the pilot has tried recovery. A newly available motion
        # gets priority, but issuing a command alone doesn't prove progress.
        if p.mode not in ("home", "goto") or v != Twist() or p.reason not in HARD_HOLDS:
            return False
        if self.held_goal is None:
            self.held_goal = p.mode, stamp, tuple(odom)
        return stamp - self.held_goal[1] >= BLOCKED_TIMEOUT

    def scan_supports_prior(self, stamp, predicted, scan):
        """Check a discontinuous translation against two adjacent live scans."""
        dt = stamp - self.stamp
        if self.previous_scan is None or not 0 < dt < self.deadline:
            return False
        delta = compose(inverse(self.pilot.pose), predicted)
        if hypot(*delta[:2]) <= self.pilot.max_speed*dt + RES/2:
            return False

        def points(frame):
            rays, valid = frame.hits(False)
            return rays[valid & outside_body(rays, self.pilot.front)]

        previous, current = points(self.previous_scan), points(scan)[::3]
        if min(len(previous), len(current)) < 50:
            return False
        tree = cKDTree(previous)

        def discrepancy(xy):
            distances, _ = tree.query(xy, distance_upper_bound=.16)
            return np.minimum(distances, .16).mean()

        fixed = discrepancy(current)
        projected = discrepancy(rotate(current, delta[2]) + delta[:2])
        return fixed < RES and projected > fixed + .01

    def step(self, now, stamp, odom, scan):
        self.expire_request(now)
        if (not 0 <= now - stamp < self.deadline or stamp <= self.stamp
                or not all(map(isfinite, odom))):
            return Twist()
        p = self.pilot
        correction = self.correction or inverse(odom)
        pose = compose(correction, odom)
        if self.correction is not None and self.scan_supports_prior(stamp, pose, scan):
            # Seed the scan fit from the last observed pose. Do not change
            # odometry, rebase HOME, or alter the drive's command deadline.
            pose = tuple(p.pose)
        if max(map(abs, pose[:2])) >= (ORIGIN - 2)*RES:
            self.command({"action": "cancel"}, False)
            self.detail = "outside session map"
            return Twist()
        # Reproject through odom for local guards. Supply the source identity
        # separately so map correction cannot drag old cells across a doorway.
        depth = {key: rotate(points - odom[:2], -odom[2])
                 for key, points in self.marks.items()}
        previous = p.mode
        p.delivery_ready = now - stamp < .2
        # Re-matching identical walls to quantized cells caused a 23 cm
        # random walk while parked in the hallway. Accumulate odometry
        # between matches. Keep obstacle updates and pursuit at scan rate.
        delta = compose(inverse(self.match_odom or odom), odom)
        moved = hypot(*delta[:2]) >= RES/2 or abs(delta[2]) >= .04
        match = moved and stamp >= p.next_map
        p.depth_motion = tuple(self.motion.local(stamp, odom))
        v = p.tick(stamp, pose, scan, depth=depth, odom_marks=self.marks, mounted=True, correct=match)
        if p.reason == "sensor":
            self.detail = "invalid scan"
            return Twist()
        self.stamp = stamp
        self.previous_scan = scan
        self.pending_until = None
        if match or self.match_odom is None:
            self.match_odom = tuple(odom)
        self.correction = compose(p.pose, inverse(odom))
        if previous != p.mode and p.mode == "done":
            self.reached += 1
            self.detail = "home reached" if previous == "home" else "goal reached"
            if self.battery_rtb:
                self.detail += " on low battery"
        elif previous != p.mode and p.mode == "failed":
            self.failed += 1
            self.detail = p.reason
        elif p.mode in ("explore", "goto", "home"):
            self.detail = p.reason
            if p.reason == "turn blocked" and p.front is not None and p.front.blocker is not None:
                source, (x, y) = p.front.blocker
                corner = ("front" if x >= 0 else "rear") + (" left" if y >= 0 else " right")
                self.detail += f" · {source} {corner} {hypot(x, y)*100:.0f} cm from center ({hypot(x, y)*1000:.0f} mm)"
                self.detail += f" [x {x*100:+.0f}, y {y*100:+.0f} cm]"
            if p.front is not None and p.reason in ("turn blocked", "waiting for D455 floor"):
                mark = p.front.recent_floor_mark(now)
                if mark is not None:
                    self.detail += f" · D455 marked cell [x {mark[0]*100:+.0f}, y {mark[1]*100:+.0f} cm]"
                elif p.reason == "waiting for D455 floor":
                    self.detail += " · insufficient fresh ground evidence"
            if self.goal_blocked(stamp, odom, v):
                self.detail = f"{p.mode.upper()} blocked · no motion for {BLOCKED_TIMEOUT:g} s · {self.detail}"
                self.held_goal = None
                self.failed += 1
                p.mode = "failed"
                p.route = p.route[:0]
                return p.output(Twist(), self.detail)
        elif self.detail.startswith("waiting"):
            self.detail = "ready"
        return v

    def status(self, now, drive, estop):
        p = self.pilot
        state = "PAUSED" if self.paused else "RETURN" if p.mode == "home" else p.mode.upper()
        target = p.goal
        if p.mode == "explore" and len(p.route):
            target = p.route[-1]
        return dict(state=state, detail=self.detail, goal=list(target[:2]) if target is not None else None,
                    pose=p.pose.tolist() if self.correction else None,
                    home=list(p.home) if self.correction else None, nav_ready=self.fresh(now),
                    drive_ready=drive, estop=estop, reached=self.reached, failed=self.failed,
                    battery_rtb=self.battery_rtb,
                    free_m2=float(np.count_nonzero(p.grid.evidence[p.grid.crop()] < 0)*RES**2),
                    events=[], frontiers=[], waypoints=[], blacklist=[], goal_settling=False)
