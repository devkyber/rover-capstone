"""Keep a mission going through drive, navigation, or mission-node outages.

* A scan or map TF gap can leave Nav2 recovering from an unavailable pose.
  `NavigationRecovery` checks for fresh scans and stable localization so
  the mission can reissue the same leg once they return.

* The drive reports not ready for a moment (a bus error, a steering feedback
  fault, a late 5 Hz status). The mission pauses, and drive_node brings the
  wheels back by itself, but the mission used to wait for the operator's
  RESUME. With the Station out of Wi-Fi range that RESUME never comes.
  `AutoResume` resumes such a pause once the drive has been ready for
  `hold_s`. A pause that an E-STOP or the operator caused (or that saw an
  E-STOP while it lasted) still needs RESUME, and after `max_count`
  automatic resumes within `window_s` the next drive pause stays manual too,
  so a drive that keeps failing is left to the operator.

* The mission node crashes and the launch respawns it. The new process would
  take its current pose as home and sit IDLE. The mission writes a small
  checkpoint (`snapshot`/`save`) whenever it changes; a restarted node with
  the same `launch_id` reads it (`load`) and continues: home, the mission and
  its progress, the frontier blacklist and the counters. An active mission
  comes back paused by the drive, so it resumes through `AutoResume` only
  once the drive reports ready. A checkpoint from another launch (the map
  frame starts again with a new SLAM session), a different format, or older
  than `max_age_s` is ignored.

* A failed manoeuvre is not repeated the same way from the same place.
  `ManoeuvreMemory` keeps where each one failed, and allows it again only
  after the rover has moved or turned (new pose evidence) or the caller's
  clearance evidence has changed. `RetraceAlternatives` uses it for the
  breadcrumb return: after the driven path fails it tries leaving the blocked
  start sideways (`offset_path`), backing off first (`back_off_path`) or
  joining an older breadcrumb, before the return is given up.

Nothing here commands the wheels; the drive's own timeouts and the collision
monitor stay in force.
"""

import json
import math
from math import atan2, cos, sin
import os
import tempfile
import time

from .localization_health import HealthLimits

VERSION = 1


def drive_reports_battery_critical(data):
    """True when the drive has cut autonomy off on a critical battery."""
    try:
        status = json.loads(data)
    except (TypeError, ValueError):
        return False
    return isinstance(status, dict) and status.get("battery_critical") is True


def drive_reports_estop(data):
    """True when the drive's status says its E-STOP is engaged."""
    try:
        status = json.loads(data)
    except (TypeError, ValueError):
        return False
    return isinstance(status, dict) and status.get("estop") is True


def drive_reports_wheel_motion(data):
    """Successful wheel writes report whether the driven trail can advance."""
    try:
        status = json.loads(data)
    except (TypeError, ValueError):
        return None
    write = status.get("wheel_write") if isinstance(status, dict) else None
    moving = write.get("moving") if isinstance(write, dict) else None
    return moving if isinstance(moving, bool) else None


class AutoResume:
    def __init__(self, hold_s=3.0, max_count=5, window_s=600.0):
        self.hold_s, self.max_count, self.window_s = float(hold_s), int(max_count), float(window_s)
        self.cause = None           # "drive", "estop", "operator" or None
        self.ready_since = None
        self.history = []           # monotonic times of automatic resumes

    def paused(self, cause, now=None):
        now = time.monotonic() if now is None else now
        self.history = [t for t in self.history if now - t < self.window_s]
        if cause == "drive" and (self.hold_s <= 0 or len(self.history) >= self.max_count):
            cause = "drive_manual"
        self.cause, self.ready_since = cause, None

    def clear(self):
        self.cause, self.ready_since = None, None

    def due(self, now, drive_ok, estop):
        """True once a drive-only pause has seen a ready drive for hold_s."""
        if self.cause != "drive":
            return False
        if estop:
            self.cause, self.ready_since = "estop", None
            return False
        if not drive_ok:
            self.ready_since = None
            return False
        if self.ready_since is None:
            self.ready_since = now
        return now - self.ready_since >= self.hold_s

    def resumed(self, now):
        self.history.append(now)
        self.clear()


def snapshot(launch_id, state, paused_from, pause_cause, mission, home, battery_rtb,
             goals_reached, goals_failed, blacklist, elapsed_s, now_mono):
    """A JSON-safe record of what a restarted mission node needs."""
    return {
        "version": VERSION, "launch_id": launch_id, "wall": time.time(),
        "state": state, "paused_from": paused_from, "pause_cause": pause_cause,
        "mission": mission, "home": list(home) if home else None,
        "battery_rtb": bool(battery_rtb), "reached": int(goals_reached), "failed": int(goals_failed),
        "blacklist": [[float(b[0]), float(b[1]), max(0.0, float(b[2]) - now_mono), int(b[3])]
                      for b in blacklist],
        "elapsed_s": elapsed_s,
    }


def same_content(a, b):
    """Snapshots equal apart from the clock: write time, elapsed time, blacklist time left."""
    if a is None or b is None:
        return False

    def key(r):
        rest = {k: v for k, v in r.items() if k not in ("wall", "elapsed_s", "blacklist")}
        return rest, [(b[0], b[1], b[3]) for b in r.get("blacklist", [])]
    return key(a) == key(b)


def save(path, record):
    """Write atomically: a crash mid-write leaves the previous checkpoint."""
    folder = os.path.dirname(path) or "."
    os.makedirs(folder, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=folder, prefix=".mission-", suffix=".tmp")
    try:
        with os.fdopen(fd, "w") as f:
            json.dump(record, f)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def load(path, launch_id, max_age_s=600.0, now_wall=None):
    """The checkpoint if it belongs to this launch and is recent, else None."""
    if not launch_id:
        return None
    try:
        with open(path) as f:
            record = json.load(f)
    except (OSError, ValueError):
        return None
    now_wall = time.time() if now_wall is None else now_wall
    if (not isinstance(record, dict) or record.get("version") != VERSION
            or record.get("launch_id") != launch_id):
        return None
    wall = record.get("wall")
    if not isinstance(wall, (int, float)) or not 0 <= now_wall - wall <= max_age_s:
        return None
    return record


class GoalRetry:
    """Back off after Nav2 goals that fail within seconds of being sent.

    A goal that Nav2 aborts almost at once was not really tried: the usual
    cause is a Nav2 server restarting (the lifecycle manager brings the stack
    back 2-20 s after a respawn), not the destination. Without a back-off the
    mission used its three tries within a second and gave up on home while
    Nav2 was still coming back. A quick failure (under `quick_s`) waits
    1, 2, 4 ... up to `max_backoff_s` before the next goal and is not counted
    as a try, until quick failures have gone on for `window_s`; from then on
    each one counts again, so a goal Nav2 can never accept still fails.
    """

    def __init__(self, quick_s=3.0, max_backoff_s=8.0, window_s=30.0):
        self.quick_s, self.max_backoff_s, self.window_s = quick_s, max_backoff_s, window_s
        self.reset()

    def reset(self):
        self.first_quick, self.backoff, self.not_before = None, 1.0, -float("inf")

    def ready(self, now):
        return now >= self.not_before

    def failed(self, sent_at, now):
        """Record a failed goal; True when it counts as a try."""
        if sent_at is None or now - sent_at >= self.quick_s:
            self.reset()
            return True
        if self.first_quick is None:
            self.first_quick = now
        self.not_before = now + self.backoff
        self.backoff = min(2 * self.backoff, self.max_backoff_s)
        return now - self.first_quick >= self.window_s


class NavigationRecovery:
    """Detect a scan/TF gap during a leg and confirm localization has returned."""

    max_age = 750_000_000  # ns, several D800 scans or a missed mission tick
    map_outage_age = round(HealthLimits().lost_age_s * 1e9)
    map_future = 500_000_000  # slam_toolbox publishes map TF ahead of scan time

    def __init__(self):
        self.scan_stamp = self.scan_resumed = None
        self.begin_leg()

    def begin_leg(self):
        self.seen_resume = self.scan_resumed
        self.reference = self.last_ready = None
        self.interrupted = False
        self.confirmed = False
        self.scan_before_gap = 0

    def scan(self, stamp):
        if stamp <= 0 or (self.scan_stamp is not None and stamp <= self.scan_stamp):
            return
        if self.scan_stamp is not None and stamp - self.scan_stamp > self.max_age:
            self.scan_resumed = stamp
        self.scan_stamp = stamp

    @staticmethod
    def consistent(a, b):
        return (math.dist(a[:2], b[:2]) <= 0.5
                and abs(math.remainder(a[2] - b[2], math.tau)) <= math.radians(30))

    def update(self, now, pose_stamp, map_stamp, correction):
        """True after two advancing, consistent scan and TF observations."""
        if self.scan_stamp is None:
            return False
        fresh_scan = 0 <= now - self.scan_stamp <= self.max_age
        valid_map = (map_stamp is not None and correction is not None
                     and all(math.isfinite(v) for v in correction))
        map_age = now - map_stamp if valid_map else math.inf
        fresh_pose = pose_stamp is not None and 0 <= now - pose_stamp <= self.max_age
        healthy = fresh_scan and fresh_pose and -self.map_future <= map_age <= self.max_age
        # Under CPU load slam_toolbox can publish map TF at about 1 Hz. A map
        # edge up to the outage age, with fresh scans and odometry, still
        # supports the leg; TF2 can limit the composed pose to that edge.
        lagging = (fresh_scan and self.max_age < map_age < self.map_outage_age
                   and (fresh_pose or pose_stamp == map_stamp))
        if not self.interrupted:
            if self.scan_resumed == self.seen_resume:
                if healthy:
                    self.reference = correction
                    return False
                # TF2's latest common time can make the composed base pose
                # as old as the map edge. A separately stale pose gets no grace.
                if lagging and self.reference is not None and self.consistent(self.reference, correction):
                    return False
            self.interrupted = True
            if self.scan_resumed == self.seen_resume:
                self.scan_before_gap = self.scan_stamp
        if self.scan_resumed != self.seen_resume:
            self.seen_resume = self.scan_resumed
            self.scan_before_gap = self.scan_resumed - 1
            self.last_ready, self.confirmed = None, False

        # After a gap, the same lagging support confirms recovery once two
        # advancing observations agree with each other and the pre-gap map.
        if (not (healthy or lagging) or min(self.scan_stamp, pose_stamp, map_stamp) <= self.scan_before_gap
                or (self.reference is not None and not self.consistent(self.reference, correction))):
            self.last_ready, self.confirmed = None, False
            return False
        stamps = self.scan_stamp, pose_stamp, map_stamp
        if self.last_ready is None or not self.consistent(self.last_ready[1], correction):
            self.last_ready = stamps, correction
            self.confirmed = False
        elif all(new > old for new, old in zip(stamps, self.last_ready[0])):
            self.confirmed = True
        return self.confirmed

    def confirm_flip_reference(self, correction):
        """Use the independently matched landing as the outage reference."""
        self.reference = correction
        self.last_ready, self.confirmed = None, False


class ManoeuvreMemory:
    """Where each manoeuvre failed; repeat one only on new pose or clearance evidence."""

    def __init__(self, moved_m=0.10, turned_rad=math.radians(15)):
        self.moved_m, self.turned_rad = moved_m, turned_rad
        self.failures = {}

    def failed(self, key, pose, clearance=None):
        self.failures[key] = (tuple(pose), clearance)

    def allowed(self, key, pose, clearance=None):
        if key not in self.failures:
            return True
        where, seen = self.failures[key]
        if clearance != seen:
            return True
        turned = (len(pose) > 2 and len(where) > 2
                  and abs(math.remainder(pose[2] - where[2], math.tau)) >= self.turned_rad)
        return math.dist(pose[:2], where[:2]) >= self.moved_m or turned


RETRACE_OFFSET_M = 0.30   # sideways step off a blocked breadcrumb start
RETRACE_BLEND_M = 1.0     # path length over which the step rejoins the driven path
RETRACE_BACK_OFF_M = 0.30


def offset_path(path, offset_m, blend_m=RETRACE_BLEND_M):
    """Shift the start of a path sideways (+ left of travel), tapering back onto it."""
    out, travelled = [], 0.
    for i, (x, y, yaw) in enumerate(path):
        if i:
            travelled += math.dist(path[i - 1][:2], (x, y))
        k = offset_m * max(0., 1. - travelled / blend_m)
        out.append((x - k * sin(yaw), y + k * cos(yaw), yaw))
    return out


def back_off_path(path, pose, back_m=RETRACE_BACK_OFF_M):
    """Back away from the start of the path, against its first direction, then follow it."""
    if len(path) > 1:
        yaw = atan2(path[1][1] - path[0][1], path[1][0] - path[0][0])
    else:
        yaw = path[0][2]
    return [(pose[0] - back_m * cos(yaw), pose[1] - back_m * sin(yaw), yaw), *path]


class RetraceAlternatives:
    """Pick the next way to follow the breadcrumbs home after a failed attempt.

    The driven path comes first. After a failure, the same variant is not
    tried again until the rover has moved or turned away from where it
    failed; the next untried one is used at once. The return is given up
    only when no variant is left at this pose or after `max_attempts`.
    """

    variants = ("driven", "left", "right", "back_off", "older")

    def __init__(self, max_attempts=10):
        self.max_attempts = max_attempts
        self.memory = ManoeuvreMemory()
        self.attempts = 0
        self.current = None

    def snapshot(self):
        return {"attempts": self.attempts,
                "failures": {key: [list(pose), evidence] for key, (pose, evidence) in self.memory.failures.items()}}

    def restore(self, record):
        self.attempts = int(record.get("attempts", 0))
        self.memory.failures = {key: (tuple(pose), evidence)
                                for key, (pose, evidence) in record.get("failures", {}).items()}
        self.current = None  # the old action is cancelled before a fresh dispatch

    def next(self, pose, has_older):
        if self.attempts >= self.max_attempts or pose is None:
            return None if self.attempts >= self.max_attempts else self.variants[0]
        for variant in self.variants:
            if variant == "older" and not has_older:
                continue
            if self.memory.allowed(variant, pose):
                return variant
        return None

    def started(self, variant):
        self.current = variant

    def failed(self, pose):
        self.attempts += 1
        if self.current is not None and pose is not None:
            self.memory.failed(self.current, pose)
        self.current = None

    @staticmethod
    def path(variant, driven, older, pose):
        if variant == "left":
            return offset_path(driven, RETRACE_OFFSET_M)
        if variant == "right":
            return offset_path(driven, -RETRACE_OFFSET_M)
        if variant == "back_off":
            return back_off_path(driven, pose)
        if variant == "older":
            return list(older)
        return list(driven)
