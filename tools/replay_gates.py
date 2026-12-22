# /// script
# requires-python = ">=3.11"
# dependencies = ["mcap", "mcap-ros2-support", "numpy"]
# ///
"""Regression gates from recorded vehicle runs.

    uv run --with mcap --with mcap-ros2-support --with numpy \
        python tools/replay_gates.py logs/vehicle_runs --output gates/

Each run folder gets the common stop-time and arrival metrics. Named cases
add shoe or flip metrics. The tool writes one JSON per run, gates.json and
summary.md (one table, one row per run, then the gate verdicts). Partial
bags contribute their readable prefix. Shoe positions are operator-reported
labels, not surveyed; see docs/07_data_and_logging.md#regression-gates.
"""

import argparse
from bisect import bisect_right
from collections import defaultdict, deque
from fnmatch import fnmatch
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np

if __package__:
    from . import latency_budget, run_report, score_run
else:
    import latency_budget
    import run_report
    import score_run

ACTIVE = score_run.ACTIVE
MISSION = score_run.MISSION
DRIVE = score_run.DRIVE
ODOM = score_run.ODOM
TF = "/tf"
PLAN = "/plan"
FOOTPRINT = "/local_costmap/published_footprint"
FLIP = "/rover/flip_state"
WHEELS = "/rover/wheel_states"
MARKS = ("/depth/low_marks", "/depth/obstacles", "/depth/objects")
TOPICS = {MISSION, DRIVE, ODOM, TF, PLAN, FOOTPRINT, FLIP, WHEELS, *MARKS}

# Bars. The map -> odom rate reuses the live latency budget's sensor floor.
MAP_ODOM_MIN_HZ = latency_budget.SENSOR_HZ
ZERO_MAX = .10           # monitor-output zero share of goal commands
STOPPED_MAX = .20        # goal-active stopped share of odometry time
ARRIVE_RADIUS_M = .15    # "inside the goal" radius for the dithering metric
DITHER_MAX_S = 3.0       # allowed active time inside ARRIVE_RADIUS_M per goal
FLIP_MOTION_MAX_S = 10.0  # first wheel motion after the first post-flip goal
WHEEL_MOVING_MPS = score_run.LINEAR_STILL
MARK_MARGIN_M = .15      # label uncertainty added around the shoe for depth marks
TF_MATCH_S = .25         # nearest pose or transform for a stamped sample

# Shoe labels: center `ahead_m` along the line from the pose before the first
# active goal toward that goal, disc of `radius_m`. The operator placed the
# shoe about 1 m ahead of the front of the rover: 1 m + 0.26 m half footprint
# + ~0.1 m to the shoe's middle. The around-shoe run's persistent low-mark
# cluster at map (1.3-1.4, 0.0) agrees. The E2 run recorded no depth points.
CASES = (
    {"case": "shoe_over", "pattern": "*_E2_cap70_over_shoe", "kind": "shoe",
     "shoe": {"ahead_m": 1.35, "radius_m": .10},
     "note": "operator: drove over a ~10 cm shoe about 1 m ahead"},
    {"case": "shoe_around", "pattern": "*_E_around_shoe_spin", "kind": "shoe",
     "shoe": {"ahead_m": 1.35, "radius_m": .10},
     "note": "operator: went around the shoe"},
    {"case": "flip_retrace", "pattern": "*_G_flip_retrace_blocked", "kind": "flip",
     "note": "flipped in place, HOME by retrace with a blocked view"},
)
GATES = ((0, "never hit"), (1, "arrive"), (2, "return home"),
         (3, "explore + return"), (4, "flipped return"))


def finite(value):
    return value is not None and score_run.finite(value)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Planar pose a ∘ b, each (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def apply(pose, xy):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    xy = np.asarray(xy, dtype=float).reshape(-1, 2)
    return np.column_stack((pose[0] + c * xy[:, 0] - s * xy[:, 1], pose[1] + s * xy[:, 0] + c * xy[:, 1]))


class Series:
    """Sorted (t, value) rows with a nearest-sample lookup."""

    def __init__(self, rows=()):
        self.rows = sorted(rows, key=lambda row: row[0])
        self.stamps = [t for t, _ in self.rows]

    def nearest(self, t, tolerance=TF_MATCH_S):
        i = bisect_right(self.stamps, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(self.rows)),
                   key=lambda j: abs(self.stamps[j] - t), default=None)
        if best is None or abs(self.stamps[best] - t) > tolerance:
            return None
        return self.rows[best][1]

    def latest(self, t):
        i = bisect_right(self.stamps, t) - 1
        return self.rows[i][1] if i >= 0 else None


def cloud_xyz(msg):
    """FLOAT32 XYZ respecting endianness, organized-cloud row padding and NaNs."""
    fields = {f.name: f for f in msg.fields}
    if not all(k in fields and fields[k].datatype == 7 for k in "xyz") or msg.point_step <= 0:
        return None
    count = msg.width * msg.height
    if not count:
        return np.zeros((0, 3), np.float32)
    dtype = np.dtype({"names": list("xyz"), "formats": ["<f4" if not msg.is_bigendian else ">f4"] * 3,
                      "offsets": [fields[k].offset for k in "xyz"], "itemsize": msg.point_step})
    row_step = getattr(msg, "row_step", msg.width * msg.point_step)
    if row_step < msg.width * msg.point_step or len(msg.data) < (msg.height - 1) * row_step + msg.width * msg.point_step:
        raise ValueError("short PointCloud2 buffer or invalid row stride")
    points = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=bytes(msg.data),
                        strides=(row_step, msg.point_step))
    xyz = np.column_stack([points[k].astype(np.float32).ravel() for k in "xyz"])
    return xyz[np.isfinite(xyz).all(axis=1)]


def rigid_matrix(position, q):
    """Full 3D transform, including the inverted chassis and camera optical roll."""
    quat = np.array([q.x, q.y, q.z, q.w], float)
    norm = np.linalg.norm(quat)
    if not np.isfinite(quat).all() or norm < 1e-6:
        raise ValueError("invalid quaternion")
    x, y, z, w = quat / norm
    matrix = np.eye(4)
    matrix[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                      [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                      [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    matrix[:3, 3] = [position.x, position.y, position.z]
    if not np.isfinite(matrix).all():
        raise ValueError("invalid transform translation")
    return matrix


def transform_xyz(matrix, xyz):
    return np.asarray(xyz) @ matrix[:3, :3].T + matrix[:3, 3]


class FrameTree:
    """Recorded TF only; nearest dynamic samples expire instead of extrapolating."""

    def __init__(self):
        self.static = {}
        self.dynamic = defaultdict(list)
        self.series = {}

    def observe(self, msg, static=False):
        for tf in msg.transforms:
            key = (tf.header.frame_id.lstrip("/"), tf.child_frame_id.lstrip("/"))
            matrix = rigid_matrix(tf.transform.translation, tf.transform.rotation)
            if static:
                if key in self.static and not np.allclose(matrix, self.static[key], atol=1e-6):
                    raise ValueError(f"changing static TF: {key}")
                self.static[key] = matrix
            else:
                self.dynamic[key].append((run_report.header_stamp(tf.header) / 1e9, matrix))

    def sort(self):
        self.series = {key: Series(rows) for key, rows in self.dynamic.items()}

    def lookup(self, target, source, stamp, tolerance=TF_MATCH_S):
        target, source = target.lstrip("/"), source.lstrip("/")
        queue, visited = deque([(target, np.eye(4))]), {target}
        edges = dict(self.static)
        for key, rows in self.series.items():
            matrix = rows.nearest(stamp, tolerance)
            if matrix is not None:
                edges[key] = matrix
        while queue:
            frame, matrix = queue.popleft()
            if frame == source:
                return matrix
            for (a, b), tf in edges.items():
                if a == frame and b not in visited:
                    visited.add(b)
                    queue.append((b, matrix @ tf))
                elif b == frame and a not in visited:
                    visited.add(a)
                    queue.append((a, matrix @ np.linalg.inv(tf)))
        return None


class Streams:
    """The extra evidence the gates need beyond run_report."""

    def __init__(self):
        self.status = []        # (t, dict)
        self.plans = []         # (t, frame, stamp, Nx2)
        self.footprints = []    # (stamp, frame, Nx2)
        self.map_odom = []      # (stamp, pose)
        self.odom = []          # (stamp, pose, child frame)
        self.marks = {topic: [] for topic in MARKS}  # (t, stamp, frame, Nx3)
        self.flips = []         # (t, inverted, state)
        self.wheels = []        # (t, max |wheel rate| rad/s)
        self.wheel_radius = None
        self.decode_errors = 0

    def observe(self, topic, t, msg):
        stamp = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
        if topic == MISSION:
            data = json.loads(msg.data)
            if isinstance(data, dict) and isinstance(data.get("state"), str):
                self.status.append((t, data))
        elif topic == DRIVE:
            if self.wheel_radius is None:
                radius = json.loads(msg.data).get("wheel_radius")
                self.wheel_radius = radius if finite(radius) and radius > 0 else None
        elif topic == TF:
            for tf in msg.transforms:
                if (tf.header.frame_id.lstrip("/"), tf.child_frame_id.lstrip("/")) == ("map", "odom"):
                    tr = tf.transform
                    self.map_odom.append((stamp(tf.header), (tr.translation.x, tr.translation.y, yaw(tr.rotation))))
        elif topic == ODOM:
            p = msg.pose.pose
            self.odom.append((stamp(msg.header), (p.position.x, p.position.y, yaw(p.orientation)),
                              msg.child_frame_id.lstrip("/")))
        elif topic == PLAN:
            xy = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses], float).reshape(-1, 2)
            self.plans.append((t, msg.header.frame_id.lstrip("/"), stamp(msg.header), xy))
        elif topic == FOOTPRINT:
            xy = np.array([(p.x, p.y) for p in msg.polygon.points], float).reshape(-1, 2)
            if len(xy) >= 3:
                self.footprints.append((stamp(msg.header), msg.header.frame_id.lstrip("/"), xy))
        elif topic in MARKS:
            xyz = cloud_xyz(msg)
            if xyz is not None and len(xyz):
                self.marks[topic].append((t, stamp(msg.header), msg.header.frame_id.lstrip("/"), xyz))
        elif topic == FLIP:
            self.flips.append((t, bool(msg.inverted), int(msg.state)))
        elif topic == WHEELS:
            rates = [abs(w.wheel_rate) for w in msg.wheels if math.isfinite(w.wheel_rate)]
            if rates:
                self.wheels.append((t, max(rates)))

    def sort(self):
        for rows in (self.status, self.plans, self.footprints, self.map_odom, self.odom,
                     self.flips, self.wheels, *self.marks.values()):
            rows.sort(key=lambda row: row[0])


def read_streams(run):
    from mcap.exceptions import McapError
    from mcap.reader import NonSeekingReader
    from mcap_ros2.decoder import DecoderFactory

    streams, files = Streams(), []
    for path in run_report.bag_paths(run):
        factory, decoders = DecoderFactory(), {}
        info = {"path": path.relative_to(run).as_posix(), "complete": True}
        files.append(info)
        try:
            with path.open("rb") as stream:
                for schema, channel, record in NonSeekingReader(stream).iter_messages(log_time_order=False):
                    if channel.topic not in TOPICS:
                        continue
                    try:
                        if channel.id not in decoders:
                            decoders[channel.id] = factory.decoder_for(channel.message_encoding, schema)
                        streams.observe(channel.topic, record.log_time / 1e9, decoders[channel.id](record.data))
                    except (AttributeError, KeyError, TypeError, ValueError, struct.error, McapError):
                        streams.decode_errors += 1
        except Exception as exc:  # truncated tail: keep the readable prefix
            info.update(complete=False, read_error=f"{type(exc).__name__}: {exc}")
    streams.sort()
    return streams, files


# ---- metrics -------------------------------------------------------------

def stop_metrics(report):
    """Stop-time bar from a run_report report."""
    map_odom = (report.get("sensors") or {}).get("map_to_odom") or {}
    final = (report.get("commands") or {}).get(run_report.score_run.score_commands.FINAL) or {}
    zero = (final["active_zero_messages"] / final["active_messages"]
            if final.get("active_messages") else None)
    stopped = (report.get("active_goal_motion") or {}).get("stop_time_fraction")
    hz = map_odom.get("rate_hz")
    checks = {"map_odom_hz": hz is not None and hz >= MAP_ODOM_MIN_HZ,
              "command_zero": zero is not None and zero < ZERO_MAX,
              "goal_stopped": stopped is not None and stopped < STOPPED_MAX}
    return {"map_odom_hz": hz, "command_zero_fraction": zero, "goal_stopped_fraction": stopped,
            "goal_active_s": (report.get("active_goal_motion") or {}).get("goal_active_s"),
            "checks": checks,
            # No goal-active time means the bar has nothing to judge.
            "pass": all(checks.values()) if (report.get("active_goal_motion") or {}).get("goal_active_s") else None}


def status_goal(status):
    return run_report.goal_xy(status) if status.get("state") in ACTIVE else None


def arrival_metrics(rows):
    """Active time within ARRIVE_RADIUS_M of the goal before DONE, per goal."""
    dwell, order = {}, []
    for i, (t, status) in enumerate(rows):
        goal, pose = status_goal(status), status.get("pose")
        if not goal or not score_run.xy(pose):
            continue
        key = (status["state"], round(goal[0], 3), round(goal[1], 3))
        if key not in dwell:
            dwell[key] = 0.
            order.append(key)
        next_t = rows[i + 1][0] if i + 1 < len(rows) else t
        if math.dist(goal, pose[:2]) <= ARRIVE_RADIUS_M:
            dwell[key] += max(0., min(next_t, t + run_report.MISSION_FRESH_S) - t)
    events = mission_events(rows)
    goals = [{"state": k[0], "goal_xy_m": [k[1], k[2]], "inside_without_done_s": dwell[k]} for k in order]
    worst = max((g["inside_without_done_s"] for g in goals), default=None)
    goto = max((g["inside_without_done_s"] for g in goals if g["state"] == "GOTO"), default=None)
    return {"goals": goals, "max_inside_without_done_s": worst, "goto_max_inside_without_done_s": goto,
            "dither_pass": goto is not None and goto <= DITHER_MAX_S, **events}


def mission_events(rows):
    goal_reached = home_reached = explore_then_home = False
    explored = False
    home_t = []
    previous = None
    for t, status in rows:
        state, detail = status.get("state"), str(status.get("detail", ""))
        explored |= state == "EXPLORE"
        if state == "DONE" and previous != "DONE":
            if detail.startswith("goal reached"):
                goal_reached = True
            if score_run.return_result(detail) == "reached":
                home_reached = True
                home_t.append(t)
                explore_then_home |= explored
        previous = state
    return {"goal_reached": goal_reached, "home_reached": home_reached, "home_reached_t": home_t,
            "explored": explored, "explore_then_home": explore_then_home}


def flip_metrics(streams, start):
    """Face changes, time to first wheel motion and retrace progress."""
    radius = streams.wheel_radius
    moving_rate = WHEEL_MOVING_MPS / radius if radius else .2
    flips, last = [], None
    for t, inverted, _ in streams.flips:
        if last is not None and inverted != last:
            flips.append((t, inverted))
        last = inverted
    events = []
    status = streams.status
    for i, (t_flip, inverted) in enumerate(flips):
        until = flips[i + 1][0] if i + 1 < len(flips) else math.inf
        motion = next((t for t, rate in streams.wheels if t_flip <= t < until and rate >= moving_rate), None)
        goal_t = next((t for t, s in status if t_flip <= t < until and s.get("state") in ACTIVE
                       and s.get("estop") is not True), None)
        goal_motion = (next((t for t, rate in streams.wheels if goal_t <= t < until and rate >= moving_rate), None)
                       if goal_t is not None else None)
        event = {"time_s": t_flip - start, "to_inverted": inverted,
                 "flip_to_wheel_motion_s": motion - t_flip if motion is not None else None,
                 "goal_after_flip_s": goal_t - t_flip if goal_t is not None else None,
                 "goal_to_wheel_motion_s": goal_motion - goal_t if goal_motion is not None else None}
        after = [(t, s) for t, s in status if t_flip <= t < until]
        home = next((s["home"] for _, s in reversed(after) if score_run.xy(s.get("home"))), None)
        poses = [(t, s["pose"]) for t, s in after if score_run.xy(s.get("pose"))]
        if home and poses:
            start_pose = next((p for t, p in poses if goal_t is not None and t >= goal_t), poses[0][1])
            d0 = math.dist(start_pose[:2], home[:2])
            later = [math.dist(p[:2], home[:2]) for t, p in poses if goal_t is None or t >= goal_t]
            dmin = min(later) if later else d0
            event.update(home_distance_at_goal_m=d0, home_distance_min_m=dmin,
                         retrace_progress=(d0 - dmin) / d0 if d0 > .05 else None)
        event["home_reached"] = any(s.get("state") == "DONE" and score_run.return_result(str(s.get("detail", ""))) == "reached"
                                    for _, s in after)
        events.append(event)
    key = next((e for e in events if e["goal_after_flip_s"] is not None), events[0] if events else None)
    passed = bool(key and key["home_reached"] and key["goal_to_wheel_motion_s"] is not None
                  and key["goal_to_wheel_motion_s"] <= FLIP_MOTION_MAX_S)
    return {"events": events, "key_event": key, "pass": passed}


def to_map(streams, frame, stamp, xy):
    """Planar points in map frame, or None when the transform is missing."""
    if frame == "map":
        return np.asarray(xy, float).reshape(-1, 2)
    if frame != "odom":
        return None
    map_odom = Series(streams.map_odom).nearest(stamp, math.inf) if streams.map_odom else None
    return apply(map_odom, xy) if map_odom else None


def polygon_signed_distance(point, polygon):
    """Distance from point to polygon edge, negative inside."""
    px, py = point
    best, inside = math.inf, False
    n = len(polygon)
    for i in range(n):
        (ax, ay), (bx, by) = polygon[i], polygon[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        u = 0. if dx == dy == 0 else max(0., min(1., ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(px - ax - u * dx, py - ay - u * dy))
        if (ay > py) != (by > py) and px < ax + (py - ay) * dx / (by - ay):
            inside = not inside
    return -best if inside else best


def shoe_center(rows, ahead_m):
    """Label center from the pose before the first active goal toward that goal."""
    before = None
    for _, status in rows:
        goal = status_goal(status)
        if goal:
            origin = before or status.get("home") or status.get("pose")
            if not score_run.xy(origin):
                return None
            heading = math.atan2(goal[1] - origin[1], goal[0] - origin[0])
            return (origin[0] + ahead_m * math.cos(heading), origin[1] + ahead_m * math.sin(heading))
        if score_run.xy(status.get("pose")):
            before = status["pose"]
    return None


def shoe_metrics(streams, label, start):
    center = shoe_center(streams.status, label["ahead_m"])
    if center is None:
        return {"label_xy_m": None, "pass": False, "reason": "no goal or pose to place the label"}
    radius = label["radius_m"]
    mo = Series(streams.map_odom)
    odom = Series([(s, (p, child)) for s, p, child in streams.odom])

    def map_pose(stamp):
        a, b = mo.nearest(stamp, math.inf) if mo.rows else None, odom.nearest(stamp)
        return compose(a, b[0]) if a and b else None

    # Footprint clearance on the Nav2 footprint, odom -> map.
    clearance, hit_t, closest_t = [], None, None
    for stamp, frame, xy in streams.footprints:
        a = mo.nearest(stamp, math.inf) if frame == "odom" and mo.rows else None
        poly = xy if frame == "map" else apply(a, xy) if a else None
        if poly is None:
            continue
        c = polygon_signed_distance(center, poly.tolist()) - radius
        clearance.append((stamp, c))
        if c <= 0 and hit_t is None:
            hit_t = stamp
    if clearance:
        closest_t, min_clear = min(clearance, key=lambda row: row[1])
    else:
        min_clear = None
    reach_t = hit_t if hit_t is not None else closest_t

    # Commanded global path through the shoe disc.
    plans = entering = entering_after_mark = 0
    first_mark = None
    marks = {}
    for topic, rows in streams.marks.items():
        found = None
        for t, stamp, frame, xyz in rows:
            pose = (map_pose(stamp) if frame in ("base_link", "base_footprint") else
                    mo.nearest(stamp, math.inf) if frame == "odom" and mo.rows else None)
            if pose is None:
                continue
            pts = apply(pose, xyz[:, :2])
            near = np.hypot(pts[:, 0] - center[0], pts[:, 1] - center[1]) <= radius + MARK_MARGIN_M
            if near.any():
                rover = map_pose(stamp)
                found = (t, stamp, int(near.sum()), math.dist(rover[:2], center) if rover else None)
                break
        marks[topic] = {"run_points": int(sum(len(xyz) for *_, xyz in rows))} if found is None else {
            "run_points": int(sum(len(xyz) for *_, xyz in rows)),
            "time_s": found[0] - start, "points": found[2], "rover_center_to_shoe_m": found[3],
            "before_reach": reach_t is None or found[1] < reach_t,
            "lead_s": reach_t - found[1] if reach_t is not None else None}
        if found and (first_mark is None or found[1] < first_mark):
            first_mark = found[1]
    for t, frame, stamp, xy in streams.plans:
        pts = to_map(streams, frame, stamp, xy)
        if pts is None or not len(pts):
            continue
        plans += 1
        if (np.hypot(pts[:, 0] - center[0], pts[:, 1] - center[1]) <= radius).any():
            entering += 1
            entering_after_mark += first_mark is not None and stamp >= first_mark
    hit = min_clear is not None and min_clear <= 0
    return {"label_xy_m": list(center), "radius_m": radius, "footprints": len(clearance),
            "min_clearance_m": min_clear, "hit": hit,
            "first_hit_s": hit_t - start if hit_t is not None else None,
            "plans": plans, "plans_entering_cell": entering, "plans_entering_after_first_mark": entering_after_mark,
            "depth_marks": marks,
            "mark_before_reach": any(m.get("before_reach") for m in marks.values()),
            "pass": min_clear is not None and not hit}


def case_for(name):
    return next((case for case in CASES if fnmatch(name, case["pattern"])), None)


def evaluate(name, report, streams, files):
    start = report["bag_window_ns"][0] / 1e9 if report.get("bag_window_ns") and report["bag_window_ns"][0] else 0.
    case = case_for(name)
    goals = report["missions"]["goals"]
    result = {
        "run": name, "case": case["case"] if case else None, "note": case["note"] if case else None,
        "bag": "missing" if not files else "read" if all(f["complete"] for f in files) else "partial",
        "bags": files, "duration_s": report.get("duration_s"),
        "goals_seen": len(goals), "goals_reached": sum(g["success"] is True for g in goals),
        "stop": stop_metrics(report), "arrival": arrival_metrics(streams.status),
        "flip": flip_metrics(streams, start), "decode_errors": streams.decode_errors,
    }
    if case and case["kind"] == "shoe":
        result["shoe"] = shoe_metrics(streams, case["shoe"], start)
    return result


def gates(results):
    def run_ok(r):
        return r["stop"]["pass"] is True

    out = []
    for number, name in GATES:
        if number == 0:
            pool = [r for r in results if "shoe" in r]
            ok = bool(pool) and all(r["shoe"]["pass"] for r in pool)
            reason = "no shoe case" if not pool else "; ".join(
                f'{r["run"]}: {"hit" if r["shoe"]["hit"] else "clear"} '
                f'(min clearance {fmt(r["shoe"]["min_clearance_m"], 2)} m)' for r in pool)
        else:
            attempted, achieved = {
                1: (lambda r: any(g["state"] == "GOTO" for g in r["arrival"].get("goals", ())),
                    lambda r: r["arrival"]["goal_reached"] and r["arrival"]["dither_pass"]),
                2: (lambda r: any(g["state"] == "RETURN" for g in r["arrival"].get("goals", ())),
                    lambda r: r["arrival"]["home_reached"]),
                3: (lambda r: r["arrival"].get("explored"), lambda r: r["arrival"]["explore_then_home"]),
                4: (lambda r: (r["flip"].get("key_event") or {}).get("goal_after_flip_s") is not None,
                    lambda r: r["flip"]["pass"]),
            }[number]
            pool = [r for r in results if attempted(r) or achieved(r)]
            passing = [r for r in pool if achieved(r) and run_ok(r)]
            ok = bool(passing)

            def why(r):
                if not achieved(r):
                    return {1: "no GOTO arrival within the dither bar", 2: "home not reached",
                            3: "no home after explore", 4: "no motion or home after flip"}[number]
                return "stop bar " + ("failed" if r["stop"]["pass"] is False else "not judged")
            reason = (", ".join(r["run"] for r in passing) if passing else
                      "; ".join(f'{r["run"]}: {why(r)}' for r in pool) if pool else "not attempted in any run")
        out.append({"gate": number, "name": name, "result": "PASS" if ok else "FAIL",
                    "evidence": [r["run"] for r in pool], "reason": reason})
    return out


# ---- output --------------------------------------------------------------

def fmt(value, places=1, scale=1.):
    return "—" if value is None else f"{value * scale:.{places}f}"


def yn(value):
    return "—" if value is None else "yes" if value else "no"


def markdown(results, gate_rows):
    headers = ("Run", "Case", "Bag", "s", "map→odom Hz", "Zero %", "Stopped %", "Stop bar",
               "Goals ok/seen", "In 0.15 m s GOTO/all", "Home", "Explore→home",
               "Flip→motion s", "Goal→motion s", "Retrace %",
               "Plan in cell", "Min clear m", "Hit", "Mark before reach")
    lines = ["# Replay regression gates", "",
             f"Bars: map→odom ≥ {MAP_ODOM_MIN_HZ:g} Hz, monitor-output zero < {ZERO_MAX:.0%},"
             f" goal stopped < {STOPPED_MAX:.0%}, ≤ {DITHER_MAX_S:g} s active within"
             f" {ARRIVE_RADIUS_M} m of a goal, first wheel motion ≤ {FLIP_MOTION_MAX_S:g} s"
             " after the first post-flip goal. — = no evidence. Shoe positions are operator labels.", "",
             "| " + " | ".join(headers) + " |", "| " + " | ".join(["---"] * len(headers)) + " |"]
    for r in results:
        s, a, f = r["stop"], r["arrival"], r["flip"]["key_event"] or {}
        shoe = r.get("shoe") or {}
        values = (
            r["run"], r["case"] or "", r["bag"], fmt(r["duration_s"], 0), fmt(s["map_odom_hz"]),
            fmt(s["command_zero_fraction"], 0, 100), fmt(s["goal_stopped_fraction"], 0, 100),
            {True: "PASS", False: "FAIL"}.get(s["pass"], "—"), f'{r["goals_reached"]}/{r["goals_seen"]}',
            f'{fmt(a["goto_max_inside_without_done_s"])}/{fmt(a["max_inside_without_done_s"])}', yn(a["home_reached"]), yn(a["explore_then_home"]),
            fmt(f.get("flip_to_wheel_motion_s")), fmt(f.get("goal_to_wheel_motion_s")),
            fmt(f.get("retrace_progress"), 0, 100),
            f'{shoe["plans_entering_cell"]}/{shoe["plans"]}' if "plans" in shoe else "—",
            fmt(shoe.get("min_clearance_m"), 2), yn(shoe.get("hit")) if shoe else "—",
            yn(shoe.get("mark_before_reach")) if "plans" in shoe else "—")
        lines.append("| " + " | ".join(v.replace("|", "\\|") for v in values) + " |")
    lines += ["", "| Gate | Result | Evidence |", "| --- | --- | --- |"]
    for g in gate_rows:
        lines.append(f'| {g["gate"]} {g["name"]} | **{g["result"]}** | {g["reason"]} |')
    return "\n".join(lines) + "\n"


def clean(value):
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    if isinstance(value, np.generic):
        return clean(value.item())
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("path", type=Path, help="runs directory or a single run folder")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--only", nargs="*", default=(), help="fnmatch patterns of run names to include")
    args = parser.parse_args(argv)
    if not args.path.is_dir():
        parser.error(f"not a directory: {args.path}")
    if run_report.bag_paths(args.path) or (args.path / "bag").is_dir():
        runs = [args.path]
    else:
        runs = sorted(r for r in run_report.find_runs(args.path) if r != args.path)
    runs = [r for r in runs if not args.only or any(fnmatch(r.name, p) for p in args.only)]
    runs = [r for r in runs if run_report.bag_paths(r)]
    if not runs:
        parser.error(f"no run folders with MCAP bags in {args.path}")
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for run in runs:
        report = run_report.analyze_run(run, run.name)
        streams, files = read_streams(run)
        result = clean(evaluate(run.name, report, streams, files))
        (args.output / f"{run.name}.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n",
                                                      encoding="utf-8")
        results.append(result)
        print(f"gated {run.name} ({result['bag']})", file=sys.stderr)
    gate_rows = gates(results)
    summary = {"bars": {"map_odom_min_hz": MAP_ODOM_MIN_HZ, "command_zero_max": ZERO_MAX,
                        "goal_stopped_max": STOPPED_MAX, "arrive_radius_m": ARRIVE_RADIUS_M,
                        "dither_max_s": DITHER_MAX_S, "flip_motion_max_s": FLIP_MOTION_MAX_S},
               "cases": list(CASES), "gates": gate_rows,
               "runs": [{k: r[k] for k in ("run", "case", "bag")} for r in results]}
    (args.output / "gates.json").write_text(json.dumps(clean(summary), indent=2, allow_nan=False) + "\n",
                                            encoding="utf-8")
    (args.output / "summary.md").write_text(markdown(results, gate_rows), encoding="utf-8")
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    print(markdown(results, gate_rows))
    return 0 if all(g["result"] == "PASS" for g in gate_rows) else 1


if __name__ == "__main__":
    sys.exit(main())
