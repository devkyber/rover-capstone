# /// script
# requires-python = ">=3.11"
# dependencies = ["mcap-ros2-support", "lz4", "zstandard"]
# ///
"""Summarize vehicle and simulation runs offline using their main MCAP bags."""

import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import json
import math
import os
from pathlib import Path
from statistics import fmean
import struct
import sys

if __package__:
    from . import score_run, stop_causes
else:
    import score_run
    import stop_causes

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_drive"))
from rover_drive.battery_guard import cell_voltage


ODOM = score_run.ODOM
MISSION = score_run.MISSION
ESTIMATOR = "/rover/estimation_status"
BATTERY = "/rover/battery"
PLATFORM = "/rover/platform_status"
TF = "/tf"
ROSOUT = score_run.score_commands.ROSOUT
HEADERS = {
    "/scan": ("scan", "sensor_msgs/msg/LaserScan"),
    "/camera/camera/depth/image_rect_raw": ("depth_native", "sensor_msgs/msg/Image"),
    "/rover/depth_sample/image": ("depth_sample", "sensor_msgs/msg/Image"),
    "/depth/collision": ("depth_collision", "sensor_msgs/msg/PointCloud2"),
}
CORE_COMMANDS = (score_run.score_commands.RAW, score_run.score_commands.AXIS,
                 score_run.score_commands.SMOOTH, score_run.score_commands.SELECT,
                 score_run.score_commands.FINAL)
COMMANDS = (*score_run.score_commands.TWISTS, stop_causes.FINAL_APPROACH)
TOPICS = {*HEADERS, ODOM, TF, MISSION, ESTIMATOR, BATTERY, PLATFORM, ROSOUT, *COMMANDS, *stop_causes.TOPICS}
MISSION_FRESH_S = stop_causes.STATUS_FRESH_S  # Same heartbeat window as score_run.
COMMAND_GAP_S = stop_causes.COMMAND_FRESH_S  # Same observation window as score_commands.topic_counts.
PARKED_MIN_S = 2.0


def header_stamp(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def cdr_header_stamp(data):
    # These three ROS messages start with std_msgs/Header. Read its stamp
    # without deserializing the rest of the scan, cloud or image.
    encoding = data[:2]
    if encoding not in (b"\x00\x00", b"\x00\x01"):
        raise ValueError("unsupported CDR header encoding")
    sec, nanosec = struct.unpack_from("<iI" if encoding[-1] else ">iI", data, 4)
    return sec * 1_000_000_000 + nanosec


def distribution(values):
    if not values:
        return None
    ordered = sorted(values)
    return {"samples": len(ordered), "min": ordered[0], "median": quantile(ordered, .5),
            "p95": quantile(ordered, .95), "max": ordered[-1]}


def quantile(ordered, fraction):
    index = (len(ordered) - 1) * fraction
    lower, upper = math.floor(index), math.ceil(index)
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (index - lower)


def sensor_summary(rows, bag_span):
    if not rows:
        return None
    stamps = [t for t, _ in rows]
    span = stamps[-1] - stamps[0]
    return {
        "messages": len(rows),
        "rate_hz": (len(rows) - 1) / span if span > 0 else None,
        "bag_rate_hz": len(rows) / bag_span if bag_span else None,
        "receipt_span_s": span,
        "receipt_gap_s": distribution([b - a for a, b in zip(stamps, stamps[1:])]),
        "header_age_ms": distribution([age for _, age in rows if age is not None]),
    }


class Windows:
    """Disjoint, sorted intervals on the receipt clock."""

    def __init__(self, intervals=()):
        self.intervals = []
        for start, end in intervals:
            if end <= start:
                continue
            if self.intervals and start <= self.intervals[-1][1]:
                start, previous_end = self.intervals.pop()
                end = max(end, previous_end)
            self.intervals.append((start, end))
        self.ends = [end for _, end in self.intervals]
        self.seconds = sum(end - start for start, end in self.intervals)

    def contains(self, t):
        index = bisect_right(self.ends, t)
        return index < len(self.ends) and self.intervals[index][0] <= t

    def overlap(self, start, end):
        return sum(self.overlaps(start, end))

    def overlaps(self, start, end):
        for index in range(bisect_right(self.ends, start), len(self.ends)):
            left, right = self.intervals[index]
            if left >= end:
                break
            yield min(end, right) - max(start, left)


def goal_xy(status):
    goal = status.get("goal")
    if status.get("state") == "RETURN" and status.get("retrace_home") is True:
        goal = status.get("home")
    return tuple(goal[:2]) if score_run.xy(goal) and status["state"] in score_run.ACTIVE else None


def goal_outcome(before, after, next_goal, current):
    state = after["state"]
    same_mission = state == current["state"]
    if state == "FAILED":
        return "failed"
    if state == "DONE" and current["state"] in ("GOTO", "RETURN"):
        return "reached"
    if same_mission or (state == "DONE" and current["state"] == "PATROL"):
        reached, last_reached = after.get("reached"), before.get("reached")
        if type(reached) is int and type(last_reached) is int and reached == last_reached + 1:
            return "reached"
    if state == "PAUSED":
        return "paused"
    if state == "IDLE":
        return "cancelled" if "cancel" in str(after.get("detail", "")).lower() else "ended"
    if not same_mission:
        return "ended"
    elapsed, previous_elapsed = after.get("elapsed_s"), before.get("elapsed_s")
    if all(map(score_run.finite, (elapsed, previous_elapsed))) and elapsed + .5 < previous_elapsed:
        return "replaced_or_skipped"
    if after.get("index") != current["waypoint_index"] or (next_goal and next_goal != current["goal_xy_m"]):
        return "replaced_or_skipped"
    return None


def mission_summary(rows, start, end):
    transitions, goals, active = [], [], []
    current = None
    previous_t = -math.inf
    previous = {}

    def finish(t, status, outcome):
        goal = current["goal_xy_m"]
        pose = status.get("pose")
        success = {"reached": True, "failed": False}.get(outcome)
        current.update(outcome=outcome, success=success, end_s=t - start,
                       duration_s=t - start - current["start_s"],
                       end_state=status.get("state"), detail=status.get("detail"),
                       time_to_goal_s=t - start - current["start_s"] if success else None,
                       final_error_m=math.dist(goal, pose[:2]) if score_run.xy(pose) else None)
        goals.append(current)

    for index, (t, status) in enumerate(rows):
        state = status["state"]
        gap = t - previous_t > MISSION_FRESH_S
        if state != previous.get("state"):
            transitions.append({"time_s": t - start, "state": state, "detail": status.get("detail")})
        goal = goal_xy(status)
        if current is not None:
            current["status_gaps"] += gap
            outcome = goal_outcome(previous, status, goal, current)
            if outcome:
                finish(t, status, outcome)
                current = None
                # A counter can advance even when the previous goal is echoed.
                finished = goals[-1]
                if (outcome == "reached" and goal == finished["goal_xy_m"]
                        and status.get("index") == finished["waypoint_index"]):
                    goal = None
        if goal:
            if current is None:
                current = {"state": state, "goal_xy_m": goal, "waypoint_index": status.get("index"),
                           "start_s": t - start, "status_gaps": 0, "windows": []}
            next_t = rows[index + 1][0] if index + 1 < len(rows) else end
            interval = (t, min(next_t, t + MISSION_FRESH_S))
            active.append(interval)
            current["windows"].append(interval)
        previous_t, previous = t, status

    if current is not None:
        finish(previous_t, previous, "recording_ended")
    return {"status_messages": len(rows), "state_transitions": transitions, "goals": goals}, Windows(active)


def twist_values(msg):
    values = (msg.linear.x, msg.linear.y, msg.angular.z)
    return values if all(map(math.isfinite, values)) else None


def motion_summary(rows, windows=None):
    seconds = distance = stopped = turning = heading = peak = 0.
    for (t, vel), (next_t, _) in zip(rows, rows[1:]):
        dt = next_t - t
        if vel is None or not 0 < dt <= score_run.MOTION_GAP:
            continue
        if windows is not None:
            dt = windows.overlap(t, next_t)
        if not dt:
            continue
        speed, yaw_rate = math.hypot(*vel[:2]), abs(vel[2])
        seconds += dt
        distance += speed * dt
        heading += yaw_rate * dt
        peak = max(peak, speed)
        if speed < score_run.LINEAR_STILL:
            if yaw_rate < score_run.ANGULAR_STILL:
                stopped += dt
            else:
                turning += dt
    return {
        "observed_s": seconds, "distance_m": distance if seconds else None,
        "stop_time_fraction": stopped / seconds if seconds else None,
        "turn_in_place_fraction": turning / seconds if seconds else None,
        "mean_speed_mps": distance / seconds if seconds else None,
        "peak_speed_mps": peak if seconds else None,
        "heading_change_deg": math.degrees(heading) if seconds else None,
        "heading_change_deg_per_m": math.degrees(heading) / distance if distance >= .05 else None,
    }


def command_summary(rows, windows):
    observed = 0.
    active_count = zero_count = 0
    zero_intervals = []
    for t, vel in rows:
        if vel is not None and windows.contains(t):
            active_count += 1
            zero_count += vel == score_run.score_commands.ZERO
    for (t, vel), (next_t, _) in zip(rows, rows[1:]):
        dt = next_t - t
        if 0 < dt <= COMMAND_GAP_S and vel is not None:
            observed += windows.overlap(t, next_t)
            if vel == score_run.score_commands.ZERO:
                zero_intervals.append((t, next_t))
    zero_spans = [seconds for start, end in Windows(zero_intervals).intervals
                  for seconds in windows.overlaps(start, end)]
    valid = sum(vel is not None for _, vel in rows)
    return {
        "valid_messages": valid, "active_messages": active_count if valid and windows.seconds else None,
        "active_zero_messages": zero_count if active_count else None,
        "active_observed_s": observed, "active_zero_s": sum(zero_spans) if observed else None,
        "longest_observed_zero_s": max(zero_spans, default=0.) if observed else None,
    }


def parked_attitude(rows, start):
    # Use the estimator's own IMU still detector and valid attitude. Split at
    # transitions and gaps so time spent moving never qualifies a parked hold.
    groups = defaultdict(list)
    hold = []
    face = None
    for t, data in [*rows, (math.inf, {})]:
        attitude = data.get("rpy_deg")
        valid = (data.get("still") is True and data.get("pose_valid") is not False
                 and isinstance(attitude, list) and len(attitude) == 3
                 and all(map(score_run.finite, attitude)))
        flip = data.get("inverted")
        a_face = {True: "inverted", False: "upright"}.get(flip, "unknown") if type(flip) is bool else "unknown"
        if hold and (not valid or a_face != face or t - hold[-1][0] > score_run.MOTION_GAP):
            if hold[-1][0] - hold[0][0] >= PARKED_MIN_S:
                groups[face].append(hold)
            hold = []
        if valid:
            face = a_face
            hold.append((t, attitude))
    return {
        face: [{
            "start_s": hold[0][0] - start, "end_s": hold[-1][0] - start, "samples": len(hold),
            "rpy_deg": {
                axis: distribution([v + math.remainder(rpy[index] - v, 360.) for _, rpy in hold])
                for index, (axis, v) in enumerate(zip(("roll", "pitch", "yaw"), hold[0][1]))
            },
        } for hold in holds] for face, holds in groups.items()
    } or None


def cpu_summary(rows, active):
    per_core, samples, active_samples = defaultdict(list), [], []
    for t, data in rows:
        cores = data.get("cpu_pct_by_core")
        if not isinstance(cores, dict):
            continue
        values = {k: v for k, v in cores.items() if score_run.finite(v) and 0 <= v <= 100}
        if not values:
            continue
        for name, value in values.items():
            per_core[name].append(value)
        samples.append(fmean(values.values()))
        if active.contains(t):
            active_samples.append(samples[-1])
    if not samples:
        return None
    return {"samples": len(samples), "mean_pct": fmean(samples), "peak_pct": max(samples),
            "active_mean_pct": fmean(active_samples) if active_samples else None,
            "cores": {name: {"mean_pct": fmean(v), "peak_pct": max(v)} for name, v in per_core.items()}}


class Evidence:
    def __init__(self):
        self.first_ns = self.last_ns = None
        self.sensors = defaultdict(list)
        self.rows = defaultdict(list)
        self.monitor_messages = 0
        self.monitor_events = []
        self.stop_events = defaultdict(list)
        self.escape_events = defaultdict(list)
        self.decode_errors = Counter()

    def bounds(self, ns):
        self.first_ns = ns if self.first_ns is None else min(self.first_ns, ns)
        self.last_ns = ns if self.last_ns is None else max(self.last_ns, ns)

    def sensor(self, name, ns, stamp):
        self.sensors[name].append((ns / 1e9, (ns - stamp) / 1e6 if stamp > 0 else None))

    def observe(self, topic, ns, msg):
        t = ns / 1e9
        if topic == TF:
            for tf in msg.transforms:
                if (tf.header.frame_id.lstrip("/"), tf.child_frame_id.lstrip("/")) == ("map", "odom"):
                    self.sensor("map_to_odom", ns, header_stamp(tf.header))
        elif topic in (ODOM, stop_causes.TRUTH):
            if topic == ODOM:
                self.sensor("odometry", ns, header_stamp(msg.header))
            self.rows[topic].append((t, twist_values(msg.twist.twist)))
        elif topic in COMMANDS:
            self.rows[topic].append((t, twist_values(getattr(msg, "twist", msg))))
        elif topic == ROSOUT:
            stop_causes.log_event(self.stop_events, t, msg.name, msg.msg)
            if msg.name.rsplit("/", 1)[-1] == "collision_monitor":
                self.monitor_messages += 1
                event = score_run.score_commands.event_code("collision_monitor", msg.msg)
                if event:
                    self.monitor_events.append((t, event[1].removeprefix("monitor_")))
                elif "Ignoring the source" in msg.msg and msg.msg.startswith("["):
                    source = msg.msg.split("]", 1)[0][1:]
                    self.monitor_events.append((t, "ignored_" + source))
        elif topic == score_run.score_commands.ESCAPE_EVENT:
            stop_causes.log_event(self.escape_events, t, "escape", msg.data)
        elif topic == stop_causes.ESTOP:
            self.rows[topic].append((t, msg.data))
        elif topic == stop_causes.LIMIT:
            limit = msg.speed_limit
            self.rows[topic].append((t, (msg.percentage, limit) if math.isfinite(limit) and limit >= 0 else None))
        elif topic == stop_causes.WHEELS:
            steer = [abs(wheel.steer_rate) for wheel in msg.wheels]
            drive = [abs(wheel.wheel_rate) for wheel in msg.wheels]
            values = (max(steer), max(drive)) if steer and all(map(math.isfinite, steer + drive)) else None
            self.rows[topic].append((t, values))
        elif topic == BATTERY:
            cell, fresh = cell_voltage(msg.data)
            if fresh and score_run.finite(cell) and cell > 0:
                self.rows[topic].append((t, cell))
        else:
            data = json.loads(msg.data)
            if not isinstance(data, dict) or (topic == MISSION and not isinstance(data.get("state"), str)):
                raise ValueError("expected status object")
            self.rows[topic].append((t, data))

    def report(self, launch_log=None):
        start, end = (ns / 1e9 if ns is not None else 0. for ns in (self.first_ns, self.last_ns))
        span = (self.last_ns - self.first_ns) / 1e9 if self.first_ns is not None else None
        for rows in (*self.rows.values(), *self.sensors.values()):
            rows.sort(key=lambda row: row[0])
        missions, active = mission_summary(self.rows[MISSION], start, end)
        odom = self.rows[ODOM]
        stamps = [t for t, _ in odom]
        for goal in missions["goals"]:
            windows = Windows(goal.pop("windows"))
            goal["active_s"] = windows.seconds
            if windows.intervals:
                first, last = windows.intervals[0][0], windows.ends[-1]
                goal["motion"] = motion_summary(
                    odom[max(0, bisect_right(stamps, first) - 1):bisect_right(stamps, last) + 1], windows)
            else:
                goal["motion"] = motion_summary([])
        battery = self.rows[BATTERY]
        events = sorted(self.monitor_events)
        active_motion = motion_summary(odom, active)
        active_motion["goal_active_s"] = active.seconds
        truth = self.rows[stop_causes.TRUTH]
        motion_topic = stop_causes.TRUTH if len(truth) >= 2 else ODOM
        stop_events = stop_causes.launch_events(launch_log, start, end) if launch_log else {}
        for stream in (self.stop_events, self.escape_events):
            stop_events.update(stream)
        return {
            "duration_s": span, "bag_window_ns": [self.first_ns, self.last_ns],
            "missions": missions, "motion": motion_summary(odom), "active_goal_motion": active_motion,
            "stop_causes": stop_causes.attribute(self.rows, stop_events, motion_topic, start, end, goal_xy),
            "sensors": {name: sensor_summary(self.sensors[name], span)
                        for name in ("scan", "depth_native", "depth_sample", "depth_collision", "odometry", "map_to_odom")},
            "commands": {topic: command_summary(self.rows[topic], active) for topic in COMMANDS},
            "collision_monitor": {
                "rosout_messages": self.monitor_messages,
                "counts": dict(Counter(kind for _, kind in events)) if self.monitor_messages else None,
                "active_counts": dict(Counter(kind for t, kind in events if active.contains(t)))
                if self.monitor_messages and active.seconds else None,
                "events": [{"time_s": t - start, "action": kind, "goal_active": active.contains(t)}
                           for t, kind in events],
            },
            "parked_attitude": parked_attitude(self.rows[ESTIMATOR], start),
            "battery": {"samples": len(battery), "start_cell_v": battery[0][1], "end_cell_v": battery[-1][1],
                        "first_s": battery[0][0] - start, "last_s": battery[-1][0] - start} if battery else None,
            "cpu": cpu_summary(self.rows[PLATFORM], active),
            "decode_errors": dict(self.decode_errors),
        }


def bag_paths(run):
    return sorted({*(run / "bag").glob("*.mcap"), *run.glob("*.mcap")})


def find_runs(root):
    for directory, children, files in os.walk(root):
        children[:] = sorted(set(children) - {"clips", "depth_samples", "config", "bag"})
        path = Path(directory)
        if "run.json" in files or bag_paths(path) or (path / "bag").is_dir():
            yield path


def case_launch_log(run):
    # Simulation archives place the case's log next to its bags directory.
    for path in (run, *run.parents[:2]):
        if (path / "launch.log").is_file():
            return path / "launch.log"
    return None


def mission_start(report, state=None):
    """Receipt-clock start of the first observed goal, or None (never bag start)."""
    goals = [g for g in report["missions"]["goals"] if state is None or g["state"] == state]
    bounds = report.get("bag_window_ns")
    return bounds[0] / 1e9 + goals[0]["start_s"] if goals and bounds and bounds[0] is not None else None


def mission_episode(report):
    """First GOTO (else first goal), through replans/reobservation until state exit.

    mission_summary deliberately splits targets when an approach is replaced.
    Comparisons need the enclosing mission episode so those intermediate
    targets do not truncate the trial or align on an earlier EXPLORE leg.
    """
    goals = report["missions"]["goals"]
    if not goals:
        return None
    first = next((g for g in goals if g["state"] == "GOTO"), goals[0])
    start = first["start_s"]
    end = next((e["time_s"] for e in report["missions"]["state_transitions"]
                if e["time_s"] > start and e["state"] != first["state"]), report["duration_s"])
    episode_goals = [g for g in goals if g["state"] == first["state"] and start <= g["start_s"] < end]
    last = episode_goals[-1] if episode_goals else first
    return {"state": first["state"], "goal_xy_m": first.get("goal_xy_m"),
            "waypoint_index": first.get("waypoint_index"),
            "start_s": start, "end_s": end, "duration_s": end-start,
            "outcome": last["outcome"], "success": last["success"],
            "end_state": last.get("end_state"),
            "time_to_goal_s": end-start if last["success"] is True else None,
            "detail": last["detail"],
            "final_error_m": last["final_error_m"] if last.get("goal_xy_m") == first.get("goal_xy_m") else None,
            "targets_seen": len(episode_goals),
            "status_gaps": sum(g.get("status_gaps", 0) for g in episode_goals)}


def analyze_run(run, run_id=None, start_ns=None, end_ns=None, launch_log=None,
                *, observer=None, extra_topics=()):
    """Score a bag; optionally feed decoded extra evidence in the same read pass.

    observer(topic, receipt_seconds, message) sees only extra_topics, including
    header-bearing messages normally handled by the cheap stamp-only path.
    """
    from mcap.exceptions import McapError
    from mcap.reader import NonSeekingReader
    from mcap_ros2.decoder import DecoderFactory
    from zstandard import ZstdError

    warnings = []
    manifest = {}
    try:
        manifest = json.loads((run / "run.json").read_text(encoding="utf-8-sig"))
        if not isinstance(manifest, dict):
            raise ValueError("expected a JSON object")
    except (OSError, ValueError) as exc:
        warnings.append(f"run.json: {exc}")
        manifest = {}
    evidence = Evidence()
    extra_topics = set(extra_topics)
    files = []
    for path in bag_paths(run):
        factory = DecoderFactory()
        decoders = {}
        file = {"path": path.relative_to(run).as_posix(), "complete": True, "messages": 0}
        files.append(file)
        try:
            with path.open("rb") as stream:
                for schema, channel, record in NonSeekingReader(stream, validate_crcs=True).iter_messages(
                    log_time_order=False
                ):
                    file["messages"] += 1
                    if end_ns is not None and record.log_time >= end_ns:
                        continue
                    topic = channel.topic
                    before_start = start_ns is not None and record.log_time < start_ns
                    if before_start:
                        if topic != ROSOUT:
                            continue
                    else:
                        evidence.bounds(record.log_time)
                    if topic not in TOPICS and topic not in extra_topics:
                        continue
                    try:
                        if (topic in HEADERS and topic not in extra_topics and schema and schema.name == HEADERS[topic][1]
                                and channel.message_encoding == "cdr" and record.data[:2] in (b"\x00\x00", b"\x00\x01")):
                            evidence.sensor(HEADERS[topic][0], record.log_time, cdr_header_stamp(record.data))
                            continue
                        if channel.id not in decoders:
                            decoders[channel.id] = factory.decoder_for(channel.message_encoding, schema)
                        decode = decoders[channel.id]
                        if decode is None:
                            raise ValueError("missing ROS 2 decoder")
                        msg = decode(record.data)
                        if before_start:
                            # Startup identifies the monitor's sensor set even
                            # when only the new part of a cumulative bag is scored.
                            event = stop_causes.diagnostic(msg.name.rsplit("/", 1)[-1], msg.msg)
                            if event and event[0] == "monitor_source":
                                evidence.stop_events[event[0]].append((record.log_time / 1e9, event[1]))
                        elif topic in HEADERS:
                            evidence.sensor(HEADERS[topic][0], record.log_time, header_stamp(msg.header))
                        elif topic in TOPICS:
                            evidence.observe(topic, record.log_time, msg)
                        if not before_start and observer is not None and topic in extra_topics:
                            observer(topic, record.log_time / 1e9, msg)
                    except (AttributeError, IndexError, KeyError, TypeError, ValueError, struct.error, McapError):
                        evidence.decode_errors[topic] += 1
        except (McapError, OSError, EOFError, ValueError, struct.error, ZstdError, RuntimeError) as exc:
            file.update(complete=False, read_error=f"{type(exc).__name__}: {exc}")
    if not files:
        warnings.append("No main MCAP found")
    launch_log = launch_log or case_launch_log(run)
    try:
        summary = evidence.report(launch_log)
    except OSError as exc:
        if launch_log is None:
            raise
        warnings.append(f"launch log: {exc}")
        summary = evidence.report()
    return {
        "run": run_id or run.name, "manifest_run_id": manifest.get("run_id"),
        "started_iso": manifest.get("started_iso"), "manifest_close_status": manifest.get("close_status"),
        "launch_log": str(launch_log) if launch_log is not None else None,
        "bags": files, "warnings": warnings, **summary,
    }


def display(value, places=2, scale=1.):
    return "—" if value is None else f"{value * scale:.{places}f}"


def markdown(reports):
    headers = ("Run", "Bag", "s", "Goals OK/seen", "m", "Goal stopped %", "Mean/peak m/s",
               "°/m all/goal", "Scan", "Depth native/sample", "Collision cloud", "Odom", "map→odom",
               "Goal zero % N/Ax/Sm/Sel/Out", "Monitor stop/slow/resume/ignore",
               "Parked roll/pitch °", "Cell V start/end", "CPU mean/peak %")
    lines = [
        "# Recorded run baseline", "",
        "— = unavailable. Sensors show recorded Hz / p95 signed header age in ms."
        " Goal stop % uses time with odometry during an observed active goal.",
        " Command zero % uses explicit valid messages during goals, in order:"
        " shared Nav2, axis request, smoother, selector, monitor output.",
        " Monitor counts are log events across the run. Parked attitude shows the longest hold per face.",
        " CPU % averages recorded cores per sample. Partial bags include the readable prefix.", "",
        "| " + " | ".join(headers) + " |", "| " + " | ".join(["---"] * len(headers)) + " |",
    ]

    def sensor_cell(sensor):
        if sensor is None:
            return "—"
        return f'{display(sensor["rate_hz"], 1)}/{display((sensor["header_age_ms"] or {}).get("p95"), 0)}'

    for report in reports:
        goals = report["missions"]["goals"]
        motion, active = report["motion"], report["active_goal_motion"]
        counts = report["collision_monitor"]["counts"]
        commands = [report["commands"][topic] for topic in CORE_COMMANDS]
        battery, cpu = report["battery"] or {}, report["cpu"] or {}
        parked = []
        for face, holds in (report["parked_attitude"] or {}).items():
            longest = max(holds, key=lambda hold: hold["end_s"] - hold["start_s"])["rpy_deg"]
            parked.append(f'{face[0].upper()} {display(longest["roll"]["median"], 1)}/{display(longest["pitch"]["median"], 1)}')
        sensors = report["sensors"]
        bag_state = "missing"
        if report["bags"]:
            bag_state = "read" if all(f["complete"] for f in report["bags"]) else "partial"
        values = (
            report["run"].replace("|", "\\|"), bag_state, display(report["duration_s"], 1),
            f'{sum(g["success"] is True for g in goals)}/{len(goals)}' if report["missions"]["status_messages"] else "—",
            display(motion["distance_m"]), display(active["stop_time_fraction"], 1, 100),
            f'{display(motion["mean_speed_mps"], 3)}/{display(motion["peak_speed_mps"], 3)}',
            f'{display(motion["heading_change_deg_per_m"], 1)}/{display(active["heading_change_deg_per_m"], 1)}',
            sensor_cell(sensors["scan"]),
            f'{sensor_cell(sensors["depth_native"])} · {sensor_cell(sensors["depth_sample"])}',
            sensor_cell(sensors["depth_collision"]), sensor_cell(sensors["odometry"]), sensor_cell(sensors["map_to_odom"]),
            "/".join(display(c["active_zero_messages"] / c["active_messages"], 0, 100)
                     if c["active_messages"] else "—" for c in commands),
            "/".join(str(n) for n in (counts.get("reported_stop", 0), counts.get("reported_slowdown", 0),
                                      counts.get("resumed", 0), sum(v for k, v in counts.items()
                                                                    if k.startswith("ignored_"))))
            if counts is not None else "—",
            " · ".join(parked) or "—",
            f'{display(battery.get("start_cell_v"), 3)}/{display(battery.get("end_cell_v"), 3)}',
            f'{display(cpu.get("mean_pct"), 1)}/{display(cpu.get("peak_pct"), 1)}',
        )
        lines.append("| " + " | ".join(values) + " |")
    lines += [
        "", "## Observed goals", "",
        "Goal duration and time to goal use the first report of the target and the observed end."
        " Gaps count mission status intervals over 1.5 s."
        " Final error compares the reported map estimate to the goal.",
        "",
        "| Run | State | Goal xy (m) | Outcome | Duration (s) | Time to goal (s) | Error (m) |"
        " Status gaps | Odom during goal (s) | Distance (m) | Stopped % | Turn in place % | °/m |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for report in reports:
        for goal in report["missions"]["goals"]:
            g_motion = goal["motion"]
            x, y = goal["goal_xy_m"]
            values = (
                report["run"].replace("|", "\\|"), goal["state"], f"({x:.2f}, {y:.2f})",
                goal["outcome"], display(goal["duration_s"], 1), display(goal["time_to_goal_s"], 1),
                display(goal["final_error_m"], 3), str(goal["status_gaps"]),
                display(g_motion["observed_s"], 1), display(g_motion["distance_m"]),
                display(g_motion["stop_time_fraction"], 1, 100),
                display(g_motion["turn_in_place_fraction"], 1, 100),
                display(g_motion["heading_change_deg_per_m"], 1),
            )
            lines.append("| " + " | ".join(values) + " |")
    lines += [
        "", "## Stop causes", "",
        "Seconds and percentages use observed active-target time below 0.02 m/s, including spins.",
        "Percentages are shares of low-speed seconds. Causes with zero seconds are omitted.",
        "Latency labels describe timing evidence. Geometry labels describe monitor returns without physical verification.",
        "", "| Run | Observed goal s | Low-speed s | Cause | Class | s | % |",
        "| --- | ---: | ---: | --- | --- | ---: | ---: |",
    ]
    for report in reports:
        stops = report["stop_causes"]
        for cause, stats in (stops["causes"] or {"—": {}}).items():
            row = (report["run"].replace("|", "\\|"), display(stops["observed_s"], 1),
                   display(stops["low_speed_s"], 1), cause, stats.get("class", "—"),
                   display(stats.get("seconds"), 1), display(stats.get("pct"), 1))
            lines.append("| " + " | ".join(row) + " |")
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="archive root or a single run folder")
    parser.add_argument("--output", type=Path, required=True, help="directory for per-run JSON and summary.md")
    parser.add_argument("--start-ns", type=int, help="include receipt times at or after this stamp")
    parser.add_argument("--end-ns", type=int, help="include receipt times before this stamp")
    parser.add_argument("--launch-log", type=Path, help="matching simulation launch log for a single run")
    args = parser.parse_args(argv)
    if not args.path.is_dir():
        parser.error(f"not a directory: {args.path}")
    if (args.path / "run.json").is_file() or bag_paths(args.path) or (args.path / "bag").is_dir():
        runs = [args.path]
    else:
        runs = sorted(find_runs(args.path))
    if not runs:
        parser.error(f"no run folders found in {args.path}")
    if args.launch_log and len(runs) != 1:
        parser.error("--launch-log requires a single run")
    if args.start_ns is not None and args.end_ns is not None and args.start_ns >= args.end_ns:
        parser.error("--start-ns must precede --end-ns")
    args.output.mkdir(parents=True, exist_ok=True)
    reports = []
    for index, run in enumerate(runs, 1):
        run_id = run.relative_to(args.path).as_posix() if run != args.path else run.name
        try:
            report = analyze_run(run, run_id, args.start_ns, args.end_ns, args.launch_log)
        except ImportError as exc:
            parser.exit(1, f"{exc}. Install the script dependencies or use uv run.\n")
        # Use a numbered filename for nested archives with duplicate boot names.
        filename = f"{index:03d}_{run.name}" if "/" in run_id else run.name
        (args.output / f"{filename}.json").write_text(
            json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        reports.append(report)
        print(f"Reported {run_id}", file=sys.stderr)
    (args.output / "summary.md").write_text(markdown(reports), encoding="utf-8")


if __name__ == "__main__":
    main()
