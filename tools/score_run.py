#!/usr/bin/env python3
"""Score a Rover MCAP, a run folder, or a rover_sim scenario report as JSON.

    python tools/score_run.py logs/vehicle_runs/<run>
    python tools/score_run.py mixed.json --bag <run>/bag --launch-log mixed.launch.log

MCAP decoding uses mcap and mcap-ros2-support (pip) or a sourced ROS 2
workspace. Scenario JSON and launch logs require only Python. Missing
observations are null. Motion percentages share one time-weighted denominator,
including stops. The reported observation time excludes telemetry gaps.
"""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import json
import inspect
import math
from pathlib import Path
import re
import struct
import sys

if __package__:
    from . import score_commands
else:
    import score_commands

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_autonomy"))
from rover_autonomy.mission_state import ACTIVE
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_core"))
from rover_core.mission_command import normalize_mission_command


ODOM = "/odometry/local"
TRUTH = "/sim/ground_truth"
IMU = "/imu/mpu/data_raw"
MISSION = "/rover/mission_status"
COMMAND = "/rover/mission/command"
DRIVE = "/rover/drive_status"
SIM = "/sim/status"
TELEOP = "/cmd_vel/teleop"
ESTOP = "/rover/estop"
TOPICS = (ODOM, TRUTH, IMU, MISSION, COMMAND, DRIVE, SIM, TELEOP, ESTOP, *score_commands.TOPICS)
LINEAR_STILL = 0.02      # m/s, includes odometry noise at rest
ANGULAR_STILL = 0.1      # rad/s
MOTION_GAP = 0.5         # do not integrate across dropouts
SHOCK_FORCE = 20.0       # m/s², norm of IMU specific force, includes gravity
SHOCK_GAP = 0.35         # s, vibration peaks in one episode
METRICS = ("interventions", "imu_shock_events", "contacts", "stopped_pct",
           "turning_in_place_pct", "average_speed_mps", "coverage_pct",
           "home_error_m", "node_restarts", "estop_stop_time_s", "mapped_free_m2",
           "final_distance_from_home_m", "drive_interventions", "mission_interruptions",
           "stop_time_fraction", "stop_time_fraction_outside_arrival", "motion_truth_coverage",
           "motion_truth_missing_s", "hard_decelerations", "min_person_clearance_m", "time_to_goal_s",
           "depth_collision_phantom_pct", "depth_collision_phantom_near_1m_max",
           "depth_collision_phantom_in_footprint_max")


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def xy(value):
    return (isinstance(value, (list, tuple)) and len(value) >= 2
            and all(finite(v) for v in value[:2]))


def episodes(times, gap):
    times = sorted(times)
    return int(bool(times)) + sum(b - a > gap for a, b in zip(times, times[1:]))


def return_result(detail):
    if detail.startswith("home reached"):
        return "reached"
    if detail.startswith("could not reach home"):
        return "failed"
    return None


def mission_interruptions(mission, stamps, commands):
    """Pair an observed request with an active mission and its subsequent change."""
    target = {"goto": "GOTO", "patrol": "PATROL", "explore": "EXPLORE", "home": "RETURN",
              "pause": "PAUSED", "cancel": "IDLE"}
    events = []
    used = set()
    for t, cmd in sorted(commands, key=lambda row: row[0]):
        action = cmd["action"]
        i = bisect_right(stamps, t) - 1
        if i < 0 or t - stamps[i] > 1.5 or action not in target:
            continue
        before = mission[i][1]
        old = before.get("state")
        if old not in ACTIVE:
            continue
        j = i + 1
        while j < len(mission) and stamps[j] - t <= 1.5:
            after = mission[j][1]
            state = after.get("state")
            replacement = False
            if state == old and action in ("goto", "patrol") and before.get("waypoints"):
                requested = [[cmd["x"], cmd["y"]]] if action == "goto" else cmd["points"]
                points = [[round(x, 2), round(y, 2)] for x, y in requested]
                plan = (points, cmd.get("loop", False))
                replacement = ((after.get("waypoints"), after.get("loop")) == plan
                               and (before["waypoints"], before.get("loop")) != plan)
            if state == target[action] and (state != old or replacement):
                # A retransmission queued before the same heartbeat confirms
                # one change. A second mission later has its own status index.
                if j not in used:
                    events.append({"from": old, "request": action, "to": state, "log_time_s": round(t, 3)})
                    used.add(j)
                break
            if state != old:
                break
            j += 1
    return events


class BagEvidence:
    def __init__(self):
        self.count = Counter()
        self.motion = defaultdict(list)
        self.shocks = []
        self.imu_samples = 0
        self.mission = []
        self.commands = []
        self.command_path = score_commands.CommandEvidence()
        self.command_stream = False
        self.drive = []
        self.teleop = []
        self.estop = []
        self.sim = []
        self.grid = None
        self.grid_t = -math.inf
        self.last = -math.inf
        self.warnings = []

    def observe(self, topic, ns, msg):
        t = ns / 1e9
        self.count[topic] += 1
        if topic in score_commands.TOPICS:
            self.command_path.observe(t, topic, msg)
            return
        self.last = max(self.last, t)
        if topic in (ODOM, TRUTH):
            tw, p = msg.twist.twist, msg.pose.pose.position
            speed, yaw = math.hypot(tw.linear.x, tw.linear.y), tw.angular.z
            if all(map(math.isfinite, (speed, yaw))):
                self.motion[topic].append((t, speed, yaw, p.x, p.y))
        elif topic == IMU:
            a = msg.linear_acceleration
            magnitude = math.hypot(a.x, a.y, a.z)
            if math.isfinite(magnitude) and msg.linear_acceleration_covariance[0] != -1:
                self.imu_samples += 1
                if magnitude > SHOCK_FORCE:
                    self.shocks.append(t)
        elif topic == "/map":
            if t >= self.grid_t:
                self.grid, self.grid_t = msg, t
        elif topic == ESTOP:
            self.estop.append((t, msg.data))
        elif topic == TELEOP:
            tw = (msg.linear.x, msg.linear.y, msg.angular.z)
            if all(map(math.isfinite, tw)):
                self.teleop.append((t, sum(map(abs, tw)) > 1e-3))
        else:
            try:
                data = json.loads(msg.data)
            except (ValueError, TypeError):
                return
            if not isinstance(data, dict):
                return
            if topic == MISSION:
                self.mission.append((t, data))
            elif topic == COMMAND:
                self.command_stream = True
                cmd = normalize_mission_command(data)
                if cmd:
                    self.commands.append((t, cmd))
            elif topic == DRIVE:
                self.drive.append((t, data))
            elif topic == SIM:
                self.sim.append((t, data))

    def motion_scores(self, card):
        topic = TRUTH if len(self.motion[TRUTH]) >= 2 else ODOM
        rows = sorted(self.motion[topic], key=lambda r: r[0])
        duration = stopped = turning = distance = 0.0
        for prev, nxt in zip(rows, rows[1:]):
            dt = nxt[0] - prev[0]
            if 0 < dt <= MOTION_GAP:
                duration += dt
                distance += prev[1] * dt
                if prev[1] < LINEAR_STILL:
                    if abs(prev[2]) < ANGULAR_STILL:
                        stopped += dt
                    else:
                        turning += dt
        if duration:
            for name, value in (("stopped_pct", 100 * stopped / duration),
                                ("turning_in_place_pct", 100 * turning / duration),
                                ("average_speed_mps", distance / duration)):
                put(card, name, value, topic + " observed intervals")
            card["observation"].update(motion_seconds=round(duration, 3),
                                       motion_gap_seconds=round(rows[-1][0] - rows[0][0] - duration, 3))
        if topic == TRUTH and rows and self.last - rows[-1][0] <= MOTION_GAP:
            if all(map(math.isfinite, rows[-1][3:5])):
                put(card, "final_distance_from_home_m", math.hypot(*rows[-1][3:5]), "final simulator pose in start frame")

    def score(self, card):
        card["observation"]["messages"] = dict(sorted(self.count.items()))
        card["observation"]["command_chain"] = self.command_path.score(self.drive, self.mission)
        self.motion_scores(card)
        if self.imu_samples:
            put(card, "imu_shock_events", episodes(self.shocks, SHOCK_GAP), IMU)
            card["observation"]["valid_imu_samples"] = self.imu_samples
        mission = sorted(self.mission, key=lambda r: r[0])
        if mission:
            t, last = mission[-1]
            card["observation"]["last_mission_state"] = last.get("state")
            if self.last - t <= 1.5:
                if finite(last.get("free_m2")):
                    put(card, "mapped_free_m2", last["free_m2"], MISSION)
                if (card["metrics"]["final_distance_from_home_m"] is None and xy(last.get("home"))
                        and xy(last.get("pose"))):
                    error = math.dist(last["pose"][:2], last["home"][:2])
                    put(card, "final_distance_from_home_m", error, "last estimated SLAM pose relative to mission home")
                state = last.get("state")
                if state == "RETURN":
                    card["observation"]["return_outcome"] = "in_progress"
                elif state in ("DONE", "FAILED"):
                    first = len(mission) - 1
                    while (first and mission[first - 1][1].get("state") == state
                           and mission[first][0] - mission[first - 1][0] <= 1.5):
                        first -= 1
                    end_t, end = mission[first]
                    previous = mission[first - 1] if first else None
                    if previous and previous[1].get("state") == "RETURN" and end_t - previous[0] <= 1.5:
                        card["observation"]["return_outcome"] = "reached" if state == "DONE" else "failed"
                        truth = min(self.motion[TRUTH], key=lambda r: abs(r[0] - end_t), default=None)
                        if truth and abs(truth[0] - end_t) <= MOTION_GAP:
                            put(card, "home_error_m", math.hypot(*truth[3:5]), "simulator pose at return terminal state")
                        elif xy(end.get("pose")) and xy(end.get("home")):
                            put(card, "home_error_m", math.dist(end["pose"][:2], end["home"][:2]),
                                "estimated SLAM pose at return terminal state")
        # Drive status is periodic. Silent event topics alone cannot establish
        # zero interventions. A moving teleop command provides an extra sample
        # between drive status messages. Repeated packets are one takeover.
        mt = [row[0] for row in mission]
        if self.command_stream and mission:
            changes = mission_interruptions(mission, mt, self.commands)
            put(card, "mission_interruptions", len(changes), "recorded mission requests confirmed by status change")
            card["observation"]["mission_interruptions"] = changes
        def active(t):
            i = bisect_right(mt, t) - 1
            return i >= 0 and t - mt[i] <= 1.5 and mission[i][1].get("state") in ACTIVE

        drive = [(t, d) for t, d in self.drive if isinstance(d.get("source"), str)
                 and type(d.get("estop")) is bool and active(t)]
        if drive:
            # The arbitrator latches teleop until a later nav packet. A teleop
            # zero/release alone is not a takeover. For old bags with no teleop
            # packets use the drive source, and label that coarser inference.
            if self.teleop:
                times = [t for t, moving in self.teleop if moving and active(t)]
                source = TELEOP
            else:
                times = [t for t, d in drive if d["source"] == "teleop"]
                source = DRIVE + " source"
            manual = episodes(times, 1.0)
            stops = [(t, d["estop"]) for t, d in self.drive if type(d.get("estop")) is bool]
            last_stop = False
            estops = 0
            for t, pressed in sorted(stops + self.estop, key=lambda r: r[0]):
                if pressed and not last_stop:
                    i = bisect_right(mt, t) - 1
                    # At 2 Hz the pause status can arrive just ahead of the
                    # corresponding drive heartbeat or latched E-STOP packet.
                    just_paused = (i > 0 and 0 <= t - mt[i] <= 1.5 and mt[i] - mt[i-1] <= 1.5
                                   and mission[i-1][1].get("state") in ACTIVE
                                   and mission[i][1].get("state") == "PAUSED"
                                   and "E-STOP" in (mission[i][1].get("detail") or ""))
                    if active(t) or just_paused:
                        estops += 1
                last_stop = pressed
            card["observation"]["intervention_events"] = {"teleop": manual, "estop": estops}
            put(card, "drive_interventions", manual + estops, source + " and rising E-STOP in active mission")
            interruptions = card["metrics"]["mission_interruptions"]
            if interruptions is not None:
                put(card, "interventions", manual + estops + interruptions, "drive interventions and mission interruptions")
        observed = sorted(self.sim, key=lambda r: r[0])
        counters = [(d.get("world_started_ns"), d.get("contacts")) for _, d in observed]
        if counters:
            card["observation"]["world"] = observed[-1][1].get("world")
            if (all(type(n) is int and n >= 0 for _, n in counters) and
                    all(a[0] == b[0] and a[1] <= b[1] for a, b in zip(counters, counters[1:]))
                    and len(counters) > 1 and self.last - observed[-1][0] <= 1.5):
                put(card, "contacts", counters[-1][1] - counters[0][1], SIM + " change between observed counters")
            else:
                card["warnings"].append("Contact counter missing, reset or stale.")
        card["warnings"].extend(self.warnings)


def put(card, key, value, source):
    if finite(value):
        card["metrics"][key] = round(value, 5)
        card["sources"][key] = source


def bag_files(path):
    if path.is_dir() and (path / "bag").is_dir():
        path = path / "bag"
    files = [path] if path.is_file() and path.suffix.lower() == ".mcap" else sorted(
        path.glob("*.mcap"), key=lambda p: [int(s) if s.isdigit() else s for s in re.split(r"(\d+)", p.name)])
    if not files:
        raise ValueError(f"No MCAP segments in {path}")
    return path, files


def bag_records(path, topics, begin, end, warnings):
    """Stream selected, decoded topics from all segments in file order."""
    uri, files = bag_files(path)
    try:
        from mcap.reader import NonSeekingReader
        from mcap.exceptions import EndOfFile
        from mcap_ros2.decoder import DecoderFactory
    except ImportError:
        try:
            import rosbag2_py
            from rclpy.serialization import deserialize_message
            from rosidl_runtime_py.utilities import get_message
        except ImportError as exc:
            raise ValueError("Install mcap and mcap-ros2-support or source your ROS 2 workspace.") from exc
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id="mcap"),
                    rosbag2_py.ConverterOptions("", ""))
        classes = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in topics}
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(classes)))
        while classes and reader.has_next():
            name, data, ns = reader.read_next()
            if (begin is None or ns >= begin) and (end is None or ns < end):
                yield name, ns, deserialize_message(data, classes[name])
        return
    for segment in files:
        with segment.open("rb") as f:
            reader = NonSeekingReader(f, decoder_factories=[DecoderFactory()], validate_crcs=True)
            # The 1.7 names state the endpoint inclusion explicitly. Older
            # releases in analysis workspaces implement the same half-open range.
            if "starting_at" in inspect.signature(reader.iter_decoded_messages).parameters:
                window = {"starting_at": begin, "ending_before": end}
            else:
                window = {"start_time": begin, "end_time": end}
            try:
                for _, channel, msg, obj in reader.iter_decoded_messages(
                        topics=topics, log_time_order=False, **window):
                    yield channel.topic, msg.log_time, obj
            except (EndOfFile, EOFError, struct.error) as exc:
                warnings.append(f"{segment.name}: partial MCAP ({type(exc).__name__}), scored readable samples.")


def read_bag(path, begin, end, need_map=False):
    evidence = BagEvidence()
    evidence.command_path.window_start_ns = begin
    topics = TOPICS + ("/map",) if need_map else TOPICS
    for name, ns, obj in bag_records(path, topics, begin, end, evidence.warnings):
        evidence.observe(name, ns, obj)
    return evidence


def apply_report(card, report):
    metrics = report["metrics"]
    checks = report.get("checks", {})
    for key in ("world", "scenario", "seed", "evaluation", "evidence_gaps", "truth_delivery"):
        if key in report:
            card["observation"][key] = report[key]
    card["observation"]["mission_checks"] = {k: checks[k] for k in
        ("goal_reached", "goal_error_m", "home_reached", "explore_completed") if k in checks}
    if finite(metrics.get("coverage")) and 0 <= metrics["coverage"] <= 1:
        put(card, "coverage_pct", metrics["coverage"] * 100, "scenario free-space truth comparison")
    put(card, "mapped_free_m2", metrics.get("mapped_free_m2"), "scenario final SLAM map")
    put(card, "final_distance_from_home_m", metrics.get("final_distance_from_home_m"), "scenario final simulator pose")
    for name in ("stop_time_fraction", "stop_time_fraction_outside_arrival", "motion_truth_coverage",
                 "motion_truth_missing_s", "hard_decelerations", "min_person_clearance_m", "time_to_goal_s"):
        put(card, name, metrics.get(name), "scenario truth and goal timing")
    events = report.get("mission_events") or []
    detail = re.sub(r"^\d\d:\d\d:\d\d\s+", "", str(events[-1])) if events else ""
    state = report.get("last_mission_state")
    outcome = return_result(detail)
    superseded = state in ("EXPLORE", "GOTO", "PATROL", "IDLE", "PAUSED") or detail in ("goal reached", "patrol finished")
    if state == "RETURN":
        outcome = "in_progress"
    elif superseded:
        outcome = None
    elif state != "FAILED" and any(checks.get(k) is True for k in (
            "home_reached", "battery_home_reached", "explore_completed", "home_reached_upright")):
        outcome = "reached"
    elif outcome is None and detail.startswith("returning home"):
        outcome = "in_progress"
    if state:
        card["observation"]["last_mission_state"] = state
    # Legacy bags may span more than one trial. Only inherit their endpoint
    # when the scenario declared the exact interval used to select bag messages.
    same_window = report.get("measurement_start_ns") is not None
    if not same_window or outcome == "in_progress" or superseded:
        card["metrics"]["home_error_m"] = None
        card["sources"].pop("home_error_m", None)
        card["observation"].pop("return_outcome", None)
    if outcome:
        card["observation"]["return_outcome"] = outcome
    if outcome in ("reached", "failed"):
        if finite(checks.get("home_error_m")):
            put(card, "home_error_m", checks["home_error_m"], "scenario endpoint ground truth")
        elif card["metrics"]["home_error_m"] is None:
            put(card, "home_error_m", metrics.get("final_distance_from_home_m"), "scenario terminal simulator pose")
    contact_gaps = any("contact" in str(gap).lower() for gap in report.get("evidence_gaps", []))
    if not contact_gaps and not ("no_contact" in checks and checks["no_contact"] is None):
        put(card, "contacts", metrics.get("contacts"), "scenario simulator counter")
    put(card, "estop_stop_time_s", checks.get("estop_stop_time_s"), "scenario E-STOP drill")


def launch_restarts(path):
    starts = defaultdict(set)
    with path.open(encoding="utf-8", errors="replace") as f:
        for line in f:
            m = re.search(r"\[([^\]]+)\]: process started with pid \[(\d+)\]", line)
            if m:
                starts[m[1]].add(m[2])
    return {node: len(pids) - 1 for node, pids in starts.items()}


def coverage_reference(card, evidence, path):
    """Free fraction of equally spaced, surveyed reachable cell centres."""
    reference = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(reference, dict) or not isinstance(reference.get("frame_id"), str):
        raise ValueError("Reference needs frame_id and reachable_xy_m.")
    cells = reference.get("reachable_xy_m")
    if not isinstance(cells, list) or not cells or not all(xy(p) and len(p) == 2 for p in cells):
        raise ValueError("reachable_xy_m must be a nonempty array of finite [x, y] cell centres.")
    if len({tuple(p) for p in cells}) != len(cells):
        raise ValueError("Duplicate centres in coverage reference.")
    grid = evidence.grid
    if grid is None:
        raise ValueError("No /map in the scored window for the supplied coverage reference.")
    if reference["frame_id"] != grid.header.frame_id:
        raise ValueError("Coverage reference frame differs from /map frame.")
    info = grid.info
    p, q = info.origin.position, info.origin.orientation
    angle = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    c, s = math.cos(angle), math.sin(angle)
    observed = 0
    for x, y in cells:
        dx, dy = x - p.x, y - p.y
        col = math.floor((c*dx + s*dy) / info.resolution)
        row = math.floor((-s*dx + c*dy) / info.resolution)
        if 0 <= row < info.height and 0 <= col < info.width:
            observed += 0 <= grid.data[row * info.width + col] <= 25
    card["observation"]["reference_cells"] = {"total": len(cells), "observed_free": observed, "path": str(path)}
    put(card, "coverage_pct", 100 * observed / len(cells), "final /map at registered reachable cell centres")


def score(path, bag=None, launch_log=None, reference=None):
    card = {"metrics": dict.fromkeys(METRICS), "sources": {}, "observation": {},
            "thresholds": {"stopped_below_mps": LINEAR_STILL, "turn_at_radps": ANGULAR_STILL,
                           "motion_max_interval_s": MOTION_GAP, "shock_above_mps2": SHOCK_FORCE,
                           "shock_merge_gap_s": SHOCK_GAP}, "warnings": []}
    report = None
    card["observation"]["command_chain"] = None
    begin = end = None
    trial_started = True
    if path.suffix.lower() == ".json":
        report = json.loads(path.read_text(encoding="utf-8-sig"))
        if not isinstance(report, dict) or not isinstance(report.get("metrics"), dict) or "scenario" not in report:
            raise ValueError("Expected rover_sim scenario JSON with metrics, or pass the run directory.")
        begin, end = report.get("measurement_start_ns"), report.get("measurement_end_ns")
        trial_started = not ("measurement_start_ns" in report and begin is None)
        if trial_started and (begin, end) != (None, None) and not (type(begin) is int and type(end) is int and begin < end):
            raise ValueError("Invalid scenario measurement window.")
        sibling_log = path.with_suffix(".launch.log")
        if launch_log is None and sibling_log.is_file():
            launch_log = sibling_log
        card["observation"]["report"] = str(path)
    elif bag:
        raise ValueError("--bag supplements a scenario JSON. Pass a single run directory to score a bag.")
    else:
        bag = path
    if reference and not bag:
        raise ValueError("--coverage-reference requires a bag with /map.")
    if bag and trial_started:
        evidence = read_bag(bag, begin, end, need_map=bool(reference))
        if not evidence.count:
            raise ValueError("No scoreable messages found in bag within the requested window.")
        if launch_log:
            evidence.command_path.launch(launch_log)
        evidence.score(card)
        if evidence.sim and evidence.count[TRUTH]:
            if __package__:
                from . import score_phantoms
            else:
                import score_phantoms
            audit = score_phantoms.audit(bag, begin, end, bag_records, card["warnings"])
            card["observation"]["depth_phantoms"] = audit
            for key, value in audit["metrics"].items():
                put(card, key, value, "capture-time simulator surface audit of /depth/collision")
        card["observation"].update(bag=str(bag), bag_window_ns=[begin, end] if begin is not None else "whole bag")
        if report and begin is None:
            card["warnings"].append("Legacy report has no absolute trial window. Bag metrics cover the whole recording.")
    if report:
        world = card["observation"].get("world")
        if bag and world and report.get("world") != world:
            raise ValueError(f"Scenario world {report.get('world')} differs from bag world {world}.")
        if trial_started:
            apply_report(card, report)
        else:
            card["observation"].update(evaluation=report.get("evaluation"), evidence_gaps=report.get("evidence_gaps"))
            card["warnings"].append("Scenario did not start a measurement window.")
    if reference and trial_started:
        coverage_reference(card, evidence, reference)
    if launch_log:
        counts = launch_restarts(launch_log)
        if counts:
            put(card, "node_restarts", sum(counts.values()), "repeat ROS launch process starts in supplied launch log")
            card["observation"].update(launch_log=str(launch_log), supervised_processes=len(counts),
                                       restarted_processes={k: v for k, v in counts.items() if v})
    reason = {
        "interventions": "Requires drive-intervention and mission-interruption evidence.",
        "drive_interventions": "Requires observed mission state and drive arbitration/stop status.",
        "mission_interruptions": "Requires the mission-command stream and periodic mission status.",
        "imu_shock_events": "Requires measured IMU specific force.",
        "contacts": "Requires an independent contact counter.",
        "coverage_pct": "Requires simulator coverage truth or a registered surveyed reachable-floor reference.",
        "home_error_m": "Requires a terminal return result with endpoint and home in the same frame.",
        "final_distance_from_home_m": "Requires a final pose and home in the same frame.",
        "node_restarts": "Requires a matching ROS launch log with supervised process starts.",
        "estop_stop_time_s": "Requires a timed E-STOP drill.",
        "mapped_free_m2": "Requires a final mapped-area observation.",
        **{key: "Requires D455 cloud, matching capture-time simulator truth, and footprint."
           for key in METRICS if key.startswith("depth_collision_phantom")},
    }
    card["unavailable"] = {key: reason.get(key, "Requires consecutive measured twist samples.")
                           for key, value in card["metrics"].items() if value is None}
    return card


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--bag", type=Path, help="corresponding MCAP run for a scenario JSON")
    parser.add_argument("--launch-log", type=Path, help="matching ROS launch log for process starts")
    parser.add_argument("--coverage-reference", type=Path,
                        help='surveyed equal-area reachable cell centres, e.g. {"frame_id":"map","reachable_xy_m":[[1,2],[1,3]]}')
    parser.add_argument("--output", type=Path, help="also save JSON at this path")
    args = parser.parse_args()
    try:
        card = score(args.run, args.bag, args.launch_log, args.coverage_reference)
        output = json.dumps(card, indent=2, allow_nan=False)
        if args.output:
            args.output.write_text(output + "\n", encoding="utf-8")
        print(output)
    except (ValueError, OSError, RuntimeError) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")


if __name__ == "__main__":
    main()
