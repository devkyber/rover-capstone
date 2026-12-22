"""Attribute observed low-translation time from the recorded command chain."""

from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import math
import re

if __package__:
    from . import score_run
else:
    import score_run


COMMAND = score_run.score_commands
DRIVE, ESTOP, TRUTH = score_run.DRIVE, score_run.ESTOP, score_run.TRUTH
WHEELS = "/rover/wheel_states"
LIMIT = "/speed_limit"
FINAL_APPROACH = "/cmd_vel/final_approach"
TOPICS = (DRIVE, ESTOP, TRUTH, WHEELS, LIMIT, COMMAND.ESCAPE_EVENT)
COMMAND_FRESH_S = .25
STATUS_FRESH_S = 1.5
DIAGNOSTIC_S = 1.0
STILL = score_run.LINEAR_STILL

CAUSES = {
    "operator": "operator",
    "mission_paused": "mixed",
    "mission_localization_wait": "latency",
    "mission_reissue": "mixed",
    "final_approach": "logic",
    "nav2_zero": "unresolved",
    "nav2_no_path": "logic",
    "nav2_controller_failed": "logic",
    "nav2_goal_checker": "logic",
    "nav2_progress_checker": "mixed",
    "nav2_tf_unavailable": "latency",
    "planner_no_path": "logic",
    "planner_budget": "mixed",
    "recovery": "logic",
    "steering_alignment": "logic",
    "speed_limit": "logic",
    "selector_stale": "latency",
    "drive_command_timeout": "latency",
    "collision_stale_scan": "latency",
    "collision_stale_depth": "latency",
    "collision_stale_unknown": "latency",
    **{f"collision_{action}_{source}": "geometry" for action in ("stop", "slow")
       for source in ("scan", "depth", "unknown")},
    "unknown": "unresolved",
}
LAUNCH_LINE = re.compile(r"\[(\d+\.\d+)\] \[([\w/]+)\]: (.*)")
MONITOR_STALE = re.compile(r"\[(scan|depth)\]: Latest source .* Ignoring the source\.")
MONITOR_SOURCE = re.compile(r"\[([\w]+)\]: Creating (?:Scan|PointCloud|Range|Polygon)")
BEHAVIOR_START = re.compile(r"Running (backup|wait|spin|drive_on_heading)$")
BEHAVIOR_END = re.compile(r"(?:Canceling \w+|\w+ (?:failed|completed successfully))$")


class Trace:
    def __init__(self, rows=()):
        self.rows = rows
        self.stamps = [t for t, _ in rows]

    def last(self, t, age=math.inf, since=-math.inf):
        index = bisect_right(self.stamps, t) - 1
        if index >= 0 and self.stamps[index] >= since and t - self.stamps[index] <= age:
            return self.rows[index]
        return -math.inf, None

    def near(self, t, radius):
        return self.rows[bisect_left(self.stamps, t - radius):bisect_right(self.stamps, t + radius)]


def diagnostic(node, message):
    if node == "collision_monitor":
        if match := MONITOR_STALE.fullmatch(message):
            return "rejected", match[1]
        if match := MONITOR_SOURCE.fullmatch(message):
            if not message.endswith("Polygon"):
                return "monitor_source", match[1]
        if message.startswith("Robot to stop due to invalid source"):
            return "monitor_fault", True
        if message.startswith("Robot to "):
            return "monitor_fault", False
    elif node == "controller_server":
        if message.startswith(("Received a goal", "Passing new path", "Goal was canceled")):
            return "controller", None
        if message == "Reached the goal!":
            return "controller", "nav2_goal_checker"
        if "failed to make progress" in message.lower():
            return "controller", "nav2_progress_checker"
        if "transformPose:" in message or message.startswith("Unable to transform robot pose"):
            return "controller", "nav2_tf_unavailable"
        if any(text in message.lower() for text in ("path is empty", "received plan with zero length", "no path")):
            return "controller", "nav2_no_path"
        if any(text in message.lower() for text in ("optimizer fail", "no valid control",
                                                    "detected collision ahead", "failed to compute control")):
            return "controller", "nav2_controller_failed"
    elif node == "planner_server":
        if "exceeded maximum iterations" in message.lower() or "max iterations" in message.lower():
            return "planner", "planner_budget"
        if "failed to create plan" in message.lower():
            return "planner", "planner_no_path"
        if "failed to generate a valid path" in message.lower():
            return "planner_generic", "planner_no_path"
    elif node == "behavior_server":
        if BEHAVIOR_START.fullmatch(message):
            return "behavior", True
        if BEHAVIOR_END.fullmatch(message):
            return "behavior", False
    elif node == "escape":
        if message.startswith("escape ended:"):
            return "escape", False
        if ": sliding " in message:
            return "escape", True
        if message.startswith("autonomy held: "):
            reason = message.split(": ", 1)[1]
            cause = {
                "changing motion axis": "steering_alignment",
                "scan unavailable": "selector_stale",
                "odometry unavailable": "selector_stale",
                "mission heartbeat expired": "selector_stale",
            }.get(reason)
            return "selector", cause
        if message.startswith("terrain speed limit: "):
            return "selector", "speed_limit"
    return None


def log_event(events, t, node, message):
    if event := diagnostic(node.rsplit("/", 1)[-1], message):
        kind, reason = event
        events[kind].append((t, reason))


def launch_events(path, start, end):
    events = defaultdict(list)
    for t, node, message in launch_rows(path, start, end):
        log_event(events, t, node, message)
    return events


def launch_rows(path, start=-math.inf, end=math.inf):
    """ROS log clock from launch logs or journalctl prefixes (not wall-clock text)."""
    with path.open(encoding="utf-8", errors="replace") as stream:
        for line in stream:
            if match := LAUNCH_LINE.search(line.rstrip()):
                t = float(match[1])
                if start <= t <= end:
                    yield t, match[2].rsplit("/", 1)[-1], match[3]


def comparison_event(node, message):
    """Structured navigation evidence, without inferring unrecorded action results."""
    node = node.rsplit("/", 1)[-1]
    lower = message.lower()
    event = {"node": node, "message": message}
    if node == "mission" and (match := re.search(r"failed \(status (\d+)\)", message)):
        return {**event, "kind": "navigation_status", "status": int(match[1])}
    if node == "planner_server":
        if "failed to create plan" in lower:
            reason = ("start_lethal" if "starting point in lethal" in lower else
                      "no_valid_path" if "no valid path" in lower else "failed")
            return {**event, "kind": "planner", "result": reason}
        if "failed to generate a valid path" in lower:
            return {**event, "kind": "planner_abort", "result": "no_valid_path"}
    if node == "controller_server":
        if message == "Reached the goal!":
            result = "reached"
        elif message.startswith("Goal was canceled"):
            result = "cancelled"
        elif message.startswith("Received a goal"):
            result = "started"
        elif (diag := diagnostic(node, message)) and diag[1]:
            result = diag[1]
        elif "aborting handle" in lower and "follow_path" in lower:
            result = "aborted"
        else:
            return None
        return {**event, "kind": "controller", "result": result}
    if node == "collision_monitor" and message.startswith("Robot to "):
        action = message[len("Robot to "):].split()[0]
        return {**event, "kind": "monitor", "action": "resume" if action == "continue" else action}
    if node == "behavior_server":
        if (match := BEHAVIOR_START.fullmatch(message)):
            return {**event, "kind": "recovery", "behavior": match[1], "result": "started"}
        if (match := re.fullmatch(r"(backup|wait|spin|drive_on_heading) (failed|completed successfully)", message)):
            return {**event, "kind": "recovery", "behavior": match[1],
                    "result": "failed" if match[2] == "failed" else "completed"}
        if message.startswith("Canceling "):
            return {**event, "kind": "recovery", "behavior": message.split()[-1], "result": "cancelled"}
    if node == "escape":
        if (match := re.search(r"(?:toward|backing) (-?\d+(?:\.\d+)?) deg", message)):
            return {**event, "kind": "escape", "heading_body_deg": float(match[1]),
                    "result": "started" if ": sliding " in message else "heading_selected"}
        if message.startswith("escape ended:"):
            return {**event, "kind": "escape", "result": message.split(": ", 1)[-1]}
    return None


def planar(command):
    return None if command is None else math.hypot(*command[:2])


def low(command):
    return command is not None and planar(command) < STILL


def translating(command):
    return command is not None and planar(command) >= STILL


def mission_windows(rows, goal_xy, end):
    """Keep a known target through an explicitly reported hold or pause."""
    goal = None
    previous = {}
    previous_t = -math.inf
    goal_since = -math.inf
    reissue_at = -math.inf
    for i, (t, status) in enumerate(rows):
        state, detail = status["state"], str(status.get("detail", "")).lower()
        fresh = t - previous_t <= STATUS_FRESH_S
        waiting = "waiting for fresh scans" in detail or "waiting for post-flip localization" in detail
        reissue = "reissued the interrupted goal" in detail
        target = goal_xy(status)
        if state == "PAUSED" and score_run.xy(status.get("goal")):
            target = tuple(status["goal"][:2])
        if not target and fresh and (state == "PAUSED" or
                                    (state == previous.get("state") and (waiting or reissue))):
            target = goal
        if not fresh or target != goal or state != previous.get("state"):
            goal_since = t
            reissue_at = -math.inf
        if reissue and previous.get("detail") != status.get("detail"):
            reissue_at = t
        if target:
            end_t = min(rows[i + 1][0] if i + 1 < len(rows) else end, t + STATUS_FRESH_S)
            if end_t > t:
                yield t, end_t, goal_since, status, waiting, reissue_at
        previous_t, previous, goal = t, status, target


class Attribution:
    def __init__(self, rows, events):
        self.topics = {topic: Trace(rows.get(topic, ())) for topic in (*COMMAND.TWISTS, DRIVE, ESTOP, LIMIT, WHEELS)}
        self.events = {kind: Trace(sorted(series, key=lambda row: row[0])) for kind, series in events.items()}
        self.empty = Trace()
        self.monitor_sources = {source for _, source in self.events.get("monitor_source", self.empty).rows}

    def topic(self, name, t, age=COMMAND_FRESH_S):
        return self.topics.get(name, self.empty).last(t, age)

    def event(self, name, t, age=DIAGNOSTIC_S, since=-math.inf):
        return self.events.get(name, self.empty).last(t, age, since)

    def action(self, name, t, since):
        trace = self.events.get(name, self.empty)
        stamp, active = trace.last(t, since=since)
        next_index = bisect_right(trace.stamps, t)
        ended = next_index < len(trace.rows) and trace.rows[next_index][1] is False
        # A matched end brackets the action. An unclosed start only
        # supports the onset unless a command from the action is fresh.
        return active and (ended or t - stamp <= DIAGNOSTIC_S)

    def collision(self, t, final):
        selected = self.topic(COMMAND.SELECT, t, COMMAND.PAIR_S)[1]
        if not (translating(selected) and low(final)):
            return None
        if final != COMMAND.ZERO:
            # Humble scales the whole Twist. Reject nearby nonzero samples
            # that could not have come from this selected command.
            axis = max(range(2), key=lambda index: abs(selected[index]))
            scale = final[axis] / selected[axis]
            if not (0 < scale < 1 and all(math.isclose(b, a * scale, abs_tol=1e-6)
                                           for a, b in zip(selected, final))):
                return None
        rejected = {name for _, name in self.events.get("rejected", self.empty).near(t, COMMAND.EVENT_S)}
        if final == COMMAND.ZERO and self.event("monitor_fault", t + COMMAND.EVENT_S,
                                                2 * COMMAND.EVENT_S)[1] is True:
            return "collision_stale_" + (next(iter(rejected)) if len(rejected) == 1 else "unknown")
        source = self.monitor_sources - rejected
        source = next(iter(source)) if (self.monitor_sources == {"scan", "depth"}
                                        and len(rejected) == 1) else "unknown"
        return f'collision_{"stop" if final == COMMAND.ZERO else "slow"}_{source}'

    def cause(self, t, window, turning):
        _, _, since, mission, waiting, reissue_at = window
        drive = self.topic(DRIVE, t, .5)[1] or {}
        _, estop = self.topic(ESTOP, t, math.inf)
        if drive.get("estop", estop) is True or mission.get("estop") is True or drive.get("source") == "teleop":
            return "operator"
        if mission["state"] == "PAUSED":
            return "operator" if mission.get("pause_cause") == "operator" else "mission_paused"

        final_t, final = self.topic(COMMAND.FINAL, t)
        if cause := self.collision(final_t, final):
            return cause
        selected_t, selected = self.topic(COMMAND.SELECT, t)
        smooth = self.topic(COMMAND.SMOOTH, selected_t, COMMAND.PAIR_S)[1]
        if low(selected) and translating(smooth):
            if cause := self.event("selector", selected_t + COMMAND.EVENT_S, since=since)[1]:
                return cause
        if translating(final):
            wheel = self.topic(WHEELS, t)[1]
            radius = drive.get("wheel_radius")
            wheel_aligning = (wheel is not None and score_run.finite(radius) and radius > 0
                              and wheel[0] >= .1 and wheel[1] * radius < STILL and not turning)
            if drive.get("steering_aligning") or drive.get("steering_blocked") or wheel_aligning:
                return "steering_alignment"
        if not translating(final):
            if waiting:
                return "mission_localization_wait"
            if t - reissue_at <= DIAGNOSTIC_S:
                return "mission_reissue"
        if str(mission.get("detail", "")).lower() == "precise final approach" or mission.get("goal_settling") is True:
            return "final_approach"
        if (self.topic(COMMAND.RECOVERY, t)[1] not in (None, COMMAND.ZERO)
                or self.topic(COMMAND.BEHAVIOR, t)[1] not in (None, COMMAND.ZERO)
                or self.action("behavior", t, since) or self.action("escape", t, since)):
            return "recovery"

        raw_t, raw = self.topic(COMMAND.RAW, t)
        if not translating(raw) and not translating(final):
            controller_t, controller = self.event("controller", t, since=since)
            if controller and (raw is None or raw_t >= controller_t - COMMAND.EVENT_S):
                return controller
            planner_t, planner = self.event("planner", t, since=since)
            generic_t, generic = self.event("planner_generic", t, since=since)
            # The generic abort follows the plugin-specific reason.
            if planner and planner_t >= generic_t - .1 and planner_t > controller_t:
                return planner
            if generic and generic_t > controller_t:
                return generic
            limit = self.topic(LIMIT, t, math.inf)[1]
            if raw not in (None, COMMAND.ZERO) and limit and not limit[0] and 0 < limit[1] <= STILL:
                return "speed_limit"
        if drive.get("source") == "nav_timeout":
            return "drive_command_timeout"
        if raw == COMMAND.ZERO and not translating(final):
            return "nav2_zero"
        return "unknown"


def attribute(rows, events, motion_topic, start, end, goal_xy):
    windows = list(mission_windows(rows.get(score_run.MISSION, ()), goal_xy, end))
    window_ends = [window[1] for window in windows]
    attribution = Attribution(rows, events)
    buckets = defaultdict(Counter)
    observed = turning = capped = 0.
    output_context = Counter()
    motion = rows.get(motion_topic, ())
    for (t, velocity), (next_t, _) in zip(motion, motion[1:]):
        if velocity is None or not 0 < next_t - t <= score_run.MOTION_GAP:
            continue
        for index in range(bisect_right(window_ends, t), len(windows)):
            window = windows[index]
            if window[0] >= next_t:
                break
            left, right = max(t, window[0]), min(next_t, window[1])
            observed += right - left
            if not low(velocity):
                continue
            is_turning = abs(velocity[2]) >= score_run.ANGULAR_STILL
            turning += (right - left) if is_turning else 0.
            while left < right:
                second = math.floor(left - start)
                boundary = start + second + 1
                # Epoch floats can round an exact boundary to the prior bin.
                if boundary <= left:
                    second += 1
                    boundary += 1
                stop = min(right, boundary)
                t_sample = (left + stop) / 2
                cause = attribution.cause(t_sample, window, is_turning)
                buckets[second][cause] += stop - left
                final = attribution.topic(COMMAND.FINAL, t_sample)[1]
                context = "moving" if translating(final) else "low" if final is not None else "no_fresh_sample"
                output_context[context] += stop - left
                limit = attribution.topic(LIMIT, t_sample, math.inf)[1]
                if limit and limit[1] > 0:
                    capped += stop - left
                left = stop

    seconds = []
    totals = Counter()
    for second, weights in sorted(buckets.items()):
        # Prefer documented evidence to unknown on an exact tie.
        primary = min(weights, key=lambda name: (-weights[name], name == "unknown", name))
        duration = sum(weights.values())
        seconds.append({"time_s": second, "low_speed_s": duration, "primary": primary,
                        "evidence_s": dict(weights)})
        totals[primary] += duration
    low_s = sum(totals.values())
    classes = Counter()
    for cause, duration in totals.items():
        classes[CAUSES[cause]] += duration
    return {
        "motion_topic": motion_topic if motion else None,
        "target_s": sum(right - left for left, right, *_ in windows),
        "observed_s": observed,
        "low_speed_s": low_s if observed else None,
        "rotating_low_speed_s": turning if observed else None,
        "speed_limit_active_low_speed_s": capped if rows.get(LIMIT) and observed else None,
        "monitor_output_during_low_speed_s": dict(output_context) if rows.get(COMMAND.FINAL) and observed else None,
        "causes": {cause: {"seconds": duration, "pct": 100 * duration / low_s, "class": CAUSES[cause]}
                   for cause, duration in totals.most_common()},
        "classes_s": dict(classes),
        "seconds": seconds,
    }
