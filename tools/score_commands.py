"""Attribute explicit command zeros from recorded evidence. No velocity is inferred from silence."""
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import math
import re

BEHAVIOR = "/cmd_vel/behavior_requested"
RAW = "/cmd_vel_nav"
AXIS = "/cmd_vel/axis_requested"
SMOOTH = "/cmd_vel_smoothed"
SELECT = "/cmd_vel/autonomy_selected"
FINAL = "/cmd_vel/nav"
RECOVERY = "/cmd_vel/escape"
ESCAPE_EVENT = "/rover/escape_event"
ROSOUT = "/rosout"
TWISTS = (BEHAVIOR, RAW, AXIS, SMOOTH, SELECT, FINAL, RECOVERY)
TOPICS = (*TWISTS, ESCAPE_EVENT, ROSOUT)
PAIR_S = .10
EVENT_S = .025
MIRROR_S = .015
ZERO = (0., 0., 0.)
HOLD = {"operator or mission stop", "drive unavailable", "teleop", "scan unavailable",
        "odometry unavailable", "costmap footprint unavailable", "mission inactive",
        "mission heartbeat expired", "invalid velocity", "changing motion axis"}
TERRAIN = {"obstacle", "leg_like", "riser", "drop", "steep_grade", "unobserved_edge",
           "depth footprint", "remembered drop", "floor support unavailable", "depth observations unavailable"}


def event_code(node, line):
    # Never copy freeform log text to the scorecard.
    if node == "escape":
        kind, sep, value = line.partition(": ")
        if not sep:
            return None
        if (kind == "autonomy held" and value in HOLD) or (kind == "terrain speed limit" and value in TERRAIN):
            return "selector", (kind + "_" + value).replace(" ", "_")
    if node == "controller_server":
        if "RegulatedPurePursuitController detected collision ahead" in line:
            return "source", "rpp_collision_ahead"
        if line == "Reached the goal!":
            return "source", "controller_goal_reached"
    if node == "behavior_server":
        m = re.fullmatch(r"(?:Running (wait|backup|spin)|(wait|backup|spin) completed successfully)", line)
        if m:
            return "source", "behavior_" + (m[1] + "_started" if m[1] else m[2] + "_completed")
    if node == "collision_monitor":
        if line.startswith("Robot to stop "):
            return "collision_monitor", "monitor_reported_stop"
        if line.startswith("Robot to approach ") or line.startswith("Robot to slowdown "):
            return "collision_monitor", "monitor_reported_slowdown"
        if line.startswith("Robot to continue normal operation"):
            return "collision_monitor", "monitor_resumed"
    return None


class CommandEvidence:
    def __init__(self):
        self.twists = defaultdict(list)
        self.invalid = Counter()
        self.events = defaultdict(list)
        self.window_start_ns = None

    def log(self, t, node, msg, source):
        code = event_code(node, msg)
        if code:
            self.events[code[0]].append((t, code[1], source))

    def launch(self, path):
        pattern = re.compile(r"\[(\d+\.\d+)\] \[(escape|controller_server|collision_monitor|behavior_server)\]: (.*)")
        with path.open(encoding="utf-8", errors="replace") as f:
            for line in f:
                match = pattern.search(line.rstrip())
                if match:
                    self.log(float(match[1]), match[2], match[3], "launch_log")

    def observe(self, t, topic, msg):
        if topic == ROSOUT:
            self.log(t, msg.name, msg.msg, "rosout")
        elif topic == ESCAPE_EVENT:
            self.log(t, "escape", msg.data, "escape_event")
        else:
            v = (msg.linear.x, msg.linear.y, msg.angular.z)
            if not all(map(math.isfinite, v)):
                self.invalid[topic] += 1
                v = None  # keep time boundary so an invalid request cannot inherit an older one
            self.twists[topic].append((t, v))

    def score(self, drive, mission):
        traces = {k: sorted(self.twists[k], key=lambda row:row[0]) for k in TWISTS}
        spans = [(rows[0][0], rows[-1][0]) for rows in traces.values() if rows]
        first = min((a for a, _ in spans), default=math.inf)
        last = max((b for _, b in spans), default=-math.inf)
        event_rows, diagnostic_sources = {}, {}
        for stage, events in self.events.items():
            # Prefer one recorded diagnostic stream per stage. Topics and launch
            # logs can contain identical emissions with slightly different clocks.
            selected = []
            for kind in ("escape_event","rosout","launch_log"):
                selected = sorted((t, code) for t, code, src in events if src == kind and first <= t <= last)
                if selected:
                    diagnostic_sources[stage] = kind
                    break
            event_rows[stage] = selected
        mr = sorted(mission, key=lambda x:x[0])
        mt = [t for t,_ in mr]

        def phase(t):
            i = bisect_right(mt,t)-1
            if i >= 0 and t-mt[i] <= 1.5 and mr[i][1].get("state") in (
                    "EXPLORE","GOTO","PATROL","RETURN","PAUSED","DONE","FAILED","IDLE"):
                return mr[i][1]["state"]
            return "unknown"

        stages = {}
        def compare(label, first, second, contexts=None, mirrors=None):
            reasons = event_rows.get(contexts, [])
            if contexts == "collision_monitor":
                reasons = [(t, c) for t, c in reasons if c == "monitor_reported_stop"]
            stages[label] = paired(traces[first], traces[second], reasons,
                                   mirrors or set(), phase)
            stages[label].update(input=first,output=second)

        compare("behavior_to_shared_nav", BEHAVIOR, RAW)
        behavior = stages["behavior_to_shared_nav"]
        # Other Nav2 publishers share this output, without publisher IDs in
        # a Twist bag. A temporal pair cannot establish a backup veto.
        behavior["shared_publisher_output"] = True
        behavior["temporal_moving_to_zero_candidates"] = behavior["moving_to_zero"]
        for key in ("moving_to_zero", "positive_x_to_zero", "zero_context", "zero_sequences", "by_mission"):
            behavior[key] = None
        compare("steering_projection", RAW, AXIS)
        if traces[AXIS]:
            compare("smoother", AXIS, SMOOTH)
        else:
            # Without the axis stream, an old bag cannot distinguish bypass
            # from an unrecorded active projection. Label the entire span.
            compare("nav_to_smoothed_span", RAW, SMOOTH)
        mirrors = mirrored_outputs(traces[SELECT], traces[RECOVERY])
        compare("selector", SMOOTH, SELECT, "selector", mirrors)
        compare("collision_monitor", SELECT, FINAL, "collision_monitor")
        topics = {topic: topic_counts(rows, self.invalid[topic]) for topic, rows in traces.items()}
        source = [(t, c) for t, c in event_rows.get("source", []) if not c.endswith("_started")]
        origin = match_context(source, [t for t,v in traces[RAW] if v == ZERO])
        return {"topics":topics, "stages":stages, "nav_source_zero_context":dict(origin) if traces[RAW] else None,
                "diagnostic_events_in_command_span":{stage:dict(Counter(c for _,c in rows)) for stage,rows in event_rows.items() if rows},
                "diagnostic_sources":diagnostic_sources,
                "drive_writes":drive_writes(drive, self.window_start_ns), "max_pair_s":PAIR_S,"diagnostic_match_s":EVENT_S,
                "recovery_mirror_match_s":MIRROR_S}


def topic_counts(rows, invalid):
    valid = len(rows) - invalid
    zeros = sum(v == ZERO for _, v in rows)
    comparable_edges = stopped_edges = 0
    for (t0, before), (t1, after) in zip(rows, rows[1:]):
        if 0 < t1 - t0 <= .25 and before is not None and after is not None:
            comparable_edges += 1
            stopped_edges += before != ZERO and after == ZERO
    return {"valid": valid, "invalid": invalid, "zero": zeros if valid else None,
            "moving": valid - zeros if valid else None, "moving_to_zero_edges": stopped_edges if comparable_edges else None}


def match_context(events, outputs):
    """Associate each emitted diagnostic at most once with the closest explicit zero."""
    matches = defaultdict(set)
    for stamp, code in events:
        idx = bisect_left(outputs, stamp)
        near = [i for i in (idx-1,idx) if 0 <= i < len(outputs) and abs(outputs[i]-stamp) <= EVENT_S]
        if not near:
            continue
        if len(near) == 2 and math.isclose(abs(outputs[near[0]]-stamp), abs(outputs[near[1]]-stamp), abs_tol=1e-9):
            continue
        best = min(near,key=lambda i:abs(outputs[i]-stamp))
        if ((best + 1 < len(outputs) and outputs[best+1] == outputs[best])
                or (best > 0 and outputs[best-1] == outputs[best])):
            continue
        matches[best].add(code)
    contexts = Counter()
    for i in range(len(outputs)):
        codes = matches.get(i)
        code = "unattributed"
        if codes:
            code = next(iter(codes)) if len(codes) == 1 else "conflicting_reports"
        contexts[code] += 1
    return contexts


def mirrored_outputs(rows, recovery):
    # Escape publishes selected first, then the matching recovery copy.
    # Exclude any compatible output if recorder ordering leaves the copy ambiguous.
    times = [t for t,_ in rows]
    indices = set()
    for t,v in recovery:
        if v is None:
            continue
        for i in range(bisect_left(times,t-MIRROR_S),bisect_right(times,t+MIRROR_S)):
            if rows[i][1] == v:
                indices.add(i)
    return indices


def paired(up, down, events, mirrors, phase):
    times = [t for t,_ in down]
    count, phases = Counter(), defaultdict(Counter)
    zero_stamps = []
    covered = 0.
    last_paired = None
    last_zero = None
    for i,(t,v) in enumerate(up):
        if v is None:
            last_paired = None
            last_zero = None
            continue
        if (i and t == up[i-1][0]) or (i+1 < len(up) and t == up[i+1][0]):
            count["ambiguous_input_time"] += 1
            last_paired = last_zero = None
            continue
        left = bisect_left(times,t)
        right = bisect_right(times,t+PAIR_S)
        if i+1 < len(up):
            right = min(right,bisect_left(times,up[i+1][0]))
        indices = range(left,right)
        outs = {down[j][1] == ZERO for j in indices if down[j][1] is not None}
        if not outs or any(down[j][1] is None for j in indices):
            count["unpaired"] += 1
        elif any(j in mirrors for j in indices):
            count["recovery_override_possible"] += 1
        elif len(outs) != 1:
            count["mixed_output_window"] += 1
        else:
            if last_paired is not None and t-last_paired <= PAIR_S:
                covered += t-last_paired
            last_paired = t
            count["paired"] += 1
            if v != ZERO:
                count["paired_moving"] += 1
                state = phases[phase(t)]
                state["paired_moving"] += 1
                if v[0] > 0:
                    count["paired_positive_x"] += 1
                if True in outs:
                    count["to_zero"] += 1
                    state["to_zero"] += 1
                    if v[0] > 0:
                        count["positive_x_to_zero"] += 1
                    zero_stamps.append(down[left][0])
                    if last_zero is None or t-last_zero > PAIR_S:
                        count["sequences"] += 1
                    last_zero = t
                    continue
            last_zero = None
            continue
        last_paired = None
        last_zero = None
    available = count["paired"] > 0
    return {"comparable_requests":count["paired"], "comparable_moving":count["paired_moving"] if available else None,
            "moving_to_zero":count["to_zero"] if available else None, "positive_x_to_zero":count["positive_x_to_zero"] if available else None,
            "comparable_positive_x":count["paired_positive_x"] if available else None,
            "zero_sequences":count["sequences"] if available else None,
            "zero_context":dict(match_context(events,zero_stamps)) if available else None,
            "by_mission":{state:{"comparable_moving":n["paired_moving"],"moving_to_zero":n["to_zero"]} for state,n in phases.items()},
            "observed_consecutive_pair_s":round(covered,3), "no_fresh_output":count["unpaired"],
            "mixed_output_windows":count["mixed_output_window"], "duplicate_input_times":count["ambiguous_input_time"],
            "possible_recovery_overrides":count["recovery_override_possible"]}


def drive_writes(rows, start_ns=None):
    # The old 5 Hz status contains arbitration and faults, not goal velocities.
    seen, states, reasons = set(), Counter(), Counter()
    nav = stopped = 0
    for t,status in sorted(rows,key=lambda row:row[0]):
        source = status.get("source")
        for flag in ("steering_aligning","estop","steering_blocked"):
            if status.get(flag):
                states[flag] += 1
        if status.get("ready") is False:
            states["drive_unavailable"] += 1
        if source in ("nav_timeout","teleop_timeout","teleop","invalid_command"):
            states[source] += 1
        write = status.get("wheel_write")
        if not isinstance(write,dict):
            continue
        stamp = write.get("stamp_ns")
        if (type(stamp) is not int or (start_ns is not None and stamp < start_ns)
                or not 0 <= t-stamp/1e9 <= .25 or stamp in seen
                or not isinstance(write.get("moving"),bool) or not isinstance(write.get("request_moving"),bool)):
            continue
        seen.add(stamp)
        if write.get("source") == "nav" and write["request_moving"]:
            nav += 1
            if not write["moving"]:
                stopped += 1
                reasons["steering_blocked" if write.get("steering_blocked") is True else "unattributed"] += 1
    return {"sampled_successful_writes":len(seen) if seen else None,
            "sampled_nav_moving":nav if seen else None,"nav_moving_to_zero":stopped if seen else None,
            "zero_context":dict(reasons) if seen else None, "status_reports":len(rows),
            "status_flags_per_report":dict(states) if rows else None}
