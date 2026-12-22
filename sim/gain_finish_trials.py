#!/usr/bin/env python3
"""Matched MissionNode trials for low-gain termination and doorway retention.

    python3 sim/gain_finish_trials.py --seeds 7 23 41 --output logs/gain-finish.json

Requires a sourced Humble workspace. Uses actual mission callbacks, synthetic
occupancy messages and an ideal navigator on an observed convex floor. An
unmapped temporary barrier blocks the first approach. It clears at 65 s, so
a patient return to the viewpoint can reveal the ground-truth alcove or room.
"""
import argparse
from array import array
import json
import math
import os
from pathlib import Path
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid
from rclpy.task import Future
from std_msgs.msg import String

from rover_autonomy import mission_node, mission_policy, mission_state
from rover_autonomy.frontier_gain import remaining_gain_m2


class Room:
    res = .1
    speed = .15
    opens_s = 65.

    def __init__(self, seed, case):
        rng = np.random.default_rng(seed)
        self.grid = np.full((60, 90), 100, np.int8)
        self.grid[5:55, 5:55] = 0
        self.xy = np.array([rng.uniform(1., 1.7), rng.uniform(2., 4.)])
        self.barrier_x = rng.uniform(3.45, 3.75)
        centres = [18, 42] if case == "two_alcoves" else [30]
        self.patches = []
        for centre in centres:
            centre += int(rng.integers(-2, 3))
            half = int(rng.integers(6, 8))
            depth = int(rng.integers(22, 28)) if case == "doorway" else (3 if case == "two_alcoves" else 4)
            region = np.s_[centre-half:centre+half, 55:55+depth]
            self.grid[region] = -1
            self.patches.append((self.res*centre, region))
        self.free_cells = int((self.grid < 65).sum())
        self.distance = 0.
        self.blocked_since = None

    def map_message(self, t):
        for y, region in self.patches:
            # A local observation through the aperture reveals its connected
            # patch once the rover can see inside. No update while behind the barrier.
            if self.xy[0] >= 4.15 and abs(self.xy[1] - y) <= .85:
                self.grid[region] = 0
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp.sec = int(t)
        msg.info.resolution = self.res
        msg.info.height, msg.info.width = self.grid.shape
        msg.info.origin.orientation.w = 1.
        msg.data = array("b", self.grid.tobytes())
        return msg

    def move(self, goal, t):
        delta = np.array(goal[:2]) - self.xy
        dist = float(np.linalg.norm(delta))
        step = min(dist, .5 * self.speed)
        target = self.xy + delta * (step / dist) if dist else self.xy
        if target[0] > self.barrier_x and t < self.opens_s:
            if self.blocked_since is None:
                self.blocked_since = t
            if t - self.blocked_since >= 3.:
                self.blocked_since = None
                return GoalStatus.STATUS_ABORTED
            return None
        self.blocked_since = None
        col, row = np.floor(target / self.res).astype(int)
        assert self.grid[row, col] == 0, "navigator left observed free floor"
        self.xy = target
        self.distance += step
        return GoalStatus.STATUS_SUCCEEDED if dist <= step else None


def run(seed, case, policy):
    room = Room(seed, case)
    node = mission_node.MissionNode()
    node.explore_policy = policy
    node._lookup_pose = lambda: (*room.xy, 0.)
    clock_s = 0.
    nav_events = []
    returns = []
    potential = None
    at_plateau = None
    initial_pose = tuple(room.xy)
    transport = node.nav
    completion = None

    def accept(request):
        nonlocal completion
        completion = Future()
        def cancel():
            completion.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        handle = SimpleNamespace(accepted=True, get_result_async=lambda: completion, cancel_goal_async=cancel)
        room.blocked_since = None
        p = request.pose.pose.position
        nav_events.append({"t": clock_s, "state": node.state, "event": "send", "goal": [p.x, p.y]})
        accepted = Future()
        accepted.set_result(handle)
        return accepted

    record = node.decide

    def decision(action, reason, **fields):
        if reason.startswith("return home"):
            returns.append({"t": clock_s, "reason": reason, "inputs": fields.get("inputs")})
        record(action, reason, **fields)

    node.nav = SimpleNamespace(server_is_ready=lambda: True, send_goal_async=accept)
    node.decide = decision
    clock = SimpleNamespace(monotonic=lambda: clock_s, strftime=time.strftime)
    ready = String(data='{"ready":true,"estop":false}')
    try:
        with (patch.object(mission_node, "time", clock), patch.object(mission_policy, "time", clock),
              patch.object(mission_state, "time", clock)):
            node._on_drive(ready)
            node.home = (*room.xy, 0.)
            node._on_command(String(data='{"action":"explore"}'))
            for tick in range(800):
                clock_s = .5 * tick
                if node.goal:
                    result = room.move(node.goal, clock_s)
                    if result is not None:
                        completion.set_result(SimpleNamespace(status=result))
                        nav_events.append({"t": clock_s, "state": node.state, "event":
                            "aborted" if result == GoalStatus.STATUS_ABORTED else "arrived"})
                if tick % 4 == 0:
                    node._on_map(room.map_message(clock_s))
                node._on_drive(ready)
                node._on_battery(String(data='{"status":"ok","battery":{"soc":0.9}}'))
                node.localization.report = (node.get_clock().now().nanoseconds * 1e-9, "ok", "ok")
                node._tick()
                if potential is None and node.map_frontiers:
                    potential = remaining_gain_m2(room.grid, room.res, (0., 0.), node.map_frontiers)
                if at_plateau is None and node.gain_history.plateau and node.frontier_visits:
                    at_plateau = {"t": clock_s, "state": node.state, "attempted": len(node.frontier_visits),
                                  "frontiers": len(node.map_frontiers),
                                  "visible_unknown_m2": round(remaining_gain_m2(
                                      room.grid, room.res, (0., 0.), node.map_frontiers), 3)}
                if node.state in ("DONE", "FAILED"):
                    break
            return {"seed": seed, "case": case, "policy": policy, "start_xy": list(initial_pose),
                    "barrier_x": room.barrier_x, "first_potential_m2": round(potential, 3) if potential is not None else None,
                    "first_attempted_plateau": at_plateau, "return": returns[-1] if returns else None,
                    "nav_events": nav_events, "finish_s": clock_s, "state": node.state, "detail": node.detail,
                    "travel_m": round(room.distance, 3), "home_error_m": round(math.dist(node.home[:2], room.xy), 3),
                    "floor_observed_pct": round(100 * int((room.grid == 0).sum()) / room.free_cells, 3)}
    finally:
        transport.destroy()
        node.destroy_node()


def paired_control_passes(legacy, candidate):
    """Check outcome, observed goal history before divergence, and terminal pose."""
    plateau = candidate["first_attempted_plateau"]
    if not plateau or any(row["state"] != "DONE" or row["detail"] != "home reached"
                          or row["home_error_m"] > .15 for row in (legacy, candidate)):
        return False
    def before(row):
        return [e for e in row["nav_events"] if e["t"] < plateau["t"]]
    if before(candidate) != before(legacy):
        return False
    low = candidate["return"]["reason"].endswith("low gain at previously attempted frontiers")
    if legacy["case"] == "doorway":
        return (not low and candidate["nav_events"] == legacy["nav_events"]
                and candidate["floor_observed_pct"] == legacy["floor_observed_pct"] == 100.)
    return (low and candidate["return"]["t"] >= plateau["t"] and candidate["finish_s"] < legacy["finish_s"]
            and candidate["floor_observed_pct"] < legacy["floor_observed_pct"] == 100.)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 23, 41])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "189")
    rclpy.init(args=[])
    rows = []
    try:
        for seed in args.seeds:
            for case in ("alcove", "two_alcoves", "doorway"):
                legacy = run(seed, case, "legacy")
                rows.append(legacy)
                for policy in ("gain", "budget_and_gain"):
                    candidate = run(seed, case, policy)
                    candidate["paired_control_passed"] = paired_control_passes(legacy, candidate)
                    rows.append(candidate)
    finally:
        rclpy.shutdown()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    for row in rows:
        reason = row["return"]["reason"] if row["return"] else "no return"
        print(row["seed"], row["case"], row["policy"], row["first_potential_m2"],
              row["finish_s"], row["floor_observed_pct"], row["state"], reason)
    if any(row.get("paired_control_passed") is False for row in rows):
        raise SystemExit("See failing control pairs in the saved receipt")


if __name__ == "__main__":
    main()
