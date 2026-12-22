"""Replay the explore budget and gain tests on recorded SLAM, pose and battery.

Run from a source checkout with numpy, scipy, mcap and mcap-ros2-support.
The first changed decision is counterfactual; subsequent vehicle motion is unknown.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_autonomy"))
from rover_autonomy.explore_budget import (BudgetDefaults, GainWindow, PlannedLeg, ReturnRoutes, TravelledReturn,
                                           attempted_frontiers, remember_attempt, travel_budget, trip_costs)
from rover_autonomy.frontier import connected_free, find_frontiers, interior_viewpoints
from rover_autonomy.frontier_gain import LOW_REMAINING_M2, remaining_gain_m2


def replay(path, soc_start=None):
    gain = GainWindow()
    trail, defaults = TravelledReturn(), BudgetDefaults()
    visits, recently_reached, results, durations = [], [], {}, []
    battery = status = grid = routes = plan = None
    revision = last_grid = battery_until = None
    last_state = first_soc = missing_since = None
    goal_stamp_ns = 0
    last_target, reached_count = None, 0
    began = None
    sizes = []
    with path.open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        start = reader.get_summary().statistics.message_start_time
        topics = ["/map", "/plan", "/rover/battery", "/rover/mission_status", "/rover/decision"]
        for _, ch, rec, m in reader.iter_decoded_messages(topics=topics):
            t = (rec.log_time - start) * 1.e-9
            if ch.topic == "/map":
                res, pos = m.info.resolution, m.info.origin.position
                origin = (pos.x, pos.y)
                grid = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
                revision = rec.log_time
                map_stamp = (m.header.stamp.sec, m.header.stamp.nanosec)
                continue
            if ch.topic == "/plan":
                stamp = m.header.stamp
                age = (rec.log_time - (stamp.sec * 10**9 + stamp.nanosec)) * 1e-9
                plan = None
                stamp_ns = stamp.sec * 10**9 + stamp.nanosec
                if stamp_ns >= goal_stamp_ns and m.header.frame_id == "map" and -.05 <= age <= 2.5:
                    plan = PlannedLeg.from_points([(p.pose.position.x, p.pose.position.y) for p in m.poses],
                                                  t - max(age, 0.))
                continue
            if ch.topic == "/rover/battery":
                packet = json.loads(m.data)
                battery = packet.get("battery") if packet.get("status") == "ok" else None
                battery_until = t + 1.5 - packet.get("age_ms", 0) / 1000.
                if battery and soc_start is not None and "soc" in battery:
                    if first_soc is None:
                        first_soc = battery["soc"]
                    battery["soc"] += soc_start - first_soc
                continue
            if ch.topic == "/rover/decision":
                if m.action == "go" and m.reason == "frontier":
                    last_target = (m.goal.pose.position.x, m.goal.pose.position.y)
                    goal_stamp_ns = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
                    plan = None
                continue
            status = json.loads(m.data)
            if last_state == "EXPLORE" and status["state"] == "RETURN":
                results.setdefault("recorded_return", {"t_s": round(t, 2), "free_m2": status["free_m2"]})
            last_state = status["state"]
            if last_state != "EXPLORE" or grid is None or not status.get("pose") or not status.get("home"):
                continue
            if began is None:
                began = t
                reached_count = status.get("reached", 0)
            for blacklisted in status.get("blacklist", []):
                remember_attempt(visits, blacklisted[:2])
            if status.get("reached", 0) > reached_count:
                remember_attempt(visits, last_target)
                if last_target:
                    recently_reached.append((*last_target, t + 30.))
            reached_count = status.get("reached", 0)
            pose, home = status["pose"][:2], status["home"][:2]
            if revision != last_grid:
                tick = time.perf_counter()
                routes = ReturnRoutes(grid, res, origin, .30)
                component = connected_free(grid, res, origin, pose)
                all_frontiers = [] if component is None else find_frontiers(
                    grid, res, origin, pose, .45, .30, reachable=component,
                    viewpoints=interior_viewpoints(grid, res, .36))
                area = 0 if component is None else float(component.sum()) * res**2
                visible_unknown_m2 = None
                last_grid = revision
                durations.append(time.perf_counter()-tick)
                sizes.append(grid.size)
            plateau = gain.observe(map_stamp, t, area, defaults.minimum_gain_m2, defaults.gain_window_s)
            if (plateau and not status.get("goal") and attempted_frontiers(all_frontiers, visits)
                    and "low_gain" not in results):
                if visible_unknown_m2 is None:
                    visible_unknown_m2 = remaining_gain_m2(grid, res, origin, all_frontiers)
                label = "low_gain" if visible_unknown_m2 <= LOW_REMAINING_M2 else "retry_for_remaining_gain"
                results.setdefault(label, {"t_s": round(t, 2), "free_m2": status["free_m2"],
                                           "remaining_frontiers": len(all_frontiers),
                                           "visible_unknown_m2": round(visible_unknown_m2, 3),
                                           "low_remaining_m2": LOW_REMAINING_M2})
            available, source = travel_budget(battery if battery_until and t < battery_until else None,
                                              .2, 3.55, defaults.metres_per_soc, defaults.metres_per_volt)
            if available is None:
                continue
            # Recompute the candidate set. Station status truncates it to 12
            # and older missions used different frontier viewpoints.
            recently_reached = [r for r in recently_reached if r[2] > t]
            excluded = list(status.get("blacklist", [])) + [r[:2] for r in recently_reached]
            candidates = [f for f in all_frontiers if not any(
                math.hypot(f.x-x, f.y-y) < .6 for x, y in excluded)]
            trip = trip_costs(routes, home, pose, candidates, status.get("goal"), defaults.detour_factor,
                              trail, t, plan)
            sample = {"t_s": round(t, 2), "free_m2": status["free_m2"], "battery_input": source,
                      "available_m": round(available, 2),
                      "home_path_m": round(trip.home_m, 2) if math.isfinite(trip.home_m) else None,
                      "home_path_source": trip.home_source}
            following = trip.active_goal_m is not None and trip.active_goal_m <= available
            if (not math.isfinite(trip.home_m)
                    or (not following and not any(c <= available for c in trip.required_m)
                        and (trip.active_goal_m == math.inf
                             or (candidates and not any(map(math.isfinite, trip.required_m)))))):
                if missing_since is None:
                    missing_since = t
                if t - missing_since >= defaults.route_grace_s:
                    results.setdefault("route_unavailable", sample)
            else:
                missing_since = None
            if math.isfinite(trip.home_m) and defaults.detour_factor * trip.home_m >= available:
                results.setdefault("reserve_home", sample)
            if (trip.required_m and not following and math.isfinite(min(trip.required_m))
                    and min(trip.required_m) > available):
                results.setdefault("no_affordable_candidate", sample)
    return {"bag": path.name, "counterfactual_initial_soc": soc_start,
            "recorded_explore_start_s": began, "events_on_recorded_trajectory": results,
            "maps_evaluated": len(sizes), "largest_map_cells": max(sizes, default=None),
            "map_rebuild_and_frontier_p95_ms": round(float(np.percentile(durations, 95))*1000, 2)
            if durations else None}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--initial-soc", type=float, help="offset recorded SoC for a low-charge replay")
    args = parser.parse_args()
    print(json.dumps(replay(args.bag, args.initial_soc), indent=2, allow_nan=False))
