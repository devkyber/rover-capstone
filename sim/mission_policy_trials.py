"""Run the production mission manager against a seeded planar lab and ideal navigator.

Requires a sourced rover Humble workspace and SciPy. Runs on localhost with a
simulated clock for mission deadlines. No NavigateToPose request is transmitted.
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
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.task import Future
from rclpy.time import Time
from scipy.sparse.csgraph import dijkstra
from std_msgs.msg import String
import yaml

from rover_autonomy import frontier, mission_node, mission_policy
from rover_autonomy.explore_budget import ReturnRoutes
from rover_autonomy.frontier_gain import visible_gain
from rover_autonomy.frontier_tour import ClusterTour, observed_footprints
from rover_sim.world import World


class Lab:
    def __init__(self, spec, seed):
        self.world = World(dict(spec, people=[]))
        self.res = .1
        bounds = (0., 0., *self.world.size)
        self.free = self.world.free_area_mask(self.res, bounds)
        self.drivable = self.world.free_area_mask(self.res, bounds, robot_radius=.30)
        self.known = np.full(self.free.shape, -1, np.int8)
        self.rng = np.random.default_rng(seed)
        self.xy = tuple(self.world.start[:2])
        self.yaw = self.world.start[2]
        self.steps = []
        self.travel = 0.

    def scan(self, t):
        # A level 360-degree lidar, 3.2 m usable range, seeded missing rays.
        angles = np.arange(180) * math.tau / 180 + self.rng.uniform(0, .025)
        angles = angles[self.rng.random(len(angles)) > .03]
        delta = np.column_stack((np.cos(angles), np.sin(angles)))
        hits = self.world.cast(self.xy, angles, 3.2)
        ranges = np.arange(0., 3.21, self.res/2)
        visible = ranges[None, :] <= np.minimum(hits[:, None] + self.res/2, 3.2)
        coords = np.floor((self.xy + ranges[None, :, None] * delta[:, None, :]) / self.res).astype(int)
        j, i = coords[visible].T
        h, w = self.known.shape
        valid = (j >= 0) & (j < w) & (i >= 0) & (i < h)
        i, j = i[valid], j[valid]
        self.known[i, j] = np.where(self.free[i, j], 0, 100)
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp.sec = "map", int(t)
        msg.info.height, msg.info.width, msg.info.resolution = h, w, self.res
        msg.info.origin.orientation.w = 1.
        msg.data = array("b", self.known.tobytes())
        return msg

    def plan(self, goal):
        # The ideal navigator only enters currently observed, footprint-clear
        # cells. It accepts a reachable cell within its positional tolerance.
        graph = ReturnRoutes(np.where(self.drivable, self.known, 100), self.res, (0, 0), 0.)
        cells = np.argwhere(graph.ids >= 0)
        if not len(cells):
            return None
        xy = (cells[:, ::-1] + .5) * self.res
        near = np.linalg.norm(xy - self.xy, axis=1)
        start = int(np.argmin(near))
        if near[start] > .15:
            return None
        dist, prev = dijkstra(graph.graph, indices=start, unweighted=True, return_predecessors=True)
        near = np.where(np.isfinite(dist), np.linalg.norm(xy - goal[:2], axis=1), np.inf)
        index = int(np.argmin(near))
        if near[index] > .15:
            return None
        steps = []
        while index != start:
            steps.append(tuple(xy[index]))
            index = int(prev[index])
        return steps


def run(spec, seed, policy, initial_soc, alt_viewpoints=False, selection="legacy", world_name="lab",
        footprint_radius=None):
    lab = Lab(spec, seed)
    node = mission_node.MissionNode()
    node.explore_policy = policy
    node.explore_alt_viewpoints = alt_viewpoints
    node.frontier_selection = selection
    if footprint_radius is not None:
        node.frontier_footprint_radius = footprint_radius
    node.event = lambda msg: None
    node._publish_status = lambda: None
    node._lookup_pose = lambda: (*lab.xy, lab.yaw)
    reasons, alternate_goals, selection_ms, sample_tour, t = [], [], [], {}, 0.
    def decision(action, reason, **fields):
        if reason.startswith("return home"):
            reasons.append((t, reason))
        elif action == "go" and reason == "alternate frontier viewpoint":
            alternate_goals.append(t)
        report = fields.get("inputs", {})
        if len(report.get("tour_order_xy", ())) > len(sample_tour.get("tour_order_xy", ())):
            sample_tour.update(sim_time_s=t, **report)
    node.decide = decision
    choose_frontier = node._run_explore
    def measured_explore():
        start = time.perf_counter()
        choose_frontier()
        selection_ms.append(1000 * (time.perf_counter() - start))
    node._run_explore = measured_explore

    completion = None

    def send(goal):
        nonlocal completion
        dest = goal.pose.pose.position
        lab.steps = lab.plan((dest.x, dest.y))
        completion = Future()

        def cancel():
            completion.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))

        accepted = Future()
        accepted.set_result(SimpleNamespace(
            accepted=True, get_result_async=lambda: completion, cancel_goal_async=cancel))
        return accepted

    def publish_plan():
        path = NavPath()
        path.header.frame_id = node.map_frame
        path.header.stamp = node.get_clock().now().to_msg()
        for x, y in (lab.xy, *reversed(lab.steps)):
            p = PoseStamped()
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            path.poses.append(p)
        node._on_plan(path)

    def odom_tf(target, source, stamp):
        assert target in (node.map_frame, node.odom_frame) and source == node.base_frame
        transform = TransformStamped()
        transform.header.frame_id = target
        transform.child_frame_id = source
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.transform.translation.x, transform.transform.translation.y = map(float, lab.xy)
        transform.transform.rotation.w = 1.
        return transform

    clock = SimpleNamespace(monotonic=lambda: t, strftime=time.strftime)
    ros_clock = SimpleNamespace(now=lambda: Time(seconds=1. + t))
    soc = initial_soc
    try:
        with (patch.object(mission_node, "time", clock), patch.object(mission_policy, "time", clock),
              patch.object(node, "get_clock", return_value=ros_clock),
              patch.object(node.tf, "lookup_transform", side_effect=odom_tf),
              patch.object(node.nav, "server_is_ready", return_value=True),
              patch.object(node.nav, "send_goal_async", side_effect=send)):
            node.drive_until = math.inf
            node.home = (*lab.xy, lab.yaw)
            node._on_command(String(data='{"action":"explore"}'))
            for tick in range(1800):
                t = tick * .5
                if tick % 4 == 0:
                    node._on_map(lab.scan(t))
                if tick % 2 == 0 and node.goal:
                    if lab.steps:
                        pos = lab.steps.pop()
                        step = math.dist(lab.xy, pos)
                        lab.travel += step
                        lab.yaw = math.atan2(pos[1]-lab.xy[1], pos[0]-lab.xy[0])
                        lab.xy = pos
                        soc -= step / 600.    # synthetic energy draw per metre
                    if lab.steps is None:
                        completion.set_result(SimpleNamespace(status=GoalStatus.STATUS_ABORTED))
                    elif not lab.steps:
                        # Deliberate viewing poses and home must finish their heading.
                        error = math.remainder(node.goal[2] - lab.yaw, math.tau)
                        lab.yaw = math.remainder(lab.yaw + min(.6, max(-.6, error)), math.tau)
                        if abs(math.remainder(node.goal[2]-lab.yaw, math.tau)) <= .1:
                            completion.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
                    else:
                        publish_plan()
                soc -= .5 / 50000.           # sensor/compute load at rest
                node._on_battery(String(data=json.dumps({"status": "ok", "battery": {"soc": soc}})))
                node.localization.report = (node.get_clock().now().nanoseconds * 1e-9, "ok", "ok")
                node._tick()
                if node.state in ("DONE", "FAILED"):
                    break
            home_distance = round(math.dist(node.home[:2], lab.xy), 3)
            return {"world": world_name, "seed": seed, "policy": policy, "selection": selection,
                    "view_radius_m": node.frontier_footprint_radius, "alt_viewpoints": alt_viewpoints,
                    "initial_soc": initial_soc,
                    "end": node.state, "time_s": t, "return": reasons[-1] if reasons else None,
                    "reachable_floor_coverage_pct": round(100 * np.mean(lab.known[lab.drivable] == 0), 2),
                    "distance_m": round(lab.travel, 2), "final_distance_from_home_m": home_distance,
                    "home_error_m": home_distance if node.state == "DONE" else None,
                    "home_yaw_error_deg": round(abs(math.degrees(math.remainder(node.home[2]-lab.yaw, math.tau))),2)
                                          if node.state == "DONE" else None,
                    "goals_reached": node.goals_reached, "goals_failed": node.goals_failed,
                    "longest_reported_cluster_tour": sample_tour or None,
                    "explore_tick_ms_p95": round(float(np.percentile(selection_ms, 95)), 2) if selection_ms else None,
                    "alternate_goal_count": len(alternate_goals),
                    "final_soc_pct": round(100*soc, 2)}
    finally:
        node.nav.destroy()
        node.destroy_node()


def map_benchmark(seed, footprint_radius):
    """Three cold map revisions at each size, with eight reproducible unknown openings."""
    rng = np.random.default_rng(seed)
    result = []
    res = .05
    for h, w in ((160, 240), (480, 640)):
        grid = np.zeros((h, w), np.int8)
        grid[[0,-1], :] = grid[:, [0,-1]] = 100
        for row in (h//3, 2*h//3):
            for col in (w//6, w//3, 2*w//3, 5*w//6):
                extent = rng.integers(5, 11, size=2)
                grid[row:row+extent[0], col:col+extent[1]] = -1
        # A wall with one gap makes straight-line distance a poor path cost.
        grid[1:3*h//4, w//2] = 100
        pose = (w*.4*res, h*.3*res)
        for selection in ("legacy", "cluster_tour"):
            ms = []
            for _ in range(3):
                start = time.perf_counter()
                component = frontier.connected_free(grid, res, (0, 0), pose)
                routes = ReturnRoutes(grid, res, (0, 0), .3)
                if selection == "legacy":
                    interior = frontier.interior_viewpoints(grid, res, .36)
                    views = frontier.find_frontiers(grid, res, (0, 0), pose, .45, .3,
                                                    reachable=component, viewpoints=interior)
                    target = frontier.choose(views)
                else:
                    interior = observed_footprints(grid, res, footprint_radius)
                    tour = ClusterTour(grid, res, (0, 0), pose, .45, .3, component, interior)
                    target = tour.choose(tour.frontiers, routes, pose).frontier
                elapsed = 1000*(time.perf_counter()-start)
                xy = target.x, target.y
                path = routes.distances(pose, [xy], "rover", rover=pose)[0]
                col, row = (math.floor(p/res) for p in xy)
                gain = visible_gain(grid, row, col, res)
                ms.append(elapsed)
            result.append({"grid": [h,w], "seed": seed, "selection": selection, "view_radius_m": footprint_radius,
                           "map_to_choice_ms": [round(x,2) for x in ms], "goal": xy, "gain_m2": round(gain,3),
                           "path_m": round(path,3), "observed_footprint": bool(observed_footprints(
                               grid, res, footprint_radius)[row,col])})
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 11, 23, 41, 53])
    parser.add_argument("--policies", nargs="+", default=["legacy", "budget_and_gain"],
                        choices=["legacy", "budget", "gain", "budget_and_gain"])
    parser.add_argument("--initial-soc", type=float, default=.9)
    parser.add_argument("--selections", nargs="+", choices=["legacy", "cluster_tour"], default=["legacy"])
    parser.add_argument("--worlds", nargs="+", choices=["lab", "warehouse", "terrain_crossing"], default=["lab"])
    parser.add_argument("--footprint-radius", type=float, help="viewpoint turn radius from the active vehicle profile")
    parser.add_argument("--map-benchmark", action="store_true", help="time map-to-target decisions at two map sizes")
    parser.add_argument("--alt-viewpoints", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.map_benchmark:
        rows = [row for seed in args.seeds for row in map_benchmark(seed, args.footprint_radius or .445)]
        args.output.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
        raise SystemExit
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    worlds = Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_sim/worlds"
    rclpy.init(args=[])
    try:
        rows = []
        for name in args.worlds:
            spec = yaml.safe_load((worlds / f"{name}.yaml").read_text(encoding="utf-8"))
            for seed in args.seeds:
                for policy in args.policies:
                    for selection in args.selections:
                        rows.append(run(spec, seed, policy, args.initial_soc, args.alt_viewpoints,
                                        selection, name, args.footprint_radius))
                        args.output.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    finally:
        rclpy.shutdown()
    args.output.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
