"""Replay planning requests from a simulation bag against frozen world geometry.

This offline ablation compares an 8-neighbour search and a forward Hybrid-A*
search on the same occupancy and clearance costs. The bag's published Nav2 path
is scored separately. Neither search runs the Nav2 plugins or moves a vehicle.
Dependencies: numpy, scipy, PyYAML, mcap and mcap-ros2-support.
"""
import argparse
import heapq
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from scipy.ndimage import distance_transform_edt

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "ros2_ws/src/rover_sim"
sys.path.insert(0, str(SIM))
from rover_sim.world import World


def load_yaml(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def yaw(orientation):
    return math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                      1 - 2 * (orientation.z ** 2 + orientation.y ** 2))


def snapshots(path, period):
    status = mission = None
    last_stamp = 0
    topics = ["/plan", "/sim/status", "/rover/mission_status"]
    with path.open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        for _, channel, raw, message in reader.iter_decoded_messages(topics=topics):
            if channel.topic == "/sim/status":
                status = json.loads(message.data)
            elif channel.topic == "/rover/mission_status":
                mission = json.loads(message.data)
            elif (status and mission and mission.get("state") == "GOTO" and mission.get("pose")
                  and message.poses and raw.log_time - last_stamp >= period * 1e9):
                if message.header.frame_id != "map":
                    raise ValueError(f"unexpected plan frame {message.header.frame_id!r}")
                plan = [(p.pose.position.x, p.pose.position.y) for p in message.poses]
                goal = (*plan[-1], yaw(message.poses[-1].pose.orientation))
                yield raw.log_time, (*plan[0], mission["pose"][2]), goal, status, plan
                last_stamp = raw.log_time


def primitives(grid, radius, bins, resolution, start_yaw):
    bin_size = math.tau / bins
    # Chord must leave the current cell. Round the arc angle up to whole bins.
    turn_bins = math.ceil(2 * math.asin(math.sqrt(2) * resolution / (2 * radius)) / bin_size)
    angle = turn_bins * bin_size
    straight = 2 * radius * math.sin(angle / 2)
    if grid:
        return [[([(resolution * dx * f, resolution * dy * f) for f in (.25, .5, .75, 1)],
                  0, resolution * math.hypot(dx, dy)) for dx, dy in
                 ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))]]
    edges = []
    for k in range(bins):
        h = start_yaw + k * bin_size
        actions = [([(straight * math.cos(h) * f, straight * math.sin(h) * f)
                     for f in (.25, .5, .75, 1)], 0, straight)]
        for sign in (-1, 1):
            angles = [h + sign * angle * f for f in (.25, .5, .75, 1)]
            actions.append(([(sign * radius * (math.sin(end) - math.sin(h)),
                              sign * radius * (math.cos(h) - math.cos(end))) for end in angles],
                            sign * turn_bins, radius * angle))
        edges.append(actions)
    return edges


def search(start, goal, clearance, resolution, envelope, radius, bins, grid=False):
    # Centre-to-obstacle distance must cover the swept disk, rounding to a
    # grid cell, and motion between endpoints. This is conservative in doors.
    width, height = clearance.shape[1], clearance.shape[0]
    edges = primitives(grid, radius, bins, resolution, start[2])
    minimum_clearance = envelope + resolution / math.sqrt(2) + 0.015
    def clear(x, y):
        ix, iy = math.floor(x / resolution), math.floor(y / resolution)
        return 0 <= ix < width and 0 <= iy < height and clearance[iy, ix] >= minimum_clearance
    if not clear(*start[:2]):
        return []
    h0 = math.dist(start[:2], goal[:2])
    queue = [(h0, 0, 0.0, *start[:2], 0, None)]
    parents, visited = [], set()
    serial = 0
    while queue:
        _, _, cost, x, y, k, parent = heapq.heappop(queue)
        ix, iy = int(x / resolution), int(y / resolution)
        key = ix, iy, k
        if key in visited:
            continue
        visited.add(key)
        yaw_error = abs(math.remainder(start[2] + k * math.tau / bins - goal[2], math.tau))
        if math.dist((x, y), goal[:2]) <= 0.08 and (grid or yaw_error <= 0.12):
            path = [(x, y)]
            while parent is not None:
                x0, y0, parent = parents[parent]
                path.append((x0, y0))
            return path[::-1]
        idx = len(parents)
        parents.append((x, y, parent))
        for samples, delta, length in edges[k]:
            dx, dy = samples[-1]
            nx, ny = x + dx, y + dy
            nk = (k + delta) % bins
            ix, iy = math.floor(nx / resolution), math.floor(ny / resolution)
            if not (0 <= ix < width and 0 <= iy < height) or (ix, iy, nk) in visited:
                continue
            margin = clearance[iy, ix] - envelope
            if not all(clear(x + ox, y + oy) for ox, oy in samples):
                continue
            next_cost = cost + length * (1 + max(0.0, 0.30 - margin) * 4)
            heuristic = math.hypot(goal[0] - nx, goal[1] - ny)
            if not grid:
                dh = abs(math.remainder(start[2] + nk * math.tau / bins - goal[2], math.tau))
                heuristic = max(heuristic, radius * dh)
            serial += 1
            heapq.heappush(queue, (next_cost + heuristic, serial, next_cost, nx, ny, nk, idx))
    return []


def describe(path, radius):
    if len(path) < 2:
        return {"path_found": False}
    xy = np.asarray(path)
    distances = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    arc = np.r_[0, np.cumsum(distances)]
    # Compare geometric curvature at a common physical scale. The chord
    # estimator is 1/R on points from one arc; transition samples are mixed.
    at = np.arange(0, arc[-1], 0.10)
    right = np.clip(np.searchsorted(arc, at), 1, len(arc) - 1)
    nearest = np.where(arc[right] - at < at - arc[right - 1], right, right - 1)
    q = xy[np.unique(nearest)]
    a, b = q[1:-1] - q[:-2], q[2:] - q[1:-1]
    lengths = np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1) * np.linalg.norm(a+b, axis=1)
    curvature = 2 * np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) / np.maximum(lengths, 1e-9)
    return {"path_found": True, "length_m": round(float(arc[-1]), 3),
            "curvature_samples": len(curvature),
            "over_radius_samples": int(np.count_nonzero(curvature > 1.05 / radius))}


def analyse(bag, period, first_routes=None):
    profile = load_yaml(ROOT / "ros2_ws/src/rover_autonomy/test/fixtures/hybrid_planner.yaml")
    cfg = profile["planner_server"]["ros__parameters"]["GridBased"]
    radius, bins = cfg["minimum_turning_radius"], cfg["angle_quantization_bins"]
    envelope = math.hypot(*load_yaml(SIM / "config/d200_geometry.yaml")["footprint_half"])
    resolution = 0.05
    rows = []
    for stamp, pose, goal, status, historical_path in snapshots(bag, period):
        if not rows:
            world = World(load_yaml(SIM / "worlds" / (status["world"] + ".yaml")))
            sx, sy, heading = world.start
            if heading != 0:
                raise ValueError("replay currently requires an axis-aligned world start")
            mask = world.free_area_mask(resolution, (0, 0, *world.size))
            static_dist = distance_transform_edt(mask) * resolution
            y, x = np.indices(mask.shape) * resolution + resolution / 2
            first = stamp
        clear = static_dist.copy()
        for px, py, r in status["people"]:
            clear = np.minimum(clear, np.hypot(x - sx - px, y - sy - py) - r)
        start = (pose[0] + sx, pose[1] + sy, pose[2])
        target = (goal[0] + sx, goal[1] + sy, goal[2])
        if not rows and first_routes:
            first_input = {"world": world.name, "frame": "world", "unit": "m",
                           "start": start, "goal": target,
                           "people": [[px + sx, py + sy, r] for px, py, r in status["people"]],
                           "recorded_grid_path": [[px + sx, py + sy] for px, py in historical_path]}
        start_margin = clear[math.floor(start[1] / resolution), math.floor(start[0] / resolution)] - envelope
        row = {"elapsed_s": round((stamp - first) / 1e9, 2), "start": pose, "goal": goal,
               "start_disk_clearance_m": round(float(start_margin), 3),
               "recorded_smac_2d": describe(historical_path, radius)}
        for key, grid in (("grid_model", True), ("hybrid_model", False)):
            path = search(start, target, clear, resolution, envelope, radius, bins, grid=grid)
            row[key] = describe(path, radius)
            if not rows and first_routes:
                first_input["grid_path" if grid else "hybrid_path"] = path
        if not rows and first_routes:
            first_routes.write_text(json.dumps(first_input, indent=2), encoding="utf-8")
        rows.append(row)
    if not rows:
        raise ValueError("no active GOTO requests with a published map-frame path and simulator truth")
    return {"simulation": "frozen truth obstacles, circumscribed Ø200 disk, search only",
            "bag": bag.name, "period_s": period, "radius_m": radius,
            "curvature_sample_spacing_m": 0.10, "curvature_tolerance_ratio": 0.05, "requests": rows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--period", type=float, default=10, help="seconds between sampled outbound requests")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--first-routes", type=Path, help="export first world-frame path pair for controller trials")
    args = parser.parse_args()
    if not math.isfinite(args.period) or args.period <= 0:
        parser.error("period must be positive and finite")
    args.out.write_text(json.dumps(analyse(args.bag, args.period, args.first_routes), indent=2), encoding="utf-8")
