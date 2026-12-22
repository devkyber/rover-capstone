"""Fixed-request SE(2) planning with the Ø200 oriented swept tyre rectangle.

Compare an equal-padding circle control, oriented rectangle, priced pivots and
forward Dubins primitives. Searches use the same frozen world and pedestrian.
Neither search moves the rover or runs Nav2. Dependencies match planner_geometry.py.
"""
import argparse
import heapq
import json
import math
from pathlib import Path
import time

import numpy as np

from controller_trials import Twist2D, Wheel, configured_steering_limits, reachable
from planner_geometry import ROOT, SIM, World, load_yaml, snapshots


CELL = .025                         # lookup grid only; motion is continuous
ANGLE = math.radians(2.5)            # lookup layers and maximum sample spacing
HEADING_LAYERS = round(math.tau/ANGLE)
STEP = .025                         # maximum translation between sweep samples
SEARCH_CELL = .05


def solids(spec):
    """Solid rectangles, with walls treated as zero-width rectangles."""
    shapes = [(x, y, w/2, h/2, math.radians(a)) for x, y, w, h, a, *_ in
              spec.get("boxes", []) + spec.get("low", []) + spec.get("drops", [])]
    for wall in spec.get("walls", []):
        for i in range(0, len(wall)-2, 2):
            x, y, xx, yy = wall[i:i+4]
            shapes.append(((x+xx)/2, (y+yy)/2, math.hypot(xx-x, yy-y)/2, 0., math.atan2(yy-y, xx-x)))
    return shapes


class FootprintLookup:
    def __init__(self, spec, half, shape):
        self.shape, self.half = shape, half
        self.radius = math.hypot(*half)
        # A bound on the distance from every point in the true swept vehicle
        # to the sampled, quantised pose. The obstacle geometry is analytic.
        self.pad = CELL/math.sqrt(2) + STEP/2 + 4*self.radius*math.sin(ANGLE/4)
        self.nx, self.ny = [math.ceil(d/CELL) for d in spec["size"]]
        self.x = (np.arange(self.nx)[None, :] + .5)*CELL
        self.y = (np.arange(self.ny)[:, None] + .5)*CELL
        self.orientations = HEADING_LAYERS if shape == "rectangle" else 1
        self.static = np.zeros((self.orientations, self.ny, self.nx), bool)
        for i, layer in enumerate(self.static):
            for entity in solids(spec):
                layer |= self.box_overlap(i*ANGLE, entity)
            for x, y, r in spec.get("posts", []):
                layer |= self.circle_overlap(i*ANGLE, x, y, r)
        self.blocked = self.static

    def box_overlap(self, yaw, box):
        x, y, w, h, axis = box
        dx, dy = self.x-x, self.y-y
        co, so = math.cos(axis), math.sin(axis)
        along, across = co*dx+so*dy, -so*dx+co*dy
        if self.shape == "disk":
            return np.hypot(np.maximum(abs(along)-w, 0.), np.maximum(abs(across)-h, 0.)) <= self.radius+self.pad
        hx, hy = self.half[0]+self.pad, self.half[1]+self.pad
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = abs(math.cos(yaw-axis)), abs(math.sin(yaw-axis))
        # Separating axes of both rectangles; works for a wall segment too.
        return ((abs(c*dx+s*dy) <= hx+w*u+h*v) & (abs(-s*dx+c*dy) <= hy+w*v+h*u)
                & (abs(along) <= w+hx*u+hy*v) & (abs(across) <= h+hx*v+hy*u))

    def circle_overlap(self, yaw, x, y, radius):
        dx, dy = self.x-x, self.y-y
        if self.shape == "disk":
            return np.hypot(dx, dy) <= self.radius+self.pad+radius
        c, s = math.cos(yaw), math.sin(yaw)
        qx = np.maximum(abs(c*dx+s*dy)-self.half[0], 0.)
        qy = np.maximum(abs(-s*dx+c*dy)-self.half[1], 0.)
        return np.hypot(qx, qy) <= radius+self.pad

    def freeze(self, people):
        self.blocked = self.static.copy()
        for i, layer in enumerate(self.blocked):
            for px, py, radius in people:
                layer |= self.circle_overlap(i*ANGLE, px, py, radius)

    def valid(self, x, y, heading):
        ix, iy = math.floor(x/CELL), math.floor(y/CELL)
        return 0 <= ix < self.nx and 0 <= iy < self.ny and not self.blocked[heading % self.orientations, iy, ix]


def edge(yaw, signed_turn, length, destination):
    """Exact circular arc, straight, or bounded in-place turn, sampled end to end."""
    n = max(1, math.ceil(length/STEP), math.ceil(abs(signed_turn)/ANGLE))
    samples = []
    for j in range(1, n+1):
        f = j/n
        h = yaw + signed_turn*f
        if length == 0:
            dx = dy = 0.
        elif signed_turn:
            dx = length/signed_turn*(math.sin(h)-math.sin(yaw))
            dy = length/signed_turn*(math.cos(yaw)-math.cos(h))
        else:
            dx, dy = length*f*math.cos(yaw), length*f*math.sin(yaw)
        samples.append((dx, dy, round(h/ANGLE) % HEADING_LAYERS))
    return samples, destination, length, signed_turn


def motions(kind, initial_yaw, radius, bins):
    grid = kind == "grid_pivot"
    base = 0. if grid else initial_yaw
    count = 8 if grid else bins
    dh = math.tau/count
    actions = []
    turn = 1 if grid else math.ceil(2*math.asin(math.sqrt(2)*SEARCH_CELL/(2*radius))/dh)
    for k in range(count):
        h = base+k*dh
        straight = SEARCH_CELL*(math.sqrt(2) if k % 2 else 1) if grid else 2*radius*math.sin(turn*dh/2)
        neighbors = [edge(h, 0., straight, k)]
        for sign in (-1, 1):
            dest = (k+sign*turn) % count
            if not grid:
                neighbors.append(edge(h, sign*turn*dh, radius*turn*dh, dest))
            if kind != "dubins":
                neighbors.append(edge(h, sign*turn*dh, 0., dest))
        actions.append(neighbors)
    return base, dh, actions


def solve(lookup, start, goal, kind, radius, bins, controllers, wheels, limit, world):
    t0 = time.perf_counter()
    speed, yaw_speed, xy_tol, yaw_tol = controllers
    base, dh, actions = motions(kind, start[2], radius, bins)
    grid = kind == "grid_pivot"
    queue, best, closed = [], {}, set()
    parents = []
    rejected_pivots = 0
    finish_cost, finish_idx, finish_turn = math.inf, None, 0.

    def key(x, y, k):
        # Round relative to the query origin; cardinal grid translations
        # always map onto their exact search keys.
        return round((x-start[0])/SEARCH_CELL), round((y-start[1])/SEARCH_CELL), k

    def push(x, y, k, cost, parent, length, angle):
        state = key(x, y, k)
        if cost >= best.get(state, math.inf)-1e-9:
            return
        best[state] = cost
        idx = len(parents)
        parents.append((parent, length, angle))
        h = abs(math.remainder(goal[2]-(base+k*dh), math.tau))
        hint = max(max(0., math.dist((x, y), goal[:2])-xy_tol)/speed, max(0., h-yaw_tol)/yaw_speed)
        heapq.heappush(queue, (cost+hint, cost, idx, x, y, k))

    def sweep(x, y, samples):
        return all(lookup.valid(x+dx, y+dy, ki) for dx, dy, ki in samples)

    def result(status, idx=None, terminal=0.):
        search_ms = 1000*(time.perf_counter()-t0)
        found = idx is not None
        length = angle = 0.
        pivots = violations = 0
        travelled = [(0., terminal)] if terminal else []
        while idx is not None:
            idx, distance, turn = parents[idx]
            travelled.append((distance, turn))
        # Independently re-integrate the selected controls in continuous space
        # and ask rover_sim's unpadded swept-rectangle truth at finer spacing.
        x, y, h = start
        contacts = samples = 0
        for distance, turn in reversed(travelled):
            length += distance
            if distance:
                v, w = speed, speed*turn/distance
            else:
                v, w = 0., math.copysign(yaw_speed, turn) if turn else 0.
                pivots += bool(turn)
                angle += abs(turn)
            violations += not reachable(Twist2D(v, 0., w), wheels)
            n = max(1, math.ceil(distance/.01), math.ceil(abs(turn)/math.radians(1)))
            for j in range(1, n+1):
                f = j/n
                heading = h+turn*f
                if distance and turn:
                    xx = x+distance/turn*(math.sin(heading)-math.sin(h))
                    yy = y+distance/turn*(math.cos(h)-math.cos(heading))
                else:
                    xx, yy = x+distance*f*math.cos(h), y+distance*f*math.sin(h)
                samples += 1
                contacts += world.footprint_hits((xx, yy, heading), *lookup.half) is not None
            x, y, h = xx, yy, heading
        return {"status": status, "expanded": len(closed), "swept_pivot_rejections": rejected_pivots,
                "search_ms": round(search_ms, 2), "distance_m": round(length, 3) if found else None,
                "pivot_steps": pivots if found else None, "pivot_radians": round(angle, 3) if found else None,
                "nominal_travel_s": round(length/speed + angle/yaw_speed, 3) if found else None,
                "goal_error_m": round(math.dist((x, y), goal[:2]), 3) if found else None,
                "goal_angle_error_rad": round(abs(math.remainder(h-goal[2], math.tau)), 4) if found else None,
                "unreachable_twist_edges": violations if found else None, "truth_check_samples": samples,
                "truth_overlap_samples": contacts if found else None}

    if not lookup.valid(*start[:2], round(start[2]/ANGLE)):
        return result("start blocked")
    if grid:
        k0 = math.floor(start[2]/dh)
        for k in {k0 % 8, (k0+1) % 8}:
            turn = math.remainder(k*dh-start[2], math.tau)
            samples = edge(start[2], turn, 0., k)[0]
            if sweep(*start[:2], samples):
                push(*start[:2], k, abs(turn)/yaw_speed, None, 0., turn)
            else:
                rejected_pivots += 1
    else:
        push(*start[:2], 0, 0., None, 0., 0.)
    while queue:
        lower_bound, cost, idx, x, y, k = heapq.heappop(queue)
        if finish_idx is not None and lower_bound >= finish_cost:
            return result("found", finish_idx, finish_turn)
        state = key(x, y, k)
        if state in closed or cost > best[state]+1e-9:
            continue
        closed.add(state)
        if math.dist((x, y), goal[:2]) <= xy_tol:
            delta = math.remainder(goal[2]-(base+k*dh), math.tau)
            if abs(delta) <= yaw_tol:
                return result("found", idx)
            if grid:
                if sweep(x, y, edge(base+k*dh, delta, 0., k)[0]):
                    total = cost+abs(delta)/yaw_speed
                    if total < finish_cost:
                        finish_cost, finish_idx, finish_turn = total, idx, delta
                else:
                    rejected_pivots += 1
        if len(closed) >= limit:
            return result("found", finish_idx, finish_turn) if finish_idx is not None else result("expansion limit")
        for samples, dest, distance, turn in actions[k]:
            dx, dy, _ = samples[-1]
            nx, ny = x+dx, y+dy
            if key(nx, ny, dest) in closed:
                continue
            if not sweep(x, y, samples):
                rejected_pivots += distance == 0
                continue
            price = distance/speed if distance else abs(turn)/yaw_speed
            push(nx, ny, dest, cost+price, idx, distance, turn)
    return result("found", finish_idx, finish_turn) if finish_idx is not None else result("exhausted sampled graph")


def run(bag, period, limit):
    geo = load_yaml(SIM / "config/d200_geometry.yaml")
    half = geo["footprint_half"]
    vehicle = load_yaml(ROOT / "ros2_ws/src/rover_drive/config/rover.yaml")["drive"]["ros__parameters"]
    wheels = [Wheel(*w) for w in configured_steering_limits(vehicle)]
    cfg = ROOT / "ros2_ws/src/rover_autonomy/config"
    fixtures = cfg.parent / "test" / "fixtures"
    hybrid = load_yaml(fixtures / "hybrid_planner.yaml")["planner_server"]["ros__parameters"]["GridBased"]
    rpp = load_yaml(fixtures / "pure_pursuit.yaml")["controller_server"]["ros__parameters"]["FollowPath"]
    tol = load_yaml(cfg/"nav2.yaml")["controller_server"]["ros__parameters"]["goal_checker"]
    controls = rpp["desired_linear_vel"], rpp["rotate_to_heading_angular_vel"], tol["xy_goal_tolerance"], tol["yaw_goal_tolerance"]
    requests = list(snapshots(bag, period))
    if not requests or requests[0][3]["world"] != "terrain_crossing":
        raise ValueError("expected recorded terrain_crossing outbound planning requests")
    spec = load_yaml(SIM / "worlds/terrain_crossing.yaml")
    world = World(spec)
    sx, sy, _ = world.start
    started = time.perf_counter()
    shapes = {shape: FootprintLookup(spec, half, shape) for shape in ("disk", "rectangle")}
    precompute = time.perf_counter()-started
    results = []
    for stamp, start, goal, status, _ in requests:
        elapsed = round((stamp-requests[0][0])/1e9, 2)
        people = [[x+sx, y+sy, r] for x, y, r in status["people"]]
        for person, (px, py, _) in zip(world.people, people):
            person.pos = np.array([px, py])
        for shape, lookup in shapes.items():
            t0 = time.perf_counter()
            lookup.freeze(people)
            build = time.perf_counter()-t0
            for kind in ("grid_pivot", "dubins", "dubins_pivot"):
                row = solve(lookup, (sx+start[0], sy+start[1], start[2]), (sx+goal[0], sy+goal[1], goal[2]),
                            kind, hybrid["minimum_turning_radius"], hybrid["angle_quantization_bins"], controls,
                            wheels, limit, world)
                results.append({"elapsed_s": elapsed, "shape": shape, "model": kind, "dynamic_lookup_ms": round(build*1000, 2), **row})
        print(elapsed, [(r["shape"], r["model"], r["status"]) for r in results[-6:]], flush=True)
    # Independent mechanism controls, never included in the mixed-course count.
    room = {"size": [2., 1.4], "walls": [[0, 0, 2, 0, 2, 1.4, 0, 1.4, 0, 0]]}
    lookup = FootprintLookup(room, half, "rectangle")
    control_world = World(room)
    enclosed = {}
    for kind in ("dubins", "dubins_pivot"):
        enclosed[kind] = solve(lookup, (1.4, .7, 0.), (.6, .7, math.pi), kind,
                               hybrid["minimum_turning_radius"], hybrid["angle_quantization_bins"], controls,
                               wheels, limit, control_world)
    rotation = edge(0., math.pi/2, 0., 0)[0]
    clipped = {"start_clear": lookup.valid(.4, .7, 0), "end_clear": lookup.valid(.4, .7, round((math.pi/2)/ANGLE)),
               "sweep_clear": all(lookup.valid(.4+dx, .7+dy, h) for dx, dy, h in rotation)}
    return {"scope": "frozen geometry only, conservative sampled SE(2) collision lookup, time-cost search objective",
            "footprint_half_m": half, "lookup_margin_m": shapes["rectangle"].pad,
            "static_lookup_s": round(precompute, 3), "expansion_limit": limit,
            "synthetic_enclosed_reversal": enclosed, "synthetic_wall_pivot": clipped, "queries": results}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", type=Path)
    p.add_argument("--period", type=float, default=10.)
    p.add_argument("--limit", type=int, default=400000)
    p.add_argument("--out", required=True, type=Path)
    a = p.parse_args()
    a.out.write_text(json.dumps(run(a.bag, a.period, a.limit), indent=2), encoding="utf-8")
