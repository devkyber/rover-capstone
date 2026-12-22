"""Compare exploration return policies on the lab raster at fixed seeds.

This is a mission-layer energy stress test. An ideal follower moves between
known free cells. Both policies see the same sequence of candidate viewpoints
and the same spatial energy costs. It does not model the Nav2 controller.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.sparse.csgraph import dijkstra
import yaml

ROOT = Path(__file__).resolve().parents[1]
for package in ("rover_autonomy", "rover_sim"):
    sys.path.insert(0, str(ROOT / "ros2_ws/src" / package))
from rover_autonomy.explore_budget import BudgetDefaults, ReturnRoutes, TravelledReturn, travel_budget, trip_costs
from rover_autonomy.frontier import Frontier, choose
from rover_sim.world import World


def trial(world, seed, initial_soc, budgeted):
    rng = np.random.default_rng(seed)
    res = .15
    mask = world.free_area_mask(res, (0., 0., *world.size))
    grid = np.where(mask, 0, 100).astype(np.int8)
    routes = ReturnRoutes(grid, res, (0., 0.), .30)
    cells = np.argwhere(routes.ids >= 0)
    xy = (cells[:, ::-1] + .5) * res
    home = int(np.argmin(np.linalg.norm(xy - world.start[:2], axis=1)))
    home_dist = dijkstra(routes.graph, directed=True, indices=home, unweighted=True)
    # Fixed candidate batches represent newly identified viewpoints. Keep
    # enough work outstanding for the battery rule to matter.
    goals = rng.choice(np.flatnonzero(np.isfinite(home_dist) & (home_dist * res > 1.0)),
                       size=(20, 3), replace=False)
    # Synthetic charge draw per metre. Spatial variation is identical on a
    # repeat traversal and independent of the mission's budget coefficients.
    full_range = rng.uniform(220., 750.)
    soc_cost = res / full_range * rng.uniform(.65, 1.35, len(xy))
    position, soc, elapsed, distance, reached = home, initial_soc, 0., 0., 0
    reserve, returning, return_soc = .20, False, None
    defaults, trail = BudgetDefaults(), TravelledReturn()
    for batch in [*goals, ()]:
        identifiers = {tuple(xy[n]): int(n) for n in batch}
        candidates = [Frontier(*xy[n], 1, 1., float(np.linalg.norm(xy[n]-xy[position]))) for n in batch]
        if budgeted:
            remaining, _ = travel_budget({"soc": soc}, reserve, 3.55,
                                         defaults.metres_per_soc, defaults.metres_per_volt)
            costs = trip_costs(routes, xy[home], xy[position], candidates, None,
                               defaults.detour_factor, trail, elapsed)
            candidates = [f for f, need in zip(candidates, costs.required_m) if need <= remaining]
        target = choose(candidates)
        if target is None:
            returning = True
        while True:
            if returning and return_soc is None:
                return_soc = soc
            dest = home if returning else identifiers[target.x, target.y]
            _, prev = dijkstra(routes.graph, indices=dest, unweighted=True, return_predecessors=True)
            while position != dest:
                position = int(prev[position])
                distance += res
                elapsed += res / .15
                soc -= float(soc_cost[position])
                if not returning:
                    need_home = home_dist[position] * res * defaults.detour_factor
                    remaining, _ = travel_budget({"soc": soc}, reserve, 3.55,
                                                 defaults.metres_per_soc, defaults.metres_per_volt)
                    if soc < reserve or (budgeted and need_home >= remaining):
                        returning = True
                        break
            if returning and position != home:
                continue
            if returning:
                return {"seed": seed, "policy": "route_budget" if budgeted else "low_soc",
                        "synthetic_full_range_m": round(full_range, 1), "targets_reached": reached,
                        "travel_m": round(distance, 2), "home_soc_pct": round(100*soc, 2),
                        "return_start_soc_pct": round(100*(return_soc if return_soc is not None else soc), 2)}
            reached += 1
            break


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, nargs="+", default=[7, 11, 23, 41, 53])
    parser.add_argument("--initial-soc", type=float, default=.245)
    args = parser.parse_args()
    spec = ROOT / "ros2_ws/src/rover_sim/worlds/lab.yaml"
    world = World(yaml.safe_load(spec.read_text(encoding="utf-8")))
    rows = [trial(world, s, args.initial_soc, enabled) for s in args.seeds for enabled in (False, True)]
    print(json.dumps(rows, indent=2))
