"""Exploration decisions on the SLAM grid. All distances are in metres."""
import math
from dataclasses import dataclass

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .frontier import _dilate


@dataclass(frozen=True)
class BudgetDefaults:
    metres_per_soc: float = 300.
    metres_per_volt: float = 180.
    detour_factor: float = 1.35
    route_grace_s: float = 8.
    gain_window_s: float = 40.
    minimum_gain_m2: float = .75


def travel_budget(battery, low_soc, low_cell_v, metres_per_soc, metres_per_volt):
    """Distance above the return reserve. The voltage fallback uses loaded V/cell."""
    if not battery:
        return None, None
    soc = battery.get("soc")
    if type(soc) in (int, float) and 0 <= soc <= 1 and metres_per_soc > 0:
        return max(0., (soc - low_soc) * metres_per_soc), "soc"
    cell = battery.get("cell_v")
    if type(cell) in (int, float) and 0 < cell <= 4.4 and metres_per_volt > 0:
        return max(0., (cell - low_cell_v) * metres_per_volt), "loaded_cell_v"
    return None, None


class ReturnRoutes:
    """Four-connected distance fields. Exclude unknown space and inflate observed walls."""

    ENDPOINT_REACH_M = .25

    def __init__(self, grid, resolution, origin, clearance, *, blind_radius=ENDPOINT_REACH_M,
                 centre_blocked=None):
        self.free = (grid >= 0) & (grid <= 25)
        self.unknown = grid < 0
        walk = self.free & ~_dilate(grid >= 65, math.ceil(clearance / resolution))
        if centre_blocked is not None:
            walk &= ~centre_blocked
        self.resolution = resolution
        self.origin = origin
        # The rover stands where it is, so its own position may be up to the
        # wall clearance (plus rasterisation) from the nearest route cell.
        # A 0.25 m connector left a rover parked 0.05 m off a wall with no
        # route at all, and exploration returned home with frontiers left.
        # Only the current pose and the recorded home get this reach.
        self.start_reach = max(self.ENDPOINT_REACH_M, clearance + 2 * resolution)
        self.blind_reach = max(self.ENDPOINT_REACH_M, blind_radius)
        self.ids = np.full(grid.shape, -1, dtype=np.int32)
        self.cells = np.flatnonzero(walk)
        count = len(self.cells)
        self.ids.flat[self.cells] = np.arange(count, dtype=np.int32)
        horizontal = walk[:, :-1] & walk[:, 1:]
        vertical = walk[:-1] & walk[1:]
        first = np.concatenate((self.ids[:, :-1][horizontal], self.ids[:-1][vertical]))
        second = np.concatenate((self.ids[:, 1:][horizontal], self.ids[1:][vertical]))
        # Dijkstra consumes float64 weights even with unweighted=True.
        # Build that representation once instead of recasting on every source.
        self.graph = csr_matrix((np.ones(len(first) * 2),
                                (np.r_[first, second], np.r_[second, first])), shape=(count, count))
        self.cache = {}
        self.rover_component = None

    def _endpoint(self, xy, reach=ENDPOINT_REACH_M, *, stood=False):
        x, y = (v - o for v, o in zip(xy, self.origin))
        r = self.resolution
        j, i = math.floor(x / r), math.floor(y / r)
        h, w = self.ids.shape
        if not (0 <= i < h and 0 <= j < w):
            return None
        blind_start = stood and self.unknown[i, j]
        if not self.free[i, j] and not blind_start:
            return None
        if self.ids[i, j] >= 0:
            return self.ids[i, j], math.hypot(x - (j + .5)*r, y - (i + .5)*r)
        # The self-return mask can leave an unknown patch as wide as the
        # swept footprint. Only a physically occupied pose can connect there.
        if blind_start:
            reach = self.blind_reach
        pad = math.ceil(reach / r)
        top, left = max(i - pad, 0), max(j - pad, 0)
        rows, cols = np.nonzero(self.ids[top:i+pad+1, left:j+pad+1] >= 0)
        rows, cols = rows + top, cols + left
        distances = np.hypot((cols + .5)*r - x, (rows + .5)*r - y)
        for k in np.argsort(distances):
            if distances[k] > reach:
                break
            if self._segment_free(x, y, (cols[k] + .5) * r, (rows[k] + .5) * r, blind_start=blind_start):
                return self.ids[rows[k], cols[k]], float(distances[k])
        return None

    def _segment_free(self, x0, y0, x1, y1, *, blind_start=False):
        """Check the connector, allowing an initial blind patch at a stood pose.

        Exact grid traversal (Amanatides and Woo). Where the segment passes
        through a cell corner, both cells beside the corner must be free too,
        so it cannot slip through a diagonal gap or clip an unknown corner."""
        r = self.resolution
        h, w = self.free.shape
        ax, ay, bx, by = x0 / r, y0 / r, x1 / r, y1 / r
        j, i = math.floor(ax), math.floor(ay)
        dx, dy = bx - ax, by - ay
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        tdx = abs(1 / dx) if dx else math.inf
        tdy = abs(1 / dy) if dy else math.inf
        tx = ((j + 1 - ax) if dx > 0 else (ax - j)) * tdx if dx else math.inf
        ty = ((i + 1 - ay) if dy > 0 else (ay - i)) * tdy if dy else math.inf

        def ok(row, col):
            return (0 <= row < h and 0 <= col < w
                    and (self.free[row, col] or (blind_start and self.unknown[row, col])))

        if not ok(i, j):
            return False
        # Walk crossings in order of the segment parameter t; a crossing at
        # t >= 1 lies at or past the end point (for example an end exactly on
        # a cell corner), so the cell beyond it is never entered.
        while min(tx, ty) < 1 - 1e-9:
            if abs(tx - ty) < 1e-9:                       # through a corner
                if not (ok(i + sy, j) and ok(i, j + sx)):
                    return False
                i, j, tx, ty = i + sy, j + sx, tx + tdx, ty + tdy
            elif tx < ty:
                j, tx = j + sx, tx + tdx
            else:
                i, ty = i + sy, ty + tdy
            if not ok(i, j):
                return False
            if self.free[i, j]:
                blind_start = False
        return True

    def _field(self, source, cache_key):
        cached = self.cache.get(cache_key)
        if cached is None or cached[0] != source:
            cached = source, dijkstra(self.graph, directed=True, indices=source, unweighted=True)
            self.cache[cache_key] = cached
        return cached[1]

    def stood_cell(self, pose):
        """Observed ground linked to the current pose without crossing any obstacle."""
        source = self._endpoint(pose[:2], self.start_reach, stood=True)
        if source is None:
            return None
        row, col = divmod(int(self.cells[source[0]]), self.ids.shape[1])
        r = self.resolution
        return self.origin[0] + (col + .5)*r, self.origin[1] + (row + .5)*r

    def reachable_viewpoints(self, rover, *, max_route_m=None):
        """Cells on the same clearance graph as the rover."""
        source = self._endpoint(rover[:2], self.start_reach, stood=True)
        if source is None:
            return None
        if max_route_m is not None:
            field = self._field(source[0], "rover")
            mask = np.zeros_like(self.free)
            mask.flat[self.cells] = field * self.resolution + source[1] <= max_route_m
            return mask
        # Within one component, reuse its mask and the field used for prices.
        if self.rover_component is None or not self.rover_component[0][source[0]]:
            reachable = np.isfinite(self._field(source[0], "rover"))
            walk = self.ids >= 0
            mask = np.zeros_like(walk)
            mask[walk] = reachable[self.ids[walk]]
            self.rover_component = reachable, mask
        return self.rover_component[1]

    def distances(self, start, targets, cache_key, rover=None, home=None):
        """Route lengths from start to each target. rover and home are places
        the rover has physically stood (its pose, where home was recorded);
        wherever either appears as an endpoint it joins across the wall
        clearance. Other endpoints keep the 0.25 m connector."""
        occupied = [p[:2] for p in (rover, home) if p is not None]

        def connect(xy):
            stood = any(math.dist(xy, p) < 1e-6 for p in occupied)
            return self._endpoint(xy, self.start_reach if stood else self.ENDPOINT_REACH_M, stood=stood)

        source = connect(start)
        result = []
        if source is None:
            return [math.inf] * len(targets)
        key, offset = source
        field = self._field(key, cache_key)
        for target in targets:
            dest = connect(target)
            result.append(math.inf if dest is None else
                          float(field[dest[0]]) * self.resolution + offset + dest[1])
        return result

    def pair_distances(self, targets):
        """Exact distances between a small set of stops on this four-connected graph.

        In a strip of identical occupancy rows (or columns), a rectilinear
        shortest path can move its turn to a strip boundary or a query point
        at equal cost. Keep each such coordinate and price compressed edges
        by the number of original grid steps. Irregular maps use the full graph.
        """
        xy = np.asarray(targets)
        cols, rows = np.floor((xy - self.origin) / self.resolution).astype(int).T
        h, w = self.ids.shape
        on_graph = ((rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)).all()
        if on_graph and (self.ids[rows, cols] >= 0).all():
            walk = self.ids >= 0
            ry = np.flatnonzero(np.any(walk[1:] != walk[:-1], axis=1))
            cx = np.flatnonzero(np.any(walk[:, 1:] != walk[:, :-1], axis=0))
            ys = np.unique(np.r_[0, ry, ry+1, rows, h-1])
            xs = np.unique(np.r_[0, cx, cx+1, cols, w-1])
            if len(ys)*len(xs) < self.graph.shape[0]//2:
                free = walk[np.ix_(ys, xs)]
                ids = np.full(free.shape, -1, dtype=np.int32)
                ids[free] = np.arange(np.count_nonzero(free))
                r, c = np.nonzero(free[:-1] & free[1:])
                i, j = np.nonzero(free[:, :-1] & free[:, 1:])
                a = np.r_[ids[r,c], ids[i,j]]
                b = np.r_[ids[r+1,c], ids[i,j+1]]
                weights = np.r_[ys[r+1]-ys[r], xs[j+1]-xs[j]]
                graph = csr_matrix((np.tile(weights, 2), (np.r_[a,b], np.r_[b,a])),
                                   shape=(int(free.sum()),)*2)
                sources = ids[np.searchsorted(ys,rows), np.searchsorted(xs,cols)]
                lengths = dijkstra(graph, indices=sources)[:,sources] * self.resolution
                offsets = np.linalg.norm((np.column_stack((cols,rows))+.5)*self.resolution
                                         + self.origin - xy, axis=1)
                return lengths + offsets[:,None] + offsets[None,:]
        return np.asarray([self.distances(p, targets, "tour_scratch") for p in targets])


@dataclass
class RoundTrip:
    home_m: float
    required_m: list
    active_goal_m: float | None
    home_source: str


@dataclass(frozen=True)
class PlannedLeg:
    FRESH_S = 2.5
    start: tuple
    end: tuple
    length_m: float
    stamp: float

    @classmethod
    def from_points(cls, points, stamp):
        if len(points) < 2 or not all(math.isfinite(x) and math.isfinite(y) for x, y in points):
            return None
        return cls(points[0], points[-1], sum(math.dist(a, b) for a, b in zip(points, points[1:])), stamp)

    def distance(self, pose, goal, now):
        # Match a fresh Nav2 path to both endpoints. Include both residuals.
        first, last = math.dist(pose[:2], self.start), math.dist(goal[:2], self.end)
        if 0 <= now - self.stamp <= self.FRESH_S and first <= .5 and last <= .3:
            return first + self.length_m + last
        return math.inf


class TravelledReturn:
    """Length already driven since the last mapped connection back to home."""

    def __init__(self):
        self.metres = math.inf
        self.previous = None
        self.stamp = None

    def update(self, pose, now, mapped_m):
        if math.isfinite(mapped_m):
            self.metres = mapped_m
        elif self.previous is not None:
            step = math.dist(self.previous, pose[:2])
            # Discontinuous localisation or missing feedback invalidates the trail.
            if step > 1. or now - self.stamp > 2. or now < self.stamp:
                self.metres = math.inf
            else:
                self.metres += step
        self.previous, self.stamp = tuple(pose[:2]), now
        return self.metres


def trip_costs(routes, home, pose, frontiers, goal, detour, trail, now, plan=None):
    targets = [(f.x, f.y) for f in frontiers]
    if goal is not None:
        targets.append(goal[:2])
    back = routes.distances(home[:2], [pose[:2], *targets], "home", rover=pose, home=home)
    out = routes.distances(pose[:2], targets, "rover", rover=pose, home=home)
    if plan is not None and goal is not None:
        for i, target in enumerate(targets):
            if math.dist(target, goal[:2]) > .3:
                continue
            planned = plan.distance(pose, target, now)
            if math.isfinite(planned):
                # Dynamic obstacles in the Nav2 costmap can lengthen even a
                # connected route on the static SLAM grid.
                out[i] = max(out[i], planned) if math.isfinite(out[i]) else planned
    home_m = trail.update(pose, now, back[0])
    # Where the grid has disconnected behind the vehicle, budget a retreat
    # through the current pose along the route the vehicle has already driven.
    required = [detour * (a + min(b, a + home_m)) for a, b in zip(out, back[1:])]
    active = required.pop() if goal is not None else None
    source = "map" if math.isfinite(back[0]) else "travelled" if math.isfinite(home_m) else "unknown"
    return RoundTrip(home_m, required, active, source)


class GainWindow:
    """Use separate map updates to confirm a plateau after frontier attempts."""

    def __init__(self):
        self.area = None
        self.since = None
        self.revision = None
        self.last_update = None
        self.plateau = False

    def observe(self, revision, now, area, minimum_gain, window_s):
        fresh = self.last_update is not None and 0 <= now - self.last_update <= 6.
        if revision == self.revision:
            return fresh and self.plateau
        self.revision, self.last_update = revision, now
        if not fresh or abs(area - self.area) >= minimum_gain:
            self.area, self.since = area, now
        self.plateau = window_s > 0 and now - self.since >= window_s
        return self.plateau


def attempted_frontiers(frontiers, visits, radius=.6):
    """An untried narrow doorway must still get its first visit."""
    return bool(frontiers) and all(any(math.hypot(f.x - x, f.y - y) < radius
                                       for x, y in visits) for f in frontiers)


def remember_attempt(visits, xy):
    if xy is not None and all(math.dist(xy, prior) >= .25 for prior in visits):
        visits.append(tuple(xy))
