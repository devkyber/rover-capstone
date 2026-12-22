"""Observed-ground frontier viewpoints and a short, path-priced open cluster tour."""
from dataclasses import dataclass
from functools import lru_cache
import math

import numpy as np
from scipy import ndimage

from .frontier import Frontier, frontier_mask
from .frontier_gain import visible_gain


def observed_footprints(grid, resolution, radius):
    """Fit a complete circumscribed disk, counting the area of each occupancy cell."""
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("frontier footprint radius must be finite and positive")
    n = math.ceil(radius / resolution + .5)
    y, x = np.mgrid[0:n+1, 0:n+1]
    dx, dy = np.maximum(abs(x)-.5, 0.), np.maximum(abs(y)-.5, 0.)
    touches = (dx*dx + dy*dy) * resolution**2 <= radius**2
    free = (grid >= 0) & (grid <= 25)
    out = np.ones_like(free)
    # Each row of the disk stencil is one horizontal interval. Filter each
    # distinct interval in linear time, then intersect its two shifted rows.
    widths = touches.sum(axis=1)-1
    for width in np.unique(widths[widths >= 0]):
        filled = ndimage.minimum_filter1d(free, 2*width+1, axis=1, mode="constant", cval=0)
        for shift in np.flatnonzero(widths == width):
            if shift == 0:
                out &= filled
            else:
                out[:shift] = out[-shift:] = False
                out[shift:] &= filled[:-shift]
                out[:-shift] &= filled[shift:]
    return out


def _anchors(cells, resolution):
    # Sample a long frontier at separated locations. One centroid alone can
    # sit in a narrow cul-de-sac even when the rest faces a broad room.
    mean = cells.mean(axis=0)
    index = int(np.argmin(np.sum((cells-mean)**2, axis=1)))
    nearest = np.full(len(cells), np.inf)
    for _ in range(5):
        point = cells[index]
        yield point
        nearest = np.minimum(nearest, np.sum((cells-point)**2, axis=1))
        index = int(np.argmax(nearest))
        if nearest[index] * resolution**2 < 1.2**2:
            break


def _clear_sight(free, a, b):
    """Require known free centreline and both sides of diagonal cell crossings."""
    r, c = map(int, a)
    dr, dc = int(b[0])-r, int(b[1])-c
    nr, nc = abs(dr), abs(dc)
    sr, sc = (dr > 0)-(dr < 0), (dc > 0)-(dc < 0)
    i = j = 0
    while i < nr or j < nc:
        tr, tc = (1+2*i)*nc, (1+2*j)*nr
        if tr == tc and not (free[r+sr, c] and free[r, c+sc]):
            return False
        if tr <= tc:
            i += 1
            r += sr
        if tc <= tr:
            j += 1
            c += sc
        if not free[r, c]:
            return False
    return True


def _stage(anchor, interior, free, resolution):
    near = math.ceil(1.2 / resolution)
    r, c = anchor
    y0, x0 = max(0, r-near), max(0, c-near)
    cells = np.argwhere(interior[y0:r+near+1, x0:c+near+1]) + (y0, x0)
    offsets = np.sum((cells-anchor)**2, axis=1)
    for i in np.argsort(offsets, kind="stable"):
        if offsets[i] * resolution**2 > 1.2**2:
            break
        if _clear_sight(free, anchor, cells[i]):
            return tuple(cells[i])
    return None


def _tours(outward, between):
    """Exact shortest open visit through the shortlist, conditional on each first stop."""
    n = len(outward)
    @lru_cache(None)
    def tail(i, mask):
        if not mask:
            return 0., ()
        paths = []
        for j in range(n):
            if mask & (1 << j):
                length, order = tail(j, mask ^ (1 << j))
                paths.append((between[i][j]+length, (j, *order)))
        return min(paths)
    result = []
    for first, distance in enumerate(outward):
        rest, order = tail(first, ((1 << n)-1) ^ (1 << first))
        result.append((distance+rest, (first, *order)))
    return result


@dataclass(frozen=True)
class View:
    cluster: int | tuple
    gain_m2: float
    yaw: float | None


@dataclass(frozen=True)
class Choice:
    frontier: Frontier
    gain_m2: float
    path_m: float
    tour_m: float
    tour_order: tuple
    yaw: float | None


class ClusterTour:
    """One map revision. Per-view gain and pairwise path costs survive rover motion."""
    MAX_TOUR = 6

    def __init__(self, grid, resolution, origin, pose, min_length, clearance, component, interior, previous=None):
        self.grid, self.resolution, self.origin = grid, resolution, origin
        self.views, self.frontiers, self.unstaged, self.pairs = {}, [], [], {}
        self.pair_routes = None
        self.cluster_count = 0
        mask = frontier_mask(grid, clearance_cells=math.ceil(clearance / resolution)) & component
        labels, _ = ndimage.label(mask, np.ones((3, 3), dtype=bool))
        strict = interior & component
        prev = None
        if previous is not None:
            col, row = (math.floor((p-o)/resolution) for p, o in zip(previous, origin))
            if 0 <= row < grid.shape[0] and 0 <= col < grid.shape[1] and strict[row, col]:
                prev = (row, col)

        def xy(cell):
            return (origin[0] + (cell[1]+.5)*resolution, origin[1] + (cell[0]+.5)*resolution)

        for cluster, box in enumerate(ndimage.find_objects(labels), start=1):
            cells = np.argwhere(labels[box] == cluster) + (box[0].start, box[1].start)
            length = len(cells)*resolution
            if length < min_length:
                continue
            self.cluster_count += 1
            anchors = list(_anchors(cells, resolution))
            staged = {}
            for anchor in anchors:
                cell = _stage(anchor, strict, component, resolution)
                if cell is not None:
                    staged.setdefault(cell, anchor)
            if prev is not None:
                anchor = cells[np.argmin(np.sum((cells-prev)**2, axis=1))]
                if np.linalg.norm(anchor-prev)*resolution <= 1.2 and _clear_sight(component, anchor, prev):
                    staged.setdefault(prev, anchor)
            added = False
            for cell, anchor in staged.items():
                pos = xy(cell)
                if pos in self.views:      # two fragments can share a standing location
                    added = True
                    continue
                gain = visible_gain(grid, *cell, resolution)
                if gain <= 0:
                    continue
                yaw = math.atan2(anchor[0]-cell[0], anchor[1]-cell[1])
                self.views[pos] = View(cluster, gain, yaw)
                self.frontiers.append(Frontier(*pos, len(cells), length, math.dist(pos, pose[:2])))
                added = True
            if not added:
                pos = xy(anchors[0])
                self.unstaged.append(Frontier(*pos, len(cells), length, math.dist(pos, pose[:2])))

    def have_attempted(self, attempts, radius=.6):
        visited = {v.cluster for pos, v in self.views.items()
                   if any(math.dist(pos, a) < radius for a in attempts)}
        return bool(self.views) and visited == {v.cluster for v in self.views.values()}

    def choose(self, frontiers, routes, pose, previous=None):
        """First select a high-gain view per cluster, then penalise extra tour travel."""
        if self.pair_routes is not routes:
            self.pairs.clear()
            self.pair_routes = routes
        positions = [(f.x, f.y) for f in frontiers]
        costs = routes.distances(pose[:2], positions, "rover", rover=pose)
        best = {}
        previous_view = None
        for f, xy, distance in zip(frontiers, positions, costs):
            if not math.isfinite(distance):
                continue
            view = self.views.get(xy)
            if view is None:       # a separately generated, footprint-checked alternate
                col, row = (math.floor((p-o)/self.resolution) for p, o in zip(xy, self.origin))
                view = View(xy, visible_gain(self.grid, row, col, self.resolution), None)
            if view.gain_m2 <= 0:
                continue
            # A target inside the mission's arrival tolerance still costs one observation.
            utility = view.gain_m2 / max(.5, distance)
            item = (utility, xy, f, view, distance)
            if view.cluster not in best or utility > best[view.cluster][0]:
                best[view.cluster] = item
            if previous is not None and math.dist(previous, xy) < .15:
                if previous_view is None or utility > previous_view[0]:
                    previous_view = item
        if not best:
            return None
        if previous_view is not None and previous_view[0] >= .85 * best[previous_view[3].cluster][0]:
            best[previous_view[3].cluster] = previous_view
        short = sorted(best.values(), key=lambda item: -item[0])[:self.MAX_TOUR]
        points = [item[1] for item in short]
        if any((p,q) not in self.pairs for i,p in enumerate(points) for q in points[i+1:]):
            matrix = routes.pair_distances(points)
            for i, pos in enumerate(points):
                for j, other in enumerate(points[i+1:], start=i+1):
                    self.pairs[pos, other] = self.pairs[other, pos] = float(matrix[i,j])
        outward = [item[4] for item in short]
        between = [[self.pairs.get((a, b), 0.) for b in points] for a in points]
        tours = _tours(outward, between)
        shortest = min(t[0] for t in tours)
        # For equally informative views prefer an early gain and a short total
        # tour. A dead-end detour has to repay its extra metres with more gain.
        scores = [item[3].gain_m2 / (max(.5, item[4]) + t[0]-shortest) for item, t in zip(short, tours)]
        index = int(np.argmax(scores))
        if previous_view is not None:
            for i, item in enumerate(short):
                if item[1] == previous_view[1] and scores[i] >= .85*scores[index]:
                    index = i
        _, _, target, view, distance = short[index]
        length, order = tours[index]
        return Choice(target, view.gain_m2, distance, length, tuple(points[i] for i in order), view.yaw)
