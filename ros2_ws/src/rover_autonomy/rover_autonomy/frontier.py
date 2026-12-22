"""Frontier detection on an occupancy grid (numpy only, tested without ROS).

A frontier cell is known-free and touches unknown space (4-neighbourhood).
Cells closer than `clearance` to an obstacle are dropped, since the rover
could not stand there. The rest are grouped into 8-connected clusters; each
cluster is represented by the free cell nearest its centroid. The mission
can position its goal inside the measured area to keep the footprint away
from unknown cells.

Grid convention (nav_msgs/OccupancyGrid): row-major data[y, x], -1 unknown,
0..100 occupancy probability, origin = world position of cell (0, 0) corner.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Frontier:
    x: float            # goal, map frame (m)
    y: float
    size: int           # cells
    length: float       # m, size * resolution
    distance: float     # m, straight line from the robot


def _dilate(mask, r):
    if r <= 0:
        return mask
    out = mask.copy()
    h, w = mask.shape
    ry, rx = min(r, h - 1), min(r, w - 1)
    for dy in range(-ry, ry + 1):
        for dx in range(-rx, rx + 1):
            if dx * dx + dy * dy > r * r:
                continue
            ys = slice(max(0, dy), h + min(0, dy))
            yd = slice(max(0, -dy), h + min(0, -dy))
            xs = slice(max(0, dx), w + min(0, dx))
            xd = slice(max(0, -dx), w + min(0, -dx))
            out[yd, xd] |= mask[ys, xs]
    return out


def frontier_mask(grid, free_max=25, occupied_min=65, clearance_cells=0):
    unknown = grid < 0
    free = (grid >= 0) & (grid <= free_max)
    near_unknown = np.zeros_like(unknown)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]
    blocked = _dilate(grid >= occupied_min, clearance_cells)
    return free & near_unknown & ~blocked


def connected_free(grid, resolution, origin, robot_xy):
    """Four-connected known-free area at the rover, filled one row span at a time."""
    free = (grid >= 0) & (grid <= 25)
    h, w = free.shape
    x, y = (np.asarray(robot_xy) - origin) / resolution
    sx, sy = math.floor(x), math.floor(y)
    if not (0 <= sx < w and 0 <= sy < h and free[sy, sx]):
        # The scan can leave a small unobserved patch directly under the robot.
        r = math.ceil(0.25 / resolution)
        x0, x1, y0, y1 = max(0, sx-r), min(w, sx+r+1), max(0, sy-r), min(h, sy+r+1)
        if x0 >= x1 or y0 >= y1:
            return None
        rows, cols = np.nonzero(free[y0:y1, x0:x1])
        if not len(rows):
            return None
        distance = (cols+x0+.5-x)**2 + (rows+y0+.5-y)**2
        closest = int(np.argmin(distance))
        if distance[closest] > (0.25 / resolution)**2:
            return None
        sx, sy = int(cols[closest]+x0), int(rows[closest]+y0)
    changes = np.diff(free.astype(np.int8), axis=1, prepend=np.int8(0), append=np.int8(0))
    starts = [np.flatnonzero(row == 1) for row in changes]
    stops = [np.flatnonzero(row == -1) for row in changes]
    seen = [np.zeros(len(row), dtype=bool) for row in starts]
    seed = int(np.searchsorted(starts[sy], sx, side="right") - 1)
    seen[sy][seed] = True
    queue = deque([(sy, seed)])
    reached = np.zeros_like(free)
    while queue:
        row, i = queue.popleft()
        lo, hi = starts[row][i], stops[row][i]
        reached[row, lo:hi] = True
        for adj in (row-1, row+1):
            if 0 <= adj < h:
                first = np.searchsorted(stops[adj], lo, side="right")
                last = np.searchsorted(starts[adj], hi)
                for j in np.flatnonzero(~seen[adj][first:last]) + first:
                    seen[adj][j] = True
                    queue.append((adj, j))
    return reached


def interior_viewpoints(grid, resolution, clearance):
    """Cells with enough measured map around them to place the footprint."""
    free = (grid >= 0) & (grid <= 25)
    r = max(0, math.ceil(clearance / resolution))
    blocked = _dilate(~np.pad(free, r, constant_values=False), r)
    return ~blocked[r:r + grid.shape[0], r:r + grid.shape[1]]


def _nearest_viewpoint(gy, gx, mask, reachable, radius):
    h, w = mask.shape
    y0, y1 = max(0, gy-radius), min(h, gy+radius+1)
    x0, x1 = max(0, gx-radius), min(w, gx+radius+1)
    rows, cols = np.nonzero(mask[y0:y1, x0:x1])
    if not len(rows):
        return gy, gx
    rows, cols = rows + y0, cols + x0
    dy, dx = rows - gy, cols - gx
    distance = dx * dx + dy * dy
    step = np.linspace(0.0, 1.0, radius + 1)
    ray_y = gy + np.rint(step[:, None] * dy).astype(int)
    ray_x = gx + np.rint(step[:, None] * dx).astype(int)
    direct = (distance <= radius ** 2) & reachable[ray_y, ray_x].all(axis=0)
    if not np.any(direct):
        return gy, gx
    best = int(np.argmin(np.where(direct, distance, np.inf)))
    return int(rows[best]), int(cols[best])


def find_frontiers(grid, resolution, origin, robot_xy, min_length=0.4,
                   clearance=0.3, blacklist=(), blacklist_radius=0.6, reachable=None, viewpoints=None):
    """Candidate exploration goals, nearest-first is up to the caller."""
    grid = np.asarray(grid)
    mask = frontier_mask(grid, clearance_cells=int(math.ceil(clearance / resolution)))
    if reachable is not None:
        mask &= reachable
    seen = np.zeros_like(mask)
    h, w = mask.shape
    ox, oy = origin
    out = []
    for sy, sx in zip(*np.nonzero(mask)):
        if seen[sy, sx]:
            continue
        cells = []
        q = deque([(sy, sx)])
        seen[sy, sx] = True
        while q:
            cy, cx = q.popleft()
            cells.append((cy, cx))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    ny, nx = cy + dy, cx + dx
                    if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        q.append((ny, nx))
        length = len(cells) * resolution
        if length < min_length:
            continue
        arr = np.array(cells, float)
        cy, cx = arr.mean(axis=0)
        k = int(np.argmin((arr[:, 0] - cy) ** 2 + (arr[:, 1] - cx) ** 2))
        gy, gx = cells[k]
        if viewpoints is not None and reachable is not None:
            gy, gx = _nearest_viewpoint(gy, gx, viewpoints, reachable, math.ceil(.85 / resolution))
        x = ox + (gx + 0.5) * resolution
        y = oy + (gy + 0.5) * resolution
        if any(math.hypot(x - bx, y - by) < blacklist_radius for bx, by in blacklist):
            continue
        out.append(Frontier(x, y, len(cells), length,
                            math.hypot(x - robot_xy[0], y - robot_xy[1])))
    return out


def choose(frontiers, gain=1.0, previous=None, hysteresis=0.5):
    """Lowest cost = distance - gain * length; keeps the previous target unless a
    candidate is clearly better (avoids flip-flopping between two frontiers)."""
    if not frontiers:
        return None
    def cost(f):
        return f.distance - gain * min(f.length, 3.0)
    best = min(frontiers, key=cost)
    if previous is not None:
        same = [f for f in frontiers if math.hypot(f.x - previous[0], f.y - previous[1]) < 0.5]
        if same and cost(same[0]) - cost(best) < hysteresis:
            return same[0]
    return best
