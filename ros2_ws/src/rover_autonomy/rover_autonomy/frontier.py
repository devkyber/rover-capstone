"""Frontier detection on an occupancy grid (numpy only, tested without ROS).

A frontier cell is known-free and touches unknown space (4-neighbourhood).
Cells closer than `clearance` to an obstacle are dropped, since the rover
could not stand there. The rest are grouped into 8-connected clusters; each
cluster becomes a candidate goal at the cluster cell nearest its centroid
(always a reachable free cell, unlike the centroid itself).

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
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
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


def find_frontiers(grid, resolution, origin, robot_xy, min_length=0.4,
                   clearance=0.3, blacklist=(), blacklist_radius=0.6):
    """Candidate exploration goals, nearest-first is up to the caller."""
    grid = np.asarray(grid)
    mask = frontier_mask(grid, clearance_cells=int(math.ceil(clearance / resolution)))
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
