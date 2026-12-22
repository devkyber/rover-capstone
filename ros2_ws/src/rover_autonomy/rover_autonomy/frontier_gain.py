"""Possible new mapped area visible from the remaining frontier viewpoints."""
import math
from functools import lru_cache

import numpy as np


# Local visibility estimate for one more observation at each viewpoint. Unknown
# cells are transparent, including beyond the SLAM grid edge; actual gain can be
# smaller if an unseen object occludes the view. One square metre is roughly a
# metre of new floor in a metre-wide aisle. More possible area keeps retries alive.
LOOKAHEAD_M = 2.0
LOW_REMAINING_M2 = 1.0


def _window(grid, row, col, n):
    h, w = grid.shape
    # Outside the published grid is unknown. Copy only the small local window,
    # so runtime depends on the lookahead and resolution rather than map size.
    patch = np.full((2*n + 1, 2*n + 1), -1, dtype=np.int8)
    top, left = max(0, row-n), max(0, col-n)
    bottom, right = min(h, row+n+1), min(w, col+n+1)
    patch[top-row+n:bottom-row+n, left-col+n:right-col+n] = grid[top:bottom, left:right]
    return patch


def _visible_unknown(grid, row, col, radius, resolution):
    """Cell centres inside the disk with no observed wall on the line of sight."""
    n = math.ceil(radius / resolution)
    patch = _window(grid, row, col, n)
    ys, xs = np.nonzero(patch < 0)
    ys, xs = ys-n, xs-n
    disk = (xs*xs + ys*ys) * resolution**2 <= radius**2
    ys, xs = ys[disk], xs[disk]
    # Integer grid traversal from the viewpoint cell centre to each unknown
    # cell centre. At a corner crossing both adjoining cells must be clear.
    ax, ay = np.abs(xs), np.abs(ys)
    sx, sy = np.sign(xs), np.sign(ys)
    x, y = np.zeros_like(xs), np.zeros_like(ys)
    visible = np.ones(len(xs), dtype=bool)
    while True:
        active = visible & ((x != xs) | (y != ys))
        if not np.any(active):
            break
        tx = (1 + 2*np.abs(x)) * ay
        ty = (1 + 2*np.abs(y)) * ax
        cross_x, cross_y = active & (tx <= ty), active & (ty <= tx)
        corner = cross_x & cross_y
        if np.any(corner):
            visible[corner] &= ((patch[n+y[corner], n+x[corner]+sx[corner]] < 65)
                                & (patch[n+y[corner]+sy[corner], n+x[corner]] < 65))
        x[cross_x] += sx[cross_x]
        y[cross_y] += sy[cross_y]
        visible &= patch[n+y, n+x] < 65
    return zip((row + ys[visible]).tolist(), (col + xs[visible]).tolist())


@lru_cache(maxsize=3)
def _sight_lines(n):
    """Sparse supercover rays from a cell centre through its square neighbourhood."""
    from scipy.sparse import coo_matrix

    width = 2*n + 1
    ys, xs = np.mgrid[-n:n+1, -n:n+1].reshape(2, -1)
    target = np.arange(width**2, dtype=np.int32)
    ax, ay, sx, sy = np.abs(xs), np.abs(ys), np.sign(xs), np.sign(ys)
    x, y = np.zeros_like(xs), np.zeros_like(ys)
    rows, cols = [], []
    def record(mask, xx, yy):
        rows.append(target[mask])
        cols.append(((yy[mask]+n)*width + xx[mask]+n).astype(np.int32))

    while np.any(active := ((x != xs) | (y != ys))):
        tx, ty = (1 + 2*np.abs(x))*ay, (1 + 2*np.abs(y))*ax
        step_x, step_y = active & (tx <= ty), active & (ty <= tx)
        corner = step_x & step_y
        record(corner, x + sx, y)
        record(corner, x, y + sy)
        x[step_x] += sx[step_x]
        y[step_y] += sy[step_y]
        record(active, x, y)
    row, col = np.concatenate(rows), np.concatenate(cols)
    rays = coo_matrix((np.ones(len(row), dtype=np.int16), (row, col)),
                      shape=(width**2, width**2)).tocsr()
    return rays, xs*xs + ys*ys


def visible_gain(grid, row, col, resolution, radius=LOOKAHEAD_M):
    """Possible new square metres under the same occlusion model as remaining_gain_m2."""
    n = math.ceil(radius / resolution)
    if n > 48 or n < 1:
        return sum(1 for _ in _visible_unknown(grid, row, col, radius, resolution)) * resolution**2
    patch = _window(grid, row, col, n).ravel()
    rays, squared = _sight_lines(n)
    unknown = (patch < 0) & (squared * resolution**2 <= radius**2)
    if np.any(patch >= 65):
        unknown &= (rays @ (patch >= 65)) == 0
    return float(np.count_nonzero(unknown)) * resolution**2


def remaining_gain_m2(grid, resolution, origin, frontiers, lookahead=LOOKAHEAD_M):
    """Union of possibly visible unknown cells, counting overlapping views once."""
    unknown = set()
    for frontier in frontiers:
        col = math.floor((frontier.x - origin[0]) / resolution)
        row = math.floor((frontier.y - origin[1]) / resolution)
        unknown.update(_visible_unknown(grid, row, col, lookahead, resolution))
    return len(unknown) * resolution**2


def visible_unknown_from(grid, resolution, origin, xy):
    """Unknown cell coordinates a viewpoint could observe on the current grid."""
    col = math.floor((xy[0] - origin[0]) / resolution)
    row = math.floor((xy[1] - origin[1]) / resolution)
    return set(_visible_unknown(grid, row, col, LOOKAHEAD_M, resolution))
