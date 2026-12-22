"""Continuous translation clearance and direction selection for swerve recovery.

The ROS node in escape_node checks the current scan on each recovery tick.
"""

import math

import numpy as np
from .terrain import SWEEP_PADDING_M

HEADINGS = np.radians(np.arange(0, 360, 15))
NAV_SCAN_MAX_AGE_S = 0.55


def drop_free_distance(points, heading, radius, limit):
    """Clip a straight slide at the swept-tyre disk around any remembered lip."""
    radius += SWEEP_PADDING_M
    direction = np.array([math.cos(heading), math.sin(heading)])
    along = points @ direction
    clearance_sq = np.einsum("ij,ij->i", points, points) - radius**2
    approaching = along > 1e-12
    if np.any(approaching & (clearance_sq <= 0.0)):
        return 0.0
    # Points already in the disk may separate throughout the slide.
    discriminant = along**2 - clearance_sq
    hit = approaching & (discriminant > 0)
    return float(np.min(along[hit] - np.sqrt(discriminant[hit]), initial=limit))


def _entry_in_strip(points, direction, half_x, half_y, limit):
    """Earliest interior entry of rays p+s*d into an axis-aligned rectangle."""
    near = np.zeros(len(points))
    far = np.full(len(points), limit, dtype=float)
    for axis, half in enumerate((half_x, half_y)):
        speed = direction[axis]
        coord = points[:, axis]
        if abs(speed) < 1e-12:
            far[np.abs(coord) >= half] = -1
            continue
        a, b = (-half - coord) / speed, (half - coord) / speed
        near = np.maximum(near, np.minimum(a, b))
        far = np.minimum(far, np.maximum(a, b))
    return float(np.min(np.where(near < far - 1e-12, near, limit), initial=limit))


def _separating_wall_points(points, half, gaps, travel, margin, delta, adjacent):
    """Returns on a continuous wall alongside a face we move parallel to or away from.

    A run may share its closest gap only if a supporting plane through the
    whole run proves that this gap is maintained for the entire translation.
    Isolated points and surfaces across a gap keep their individual margins.
    """
    exempt = np.zeros(len(points), dtype=bool)
    if len(points) < 3:
        return exempt
    for axis in (0, 1):
        aligned = np.abs(delta[:, axis]) <= 0.25 * np.abs(delta[:, 1 - axis])
        for sign in (-1, 1):
            if sign * travel[axis] > 1e-12:
                continue
            gap = sign * points[:, axis] - half[axis]
            strip = (gap > 0.0) & (gap <= margin + 1e-12)
            pairs = adjacent & aligned & strip[:-1] & strip[1:]
            edges = np.flatnonzero(np.diff(np.r_[False, pairs, False]))
            for start, end in edges.reshape(-1, 2):
                if end - start < 2:  # at least three consecutive measured returns
                    continue
                run = slice(start, end + 1)
                if gap[run].min() >= min(margin, gaps[run].min()) - 1e-12:
                    exempt[run] = True
    return exempt


def free_distance(points, heading, half_len, half_wid, margin, limit=0.4, step=None, *, physical_half=None):
    """Translate fixed rectangle, retaining min(initial per-point clearance, margin).

    Distant observations clip travel at the first boundary of the rounded rectangle.
    Near an individual return its gap must not decrease. A supported wall may
    keep its closest gap while the rover slides along or away from it.
    Interior observations must separate throughout the slide. With physical_half,
    only padding overlap is allowed, and the slide must avoid the physical box.
    Empty or non-finite sensor input yields zero available distance.
    """
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    geometry = _slide_geometry(p, half_len, half_wid, margin, limit)
    return _free_distance(p, geometry, heading, margin, limit, physical_half) if geometry is not None else 0.0


def _slide_geometry(p, half_len, half_wid, margin, limit):
    if not len(p) or not np.isfinite(p).all():
        return None
    if min(half_len, half_wid, margin, limit) <= 0:
        raise ValueError("Positive footprint, separation and horizon required")
    half = np.array([half_len, half_wid])
    outside = p - np.clip(p, -half, half)
    gaps = np.linalg.norm(outside, axis=1)
    delta = np.diff(p, axis=0)
    adjacent = np.hypot(delta[:, 0], delta[:, 1]) <= 2 * margin
    return half, outside, gaps, delta, adjacent


def _free_distance(p, geometry, heading, margin, limit, physical_half):
    half, outside, gaps, delta, adjacent = geometry
    hx, hy = half
    d = -np.array([math.cos(heading), math.sin(heading)])
    supported = _separating_wall_points(p, half, gaps, -d, margin, delta, adjacent)
    if supported.any():
        p, outside, gaps = p[~supported], outside[~supported], gaps[~supported]
    touching = gaps <= 1e-12
    if np.any(touching):
        q = p[touching]
        # Inside the box the signed distance is the largest of its four face functions.
        faces = np.column_stack((q[:, 0] - hx, -q[:, 0] - hx, q[:, 1] - hy, -q[:, 1] - hy))
        active = faces >= faces.max(axis=1, keepdims=True) - 1e-12
        derivatives = np.array([d[0], -d[0], d[1], -d[1]])
        if (np.where(active, derivatives, -np.inf).max(axis=1) <= 1e-12).any():
            return 0.0
        # Signed distance to the padded box is convex along the slide. Its
        # positive initial derivative proves separation at every later position.
        if physical_half is not None:
            if (np.all(np.abs(q) <= physical_half, axis=1).any()
                    or _entry_in_strip(q, d, *physical_half, limit) < limit):
                return 0.0
    near = (~touching) & (gaps <= margin)
    # Distance to a convex set is convex along each line. A nonnegative
    # derivative at s=0 suffices to keep initial clearance for the entire slide.
    if ((outside[near] @ d) < -1e-12).any():
        return 0.0
    # The gap to a rectangle can shrink by at most the translation length.
    # Returns beyond that bound cannot enter either strip or a corner disk.
    far = p[(gaps > margin) & (gaps <= margin + limit + 1e-12)]
    if not len(far):
        return limit
    best = min(_entry_in_strip(far, d, hx + margin, hy, limit),
               _entry_in_strip(far, d, hx, hy + margin, limit))
    # The two strips and four corner disks form the exact Euclidean offset of the box.
    for corner in ((-hx, -hy), (-hx, hy), (hx, -hy), (hx, hy)):
        q = far - corner
        proj = q @ d
        perp = q[:, 0] * d[1] - q[:, 1] * d[0]
        disc = margin ** 2 - perp ** 2
        roots = np.sqrt(np.maximum(0., disc))
        first = -proj - roots
        last = -proj + roots
        valid = (disc > 1e-15) & (last > 0.) & (first >= -1e-12)
        best = min(best, float(np.min(np.where(valid, np.maximum(0., first), limit), initial=limit)))
    return max(0., best)


def scan_change(r_old, r_new, max_range=6.0):
    """Largest coherent range change in overlapping angular sectors."""
    a, b = np.asarray(r_old, float), np.asarray(r_new, float)
    if a.shape != b.shape:
        return math.inf
    ok = np.isfinite(a) & np.isfinite(b) & (a > 0.05) & (b > 0.05) & (a < max_range) & (b < max_range)
    sectors = []
    for indices in np.array_split(np.arange(a.size), 12):
        paired = indices[ok[indices]]
        if len(paired) < 10:
            continue
        changes = a[paired] - b[paired]
        median = np.median(changes)
        # A signed median cancels independent range noise. Discount its
        # sampling uncertainty (three standard errors estimated from MAD).
        uncertainty = 5.6 * np.median(np.abs(changes - median)) / math.sqrt(len(paired))
        sectors.append(max(0., abs(median) - uncertainty))
    return float(max(sectors)) if len(sectors) >= 3 else math.inf


def nearest_free(grid, res, origin, pose, max_dist=0.8, lethal=99):
    """Nearest known cell below `lethal` (0-100 costmap scale) within max_dist.

    grid: (H, W) int array, -1 unknown; origin (x, y) of cell (0, 0); pose
    (x, y, yaw) of base_link in the grid frame. Returns (heading in base_link,
    distance) or None. "Start in lethal space" is a costmap fact (the centre
    cell is within the inscribed radius of a mark, static wall or inflated
    depth point), so the way out is read from the same costmap; the scan only
    checks that the slide is physically free.
    """
    g = np.asarray(grid)
    x, y, yaw = pose
    n = int(max_dist / res) + 1
    ci, cj = int((y - origin[1]) / res), int((x - origin[0]) / res)
    i0, i1 = max(ci - n, 0), min(ci + n + 1, g.shape[0])
    j0, j1 = max(cj - n, 0), min(cj + n + 1, g.shape[1])
    sub = g[i0:i1, j0:j1]
    ii, jj = np.nonzero((sub >= 0) & (sub < lethal))
    if not len(ii):
        return None
    cx = origin[0] + (jj + j0 + 0.5) * res
    cy = origin[1] + (ii + i0 + 0.5) * res
    d = np.hypot(cx - x, cy - y)
    k = int(d.argmin())
    if d[k] > max_dist:
        return None
    h = math.atan2(cy[k] - y, cx[k] - x) - yaw
    return math.atan2(math.sin(h), math.cos(h)), float(d[k])


def lethal_points(grid, resolution, origin, pose, radius):
    """Sample actual lethal cells near the rover in its current heading frame."""
    x, y, yaw = pose
    centre = np.floor((np.array([x, y]) - origin) / resolution).astype(int)
    extent = math.ceil(radius / resolution)
    x0, y0 = np.maximum(centre - extent, 0)
    x1, y1 = np.minimum(centre + extent + 1, grid.shape[::-1])
    if x0 >= x1 or y0 >= y1:
        return np.empty((0, 2))
    rows, cols = np.nonzero(grid[y0:y1, x0:x1] == 100)
    delta = (np.column_stack((cols + x0, rows + y0)) + .5) * resolution + origin - (x, y)
    c, s = math.cos(yaw), math.sin(yaw)
    return delta @ np.array([[c, -s], [s, c]])


def mapped_free_distance(points, heading, half_len, half_wid, margin, limit):
    """Enter no new lethal cells and reduce any overlap already at the start."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    half = np.array([half_len + margin, half_wid + margin])
    inside = (np.abs(points) < half).all(axis=1)
    motion = -np.array([math.cos(heading), math.sin(heading)])
    distance = _entry_in_strip(points[~inside], motion, *half, limit)
    if inside.any() and (np.abs(points[inside] + distance * motion) < half).all():
        return 0.0
    return distance


def choose_heading(points, half_len, half_wid, margin, limit=0.4, headings=HEADINGS, *,
                   physical_half=None, drop_points=None, drop_radius=0.0, map_points=(), map_margin=None):
    """(heading, free distance) with the most room; None if nowhere >= 3 cm."""
    p = np.asarray(points, float).reshape(-1, 2)
    geometry = _slide_geometry(p, half_len, half_wid, margin, limit)
    if geometry is None:
        return None
    map_margin = margin if map_margin is None else map_margin
    near = p[np.argmin(np.hypot(p[:, 0], p[:, 1]))]
    away = math.atan2(-near[1], -near[0])
    best = None
    for h in headings:
        f = _free_distance(p, geometry, h, margin, limit, physical_half)
        if len(map_points) and f > 0:
            f = mapped_free_distance(map_points, h, half_len, half_wid, map_margin, f)
        if drop_points is not None:
            f = min(f, drop_free_distance(drop_points, h, drop_radius, limit))
        if f < 0.03:
            continue
        score = f + 0.02 * math.cos(h - away)         # tie-break: away from the nearest point
        if best is None or score > best[0]:
            best = (score, h, f)
    if best is None or best[2] < 0.03:
        return None
    return best[1], best[2]


def main():
    from .escape_node import main as run_node
    run_node()


if __name__ == "__main__":
    main()
