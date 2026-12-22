"""Continuous translation clearance and direction selection for swerve recovery.

The ROS node in escape_node checks the current scan on each recovery tick.
"""

import math

import numpy as np

HEADINGS = np.radians(np.arange(0, 360, 15))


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


def _separating_wall_points(points, half, gaps, travel, margin):
    """Returns on a continuous wall alongside a face we move parallel to or away from.

    A run may share its closest gap only if a supporting plane through the
    whole run proves that this gap is maintained for the entire translation.
    Isolated points and surfaces across a gap keep their individual margins.
    """
    exempt = np.zeros(len(points), dtype=bool)
    if len(points) < 3:
        return exempt
    delta = np.diff(points, axis=0)
    adjacent = np.hypot(delta[:, 0], delta[:, 1]) <= 2 * margin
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


def free_distance(points, heading, half_len, half_wid, margin, limit=0.4, step=None):
    """Translate fixed rectangle, retaining min(initial per-point clearance, margin).

    Distant observations clip travel at the first boundary of the rounded rectangle.
    Near an individual return its gap must not decrease. A supported wall may
    keep its closest gap while the rover slides along or away from it.
    Require existing interior observations to become less deeply embedded immediately.
    Empty or non-finite sensor input yields zero available distance.
    """
    hx, hy = half_len, half_wid
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if not len(p) or not np.isfinite(p).all():
        return 0.0
    if min(hx, hy, margin, limit) <= 0:
        raise ValueError("Positive footprint, separation and horizon required")
    d = -np.array([math.cos(heading), math.sin(heading)])
    half = np.array([hx, hy])
    outside = p - np.clip(p, -half, half)
    gaps = np.linalg.norm(outside, axis=1)
    supported = _separating_wall_points(p, half, gaps, -d, margin)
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
    near = (~touching) & (gaps <= margin)
    # Distance to a convex set is convex along each line. A nonnegative
    # derivative at s=0 suffices to keep initial clearance for the entire slide.
    if ((outside[near] @ d) < -1e-12).any():
        return 0.0
    far = p[gaps > margin]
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


def scan_change(r_old, r_new, max_range=3.0):
    """Median |range change| over beams valid in both scans (same frame)."""
    a, b = np.asarray(r_old, float), np.asarray(r_new, float)
    if a.shape != b.shape:
        return math.inf
    ok = np.isfinite(a) & np.isfinite(b) & (a > 0.05) & (b > 0.05) & (a < max_range) & (b < max_range)
    if ok.sum() < 30:
        return math.inf
    return float(np.median(np.abs(a[ok] - b[ok])))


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


def shorter_slide(remaining, *limits):
    """Shorten to a newly observed bound, with room for one more update."""
    if not all(math.isfinite(d) and d > 0 for d in (remaining, *limits)):
        return 0.
    room = min(limits)
    if room >= remaining:
        return remaining
    return room - .01 if room >= .04 else 0.


def fresh_directions(headings, last_slide, now, goal, pos, yaw):
    """Prefer another exit after returning to the same odometry position."""
    if last_slide is None or goal is None or pos is None or yaw is None:
        return headings
    stamp, previous, start, direction = last_slide
    if goal != previous or now - stamp > 20. or math.dist(start, pos) > .12:
        return headings
    return tuple(h for h in headings if abs(math.remainder(yaw+h-direction, math.tau)) > math.pi/4)


def choose_heading(points, half_len, half_wid, margin, limit=0.4, headings=HEADINGS, *, slide_limit=None):
    """(heading, free distance) with the most room; None if nowhere >= 3 cm."""
    p = np.asarray(points, float).reshape(-1, 2)
    if not len(p):
        return None
    near = p[np.argmin(np.hypot(p[:, 0], p[:, 1]))]
    away = math.atan2(-near[1], -near[0])
    best = None
    for h in headings:
        f = free_distance(p, h, half_len, half_wid, margin, limit)
        if slide_limit is not None and f >= 0.03:
            f = min(f, slide_limit(h, f))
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
