"""Bounded first recovery after a failed FollowPath, available in clutter trials."""
import math
import numpy as np

from .escape import _entry_in_strip, drop_free_distance, free_distance, lethal_points, mapped_free_distance


EARLY_BACKUP_M = 0.15
EARLY_BACKUP_MPS = 0.08
BT_REPLACEMENTS = {
    "<!-- optional early recovery -->": (
        f'<Fallback><BackUp backup_dist="{EARLY_BACKUP_M:.2f}" backup_speed="{EARLY_BACKUP_MPS:.2f}"'
        ' time_allowance="8"/>'
    ),
    "<!-- end optional early recovery -->": "</Fallback>",
}
# Nav2's BackUp asks for straight reverse and only measures the distance
# travelled. When the measured reverse is blocked, a swerve rover can leave
# the same distance diagonally backwards or sideways. Straight reverse first,
# then the directions closest to it.
BACKUP_HEADINGS = (math.pi, 5 * math.pi / 6, -5 * math.pi / 6, 3 * math.pi / 4, -3 * math.pi / 4,
                   math.pi / 2, -math.pi / 2)


def backup_grid_clear(grid, res, origin, pose, heading, distance, half, margin):
    """None means missing coverage; False means a measured blocked sweep."""
    g, origin = np.asarray(grid), np.asarray(origin)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    extent = np.abs([[c, -s], [s, c]]) @ (np.asarray(half) + margin)
    seen_free = blocked = False
    steps = max(1, math.ceil(distance / (res / 2)))
    for i in range(steps + 1):
        p = np.asarray(pose[:2]) + distance*i/steps*np.array([math.cos(heading+pose[2]), math.sin(heading+pose[2])])
        if np.any(p-extent < origin) or np.any(p+extent >= origin+np.asarray(g.shape[::-1])*res):
            return None
        x, y = np.floor((p-origin)/res).astype(int)
        cost = g[y, x]
        if cost < 0:
            return None
        blocked |= cost >= 99 and seen_free
        seen_free |= cost < 99
        if i == steps and cost >= 99:
            blocked = True
    padding = margin + res / math.sqrt(2)
    points = lethal_points(g, res, origin, pose, math.hypot(*half) + padding + distance)
    pad = np.asarray(half) + padding
    inside = (abs(points) < pad).all(axis=1)
    overlapping = points[inside]
    if len(overlapping):
        # Match the native sweep: allow separation, reject any deeper interior entry.
        motion = -np.array([math.cos(heading), math.sin(heading)])
        for point in overlapping:
            radius = max(0., np.max(abs(point)/pad)-1e-9)
            blocked |= _entry_in_strip(point[None, :], motion, *(pad*radius), distance) < distance-1e-9
    return bool(not blocked and mapped_free_distance(points[~inside], heading, *half, padding, distance) >= distance-1e-9)


def _reach(points, heading, half_length, half_width, margin, distance, drop_points, map_points, map_margin):
    reach = free_distance(points, heading, half_length, half_width, margin, limit=distance)
    if drop_points is not None:
        reach = min(reach, drop_free_distance(drop_points, heading, math.hypot(half_length, half_width), distance))
    return min(reach, mapped_free_distance(map_points, heading, half_length, half_width,
                                           margin if map_margin is None else map_margin, distance))


def measured_backup_heading(points, surround_observed, scan_fresh, half_length, half_width, margin,
                            distance=EARLY_BACKUP_M, *, headings=BACKUP_HEADINGS, drop_points=None,
                            map_points=(), map_margin=None):
    """First heading in preference order whose full request is measured clear, else None."""
    if not (surround_observed and scan_fresh):
        return None
    for heading in headings:
        if _reach(points, heading, half_length, half_width, margin, distance,
                  drop_points, map_points, map_margin) >= distance - 1e-9:
            return heading
    return None


def measured_reverse(points, surround_observed, scan_fresh, half_length, half_width, margin,
                     distance=EARLY_BACKUP_M, *, drop_points=None, map_points=(), map_margin=None):
    """Check the full request against measured geometry in the heading frame."""
    return measured_backup_heading(points, surround_observed, scan_fresh, half_length, half_width, margin,
                                   distance, headings=(math.pi,), drop_points=drop_points,
                                   map_points=map_points, map_margin=map_margin) is not None
