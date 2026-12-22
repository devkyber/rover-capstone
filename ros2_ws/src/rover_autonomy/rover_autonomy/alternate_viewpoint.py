"""One alternative observation position for a previously failed frontier."""
from dataclasses import dataclass, replace
import math

import numpy as np

from .frontier import Frontier
from .frontier_gain import visible_unknown_from


@dataclass(frozen=True)
class Alternate:
    failed: tuple
    target: Frontier
    yaw: float
    route_m: float
    shared_area_m2: float


def still_visible_goal(option, frontiers, interior, origin, resolution):
    """Release the active viewpoint if its source vanished or its footprint no longer fits."""
    col = math.floor((option.target.x - origin[0]) / resolution)
    row = math.floor((option.target.y - origin[1]) / resolution)
    return (0 <= row < interior.shape[0] and 0 <= col < interior.shape[1] and interior[row, col]
            and any(math.dist(option.failed, (f.x, f.y)) < .6 for f in frontiers))


def alternatives(grid, resolution, origin, frontiers, failures, used, excluded, interior, routes, pose):
    """Rank a bounded ring by shared unknown cells, then measured route length.

    Each source is the stable failed-goal coordinate in the mission blacklist.
    Only the caller knows which proposal was actually dispatched.
    """
    result = {}
    excluded = [*failures, *excluded, *used.values()]
    for frontier in frontiers:
        centre = (frontier.x, frontier.y)
        failed = min(failures, key=lambda xy: math.dist(xy, centre), default=None)
        if failed is None or math.dist(failed, centre) >= .6 or failed in used:
            continue
        original_view = visible_unknown_from(grid, resolution, origin, centre)
        if not original_view:
            continue
        # Sixteen headings limit the cost of a retry, including at fine map
        # resolutions. Stage outside the normal 0.6 m failed-position radius.
        positions = {}
        for i in range(16):
            angle = math.tau * i / 16
            col = math.floor((frontier.x + .8 * math.cos(angle) - origin[0]) / resolution)
            row = math.floor((frontier.y + .8 * math.sin(angle) - origin[1]) / resolution)
            if not (0 <= row < grid.shape[0] and 0 <= col < grid.shape[1] and interior[row, col]):
                continue
            xy = (origin[0] + (col + .5)*resolution, origin[1] + (row + .5)*resolution)
            if all(math.dist(xy, other) > .6 for other in excluded):
                positions[xy] = None
        lengths = routes.distances(pose[:2], list(positions), "rover", rover=pose)
        for xy, length in zip(positions, lengths):
            if not math.isfinite(length):
                continue
            shared = original_view & visible_unknown_from(grid, resolution, origin, xy)
            if len(shared) < .5 * len(original_view):
                continue
            rank = (len(shared), -length)
            if failed in result and rank <= result[failed][0]:
                continue
            # Aim the front camera at a visible cell near the patch centre.
            points = np.asarray(sorted(shared))
            middle = points[np.argmin(np.sum((points - points.mean(axis=0))**2, axis=1))]
            yaw = math.atan2(origin[1]+(middle[0]+.5)*resolution-xy[1],
                             origin[0]+(middle[1]+.5)*resolution-xy[0])
            target = replace(frontier, x=xy[0], y=xy[1], distance=math.dist(xy, pose[:2]))
            result[failed] = (rank, Alternate(failed, target, yaw, length, len(shared)*resolution**2))
    # If distinct clusters happen to produce the same alternate, dispatch
    # once. The other cluster remains eligible for a later distinct retry.
    unique = {}
    for _, option in sorted(result.values(), key=lambda pair: pair[0], reverse=True):
        unique.setdefault((option.target.x, option.target.y), option)
    return unique
