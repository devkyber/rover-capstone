import math

import numpy as np
import pytest

from rover_autonomy.alternate_viewpoint import alternatives, still_visible_goal
from rover_autonomy.explore_budget import ReturnRoutes
from rover_autonomy.frontier import Frontier, interior_viewpoints
from rover_autonomy.frontier_gain import visible_unknown_from


def doorway():
    grid = np.zeros((70, 70), dtype=np.int8)
    grid[:, 40:] = -1
    grid[:, 39] = 100
    grid[25:45, 39] = 0
    return grid, Frontier(3.45, 3.45, 20, 2., 1.9)


def proposals(grid, frontiers, failures, used=None, excluded=()):
    mask = interior_viewpoints(grid, .1, .36)
    return alternatives(grid, .1, (0, 0), frontiers, failures, used or {}, excluded,
                        mask, ReturnRoutes(grid, .1, (0, 0), .30), (1.55, 3.45, 0.))


def test_alternate_targets_the_same_visible_patch_and_has_a_clear_route():
    grid, frontier = doorway()
    failed = (frontier.x, frontier.y)
    options = proposals(grid, [frontier, frontier], [failed])
    assert len(options) == 1
    (xy, option), = options.items()
    shared = visible_unknown_from(grid, .1, (0, 0), xy) & visible_unknown_from(grid, .1, (0, 0), failed)
    assert option.shared_area_m2 == pytest.approx(len(shared)*.1**2)
    assert len(shared) >= len(visible_unknown_from(grid, .1, (0, 0), failed)) / 2
    assert math.dist(xy, failed) > .6
    assert math.isfinite(option.route_m) and option.route_m >= math.dist((1.55, 3.45), xy)
    assert any(abs(math.atan2((r+.5)*.1-xy[1], (c+.5)*.1-xy[0])-option.yaw) < 1e-8 for r, c in shared)
    mask = interior_viewpoints(grid, .1, .36)
    assert still_visible_goal(option, [frontier], mask, (0, 0), .1)
    assert not still_visible_goal(option, [], mask, (0, 0), .1)
    grid[math.floor(xy[1]/.1), math.floor(xy[0]/.1)] = 100
    assert not still_visible_goal(option, [frontier], interior_viewpoints(grid, .1, .36), (0, 0), .1)


def test_distinct_dispatch_once_and_no_retry_for_untested_frontier():
    grid, frontier = doorway()
    failed = (frontier.x, frontier.y)
    assert not proposals(grid, [frontier], [])
    options = proposals(grid, [frontier], [failed])
    xy, = options
    assert not proposals(grid, [frontier], [failed], used={failed: xy})
    other_view = proposals(grid, [frontier], [failed], excluded=[xy])
    assert other_view and all(math.dist(retry, xy) > .6 for retry in other_view)


def test_an_unreachable_patch_does_not_dispatch():
    grid, frontier = doorway()
    grid[:, 23] = 100
    assert not proposals(grid, [frontier], [(frontier.x, frontier.y)])
