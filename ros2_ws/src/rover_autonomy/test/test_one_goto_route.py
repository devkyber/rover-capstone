"""Unreachable GOTO goals must not send the rover exploring behind the start."""
import numpy as np
import pytest

from rover_autonomy.one.mapping import Grid, cell, metric
from rover_autonomy.one.route import plan


def diagonal_lane():
    """The centre fits, but both orthogonal neighbours of each step are blocked."""
    grid = Grid()
    x, y = cell((0., 0.))
    grid.bounds[:] = [[x-25, y-25], [x+55, y+55]]
    grid.evidence[x-25:x+56, y-25:y+56] = -6
    i = np.arange(-22, 52)
    for side in (-1, 1):
        grid.evidence[x+i, y+i+side*9] = 7
    return grid


@pytest.mark.parametrize("returning", [False, True])
def test_segment_connects_diagonal_lane_without_rounding_away_the_goal(returning):
    grid = diagonal_lane()
    goal = np.array([1.514, 1.514, .5])
    pose = np.array([.003, .003, .4])
    path, frontier = plan(grid, pose, goal, half_width=.27, returning=returning,
                          preferred=np.array([[.1, .1], [.25, .25]]))
    assert not frontier
    np.testing.assert_allclose(path[[0, -1]], [pose[:2], goal[:2]])
    np.testing.assert_allclose(path[:, 0], path[:, 1])
    assert np.linalg.norm(np.diff(path, axis=0), axis=1).max() <= .05


@pytest.mark.parametrize("block", ["unknown", "corner", "low", "drop", "weak", "people",
                                   "traffic", "paused", "avoid", "width", "unmounted"])
def test_diagonal_lane_requires_full_observed_width_and_clear_context(block):
    grid = diagonal_lane()
    x, y = cell([.7, .7])
    args = {"half_width": .27}
    if block == "unknown":
        grid.evidence[x, y+7] = 0
    elif block == "corner":
        grid.evidence[x, y+8] = 7
    elif block == "low":
        grid.low[x, y+6] = True
    elif block == "drop":
        grid.drops[x, y+11] = True
    elif block == "weak":
        grid.evidence[x, y+4] = 1
    elif block == "width":
        args["half_width"] = .29
    elif block == "unmounted":
        args["half_width"] = None
    elif block == "people":
        args["people"] = [(np.array([.8, .5]), np.array([0., .4]))]
    else:
        args[block] = [np.array([.75, .75])]
    _, frontier = plan(grid, np.zeros(3), (1.5, 1.5), **args)
    assert frontier


def test_segment_checks_beyond_scan_crop_and_rejects_map_edge():
    from rover_autonomy.one.route import straight_connection

    g = Grid()
    g.evidence.fill(-6)
    x, y = cell([0., 0.])
    g.bounds[:] = [[x-10, y-2], [x+40, y+2]]
    goal = np.array([1.5, 0.])
    assert straight_connection(g, np.zeros(2), goal, .27) is not None
    g.low[x+15, y+5] = True
    assert straight_connection(g, np.zeros(2), goal, .27) is None
    g.low.fill(False)
    g.drops[x+15, y+8] = True
    assert straight_connection(g, np.zeros(2), goal, .27) is None
    for row in (2, g.evidence.shape[0]-3):
        start = metric(np.array([row, y]))
        assert straight_connection(g, start, start+[0., 1.], .27) is None


def test_unreachable_goal_rejects_side_frontier_but_keeps_known_detour():
    g = Grid()
    x, y = cell((0., 0.))
    g.bounds[:] = [[x-32, y-42], [x+60, y+42]]
    g.evidence[x-30:x+17, y-37:y+38] = -6
    g.low[x+4:x+43, [y-7, y+7]] = True
    g.low[x+24, y-40:y+41] = True
    goal = (2.3, 0.)
    path, frontier = plan(g, np.zeros(3), goal, half_width=.27)
    assert frontier and not len(path)

    g.low.fill(False)
    g.evidence[x-30:x+60, y-37:y+38] = -6
    g.low[x+20, y-16:y+17] = True
    path, frontier = plan(g, np.zeros(3), goal, half_width=.27)
    assert not frontier and np.max(abs(path[:, 1])) > 1.
    np.testing.assert_allclose(path[-1], goal)


def blocked_lane(open_rear=True):
    grid = Grid()
    x, y = cell((0., 0.))
    grid.bounds[:] = [[x-42, y-20], [x+60, y+20]]
    grid.evidence[x-40:x+60, y-18:y+19] = -6
    grid.evidence[x-40:x+60, [y-18, y+18]] = 7
    if not open_rear:
        grid.evidence[x-40, y-18:y+19] = 7
    grid.low[x+21, y-18:y+19] = True
    return grid


@pytest.mark.parametrize("open_rear", [True, False])
def test_goto_uses_measured_approach_before_an_unrelated_frontier(open_rear):
    grid = blocked_lane(open_rear)
    pose = np.array([.002, .007, -.036])
    goal = np.array([2.07, -.51, .4])
    path, frontier = plan(grid, pose, goal, previous=np.array([-1.9, 0.]), half_width=.27)
    assert frontier and len(path)
    assert .5 <= path[-1, 0] <= .65 and np.all(path[:, 0] >= 0.)
    assert np.linalg.norm(path[-1]-goal[:2]) < np.linalg.norm(pose[:2]-goal[:2])-.4
    assert np.all(grid.evidence[tuple(cell(path).T)] < 0)
    at_view = np.r_[path[-1], pose[2]]
    stalled, frontier = plan(grid, at_view, goal, previous=path[-1], half_width=.27)
    assert frontier and not len(stalled)
    grid.low.fill(False)
    direct, frontier = plan(grid, at_view, goal, half_width=.27)
    assert not frontier
    np.testing.assert_allclose(direct[-1], goal[:2])


@pytest.mark.parametrize("block", ["drop", "avoid", "paused"])
def test_goto_viewpoint_respects_existing_exclusions(block):
    grid = blocked_lane()
    x, y = cell((0., 0.))
    options = {}
    if block == "drop":
        grid.drops[x+11, y-18:y+19] = True
    elif block == "avoid":
        options["avoid"] = [[.45, 0.]]
    else:
        options["paused"] = [[.55, 0.]]
    path, frontier = plan(grid, np.zeros(3), (2., 0.), half_width=.27, **options)
    assert frontier and not len(path)


def test_goto_keeps_progressing_frontier_and_explore_can_use_rear_frontier():
    grid = blocked_lane()
    pose = np.zeros(3)
    rear, frontier = plan(grid, pose, None, half_width=.27)
    assert frontier and rear[-1, 0] < -1.
    toward, frontier = plan(grid, pose, (-4., 0.), half_width=.27)
    assert frontier and toward[-1, 0] < -1.
    home, frontier = plan(grid, pose, (2., 0.), returning=True, half_width=.27)
    assert frontier and home[-1, 0] < -1.
