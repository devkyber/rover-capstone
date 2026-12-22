"""Static clearance must not send One on a tour around a passable straight lane."""
import numpy as np
import pytest

from rover_autonomy.one.front import FrontView, TURN_RELEASE, TURN_START
from rover_autonomy.one.mapping import Grid, cell
from rover_autonomy.one.route import FIRST_SWEEP_BUDGET, LOOKAHEAD, Viewpoint, measured_clearance, plan


def lane():
    grid = Grid()
    x, y = cell((0., 0.))
    grid.bounds[:] = [[x-15, y-35], [x+75, y+35]]
    grid.evidence[grid.crop()] = -6
    return grid, x, y


def test_observe_adjacent_cell_when_only_the_centroid_is_occluded():
    data = np.full((40, 25), -6)
    walls = np.zeros_like(data, bool)
    walls[20, 12] = True
    clearance = np.zeros_like(data, float)
    clearance[26:35, 8:17] = .4
    clearance[6, 12] = .48
    dist = np.full_like(clearance, np.inf)
    dist[6, 12] = .30
    origin = cell([0., 0.]) - [0, 12]
    pose = np.array([.00002, 0., 0.])
    view = Viewpoint()
    assert view.select(data, walls, dist, clearance, origin, [pose[:2]], [], None, pose) is not None
    np.testing.assert_allclose(view.position, [.30, 0.])
    assert abs(view.aim[1]) == pytest.approx(.05)
    walls[20, :] = True
    assert view.select(data, walls, dist, clearance, origin, [pose[:2]], [], None, pose) is None


@pytest.mark.parametrize("gap", [10, 11, 12, 13])
def test_short_view_reaches_visible_pinch_without_entering_it(gap):
    grid = Grid()
    x, y = cell((0., 0.))
    grid.bounds[:] = [[x-11, y-12], [x+43, y+12]]
    grid.evidence[grid.crop()] = 12
    grid.evidence[x-10:x+43, y-11:y+12] = -6
    grid.low[x+gap, y-12:y+13] = True
    grid.low[x+gap, y-4:y+5] = False
    pose = np.zeros(3)
    view = Viewpoint()
    options = dict(visits=[pose[:2]], view=view, entry=True, half_width=.27)
    path, frontier = plan(grid, pose, None, **options)
    assert frontier and view.aim[0] > 1.
    np.testing.assert_allclose(path[-1], [(gap-7)*.05, 0.])
    assert np.all(path[:, 1] == 0.)
    assert view.turn(pose, 1.) is None
    assert view.turn(np.r_[path[-1], 0.], 1.2) == 0.
    plan(grid, pose, None, avoid=[path[-1]], **options)
    assert view.aim is None
    grid.low[x+gap, y-4:y+5] = True
    plan(grid, pose, None, **options)
    assert view.aim is None


@pytest.mark.parametrize("drops,limit,xy", [(False, .295, (.25, .15)), (True, .43, (.30, .30))])
def test_use_measured_voxel_on_both_sides_of_limit(drops, limit, xy):
    g, _, _ = lane()
    box = g.crop()
    offset = np.array([s.start for s in box])
    centre = tuple(cell([0., 0.])-offset)
    key = "drop_lips" if drops else "objects"
    for delta in (.015, -.015):
        point = np.array(xy)+delta
        g.project_depth(np.zeros(3), {key: point[None]})
        layer = g.drops if drops else g.low
        measured = measured_clearance(g, box, offset, layer[box], limit, drops=drops)
        assert measured[centre] == pytest.approx(np.linalg.norm(point))
        assert (measured[centre] > limit) == (delta > 0)
    g.project_depth(np.zeros(3), {})
    assert not g.depth_centres and not g.low.any()


def test_independent_lidar_survives_depth_rounding_correction():
    g, _, _ = lane()
    g.project_depth(np.zeros(3), {"objects": np.array([[.265, .165]])})
    g.evidence[tuple(cell([.25, .15]))] = 7
    box = g.crop()
    offset = np.array([s.start for s in box])
    measured = measured_clearance(g, box, offset, g.low[box], .295)
    assert measured[tuple(cell([0., 0.])-offset)] < .295


def test_turn_staging_uses_corner_radius_and_checks_overshoot():
    g, _, _ = lane()
    f = FrontView(.27)
    for t in (1., 1.1, 1.2):
        f.observe(t, np.zeros((6, 3)), -.3, .1, x=.66)
    hits = np.vstack(([[-.334, .208]], [[x, .45] for x in np.arange(0., .9, .05)]))
    def move():
        return f.turn_approach(g, np.zeros(3), hits, (), 1.21, .10)
    assert move().x > 0
    hits = np.vstack((hits, [[.62, 0.]]))
    assert move() is None


@pytest.mark.parametrize('depth', [False, True])
@pytest.mark.parametrize('mode', ['goto', 'home', 'explore'])
@pytest.mark.parametrize('half_width', [None, .27])
def test_passable_wall_keeps_straight_leg(depth, mode, half_width):
    grid, x, y = lane()
    # 40 cm to a wall on one side and open space on the other.
    if depth:
        grid.low[x+8:x+53, y+8] = True
    else:
        grid.evidence[x+8:x+53, y+8] = 12
    pose, target = np.zeros(3), np.array([3., 0.])
    exploring = mode == 'explore'
    path, frontier = plan(grid, pose, None if exploring else target,
                          previous=target if exploring else None,
                          visits=[pose[:2]], returning=mode == 'home', half_width=half_width)
    assert frontier == exploring
    np.testing.assert_allclose(path[-1], target)
    np.testing.assert_allclose(path[:, 1], 0.)


def test_hard_clearance_and_paused_person_still_divert_route():
    grid, x, y = lane()
    grid.evidence[x+20:x+41, y+6] = 12
    path, frontier = plan(grid, np.zeros(3), (3., 0.))
    assert not frontier and np.all(path[(path[:, 0] >= 1.) & (path[:, 0] <= 2.), 1] < 0.)
    grid.evidence[x+20:x+41, y+6] = -6
    path, frontier = plan(grid, np.zeros(3), (3., 0.), paused=[(1.5, .3)])
    assert not frontier and path[:, 1].min() < -.5


@pytest.mark.parametrize("returning", [True, False])
@pytest.mark.parametrize("side", [-1, 1])
def test_goal_prefers_room_to_curve_but_keeps_narrow_corridor(returning, side):
    grid, x, y = lane()
    pose = np.zeros(3)
    goal = (2.5, 0.)
    options = dict(returning=returning, half_width=.27)
    grid.low[x+25, y+side*7] = True
    path, frontier = plan(grid, pose, goal, **options)
    assert not frontier
    assert (side*path[:, 1]).min() < 0.
    # A detour that just grazes the pivot envelope loses room as pursuit
    # rounds the corner. Here a further cell is free on the open side.
    assert np.min(np.linalg.norm(path-[1.25, side*.35], axis=1)) >= .449
    # Narrow lanes remain connected even when neither side has pivot room.
    grid.low[x-10:x+61, [y-7, y+7]] = True
    path, frontier = plan(grid, pose, goal, **options)
    assert not frontier
    np.testing.assert_allclose(path[-1], goal)
    np.testing.assert_allclose(path[:, 1], 0.)


def test_equal_length_legs_favour_open_side_but_do_not_lock_in_a_detour():
    grid, x, y = lane()
    grid.low[x+8:x+53, y+8] = True
    pose = np.zeros(3)
    path, _ = plan(grid, pose, (3., -.4))
    # Diagonal steps can occur anywhere at the same metric cost.
    assert path[8, 1] < 0.
    grid.low[x+30, y] = True
    detour, _ = plan(grid, pose, (3., 0.))
    assert detour[:, 1].min() < -.3
    grid.low[x+30, y] = False
    path, _ = plan(grid, pose, (3., 0.), preferred=detour)
    np.testing.assert_allclose(path[:, 1], 0.)


def pursuit_yaw(path, pose):
    delta = path-pose[:2]
    far = np.flatnonzero(np.linalg.norm(delta, axis=1) >= LOOKAHEAD)
    x, y = delta[far[0] if len(far) else -1]
    return (np.arctan2(y, x)-pose[2]+np.pi) % (2*np.pi)-np.pi


@pytest.mark.parametrize('previous', [None, np.array([1., -1.5])])
def test_explore_replaces_unusable_first_turn_with_a_connected_departure(previous):
    grid, _, _ = lane()
    pose = np.array([.012, -.018, np.pi/2])
    options = dict(previous=previous, visits=[pose[:2]], half_width=.27)
    original, _ = plan(grid, pose, None, **options, view=Viewpoint())
    blocked = pursuit_yaw(original, pose)
    assert abs(blocked) > .5
    view = Viewpoint()
    if previous is not None:
        view.position, view.aim = previous.copy(), previous*1.5
    calls = []

    def straight(yaw):
        calls.append(yaw)
        return abs(yaw) < .1

    route, frontier = plan(grid, pose, None, **options, view=view, first_clear=straight)
    assert frontier and not np.array_equal(route[-1], original[-1])
    assert calls[0] == pytest.approx(blocked)
    assert calls[-1] == pytest.approx(pursuit_yaw(route, pose))
    assert abs(calls[-1]) < .1
    assert view.position is view.aim is None
    assert np.all(grid.evidence[tuple(cell(route).T)] < 0)
    again, _ = plan(grid, pose, None, visits=[pose[:2]], previous=route[-1], first_clear=straight)
    np.testing.assert_array_equal(again, route)


def test_explore_rechecks_actual_pursuit_and_preserves_fallback_when_blocked():
    grid, x, y = lane()
    pose = np.zeros(3)
    # The goal is dead ahead but the approach has to leave the centreline.
    grid.evidence[x+10, y] = 12
    options = dict(previous=np.array([2., 0.]), visits=[pose[:2]])
    original, _ = plan(grid, pose, None, **options)
    calls = []
    route, _ = plan(grid, pose, None, **options, first_clear=lambda yaw: calls.append(yaw))
    assert .3 < abs(calls[0]) and calls[0] == pytest.approx(pursuit_yaw(original, pose))
    assert 1 < len(calls) <= FIRST_SWEEP_BUDGET
    np.testing.assert_array_equal(route, original)
    calls.clear()

    def clear(yaw):
        calls.append(yaw)
        return True

    route, _ = plan(grid, pose, None, **options, first_clear=clear)
    assert len(calls) == 1
    np.testing.assert_array_equal(route, original)


def test_first_turn_filter_is_explore_only_and_never_bridges_a_drop():
    grid, x, _ = lane()
    pose = np.zeros(3)

    def unexpected(yaw):
        pytest.fail('first_clear leaked into another planning mode')

    plan(grid, pose, (1., 0.), first_clear=unexpected)
    plan(grid, pose, None, escape_side=1, first_clear=unexpected)
    grid.drops[x+13, :] = True
    options = dict(previous=np.array([0., -1.]), visits=[pose[:2]])
    original, _ = plan(grid, pose, None, **options)
    route, _ = plan(grid, pose, None, **options, first_clear=lambda yaw: abs(yaw) < .1)
    np.testing.assert_array_equal(route, original)
    assert np.max(route[:, 0]) < .25


@pytest.mark.parametrize('threshold', [TURN_RELEASE, TURN_START])
@pytest.mark.parametrize('side', [-1, 1])
def test_floor_veto_finds_shallow_clear_sweep_on_either_side(threshold, side):
    grid, _, _ = lane()
    pose = np.zeros(3)

    def clear(yaw):
        return threshold < side*yaw < threshold+.12

    path, _ = plan(grid, pose, None, previous=np.array([1., 0.]),
                   visits=[pose[:2]], first_clear=clear)
    assert clear(pursuit_yaw(path, pose))
