import math
from types import SimpleNamespace

import numpy as np
import pytest

from rover_autonomy.explore_budget import (
    GainWindow, PlannedLeg, ReturnRoutes, TravelledReturn, attempted_frontiers, travel_budget, trip_costs)


def test_battery_sources_and_reserve():
    args = (.20, 3.55, 300., 180.)
    assert travel_budget({"soc": .25, "cell_v": 4.}, *args)[0] == pytest.approx(15)
    distance, source = travel_budget({"cell_v": 3.60, "mah": 3725.4}, *args)
    assert source == "loaded_cell_v" and distance == pytest.approx(9)
    assert travel_budget({"soc": .12}, *args) == (0., "soc")
    assert travel_budget({"soc": True, "cell_v": math.nan}, *args) == (None, None)
    assert travel_budget(None, *args) == (None, None)


def test_budget_both_legs_around_a_wall_and_filter_only_unaffordable_goal():
    grid = np.zeros((20, 20), dtype=np.int8)
    grid[:15, 10] = 100
    routes = ReturnRoutes(grid, .1, (0., 0.), .1)
    home, rover = (.65, .45), (.65, .65)
    near, far = SimpleNamespace(x=.65, y=.85), SimpleNamespace(x=1.35, y=.45)
    trip = trip_costs(routes, home, rover, [near, far], (far.x, far.y), 1.35, TravelledReturn(), 1.)
    assert trip.home_source == "map" and trip.home_m == pytest.approx(.2)
    assert trip.required_m[0] < 1 and trip.required_m[1] > 6
    assert trip.active_goal_m == trip.required_m[1]


def test_no_diagonal_shortcuts_or_endpoint_jumps_through_occupied_wall():
    grid = np.array([[0, 100], [100, 0]], dtype=np.int8)
    r = ReturnRoutes(grid, .1, (0, 0), 0)
    assert math.isinf(r.distances((.05, .05), [(.15, .15)], "home")[0])
    assert math.isinf(r.distances((.15, .05), [(.15, .15)], "home")[0])
    grid[:] = -1
    assert math.isinf(ReturnRoutes(grid, .1, (0, 0), .3).distances((0, 0), [(0, 0)], "home")[0])



def test_rover_parked_beside_a_wall_still_has_routes():
    # 5 cm cells, 0.30 m clearance: a rover 0.08 m off the wall sits 0.22 m
    # inside the clearance band, so its nearest route cell is ~0.25-0.30 m away.
    grid = np.zeros((40, 80), dtype=np.int8)
    grid[:, 0] = 100
    r = ReturnRoutes(grid, .05, (0., 0.), .30)
    rover, target = (.08, 1.0), (3.0, 1.0)
    assert math.isfinite(r.distances(rover, [target], "rover", rover=rover)[0])
    # The rover as the destination (home -> rover) gets the same reach ...
    assert math.isfinite(r.distances(target, [rover], "home", rover=rover)[0])
    # ... and any endpoint not named as the rover keeps the 0.25 m connector.
    assert math.isinf(r.distances(target, [rover], "home")[0])
    assert math.isinf(r.distances(rover, [target], "goal")[0])


def test_start_connector_does_not_cross_a_wall():
    grid = np.zeros((40, 80), dtype=np.int8)
    grid[:, 40] = 100                     # wall at x = 2.0-2.05 m
    grid[:, 41:] = -1                     # beyond it only unknown, then free
    grid[:, 47:] = 0
    r = ReturnRoutes(grid, .05, (0., 0.), .30)
    assert math.isinf(r.distances((2.6, 1.0), [(1.0, 1.0)], "rover", rover=(2.6, 1.0))[0])


def test_frontier_route_prices_blind_patches_only_at_physically_occupied_poses():
    grid = np.zeros((30, 42), dtype=np.int8)
    grid[13:16, 8:11] = grid[13:16, 12:15] = -1
    home, rover, goal = (.475, .725), (.675, .725), (1.3, 1.1)
    routes = ReturnRoutes(grid, .05, (0., 0.), .30)
    trip = trip_costs(routes, home, rover, [SimpleNamespace(x=goal[0], y=goal[1])],
                      None, 1.35, TravelledReturn(), 1.)
    assert trip.home_source == "map" and math.isfinite(trip.required_m[0])
    assert routes.reachable_viewpoints(rover)[22, 26]
    assert math.isinf(routes.distances(rover, [home], "ordinary_goal", rover=rover)[0])
    assert not routes._segment_free(*home, .775, .725, blind_start=True)

    grid[14, 13] = 100
    blocked = ReturnRoutes(grid, .05, (0., 0.), .30)
    assert blocked.reachable_viewpoints(rover) is None
    assert math.isinf(blocked.distances(home, [rover], "home", home=home, rover=rover)[0])


def test_swept_footprint_blind_patch_keeps_the_home_budget_available():
    grid = np.zeros((60, 60), dtype=np.int8)
    grid[23:37, 23:37] = -1
    home, rover = (1.50, 1.50), (1.41, 1.72)
    target = (1.50, 2.30)
    old = ReturnRoutes(grid, .05, (0., 0.), .30)
    assert math.isinf(old.distances(home, [rover], "home", home=home, rover=rover)[0])

    routes = ReturnRoutes(grid, .05, (0., 0.), .30, blind_radius=.44)
    trip = trip_costs(routes, home, rover, [SimpleNamespace(x=target[0], y=target[1])],
                      target, 1.35, TravelledReturn(), 1.)
    assert trip.home_source == "map" and math.isfinite(trip.active_goal_m)
    assert routes.stood_cell(home) is not None
    assert math.isinf(routes.distances(home, [target], "ordinary")[0])

    grid[29:31, 29:31] = 100
    blocked = ReturnRoutes(grid, .05, (0., 0.), .30, blind_radius=.44)
    assert blocked.stood_cell(home) is None


def test_staging_reach_excludes_viewpoint_across_a_clearance_disconnection():
    grid = np.zeros((30, 42), dtype=np.int8)
    grid[:, 20] = 100
    grid[13:17, 20] = 0  # observed and connected, but too narrow for the clearance graph
    routes = ReturnRoutes(grid, .05, (0., 0.), .30)
    left = routes.reachable_viewpoints((.45, .75))
    assert left[15, 8] and not left[15, 32]
    assert routes.reachable_viewpoints((.55, .75)) is left
    right = routes.reachable_viewpoints((1.65, .75))
    assert right[15, 32] and not right[15, 8]


def test_connector_cannot_clip_an_unknown_cell():
    # Review case: 5 cm grid, wall in column 0, unknown cells at (8, 7) and
    # (9, 3); the old rounded trace from (0.094, 0.4445) to cell (9, 7) missed (9, 3).
    grid = np.zeros((20, 40), dtype=np.int8)
    grid[:, 0] = 100
    grid[8, 7] = grid[9, 3] = -1
    r = ReturnRoutes(grid, .05, (0., 0.), .30)
    x0, y0 = .094, .4445
    assert not r._segment_free(x0, y0, 7.5 * .05, 9.5 * .05)
    dist = r.distances((x0, y0), [(1.5, .5)], "rover", rover=(x0, y0))[0]
    if math.isfinite(dist):                   # joined elsewhere, never through (9, 3)
        source = r._endpoint((x0, y0), r.start_reach)
        row, col = np.argwhere(r.ids == source[0])[0]
        assert r._segment_free(x0, y0, (col + .5) * .05, (row + .5) * .05)

def test_disconnected_home_uses_travelled_distance_and_budget_via_rover():
    g = np.zeros((10, 20), dtype=np.int8)
    h, p = (.25, .45), (.85, .45)
    f = [SimpleNamespace(x=1.15, y=.45)]
    trail = TravelledReturn()
    a = trip_costs(ReturnRoutes(g, .1, (0, 0), 0), h, p, f, None, 1., trail, 1.)
    g[:, 5] = -1
    b = trip_costs(ReturnRoutes(g, .1, (0, 0), 0), h, (.95, .45), f, None, 1., trail, 1.5)
    assert a.home_source == "map" and b.home_source == "travelled"
    assert b.home_m == pytest.approx(.7)
    assert b.required_m == pytest.approx([.2 + .2 + .7])
    assert math.isinf(trail.update((4., 4.), 2., math.inf))
    trail.update((4., 4.), 2.5, 4.)
    assert math.isinf(trail.update((4., 4.), 7., math.inf))


def test_plateau_requires_new_map_and_first_attempt_for_every_frontier():
    window = GainWindow()
    assert not window.observe(1, 0., 30., .75, 40.)
    assert not window.observe(1, 80., 30., .75, 40.)
    assert not window.observe(2, 81., 32., .75, 40.)
    for stamp in range(83, 120, 2):
        assert not window.observe(stamp, float(stamp), 32.1, .75, 40.)
    assert window.observe(3, 122., 32.1, .75, 40.)
    assert window.observe(3, 123., 32.1, .75, 40.)
    assert not window.observe(3, 130., 32.1, .75, 40.)
    assert not window.observe(4, 131., 29., .75, 40.)
    assert not attempted_frontiers([], [])
    assert not attempted_frontiers([SimpleNamespace(x=1, y=0)], [(0, 0)])
    assert attempted_frontiers([SimpleNamespace(x=.2, y=0)], [(0, 0)])


def test_only_a_fresh_plan_with_both_matching_endpoints_supplies_distance():
    plan = PlannedLeg.from_points([(0., 0.), (0., 3.), (3., 3.)], 10.)
    assert plan.distance((0., 0.), (3., 3.), 11.) == pytest.approx(6.)
    assert math.isinf(plan.distance((1., 0.), (3., 3.), 11.))
    assert math.isinf(plan.distance((0., 0.), (4., 3.), 11.))
    assert math.isinf(plan.distance((0., 0.), (3., 3.), 19.))
    assert PlannedLeg.from_points([(math.nan, 0.)], 10.) is None


def test_active_cost_prefers_longer_matching_nav2_detour():
    grid = np.zeros((15, 35), dtype=np.int8)
    routes = ReturnRoutes(grid, .1, (0, 0), 0)
    start, goal = (.25, .25), (2.25, .25)
    plan = PlannedLeg.from_points([start, (.25, 1.25), (2.25, 1.25), goal], 4.)
    expected = trip_costs(routes, start, start, [], goal, 1., TravelledReturn(), 5., plan)
    assert expected.active_goal_m == pytest.approx(4. + 2.)


def test_connector_through_an_exact_corner_needs_both_side_cells():
    # Review round 2: cell units (1.5, 3.5) -> (2.5, 2.5) passes exactly through
    # the corner at (2, 3); an unknown cell beside it (row 2, column 1) must block it.
    grid = np.zeros((6, 6), dtype=np.int8)
    r = ReturnRoutes(grid, 1.0, (0., 0.), 0.)
    assert r._segment_free(1.5, 3.5, 2.5, 2.5)
    grid[2, 1] = -1
    r = ReturnRoutes(grid, 1.0, (0., 0.), 0.)
    assert not r._segment_free(1.5, 3.5, 2.5, 2.5)
    assert r._segment_free(1.5, 3.5, 1.5, 4.5) and r._segment_free(3.5, 3.5, 4.5, 3.5)


def test_home_beside_a_wall_stays_reachable_after_the_rover_leaves():
    grid = np.zeros((40, 80), dtype=np.int8)
    grid[:, 0] = 100
    r = ReturnRoutes(grid, .05, (0., 0.), .30)
    home, rover = (.08, 1.0), (2.0, 1.0)
    assert math.isfinite(r.distances(home, [rover], "home", rover=rover, home=home)[0])
    assert math.isinf(r.distances(home, [rover], "home", rover=rover)[0])


def test_connector_ending_exactly_on_a_corner_is_not_overshot():
    grid = np.zeros((6, 6), dtype=np.int8)
    r = ReturnRoutes(grid, 1.0, (0., 0.), 0.)
    assert r._segment_free(1.5, 3.5, 2.0, 3.0)
    assert r._segment_free(1.5, 3.5, 1.5, 3.5)
    assert r._segment_free(0.5, 0.5, 5.5, 2.0)


def test_a_goal_at_home_prices_its_outbound_leg_with_the_home_allowance():
    grid = np.zeros((40, 80), dtype=np.int8)
    grid[:, 0] = 100
    r = ReturnRoutes(grid, .05, (0., 0.), .30)
    home, rover = (.08, 1.0, 0.), (2.0, 1.0, 0.)
    assert math.isfinite(r.distances(rover[:2], [home[:2]], "rover", rover=rover, home=home)[0])
