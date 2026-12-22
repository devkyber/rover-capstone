import itertools
import math

import numpy as np
import pytest
from scipy.ndimage import binary_erosion

from rover_autonomy.explore_budget import ReturnRoutes
from rover_autonomy.frontier import connected_free
from rover_autonomy.frontier_gain import _visible_unknown, visible_gain
from rover_autonomy.frontier_tour import ClusterTour, _tours, observed_footprints


def search(grid, pose=(1.5, 1.5), previous=None):
    interior = observed_footprints(grid, .1, .438634)
    component = connected_free(grid, .1, (0, 0), pose)
    return ClusterTour(grid, .1, (0, 0), pose, .35, .2, component, interior, previous), interior


def test_unobserved_under_swept_corner_or_outside_map_disallows_view():
    grid = np.zeros((31, 31), np.int8)
    grid[18, 19] = -1                   # centre 0.50 m away, nearest corner at .430 m
    mask = observed_footprints(grid, .1, .438634)
    assert not mask[15, 15] and mask[14, 15]
    assert not mask[0, 10] and not mask[10, -1]


@pytest.mark.parametrize("shape,res", [((90,130),.1), ((38,52),.05), ((5,7),.05)])
def test_footprint_run_filter_equals_exhaustive_disk_cell_erosion(shape,res):
    grid = np.random.default_rng(41).choice([-1,0,50,100], shape, p=[.002,.993,.002,.003])
    radius = .438634
    n = math.ceil(radius/res + .5)
    y,x = np.mgrid[-n:n+1,-n:n+1]
    kernel = (np.maximum(abs(x)-.5,0)**2 + np.maximum(abs(y)-.5,0)**2)*res**2 <= radius**2
    truth = binary_erosion((grid >= 0) & (grid <= 25), structure=kernel)
    assert np.array_equal(observed_footprints(grid,res,radius), truth)


def test_frontier_too_thin_to_stage_never_falls_back_to_edge():
    grid = np.full((51, 61), -1, np.int8)
    grid[23:29, 3:58] = 0
    tour, _ = search(grid, (1.5, 2.55))
    assert tour.unstaged and not tour.frontiers


def test_cluster_proposes_multiple_observed_views_but_prices_one_stop_per_cluster():
    grid = np.full((101, 101), -1, np.int8)
    grid[2:99, 2:62] = 0
    tour, interior = search(grid)
    routes = ReturnRoutes(grid, .1, (0, 0), .2)
    assert len(tour.frontiers) >= 3
    assert all(interior[math.floor(f.y/.1), math.floor(f.x/.1)] for f in tour.frontiers)
    chosen = tour.choose(tour.frontiers, routes, (1.5, 1.5))
    assert chosen.tour_order == ((chosen.frontier.x, chosen.frontier.y),) and chosen.path_m == pytest.approx(chosen.tour_m)
    assert chosen.gain_m2 > 0 and math.isfinite(chosen.yaw)
    assert tour.have_attempted([(chosen.frontier.x, chosen.frontier.y)])
    assert not tour.have_attempted([])


def test_selection_respects_filtered_cluster_set_and_persists_previous_view():
    grid = np.zeros((81, 141), np.int8)
    grid[[0,-1], :] = grid[:, [0,-1]] = 100
    grid[31:49, 12:23] = grid[31:49, 118:129] = -1
    start = (7.05, 4.05)
    tour, _ = search(grid, start)
    routes = ReturnRoutes(grid, .1, (0, 0), .2)
    # All candidates the battery filter removed must also be absent from the tour.
    eligible = [f for f in tour.frontiers if f.x < start[0]]
    selected = tour.choose(eligible, routes, start)
    assert len(selected.tour_order) == 1 and selected.frontier in eligible
    xy = selected.frontier.x, selected.frontier.y
    refreshed, _ = search(grid, start, xy)
    again = refreshed.choose([f for f in refreshed.frontiers if f.x < start[0]], routes, start, xy)
    assert (again.frontier.x, again.frontier.y) == xy


def test_open_tsp_matches_exhaustive_geodesic_cost_for_each_possible_first_stop():
    outward = [4, 3, 3, 2]
    between = [[0, 3, 3, 2], [3, 0, 6, 5], [3, 6, 0, 1], [2, 5, 1, 0]]
    truth = [min(outward[first] + sum(between[a][b] for a,b in zip((first,*p), p))
                 for p in itertools.permutations(set(range(4))-{first})) for first in range(4)]
    for i, (length, order) in enumerate(_tours(outward, between)):
        assert order[0] == i and set(order) == set(range(4))
        assert length == truth[i] == outward[i] + sum(between[a][b] for a,b in zip(order,order[1:]))


@pytest.mark.parametrize("seed", [7, 23, 47])
def test_compressed_pair_costs_equal_full_graph_around_walls_and_disconnected_rooms(seed):
    grid = np.zeros((110, 200), np.int8)
    grid[:, 160] = 100
    grid[15:93, 40:44] = 100
    grid[45:60, 80:113] = -1
    routes = ReturnRoutes(grid, .1, (-2., -1.), .2)
    rng = np.random.default_rng(seed)
    cells = np.argwhere(routes.ids >= 0)
    indices = rng.choice(len(cells), 12, replace=False)
    xy = (cells[indices, ::-1] + rng.uniform(.3,.7,(12,2))) * .1 + routes.origin
    truth = np.array([routes.distances(p, xy, "reference") for p in xy])
    assert np.allclose(routes.pair_distances(xy), truth)


@pytest.mark.parametrize("seed", [7, 23, 41])
def test_cached_gain_matches_reference_corner_supercover_including_map_edges(seed):
    rng = np.random.default_rng(seed)
    grid = rng.choice([-1, 0, 100], (61, 73), p=[.13,.81,.06]).astype(np.int8)
    for row, col in [(0, 0), (10, 13), (30, 22), (28, 72)]:
        grid[row, col] = 0
        expected = len(list(_visible_unknown(grid, row, col, 2., .1))) * .1**2
        assert visible_gain(grid, row, col, .1) == pytest.approx(expected)
