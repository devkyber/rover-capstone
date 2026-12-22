"""The 16 December start and its negative controls."""
import math

import numpy as np

from rover_autonomy.planning_map import correction


def fixture():
    # The observed isolated cell in base coordinates was (+.056,+.251).
    grid = np.zeros((21, 21), dtype=np.int8)
    grid[15, 11] = 100
    scan = (-math.pi, math.tau / 1800, .05, 25., np.full(1800, .95))
    frames = [(t, (0., 0., 0.), (*scan[:-1], scan[-1].copy())) for t in (.7, .8, .9)]
    return grid, frames


def find(grid, frames, pose=(0., 0., 0.), now=1.):
    return correction(grid, (-.519, -.524), .05, pose, (.255, .27), frames, now)


def test_observed_cell_and_no_raw_map_edits():
    g, f = fixture()
    assert find(g, f) == (15, 11)
    assert g[15, 11] == 100
    assert find(g, f, pose=(0., -.025, 0.)) is None
    assert find(g, f, pose=(0., 0., math.pi / 2)) == (15, 11)


def test_post_unknown_neighbour_and_cluster_preserved():
    g, f = fixture()
    for v in (-1, 1, 100):
        g[16, 11] = v
        assert find(g, f) is None
    g[16, 11] = 0
    g[10, 10] = 100
    assert find(g, f) is None


def test_one_conflicting_return_is_enough():
    for value in (.25, .29, .1, 0.):
        g, f = fixture()
        f[1][2][-1][1285] = value
        assert find(g, f) is None


def test_adjacent_return_is_not_in_the_map_cell():
    g, f = fixture()
    f[-1][2][-1][1266] = .30
    assert find(g, f) == (15, 11)
    f[-1][2][-1][1266] = .27
    assert find(g, f) is None


def test_blind_sector_missing_ray_and_stale_history():
    g, f = fixture()
    assert find(g, f[:2]) is None
    assert find(g, [f[0]]*3) is None
    assert find(g, f, now=2.) is None
    f[-1][2][-1][1285] = np.nan
    assert find(g, f) == (15, 11)
    for value in (np.nan, np.inf):
        f[-1][2][-1][1250:1320] = value
        assert find(g, f) is None


def test_laser_origin_and_yaw_are_per_scan():
    g, f = fixture()
    f[-1] = (.9, (.056, .051, math.pi/2), f[-1][2])
    assert find(g, f) == (15, 11)
    f[-1][2][-1][900] = .2
    assert find(g, f) is None
