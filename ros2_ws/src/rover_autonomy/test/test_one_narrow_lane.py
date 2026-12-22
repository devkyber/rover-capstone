"""Explore a measured straight lane when no fresh turning bay remains."""
import numpy as np
import pytest

from rover_autonomy.one.mapping import Grid, RES, cell, rotate
from rover_autonomy.one.route import plan


def corridor(width=7, yaw=0., chamber=True):
    grid = Grid()
    x, y = cell((0., 0.))
    grid.bounds[:] = [[x-70, y-70], [x+70, y+70]]
    grid.evidence[grid.crop()] = 7
    i, j = np.mgrid[-70:71, -70:71]
    c, s = np.cos(yaw), np.sin(yaw)
    along, across = i*c+j*s, j*c-i*s
    lane = (along >= -10) & (along <= 65) & (abs(across) < width)
    grid.evidence[x+i[lane], y+j[lane]] = -6
    if chamber:
        grid.evidence[x-9:x+10, y-9:y+10] = -6
    return grid


def explore(grid, yaw=0., **options):
    pose = np.array([0., 0., yaw])
    path, frontier = plan(grid, pose, None, visits=[pose[:2]], half_width=.27, entry=True, **options)
    assert frontier
    return path


@pytest.mark.parametrize("width", [5, 6, 7])
def test_visited_start_chamber_does_not_hide_a_usable_lane(width):
    grid = corridor(width)
    path = explore(grid)
    if width == 5:
        assert not len(path)
    else:
        assert path[-1, 0] >= .65
        np.testing.assert_allclose(path[:, 1], 0.)


@pytest.mark.parametrize("degrees", [10, 15, 22.5, 30, 35, 40, -22.5, 112.5])
def test_oblique_lane_uses_diagonal_step_lengths(degrees):
    yaw = np.deg2rad(degrees)
    grid = corridor(6.5, yaw, chamber=False)
    path = explore(grid, yaw)
    ahead, across = rotate(path[-1], -yaw)
    assert ahead >= .65 and abs(across) <= RES/2
    assert np.all(grid.evidence[tuple(cell(path).T)] < 0)


@pytest.mark.parametrize("block", ["drop", "wall", "unseen", "avoided", "traffic"])
def test_narrow_fallback_respects_exclusions(block):
    grid = corridor()
    x, y = cell((0., 0.))
    options = {}
    if block == "drop":
        grid.drops[x+15, y] = True
    elif block == "wall":
        grid.low[x+15, y] = True
    elif block == "unseen":
        grid.evidence[x+11:x+17, y-7:y+8] = 0
    else:
        samples = [(i, 0.) for i in (.7, 1.7, 2.7)]
        options["avoid" if block == "avoided" else "traffic"] = samples
    assert not len(explore(grid, **options))
