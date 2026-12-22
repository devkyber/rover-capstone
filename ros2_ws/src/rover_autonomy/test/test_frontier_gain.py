from types import SimpleNamespace

import numpy as np
import pytest

from rover_autonomy.frontier_gain import LOW_REMAINING_M2, remaining_gain_m2


def test_open_door_into_unknown_room_keeps_retries_after_area_plateaus():
    grid = np.zeros((101, 101), dtype=np.int8)
    grid[:, 55:] = -1
    grid[:, 54] = 100
    viewpoint = SimpleNamespace(x=2.525, y=2.525)
    assert remaining_gain_m2(grid, .05, (0, 0), [viewpoint]) == 0
    grid[40:61, 54] = 0
    gain = remaining_gain_m2(grid, .05, (0, 0), [viewpoint])
    assert gain > LOW_REMAINING_M2
    assert remaining_gain_m2(grid, .05, (0, 0), [viewpoint, viewpoint]) == pytest.approx(gain)


def test_small_enclosed_patch_yields_only_its_visible_area():
    grid = np.full((40, 40), 100, dtype=np.int8)
    grid[10:30, 10:30] = 0
    grid[18:22, 23:25] = -1
    gain = remaining_gain_m2(grid, .1, (0, 0), [SimpleNamespace(x=2.05, y=2.05)])
    assert gain == pytest.approx(8 * .1**2)
    assert gain < LOW_REMAINING_M2


def test_extent_is_unknown_and_corner_touching_walls_occlude():
    grid = np.zeros((101, 101), dtype=np.int8)
    assert remaining_gain_m2(grid, .05, (0, 0), [SimpleNamespace(x=.025, y=2.525)]) > LOW_REMAINING_M2
    grid[:] = 100
    grid[50, 50] = 0
    grid[51, 51] = -1
    assert remaining_gain_m2(grid, .05, (0, 0), [SimpleNamespace(x=2.525, y=2.525)]) == 0
