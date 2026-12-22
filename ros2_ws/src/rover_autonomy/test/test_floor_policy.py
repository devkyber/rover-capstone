import numpy as np
import pytest

from rover_core.swerve import Wheel
from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.floor_support import build_patch, first_floor_range, motion_policy
from rover_autonomy.terrain import TerrainConfig, wheel_swept_limit


def patch(fill=0):
    return np.full((18, 3), fill, np.int8), 0.65, -0.9, 0.1


def policy(grid, vx, vy=0.0, wz=0.0, **kwargs):
    return motion_policy(grid, vx, vy, wz, 0.26, 0.27, **kwargs)


def test_measured_hazards_override_ambiguous_then_measured_floor():
    cfg = DepthConfig()
    origin = (0.21, 0, 0.005)
    floor = np.repeat([[0.70, 0.04]], 4, axis=0)
    empty = np.empty((0, 2))
    assert (build_patch(floor, empty, origin, cfg)[0] == 0).sum() == 1
    assert np.all(build_patch(floor, empty, origin, cfg, ambiguous=floor)[0] == -1)
    assert (build_patch(floor, floor, origin, cfg, ambiguous=floor)[0] == 100).sum() == 1
    assert (build_patch(floor, empty, origin, cfg, below=floor[:1])[0] == 0).sum() == 1
    assert np.all(build_patch(floor, empty, origin, cfg, below=np.vstack((floor, floor)))[0] == -1)


def test_unknown_support_only_crawls_when_requested():
    assert policy(patch(), 0.30) == (1, "clear")
    assert policy(patch(-1), 0.05) == (1, "unknown")
    for grid, x, y in [(None, .30, 0), (patch(-1), .18, .24), (patch(), -.30, 0), (patch(), 0, -.30)]:
        assert policy(grid, x, y) == (1, "unknown")
        assert policy(grid, x, y, require_floor=True) == (pytest.approx(.4), "unknown")
        assert policy(grid, x, y, require_floor=True, unknown_speed=.09) == (pytest.approx(.3), "unknown")
    assert policy(None, 0, 0, 0.4, require_floor=True) == (1, "unknown")
    assert policy(None, 0) == (1, "stationary")


def test_plain_startup_sweep_with_wheels_inside_the_camera_blind_zone():
    origin = (.21, 0, .005)
    cfg = DepthConfig()
    wheels = [Wheel("FL", .14, .12, .10), Wheel("FR", .14, -.12, -.10)]
    grid, _, y0, res = patch()
    for fill in (0, -1):
        grid.fill(fill)
        visible = grid, origin[0] + first_floor_range(cfg.min_range), y0, res
        assert policy(visible, .1, wz=.1, wheels=wheels)[0] == 1.0


def test_hazard_wins_even_when_the_rest_of_the_sweep_is_unknown():
    grid = patch(-1)
    grid[0][9, 1] = 100
    assert policy(grid, .3) == (1, "hazard")
    assert policy(grid, .25, .02, .03) == (1, "hazard")
    assert policy(grid, -.3) == (1, "unknown")
    grid[0][9, 1] = -1
    grid[0][1, 1] = 100
    assert policy(grid, .3) == (1, "unknown")


def test_tight_arc_checks_visible_hazards_before_unseen_ground():
    grid = patch(-1)
    # This circular trajectory moves the left, then rear corners into view.
    grid[0][14, 0] = 100
    assert policy(grid, .25, 0.0, .34) == (1, "hazard")
    assert policy(grid, .25, 0.0, -.34)[1] == "unknown"


@pytest.mark.parametrize("bad", [0.0, -0.1, float("nan"), float("inf")])
def test_invalid_crawl_limit_is_rejected(bad):
    with pytest.raises(ValueError):
        policy(None, 0.4, unknown_speed=bad)


def test_measured_crest_slows_only_approach_with_unknown_beyond():
    grid = patch(-1)
    grid[0][8:10, 1] = 50
    assert policy(grid, .30) == (pytest.approx(.4), "crest")
    assert policy(grid, -.30) == (1, "unknown")


def test_positive_patch_alone_brakes_inside_the_stopping_envelope():
    grid, _, y0, res = patch(-1)
    grid[9, 0] = 100
    near = grid, .23, y0, res
    assert policy(near, .3) == (0, "hazard")
    assert policy(near, -.3)[0] == 1.0


def test_a_leading_wheel_brakes_for_a_narrow_lip_and_allows_retreat():
    wheels = [Wheel("FL", .14, .12, .10), Wheel("FR", .14, -.12, -.10),
              Wheel("RL", -.14, .12, .10), Wheel("RR", -.14, -.12, -.10)]
    advance, retreat = (0., .1, .5), (0., -.1, -.5)
    lip = np.array([[.205, .21]])
    edge = np.array([[100]], np.int8), .18, .185, .05
    assert policy(edge, *advance)[0] == 1.0  # body sweep was already overlapping the cell
    assert policy(edge, *advance, wheels=wheels) == (0.0, "hazard")
    assert policy(edge, *retreat, wheels=wheels)[0] == 1.0
    assert policy((np.array([[-1]], np.int8), *edge[1:]), *advance, wheels=wheels) == (1.0, "unknown")
    assert wheel_swept_limit(lip, *advance, wheels, TerrainConfig(), 0.) == 0.0
    assert wheel_swept_limit(lip, *retreat, wheels, TerrainConfig(), 0.) == 1.0
