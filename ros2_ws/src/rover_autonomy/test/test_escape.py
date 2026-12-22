import math

import numpy as np

from rover_autonomy.escape import (choose_heading, drop_free_distance, free_distance, lethal_points,
                                  mapped_free_distance, scan_change)
from rover_autonomy.terrain import SWEEP_PADDING_M, TerrainConfig, drop_motion_limit

HL, HW, M = 0.21, 0.26, 0.04


def wall(x0, y0, x1, y1, n=60):
    t = np.linspace(0, 1, n)
    return np.c_[x0 + (x1 - x0) * t, y0 + (y1 - y0) * t]


def test_wall_ahead_blocks_forward_not_backward():
    pts = wall(0.30, -1, 0.30, 1)                  # wall 9 cm in front of the bumper
    assert free_distance(pts, 0.0, HL, HW, M) < 0.06
    assert free_distance(pts, math.pi, HL, HW, M) >= 0.39


def test_touching_point_must_move_away():
    pts = np.array([[0.20, 0.0]])                  # touching the front face
    assert free_distance(pts, 0.0, HL, HW, M) == 0.0
    assert free_distance(pts, math.pi, HL, HW, M) > 0.3


def test_lethal_cell_on_camera_blind_side_changes_escape_direction():
    grid = np.zeros((20, 20), dtype=np.int8)
    grid[5, 10] = 100
    grid[10, 15] = 99
    points = lethal_points(grid, .05, (-.525, -.525), (0., 0., math.pi / 2), .9)
    np.testing.assert_allclose(points, [[-.25, 0.]], atol=1e-12)
    assert choose_heading([[1., 0.]], HL, HW, M, headings=(math.pi, 0.), map_points=points) == (0., .4)


def test_lethal_start_can_separate_without_sweeping_in_new_map_cells():
    inside = [[-.10, .20], [-.12, .10]]
    assert mapped_free_distance(inside, -math.pi / 2, HL, HW, M, .20) == .20
    assert mapped_free_distance(inside, math.pi, HL, HW, M, .20) == 0.
    assert mapped_free_distance(inside + [[0., -.35]], -math.pi / 2, HL, HW, M, .20) == 0.


def test_padded_monitor_overlap_disallows_parallel_slide_but_permits_retreat():
    points = [[0.30, -0.02], [0.30, 0.0], [0.30, 0.02]]
    assert free_distance(points, math.pi / 2, HL, HW, M) == 0.4
    assert free_distance(points, math.pi / 2, .32, .30, M, physical_half=(HL, HW)) == 0.0
    assert choose_heading(points, .32, .30, M, headings=(math.pi / 2, math.pi),
                          physical_half=(HL, HW)) == (math.pi, 0.4)


def test_padding_retreat_must_avoid_physical_footprint_for_entire_sweep():
    physical = (.23, .18)
    # Retreat from the front of the padded box also approaches the side of
    # the physical box. Both endpoints clear the physical box, but the line crosses it.
    heading = math.atan2(1, -1)
    assert free_distance([[.215, .19]], heading, .24, .28, M) == 0.4
    assert free_distance([[.215, .19]], heading, .24, .28, M, physical_half=physical) == 0.0
    assert free_distance([[.22, .17]], math.pi, .32, .30, M, physical_half=physical) == 0.0


def test_wedged_in_corner_slides_out_of_it():
    # front-left corner pinned against a wall ahead and a wall to the left
    pts = np.vstack([wall(0.22, -1, 0.22, 1), wall(-1, 0.27, 1, 0.27)])
    h, free = choose_heading(pts, HL, HW, M)
    assert free > 0.1
    assert math.cos(h) < 0 and math.sin(h) < 0.01  # backward and/or to the right


def test_backed_against_wall_with_obstacle_behind_goes_sideways():
    # wall behind (what the straight BackUp drove toward) and a box ahead
    pts = np.vstack([wall(-0.24, -1, -0.24, 1), wall(0.25, -0.3, 0.25, 0.3)])
    h, free = choose_heading(pts, HL, HW, M)
    assert abs(math.sin(h)) > 0.9                  # sideways: only the swerve can
    assert free > 0.3


def test_boxed_in_returns_none():
    pts = np.vstack([wall(0.23, -1, 0.23, 1), wall(-0.23, -1, -0.23, 1),
                     wall(-1, 0.28, 1, 0.28), wall(-1, -0.28, 1, -0.28)])
    assert choose_heading(pts, HL, HW, M) is None


def test_scan_change():
    r = np.full(360, 2.0)
    assert scan_change(r, r + 0.003) < 0.01
    assert scan_change(r, r + 0.05) > 0.01
    assert scan_change(r, np.full(10, 2.0)) == math.inf
    r[30:] = np.inf
    assert scan_change(r, r) == math.inf


def test_nearest_free_cell_from_lethal_centre():
    from rover_autonomy.escape import nearest_free
    g = np.full((40, 40), 0)
    g[:, :22] = 100                                 # lethal band left of x = 1.1 m (5 cm cells)
    h, d = nearest_free(g, 0.05, (0.0, 0.0), (1.0, 1.0, 0.0))
    assert abs(h) < 0.3 and 0.1 < d < 0.2           # straight ahead (+x), ~0.125 m
    h, d = nearest_free(g, 0.05, (0.0, 0.0), (1.0, 1.0, math.pi / 2))
    assert abs(h + math.pi / 2) < 0.3               # rover facing +y: the free side is to its right
    assert nearest_free(np.full((40, 40), 100), 0.05, (0, 0), (1, 1, 0)) is None


def test_close_parallel_wall_does_not_remove_front_obstacle_margin():
    points = [[0.0, HW + 0.0005], [HL + M + 0.01, 0.0]]
    assert math.isclose(free_distance(points, 0, HL, HW, M), 0.01, abs_tol=1e-9)


def test_diagonal_away_from_centre_can_still_close_nearest_face():
    # Behind the left/front corner, the positive x component drives the
    # front face deeper into the point even though its centre projection is negative.
    point = [[HL - 0.001, -HW + 0.02]]
    assert free_distance(point, math.radians(60), HL, HW, M) == 0.0


def test_empty_or_invalid_scan_does_not_grant_recovery():
    for points in ([], [[math.nan, 0.0]], [[0.0, math.inf]]):
        assert free_distance(points, 0, HL, HW, M) == 0


def test_retained_lip_limits_heading_and_remaining_slide_before_wheel_contact():
    points = np.array([[-1., 0.]])        # LiDAR favours the positive x heading
    lips = np.array([[.40, .15]])        # outside the narrower body box
    radius = .42
    assert choose_heading(points, HL, HW, M, headings=(0., math.pi))[0] == 0.
    assert choose_heading(points, HL, HW, M, headings=(0., math.pi),
                          drop_points=lips, drop_radius=radius) == (math.pi, .4)
    farther = np.array([[.60, 0.]])
    assert math.isclose(drop_free_distance(farther, 0., radius, .4), .60-radius-SWEEP_PADDING_M)
    assert drop_free_distance(farther, math.pi, radius, .4) == .4


def test_drop_braking_limits_approach_and_turn_but_allows_retreat_and_open_floor():
    cfg = TerrainConfig()
    lip = np.array([[.42, 0.]])
    def scale(points, vx, vy, wz):
        return drop_motion_limit(points, vx, vy, wz, .42, cfg, 0.)

    assert scale(lip, .2, 0., 0.) == 0.
    assert scale(lip, 0., 0., .4) == 0.
    assert scale(lip, -.2, 0., 0.) == 1.
    assert scale(lip, 0., .2, 0.) == 1.
    assert scale(lip[:0], .2, 0., .4) == 1.


def test_wall_exception_preserves_margin_for_independent_front_object():
    side = wall(-0.7, HW + 0.001, 0.7, HW + 0.001)
    pts = np.vstack([side, [HL + M + 0.012, 0.0]])
    assert math.isclose(free_distance(pts, 0, HL, HW, M), 0.012, abs_tol=1e-9)
    assert free_distance(side, math.pi / 2, HL, HW, M) == 0
