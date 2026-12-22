import math

import numpy as np

from rover_autonomy.escape import choose_heading, free_distance, scan_change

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


def test_wall_exception_preserves_margin_for_independent_front_object():
    side = wall(-0.7, HW + 0.001, 0.7, HW + 0.001)
    pts = np.vstack([side, [HL + M + 0.012, 0.0]])
    assert math.isclose(free_distance(pts, 0, HL, HW, M), 0.012, abs_tol=1e-9)
    assert free_distance(side, math.pi / 2, HL, HW, M) == 0


def test_slide_shrinks_only_with_positive_room_on_every_observation():
    from rover_autonomy.escape import shorter_slide
    assert shorter_slide(.1, .1, .2) == .1
    assert abs(shorter_slide(.1, .07, .09) - .06) < 1e-8
    for limit in (0., -.01, .039, float("nan"), float("inf")):
        assert shorter_slide(.1, limit, .1) == 0.
