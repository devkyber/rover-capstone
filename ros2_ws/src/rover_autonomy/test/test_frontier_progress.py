import pytest

from rover_autonomy.explore_budget import PlannedLeg
from rover_autonomy.frontier_progress import FrontierProgress


GOAL = (5., 0.)


def leg(x, length, stamp, end=GOAL):
    return PlannedLeg((x, 0.), end, length, stamp)


def test_robot_driving_away_on_shortening_detour_is_advancing():
    progress = FrontierProgress(1, 0.)
    for t in range(30):
        x = -.12 * t
        elapsed = progress.update(1, t, (x, 0.), GOAL, leg(x, 15 + x, t), (x, 0.), .30)
        assert elapsed <= 3


def test_stationary_replans_cannot_bank_shortcuts_for_future_motion():
    progress = FrontierProgress(1, 0.)
    for t in range(1, 24):
        progress.update(1, t, (0., 0.), GOAL, leg(0., 15., t), (0., 0.), .3)
    progress.update(1, 24., (0., 0.), GOAL, leg(0., 6., 24.), (0., 0.), .3)
    assert progress.update(1, 26., (-.6, 0.), GOAL, leg(-.6, 5.99, 26.), (-.6, 0.), .3) == 26.


@pytest.mark.parametrize("invalid", ["old", "previous_goal", "wrong_start", "wrong_end", "no_odom", "map_jump", "wrong_seq"])
def test_invalid_evidence_cannot_extend_timeout(invalid):
    progress = FrontierProgress(7, 100.)
    progress.update(7, 100., (0., 0.), GOAL, leg(0., 12., 100.), (0., 0.), .3)
    stamp = {"old": 120., "previous_goal": 99.}.get(invalid, 126.)
    p = leg(3. if invalid == "wrong_start" else -.5, 10., stamp,
            (9., 4.) if invalid == "wrong_end" else GOAL)
    odom = None if invalid == "no_odom" else ((0., 0.) if invalid == "map_jump" else (-.5, 0.))
    assert progress.update(42 if invalid == "wrong_seq" else 7, 126., (-.5, 0.), GOAL, p, odom, .3) == 26.


def test_first_plan_and_direct_fallback_have_independent_lifetimes():
    progress = FrontierProgress(1, 0.)
    progress.update(1, 0., (0., 0.), GOAL, None, None, .3)
    assert progress.update(1, 26., (0., 0.), GOAL, leg(0., 7., 26.), (0., 0.), .3) == 26.
    assert progress.update(1, 27., (.35, 0.), GOAL, None, None, .3) == 0.


def test_odometry_jitter_in_place_does_not_pay_for_map_replans():
    progress = FrontierProgress(1, 0.)
    for t in range(27):
        jitter = .03 if t % 2 else -.03
        elapsed = progress.update(1, t, (0., 0.), GOAL, leg(0., 15.-.1*t, t), (jitter, 0.), .3)
    assert elapsed == 26.
