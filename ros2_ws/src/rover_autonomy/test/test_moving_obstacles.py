import math

import numpy as np
import pytest

from rover_autonomy.moving_obstacles import MovingObstacleConfig, MovingObstacleTracker


POSE = (0., 0., 0.)
STEP = math.tau / 720


def scan(tracker, stamp, center, pose=POSE, hidden=False):
    """Cast a circle against the room walls in the moving laser frame."""
    x, y, yaw = pose
    a = np.arange(720) * STEP + yaw
    rays = np.column_stack((np.cos(a), np.sin(a)))
    ranges = np.min((np.where(rays > 0., 2. - np.array([x, y]), -2. - np.array([x, y])))
                    / np.where(rays == 0., 1e-15, rays), axis=1)
    if center is not None:
        offset = np.asarray(center) - (x, y)
        along = rays @ offset
        disc = along**2 - (offset @ offset - .09**2)
        hit = (along > 0.) & (disc > 0.)
        ranges[hit] = along[hit] - np.sqrt(disc[hit])
        if hidden:
            ranges[~hit] = np.nan
    return tracker.observe(ranges, 0., STEP, .05, 6., pose, stamp)


def test_crossing_walker_has_time_aligned_state_and_stale_tracks_expire():
    tracker = MovingObstacleTracker()
    for i in range(5):
        t = i * .2
        scan(tracker, t, (.94, .70 - .6 * t))
    person, = tracker.predictions(.8)
    assert person.velocity == pytest.approx((0., -.6), abs=.08)
    assert tracker.predictions(.9)[0].start == pytest.approx(person.start + .1 * person.velocity)
    assert tracker.predictions(.9)[0].valid_for == pytest.approx(person.valid_for - .1)
    assert not tracker.predictions(1.31)


def test_slow_walker_can_be_tracked_at_overtaking_speed():
    tracker = MovingObstacleTracker()
    for i in range(5):
        t = i * .25
        scan(tracker, t, (.20 + .12 * t, .66))
    person, = tracker.predictions(1.0)
    assert person.velocity == pytest.approx((.12, 0.0), abs=.02)


@pytest.mark.parametrize("chair", [None, (.70, .08)])
def test_walls_and_parked_chair_do_not_confirm_during_rover_motion(chair):
    tracker = MovingObstacleTracker()
    for i in range(15):
        t = i * .2
        pose = (.017*i, -.011*i, .10*i)
        scan(tracker, t, chair, pose)
        if chair is not None:
            tracker.confirm([chair], t)
        assert not tracker.predictions(t)


@pytest.mark.parametrize("hidden, jumps", [(True, False), (False, True)])
def test_unknown_space_and_one_centroid_jump_cannot_certify_motion(hidden, jumps):
    tracker = MovingObstacleTracker()
    for i in range(5):
        y = .70 - .11*i if not jumps else .70 - .23*(i >= 2)
        scan(tracker, i*.2, (.94, y), hidden=hidden)
    assert not tracker.predictions(.8)


def test_vision_temporarily_labels_only_a_matched_mover():
    tracker = MovingObstacleTracker(MovingObstacleConfig(vision_lifetime_s=.35))
    for i in range(5):
        scan(tracker, i*.2, (1.08, .7 - .6*i*.2))
    before, = tracker.predictions(.8)
    tracker.confirm([(0., 2.)], .8)
    assert not tracker.predictions(.8)[0].confirmed
    tracker.confirm([before.start], .8)
    after, = tracker.predictions(.8)
    assert after.confirmed and after.radius == before.radius
    for t in (1., 1.2):
        scan(tracker, t, (1.08, .7 - .6*t))
    expired, = tracker.predictions(1.2)
    assert not expired.confirmed


def test_people_predictions_are_used_by_mppi_and_absent_from_bt_and_costmap():
    from pathlib import Path
    from xml.etree import ElementTree

    import yaml

    root = Path(__file__).resolve().parents[1]
    bt = ElementTree.parse(root / "behavior_trees/navigate_rover.xml").getroot()
    assert bt.find(".//PeopleWait") is None
    recovery = bt.find("./BehaviorTree/LiveGoalBounds/RecoveryNode")
    for action in ("ComputePathToPose", "FollowPath", "BackUp"):
        assert recovery.find(f".//{action}") is not None
    nav = yaml.safe_load((root / "config/nav2.yaml").read_text(encoding="utf8"))
    follow = nav["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["motion_model"] == "Omni" and "PeopleCritic" in follow["critics"]
    local = nav["local_costmap"]["local_costmap"]["ros__parameters"]
    assert "people_prediction" not in local["plugins"]
