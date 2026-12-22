import math
from types import SimpleNamespace

import pytest

from rover_autonomy.breadcrumbs import Breadcrumbs, InvertedReturn


def test_thins_straight_runs_but_retraces_the_corner_in_order():
    trail = Breadcrumbs()
    samples = [(.05 * i, 0., 0.) for i in range(21)] + [(1., .05 * i, 0.) for i in range(1, 21)]
    for i, pose in enumerate(samples, 1):
        trail.record(i, pose, pose)
    cursor = trail.begin()
    assert len(trail.points) < len(samples) // 3
    assert (1., 0.) in [p.odom[:2] for p in trail.points]
    assert trail.points[0].stamp_ns == 1
    assert trail.points[-1].stamp_ns == len(samples)
    travelled = trail.reverse_path(cursor)
    assert all(math.dist(a[:2], b[:2]) <= .151 for a, b in zip(travelled, travelled[1:]))
    assert travelled[0][:2] == (1., 1.)
    assert travelled[-1][:2] == (0., 0.)
    assert max(abs(1. - x) for x, y, _ in travelled if y > .1) <= .04
    assert max(abs(y) for x, y, _ in travelled if x < .9) <= .04


def test_reanchor_odom_only_suffix_without_moving_old_map_fixes():
    trail = Breadcrumbs()
    trail.record(1, (0., 0., 0.), (0., 0., 0.))
    trail.record(2, (.25, 0., 0.), None)
    trail.record(3, (.5, 0., 0.), None)
    trail.record(4, (.75, 0., 0.), (10., 2., math.pi / 2))
    trail.begin()
    assert trail.points[0].mapped == (0., 0., 0.)
    assert trail.points[-2].mapped == pytest.approx((10., 1.75, math.pi / 2))
    assert trail.points[-1].odom == (.75, 0., 0.)


def test_retrace_stays_on_recent_lap_and_recovery_discards_reversed_suffix():
    trail = Breadcrumbs(spacing=.25, search_m=.5)
    samples = [(0., 0.), (.25, 0.), (.5, 0.), (.5, .25), (.25, .25), (.25, 0.), (.25, -.25)]
    for i, xy in enumerate(samples, 1):
        trail.record(i, (*xy, 0.), None)
    cursor = trail.begin()
    assert trail.reverse_path(cursor)[0][:2] == (.25, -.25)
    target = trail.recent_cursor(cursor, (.25, 0., 0.))
    assert target > 1
    trail.resume_at(target, 8, (.25, 0., 0.), (1., 2., 0.))
    trail.begin()
    assert trail.points[-1].stamp_ns == 8
    assert all(p.odom[:2] != (.25, -.25) for p in trail.points)
    assert len([p for p in trail.points if p.odom[:2] == (.25, 0.)]) >= 2


def test_odom_discontinuity_invalidates_the_return():
    trail = Breadcrumbs()
    trail.record(1, (0., 0., 0.), (0., 0., 0.))
    trail.record(2, (2., 0., 0.), None)
    assert trail.begin() == -1


def test_inverted_return_begins_at_existing_deadline_and_resumes_on_sustained_health():
    policy = InvertedReturn()
    assert policy.step(3., False, False, 2.5, False) == "continue"
    assert policy.step(3., True, True, 2.5, False) == "continue"
    assert policy.step(2.49, True, False, 2.5, False) == "continue"
    assert policy.step(2.5, True, False, 2.5, False) == "retrace"
    assert policy.step(4., True, True, 2.5, True) == "retrace"
    assert policy.step(4.5, True, False, 2.5, True) == "retrace"
    assert policy.step(5., True, True, 2.5, True) == "retrace"
    assert policy.step(6., True, True, 2.5, True) == "resume"


def test_nav2_receives_one_continuous_odom_path_in_reverse_order():
    pytest.importorskip("rclpy")
    from nav2_msgs.action import FollowPath
    from rclpy.time import Time
    from rover_autonomy.mission_node import MissionNode

    trail = Breadcrumbs()
    for i in range(9):
        trail.record(i + 1, (i * .2, 0., 0.), None)
    calls = []
    node = SimpleNamespace(
        odom_frame="odom", follow=SimpleNamespace(server_is_ready=lambda: True),
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=10.)),
        _dispatch=lambda *args: calls.append(args),
    )
    assert MissionNode._send_breadcrumb_path(node, trail.reverse_path(trail.begin()))
    [(client, message, goal)] = calls
    assert client is node.follow and isinstance(message, FollowPath.Goal)
    assert message.path.header.frame_id == "odom"
    xs = [pose.pose.position.x for pose in message.path.poses]
    assert xs == sorted(xs, reverse=True)
    assert xs[0] == pytest.approx(1.6)
    assert goal == (0., 0., 0.)
