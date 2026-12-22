"""Run with the vehicle underlay and staged src/ tree, without starting ROS."""
import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

pytest.importorskip("rover_autonomy.terrain")
pytest.importorskip("src.rover_autonomy.rover_autonomy.escape")
import long_run_escape as field


@pytest.fixture
def selector(monkeypatch):
    clock = SimpleNamespace(now=11.)
    monkeypatch.setattr(field, "time", SimpleNamespace(monotonic=lambda: clock.now))
    node = SimpleNamespace(
        _monitor_half=lambda: (.32, .3), _recovery_costmap=lambda *_: (object(), [], 0.),
        _recovery_points=lambda _: [], _points_in_base=lambda p: p,
        drop_points=np.empty((0, 2)), _leaving=False, _sweep=True, axis_motion=True,
        points=np.array([[2., 0.]]), half_len=.26, half_wid=.28, margin=.01,
        last_slide=(10., (0., 1.), (0., 0.), math.pi), goal=(4., 2.), pos=(0., 0.),
        odom_pose=(0., 0., 0.), _failed_strokes=[(10., (0., 0.), math.pi)],
        distance=.2, speed=.05, sensor_timeout=.2, _target_bearing=None, mission_state="EXPLORE",
        _unvetoed=lambda _: True, _departure_room=lambda t, h, d: d,
        _slide_limits=lambda pts, cells, h, margin, d: (d, d if h == math.pi else 0.),
    )
    return node, clock


def test_stable_opening_wins_without_waiting_or_relaxing_live_checks(selector):
    n, clock = selector
    n._failed_strokes, n.last_slide = [], None
    old = np.array([[.26, 0.]])
    n._prior_scan = (11.1, 10.9, n.odom_pose, old)
    n.points = np.array([[-2., 0.]])
    available = {0.: .2, math.pi/2: .13}
    def limits(pts, cells, h, margin, distance):
        if pts is old and h == 0.:
            return 0., distance
        return min(distance, available.get(h, 0.)), distance
    n._slide_limits = limits
    choose = field.FieldEscape._choose_slide
    assert choose(n, field.CARDINAL_HEADINGS)[0] == math.pi/2
    available[math.pi/2] = 0.
    assert choose(n, field.CARDINAL_HEADINGS)[0] == 0.
    available[math.pi/2] = .13
    clock.now = 11.4
    assert choose(n, field.CARDINAL_HEADINGS)[0] == 0.
    available.clear()
    assert choose(n, field.CARDINAL_HEADINGS) is None


def test_changed_frontier_does_not_restart_aborted_reverse(selector):
    n, clock = selector
    choose = field.FieldEscape._choose_slide
    assert choose(n, field.CARDINAL_HEADINGS) is None
    clock.now = 13.
    h, free = choose(n, field.CARDINAL_HEADINGS)
    assert h == math.pi and min(n.distance, free) == .2
    n._unvetoed = lambda _: False
    assert choose(n, field.CARDINAL_HEADINGS) is None


@pytest.mark.parametrize("room", [.02, .12])
def test_fresh_side_even_if_short_before_failed_reverse(selector, room):
    n, clock = selector
    clock.now = 14.
    n._slide_limits = lambda p, c, h, m, d: (d, {math.pi: d, math.pi/2: room}.get(h, 0.))
    h, travel = field.FieldEscape._choose_slide(n, field.CARDINAL_HEADINGS)
    assert h == math.pi/2 and 0. < travel <= room


@pytest.mark.parametrize("measured,room,drop,reason", [
    (.01, .12, .20, "measured obstacle"),
    (.11, .02, .20, "mapped obstacle"),
    (.08, .12, .01, "drop"),
])
def test_stop_reports_tightest_limit(selector, monkeypatch, measured, room, drop, reason):
    n, _ = selector
    n._preview_goal = n._braking = None
    n.recovery_scan_until = 12.
    n.escaping = (10., math.pi, .2, n.pos)
    n._slide_limits = lambda *_: (measured, room)
    n._end, n.get_logger = Mock(), Mock()
    monkeypatch.setattr(field, "drop_free_distance", lambda *_: drop)
    cmd = field.Twist()
    cmd.linear.x = -.05
    field.FieldEscape._send(n, cmd, recovery=True)
    n._end.assert_called_once_with(reason + " in remaining slide")


@pytest.mark.parametrize("terrain_stop", [True, False])
def test_hold_trace_reads_published_result_without_replaying_guard(selector, monkeypatch, terrain_stop):
    n, clock = selector
    node = object.__new__(field.FieldEscape)
    node.__dict__.update(vars(n))
    node._last_hold_log = -math.inf
    node._guard_since = node._guard_last = None
    node.terrain_report = None
    node.risers = node.terrain_edges = []
    node.displaced, node.odom_until = False, 12.
    node._preempt_turn = lambda _: False
    node.get_logger = Mock()
    cmd = field.Twist()
    cmd.linear.x = .1
    node._terrain_command = Mock(return_value=field.Twist() if terrain_stop else cmd)
    published = []
    def send(self, output, recovery):
        published.append(output)
        self.forwarding_motion = False
    monkeypatch.setattr(field.VehicleIO, "_send", send)
    node._send(cmd)
    clock.now += .1
    node._send(cmd)
    assert node._terrain_command.call_count == len(published) == 2
    assert node.get_logger().info.call_count == 1
    stage = "terrain/pose" if terrain_stop else "depth/wheel/drop guard"
    assert stage in node.get_logger().info.call_args[0][0]


@pytest.mark.parametrize("state", ["RETURN", "GOTO", "EXPLORE"])
def test_turn_clearance_uses_two_distinct_scans_and_preserves_goal(selector, monkeypatch, state):
    n, clock = selector
    n.mission_state, n.goal_active, n.escaping = state, True, None
    n._map_pose, n._blocked = (0., 0., 0.), lambda _: ""
    n.near_home_until = n.final_request_until = n.last_end = -math.inf
    n.surround_observed, n.recovery_scan_until, n.cooldown = True, 11.2, 8.
    n._preview_scan = n._proposal = None
    n._event = Mock()
    n._shape = lambda: (None, None, [])
    n._choose_slide = lambda *_: (-math.pi/2, .1)
    monkeypatch.setattr(field, "turn_preview", lambda *_: object())
    m = field.Twist()
    m.angular.z = -.15
    for _ in range(2):
        assert not field.FieldEscape._preempt_turn(n, m)
    n.recovery_scan_until += .1
    clock.now += .1
    assert field.FieldEscape._preempt_turn(n, m)
    assert n._preview_goal == (state, n.goal)
    assert n.escaping[1:3] == (-math.pi/2, .1)
    n.escaping, n.near_home_until = None, 12.
    assert not field.FieldEscape._preempt_turn(n, m)


def test_guard_retry_requires_recent_sustained_nonzero_intent(selector):
    n, _ = selector
    n._guard_since, n._guard_last = 10., 10.68
    n.near_home_until = n.final_request_until = -math.inf
    assert field.FieldEscape._guard_stalled(n, 10.7)
    assert not field.FieldEscape._guard_stalled(n, 11.)
    n._guard_since = 10.5
    assert not field.FieldEscape._guard_stalled(n, 10.7)
    n._guard_since, n.final_request_until = 10., 11.
    assert not field.FieldEscape._guard_stalled(n, 10.7)
