from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from rover_autonomy.final_approach import ApproachConfig, PoseController
from rover_autonomy.flip_recovery import FlipGoalWait
from rover_core.swerve import Twist2D
from test_s3_regressions import STATUS as GoalStatus, probe


@pytest.fixture
def leg(monkeypatch, probe):
    methods = type(probe[0])
    node = SimpleNamespace(
        state="GOTO", retrace=None, pending_actions={3}, now=10.,
        final_phase="nav", goal=(.20, 0., 0.), goal_seq=3, result=None, decide=Mock(),
        goal_handle=Mock(), final_timer=Mock(), event=Mock(), _send=Mock(return_value=True),
        _publish_final_twist=Mock(), _fresh_final_pose=lambda pose: pose is not None,
        _can_start=lambda: True, _lookup_pose=lambda **_: (0., 0., 0.),
        pose_stamp_ns=10_000_000_000, navigation_recovery=SimpleNamespace(interrupted=False, max_age=750_000_000),
        mission={"points": [[.20, 0., 0.]], "index": 0},
        final_controller=PoseController(ApproachConfig(), (-.1, -.12, -.6), (.2, .12, .6), (.01, .01, .02)))
    node._stop_final_approach = lambda phase: methods._stop_final_approach(node, phase)
    node._settled_arrival = lambda *args: methods._settled_arrival(node, *args)
    node._final_observation = lambda: methods._final_observation(node)
    node._drive_final_approach = lambda: methods._drive_final_approach(node)
    node._advance_final_approach = lambda *args: methods._advance_final_approach(node, *args)
    node._fresh_final_pose_method = lambda pose: methods._fresh_final_pose(node, pose)
    node._request_navigation_cancel = node.goal_handle.cancel_goal_async
    node.advance = lambda now: methods._advance_final_approach(node, (0., 0., 0.), now, False)
    node.drive = node._drive_final_approach
    clock = SimpleNamespace(monotonic=lambda: node.now)
    monkeypatch.setitem(methods._drive_final_approach.__globals__, "time", clock)
    return node


def test_pose_is_selected_before_cancellation_and_kept_until_terminal(leg):
    assert leg.advance(10.) and leg.final_phase == "handoff"
    leg.goal_handle.cancel_goal_async.assert_called_once()
    leg.drive()
    assert leg._publish_final_twist.call_args.args[0].vx > 0.
    leg.final_timer.reset.assert_called_once()
    leg.pending_actions.clear()
    leg.result = (leg.goal_seq, GoalStatus.STATUS_CANCELED, 10.2)
    assert leg.advance(10.5) and leg.final_phase == "pose"
    leg.final_timer.reset.assert_called_once()
    leg.now = 10.6
    leg.drive()
    assert leg._publish_final_twist.call_args.args[0].vx > 0.


def test_timeout_reissues_the_same_goal_to_the_arrival_tolerance(leg):
    leg.result = (leg.goal_seq, GoalStatus.STATUS_SUCCEEDED, 10.)
    assert leg.advance(10.) and leg.final_phase == "pose"
    leg.now = leg.final_deadline
    leg._publish_final_twist.reset_mock()
    leg.drive()
    leg.final_timer.cancel.assert_called_once()
    leg._publish_final_twist.assert_called_once_with(Twist2D())
    # Nav2 drives the reissued goal until the mission tolerances hold, then
    # the same handoff settles it (not Nav2's looser goal checker alone).
    assert leg.advance(leg.now) and leg.final_phase == "arrival"
    leg._send.assert_called_once_with(*leg.goal)
    assert not leg.advance(leg.now + .5) and leg.final_phase == "arrival"


def test_late_cancel_relinquishes_precision_without_counting_arrival(leg):
    assert leg.advance(10.)
    assert not leg.advance(leg.final_deadline)
    leg.result = (leg.goal_seq, GoalStatus.STATUS_CANCELED, leg.final_deadline + 1.)
    assert leg.advance(leg.final_deadline + 1.) and leg.result is None
    assert leg.advance(leg.final_deadline + 1.5) and leg.final_phase == "arrival"
    leg.final_timer.reset.assert_called_once()
    leg._publish_final_twist.assert_called_with(Twist2D())
    leg._send.assert_called_once_with(*leg.goal)


def test_landing_wait_with_fresh_scan_preserves_the_match_for_navigation_recovery(leg):
    leg.now = 10.
    leg.flip_wait = FlipGoalWait()
    leg.flip_wait.observe(1, False, 9.)
    leg.flip_wait.observe(2, True, 10.)
    leg.navigation_recovery.scan_stamp = leg.pose_stamp_ns
    leg.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=leg.pose_stamp_ns))
    fresh = leg._fresh_final_pose_method
    assert not fresh((0., 0., 0.))
    leg.flip_wait.result(2, leg.pose_stamp_ns)
    assert fresh((0., 0., 0.))
    assert leg.flip_wait.correction_to_check(leg.now, leg.pose_stamp_ns) == leg.pose_stamp_ns
