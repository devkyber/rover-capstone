"""Mission action-boundary tests, run with ROS 2 Humble and the mission BT library."""
import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
from action_msgs.msg import GoalStatus
from rclpy.task import Future
from rover_autonomy.goal_integrity import GoalGrid
from test_goal_integrity import message
from test_mission_tree import mission, command, result


@pytest.mark.parametrize('target', [(5.5, .4), (-3., .4), (0., 5.), (0., -4.)])
def test_no_out_of_grid_dispatch_and_intermediate_is_not_arrival(mission, target):
    mission.goal_grid_message = message(resolution=.05000000074505806)
    mission._lookup_pose = lambda **_: (0., 0., 0.)
    command(mission, 'goto', x=target[0], y=target[1])
    mission._tick()
    grid = GoalGrid.from_message(mission.goal_grid_message, 'map', 10_000_000_000)
    sent = mission.nav.send_goal_async.call_args.args[0].pose
    point = sent.pose.position
    assert grid.cell((point.x, point.y)) is not None
    assert math.dist((point.x, point.y), target) < math.dist((0., 0.), target)
    assert mission.nav_intermediate and mission.mission['points'][0][:2] == list(target)
    result(mission, GoalStatus.STATUS_SUCCEEDED, 11.)
    assert mission.state == 'GOTO' and mission.goals_reached == 0
    assert mission.mission['index'] == 0


def test_cancel_addresses_unaccepted_retry_and_invalidates_late_result(mission):
    command(mission, 'goto', x=3., y=0.)
    mission._tick()
    seq = mission.goal_seq
    # side_effect's unresolved Future is the acceptance callback queued under load.
    goal_id = mission.nav.send_goal_async.call_args.kwargs['goal_uuid']
    mission.nav_cancel_client = cancel = SimpleNamespace(service_is_ready=lambda: True,
                                                       call_async=Mock(return_value=Future()))
    mission.pending_goal_ids[seq] = cancel, goal_id
    command(mission, 'cancel')
    assert mission.state == 'IDLE' and mission.goal_seq != seq
    assert cancel.call_async.call_args.args[0].goal_info.goal_id == goal_id
    assert not mission._send_nav_goal(3., 0., None)
    handle = SimpleNamespace(accepted=True, cancel_goal_async=Mock(), get_result_async=lambda: Future())
    acceptance = Future()
    acceptance.set_result(handle)
    mission._accepted(acceptance, seq)
    handle.cancel_goal_async.assert_called_once()
    mission._action_terminal(seq, GoalStatus.STATUS_SUCCEEDED)
    mission._tick()
    assert mission.result is None and mission.goals_reached == 0
    mission.nav.send_goal_async.assert_called_once()


def test_cancelled_retry_timer_cannot_restart_mission(mission):
    command(mission, 'goto', x=3., y=0.)
    mission._tick()
    result(mission, GoalStatus.STATUS_ABORTED, 11.)
    command(mission, 'cancel')
    mission.seconds = 20.
    mission._tick()
    assert mission.state == 'IDLE' and mission.goal is None
    mission.nav.send_goal_async.assert_called_once()


def test_new_grid_bounds_invalidate_active_goal(mission):
    command(mission, 'goto', x=3., y=0.)
    mission._tick()
    seq = mission.goal_seq
    mission._on_costmap(message(origin=(-1., -1.), width=60, height=80))
    assert mission.goal is None and mission.goal_seq != seq
    mission._action_terminal(seq, GoalStatus.STATUS_SUCCEEDED)
    assert mission.result is None


def test_delayed_pre_resize_snapshot_cannot_authorize_new_goal(mission):
    latest = message(origin=(-1., -1.), width=60, height=80)
    mission._on_costmap(latest)
    mission._on_costmap(message(stamp=9.9))
    assert mission.goal_grid_message is latest


@pytest.mark.parametrize('action,pose,target', [('goto', (.68, 0., 0.), (1., 0.)),
                                               ('home', (.32, 0., 0.), (0., 0.))])
def test_astra_success_32_cm_short_cannot_complete_the_mission(mission, action, pose, target):
    mission._lookup_pose = lambda **_: pose
    mission._map_correction = lambda: (mission.pose_stamp_ns, (0., 0., 0.))
    command(mission, action, **({'x': target[0], 'y': target[1]} if action == 'goto' else {}))
    mission._tick()
    mission.seconds = 15.
    mission.pose_stamp_ns = 15_000_000_000
    mission.navigation_recovery.scan(mission.pose_stamp_ns)
    result(mission, GoalStatus.STATUS_SUCCEEDED, 15.)
    assert mission.state in ('GOTO', 'RETURN') and mission.goals_reached == 0
    assert mission.mission['index'] == 0 and mission.mission['fails'] == 1
    assert mission.mission['points'][0][:2] == list(target)


def test_astra_old_unchanged_grid_does_not_invalidate_active_action(mission):
    command(mission, 'goto', x=3., y=0.)
    mission._tick()
    seq, goal = mission.goal_seq, mission.goal
    mission.goal_grid_message = message(stamp=7.)
    mission._on_costmap(message(stamp=7.))
    assert mission.goal_seq == seq and mission.goal == goal and seq in mission.pending_actions


def test_astra_fixed_four_metre_square_cannot_leave_goto_retrying_forever(mission):
    grid = message(origin=(-2., -2.), width=80, height=80)
    mission.goal_grid_message = grid
    mission._lookup_pose = lambda **_: (0., 0., 0.)
    mission._map_correction = lambda: (mission.pose_stamp_ns, (0., 0., 0.))
    command(mission, 'goto', x=5.5, y=0.)
    mission._tick()
    stage = mission.goal
    mission._lookup_pose = lambda **_: stage
    mission.pose_stamp_ns = 10_000_000_000
    mission.navigation_recovery.scan(mission.pose_stamp_ns)
    result(mission, GoalStatus.STATUS_SUCCEEDED, 10.)
    assert mission.state == 'GOTO' and mission.goal is None
    for _ in range(3 * (math.ceil(mission.stall_s) + 2)):
        mission.seconds += 1.
        grid.header.stamp.sec = int(mission.seconds)
        mission._tick()
        if mission.state == 'FAILED':
            break
    assert mission.state == 'FAILED' and mission.goals_failed == 3 and mission.goals_reached == 0
    mission.nav.send_goal_async.assert_called_once()
