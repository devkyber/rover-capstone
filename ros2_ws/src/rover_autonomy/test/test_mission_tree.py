"""Exercise the installed Humble BT.CPP tree with fake action endpoints."""
import json
import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from action_msgs.msg import GoalStatus
from rclpy.time import Time
from rclpy.task import Future
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool, String
from rover_interfaces.msg import Decision

from rover_autonomy import mission_node, mission_policy
from rover_autonomy.exploration_localization import ExplorationLocalization
from rover_autonomy.final_approach import ApproachConfig, PoseController
from rover_core.swerve import Twist2D


@pytest.fixture
def mission(monkeypatch):
    rclpy.init(args=[])
    node = mission_node.MissionNode()
    node.drive_until = math.inf
    node.home = (0., 0., 0.)
    node._lookup_pose = lambda **_: (2., 0., 0.)
    node._breadcrumb_poses = lambda _clock, _pose, healthy: (
        round(node.seconds * 1e9), node._lookup_pose(), node._lookup_pose() if healthy else None)
    grid = OccupancyGrid()
    grid.header.frame_id = node.map_frame
    grid.info.resolution = .1
    grid.info.width = grid.info.height = 400
    grid.info.origin.position.x = grid.info.origin.position.y = -10.
    grid.info.origin.orientation.w = 1.
    grid.data = [0] * 160000
    node.goal_grid_message = grid

    def clock_now():
        stamp = Time(seconds=node.seconds)
        grid.header.stamp = stamp.to_msg()
        return stamp

    node.get_clock = lambda: SimpleNamespace(now=clock_now)
    node.event = Mock()
    node.pub_status = Mock()
    node.pub_decision = Mock()
    node.seconds = 10.
    clock = SimpleNamespace(monotonic=lambda: node.seconds)
    monkeypatch.setattr(mission_node, "time", clock)
    monkeypatch.setattr(mission_policy, "time", clock)
    node.nav = SimpleNamespace(server_is_ready=lambda: True, send_goal_async=Mock(side_effect=lambda _, **kw: Future()))
    node.follow = SimpleNamespace(server_is_ready=lambda: True, send_goal_async=Mock(side_effect=lambda _, **kw: Future()))
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def command(node, action, **fields):
    node._on_command(String(data=json.dumps({"action": action, **fields})))


def result(node, status, seconds):
    node.seconds = seconds
    node._action_terminal(node.goal_seq, status)
    node._tick()


def decisions(node):
    # S3 action diagnostics can arrive outside a tree tick and have no leaf.
    return [(call.args[0].action, inputs["bt_node"])
            for call in node.pub_decision.publish.call_args_list
            if "bt_node" in (inputs := json.loads(call.args[0].inputs_json))]


def test_waypoint_retries_and_patrol_failure_are_selected_by_the_tree(mission):
    command(mission, "patrol", points=[[3., 0.]], loop=True)
    mission._tick()
    result(mission, GoalStatus.STATUS_ABORTED, 11.)
    assert mission.goals_failed == 0 and mission.nav.send_goal_async.call_count == 1
    assert ("retry", "RetryEarlyAbort") in decisions(mission)

    mission.seconds = 12.
    mission._tick()
    assert mission.nav.send_goal_async.call_count == 2
    for t in (17., 22., 27.):
        result(mission, GoalStatus.STATUS_ABORTED, t)
    assert mission.state == "FAILED" and mission.goals_failed == 3
    assert mission.nav.send_goal_async.call_count == 4
    assert decisions(mission)[-2:] == [("skip", "SkipWaypoint"), ("fail", "FailPatrol")]


@pytest.mark.parametrize("stage_finishes", [True, False])
def test_reobservation_preserves_the_waypoint_and_rearms_precision(mission, stage_finishes):
    mission.retreat_tree = "retreat_known_space.xml"
    mission.map = object()
    mission._grid = lambda: (np.zeros((40, 40)), .1, (0., 0.))
    stage = (2.6, .2, 0.)
    choose_stage = Mock(return_value=stage)
    mission.navigation_obstacles.reobservation_pose = choose_stage
    command(mission, "goto", x=4., y=.3, yaw=.5)
    mission._tick()
    target = mission.goal

    result(mission, GoalStatus.STATUS_ABORTED, 15.)
    assert mission.goal == stage and mission.final_phase == "normal"
    assert mission.nav.send_goal_async.call_args.args[0].behavior_tree == mission.retreat_tree
    assert mission.mission["points"][0] == list(target)
    assert (mission.mission["index"], mission.goals_reached, mission.goals_failed) == (0, 0, 1)

    if stage_finishes:
        result(mission, GoalStatus.STATUS_SUCCEEDED, 20.)
    else:
        # Stall synthesizes the result but the old action must still settle.
        seq = mission.goal_seq
        mission.seconds += mission.stall_s + 1
        mission._tick()
        assert mission.goal is None and mission.nav.send_goal_async.call_count == 2
        mission._action_terminal(seq, GoalStatus.STATUS_CANCELED)
        mission._tick()

    assert mission.goal == target and mission.final_phase == "nav"
    assert mission.nav.send_goal_async.call_args.args[0].behavior_tree == ""
    assert (mission.mission["index"], mission.goals_reached, mission.goals_failed) == (0, 0, 1)
    choose_stage.assert_called_once()
    mission.seconds += 5.
    mission._lookup_pose = lambda **_: target
    mission._map_correction = lambda: (mission.pose_stamp_ns, (0., 0., 0.))
    mission.pose_stamp_ns = round(mission.seconds * 1e9)
    mission.navigation_recovery.scan(mission.pose_stamp_ns)
    result(mission, GoalStatus.STATUS_SUCCEEDED, mission.seconds)
    assert mission.state == "GOTO"  # Nav2 success still needs fresh settling samples
    mission.seconds += .4
    mission.pose_stamp_ns = round(mission.seconds * 1e9)
    mission.navigation_recovery.scan(mission.pose_stamp_ns)
    mission._tick()
    assert mission.state == "DONE" and mission.goals_reached == 1


def test_battery_return_preempts_goto_and_estop_cancels_in_its_callback(mission):
    command(mission, "goto", x=3., y=0.)
    mission._tick()
    outbound = mission.goal_seq
    mission.battery, mission.battery_until = {"soc": .1}, 12.
    mission._tick()
    assert mission.state == "RETURN" and mission.goal is None and mission.battery_rtb
    mission.nav.send_goal_async.assert_called_once()
    mission._action_terminal(outbound, GoalStatus.STATUS_CANCELED)
    mission._tick()
    assert mission.state == "RETURN" and mission.goal == mission.home and mission.battery_rtb
    assert ("go", "CheckBatteryReturn") in decisions(mission)
    mission._on_estop(Bool(data=True))
    assert mission.state == "PAUSED" and mission.goal is None and mission.auto_resume.cause == "estop"
    assert decisions(mission)[-1] == ("stop", "PauseForEstop")


def test_inverted_retrace_releases_the_pose_controller_before_following_breadcrumbs(mission):
    mission.final_controller = PoseController(
        ApproachConfig(), (-.1, -.12, -.6), (.2, .12, .6), (.01, .01, .02))
    mission.final_timer = Mock()
    mission._publish_final_twist = Mock()
    mission.pose_stamp_ns = 10_000_000_000
    mission.navigation_recovery.scan(mission.pose_stamp_ns)
    mission._map_correction = lambda: (mission.pose_stamp_ns, (0., 0., 0.))
    for i in range(5):
        mission.breadcrumbs.record(i + 1, (.4 * i, 0., 0.), (.4 * i, 0., 0.))
    command(mission, "goto", x=2.2, y=0.)
    mission._tick()
    mission._action_terminal(mission.goal_seq, GoalStatus.STATUS_SUCCEEDED)
    mission._tick()
    assert mission.final_phase == "pose"
    assert mission.final_timer.reset.call_count == 2  # watcher, then selected control
    assert any(call.args[0].action == "handoff" for call in mission.pub_decision.publish.call_args_list)
    mission.final_timer.cancel.reset_mock()
    mission._publish_final_twist.reset_mock()

    mission.inverted_since, mission.inverted_deadline = 10_500_000_000, 13.
    mission.seconds = 13.
    mission._tick()
    assert mission.state == "RETURN" and mission.retrace["resume"] == "GOTO"
    assert mission.final_phase == "nav"  # the odometry FollowPath has its own watcher
    assert mission.final_timer.cancel.called
    mission._publish_final_twist.assert_called_once_with(Twist2D())
    mission.follow.send_goal_async.assert_called_once()


def test_home_accepts_arrival_after_nav2_fallback(mission):
    mission.final_controller = PoseController(
        ApproachConfig(), (-.1, -.12, -.6), (.2, .12, .6), (.01, .01, .02))
    mission.final_timer = Mock()
    mission._publish_final_twist = Mock()
    mission._map_correction = lambda: (mission.pose_stamp_ns, (0., 0., 0.))

    def observe(pose):
        mission.pose_stamp_ns = round(mission.seconds * 1e9)
        mission.navigation_recovery.scan(mission.pose_stamp_ns)
        mission._lookup_pose = lambda **_: pose

    command(mission, "home")
    observe((.29, 0., 0.))
    mission._tick()
    result(mission, GoalStatus.STATUS_SUCCEEDED, 10.)
    assert mission.final_phase == "pose"
    # Scans keep arriving: a gap above NavigationRecovery.max_age would be a
    # sensor outage, which rightly holds the reissue until recovery.
    mission.seconds = 10.5
    observe((.30, 0., 0.))
    mission.seconds = 11.
    observe((.31, 0., 0.))
    mission._run_tree("precision")
    mission._tick()
    assert mission.final_phase == "arrival"

    cancel = Future()
    cancel.set_result(SimpleNamespace(goals_canceling=[1]))
    mission.goal_handle = SimpleNamespace(cancel_goal_async=Mock(return_value=cancel))
    observe((.16, 0., 0.))
    mission._tick()
    mission.goal_handle.cancel_goal_async.assert_not_called()
    observe((-.01, .13, -.014))
    mission._tick()
    assert mission.final_phase == "arrival"  # HOME now requires at most 10 cm.
    mission.goal_handle.cancel_goal_async.assert_not_called()
    observe((-.01, .08, -.014))
    mission._tick()
    assert mission.final_phase == "handoff"
    mission.goal_handle.cancel_goal_async.assert_called_once()
    mission._publish_final_twist.reset_mock()
    mission._run_tree("precision")
    mission._publish_final_twist.assert_called_once_with(Twist2D())  # already within arrival tolerance

    result(mission, GoalStatus.STATUS_CANCELED, 11.)
    assert mission.final_phase == "pose"
    mission._run_tree("precision")
    assert mission.state == "RETURN"
    mission.seconds = 11.4
    observe((-.01, .08, -.014))
    mission._run_tree("precision")
    mission._tick()
    assert mission.state == "DONE"
    assert all(call.args == (Twist2D(),) for call in mission._publish_final_twist.call_args_list)


def test_b3_retreat_drains_the_frontier_and_dispatches_only_on_healthy_evidence(mission):
    mission.localization = ExplorationLocalization()
    mission.pub_speed_limit = Mock()
    mission.retreat_tree = "retreat_known_space.xml"
    mission.map = object()
    mission._grid = lambda: (np.zeros((40, 40), dtype=np.int8), .1, (0., -2.))
    command(mission, "explore")
    mission.localization.anchor = (1.5, 0., 0.)
    # This direct dispatch bypasses the tick's RefreshMapPose leaf. S3 needs
    # the current pose to check the start and goal against the global grid.
    mission.pose = mission._lookup_pose()
    assert mission._send(3., 0., 0.)
    outbound = mission.goal_seq
    cancel = Future()
    cancel.set_result(SimpleNamespace(goals_canceling=[1]))
    mission.goal_handle = SimpleNamespace(cancel_goal_async=Mock(return_value=cancel))
    mission.localization.report = (10., "lost", "lost")
    mission._tick()
    mission.goal_handle.cancel_goal_async.assert_called_once()
    assert mission.nav.send_goal_async.call_count == 1
    mission._action_terminal(outbound, GoalStatus.STATUS_CANCELED)
    mission._tick()
    assert mission.nav.send_goal_async.call_count == 1 and mission.goals_failed == 0
    mission.seconds = 10.5
    mission.pose_stamp_ns = 10_500_000_000
    mission.localization.report = (10.5, "lost", "ok")
    mission._tick()
    assert mission.nav.send_goal_async.call_count == 2 and mission.goal == mission.localization.anchor
    assert mission.nav.send_goal_async.call_args.args[0].behavior_tree == mission.retreat_tree
    assert decisions(mission)[-1] == ("go", "SendLocalizationRetreat")


def test_poor_inverted_fit_retraces_after_terminal_result_and_fresh_fit_resumes(mission):
    mission.localization = ExplorationLocalization()
    mission.pub_speed_limit = Mock()
    mission.inverted_since = 10_000_000_000
    mission.inverted_deadline = 12.5
    for i in range(5):
        mission.breadcrumbs.record(i + 1, (.4 * i, 0., 0.), (.4 * i, 0., 0.))
    command(mission, "goto", x=3., y=0.)
    mission._tick()
    outbound = mission.goal_seq
    cancel = Future()
    cancel.set_result(SimpleNamespace(goals_canceling=[1]))
    mission.goal_handle = SimpleNamespace(cancel_goal_async=Mock(return_value=cancel))
    mission.seconds = 12.5
    mission._tick()
    assert mission.state == "RETURN" and mission.retrace["resume"] == "GOTO"
    mission.goal_handle.cancel_goal_async.assert_called_once()
    mission.follow.send_goal_async.assert_not_called()
    mission._action_terminal(outbound, GoalStatus.STATUS_CANCELED)
    mission._tick()
    path = mission.follow.send_goal_async.call_args.args[0].path
    assert path.header.frame_id == mission.odom_frame and path.poses[-1].pose.position.x == 0.
    assert mission.nav.send_goal_async.call_count == 1

    retrace = mission.goal_seq
    mission.goal_handle = SimpleNamespace(cancel_goal_async=Mock(return_value=cancel))
    for t in (13., 14.):
        mission.seconds = t
        mission.inverted_health = (t, {"landing_stamp_ns": mission.inverted_since, "state": "ok"})
        mission._tick()
    mission.goal_handle.cancel_goal_async.assert_called_once()
    mission._action_terminal(retrace, GoalStatus.STATUS_CANCELED)
    mission._tick()
    assert mission.state == "GOTO" and mission.retrace is None and mission.goal == (3., 0., 0.)
    assert mission.nav.send_goal_async.call_count == 2
    assert ("resume", "ResumeAfterRetrace") in decisions(mission)


def test_home_retrace_keeps_the_driven_tip_through_stationary_flip_drift(mission):
    mission.home = (0., 0., 0.)
    mission._lookup_pose = lambda **_: (.55, .28, .0)
    for i in range(3):
        mission.breadcrumbs.record(i + 1, (.25 * i, 0., 0.), None)
    mission.wheel_motion = False
    mission.inverted_since, mission.inverted_deadline = 9_000_000_000, 9.5
    mission.estop = True
    mission._tick()
    mission.estop = False
    command(mission, "home")
    mission._tick()
    path = mission.follow.send_goal_async.call_args.args[0].path
    assert path.header.frame_id == "odom"
    assert path.poses[0].pose.position.x == .5
    assert all(p.pose.position.y == 0. for p in path.poses)
    assert mission.retrace["resume"] is None

    # A brief good report cannot replace an explicit HOME retrace with the old map leg.
    for t in (11., 12.):
        mission.seconds = t
        mission.inverted_health = (t, {"landing_stamp_ns": mission.inverted_since, "state": "ok"})
        mission._tick()
    mission.nav.send_goal_async.assert_not_called()
    mission._lookup_pose = lambda **_: (0., 0., 0.)
    result(mission, GoalStatus.STATUS_SUCCEEDED, 13.)
    assert mission.state == "RETURN"
    mission.seconds = 13.4
    mission._tick()
    assert mission.state == "DONE" and mission.detail == "home reached via retrace"


def test_failed_map_home_uses_odom_trail_on_either_face(mission):
    for i in range(5):
        mission.breadcrumbs.record(i + 1, (.4 * i, 0., 0.), None)
    command(mission, "home")
    mission._tick()
    for t in (15., 20., 25.):
        result(mission, GoalStatus.STATUS_ABORTED, t)
    assert mission.state == "RETURN" and mission.retrace["resume"] is None
    mission._tick()
    assert mission.nav.send_goal_async.call_count == 3
    assert mission.follow.send_goal_async.call_count == 1


def test_rejected_native_fit_does_not_keep_inverted_home_on_the_map(mission):
    landing = 9_000_000_000
    mission.inverted_since, mission.inverted_deadline = landing, 9.5
    mission.inverted_health = (10., {"landing_stamp_ns": landing, "state": "ok",
                                     "reason": "inverted_still_near_fit"})
    for i in range(5):
        mission.breadcrumbs.record(i + 1, (.4 * i, 0., 0.), None)
    mission._on_flip_result(Decision(decider="flip_localization", action="native_rejected",
                                     inputs_json=json.dumps({"landing_stamp_ns": landing})))
    command(mission, "home")
    mission._tick()
    mission.nav.send_goal_async.assert_not_called()
    mission.follow.send_goal_async.assert_called_once()
    assert ("retrace", "BeginRetraceHome") in decisions(mission)


def test_blocked_retrace_tries_lateral_back_off_and_older_routes_before_failing(mission):
    for i in range(5):
        mission.breadcrumbs.record(i + 1, (.4 * i, 0., 0.), None)
    command(mission, "home")
    mission._tick()
    for t in (15., 20., 25.):
        result(mission, GoalStatus.STATUS_ABORTED, t)
    mission._tick()
    sent = []
    for t in range(30, 90, 5):
        if mission.state != "RETURN":
            break
        sent.append(tuple((p.pose.position.x, p.pose.position.y)
                          for p in mission.follow.send_goal_async.call_args.args[0].path.poses))
        result(mission, GoalStatus.STATUS_ABORTED, float(t))
    # Driven path, then each alternative once from the same place: never the same path twice.
    assert len(sent) == len(set(sent)) == 5
    # The return heads along -x, so its left is -y and its right +y.
    assert sent[1][0][1] < 0. < sent[2][0][1]
    assert mission.state == "FAILED" and "alternatives failed here" in mission.detail
