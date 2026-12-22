"""Astra's S3 probes against production methods, without ROS or a BT library.

Only the transport is faked. Compile the unmodified class bodies so these
probes also run on hosts that cannot import rclpy/generated ROS messages.
The Humble tests separately exercise the complete tree and action boundary.
"""
import ast
from concurrent.futures import Future
from dataclasses import replace
import math
import os
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import uuid

import pytest
import numpy as np

from rover_core.swerve import Twist2D
from rover_autonomy.breadcrumbs import Breadcrumbs
from rover_autonomy.final_approach import ApproachConfig, PoseController, pose_error
from rover_autonomy.frontier_costmap import FrontierCostmap
from rover_autonomy.goal_integrity import GoalGrid
from rover_autonomy.mission_recovery import GoalRetry, NavigationRecovery, RetraceAlternatives
from test_goal_integrity import message


STATUS = NS(STATUS_UNKNOWN=0, STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)


def completed(value):
    future = Future()
    future.set_result(value)
    return future


def pose_message():
    return NS(header=NS(), pose=NS(position=NS(), orientation=NS()))


@pytest.fixture
def probe():
    clock = NS(seconds=10.)
    transport = NS(Goal=NS, Impl=NS(GetResultService=NS(Request=NS)))
    scope = dict(math=math, time=NS(monotonic=lambda: clock.seconds), uuid=uuid, replace=replace,
                 GoalStatus=STATUS, GoalGrid=GoalGrid, PoseStamped=pose_message,
                 UUID=lambda **kw: NS(**kw), NavigateToPose=transport, FollowPath=transport,
                 CancelGoal=NS(Request=lambda: NS(goal_info=NS())),
                 FrontierProgress=lambda *args: None, ApproachConfig=ApproachConfig, pose_error=pose_error,
                 Twist2D=Twist2D, RetraceAlternatives=RetraceAlternatives,
                 NavigationRecovery=NavigationRecovery,
                 ACTIVE=("GOTO", "PATROL", "EXPLORE", "RETURN"),
                 POINT_MISSIONS=("GOTO", "PATROL", "RETURN"), WAYPOINT_ATTEMPTS=3,
                 ACTION_ACK_TIMEOUT_S=3., ACTION_SETTLE_TIMEOUT_S=10.)
    root = Path(os.environ.get("ROVER_PROBE_SOURCE", Path(__file__).resolve().parents[1] / "rover_autonomy"))
    for filename, classname, bases in (("mission_policy.py", "MissionPolicy", []),
                                        ("mission_node.py", "MissionNode", [ast.Name(id="MissionPolicy", ctx=ast.Load())])):
        tree = ast.parse((root / filename).read_text(encoding="utf-8"))
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == classname)
        cls.bases = bases
        constants = [n for n in tree.body if isinstance(n, ast.Assign) and any(
            isinstance(t, ast.Name) and t.id == "HOME_BREADCRUMB_RADIUS_M" for t in n.targets)]
        # Keep each class's globals separate, as Python does for real modules.
        # In particular, do not supply another module's mission-state imports:
        # that masked a missing PRECISION_MISSIONS import in the Humble run.
        state_imports = [ast.ImportFrom(module="rover_autonomy.mission_state", names=n.names, level=0)
                         for n in tree.body if isinstance(n, ast.ImportFrom) and n.module == "mission_state"]
        module_scope = scope.copy()
        exec(compile(ast.fix_missing_locations(ast.Module(body=state_imports + constants + [cls], type_ignores=[])),
                     str(root / filename), "exec"), module_scope)
        scope[classname] = module_scope[classname]
    node = scope["MissionNode"].__new__(scope["MissionNode"])
    node.state, node.retrace = "GOTO", None
    node.mission = {"points": [[1., 0., 0.]], "index": 0, "fails": 0}
    node.bt = NS(pose=(0., 0., 0.))
    node.goal, node.pose, node.goal_seq = (1., 0., 0.), node.bt.pose, 1
    node.result, node.result_time, node.goal_sent_at = None, None, 5.
    node.goal_handle, node.navigation_cancel = None, None
    node.nav_destination, node.nav_intermediate = None, False
    node.final_phase, node.final_controller = "nav", None
    node.pose_stamp_ns, node.stall_s = 10_000_000_000, 5.
    node._fresh_final_pose = lambda pose: pose is not None and 0 <= round(clock.seconds * 1e9) - node.pose_stamp_ns <= 500_000_000
    node.event, node.decide = Mock(), Mock()
    node.goals_reached = node.goals_failed = 0
    node.goal_retry = GoalRetry()
    node.pending_actions, node.pending_goal_ids, node.action_queries = set(), {}, {}
    node.navigation_recovery = NS(begin_leg=Mock(), max_age=750_000_000)
    node.nav = NS(server_is_ready=lambda: True, send_goal_async=Mock(return_value=Future()))
    node.follow = NS(server_is_ready=lambda: True)
    node.nav_cancel_client = node.follow_cancel_client = NS(service_is_ready=lambda: True, call_async=Mock(return_value=Future()))
    node.nav_result_client = node.follow_result_client = NS(service_is_ready=lambda: True, call_async=Mock(return_value=Future()))
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=round(clock.seconds * 1e9), to_msg=lambda: NS(sec=int(clock.seconds))))
    node.goal_grid_message = message(origin=(-2., -2.), width=80, height=80)
    node.map_frame, node.frontier_footprint_radius = "map", .371
    node.estop, node.drive_estop, node.drive_until = False, False, math.inf
    node.navigation_obstacles = NS(receive=Mock())
    node.breadcrumbs = NS(points=[])
    return node, clock


def test_astra_reachable_viewpoint_dispatches_in_the_same_tick_after_leg_one(probe):
    node, clock = probe
    node.stall_s = 40.
    node.mission["points"] = [[5.5, 0., None]]
    node.retreat_tree = "retreat_known_space.xml"
    node.flip_wait = NS(waiting=lambda *_: False)
    node._send_waypoint()
    first_leg = node.goal
    node.bt.pose = node.pose = first_leg
    node._action_terminal(node.goal_seq, STATUS.STATUS_SUCCEEDED)
    assert not node._take_waypoint_result()
    assert node.goal is None

    node.map = node.goal_grid_message
    node.frontier_clearance = .2
    node._grid = lambda: (np.zeros((80, 80), dtype=np.int8), .05, (-2., -2.))
    node.navigation_obstacles = FrontierCostmap()
    node.navigation_obstacles.receive(node.map, "map", round(clock.seconds * 1e9))
    original = node.mission["points"][0].copy()
    node._check_stall()
    node._send_waypoint()

    assert node.nav.send_goal_async.call_count == 2
    assert node.goal_sent_at == clock.seconds == 10.  # no 40.5 s idle interval
    assert math.dist(first_leg[:2], node.goal[:2]) >= node.frontier_footprint_radius
    assert node.mission["staging"]["active"] and node.mission["fails"] == 0
    assert node.mission["points"][0] == original
    assert node.nav.send_goal_async.call_args.args[0].behavior_tree == node.retreat_tree


@pytest.fixture
def retrace_home(probe):
    node, clock = probe
    home = (0., 0., 0.)
    node.home = (8., 9., 1.)  # map HOME must never be mixed with odometry HOME
    node.state, node.mission = "RETURN", None
    node.breadcrumbs = Breadcrumbs()
    node.breadcrumbs.record(1, home, node.home)
    node.retrace = {"cursor": 0, "failures": 0, "alternatives": RetraceAlternatives()}
    node.retrace["alternatives"].started("driven")
    node.goal = home
    node.bt.retrace_poses = (10_000_000_000, (0., 0., math.radians(5)), None)
    node.result = (node.goal_seq, STATUS.STATUS_SUCCEEDED, clock.seconds)
    node.final_controller = PoseController(ApproachConfig(), (-.1, -.1, -.5), (.1, .1, .5), (.01, .01, .01))
    node.final_timer = NS(reset=Mock(), cancel=Mock())
    node._publish_final_twist, node._publish_status, node._send_breadcrumb_path = Mock(), Mock(), Mock()
    node.navigation_recovery.scan_stamp = 10_000_000_000
    node._breadcrumb_poses = lambda *_: node.bt.retrace_poses
    node._can_start = lambda: True
    node._lookup_pose = Mock(side_effect=AssertionError("retrace refinement must use odometry"))
    return node, clock, home


def test_astra_retrace_five_degree_home_error_turns_in_place_at_original_home(retrace_home):
    node, clock, home = retrace_home
    assert not node._take_retrace_result()
    assert node.final_phase == "pose" and node.goal == home
    node._follow_breadcrumbs()
    node._send_breadcrumb_path.assert_not_called()
    node._drive_final_approach()
    twist = node._publish_final_twist.call_args.args[0]
    assert twist.vx == twist.vy == 0. and twist.wz < 0.
    assert node.retrace["failures"] == node.retrace["alternatives"].attempts == 0

    for seconds in (10.1, 10.5):
        clock.seconds = seconds
        stamp = round(seconds * 1e9)
        node.bt.retrace_poses = (stamp, home, None)
        node.navigation_recovery.scan_stamp = stamp
        node._drive_final_approach()
    assert node._take_retrace_result()
    assert node.bt.retrace_status == STATUS.STATUS_SUCCEEDED
    node._complete_retrace()
    assert node.state == "DONE" and node.breadcrumbs.points[0].odom == home
    assert node.home == (8., 9., 1.)


@pytest.mark.parametrize("stale", ["odom", "scan"])
def test_retrace_refinement_requires_fresh_odometry_and_scan(retrace_home, stale):
    node, clock, home = retrace_home
    assert not node._take_retrace_result()
    node._drive_final_approach()
    node._publish_final_twist.reset_mock()
    clock.seconds = 11.
    if stale == "scan":
        node.bt.retrace_poses = (11_000_000_000, home, None)
    else:
        node.navigation_recovery.scan_stamp = 11_000_000_000
    node._drive_final_approach()
    node._publish_final_twist.assert_called_once_with(Twist2D())
    assert node.result is None and not node.retrace["arrival"]
    clock.seconds = node.final_deadline
    node._drive_final_approach()
    assert node._take_retrace_result() and node.bt.retrace_status == STATUS.STATUS_ABORTED
    assert node.final_phase == "normal" and node.breadcrumbs.points[0].odom == home


@pytest.mark.parametrize("cursor", [0, 1])
@pytest.mark.parametrize("variant", ["left", "right", "back_off"])
def test_even_short_retrace_alternatives_end_at_original_home(retrace_home, cursor, variant):
    node, _, home = retrace_home
    node.breadcrumbs.record(2, (.4, 0., 0.), None)
    node.breadcrumbs.begin()
    node.retrace["cursor"] = cursor
    node._retrace_variant = lambda: variant
    node.goal = None
    node._send_breadcrumb_path.return_value = False
    node._follow_breadcrumbs()
    points = node._send_breadcrumb_path.call_args.args[0]
    assert points[-1] == home


@pytest.mark.parametrize("seconds", [12.5, 50., 150.])
@pytest.mark.parametrize("accepted", [False, True])
def test_astra_cancelled_unknown_uuid_cannot_block_fresh_goto(probe, seconds, accepted):
    node, clock = probe
    assert node._send_nav_goal(1., 0., 0.)
    old_seq = node.goal_seq
    node.action_queries[old_seq]["accepted"] = accepted
    node._cancel_goal()
    node.nav_result_client.call_async.return_value = completed(NS(status=STATUS.STATUS_UNKNOWN))
    # The restarted action server is reachable but has forgotten this UUID.
    node._reconcile_actions()
    clock.seconds = seconds
    node._reconcile_actions()
    node.goal_grid_message = message(stamp=seconds, origin=(-2., -2.), width=80, height=80)
    assert not node.pending_actions and not node.pending_goal_ids and not node.action_queries
    assert node.state == "GOTO" and node._send_nav_goal(.5, .2, 0.)
    fresh_seq, fresh_goal = node.goal_seq, node.goal
    node._finished(completed(NS(status=STATUS.STATUS_SUCCEEDED)), old_seq)
    late_handle = NS(accepted=True, cancel_goal_async=Mock(), get_result_async=Mock())
    node._accepted(completed(late_handle), old_seq)
    late_handle.cancel_goal_async.assert_called_once()
    late_handle.get_result_async.assert_not_called()
    assert node.goal_seq == fresh_seq and node.goal == fresh_goal and node.result is None
    assert node.nav.send_goal_async.call_count == 2


def test_restart_stranded_get_result_is_queried_again_without_releasing_live_uuid(probe):
    node, clock = probe
    assert node._send_nav_goal(1., 0., 0.)
    seq = node.goal_seq
    node._cancel_goal()
    stranded = Future()
    node.nav_result_client.call_async.side_effect = [stranded, completed(NS(status=STATUS.STATUS_UNKNOWN))]
    node._reconcile_actions()
    clock.seconds = 13.1
    node._reconcile_actions()
    assert stranded.cancelled() and seq in node.pending_actions
    clock.seconds = 13.2
    node._reconcile_actions()
    assert not node.pending_actions and node.state == "GOTO"
    node.goal_grid_message = message(stamp=13.2, origin=(-2., -2.), width=80, height=80)
    assert node._send_nav_goal(.5, .2, 0.)


def test_transport_error_is_not_an_unknown_uuid_reply(probe):
    node, _ = probe
    assert node._send_nav_goal(1., 0., 0.)
    seq = node.goal_seq
    node._cancel_goal()
    unavailable = Future()
    unavailable.set_exception(ConnectionError("server restarting"))
    node.nav_result_client.call_async.return_value = unavailable
    node._reconcile_actions()
    node._reconcile_actions()
    assert seq in node.pending_actions and not node._send_nav_goal(.5, .2, 0.)


def test_restarted_server_unknown_for_current_goal_is_failure_not_arrival(probe):
    node, clock = probe
    assert node._send_nav_goal(1., 0., 0.)
    node.action_queries[node.goal_seq]["accepted"] = True
    node.nav_result_client.call_async.return_value = completed(NS(status=STATUS.STATUS_UNKNOWN))
    clock.seconds = 13.1
    node._reconcile_actions()
    node._reconcile_actions()
    assert not node.pending_actions and node._take_waypoint_result()
    assert node.bt.waypoint_status == STATUS.STATUS_ABORTED and node.goals_reached == 0


@pytest.mark.parametrize("state", ["GOTO", "RETURN"])
@pytest.mark.parametrize("precision", [False, True])
def test_astra_success_32_cm_short_is_never_done(probe, state, precision):
    node, _ = probe
    node.state = state
    if precision:
        node.final_controller = NS(config=ApproachConfig(), settled_since=None)
    node.bt.pose = node.pose = (.68, 0., 0.)
    node.result = (node.goal_seq, STATUS.STATUS_SUCCEEDED, 10.)
    assert not node._advance_final_approach(node.pose, 10., False)
    assert node._take_waypoint_result()
    assert node.bt.waypoint_status == STATUS.STATUS_ABORTED
    assert node.mission["index"] == node.goals_reached == 0


def test_arrival_requires_advancing_fresh_samples_at_original_target(probe):
    node, clock = probe
    node.bt.pose = node.pose = (1., 0., 0.)
    node.result = (node.goal_seq, STATUS.STATUS_SUCCEEDED, 10.)
    assert not node._take_waypoint_result()
    assert not node._take_waypoint_result()  # repeated TF cannot settle
    clock.seconds = 10.4
    node.pose_stamp_ns = 10_400_000_000
    assert node._take_waypoint_result()
    node._waypoint_reached()
    assert node.goals_reached == 1


def test_arrival_settling_cannot_span_a_sensor_gap_or_a_new_uuid(probe):
    node, clock = probe
    node.bt.pose = node.pose = (1., 0., 0.)
    node.result = (node.goal_seq, STATUS.STATUS_SUCCEEDED, 10.)
    assert not node._take_waypoint_result()
    clock.seconds = 11.
    node.pose_stamp_ns = 11_000_000_000
    assert not node._take_waypoint_result()  # fresh now, but the intervening gap resets settling
    node.goal_grid_message.header.stamp.sec = 11
    assert node._send_nav_goal(1., 0., 0.)
    assert "arrival" not in node.mission


def test_retrace_home_also_requires_fresh_settled_original_odometry_target(probe):
    node, clock = probe
    node.state, node.retrace = "RETURN", {}
    node.breadcrumbs.points = [NS(odom=(0., 0., 0.))]
    node.bt.retrace_poses = (10_000_000_000, (.32, 0., 0.), None)
    node.result = (node.goal_seq, STATUS.STATUS_SUCCEEDED, 10.)
    assert node._take_retrace_result()
    assert node.bt.retrace_status == STATUS.STATUS_ABORTED
    node.bt.retrace_poses = (10_000_000_000, (0., 0., 0.), None)
    node.goal = (0., 0., 0.)
    node.result = (node.goal_seq, STATUS.STATUS_SUCCEEDED, 10.)
    assert not node._take_retrace_result()
    assert not node._take_retrace_result()
    clock.seconds = 10.4
    node.bt.retrace_poses = (10_400_000_000, (0., 0., 0.), None)
    assert node._take_retrace_result()
    assert node.bt.retrace_status == STATUS.STATUS_SUCCEEDED


def test_unconfirmed_intermediate_success_uses_failure_budget(probe):
    node, _ = probe
    assert node._send_nav_goal(5.5, 0., None)
    node._action_terminal(node.goal_seq, STATUS.STATUS_SUCCEEDED)
    assert node._take_result() == STATUS.STATUS_ABORTED


def test_precision_samples_share_arrival_proof_and_reset_after_a_gap(probe):
    node, clock = probe
    node.final_phase, node.final_deadline = "pose", 100.
    node.pose = node.bt.pose = (1., 0., 0.)
    node.final_controller = PoseController(ApproachConfig(), (-.1, -.1, -.5), (.1, .1, .5), (.01, .01, .01))
    node.navigation_recovery.interrupted = False
    node._lookup_pose, node._can_start = lambda **_: node.pose, lambda: True
    node._stop_final_approach, node._publish_final_twist, node._publish_status = Mock(), Mock(), Mock()
    node._drive_final_approach()
    clock.seconds = 11.
    node.pose_stamp_ns = 11_000_000_000
    node._drive_final_approach()
    assert node.result is None  # the pose controller alone would settle across this gap
    clock.seconds = 11.4
    node.pose_stamp_ns = 11_400_000_000
    node._drive_final_approach()
    assert node._take_waypoint_result()
    assert node.bt.waypoint_status == STATUS.STATUS_SUCCEEDED  # no second settle delay


@pytest.mark.parametrize("pose,stamp", [((1., 0., 0.), 7_000_000_000), ((1., 0., .2), 10_000_000_000)])
def test_stale_pose_or_wrong_original_heading_cannot_credit_arrival(probe, pose, stamp):
    node, _ = probe
    node.bt.pose, node.pose_stamp_ns = pose, stamp
    node.result = (node.goal_seq, STATUS.STATUS_SUCCEEDED, 10.)
    assert node._take_waypoint_result()
    assert node.bt.waypoint_status == STATUS.STATUS_ABORTED


def test_astra_three_second_old_unchanged_grid_does_not_cancel(probe):
    node, _ = probe
    node.goal_grid_message = message(stamp=7.)
    node._cancel_goal = Mock()
    node._on_costmap(message(stamp=7.))
    node._cancel_goal.assert_not_called()
    assert not node._send_nav_goal(1., 0., 0.)  # stale data cannot authorize a new dispatch
    node._on_costmap(message(origin=(-2., -2.), width=40, height=80))
    node._cancel_goal.assert_called_once()  # confirmed resize excludes the goal


def test_astra_fixed_four_metre_grid_exhausts_goal_free_retries(probe):
    node, clock = probe
    target = (5.5, 0., None)
    node.mission["points"] = [list(target)]
    assert node._send_nav_goal(*target)
    node.pose = node.bt.pose = node.goal
    node._action_terminal(node.goal_seq, STATUS.STATUS_SUCCEEDED)
    assert node._take_result() is None  # intermediate is not mission arrival
    assert node.goal is None
    for attempt in range(3):
        node.goal_grid_message.header.stamp.sec = int(clock.seconds)
        assert not node._send_nav_goal(*target)
        node._check_stall()
        clock.seconds += node.stall_s + .5
        node._check_stall()
        assert node._take_waypoint_result()
        node._waypoint_failed()
        assert node.mission["fails"] == attempt + 1
    node._fail_point_mission()
    assert node.state == "FAILED" and node.goals_reached == 0
    node.nav.send_goal_async.assert_called_once()


def test_missing_result_is_reconciled_by_uuid_before_any_replacement(probe):
    node, clock = probe
    assert node._send_nav_goal(1., 0., 0.)
    seq, goal_id = node.goal_seq, node.pending_goal_ids[node.goal_seq][1]
    node._cancel_goal()
    assert not node._send_nav_goal(1., 0., 0.)
    node.nav_result_client.call_async.return_value = completed(NS(status=STATUS.STATUS_CANCELED))
    node._reconcile_actions()
    assert seq in node.pending_actions
    assert node.nav_result_client.call_async.call_args.args[0].goal_id == goal_id
    node._reconcile_actions()
    assert not node.pending_actions and node.result is None
    assert node._send_nav_goal(1., 0., 0.)
    node._action_terminal(seq, STATUS.STATUS_SUCCEEDED)  # late duplicate cannot credit new goal
    assert node.result is None


def test_unresolved_uuid_fails_explicitly_without_replacing_possibly_live_action(probe):
    node, clock = probe
    assert node._send_nav_goal(1., 0., 0.)
    node._cancel_goal()
    clock.seconds += 10.1
    node._reconcile_actions()
    assert node.state == "FAILED" and node.pending_actions
    assert not node._send_nav_goal(1., 0., 0.)
    node.nav.send_goal_async.assert_called_once()
