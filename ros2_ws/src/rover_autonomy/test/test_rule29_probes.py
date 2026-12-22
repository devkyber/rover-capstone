"""Rule 29: production dispatch/control probes with a deterministic transport.

The clock measures mission scheduling, not DDS, actuator response or Jetson load.
"""
import math
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from rover_autonomy.breadcrumbs import Breadcrumbs
from rover_autonomy.final_approach import ApproachConfig, PoseController
from rover_autonomy.frontier_costmap import FrontierCostmap
from rover_autonomy.explore_budget import remember_attempt
from rover_autonomy.mission_recovery import RetraceAlternatives
from rover_core.swerve import Twist2D
from test_goal_integrity import message
from test_s3_regressions import STATUS, completed, probe


MODES = ("GOTO", "RETURN", "retrace", "EXPLORE")


def prepare(node, clock, mode):
    node.state = "RETURN" if mode == "retrace" else mode
    node.flip_wait = NS(waiting=lambda *_: False)
    node.inverted_since = None
    node.odom_frame = "odom"
    node.frontier_selection = "cluster_tour"
    node.frontier_tree = "frontier.xml"
    node.final_timer = NS(reset=Mock(), cancel=Mock())
    node.final_controller = PoseController(
        ApproachConfig(), (-.2, -.2, -.6), (.2, .2, .6), (.01, .01, .02))
    node._select_final_config(mode in ("RETURN", "retrace"))
    node.navigation_recovery.interrupted = False
    node.navigation_recovery.scan_stamp = round(clock.seconds * 1e9)
    node._can_start = lambda: True
    node._lookup_pose = lambda **_: node.pose
    node._publish_status = Mock()
    node._publish_final_twist = Mock()
    node._frontier_reached.__func__.__globals__["remember_attempt"] = remember_attempt
    node._breadcrumb_poses = lambda *_: (node.pose_stamp_ns, node.pose, None)
    node.follow.send_goal_async = Mock(side_effect=lambda *a, **kw: Future())
    # Match the generated FollowPath.Goal shape without importing ROS.
    node._dispatch.__func__.__globals__["FollowPath"].Goal = lambda: NS(
        path=NS(header=NS(), poses=[]))
    if mode == "retrace":
        node.breadcrumbs = Breadcrumbs()
        node.breadcrumbs.record(1, (1., 0., 0.), (9., 8., 0.))
        node.retrace = {"cursor": 0, "failures": 0, "alternatives": RetraceAlternatives()}
        node.mission = None


def dispatch(node, mode):
    if mode == "retrace":
        # Leave the accepted action pending, as on a moving FollowPath leg.
        node.follow.send_goal_async = Mock(return_value=Future())
        return node._send_breadcrumb_path([(0., 0., 0.), (1., 0., 0.)])
    return node._send_nav_goal(1., 0., 0.)


@pytest.mark.parametrize("mode", ["GOTO", "RETURN"])
@pytest.mark.parametrize("geometry", ["vehicle", "mission_default", "coarse_grid"])
def test_rule29_fixed_square_exhaustion_has_no_idle(probe, mode, geometry, record_property):
    node, clock = probe
    prepare(node, clock, mode)
    node.stall_s = 40.
    node.retreat_tree = "retreat.xml"
    node.mission["points"] = [[5.5, 0., None]]
    resolution, cells = (.1, 40) if geometry == "coarse_grid" else (.05, 80)
    node.map = message(origin=(-2., -2.), resolution=resolution, width=cells, height=cells)
    node._grid = lambda: (np.zeros((cells, cells), np.int8), resolution, (-2., -2.))
    drive = Path(__file__).resolve().parents[2] / "rover_drive/config/rover.yaml"
    half = yaml.safe_load(drive.read_text(encoding="utf-8"))["drive"]["ros__parameters"]["footprint_half"]
    node.frontier_footprint_radius = math.hypot(*half) if geometry == "vehicle" else .445
    node.frontier_clearance = .3
    node.navigation_obstacles = FrontierCostmap()
    node.breadcrumbs = Breadcrumbs()
    node.breadcrumbs.record(1, (0., 0., 0.), (5.5, 0., 0.))
    last_terminal = clock.seconds
    for _ in range(32):
        node.map = node.goal_grid_message = message(
            stamp=clock.seconds, origin=(-2., -2.), resolution=resolution, width=cells, height=cells)
        node.navigation_obstacles.receive(node.map, "map", round(clock.seconds * 1e9))
        # Supply an intact driven trail, as in Astra's HOME exhaustion case.
        node.breadcrumbs = Breadcrumbs()
        node.breadcrumbs.record(1, (0., 0., 0.), (5.5, 0., 0.))
        steps = max(1, math.ceil(math.hypot(*node.pose[:2]) / .2))
        for step in range(1, steps + 1):
            node.breadcrumbs.record(step + 1, (node.pose[0] * step / steps,
                                               node.pose[1] * step / steps, node.pose[2]), None)
        node.bt.retrace_poses = (node.pose_stamp_ns, node.pose, None)
        node._send_waypoint()
        if node.state == "FAILED" or node.retrace is not None:
            break
        assert node.goal is not None, "fresh exhausted viewpoints left the mission idle"
        node.pose = node.bt.pose = node.goal
        clock.seconds += .05
        node.pose_stamp_ns = round(clock.seconds * 1e9)
        node._action_terminal(node.goal_seq, STATUS.STATUS_SUCCEEDED)
        assert not node._take_waypoint_result()
        last_terminal = clock.seconds
    else:
        pytest.fail("viewpoint search never exhausted")
    assert clock.seconds - last_terminal < .1
    assert node.goals_reached == 0
    assert node.state == ("FAILED" if mode == "GOTO" else "RETURN")
    assert (node.retrace is not None) == (mode == "RETURN")
    if mode == "RETURN":
        node.follow.send_goal_async.assert_called_once()
        assert node.goal_sent_at == last_terminal and node.pending_actions
    record_property("viewpoints", node.nav.send_goal_async.call_count - 1)
    record_property("exhaustion_idle_ms", round(1000 * (clock.seconds - last_terminal), 3))


@pytest.mark.parametrize("mode", ["GOTO", "RETURN", "retrace"])
@pytest.mark.parametrize("terminal_delay", [.005, .605, .615, 1.205])
def test_rule29_handover_is_prepared_while_moving_without_zero(
        probe, mode, terminal_delay, record_property):
    node, clock = probe
    prepare(node, clock, mode)
    node.pose = node.bt.pose = (.75, 0., 0.)
    assert dispatch(node, mode)
    node.goal_handle = NS(cancel_goal_async=Mock(return_value=completed(NS(goals_canceling=[1]))))
    samples = []
    node._publish_final_twist = lambda twist: samples.append((clock.seconds, twist))
    node._drive_final_approach()  # fast precision tick before the action finishes
    assert samples and samples[0][1].vx > 0., "handover was not prepared before cancellation"
    assert node.final_phase == "handoff"
    assert node.pending_actions
    # Even slow terminal delivery must not introduce a zero-speed gap.
    for offset in np.arange(.05, terminal_delay, .05):
        clock.seconds = 10. + float(offset)
        node.pose_stamp_ns = node.navigation_recovery.scan_stamp = round(clock.seconds * 1e9)
        node._drive_final_approach()
    clock.seconds = 10. + terminal_delay
    node.pose_stamp_ns = node.navigation_recovery.scan_stamp = round(clock.seconds * 1e9)
    before = len(samples)
    node._action_terminal(node.goal_seq, STATUS.STATUS_CANCELED)
    assert len(samples) > before, "terminal callback waited for the 500 ms mission tick"
    latency = samples[-1][0] - clock.seconds
    assert latency < .1 and node.final_phase == "pose" and node.result is None
    assert all(twist.vx > .03 and twist.vy == twist.wz == 0. for _, twist in samples)
    assert max(b[0] - a[0] for a, b in zip(samples, samples[1:])) < .1
    record_property("terminal_to_precision_ms", round(1000 * latency, 3))
    record_property("zero_commands_before_arrival", 0)


@pytest.mark.parametrize("mode", MODES)
def test_rule29_restart_dead_uuid_and_late_success_cannot_block_or_complete(probe, mode):
    node, clock = probe
    prepare(node, clock, mode)
    assert dispatch(node, mode)
    old = node.goal_seq
    node.action_queries[old]["accepted"] = True
    node._cancel_goal()
    node.nav_result_client.call_async.return_value = completed(NS(status=STATUS.STATUS_UNKNOWN))
    node._reconcile_actions()
    clock.seconds += .01
    node._reconcile_actions()
    assert not node.pending_actions and node.state != "FAILED"
    assert dispatch(node, mode)
    seq, goal = node.goal_seq, node.goal
    node._finished(completed(NS(status=STATUS.STATUS_SUCCEEDED)), old)
    handle = NS(accepted=True, cancel_goal_async=Mock(), get_result_async=Mock())
    node._accepted(completed(handle), old)
    handle.cancel_goal_async.assert_called_once()
    assert node.goal_seq == seq and node.goal == goal and node.result is None
    assert node.state != "DONE" and node.goals_reached == 0


@pytest.mark.parametrize("mode", ["GOTO", "RETURN", "EXPLORE"])
def test_rule29_stale_grid_neither_cancels_live_goal_nor_allows_new_dispatch(probe, mode):
    node, clock = probe
    prepare(node, clock, mode)
    assert dispatch(node, mode)
    seq, goal = node.goal_seq, node.goal
    node.goal_grid_message = message(stamp=7.)
    node._on_costmap(message(stamp=7.))
    assert node.goal_seq == seq and node.goal == goal and seq in node.pending_actions
    node._cancel_goal()
    node._action_terminal(seq, STATUS.STATUS_CANCELED)
    assert not dispatch(node, mode)
    node.goal_grid_message = message(stamp=clock.seconds)
    assert dispatch(node, mode)  # no stale-grid stall once a fresh grid arrives


@pytest.mark.parametrize("mode", ["GOTO", "RETURN", "retrace"])
def test_rule29_short_success_is_never_done(probe, mode):
    node, clock = probe
    prepare(node, clock, mode)
    node.pose = node.bt.pose = (.68, 0., 0.)
    node.result = (node.goal_seq, STATUS.STATUS_SUCCEEDED, clock.seconds)
    if mode == "retrace":
        node.bt.retrace_poses = (node.pose_stamp_ns, node.pose, None)
        assert node._take_retrace_result()
        assert node.bt.retrace_status == STATUS.STATUS_ABORTED
    else:
        assert node._take_waypoint_result()
        assert node.bt.waypoint_status == STATUS.STATUS_ABORTED
    assert node.state != "DONE" and node.goals_reached == 0


def test_rule29_retrace_uses_odometry_despite_stale_global_grid(probe):
    node, clock = probe
    prepare(node, clock, "retrace")
    node.pose = (.75, 0., 0.)
    node.goal_grid_message = message(stamp=1.)
    assert dispatch(node, "retrace")
    node.goal_handle = NS(cancel_goal_async=Mock(return_value=completed(NS(goals_canceling=[1]))))
    node._lookup_pose = Mock(side_effect=AssertionError("retrace must not require map TF"))
    node._drive_final_approach()
    assert node._publish_final_twist.call_args.args[0].vx > 0.
    clock.seconds += 1.
    node._drive_final_approach()  # stale odometry cannot continue or claim HOME
    node._publish_final_twist.assert_called_with(Twist2D())
    assert node.result is None and node.state != "DONE"


def test_rule29_explore_dispatch_does_not_invoke_precision_or_insert_stop(probe):
    node, clock = probe
    prepare(node, clock, "EXPLORE")
    assert dispatch(node, "EXPLORE")
    node.pose = node.bt.pose = (.75, 0., 0.)
    node._drive_final_approach()
    node._publish_final_twist.assert_not_called()
    old = node.goal_seq
    node._action_terminal(old, STATUS.STATUS_SUCCEEDED)
    assert node._take_result() == STATUS.STATUS_SUCCEEDED
    node.frontier_visits, node.reached, node.last_target = [], [], (1., 0.)
    node._frontier_reached()
    assert node.state == "EXPLORE"  # a reached frontier is not a completed mission
    assert dispatch(node, "EXPLORE")
    assert node.goal_sent_at == clock.seconds and node.state == "EXPLORE"
    node._publish_final_twist.assert_not_called()


@pytest.mark.parametrize("cooldown", [False, True])
def test_rule29_explore_exhaustion_returns_without_three_or_ninety_second_idle(probe, cooldown):
    node, clock = probe
    prepare(node, clock, "EXPLORE")
    node.goal, node.no_frontier_ticks = None, 0
    node.blacklist = [[1., 0., clock.seconds + 90., 1]] if cooldown else []
    node.blacklist_max, node.reached = 2, []
    node._finish_exploration = Mock()
    node._wait_for_frontier(clock.seconds, np.zeros((2, 2)), .1, (0., 0.), [], None)
    node._finish_exploration.assert_called_once()


@pytest.mark.parametrize("cause", ["stale_grid", "server_down", "backoff"])
def test_rule29_missing_inputs_are_not_geometric_exhaustion(probe, cause):
    node, clock = probe
    prepare(node, clock, "GOTO")
    node.goal = None
    node.retreat_tree = "retreat.xml"
    node.mission["points"] = [[5.5, 0., None]]
    node.map = message(origin=(-2., -2.), width=80, height=80)
    node._grid = lambda: (np.zeros((80, 80), np.int8), .05, (-2., -2.))
    node.frontier_clearance = .3
    node.navigation_obstacles = FrontierCostmap()
    node.navigation_obstacles.receive(node.map, "map", node.pose_stamp_ns)
    node.navigation_obstacles.reobservation_pose = Mock(return_value=None)
    if cause == "stale_grid":
        node.goal_grid_message = message(stamp=1.)
    elif cause == "server_down":
        node.nav.server_is_ready = lambda: False
    else:
        node.goal_retry.ready = lambda *_: False
    node._send_waypoint()
    assert node.state == "GOTO" and node.retrace is None and node.goals_failed == 0


@pytest.mark.parametrize("mode", MODES)
def test_rule29_motion_refreshes_progress_and_a_real_stall_is_bounded(probe, mode):
    node, clock = probe
    prepare(node, clock, mode)
    assert dispatch(node, mode)
    for step in range(1, 8):
        clock.seconds += 1.
        node.pose = (.2 * step, 0., 0.)
        node.bt.retrace_poses = (round(clock.seconds * 1e9), node.pose, None)
        node._check_stall()
        assert node.result is None and node.goal is not None
    seq = node.goal_seq
    clock.seconds += node.stall_s + .01
    node._check_stall()
    assert node.goal is None and node.result[1] == STATUS.STATUS_ABORTED
    assert seq in node.pending_actions  # never replace a possibly live UUID
    assert not node._send_nav_goal(1., 0., 0.)
    assert node.state != "DONE"


def test_rule29_retrace_alternatives_exhaust_without_idle_or_false_done(probe):
    node, clock = probe
    prepare(node, clock, "retrace")
    node.pose = (.6, 0., 0.)
    node.breadcrumbs.record(2, node.pose, None)
    node.breadcrumbs.begin()
    node.retrace["cursor"] = 1
    node.bt.retrace_poses = (node.pose_stamp_ns, node.pose, None)
    node.goal = None
    node.follow.send_goal_async = Mock(side_effect=lambda *a, **kw: Future())
    started = clock.seconds
    for _ in range(5):
        node._follow_breadcrumbs()
        node._action_terminal(node.goal_seq, STATUS.STATUS_ABORTED)
        assert node._take_retrace_result()
        node._record_retrace_failure()
    assert node._retrace_variant() is None
    node._fail_retrace("all driven-path alternatives exhausted")
    assert clock.seconds == started and node.state == "FAILED"
    assert node.follow.send_goal_async.call_count == 5 and node.goals_reached == 0


@pytest.mark.parametrize("mode", ["GOTO", "RETURN", "retrace"])
def test_rule29_control_trace_never_stops_before_arrival_or_credits_live_uuid(probe, mode, record_property):
    node, clock = probe
    prepare(node, clock, mode)
    node.pose = node.bt.pose = (.72, 0., 0.)
    assert dispatch(node, mode)
    node.goal_handle = NS(cancel_goal_async=Mock(return_value=completed(NS(goals_canceling=[1]))))
    trace = []
    node._publish_final_twist = lambda twist: trace.append((clock.seconds, node.pose, twist))
    for step in range(80):
        clock.seconds = 10. + .05 * step
        node.pose_stamp_ns = node.navigation_recovery.scan_stamp = round(clock.seconds * 1e9)
        node._drive_final_approach()
        command = trace[-1][2]
        node.pose = (node.pose[0] + .05 * command.vx, node.pose[1], node.pose[2])
    assert node.result is None and node.pending_actions  # arrival cannot clear a live action
    outside = [v for _, pose, v in trace if math.dist(pose[:2], node.goal[:2]) > ApproachConfig().xy_tolerance_m]
    assert outside and all(v.vx > .03 for v in outside)
    assert all(v.vy == v.wz == 0. for v in outside)
    assert all(v.vx == pytest.approx(node.final_controller.maximum[0]) for v in outside)
    assert np.percentile(np.abs(np.diff([v.vx for v in outside], n=2)) / .05**2, 95) == pytest.approx(0., abs=1e-10)
    node._action_terminal(node.goal_seq, STATUS.STATUS_CANCELED)
    assert node.result[1] == STATUS.STATUS_SUCCEEDED and not node.pending_actions
    record_property("stopped_fraction_outside_arrival", 0.)
    record_property("stop_and_go_segments", 0)
    record_property("longitudinal_and_lateral_jerk_p95", "0,0 (straight host trace)")


def test_rule29_map_action_cancellation_cannot_start_odometry_control(probe):
    node, clock = probe
    prepare(node, clock, "GOTO")
    node.pose = (.75, 0., 0.)  # coincidentally near the old map goal
    node.breadcrumbs = Breadcrumbs()
    node.breadcrumbs.record(1, (5., 0., 0.), (1., 0., 0.))
    assert dispatch(node, "GOTO")
    node._begin_retrace_home("map localization lost")
    node._action_terminal(node.goal_seq, STATUS.STATUS_CANCELED)
    assert node.retrace["cursor"] is None
    node._publish_final_twist.assert_not_called()
    assert node.result[1] == STATUS.STATUS_CANCELED and node.state == "RETURN"


@pytest.mark.parametrize("mode", ["GOTO", "RETURN", "retrace"])
def test_rule29_early_nav2_success_refreshes_precision_in_the_terminal_callback(probe, mode):
    node, clock = probe
    prepare(node, clock, mode)
    node.pose = (.75, 0., 0.)
    assert dispatch(node, mode)
    node._action_terminal(node.goal_seq, STATUS.STATUS_SUCCEEDED)
    assert node._publish_final_twist.call_args.args[0].vx > 0.
    assert node.final_phase == "pose" and node.result is None
    assert node.state != "DONE" and node.goals_reached == 0
