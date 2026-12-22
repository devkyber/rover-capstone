"""Rule-29 event timelines: real policy/mission XML, only ROS transport is faked.

Set ROVER_PROBE_SOURCE to an exported base's rover_autonomy module directory
to run exactly these observations against the base. No vehicle is operated.
"""
import json
from concurrent.futures import Future
import math
import os
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace as NS
from unittest.mock import Mock
from xml.etree import ElementTree as ET

import numpy as np
import pytest
import yaml

from rover_autonomy.breadcrumbs import Breadcrumbs, InvertedReturn
from rover_autonomy.exploration_localization import ExplorationLocalization
from rover_autonomy.flip_recovery import FlipGoalWait
from rover_autonomy.frontier_costmap import FrontierCostmap
from rover_autonomy.frontier_progress import FrontierProgress
from rover_autonomy.mission_recovery import AutoResume, NavigationRecovery, same_content, snapshot
from rover_drive.controller import configured_steering_limits
from rover_core.swerve import Wheel
from test_s3_regressions import ApproachConfig, PoseController, completed, message, probe


PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = Path(os.environ.get("ROVER_PROBE_SOURCE", PACKAGE / "rover_autonomy"))


class HostTree:
    """Execute the synchronous control nodes used by mission.xml on a host."""
    def __init__(self, xml, library, conditions, actions, leaf):
        self.root = ET.parse(xml).find("BehaviorTree")[0]
        self.leaf = leaf

    def tick(self):
        def walk(node):
            if node.tag == "Sequence":
                return all(walk(child) for child in node)
            if node.tag == "Fallback":
                return any(walk(child) for child in node)
            if node.tag == "Inverter":
                return not walk(node[0])
            if node.tag == "ForceSuccess":
                walk(node[0])
                return True
            if node.tag == "IfThenElse":
                return walk(node[1 if walk(node[0]) else 2])
            if node.tag == "AlwaysSuccess":
                return True
            return self.leaf(node.tag, node.get("name", node.tag))
        return walk(self.root)


def timeline(mode="GOTO", target=(5.5, 0., 0.), start=(0., 0., 0.)):
    node, clock = probe.__wrapped__()
    policy = node._run_tree.__func__.__globals__
    setup = (SOURCE / "mission_policy.py").read_text(encoding="utf-8").split("class MissionPolicy")[0]
    setup = setup.replace("import time\n", "").replace("from action_msgs.msg import GoalStatus", "")
    exec(setup.replace("from .", "from rover_autonomy."), policy)
    policy["MissionTree"] = HostTree
    scope = node._tick.__func__.__globals__
    scope.update(np=np, NavigationRecovery=NavigationRecovery, FrontierProgress=FrontierProgress,
                 snapshot=snapshot, same_content=same_content)
    scope["FollowPath"] = NS(Goal=lambda: NS(path=NS(header=NS(), poses=[])),
                            Impl=scope["FollowPath"].Impl)
    del node._fresh_final_pose
    drive = yaml.safe_load((PACKAGE.parent / "rover_drive/config/rover.yaml").read_text(encoding="utf-8"))["drive"]["ros__parameters"]
    nav2 = yaml.safe_load((PACKAGE / "config/nav2.yaml").read_text(encoding="utf-8"))
    velocity = nav2["velocity_smoother"]["ros__parameters"]
    node.final_controller = PoseController(ApproachConfig(), velocity["min_velocity"], velocity["max_velocity"],
        velocity["deadband_velocity"], [Wheel(*row) for row in configured_steering_limits(drive)],
        drive["steer_hold_speed"], True)
    node.final_timer = NS(reset=lambda: setattr(clock, "wake", True), cancel=lambda: setattr(clock, "wake", False))
    node.stall_s, node.retreat_tree, node.frontier_tree = 40., "retreat_known_space.xml", "frontier.xml"
    footprint = nav2["collision_monitor"]["ros__parameters"]["FootprintApproach"]["points"]
    node.frontier_footprint_radius = math.hypot(max(footprint[::2]), max(footprint[1::2]))
    node.frontier_view_radius = math.hypot(*drive["footprint_half"])
    node.frontier_clearance, node.frontier_min_length = .3, .45
    node.frontier_selection, node.explore_policy = "cluster_tour", "budget_and_gain"
    node.explore_alt_viewpoints = False
    node.navigation_obstacles, node.navigation_recovery = FrontierCostmap(), NavigationRecovery()
    node.nav_cancel_client = NS(service_is_ready=lambda: True, call_async=Mock(side_effect=lambda _: Future()))
    node.follow_cancel_client = NS(service_is_ready=lambda: True, call_async=Mock(side_effect=lambda _: Future()))
    node.nav_result_client = NS(service_is_ready=lambda: True, call_async=Mock(side_effect=lambda _: Future()))
    node.follow_result_client = NS(service_is_ready=lambda: True, call_async=Mock(side_effect=lambda _: Future()))
    node.breadcrumbs, node.inverted_return, node.flip_wait = Breadcrumbs(), InvertedReturn(), FlipGoalWait()
    node.localization = ExplorationLocalization()
    node.localization.status = lambda _: ("ok", "ok")
    node.inverted_since = node.inverted_health = node.rejected_native_landing = None
    node.inverted_deadline, node.wheel_motion = 0., True
    node.auto_resume, node.battery_until, node.battery_critical, node.battery_rtb = AutoResume(), 0., False, False
    node._publish_mission_status, node._publish_status = Mock(), Mock()
    node.pose, node.odom_frame = start, "odom"
    node._lookup_pose = lambda **_: node.pose
    node._breadcrumb_poses = lambda _clock, pose, healthy: (node.pose_stamp_ns, clock.odom, pose if healthy else None)
    node._map_correction = lambda: (node.pose_stamp_ns, (0., 0., 0.))
    for key in ("frontier_component", "frontier_route_component", "frontier_live_component", "frontier_live_interior",
                "frontier_tour", "reach_map", "reach_component", "routes_map", "routes", "map"):
        setattr(node, key, None)
    node.low_soc, node.low_cell_v, node.range_per_soc, node.range_per_volt = .2, 3.55, 100., 180.
    node.blacklist_s, node.blacklist_max, node.detour_factor = 90., 2, 1.1
    node.gain_m2, node.gain_window_s, node.low_remaining_m2 = .25, 30., .5
    node.explore_progress_s, node.explore_progress_m, node.explore_reach = 25., .3, .5
    node.replan_s, node.last_replan = 8., 0.
    node.mission_tree = node._create_mission_tree(SOURCE.parent / "behavior_trees/mission.xml", None)
    node.state, node.mission, node.goal, node.started = "IDLE", None, None, None
    node.home = target if mode == "RETURN" else start
    clock.legs, clock.commands, clock.wake, clock.odom = [], [], False, start

    def sent(goal, **_):
        clock.legs.append((clock.seconds, "follow" if hasattr(goal, "path") else
                           "view" if goal.behavior_tree == node.retreat_tree else "nav", node.goal))
        return completed(NS(accepted=True, get_result_async=Future,
                            cancel_goal_async=lambda: completed(NS(goals_canceling=[1]))))
    node.nav.send_goal_async = node.follow.send_goal_async = sent
    node._publish_final_twist = lambda twist: clock.commands.append((clock.seconds, twist))

    def feed(seconds, pose=None, width=80, have_map=True):
        clock.seconds = seconds
        if pose is not None:
            node.pose = clock.odom = pose
        node.pose_stamp_ns = round(seconds * 1e9)
        node.navigation_recovery.scan(node.pose_stamp_ns)
        if not have_map:
            return
        packet = message(stamp=seconds, origin=(-2., -2.), width=width, height=80)
        node._on_costmap(packet)
        node._on_map(packet)
    clock.feed = feed
    node._run_tree("command", {"action": {"GOTO": "goto", "RETURN": "home", "EXPLORE": "explore"}[mode],
                               "x": target[0], "y": target[1], "yaw": target[2]})
    return node, clock


def start_retrace(mode="RETURN"):
    node, clock = timeline(mode, target=(0., 0., 0.), start=(.8, 0., 0.))
    node.home = (0., 0., 0.)
    for step in range(5):
        node.breadcrumbs.record(step + 1, (.2 * step, 0., 0.), (.2 * step, 0., 0.))
    clock.feed(10.)
    node._tick()
    clock.feed(10.5, (.76, 0., 0.))
    node.inverted_since = 5.
    node._tick()
    clock.feed(10.51, (.75, 0., 0.))
    before = perf_counter()
    node._action_terminal(node.goal_seq, 5)
    clock.callback_ms = 1000 * (perf_counter() - before)
    if len(clock.legs) == 1:
        clock.feed(11., (.75, 0., 0.))
        node._tick()
    assert clock.legs[-1][1] == "follow"
    return node, clock


@pytest.mark.parametrize("mode", ["GOTO", "RETURN"])
def test_rule29_terminal_to_retrace_is_under_100ms(mode, record_property):
    node, clock = start_retrace(mode)
    delay = clock.legs[-1][0] - 10.51
    record_property("dispatch_ms", round(1000 * delay, 3))
    record_property("callback_wall_ms", round(clock.callback_ms, 3))
    assert delay < .1
    assert clock.callback_ms < 100.
    assert not clock.commands  # no precision stop during the route change


@pytest.mark.parametrize("mode", ["GOTO", "RETURN"])
def test_rule29_intermediate_callback_dispatches_without_a_mission_tick(mode, record_property):
    node, clock = timeline(mode)
    clock.feed(10.)
    node._tick()
    first = node.goal
    for step in range(1, 21):
        clock.feed(10. + .5 * step, tuple(v * step / 20 for v in first), width=160)
        node._tick()
    clock.feed(20.01, first, width=160)
    before = perf_counter()
    node._action_terminal(node.goal_seq, 4)
    callback_ms = 1000 * (perf_counter() - before)
    if len(clock.legs) == 1:
        clock.feed(20.5, first, width=160)
        node._tick()
    delay = clock.legs[-1][0] - 20.01
    record_property("dispatch_ms", round(1000 * delay, 3))
    record_property("callback_wall_ms", round(callback_ms, 3))
    assert len(clock.legs) >= 2 and delay < .1
    assert callback_ms < 100.
    assert not clock.commands


def test_rule29_transient_blockage_reobserves_while_moving(record_property):
    node, clock = timeline("EXPLORE", start=(1.05, 2.05, 0.))
    grid = np.zeros((50, 65), np.int8)
    grid[:, 35:] = -1
    grid[[0, -1], :35] = grid[:, :1] = 100

    def update(seconds, blocked):
        clock.feed(seconds, have_map=False)
        slam = message(stamp=seconds, origin=(0., 0.), resolution=.1, width=65, height=50)
        slam.data = grid.ravel().tolist()
        node._on_map(slam)
        costs = message(stamp=seconds, origin=(0., 0.), resolution=.1, width=65, height=50)
        if blocked:
            costs.data[20::65] = [100] * 50
        node._on_costmap(costs)
        node._tick()
    update(10., False)
    target = node.goal
    update(10.5, False)
    update(11., True)
    clock.seconds = 11.01
    for seq in list(node.pending_actions):
        if seq != node.goal_seq:
            node._action_terminal(seq, 5)
    moving = len(clock.legs) > 1 and clock.legs[-1][1] == "view"
    update(11.5, True)
    update(12., False)
    assert node.state == "EXPLORE"
    record_property("after_vacancy", node.state)
    record_property("moving_reobservation", moving)
    assert moving, (clock.legs, node.detail, node.mission)
    assert not clock.commands and not node.blacklist and not node.frontier_visits
    stage = node.goal
    clock.feed(15., stage)
    node._action_terminal(node.goal_seq, 4)
    assert node.state == "EXPLORE" and node.goals_reached == 0 and node.goal != stage
    assert node.last_target == target[:2]


@pytest.mark.parametrize("map_pose", [None, (100., 100., 0.)])
def test_rule29_frozen_followpath_is_bounded_without_map_localization(map_pose, record_property):
    node, clock = start_retrace()
    started = clock.legs[-1][0]
    for step in range(1, 102):
        clock.feed(started + .5 * step)
        node.pose = map_pose
        node._tick()
        if node.state == "FAILED":
            break
    record_property("frozen_bound_s", round(clock.seconds - started, 3))
    assert node.state == "FAILED" and clock.seconds - started <= 50.5
    assert len(clock.legs) == 2  # an unresolved UUID is never replaced
    assert node.pending_actions and node.goals_reached == 0


@pytest.mark.parametrize("paused", [False, True])
def test_rule29_restart_preserves_home_trail_retries_and_uuid_ownership(paused, record_property):
    node, clock = start_retrace()
    node.retrace["alternatives"].failed(clock.odom)
    node.retrace["failures"] = 1
    if paused:
        node.state, node.paused_from = "PAUSED", "RETURN"
        node.auto_resume.paused("operator", clock.seconds)
    node.launch_id, node.checkpoint_path, node.saved, node.saved_at = "S3g", "unused", None, 0.
    node.paused_from = "RETURN" if paused else None
    node.blacklist = []
    scope = node._checkpoint.__func__.__globals__
    saved = []
    scope["save_checkpoint"] = lambda path, record: saved.append(json.loads(json.dumps(record)))
    node._checkpoint()
    other, other_clock = timeline()
    other_clock.feed(clock.seconds, clock.odom)
    other._restore(saved[-1])
    record_property("restart_state", other.state)
    record_property("trail_restored", bool(other.breadcrumbs.points))
    assert other.home == node.home and other.state == "PAUSED" and other.retrace is not None
    assert other.breadcrumbs.snapshot() == node.breadcrumbs.snapshot()
    assert other.retrace["alternatives"].snapshot() == node.retrace["alternatives"].snapshot()
    assert other.pending_actions == node.pending_actions
    assert other.auto_resume.cause == ("operator" if paused else "drive")
    other.state = "RETURN"
    other._tick()
    assert not other_clock.legs  # old FollowPath may still be executing
    old = next(iter(other.pending_actions))
    other.action_queries[old]["future"].set_result(NS(status=0))
    other._tick()
    assert not other.pending_actions or other.goal_seq not in node.pending_actions
    # The old UNKNOWN was drained before the fresh FollowPath dispatch.
    assert other_clock.legs[-1][1] == "follow" and other.retrace["cursor"] >= 0


def test_rule29_retrace_dispatch_outage_is_bounded(record_property):
    node, clock = start_retrace()
    old = node.goal_seq
    node.follow.server_is_ready = lambda: False
    node._action_terminal(old, 6)
    started = clock.seconds
    for step in range(1, 85):
        clock.feed(started + .5 * step)
        node._tick()
        if node.state == "FAILED":
            break
    record_property("dispatch_outage_bound_s", clock.seconds - started)
    assert node.state == "FAILED" and clock.seconds - started <= node.stall_s + .5


@pytest.mark.parametrize("mode", ["GOTO", "RETURN", "EXPLORE"])
def test_rule29_restart_retains_the_driven_trail_before_retrace_starts(mode, record_property):
    node, clock = timeline(mode, target=(0., 0., 0.))
    for step in range(1, 6):
        node.breadcrumbs.record(step, (.1 * (step - 1), 0., 0.), (.1 * (step - 1), 0., 0.))
    clock.feed(10., (.4, 0., 0.))
    node.launch_id, node.checkpoint_path, node.saved, node.saved_at = "S3g", "unused", None, 0.
    node.paused_from, node.blacklist = None, []
    records = []
    node._checkpoint.__func__.__globals__["save_checkpoint"] = lambda path, record: records.append(json.loads(json.dumps(record)))
    node._checkpoint()
    other, other_clock = timeline()
    other_clock.feed(10., (.4, 0., 0.))
    other._restore(records[0])
    record_property("home_retained", other.home == node.home)
    record_property("trail_retained", bool(other.breadcrumbs.points))
    assert other.home == node.home and other.state == "PAUSED" and other.paused_from == mode
    assert other.breadcrumbs.points == node.breadcrumbs.points and other.breadcrumbs.tail == node.breadcrumbs.tail
    other.state = mode
    other._begin_retrace_home("restart probe")
    other._tick()
    assert other_clock.legs[-1][1] == "follow" and other.goal == (0., 0., 0.)


def test_rule29_explore_reobservation_exhaustion_is_bounded_without_cooldown_idle(probe):
    node, clock = probe
    node.state, node.mission, node.goal = "EXPLORE", {}, None
    node.map, node.retreat_tree = object(), "retreat.xml"
    node.frontier_clearance = .3
    node.navigation_obstacles = NS(reobservation_pose=Mock(side_effect=[(.5, 0., 0.), (0., .5, 0.), (-.5, 0., 0.)]))
    node._send = Mock(return_value=True)
    node._finish_exploration = Mock()
    node.last_target = (2., 0.)
    for _ in range(4):
        node._wait_for_frontier(clock.seconds, np.zeros((30, 30)), .1, (0., 0.), [NS(x=2., y=0.)], None)
    assert node._send.call_count == 3 and node.navigation_obstacles.reobservation_pose.call_count == 3
    node._finish_exploration.assert_called_once()


def test_rule29_breadcrumb_checkpoint_rejects_gaps_and_preserves_uncommitted_tail():
    trail = Breadcrumbs()
    trail.record(1, (0., 0., 0.), (8., 9., 1.))
    trail.record(2, (.2, 0., .1), None)
    restored = Breadcrumbs()
    record = json.loads(json.dumps(trail.snapshot()))
    assert restored.restore(record) and restored.points == trail.points and restored.tail == trail.tail
    for invalid in ({"points": [[1, [0., 0., 0.], None], [2, [2., 0., 0.], None]], "tail": []},
                    {"points": [[1, [float("nan"), 0., 0.], None]], "tail": []},
                    {"points": [], "tail": [[1, [0., 0., 0.], None]]}):
        assert not restored.restore(invalid)
        assert restored.snapshot() == record


@pytest.mark.parametrize("state", ["DONE", "FAILED"])
def test_rule29_restart_does_not_revive_a_terminal_retrace(state):
    node, clock = start_retrace()
    record = snapshot("S3g", state, None, None, None, node.home, False, 0, 0, [], None, clock.seconds)
    record.update(breadcrumb_return=True, breadcrumbs=node.breadcrumbs.snapshot(),
                  retrace={"resume": None, "failures": 5, "alternatives": {}})
    other, _ = timeline()
    other._restore(record)
    assert other.state == state and not other.pending_actions


@pytest.mark.parametrize("mode", ["GOTO", "RETURN", "retrace"])
def test_rule29_continuous_trace_through_real_tree_callbacks(mode, record_property):
    if mode == "retrace":
        node, clock = start_retrace()
        x, destination = .275, 0.
    else:
        node, clock = timeline(mode, target=(1., 0., 0.))
        clock.feed(10.)
        node._tick()
        x, destination = .725, 1.
    clock.feed(clock.seconds + .1, (x, 0., 0.))
    node._tick()  # both versions see the near-goal pose before terminal delivery
    start = clock.seconds
    trace = []
    for step in range(1, 101):
        clock.feed(start + .05 * step, (x, 0., 0.))
        if clock.wake:
            node._run_tree("precision")
        if step == 4:
            node._action_terminal(node.goal_seq, 5)
        if step % 10 == 0:
            node._tick()
        if node.state == "DONE":
            break
        if clock.commands:
            twist = clock.commands[-1][1]
            if abs(x - destination) > ApproachConfig().xy_tolerance_m:
                trace.append((twist.vx, twist.vy, twist.wz))
            x += twist.vx * .05
    record_property("precision_stream", bool(trace))
    record_property("trace_end_state", node.state)
    assert node.state == "DONE" and trace
    speeds = np.linalg.norm(np.asarray(trace)[:, :2], axis=1)
    jerk = np.percentile(np.abs(np.diff(trace, n=2, axis=0)) / .05**2, 95, axis=0)
    record_property("stopped_fraction", float(np.mean(speeds < .03)))
    record_property("stop_go_segments", 0 if min(speeds) > .03 else 1)
    record_property("jerk_p95", jerk.tolist())
    record_property("yaw_peak", max(abs(row[2]) for row in trace))
    assert min(speeds) > .03 and np.max(jerk) < 1e-9 and all(row[2] == 0. for row in trace)
