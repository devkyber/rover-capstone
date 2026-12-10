import json
import math
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
from rover_autonomy.mission_node import MissionNode


def manager():
    node = SimpleNamespace(state="GOTO", home=None, battery_rtb=False, battery=None,
                           battery_until=-math.inf, battery_timeout=1.5, low_cell_v=3.55, low_soc=0.2,
                           drive_ready=True, actions=[])
    node._can_start = lambda: node.drive_ready
    node._cancel_goal = lambda: None
    node.event = lambda _message: None
    node.decide = lambda action, reason, **data: node.actions.append((action, reason, data))
    node._go_home = lambda reason, **kw: MissionNode._go_home(node, reason, **kw)
    return node


def feed(node, battery, **fields):
    MissionNode._on_battery(node, SimpleNamespace(data=json.dumps({"battery": battery, **fields})))


def test_only_an_accepted_return_latches_and_logs_the_low_reading():
    node = manager()
    feed(node, {"cell_v": 3.4}, age_ms=20, status="ok")
    MissionNode._check_battery(node)
    assert not node.battery_rtb and not node.actions
    node.home = (0.2, -0.1, 0.0)
    node.drive_ready = False
    MissionNode._check_battery(node)
    assert not node.battery_rtb
    node.drive_ready = True
    MissionNode._check_battery(node)
    MissionNode._check_battery(node)
    assert node.state == "RETURN" and node.battery_rtb and len(node.actions) == 1
    assert node.actions[0][2]["inputs"]["battery"]["cell_v"] == 3.4


def test_stale_lost_and_malformed_readings_do_not_trigger_a_return():
    node = manager()
    node.home = (0., 0., 0.)
    for b, fields in [({"cell_v": 3.1}, {"age_ms": 1800}), ({"soc": 0.1}, {"status": "lost"}),
                      ({"cell_v": "0", "soc": None}, {}), ({"cell_v": False, "soc": -1}, {})]:
        feed(node, b, **fields)
        MissionNode._check_battery(node)
        assert not node.battery_rtb
    feed(node, {"soc": 0.12})
    node.battery_until = -math.inf
    MissionNode._check_battery(node)
    assert not node.battery_rtb
    feed(node, {"soc": 0.12})
    MissionNode._check_battery(node)
    assert node.battery_rtb and "12%" in node.actions[0][1]


def explorer(goal, pose):
    node = SimpleNamespace(goal=goal, pose=pose, explore_reach=0.5, explore_progress_m=0.3,
                           explore_progress_s=25.0, goal_best=(math.inf, 0.0), reached=[],
                           goal_seq=1, result=None, events=[], actions=[])

    def cancel():
        node.goal_seq += 1
        node.goal = None
    node._cancel_goal = cancel
    node.event = node.events.append
    node.decide = lambda action, reason, **data: node.actions.append((action, reason))
    return node


def test_explore_frontier_within_reach_counts_as_reached_and_is_skipped(monkeypatch):
    import rover_autonomy.mission_node as mn
    monkeypatch.setattr(mn.time, "monotonic", lambda: 100.0)
    node = explorer((1.0, 0.0, 0.0), (0.6, 0.0, 0.0))
    MissionNode._check_explore_goal(node)
    assert node.goal is None and node.result == (2, mn.GoalStatus.STATUS_SUCCEEDED)
    assert node.reached and node.reached[0][:2] == [1.0, 0.0]


def test_explore_goal_dropped_when_rover_gets_no_closer(monkeypatch):
    import rover_autonomy.mission_node as mn
    clock = [100.0]
    monkeypatch.setattr(mn.time, "monotonic", lambda: clock[0])
    node = explorer((5.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    MissionNode._check_explore_goal(node)               # best distance 5.0 at t=100
    node.pose = (0.1, 2.0, 0.0)                          # wandered sideways: no closer
    clock[0] = 120.0
    MissionNode._check_explore_goal(node)
    assert node.goal is not None
    clock[0] = 126.0
    MissionNode._check_explore_goal(node)
    assert node.goal is None and node.result == (2, mn.GoalStatus.STATUS_ABORTED)
    assert node.actions == [("recover", "no progress to frontier")]
