import json
import math
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
from rover_autonomy.mission_node import MissionNode
from rover_autonomy.mission_recovery import GoalRetry
from rover_autonomy.frontier_progress import FrontierProgress


def manager():
    node = SimpleNamespace(state="GOTO", home=None, retrace=None, battery_rtb=False, battery=None,
                           battery_until=-math.inf, battery_timeout=1.5, low_cell_v=3.55, low_soc=0.2,
                           drive_ready=True, actions=[], goal_retry=GoalRetry())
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
    node = SimpleNamespace(goal=goal, pose=pose, mission={}, explore_reach=0.5, explore_progress_m=0.3,
                         explore_progress_s=25.0, nav_plan=None, active_alternate=None, frontier_selection="legacy",
                           frontier_progress=FrontierProgress(1, time.monotonic()), reached=[],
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
    assert node.goal is None and node.result[:2] == (2, mn.GoalStatus.STATUS_SUCCEEDED)
    assert node.reached and node.reached[0][:2] == [1.0, 0.0]


def test_tour_viewpoint_waits_for_navigator_terminal_heading_and_still_times_out(monkeypatch):
    import rover_autonomy.mission_node as mn
    clock = [100.]
    monkeypatch.setattr(mn.time, "monotonic", lambda: clock[0])
    node = explorer((1., 0., 1.5), (.95, 0., 0.))
    node.frontier_selection = "cluster_tour"
    MissionNode._check_explore_goal(node)
    assert node.goal is not None and not node.reached
    clock[0] += 26.
    MissionNode._check_explore_goal(node)
    assert node.result[:2] == (2, mn.GoalStatus.STATUS_ABORTED)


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
    assert node.goal is None and node.result[:2] == (2, mn.GoalStatus.STATUS_ABORTED)
    assert node.actions == [("recover", "no progress to frontier")]


def test_alternate_inside_reach_waits_for_nav_heading_but_still_expires(monkeypatch):
    import rover_autonomy.mission_node as mn
    clock = [100.]
    monkeypatch.setattr(mn.time, "monotonic", lambda: clock[0])
    node = explorer((1., 0., 0.), (.8, 0., 2.))
    node.active_alternate = (1., 0.)
    MissionNode._check_explore_goal(node)
    assert node.goal is not None
    clock[0] += 26.
    MissionNode._check_explore_goal(node)
    assert node.result[:2] == (2, mn.GoalStatus.STATUS_ABORTED)


def test_budget_filters_goal_and_returns_early_with_field_style_voltage():
    import numpy as np
    from rover_autonomy.explore_budget import BudgetDefaults, TravelledReturn
    from rover_autonomy.frontier import Frontier

    node = manager()
    cfg = BudgetDefaults()
    node.state = "EXPLORE"
    node.range_per_soc, node.range_per_volt = cfg.metres_per_soc, cfg.metres_per_volt
    node.detour_factor, node.route_grace = cfg.detour_factor, cfg.route_grace_s
    node.return_trail = TravelledReturn()
    node.routes_map, node.map, node.nav_plan = None, object(), None
    node._routes_for = lambda *args: MissionNode._routes_for(node, *args)
    node._defer_frontier = lambda reason: MissionNode._defer_frontier(node, reason)
    node.active_alternate = None
    node.frontier_clearance, node.goal = .3, None
    node.frontier_footprint_radius = .445
    node.home, node.pose = (.55, .55, 0.), (1.55, .55, 0.)
    g = np.zeros((20, 120), dtype=np.int8)
    near, far = Frontier(2.55, .55, 5, .5, 1.), Frontier(9.55, .55, 5, .5, 8.)
    node.battery, node.battery_until = {"cell_v": 3.60}, 3.
    result = MissionNode._budget_frontiers(node, [far, near], g, .1, (0., 0.), 1.)
    assert result == [near] and node.state == "EXPLORE"
    assert node.return_budget["source"] == "loaded_cell_v"
    node.battery["cell_v"] = 3.552
    assert not MissionNode._budget_frontiers(node, [near], g, .1, (0., 0.), 1.5)
    assert node.state == "RETURN" and node.battery_rtb
    assert node.actions[-1][2]["inputs"]["home_path_m"] == pytest.approx(1.)
    node.state, node.battery_rtb = "EXPLORE", False
    assert MissionNode._budget_frontiers(node, [far, near], g, .1, (0., 0.), 5.) == [far, near]
    assert node.state == "EXPLORE"
    # A previously accepted goal can move outside the SLAM map while all
    # candidate frontiers are temporarily suppressed.
    node.goal, node.battery_until = (20., 20., 0.), 30.
    node.battery = {"soc": .9}
    node._cancel_goal = lambda: setattr(node, "goal", None)
    assert MissionNode._budget_frontiers(node, [], g, .1, (0., 0.), 10.) is None
    assert node.state == "EXPLORE"
    MissionNode._budget_frontiers(node, [], g, .1, (0., 0.), 10. + cfg.route_grace_s)
    assert node.state == "EXPLORE" and node.goal is None
    assert node.actions[-1][:2] == ("replan", "active frontier route can no longer be priced")

    node.map, node.return_trail, node.battery_until = object(), TravelledReturn(), 60.
    unobserved = np.full_like(g, -1)
    assert MissionNode._budget_frontiers(node, [], unobserved, .1, (0., 0.), 20.) is None
    assert node.state == "EXPLORE"
    MissionNode._budget_frontiers(node, [], unobserved, .1, (0., 0.), 20. + cfg.route_grace_s)
    assert node.state == "RETURN" and "no mapped return route" in node.detail


def test_plan_is_bound_to_active_explore_goal_and_its_send_time():
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    from rclpy.time import Time

    node = SimpleNamespace(state="EXPLORE", goal=(2., 0., 0.), map_frame="map",
                           get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=12.)),
                           goal_stamp_ns=11_000_000_000, nav_plan=None, goal_handle=None, goal_seq=4,
                           pending_goal_ids={}, goal_retry=GoalRetry(), mission=None, retrace=None,
                           final_controller=None)
    path = Path()
    path.header.frame_id = "map"
    a, b = PoseStamped(), PoseStamped()
    b.pose.position.x = 2.
    path.poses = [a, b]
    path.header.stamp = Time(seconds=10.9).to_msg()
    MissionNode._on_plan(node, path)
    assert node.nav_plan is None
    path.header.stamp = Time(seconds=11.5).to_msg()
    MissionNode._on_plan(node, path)
    assert node.nav_plan.length_m == pytest.approx(2.)
    path.header.frame_id = "odom"
    MissionNode._on_plan(node, path)
    assert node.nav_plan is None
    path.header.frame_id = "map"
    MissionNode._on_plan(node, path)
    MissionNode._cancel_goal(node)
    MissionNode._on_plan(node, path)
    assert node.nav_plan is None


def test_finish_reports_current_unreached_frontiers_on_the_return_decision():
    import numpy as np
    from rover_autonomy.frontier import Frontier

    node = manager()
    node.home = (0., 0., 0.)
    node.blacklist_max = 2
    grid = np.zeros((10, 10), np.int8)
    remaining = [Frontier(.5, .5, 5, .5, .7)]
    MissionNode._finish_exploration(node, grid, .1, (0., 0.), remaining)
    go = node.actions[-1]
    assert node.state == "RETURN" and "no eligible approach" in go[1]
    assert go[2]["inputs"]["unreachable"] == 1 and go[2]["inputs"]["visible_unknown_m2"] > 0.
    MissionNode._finish_exploration(node, grid, .1, (0., 0.), [])
    assert node.actions[-1][1] == "return home: exploration complete"
    assert node.actions[-1][2]["inputs"]["unreachable"] == 0
