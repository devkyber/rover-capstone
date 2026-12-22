from array import array
import json
import math
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from rover_autonomy.explore_budget import ReturnRoutes, TravelledReturn
from rover_autonomy.frontier_costmap import FrontierCostmap


def message(data, stamp=1, origin=(0.,0.), frame="map"):
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=stamp,nanosec=0)),
                           info=SimpleNamespace(height=data.shape[0], width=data.shape[1], resolution=.1,
                               origin=SimpleNamespace(position=SimpleNamespace(x=origin[0],y=origin[1]),
                                                      orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))),
                           data=array("b",data.astype(np.int8).tobytes()))


def tick_with_healthy_localization(node):
    from std_msgs.msg import String

    stamp = node.get_clock().now().nanoseconds * 1e-9
    node._on_localization(String(data=json.dumps({
        "stamp_s": stamp, "state": "ok", "observed_state": "ok",
    })))
    node._tick()
    assert node.localization_state == "ok"


def test_only_positive_aligned_fresh_costs_change_geometry():
    grid = np.zeros((50,70), np.int8)
    slam = message(grid)
    costs = np.full_like(grid, -1)
    costs[:,35] = 100
    snapshot = FrontierCostmap()
    def geometry(t):
        return snapshot.update(slam, grid, .1, (0,0), .3, .44, int(t*1e9))
    snapshot.receive(message(costs), "map", 10**9)
    live = geometry(1.)
    assert live.eligible((1.,2.), [(5.,2.), (1.5,2.), (3.25,2.)]) == [False,True,False]
    assert not np.any(grid)                     # SLAM coverage and gain did not change
    routes = live.routes
    snapshot.receive(message(costs,2), "map", 2*10**9)
    assert geometry(2.).routes is routes
    slam = message(grid, 2)
    assert geometry(2.).routes is routes
    assert geometry(4.6) is None
    snapshot.receive(message(costs,5,origin=(.1,0)), "map", 5*10**9)
    assert geometry(5.) is None
    costs[:,35] = 99
    snapshot.receive(message(costs,6), "map", 6*10**9)
    live = geometry(6.)
    assert live.eligible((1.,2.), [(5.,2.), (3.55,2.)]) == [True,False]
    routes, interior = live.routes, live.interior
    costs[:,35] = -1
    costs[:,36] = 99
    snapshot.receive(message(costs,7), "map", 7*10**9)
    assert geometry(7.).routes is routes   # shifting inflation changes only the staging mask
    assert live.interior is not interior
    assert live.eligible((1.,2.), [(3.55,2.), (3.65,2.)]) == [True,False]
    costs[:,36] = -1
    snapshot.receive(message(costs,8), "map", 8*10**9)
    snapshot.receive(message(np.full_like(costs,100),5), "map", 6*10**9)
    snapshot.receive(message(np.full_like(costs,100),7,frame="odom"), "map", 7*10**9)
    assert geometry(8.) is None


@pytest.mark.parametrize("blocked_cost", [99, 100])
def test_point_retry_reobserves_a_blocked_lab_door_from_reachable_floor(blocked_cost):
    grid = np.zeros((90, 120), np.int8)
    grid[:35, 50] = grid[46:, 50] = 100
    costs = grid.copy()
    costs[35:46, 52] = blocked_cost
    slam = message(grid)
    live = FrontierCostmap()
    live.receive(message(costs), "map", 10**9)
    pose, goal, radius = (4.85, 3.8, 0.), (8.5, 5., math.pi / 2), .44

    def next_view(tried=()):
        return live.reobservation_pose(slam, grid, .1, (0., 0.), .3, radius, 10**9, pose, goal, tried)

    view = next_view()
    assert view is not None and view[0] < 5.2
    assert radius <= math.dist(pose[:2], view[:2]) <= 3 * radius
    assert view[2] == pytest.approx(math.atan2(goal[1] - view[1], goal[0] - view[0]))
    second = next_view([view])
    assert second is not None and math.dist(view[:2], second[:2]) >= radius
    assert np.array_equal(grid, np.asarray(slam.data).reshape(grid.shape))


@pytest.mark.parametrize("evidence", ["stale", "misaligned", "unknown"])
def test_point_retry_requires_fresh_aligned_observed_floor(evidence):
    grid = np.zeros((40, 40), np.int8)
    costs = grid.copy()
    if evidence == "unknown":
        costs[:] = -1
        costs[18:23, 18:23] = 0  # observed under the rover, too small to reobserve
    origin = (.1, 0.) if evidence == "misaligned" else (0., 0.)
    now = 4 * 10**9 if evidence == "stale" else 10**9
    live = FrontierCostmap()
    live.receive(message(costs, origin=origin), "map", 10**9)
    assert live.reobservation_pose(message(grid), grid, .1, (0., 0.), .3, .44,
                                   now, (2., 2., 0.), (3.5, 2., 0.), []) is None


def test_mapped_detour_is_priced_for_both_legs_of_battery_budget():
    grid = np.zeros((65,110), np.int8)
    cost = grid.copy()
    cost[:46,50] = 100
    live = FrontierCostmap()
    live.receive(message(cost), "map", 10**9)
    live.update(message(grid), grid, .1, (0,0), .3, .44, 10**9)
    start, goal = (2.05,1.05), (8.05,1.05)
    base = ReturnRoutes(grid,.1,(0,0),.3)
    assert 2*base.distances(start,[goal],"start")[0] == pytest.approx(12.)
    assert live.eligible(start,[goal],start,16.) == [False]
    assert live.eligible(start,[goal],start,35.) == [True]


def test_live_obstacle_blocks_a_connector_through_the_slam_blind_patch():
    grid = np.zeros((50, 50), np.int8)
    grid[17:24, 17:24] = -1
    costs = np.full_like(grid, -1)
    pose = (2.05, 2.05)
    assert ReturnRoutes(grid, .1, (0, 0), .3, blind_radius=.44).stood_cell(pose) is not None
    costs[20, 20] = 100
    live = FrontierCostmap()
    live.receive(message(costs), "map", 10**9)
    live.update(message(grid), grid, .1, (0,0), .3, .44, 10**9)
    assert live.routes.stood_cell(pose) is None
    assert not live.eligible(pose, [(3., 3.)])[0]


def test_narrow_viewpoint_uses_straight_envelope_while_home_keeps_swept_radius():
    grid = np.zeros((30, 70), np.int8)
    grid[:7, :] = grid[22:, :] = -1  # 0.75 m of observed corridor
    cost = np.full_like(grid, -1)
    cost[7, 55] = 100
    slam = message(grid)
    slam.info.resolution = .05
    live_grid = message(cost)
    live_grid.info.resolution = .05
    live = FrontierCostmap()
    live.receive(live_grid, "map", 10**9)
    pose, target = (.525, .725), (1.525, .725)
    swept, straight = math.hypot(.32, .30), math.hypot(.255, .270)
    assert live.update(slam, grid, .05, (0,0), .3, swept, 10**9)
    assert live.eligible(pose, [target]) == [False]
    assert live.update(slam, grid, .05, (0,0), .3, swept, 10**9, view_radius=straight)
    assert live.eligible(pose, [target]) == [True]
    assert live.radius == live.routes.blind_reach == swept
    assert not live._home_clear((2.775, .825))


def test_finite_costmap_home_detour_reserves_charge_before_another_dispatch():
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    grid = np.zeros((65,110), np.int8)
    cost = grid.copy()
    cost[:46,50] = 100
    live = FrontierCostmap()
    live.receive(message(cost), "map", 10**9)
    live.update(message(grid),grid,.1,(0,0),.3,.44,10**9)
    base = ReturnRoutes(grid,.1,(0,0),.3)
    decisions = []
    node = SimpleNamespace(battery={"soc":.3},battery_until=math.inf,low_soc=.2,low_cell_v=3.55,
                           range_per_soc=100.,range_per_volt=180.,home=(2.05,1.05,0.),pose=(8.05,1.05,0.),
                           goal=None,nav_plan=None,detour_factor=1.1,return_trail=TravelledReturn(),
                           _routes_for=lambda *args:base,
                           _go_home=lambda reason,inputs: decisions.append((reason,inputs)) or True)
    MissionNode._budget_frontiers(node,[],grid,.1,(0,0),1.,live)
    assert node.battery_rtb and len(decisions)==1 and "costmap home path" in decisions[0][0]
    assert node.return_budget["home_path_m"] == pytest.approx(6.)
    assert node.return_budget["live_home_path_m"] > 12.


@pytest.mark.parametrize("obstruction", ["wall", "unaffordable_detour"])
def test_transient_costmap_exhaustion_reobserves_without_waiting_or_blacklisting(obstruction):
    rclpy = pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    from rclpy.time import Time
    from std_msgs.msg import String
    from rclpy.task import Future
    from action_msgs.msg import GoalStatus
    from nav_msgs.msg import OccupancyGrid

    grid = np.zeros((50,65),np.int8)
    grid[:,35:] = -1
    grid[[0,-1],:35] = grid[:,:1] = 100
    costs = np.zeros_like(grid)
    costs[:,20] = 100
    def packet(data,t):
        m = OccupancyGrid()
        m.header.frame_id,m.header.stamp.sec = "map",int(t)
        m.info.height,m.info.width = data.shape
        m.info.resolution,m.info.origin.orientation.w = .1,1.
        m.data = array("b",data.tobytes())
        return m
    rclpy.init(args=[])
    node = MissionNode()
    node.retreat_tree = "retreat_known_space.xml"
    now = [10.]
    clock = SimpleNamespace(now=lambda: Time(seconds=now[0]))

    try:
        node.pose = node.home = (1.05,2.05,0.)
        node.state, node.mission = "EXPLORE", {}
        node.drive_until = math.inf
        node._lookup_pose = lambda: node.pose
        node.decide = lambda *_args, **_kwargs: None
        node._on_map(packet(grid,10))
        with (patch("rover_autonomy.mission_node.time", SimpleNamespace(monotonic=lambda:now[0])),
              patch("rover_autonomy.mission_policy.time", SimpleNamespace(monotonic=lambda:now[0])),
              patch.object(node,"get_clock",return_value=clock), patch.object(node.nav,"server_is_ready",return_value=True),
              patch.object(node.nav,"send_goal_async",side_effect=lambda *_args, **_kwargs: Future())):
            node._on_costmap(packet(np.zeros_like(grid), 10))
            tick_with_healthy_localization(node)
            assert node.goal and node.goal[0] > 2.
            old, sent = node.goal, node.goal_seq
            aborted = Future()
            aborted.set_result(SimpleNamespace(status=GoalStatus.STATUS_ABORTED))
            if obstruction == "wall":
                # Release the action through its real terminal callback.
                node._finished(aborted, sent)
            else:
                # A connected route can still exceed the outbound/return
                # budget. Reprice the active goal against the new detour.
                detour = costs.copy()
                if old[1] < 2.5:
                    detour[37:49,20] = 0
                else:
                    detour[7:21,20] = 0
                base = ReturnRoutes(grid,.1,(0,0),node.frontier_clearance)
                current = ReturnRoutes(np.where(detour==100,100,grid),.1,(0,0),node.frontier_clearance)
                before,after = [r.distances(node.pose[:2],[old[:2]],"r")[0] for r in (base,current)]
                assert math.isfinite(after) and before < after
                available = (before+after)*node.detour_factor
                node._on_battery(String(data=json.dumps({"battery":{"soc":node.low_soc+available/node.range_per_soc}})))
                costs = detour
            now[0] += 1
            node._on_costmap(packet(costs,now[0]))
            tick_with_healthy_localization(node)
            assert node.state == "EXPLORE"
            assert not node.blacklist and not node.frontier_visits and node.goals_failed == 0
            if obstruction == "unaffordable_detour":
                assert sent in node.pending_actions
                node._finished(aborted, sent)
            tick_with_healthy_localization(node)
            assert node.goal is not None and node.goal != old
            assert node.mission["frontier_reobservation"]["active"]
            assert node.nav.send_goal_async.call_args.args[0].behavior_tree == node.retreat_tree

            # Vacancy while moving must keep this mission exploring.
            now[0] += 1
            node._on_costmap(packet(np.zeros_like(grid),now[0]))
            tick_with_healthy_localization(node)
            assert node.state == "EXPLORE" and node.goal is not None
            node._finished(aborted, node.goal_seq)
            tick_with_healthy_localization(node)
            assert node.state == "EXPLORE" and node.goal and node.goal[0] > 2.
    finally:
        node.nav.destroy()
        node.destroy_node()
        rclpy.shutdown()


def test_a_new_obstacle_at_home_removes_the_home_wall_allowance():
    # Review round 3: home beside a wall keeps its allowance, but a newly
    # observed obstacle inside the home footprint must not be budgeted away.
    grid = np.zeros((40,60), np.int8)
    grid[:,0] = 100
    home = (.15, 2.0, 0.)
    clear = np.full_like(grid, -1)
    live = FrontierCostmap()
    live.receive(message(np.where(np.arange(60)[None,:] == 50, 100, clear)), "map", 10**9)
    live.update(message(grid), grid, .1, (0,0), .3, .44, 10**9)
    assert live._home_clear(home)
    blocked = clear.copy()
    blocked[20,3] = 100                          # 0.2 m from home, inside the footprint
    blocked[:,50] = 100
    live.receive(message(blocked,2), "map", 2*10**9)
    live.update(message(grid), grid, .1, (0,0), .3, .44, 2*10**9)
    assert not live._home_clear(home)


@pytest.mark.parametrize("exhausted", ["no candidates", "no tour"])
def test_frontier_selection_waits_for_in_flight_goal_before_finishing(exhausted, monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    from action_msgs.msg import GoalStatus
    from rclpy.task import Future
    from rclpy.time import Time
    import rover_autonomy.mission_node as mission
    import rover_autonomy.mission_policy as policy

    grid = np.zeros((50, 65), np.int8)
    grid[:, 35:] = -1
    now = [10.]
    rclpy.init(args=[])
    node = mission.MissionNode()
    try:
        node.state, node.mission = "EXPLORE", {}
        node.drive_until = math.inf
        node._lookup_pose = lambda: node.pose
        node.pose = node.home = (1.05, 2.05, 0.)
        node.decide = lambda *_args, **_kwargs: None
        node._on_map(message(grid))
        node.goal_grid_message = message(grid, 10)
        with (patch.object(mission, "time", SimpleNamespace(monotonic=lambda: now[0])),
              patch.object(policy, "time", SimpleNamespace(monotonic=lambda: now[0])),
              patch.object(node, "get_clock", return_value=SimpleNamespace(now=lambda: Time(seconds=now[0]))),
              patch.object(node.nav, "server_is_ready", return_value=True),
              patch.object(node.nav, "send_goal_async", side_effect=lambda *_args, **_kwargs: Future()),
              patch.object(node, "_finish_exploration") as finish):
            tick_with_healthy_localization(node)
            goal = node.goal
            assert goal is not None
            if exhausted == "no candidates":
                node._on_map(message(np.zeros_like(grid), 11))
            else:
                monkeypatch.setattr(policy.ClusterTour, "choose", lambda *_args: None)
            now[0] += node.replan_s
            for _ in range(8):
                now[0] += .5
                tick_with_healthy_localization(node)
                assert node.goal == goal and node.no_frontier_ticks == 0
            finish.assert_not_called()

            seq = node.goal_seq
            node._cancel_goal()
            now[0] += .5
            tick_with_healthy_localization(node)
            assert seq in node.pending_actions
            finish.assert_not_called()

            # Cancellation requests do not release action ownership. The
            # terminal callback must resume selection without another tick.
            terminal = Future()
            terminal.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
            node._finished(terminal, seq)
            assert seq not in node.pending_actions
            finish.assert_called_once()
    finally:
        node.nav.destroy()
        node.destroy_node()
        rclpy.shutdown()
