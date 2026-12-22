from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("rclpy")
from rover_autonomy.mission_node import GoalStatus, MissionNode
from rover_autonomy.return_trail import ReturnTrail

OK, FAIL = GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED


def manager(state):
    grid = np.zeros((40, 50), np.int8)
    node = SimpleNamespace(state=state, mission=dict(index=0, points=[[0., 0., 0.]]),
                           goals_reached=0, goals_failed=0, goal=None, battery_rtb=False,
                           home=(0., 0., 0.), pose=(4., 0., 0.), map=grid, sent=[], status=None,
                           retry_home_via_trail=True, trail=ReturnTrail(), decisions=[])
    node.event = lambda msg: None
    node.decide = lambda action, reason, **kw: node.decisions.append(reason)
    node._grid = lambda: (grid, .1, (0., 0.))

    def send(*point):
        node.goal = point
        node.sent.append(point)
        return True

    def take():
        result, node.status = node.status, None
        if result is not None:
            node.goal = None
        return result

    node._send, node._take_result = send, take
    for i in range(9):
        node.trail.observe((.5*i, 0.), .5*i)
    return node


@pytest.mark.parametrize("via_status", [OK, FAIL])
@pytest.mark.parametrize("final_status", [OK, FAIL])
def test_one_intermediate_never_counts_as_home(via_status, final_status):
    n = manager("RETURN")
    for result in (None, FAIL, FAIL, FAIL, None, via_status):
        n.status = result
        MissionNode._run_points(n)
    assert n.sent == [n.home]*3 + [(3., 0., None), n.home]
    assert n.state == "RETURN" and n.goals_reached == 0
    n.status = final_status
    MissionNode._run_points(n)
    assert n.state == ("DONE" if final_status == OK else "FAILED")
    assert len(n.sent) == 5


@pytest.mark.parametrize("case", ["battery", "disabled", "no_map", "goto"])
def test_no_extra_legs_for_unrelated_failures(case):
    n = manager("GOTO" if case == "goto" else "RETURN")
    n.battery_rtb = case == "battery"
    n.retry_home_via_trail = case != "disabled"
    if case == "no_map":
        n.map = None
    for result in (None, FAIL, FAIL, FAIL):
        n.status = result
        MissionNode._run_points(n)
    assert n.state == "FAILED" and len(n.sent) == 3


def opening():
    n = manager("EXPLORE")
    n.map[:, 25:] = -1
    n.pose = (0., 0., 0.)
    n.blacklist, n.reached = [], []
    n.blacklist_max, n.blacklist_s = 2, 90.
    n.frontier_clearance, n.frontier_min_length = .3, .45
    n.explore_reach, n.frontier_gain, n.replan_s = .5, 1., 8.
    n.retry_opening, n.alternate_active = True, False
    n._blacklist = lambda xy: MissionNode._blacklist(n, xy)
    return n


def test_one_alternative_then_original_retry_timer():
    n = opening()
    for result in (None, FAIL, None, FAIL, None):
        n.status = result
        MissionNode._run_explore(n)
    assert len(n.sent) == 2 and n.sent[0] != n.sent[1]
    assert n.decisions == ["frontier", "alternate frontier"]
    assert "retrying" in n.detail


def test_wedged_alternative_expires_and_new_opening_can_be_selected():
    n = opening()
    MissionNode._run_explore(n)
    n.status = FAIL
    MissionNode._run_explore(n)
    assert n.alternate_active and n.goal
    n.goal_best, n.explore_progress_m, n.explore_progress_s = (1., -100.), .1, 8.
    n.goal_handle, n.goal_seq, n.result = None, 2, None
    n._cancel_goal = lambda: MissionNode._cancel_goal(n)
    n._take_result = lambda: MissionNode._take_result(n)
    MissionNode._check_explore_goal(n)
    MissionNode._run_explore(n)
    assert n.goal is None and len(n.sent) == 2
    # A new opening on another side can be used during the original cooldown.
    n.map[:3, :12] = -1
    MissionNode._run_explore(n)
    assert n.goal and not n.alternate_active and len(n.sent) == 3
    assert n.decisions[-2:] == ["no progress to frontier", "frontier"]


def test_retry_disabled_preserves_original_wait():
    n = opening()
    n.retry_opening = False
    MissionNode._run_explore(n)
    n.status = FAIL
    MissionNode._run_explore(n)
    assert len(n.sent) == 1 and n.goal is None and "retrying" in n.detail


def test_active_explore_retries_a_different_opening_in_same_tick(monkeypatch):
    import rover_autonomy.mission_node as mn
    monkeypatch.setattr(mn.time, "monotonic", lambda: 100.)
    n = opening()
    n.active_explore = True
    # Narrow openings with a single admissible cluster centre each.
    n.map[:] = 0
    n.map[4:10, -1] = -1
    n.map[27:33, -1] = -1
    MissionNode._run_explore(n)
    n.status = FAIL
    MissionNode._run_explore(n)
    n.status = FAIL
    MissionNode._run_explore(n)
    assert len(n.sent) == 3 and n.sent[0] != n.sent[1] and n.sent[2] == n.sent[0]
    n.status = FAIL
    MissionNode._run_explore(n)
    assert n.sent[3] == n.sent[1]
    n.status = FAIL
    MissionNode._run_explore(n)
    assert not n.goal and all(b[3] == 2 for b in n.blacklist)


def test_active_single_opening_retries_once_after_one_map_period(monkeypatch):
    import rover_autonomy.mission_node as mn
    clock = [10.]
    monkeypatch.setattr(mn.time, "monotonic", lambda: clock[0])
    n = opening()
    n.active_explore = True
    n.map[:] = 0
    n.map[4:10, -1] = -1
    MissionNode._run_explore(n)
    n.status = FAIL
    MissionNode._run_explore(n)
    assert not n.goal and "retrying in 2 s" in n.detail
    clock[0] += 2.
    MissionNode._run_explore(n)
    assert n.sent[1] == n.sent[0]


def test_stationary_switch_preserves_turn_and_sideways_progress(monkeypatch):
    import rover_autonomy.mission_node as mn
    clock = [10.]
    monkeypatch.setattr(mn.time, "monotonic", lambda: clock[0])
    n = opening()
    n.active_explore = True
    n.goal, n.goal_seq, n.goal_handle = (2., 0., 0.), 1, None
    n._cancel_goal = lambda: MissionNode._cancel_goal(n)
    n.goal_best, n.explore_progress_m, n.explore_progress_s = (2., 10.), .3, 25.
    n.explore_motion = (10., n.pose)
    for p in [(0., 0., .2), (0., .07, .2)]:
        clock[0] += 7.
        n.pose = p
        MissionNode._check_explore_goal(n)
        assert n.goal
    clock[0] += 9.
    MissionNode._check_explore_goal(n)
    assert n.goal is None and n.result == (2, FAIL)


def test_cancel_during_return_does_not_dispatch_another_leg():
    n = manager("RETURN")
    for status in (None, FAIL, FAIL, FAIL, None):
        n.status = status
        MissionNode._run_points(n)
    assert n.mission["via"]
    n.goal_handle, n.goal_seq, n.result = None, 4, None
    n._cancel_goal = lambda: MissionNode._cancel_goal(n)
    MissionNode._on_command(n, SimpleNamespace(data='{"action":"cancel"}'))
    MissionNode._finished(n, SimpleNamespace(), 4)
    assert n.goal is None and n.mission is None and n.state == "IDLE"
    assert n.result is None


@pytest.mark.parametrize("state", ["EXPLORE", "GOTO", "RETURN"])
@pytest.mark.parametrize("outcome", [OK, FAIL])
def test_side_approach_is_not_destination(state, outcome):
    n = opening()
    n.state, n.active_explore = state, True
    n.map[:] = 0
    n.pose = (1., 2., 0.)
    n.goal = original = (4., 2., .7)
    if state == "RETURN":
        n.home, n.battery_rtb, n.mission = original, False, {"points": [original], "index": 0}
    n.goal_handle, n.result = object(), None
    n._sides, n._bypass, n._recovery_until = [], None, -1.
    n.explore_motion = n._translation = (0., n.pose)
    n.map[17:24, 20:23] = 100
    assert not MissionNode._route_around(n, 1.9)
    assert MissionNode._route_around(n, 2.5)
    assert n.goal != original and abs(n.goal[1]-2.) >= .15
    assert MissionNode._route_around(n, 3.) and len(n.sent) == 1
    n.status, n.result = outcome, (1, outcome)
    first = n.goal
    assert MissionNode._route_around(n, 4.)
    if outcome == FAIL:
        assert n._bypass[0] == original and (first[1]-2.)*(n.goal[1]-2.) < 0.
        n.status, n.result = FAIL, (2, FAIL)
        assert MissionNode._route_around(n, 6.)
    assert n.goal == original and n._bypass is None and len(n.sent) == (3 if outcome == FAIL else 2)
    assert not n.blacklist and not n.goals_reached and not n.goals_failed


def test_no_side_goal_for_unknown_or_blocked_region():
    from rover_autonomy.frontier import side_approach
    for value in (-1, 100):
        g = np.full((80, 80), value)
        g[39:42, 39:42] = 0
        assert side_approach(g, .05, (0., 0.), (2., 2., 0.), (3., 2.), .3) is None


@pytest.mark.parametrize("state", ["EXPLORE", "GOTO"])
def test_moving_side_goal_survives_seven_seconds_but_idle_one_expires(state):
    n = opening()
    n.state, n.active_explore, n._recovery_until = state, True, -1.
    n.goal, n.pose = (1., 0., 0.), (0., 0., 0.)
    original = (3., 2., .5)
    n._bypass, n._bypass_motion = (original, 15.), (0., 1., 0.)
    n.explore_motion = n._translation = (0., n.pose)
    n.result = None
    for t in range(1, 10):
        n.pose = (.06*t, 0., 0.)
        assert MissionNode._route_around(n, t) and not n.sent
    assert MissionNode._route_around(n, 11.)
    assert n.sent == [original] and n.last_replan == 11.
    assert not n.goals_failed and not n.goals_reached


@pytest.mark.parametrize("status", [GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_UNKNOWN])
def test_non_start_never_blacklists_frontier(status):
    n = opening()
    n.active_explore = True
    MissionNode._run_explore(n)
    n.status = status
    MissionNode._run_explore(n)
    assert not n.blacklist and n.goals_failed == 0 and n.goal is None
    MissionNode._run_explore(n)
    assert n.sent[1] == n.sent[0]


def test_wait_for_old_nav_result_before_new_dispatch(monkeypatch):
    import rover_autonomy.mission_node as mn
    monkeypatch.setattr(mn.time, "monotonic", lambda: 100.)
    n = opening()
    cancels = []
    n.goal_seq, n.goal_handle = 4, SimpleNamespace(cancel_goal_async=lambda: cancels.append(True))
    n._nav_result = SimpleNamespace(done=lambda: False)
    MissionNode._cancel_goal(n)
    assert cancels and not MissionNode._send(n, 2., 2., None)
    assert n.goal is None and n.goal_seq == 5
    n._nav_result.done = lambda: True
    n.nav = SimpleNamespace(server_is_ready=lambda: False)
    assert not MissionNode._send(n, 2., 2., None) and n._draining is None


def test_stationary_hold_is_not_an_unreachable_frontier(monkeypatch):
    import rover_autonomy.mission_node as mn
    monkeypatch.setattr(mn.time, "monotonic", lambda: 14.)
    n = opening()
    n.active_explore, n._short_holds = True, []
    n.goal, n.goal_seq, n.goal_handle = (2., 0., 0.), 1, None
    n._cancel_goal = lambda: MissionNode._cancel_goal(n)
    n.explore_motion = (10., n.pose)
    MissionNode._check_explore_goal(n)
    assert n.goal is None and n.result is None and not n.blacklist
    assert n._short_holds == [(2., 0., 14.)]


def test_close_start_can_depart_but_not_approach_and_retry_is_distinct():
    from rover_autonomy.frontier import side_approach
    grid = np.zeros((100, 100), np.int8)
    grid[45, 50] = 100
    args = (grid, .05, (0., 0.), (2.525, 2.525, 0.), (4., 2.525), .30)
    xy, sign = side_approach(*args)
    assert sign == 1 and xy[1] > 2.525
    assert side_approach(*args, tried=[1]) is None
    other, sign = side_approach(*args, avoid=[xy])
    assert sign == 1 and np.linalg.norm(np.subtract(xy, other)) >= .3


@pytest.mark.parametrize("state", ["EXPLORE", "GOTO"])
def test_turning_in_place_is_not_travel(state):
    n = opening()
    n.state, n.active_explore = state, True
    n.map[:] = 0
    n.pose, n.goal = (1., 2., 1.2), (4., 2., 0.)
    n.goal_handle, n.result = object(), None
    n._sides, n._bypass, n._recovery_until = [], None, -1.
    n._translation = (0., (1., 2., 0.))
    n.explore_motion = (3.5, (1., 2., .9))
    assert MissionNode._route_around(n, 4.) and n._bypass is not None


@pytest.mark.parametrize("action", ["explore", "goto"])
def test_first_tick_after_command_with_map_and_pose(action):
    # Exercise the actual constructor and timer order, without ROS motion
    # publishers, a live Nav2 action server, or the vehicle domain.
    import rclpy
    import json
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import String
    if rclpy.ok():
        pytest.skip("requires an isolated ROS context")
    rclpy.init(args=["first_tick", "--ros-args", "-p", "active_explore:=true"], domain_id=177)
    try:
        n = MissionNode()
        try:
            m = OccupancyGrid()
            m.info.width, m.info.height, m.info.resolution = 50, 40, .1
            m.data = ([0]*35+[-1]*15)*40
            n._on_map(m)
            n.drive_until = float("inf")
            n._lookup_pose = lambda: (1., 1., 0.)
            requests = []
            n.nav = SimpleNamespace(server_is_ready=lambda: True,
                                    send_goal_async=lambda g: SimpleNamespace(
                                        add_done_callback=lambda cb: requests.append(g)))
            n._tick()
            n._on_command(String(data=json.dumps(dict(action=action, x=3., y=2.))))
            n._tick()
            n._tick()
            assert n.state == action.upper() and n.goal and len(requests) == 1
            assert not n.blacklist and n._bypass is None
        finally:
            n.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize("state", ["GOTO","EXPLORE","RETURN"])
def test_blocked_start_does_not_spend_destinations(monkeypatch,state):
    n = manager(state)
    n.active_explore = True
    n._origin_block = n._bypass = None
    n._recovery_until = -1.
    n.goal = (5.,1.,0.)
    n.result = None
    n.blacklist = []
    n._pause_motion = lambda reason: setattr(n,"state","PAUSED")
    original = n.goal
    for t in range(18):
        monkeypatch.setattr("rover_autonomy.mission_node.time.monotonic",lambda: float(t))
        MissionNode._on_escape(n,SimpleNamespace(data="blocked start, no free direction"))
        if t==4:
            n.result = (1,FAIL)
            n.status = FAIL
        assert MissionNode._recover_origin(n,float(t))
        n.result = None
        if n.state == "PAUSED":
            break
    assert n.state == "PAUSED" and n.sent == [original]
    assert not n.blacklist and not n.goals_failed


def test_recovered_origin_keeps_current_target():
    n = manager("EXPLORE")
    n._origin_block = ((3.8,0.),1.,(8.,1.,0.),2.)
    n._recovery_until = -1.
    n.goal = (8.,1.,0.)
    n.result = None
    assert not MissionNode._recover_origin(n,3.)
    assert n.goal and n._origin_block is None and not n.sent


def test_field_return_uses_checked_trail_after_first_failure():
    n=manager("RETURN")
    n.active_explore=True
    n.status=FAIL
    MissionNode._run_points(n)
    MissionNode._run_points(n)
    assert n.sent == [(3.,0.,None)]
    n.status=OK
    MissionNode._run_points(n)
    assert n.sent[-1]==n.home and n.state=="RETURN" and n.goals_reached==0


def test_stalled_intermediate_tries_opposite_side_before_original():
    n=opening()
    n.state,n.active_explore="EXPLORE",True
    n.map[:]=0
    n.pose=(1.,2.,0.)
    n.goal=original=(4.,2.,.7)
    n.goal_handle,n.result=object(),None
    n._sides,n._bypass,n._recovery_until=[],None,-1.
    n.explore_motion=n._translation=(0.,n.pose)
    n.map[17:24,20:23]=100
    assert MissionNode._route_around(n,2.5)
    first=n.goal
    assert MissionNode._route_around(n,5.)
    assert n.goal!=original and (n.goal[1]-2.)*(first[1]-2.)<0
    assert n._bypass[0]==original


def test_stalled_explore_switches_despite_side_waypoint_preemptions():
    from rover_autonomy.frontier import ExploreProgress
    n = opening()
    n.map[:] = 0
    n.map[:, 43:] = n.map[:, :4] = -1
    n.pose = (2., 2., 0.)
    original = (.45, 2.05, 0.)
    n.goal = original
    n._bypass = None
    n._origin_block = None
    n.active_explore = True
    n._short_holds = []
    n._recovery_until = -1.
    n.result = None
    n.goal_handle = object()
    n.explore_progress = ExploreProgress()
    for i in range(14):
        if i == 9:
            n._bypass = original, 20.
            n.goal = (1.9, 2.6, None)
        assert not MissionNode._change_branch(n, i*.5)
    assert MissionNode._change_branch(n, 7.)
    assert n.goal[0] > 4 and n._bypass is None
    assert n.explore_progress.held == [(31., original[:2])]
    assert not MissionNode._change_branch(n, 7.5)
    n.state = "GOTO"
    assert not MissionNode._change_branch(n, 20.)


def test_moving_slide_keeps_existing_goal_when_centroid_shifts(monkeypatch):
    n = opening()
    n.active_explore = True
    n.goal = (2.4, 1.9, 0.)
    n._recovery_until = 104.
    monkeypatch.setattr("rover_autonomy.mission_node.time.monotonic", lambda: 101.)
    MissionNode._run_explore(n)
    assert n.goal == (2.4, 1.9, 0.) and not n.sent


def test_fresh_or_closing_waypoint_survives_old_stall_history():
    n = opening()
    n.goal = (1., 0., None)
    n.goal_handle = object()
    n.active_explore = True
    n.result = None
    n.explore_progress = SimpleNamespace(observe=lambda t, pose: True)
    n._bypass = ((2., 0., None), 17.)
    n._recovery_until = 0.
    n._bypass_motion = (0., 1., 9.)
    assert not MissionNode._change_branch(n, 10.)
    n.pose = (.1, 0., 0.)
    assert not MissionNode._change_branch(n, 12.)


@pytest.mark.parametrize("state", ["EXPLORE", "GOTO"])
def test_choose_clear_side_before_stopping_and_preserve_final_goal(state):
    n = opening()
    n.state, n.active_explore = state, True
    n.map[:] = 0
    n.map[21:28, 14:18] = 100
    n.pose = (1., 2., 0.)
    n.goal = original = (4., 2., .7)
    n.goal_handle, n.result = object(), None
    n._sides, n._bypass, n._recovery_until = [], None, -1.
    n.explore_motion = n._translation = (0., (.9, 2., 0.))
    assert MissionNode._route_around(n, .5)
    assert n.goal[1] < 1.8 and n.goal[2] < 0 and n._bypass[0] == original
    assert n.decisions == ["early side approach"]
    n.pose = n.goal
    assert MissionNode._route_around(n, 1.)
    assert n.goal == original and not n.blacklist and not n.goals_reached


def test_persistent_no_exit_is_local_and_does_not_rotate_frontiers(monkeypatch):
    n = opening()
    n.active_explore, n.goal = True, (4., 2., 0.)
    n._bypass = n._origin_block = None
    for t in range(5):
        monkeypatch.setattr("rover_autonomy.mission_node.time.monotonic", lambda: float(t))
        MissionNode._on_escape(n, SimpleNamespace(data="wedged, no free direction"))
        if t < 3:
            assert n._origin_block is None
    assert n._origin_block[2] == n.goal
    assert not MissionNode._change_branch(n, 5.)
    assert not n.blacklist and not n.sent


def test_recover_decision_for_deferred_frontier_preserves_dispatch_yaw():
    from builtin_interfaces.msg import Time
    from rover_autonomy.mission_node import goal_yaw
    n = opening()
    n.map_frame, n.active_explore = "map", True
    n.pose, n.goal = (1., 2., 0.), (.5, 2., 0.)
    target = (1., 3., None)
    n._origin_block, n._bypass = None, (target, 10.)
    n.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
    sent = []
    n.pub_decision = SimpleNamespace(publish=sent.append)
    n.decide = lambda *args, **kw: MissionNode.decide(n, *args, **kw)
    MissionNode._on_escape(n, SimpleNamespace(data="blocked start: local footprint occupied"))
    assert n._origin_block[2] == target and n._bypass[0][2] is None
    q = sent[0].goal.pose.orientation
    assert q.z == pytest.approx(2**-.5) and q.w == pytest.approx(2**-.5)
    assert goal_yaw((1., 2., -.3), None) == -.3
    assert goal_yaw(target, None) == 0.


def test_repeated_home_keeps_current_bypass_and_cancel_still_works():
    n = manager("RETURN")
    n.goal, n._bypass = (1., .4, .5), (n.home, 15.)
    n._go_home = lambda *_: pytest.fail("HOME restarted an active navigation action")
    for _ in range(15):
        MissionNode._on_command(n, SimpleNamespace(data='{"action":"home"}'))
    assert n.goal == (1., .4, .5) and n._bypass == (n.home, 15.)
    n._cancel_goal = lambda: None
    MissionNode._on_command(n, SimpleNamespace(data='{"action":"cancel"}'))
    assert n.state == "IDLE" and n.goal is None


@pytest.mark.parametrize("case", ["final", "battery", "via"])
def test_return_does_not_divert_precision_or_reserved_legs(case):
    n = manager("RETURN")
    n.active_explore, n._bypass = True, None
    n.battery_rtb = case == "battery"
    n.mission["via"] = case == "via"
    if case == "final":
        n.pose = (.4, 0., 0.)
    assert not MissionNode._route_around(n, 10.)
    assert not n.sent
