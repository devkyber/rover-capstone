import math
from types import SimpleNamespace as NS
import math
import numpy as np
import pytest

from rover_autonomy.frontier import ExploreProgress, open_exit
from rover_autonomy.planning_map import edge_cells


def test_edge_reprojection_after_map_resize():
    info = NS(origin=NS(position=NS(x=-1.,y=-2.)),resolution=.1,width=40,height=60)
    points = np.array([[.55,.05],[.55,.05],[2.,-7.]])
    assert edge_cells(points, (0.,0.,math.pi/2), info) == (25*40+9,)
    info.origin.position.x = 0.
    assert not edge_cells(points, (0.,0.,math.pi/2), info)


def test_approach_survives_centroid_merge_only_during_progress():
    w = ExploreProgress()
    g = np.zeros((80,80), np.int8)
    goal = (-1.95, -1.05)
    w.dispatch(0., (3.,0.), goal)
    for i in range(24,42):
        assert w.committed(i, (3.-i*.11,0.), goal,g,.1,(-4.,-4.))
    assert not w.committed(45, (3.-41*.11,0.), goal,g,.1,(-4.,-4.))
    g[29,20] = 100
    assert not w.committed(46, goal, goal,g,.1,(-4.,-4.))


def test_returning_to_same_area_after_many_goals_tries_a_clear_exit():
    w = ExploreProgress()
    for i in range(33):
        pose = (2.+.28*math.sin(i*.4), 2., 0.)
        if i%6==0:
            w.dispatch(i*.5, pose, (1.+i*.2, 2.))
        found = w.observe(i*.5,pose)
    assert found and w.churning
    g = np.zeros((80,80),np.int8)
    g[:,50:] = 100
    g[51:,:] = -1
    args = g,.05,(0.,0.),(2.,2.,0.),(4.,2.),.3
    a = open_exit(*args, [])
    assert a[0] < 2.2 and a[1] < 2.55
    b = open_exit(*args, [(36.,a)])
    assert math.dist(a,b)>.65
    g[:] = -1
    assert open_exit(*args, []) is None


def test_carry_invalidates_home_and_active_goal_until_new_mapping_session():
    pytest.importorskip('rclpy')
    from rover_autonomy.mission_node import MissionNode
    n = NS(pose_invalid=False, state='EXPLORE', home=(1.,2.,0.), goal=(2.,3.,0.),
           event=lambda *a: None, decide=lambda *a: None)
    n._cancel_goal = lambda: setattr(n,'goal',None)
    MissionNode._invalidate(n,NS(data=True))
    assert n.home is n.goal is None and n.state=='FAILED'
    assert not MissionNode._can_start(n)


def test_grade_preserves_direction_only_for_connected_frontiers():
    from rover_autonomy.frontier import Frontier, choose_exploration
    g = np.zeros((80,80),np.int8)
    a,b = Frontier(2.,4.,10,1.,2.), Frontier(4.,2.,10,1.,2.)
    args = [a,b], g,.1,(0.,0.),(2.,2.,0.), [(1.,2.),(2.,2.)]
    assert choose_exploration(*args) == b
    assert choose_exploration(*args,grade_heading=math.pi/2) == a
    g[30,:] = 100
    assert choose_exploration(*args,grade_heading=math.pi/2) == b


def test_doorway_leg_centres_crossing_for_both_destinations_and_rejects_closed_wall():
    from rover_autonomy.frontier import passage_leg
    g = np.zeros((100,100),np.int8)
    g[40,:40] = 100
    g[40,57:] = 100
    p = (2.25,1.5,1.)
    for goal in ((2.5,3.7),(3.15,3.9)):
        leg = passage_leg(g,.05,(0.,0.),p,goal,.3)
        assert leg and leg[1] > 2.3 and abs(leg[0]-2.45)<.35
    g[40,40:57] = 100
    assert passage_leg(g,.05,(0.,0.),p,(2.5,3.7),.3) is None
    g[40,40:57] = -1
    assert passage_leg(g,.05,(0.,0.),p,(2.5,3.7),.3) is None


@pytest.mark.parametrize("state",["EXPLORE","GOTO","RETURN"])
def test_active_passage_survives_alignment_and_restores_final_target(state):
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    g = np.zeros((100,100),np.int8)
    g[40,:40] = 100
    g[40,57:] = 100
    pose = (2.25,1.5,1.)
    final = (2.5,3.7,None)
    n = NS(active_explore=True,state=state,map=g,pose=pose,goal=final,goal_handle=object(),
           _passages=[],_sides=[],result=None,_bypass=None,_translation=(0.,pose),
           explore_motion=(0.,pose),_recovery_until=-1.,frontier_clearance=.3,
           _grid=lambda:(g,.05,(0.,0.)),_take_result=lambda:None,decide=lambda *a,**k:None)
    def send(*args):
        n.goal=args
        n._translation=(1.5,pose)
        return True
    n._send=send
    n.battery_rtb, n.mission, n.home = False, {"points":[final]}, final
    assert MissionNode._route_around(n,1.5) and n._bypass[0]==final
    crossing=n.goal
    n.pose=(*pose[:2],1.35)
    assert MissionNode._route_around(n,3.6) and n.goal==crossing
    n.pose=crossing
    assert MissionNode._route_around(n,5.) and n.goal==final and n._bypass is None


@pytest.mark.parametrize("state", ["EXPLORE","RETURN","GOTO"])
def test_closing_crossing_outlives_nominal_budget_only_while_progressing(state):
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    final = (4.59,1.25,None)
    leg = (1.91,.16,-.3)
    pose = (1.64,.24,-.43)
    sent = []
    n = NS(active_explore=True,state=state,map=object(),pose=pose,goal=leg,goal_handle=object(),
           _passages=[(16.4,leg[:2])],_sides=[],result=None,_bypass=(final,31.4),
           _translation=(30.,(1.51,.26,-.4)),_recovery_until=-1.,
           _bypass_motion=(-.43,.34,31.),_send=lambda *g:sent.append(g) or True,
           _take_result=lambda:None)
    assert MissionNode._route_around(n,31.9)
    assert n._bypass == (final,34.4) and not sent and not n._failed_legs
    n.pose=(1.78,.19,-.3)
    assert MissionNode._route_around(n,32.9)
    assert sent==[final] and n._bypass is None and not n._failed_legs


@pytest.mark.parametrize("time,best", [(31.9,.28), (41.5,.50)])
def test_rotation_or_hard_deadline_cannot_renew_passage(time,best):
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    final, leg = (0.,0.,None), (1.91,.16,-.3)
    sent = []
    n = NS(active_explore=True,state="RETURN",map=object(),pose=(1.64,.24,-.43),
           goal=leg,goal_handle=object(),_passages=[(16.4,leg[:2])],_sides=[],
           result=None,_bypass=(final,31.4),_translation=(30.,(1.64,.24,1.)),
           _recovery_until=-1.,_bypass_motion=(1.,best,31.),
           _send=lambda *g:sent.append(g) or True,_take_result=lambda:None)
    assert MissionNode._route_around(n,time)
    assert sent==[final] and n._bypass is None and n._failed_legs


def test_early_alternate_does_not_turn_behind_rover(monkeypatch):
    pytest.importorskip("rclpy")
    from rover_autonomy import mission_node as mm
    final, leg = (7.24,-1.58,None), (2.50,.43,.3)
    pose=(1.79,.17,-.28)
    sent=[]
    n=NS(state="EXPLORE",active_explore=True,map=object(),pose=pose,goal=leg,
         _sides=[(33.4,pose[:2],1,final[:2],leg[:2])],_passages=[],result=None,
         _bypass=(final,48.4),_translation=(33.4,pose),_recovery_until=-1.,
         _bypass_motion=(-.28,.77,34.),_grid=lambda:(None,.05,(0.,0.)),frontier_clearance=.3,
         _send=lambda *g:sent.append(g) or True,_take_result=lambda:None)
    monkeypatch.setattr(mm,"side_approach",lambda *a,**k:((1.55,-.14),-1))
    assert mm.MissionNode._route_around(n,36.4)
    assert sent==[final] and n._bypass is None


@pytest.mark.parametrize("width", [13, 15, 17, 19])
def test_open_gap_anticipation_and_runout(width):
    from rover_autonomy.frontier import passage_plan
    g = np.zeros((100,100), np.int8)
    g[40, :40] = 100
    g[40, 40+width:] = 100
    x = (40+width/2)*.05
    p = (x, .625, math.pi/2)
    def plan(y=4.):
        return passage_plan(g, .05, (0.,0.), p, (x,y), .3)
    clear = plan()
    assert clear.aligned and clear.leg[:2] == pytest.approx((x, 2.855))
    assert clear.handoff == .4
    # An actual destination close to the exit must not be overshot.
    assert plan(2.7).handoff == .17
    g[54:,:] = -1
    assert plan().handoff == .17 and plan().leg[1] < 2.7
    g[54:,:] = 100
    blocked = plan()
    assert blocked is None or blocked.handoff == .17
    g[40,:] = 100
    assert plan() is None


@pytest.mark.parametrize("state", ["EXPLORE","GOTO","RETURN"])
def test_passage_skips_aligned_goal_and_hands_off_before_stop(state):
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    g = np.zeros((100,100),np.int8)
    g[40,39] = g[40,57] = 100
    pose, final = (2.425,1.5,math.pi/2), (2.425,3.7,.35)
    n = NS(active_explore=True,state=state,map=g,pose=pose,goal=final,goal_handle=object(),
           _passages=[],_sides=[],result=None,_bypass=None,_translation=(0.,pose),
           explore_motion=(0.,(2.425,1.4,math.pi/2)),_recovery_until=-1.,frontier_clearance=.3,
           _grid=lambda:(g,.05,(0.,0.)),decide=lambda *a,**k:None,
           battery_rtb=False,mission={"points":[final]},home=final)
    sends = []
    def send(*args):
        n.goal=args
        sends.append(args)
        return True
    n._send = send
    assert not MissionNode._route_around(n,.5) and not sends
    # The same alignment while stuck must still allow a passage attempt.
    assert MissionNode._route_around(n,1.) and n._bypass[0] == final
    crossing = n.goal
    n.pose = (crossing[0], crossing[1]-.48, math.pi/2)
    assert MissionNode._route_around(n,2.) and n.goal == crossing
    n.pose = (crossing[0], crossing[1]-.39, math.pi/2)
    assert MissionNode._route_around(n,2.5) and n.goal == final
    assert n._bypass is None and n.state == state and sends == [crossing,final]
