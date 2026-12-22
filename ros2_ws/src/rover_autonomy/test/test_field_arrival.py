"""Arrival and lane ranking for the field mission manager."""
from types import SimpleNamespace as NS
import math

import numpy as np
import pytest

from rover_autonomy.frontier import obstructed_leg


def test_sparse_guard_requires_live_path_and_consistent_history():
    p, goal = (0.,0.,0.), (2.,0.,None)
    path = (1.,[(0.,0.),(.5,0.),(2.,0.)])
    pts = np.array([[.6,.06]])
    samples = [(.65,pts),(.75,pts),(.85,pts)]
    def test(s=samples, q=path):
        return obstructed_leg(p,goal,q,s,1.,1.,.30)
    assert test() == pytest.approx((.8,0.))
    assert test(samples[1:]) is None
    assert test([(.65,pts+.2),*samples[1:]]) is None
    assert test([(t,pts+[0,.25]) for t,_ in samples]) is None
    assert test([(t-.4,pts) for t,_ in samples]) is None
    assert test(q=(0.,path[1])) is None
    assert test(q=(1.,[(0.,0.),(0.,.5),(2.,0.)])) is None
    assert test(q=(1.,[(0.,0.),(.5,0.),(2.,1.)])) is None


def sample_home():
    return NS(state="RETURN", active_explore=True, _home_sample=None,
              home_radius=.08, home=(0.,0.,0.), goal=(0.,0.,0.), _pose_stamp=1.,
              estop=False, goal_handle=object(), result=None, _bypass=None,
              mission=dict(points=[(0.,0.,0.)], index=0), battery_rtb=False,
              get_parameter=lambda _:NS(value=False), goal_seq=3, goals_reached=0,
              get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(1.1e9))),
              event=lambda *_: None, decide=lambda *a,**kw:None)


def test_home_arrival_cancels_once_on_distinct_fixes():
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    n = sample_home()
    calls = []
    n._cancel_goal = lambda:calls.append(n.goal_seq)
    check = MissionNode._position_home
    p = (.065,0.,3.066)
    assert not check(n,p) and not check(n,p)
    n._pose_stamp = 1.5
    n.get_clock = lambda:NS(now=lambda:NS(nanoseconds=int(1.6e9)))
    assert check(n,p)
    assert n.state == "DONE" and n.goals_reached == 1 and calls == [3]
    assert not check(n,p)


@pytest.mark.parametrize("change", [dict(state="GOTO"), dict(state="PAUSED"), dict(estop=True),
    dict(battery_rtb=True), dict(_bypass=(1,2)), dict(goal=(1.,0.,0.)), dict(goal_seq=4),
    dict(_pose_stamp=.2), dict(mission=dict(via=True)), dict(result=(3,6)),
    dict(get_parameter=lambda _:NS(value=True))])
def test_home_requires_final_return_with_valid_pose(change):
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    n = sample_home()
    n._home_sample = (3,.5)
    vars(n).update(change)
    assert not MissionNode._position_home(n,(.05,0.,math.pi))
    assert n.goals_reached == 0


def test_home_lost_fix_and_radius_reset():
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    n = sample_home()
    for p in [None,(.081,0.,0.),(np.nan,0.,0.)]:
        n._home_sample = (3,.5)
        assert not MissionNode._position_home(n,p) and n._home_sample is None


@pytest.mark.parametrize("state",["GOTO","RETURN","EXPLORE"])
def test_failed_side_can_retry_same_side_at_different_angle(state):
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    pose=(1.5,2.,0.)
    original = (4.,2.,.4)
    n=NS(active_explore=True, state=state, goal=(2.2,2.,0.), goal_handle=object(),
         result=None, map=np.zeros((100,100),np.int8), _origin_block=None,
         _recovery_until=-1., grade_until=-1., battery_rtb=False, mission={},
         _last_exit=-10., _bypass=(original,15.), _aborts=[], _no_exit=(pose[:2],1.,2.),
         pose=pose, _depth_samples=[], _plan=None, frontier_clearance=.3, _failed_legs=[],
         _sides=[], decide=lambda *a,**kw:None,
         get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(2e9))))
    n._grid=lambda:(n.map,.05,(0.,0.))
    sent=[]
    def send(*goal):
        n.goal=goal
        sent.append(goal)
        return True
    n._send=send
    check=MissionNode._try_local_exit
    n._recovery_until=2.5
    assert not check(n,2.)
    n._recovery_until=-1.
    n.map[:]=-1
    assert not check(n,2.)
    n.map[:]=0
    assert check(n,2.) and n._bypass[0]==original
    assert abs(n.goal[2]) > .44 and len(sent)==1
    n._no_exit=(pose[:2],1.,2.)
    assert not check(n,2.5)
