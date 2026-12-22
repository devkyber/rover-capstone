"""Regressions for a low obstacle at departure and competing detours."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from rover_autonomy.frontier import (approach_grid, following_detour, repeated_approach,
                                     side_approach)


def test_depth_support_is_local_temporary_and_does_not_expand():
    g = np.zeros((100, 100), np.int8)
    g[40, 40] = 100
    base = g, .05, (-1., -1.)
    points = np.array([[.52, .01], [.57, .01], [.87, .01], [.87, .01], [-2., 2.]])
    live = [(1., points), (1.1, points)]
    grid, _, _ = approach_grid(base, live, 1.3)
    assert np.count_nonzero(grid) == 3 and np.count_nonzero(g) == 1
    assert grid[20,30] == grid[20,31] == grid[40,40] == 100
    for samples in (live[:1], live[::-1], [(1., points+1), live[1]]):
        assert approach_grid(base, samples, 1.3)[0] is g
    assert approach_grid(base, live, 1.6)[0] is g


@pytest.mark.parametrize("sign", [-1, 1])
def test_low_corner_changes_approach_before_stopping(sign):
    g = np.zeros((100, 100), np.int8)
    base = g, .05, (-1., -1.)
    p, target = (0.,0.,0.), (3.,0.,0.)
    points = np.array([[.71, .09*sign],[.71,.14*sign]])
    updated = approach_grid(base, [(1.,points),(1.1,points)], 1.25)
    assert not side_approach(*base, p, target, .3, early=True)
    point, side = side_approach(*updated, p, target, .3, early=True)
    assert side == -sign and point[0] > .4 and point[1]*sign < 0.


def test_same_failed_lane_at_different_ranges():
    pose = (5.59,.36,.32)
    failed = [(6.42,.33)]
    assert repeated_approach(pose, (6.82,.41), failed)
    assert repeated_approach(pose, (6.38,.36), failed)
    assert not repeated_approach(pose, (5.46,.74), failed)
    base = np.zeros((100,100), np.int8), .05, (4.,-1.)
    point, _ = side_approach(*base, pose, (6.95,1.15), .3, failed=failed)
    assert not repeated_approach(pose, point, failed)


def test_fresh_bend_is_specific_to_current_pose_and_target():
    goal, p = (6.95,1.15), (5.6,.37,.33)
    plan = (1., [p[:2],(5.65,.92),(6.24,1.57),(6.94,1.17)])
    assert following_detour(plan, p, goal, 1.5)
    assert not following_detour(plan, p, goal, 2.)
    assert not following_detour(plan, p, (6.42,.33), 1.5)
    assert not following_detour(plan, (5.6,.85,.33), goal, 1.5)
    assert not following_detour((1., [p[:2],goal]), p, goal, 1.5)


@pytest.mark.parametrize("state", ["GOTO","RETURN","EXPLORE"])
def test_detour_gets_alignment_but_no_indefinite_hold(state):
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    g = np.zeros((100,100),np.int8)
    g[40,:40] = g[40,57:] = 100
    pose, final = (2.25,1.5,1.), (2.5,3.7,None)
    n = NS(state=state, active_explore=True, goal=final, pose=pose, goal_handle=object(),
           map=g, result=None, _bypass=None, _translation=(0.,pose), explore_motion=(0.,pose),
           _recovery_until=-1., _sides=[], _passages=[], _grid=lambda:(g,.05,(0.,0.)),
           frontier_clearance=.3, battery_rtb=False, mission={}, home=final, _send=lambda *a:True,
           decide=lambda *a,**kw:None)
    n._plan = (1.,[pose[:2],(2.8,1.5),final[:2]])
    assert not MissionNode._route_around(n,1.2)
    n._plan = (2.,n._plan[1])
    assert MissionNode._route_around(n,2.2)
    assert n._bypass[0] == final


@pytest.mark.parametrize("ended,delta,reset", [("distance reached",.18,True),
    ("distance reached",.01,False), ("collision monitor veto",.18,False)])
def test_clearance_time_is_not_a_stall(ended,delta,reset):
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    p = (0.,0.,0.)
    n = NS(pose=p, goal=(1.,0.,0.), _bypass=((3.,0.,0.),15.), result=None,
           _translation=(0.,p), _bypass_motion=(0.,1.,0.))
    MissionNode._on_escape(n, NS(data="wedged: sliding 0.20 m toward 90 deg"))
    n.pose = (0.,delta,0.)
    MissionNode._on_escape(n, NS(data="escape ended: "+ended))
    assert (n._bypass_motion[2] > 0) == reset
    assert n._bypass[1] == 15. and n._recovery_until == -math.inf


def test_guard_tf_and_cloud_decoding():
    pytest.importorskip("rclpy")
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header
    from rclpy.time import Time
    from rover_autonomy.mission_node import MissionNode
    h = Header(frame_id="base_link",stamp=Time(seconds=1).to_msg())
    cloud = create_cloud_xyz32(h,[[.6,.2,.1],[.6,.25,.1],[4.,1.,.1]])
    tr = NS(translation=NS(x=1.,y=2.),rotation=NS(w=1.,x=0.,y=0.,z=0.))
    n = NS(_depth_samples=[], map_frame="map",base_frame="base_link",
           tf=NS(lookup_transform=lambda *a:NS(transform=tr)),
           get_clock=lambda:NS(now=lambda:Time(seconds=1.1)))
    MissionNode._observe_guard(n,cloud)
    MissionNode._observe_guard(n,cloud)
    assert len(n._depth_samples)==1
    np.testing.assert_allclose(n._depth_samples[0][1],[[1.6,2.2],[1.6,2.25]])
