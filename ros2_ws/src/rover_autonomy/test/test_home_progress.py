"""Home-range history must outlive intermediate Nav2 goals."""
from types import SimpleNamespace as NS
import math

import numpy as np
import pytest

from rover_autonomy.return_trail import HomeProgress


HOME = (0., 0., .1)
POSE = (6.476, .57, -.348)
TRAIL = [(5.319, -.603), (5.548, -.389), (5.735, -.112), (5.919, .188), (6.056, .461)]


def stalled():
    watch = HomeProgress()
    for i in range(13):
        watch.observe(i*.5, (POSE[0]+.04*(1-i/12), POSE[1], .13-i*.04), HOME)
    return watch


def test_stall_across_rotation_and_local_retries():
    watch = stalled()
    assert watch.stalled(6.)
    watch.attempts.append((6., POSE[:2]))
    for i in range(13, 50):
        watch.observe(i*.5, POSE, HOME)
        assert watch.stalled(i*.5) == (i >= 48)
    watch.observe(27., POSE, HOME)
    assert not watch.stalled(27.)
    watch = stalled()
    watch.observe(6.5, (2., .5, .5), HOME)
    assert not watch.stalled(6.5)


@pytest.mark.parametrize("dx,dy", [(-.04, 0.), (0., .04)])
def test_keep_advancing_or_bending_route(dx, dy):
    watch = HomeProgress()
    for i in range(30):
        watch.observe(i*.5, (6.+i*dx, .5+i*dy, 0.), HOME)
        assert not watch.stalled(i*.5)


@pytest.mark.parametrize("value", [-1, 45, 100])
def test_trail_is_not_evidence_of_clearance(value):
    g = np.zeros((80, 180), np.int8)
    def proposal(grid):
        return stalled().candidate(6., TRAIL, POSE, HOME, grid, .05, (0., -2.), .3, [])
    assert proposal(g)[:2] == TRAIL[1]
    g[:, 124:126] = value
    assert proposal(g) is None
    assert proposal(g[:, :80]) is None


def test_wall_off_centre_and_failed_approach():
    g = np.zeros((80, 180), np.int8)
    def select(avoid):
        return stalled().candidate(6., [(5.3, .57)], POSE, HOME, g, .05, (0., -2.), .3, avoid)
    assert select([])
    assert not select([(5.25, .56)])
    g[55, 121] = 100
    assert not select([])


def test_home_handoff_and_ongoing_recovery():
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode
    g = np.zeros((80, 180), np.int8)
    n = NS(active_explore=True, state="RETURN", map=g, pose=POSE, home=HOME,
           goal_handle=object(), result=None, _bypass=(HOME, 15.), goal=(4.61,.38,0.),
           battery_rtb=False, mission={"points":[HOME]}, retry_home_via_trail=True,
           _home_progress=stalled(), trail=NS(points=TRAIL), _passages=[], _sides=[],
           _translation=(5., POSE), grade_until=-1., _origin_block=None,
           _recovery_until=6.2, frontier_clearance=.3, _grid=lambda:(g, .05, (0., -2.)),
           decide=lambda *a, **k:None)
    sent = []
    def send(*args):
        n.goal = args
        sent.append(args)
        return True
    n._send = send
    assert MissionNode._route_around(n, 6.) and not sent
    assert MissionNode._route_around(n, 6.5)
    assert n.goal[:2] == TRAIL[1] and n._bypass[0] == HOME
    assert math.isclose(n._passage_handoff, .30)
    n.pose = (n.goal[0]+.20, n.goal[1], n.goal[2])
    assert MissionNode._route_around(n, 10.)
    assert sent == [sent[0], HOME] and n._bypass is None and n.state == "RETURN"
    assert n.mission == {"points":[HOME]}
