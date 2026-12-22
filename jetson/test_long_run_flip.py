"""No ROS graph or motors required."""
import math

import numpy as np
import pytest

from long_run_flip import FlipReview, profile, match


def room(pose=(0.,0.,0.), points=1200):
    x,y,yaw = pose
    a = np.arange(points)*math.tau/points
    u,v = np.cos(a+yaw), np.sin(a+yaw)
    r = np.minimum(np.where(u > 0, 3.-x, 1.+x)/np.maximum(abs(u), 1.e-8),
                   np.where(v > 0, 1.2-y, 2.1+y)/np.maximum(abs(v), 1.e-8))
    return np.array([r*np.cos(a),r*np.sin(a)]).T


def parked(face=0):
    f = FlipReview()
    f.observe_face(1., face, bool(face), 1.-2*face, True)
    f.sample(1., "arrived", True, True, (0.,0.,0.), 1, room())
    return f


def start(face=0):
    f = parked(face)
    f.observe_face(1.3, 3, bool(face), .3, False)
    assert f.suspect(1.3, "arrived", True)
    return f


def settle(f, new=1, pose=(.015,.02,.04), scan=None, confirmed=True, quiet=True):
    result = None
    for i in range(8):
        now = 3.+i*.12
        f.observe_face(now, new, bool(new), 1.-2*new, confirmed)
        result = f.sample(now, "arrived", True, quiet, pose, 30+i if scan is None else scan,
                          room(pose))
        if result:
            break
    return result


@pytest.mark.parametrize("face", [0,1])
def test_roll_either_way_and_preserve_later_lift_detection(face):
    f = start(face)
    assert settle(f,1-face) == "verified"
    assert not f.suspect(5., "arrived", True)


def test_only_parked_arrival():
    f = parked()
    for arrival, stopped in [(None, True), ("arrived", False), ("previous", True)]:
        assert not f.suspect(1.3, arrival, stopped)
    assert not f.suspect(7., "arrived", True)


@pytest.mark.parametrize("kw", [dict(confirmed=False), dict(new=0), dict(scan=44),
                                  dict(quiet=False), dict(pose=(.45,0.,0.))])
def test_no_unverified_success(kw):
    f = start()
    assert settle(f,**kw) is None
    assert f.sample(22.,"arrived",False,True,None,None,None) == "invalid"


def test_no_tilt_and_bad_scenes():
    f = parked()
    assert f.suspect(1.5, "arrived", True)
    assert settle(f) is None
    before = profile(room())
    assert not match(before, profile(room((.7,.5,0.))), 0.)
    assert not match(before, profile(room()[:120]), 0.)
    assert not match(before, profile(np.zeros((0,2))), 0.)
    assert match(before, profile(room((.01,.02,.20))), .20)


def test_lost_mission_after_rotation():
    assert start().sample(2.,None,False,True,None,None,None) == "invalid"
