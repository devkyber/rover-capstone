import math

import numpy as np
import pytest

from long_run_blockage import Refusal, local_cells, at_boundary, tracking_straight, straight_bound
from long_run_footprint import mapped_slide_distance, monitor_shape


def test_refusal_needs_live_pursuit_and_silence():
    state=Refusal()
    for i in range(12):
        state.request(i*.1,(0.,0.,0.))
    assert state.ready(1.11) and not state.ready(1.5)
    state.motion=1.
    assert not state.ready(1.2)
    state.request(1.2,(.12,0.,0.))
    assert state.count==1
    state.request(1.3,(.12,0.,.25))
    assert state.count==1
    state.request(2.1,(.12,0.,.25))
    assert state.count==1
    state.reset()
    assert not state.ready(2.12)


@pytest.mark.parametrize("yaw", [0.,math.pi/2,math.pi,-math.pi/2])
def test_side_cell_never_allows_closing_or_new_contact(yaw):
    grid=np.zeros((80,80),np.int8)
    x,y=np.round(np.array([-math.sin(yaw),math.cos(yaw)])*6).astype(int)
    grid[40+y,40+x]=100
    grid[40,40]=99
    pts=local_cells(grid,.05,(-2.,-2.),(.025,.025,yaw),.8)
    assert len(pts)==1 and at_boundary(pts,(.255,.27),.05)
    box=monitor_shape((.255,.27),(.255,.27),0.)[2]
    def room(h):
        return mapped_slide_distance(pts,h,box,.05/math.sqrt(2),.2)
    assert room(math.pi/2)==0. and room(-math.pi/2)==.2
    assert room(0.)==.2
    pts=np.vstack([pts,[.34,.02]])
    assert 0. < room(0.) < .06
    assert local_cells(grid,.05,(-2.,-2.),(-2.,0.,yaw),.8) is None


def test_steering_requires_feedback_command_and_geometric_proof():
    cfg=dict(wheel_radius=.104,tyre_outer_radius=.103,tyre_width=.035,
             footprint_half=[.255,.27],
             wheels={n:dict(x=.13975,y=.121,offset=.102) for n in ("FL","FR","RL","RR")})
    names=straight_bound(cfg)
    cmd=dict(ready=True,estop=False,steering_aligning=False,bus_failures=0,
             steer_deg=dict.fromkeys(names,1.),steer_command_deg=dict.fromkeys(names,0.))
    assert tracking_straight(cmd,names)
    for key,value in (("estop",True),("steering_aligning",True),("bus_failures",1),
                      ("steer_deg",{}),("steer_command_deg",dict.fromkeys(names,5.))):
        assert not tracking_straight(dict(cmd,**{key:value}),names)
    assert not straight_bound(dict(cfg,tyre_width=.14))


def test_rear_requires_agreement_with_pose_and_distant_goto():
    from long_run_blockage import rear_approach
    for point, target, yaw, ok in [
        ((-.48, .14), (14., -2.), math.pi, True),
        ((-.33, .37), (14., -2.), math.pi, False),
        ((-.48, .14), (14., -2.), 0., False),
        ((-.48, .14), (1.3, -2.), math.pi, False),
        ((math.nan, 0.), (14., -2.), math.pi, False),
    ]:
        assert rear_approach(point, target, (1., -2., yaw)) == ok
