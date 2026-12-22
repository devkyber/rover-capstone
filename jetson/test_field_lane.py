import math
from long_run_envelope import prefer_new_lane, turn_rank, diagonal_command


def test_no_immediate_reversal_after_reaching_side_goal():
    options=(0.,math.pi,math.pi/2,-math.pi/2)
    last=(2.,(0.,0.))
    assert -math.pi/2 not in prefer_new_lane(options,last,4.,(0.,.16,0.))
    assert math.pi not in prefer_new_lane(options,last,4.,(0.,.16,math.pi/2))
    assert prefer_new_lane(options,last,4.,(.5,.16,0.)) == options
    assert prefer_new_lane(options,last,15.,(0.,.16,0.)) == options


def test_shorter_turn_with_clearance_and_diagonal_speed():
    assert turn_rank(.06,.1,.02,0.) > turn_rank(.08,.2,.02,0.)
    assert turn_rank(.01,.1,.02,.1) < turn_rank(.021,.2,.02,0.)
    for sign in (-1,1):
        v,y,w=diagonal_command(.15,sign*.1,.5,sign*.08)
        assert math.isclose(math.hypot(v,y),.15)
        assert abs(math.atan2(y,v)) > .9*math.atan2(.08,.5)
        assert 0. < sign*w < .1
