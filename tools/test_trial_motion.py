import math

import pytest

from trial_motion import summarize, turns


def test_turn_across_angle_wrap_gap_and_split():
    samples = [(0., [0., 0., math.pi]), (.25, [0., 0., -math.pi]),
               (.5, [0., 0., -3.]), (.75, [.05, 0., -3.]),
               (1.5, [1., 0., -3.]), (1.75, [1., 0., -3.])]
    result = summarize(samples, .625)
    assert result["outbound"]["seconds"] == {"stationary": .25, "turning": .25, "moving": .125}
    assert result["return"]["seconds"] == {"stationary": .25, "gap": .75, "moving": .125}
    for leg in result.values():
        assert leg["distance_m"] == pytest.approx(.025)


def test_two_stops_are_not_one_long_interval():
    trace = [(i / 4, [x, 0., 0.]) for i, x in enumerate([0., 0., 0., 1., 1.])]
    leg = summarize(trace, 1.)["outbound"]
    assert leg["seconds"]["stationary"] == .75
    assert leg["longest_s"]["stationary"] == .5
    with pytest.raises(ValueError):
        summarize(trace[::-1], 1.)


def test_turns_unwrap_prior_to_accumulation_and_keep_clock_gaps_separate():
    samples = [[i / 4, *[[0., 0., math.remainder(math.radians(i * rate), math.tau)]
                          for rate in (30, 20, 25)]] for i in range(8)]
    status = [dict(t=.25, imu=500, gaps=2), dict(t=1.25, imu=610, gaps=4)]
    turn, = turns(samples, status)
    assert turn["truth_deg"] == pytest.approx(210)
    assert turn["odom_deg"] == pytest.approx(140)
    assert turn["slam_deg"] == pytest.approx(175)
    assert turn["estimator_imu_hz"] == 110 and turn["estimator_gaps"] == 2
    assert not turns(samples[:2] + samples[-2:])
