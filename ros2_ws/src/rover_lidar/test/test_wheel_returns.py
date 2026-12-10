import math

import numpy as np

from rover_lidar.wheel_returns import WheelReturnFilter


def test_only_returns_in_the_steered_tyre_are_hidden():
    n = 360
    f = WheelReturnFilter([("FL", 0.14, 0.12, 0.107)], .1, .048, .024,
                          [0, 0, .0772], [1, 0, 0, 0], n, 0)
    def ray(x, y):
        i = round(math.degrees(math.atan2(y, x))) % n
        ranges[i] = math.hypot(x, y)
        return i

    ranges = np.full(n, math.inf)
    straight = ray(.14, .227)
    turned = ray(.247, .12)              # same wheel steered by -90 degrees
    near_obstacle = ray(.14, .29)
    front_obstacle = ray(.15, 0)
    for t in np.arange(1.0, 1.15, .02):
        f.update(t, {"FL": 0.0})
    masked = set(f.mask(ranges, 1., .1))
    assert masked == {straight} and not masked.intersection([turned, near_obstacle, front_obstacle])
    for t in np.arange(2.0, 2.15, .02):
        f.update(t, {"FL": -math.pi / 2})
    assert set(f.mask(ranges, 2., .1)) == {turned}
    assert not len(f.mask(ranges, 3., .1))


def test_scan_above_the_tyre_and_unobserved_rays_remain_unchanged():
    f = WheelReturnFilter([("FL", .14, .12, .107)], .1, .048, .024,
                          [0, 0, .13], [1, 0, 0, 0], 4, 0)
    f.update(5., {"FL": 0.})
    assert not len(f.mask([.2, .22, math.inf, math.nan], 5., .03))
