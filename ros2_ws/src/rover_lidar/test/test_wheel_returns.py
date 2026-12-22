import math
from types import SimpleNamespace

import numpy as np
import pytest

from rover_lidar.wheel_returns import WheelReturnFilter


@pytest.mark.parametrize("name,index,degrees,profile", [
    ("RR", 1052, -49.5, [276, 279, 282, 285, 293, 298, 304, 311, 336, 349, 348, 340, 504]),
    ("FL", 301, -.4, [268, 268, 268, 269, 273, 279, 285, 308, 320, 330, 327, 317, math.inf]),
    ("FL", 363, -.4, [234, 237, 240, 247, 251, 257, 265, 279, 296, 290, 286, 276, 569]),
])
def test_edge_profile_requires_supported_ray_and_fresh_geometry(name, index, degrees, profile):
    from pathlib import Path
    import yaml
    root = Path(__file__).resolve().parents[2]
    drive = yaml.safe_load((root/"rover_drive/config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    lidar = yaml.safe_load((root/"rover_lidar/config/lidar.yaml").read_text(encoding="utf8"))["lidar"]["ros__parameters"]
    w = drive["wheels"][name]
    f = WheelReturnFilter([(name, w["x"], w["y"], w["offset"])], drive["wheel_radius"],
                          lidar["tyre_echo_half_width"], lidar["tyre_radius_margin"],
                          lidar["mount_xyz"], [1., 0., 0., 0.], 1800, 0.,
                          tyre_outer_radius=drive["tyre_outer_radius"], tyre_half_width=drive["tyre_width"]/2)
    r = np.full(1800, np.inf)
    r[index-9:index-9+len(profile)] = np.asarray(profile)/1000.
    def update(time, angle=degrees, fault=0):
        f.update_wheels(time, [SimpleNamespace(name=name, steer=math.radians(angle), hardware_error=fault)])
    update(1.)
    assert index not in f.mask(r, 1.01, 0.)
    update(1.02)
    assert index not in f.mask(r, 1.01, 0.)
    assert index in f.edge_candidates
    # A narrow return can still match the ramp. Preserve every bin that
    # the original endpoint calibration would have passed to the monitor.
    baseline = WheelReturnFilter(f.wheels, f.radius, f.half_width, 0., f.origin,
                                 [1., 0., 0., 0.], 1800, 0.)
    baseline.history = f.history.copy()
    for shift in (.005, .020, .060, .120):
        for width in (1, 3, 7, 15):
            closer = r.copy()
            strip = slice(index-width//2, index+width//2+1)
            closer[strip] = np.minimum(r[strip], r[index]-shift)
            np.testing.assert_array_equal(f.mask(closer, 1.01, 0.), baseline.mask(closer, 1.01, 0.))
    isolated = np.full_like(r, np.inf)
    isolated[index] = r[index]
    assert index not in f.mask(isolated, 1.01, 0.)
    assert index not in f.edge_candidates
    wall = r.copy()
    wall[index:] = r[index]
    assert index not in f.mask(wall, 1.01, 0.)
    assert index not in f.edge_candidates
    post = r.copy()
    post[index] = .155
    assert index not in f.mask(post, 1.01, 0.)
    update(1.04, degrees+2.)
    assert index not in f.mask(r, 1.03, 0.)
    assert index not in f.edge_candidates
    update(1.06, fault=1)
    assert index not in f.mask(r, 1.05, 0.)
    assert index not in f.edge_candidates


def test_only_returns_in_the_steered_tyre_are_hidden():
    n = 360
    f = WheelReturnFilter([("FL", 0.14, 0.12, 0.1025)], .1, .048, .024,
                          [0, 0, .0772], [1, 0, 0, 0], n, 0)
    def ray(x, y):
        i = round(math.degrees(math.atan2(y, x))) % n
        ranges[i] = math.hypot(x, y)
        return i

    ranges = np.full(n, math.inf)
    straight = ray(.14, .2225)
    turned = ray(.2425, .12)             # same wheel steered by -90 degrees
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
    f = WheelReturnFilter([("FL", .14, .12, .1025)], .1, .048, .024,
                          [0, 0, .13], [1, 0, 0, 0], 4, 0)
    f.update(5., {"FL": 0.})
    assert not len(f.mask([.2, .22, math.inf, math.nan], 5., .03))


def one_beam(mode, point, height=.0772):
    fixture = WheelReturnFilter([("FL", .14, .12, .1025)], .1, .048, .024,
                                [0., 0., height], [1., 0., 0., 0.], 1800, 0.,
                                tyre_outer_radius=.1031, tyre_half_width=.0175, mode=mode)
    beam = np.arctan2(point[1], point[0]) % math.tau
    i = round(1800*beam/math.tau) % 1800
    r, a = np.full(1800, np.inf), np.full(1800, np.nan)
    r[i], a[i] = np.hypot(*point), beam
    return fixture, i, r, a


@pytest.mark.parametrize("mode", ["cad_solid", "cad_echo"])
def test_near_wheel_post_retained_inside_historical_halo(mode):
    for point in [(.14, .204), (.061, .204), (.060, .2225)]:
        fixture, _, ranges, angle = one_beam(mode, point)
        fixture.update(5., {"FL": 0.})
        assert not fixture.mask(ranges, 5., 0., beam_bearings=angle).size
        baseline, _, _, _ = one_beam("calibrated_echo", point)
        baseline.update(5., {"FL": 0.})
        assert len(baseline.mask(ranges, 5., 0.)) == 1


def test_cad_solid_keeps_echo_tail_and_wheel_lugs_intersect_high_scan():
    for mode, expected in (("cad_solid", 0), ("cad_echo", 1)):
        fixture, _, ranges, angles = one_beam(mode, (.14, .25))
        fixture.update(4., {"FL": 0.})
        assert len(fixture.mask(ranges, 4., 0., beam_bearings=angles)) == expected
    for height, expected in ((.102, 1), (.104, 0)):
        fixture, _, ranges, angles = one_beam("cad_solid", (.14, .2225), height)
        fixture.update(4., {"FL": 0.})
        assert len(fixture.mask(ranges, 4., 0., beam_bearings=angles)) == expected


def test_cad_beams_need_bracketing_encoders_and_ignore_faulted_sample():
    f, i, r, a = one_beam("cad_solid", (.14, .2225))
    def reported(stamp, error=0):
        f.update_wheels(stamp, [SimpleNamespace(name="FL", steer=0., hardware_error=error)])

    reported(3.)
    reported(4.)
    assert not f.mask(r, 3.01, 0., beam_bearings=a).size   # one fresh side of a long gap
    assert not f.mask(r, 4.01, 0., beam_bearings=a).size   # after latest sample
    reported(4.02, error=1)
    assert not f.mask(r, 4.01, 0., beam_bearings=a).size   # flagged encoder
    reported(4.04)
    reported(4.06)
    assert list(f.mask(r, 4.05, 0., beam_bearings=a)) == [i]


def test_binned_bearing_does_not_erase_adjacent_endpoint():
    # Side face is y=.205 m. Bin centre falls just inside; native bearing
    # at its lower edge sees an endpoint outside the tread.
    theta = math.radians(55.)
    distance = .2051/math.sin(theta)
    actual = theta-math.radians(.095)
    point = (distance*math.cos(actual), distance*math.sin(actual))
    f, _, r, a = one_beam("cad_solid", point)
    f.update(4., {"FL": 0.})
    assert point[1] < .205
    assert not f.mask(r, 4., 0., beam_bearings=a).size
    assert not f.mask(r, 4., 0.).size


def test_float32_packet_zero_uses_first_encoder_at_nonzero_angle_offset():
    f, i, r, a = one_beam("cad_solid", (.14, .2225))
    f.angular_offset = a[i]
    f.update(1., {"FL": 0.})
    assert list(f.mask(r, 1., .1, beam_bearings=a.astype(np.float32))) == [i]
