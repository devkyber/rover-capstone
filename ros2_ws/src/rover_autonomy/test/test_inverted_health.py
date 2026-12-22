from math import cos, inf, isclose, nan, tau

import pytest

from rover_autonomy.flip_match import Match, agrees_with_prior
from rover_autonomy.inverted_health import inverted_report, scan_quality
from rover_lidar.scan_geometry import raw_bearings, upright


def test_inverted_floor_returns_are_measured_at_the_physical_beam_angles():
    count, height = 360, .03
    increment = tau / count
    yaw = 11.4 * increment
    raw = [inf] * count
    raw[:60] = [height / (.10 * cos(i * increment)) for i in range(60)]
    raw[100:160] = [1.2] * 60
    relayed, _, amin, _, _ = upright(raw, [], 0., tau - increment, increment, yaw, True)
    offset, sign = raw_bearings(count, amin, increment, yaw, True)
    quality = scan_quality(relayed, amin, increment, .03, 25., height, (-.10, 0.), offset, sign)
    assert quality["valid_fraction"] == pytest.approx(1 / 3)
    assert quality["floor_fraction"] == .5
    assert isclose(quality["range_p90_m"], 1.2)
    assert inverted_report(100, 1., quality, (110, .9), {"map_odom_age_s": .05}, 0)["reason"] == (
        "inverted_floor_returns")


@pytest.mark.parametrize(("ranges", "reason"), [
    ([nan, inf, .0, 25.] * 16, "inverted_sparse_returns"),
    ([.25] * 64, "inverted_short_range"),
])
def test_inverted_bad_range_evidence(ranges, reason):
    quality = scan_quality(ranges, 0., .1, .03, 25., .04, (0., 0.))
    assert inverted_report(100, 1., quality, None, {}, 0)["reason"] == reason


def test_fresh_b5_or_native_fit_is_needed_even_with_good_returns_and_map_tf():
    quality = scan_quality([2.] * 40, 0., .1, .03, 25., .04, (0., 0.))
    health = {"map_odom_age_s": .1, "reasons": [], "covariance_fresh": True}
    assert inverted_report(10**9, 2., quality, None, health, 10**9 - 1)["state"] == "poor"
    assert inverted_report(10**9, 2., quality, (10**9, .65), health, 0)["b5_match_score"] == .65
    assert inverted_report(10**9, 2., quality, (10**9, .65), health, 0)["state"] == "ok"
    assert inverted_report(10**9, 5., quality, (10**9, .65), health, 0)["state"] == "poor"
    assert inverted_report(10**9, 5., quality, (10**9, .65), health, 0, near_fit=True)["reason"] == (
        "inverted_still_near_fit")
    assert inverted_report(10**9, 5., quality, None, health, 4 * 10**9)["reason"] == "inverted_slam_fit"
    # Anchor near-fit to the newer SLAM pose while the landing match is still fresh.
    assert inverted_report(10**9, 3., quality, (10**9, .65), health, 2 * 10**9)["reason"] == "inverted_slam_fit"
    health["covariance_fresh"] = False
    assert inverted_report(10**9, 5., quality, None, health, 4 * 10**9)["state"] == "poor"
    health["covariance_fresh"] = True
    health["reasons"] = ["map_odom_jump"]
    assert inverted_report(10**9, 5., quality, None, health, 4 * 10**9)["state"] == "poor"


def test_a_small_mount_height_does_not_turn_shallow_wall_returns_into_floor_hits():
    quality = scan_quality([2.] * 8, 0., .01, .03, 25., .003, (-.0001, 0.))
    assert quality["floor_fraction"] == 0.


def test_inverted_map_verification_bridges_a_native_keyframe_gap():
    # Rounded lab bag fit from 12:17:50.036, after the landing fit aged out.
    prior = (.079, .230, .001)
    match = Match((.109, .230, .018), .49)
    assert agrees_with_prior(match, prior, .05)
    assert not agrees_with_prior(Match((.2, .230, .018), .9), prior, .05)
    quality = scan_quality([1.62] * 40, 0., .1, .03, 25., .0228, (0., 0.))
    health = {"map_odom_age_s": .0, "reasons": [], "covariance_fresh": False}
    report = inverted_report(10**9, 5., quality, (10**9, .47), health, 0, verified=(4_950_000_000, .49))
    assert report["reason"] == "inverted_map_verified"
    assert inverted_report(10**9, 8., quality, None, health, 0, verified=(4_950_000_000, .49))["state"] == "poor"
    health["reasons"] = ["map_odom_jump"]
    assert inverted_report(10**9, 5., quality, None, health, 0, verified=(4_950_000_000, .49))["state"] == "poor"


def test_grazing_wall_intercept_can_be_in_the_floor_height_band_but_outside_range_error():
    # This downward half-scan meets a wall 1.6 m ahead. Estimated tilt
    # puts the floor intersection 2.3 m ahead along the same line.
    angles = [-.8 + i * .02 for i in range(81)]
    wall = [1.6 / cos(a) for a in angles]
    floor = [.0228 / (.01 * cos(a)) for a in angles]
    for ranges, expected in ((wall, 0.), (floor, 1.)):
        quality = scan_quality(ranges, angles[0], .02, .05, 25., .0228, (-.01, 0.))
        assert quality["floor_fraction"] == expected
