import numpy as np

from rover_autonomy.inverted_health import inverted_report, scan_quality
from rover_sim.lidar_fault import occlude_inverted_scan


def test_inverted_occlusion_keeps_close_obstacles_and_marks_missing_bearings_unknown():
    ranges = np.full(160, 2.)
    ranges[3] = .5
    out = occlude_inverted_scan(ranges, enabled=True, inverted=True, airborne=False)
    assert out[3] == .5
    assert np.isfinite(out).sum() == 11
    assert np.isnan(out[4])
    assert ranges[4] == 2.


def test_occlusion_only_applies_to_a_landed_inverted_fault_trial():
    ranges = np.full(160, 2.)
    for enabled, inverted, airborne in ((False, True, False), (True, False, False), (True, True, True)):
        assert occlude_inverted_scan(ranges, enabled=enabled, inverted=inverted, airborne=airborne) is ranges


def test_landed_fault_reports_sparse_localization_despite_a_fresh_match():
    ranges = occlude_inverted_scan(np.full(160, 2.), enabled=True, inverted=True, airborne=False)
    quality = scan_quality(ranges, 0., 2 * np.pi / len(ranges), .05, 25., .02, (0., 0.))
    report = inverted_report(10**9, 1.1, quality, (10**9, .9), {"map_odom_age_s": .01}, 0)
    assert report["reason"] == "inverted_sparse_returns"
