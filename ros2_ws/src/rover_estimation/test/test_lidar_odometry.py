import math
from collections import deque
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from rover_core.swerve import Wheel, WheelMeasurement
from rover_estimation.eskf import GRAVITY
from rover_estimation.estimator import Estimator, EstimatorConfig
from rover_estimation.lidar_odometry import LidarOdomConfig, Scan, ScanMotion, match_scans, rotation


CFG = LidarOdomConfig()
ROOM = [(0, 0, 4, 0), (4, 0, 4, 3), (4, 3, 0, 3), (0, 3, 0, 0), (2.5, 1, 2.5, 1.4)]
WHEELS = [Wheel(name, x, y) for name, x, y in
          (("FL", .15, .12), ("FR", .15, -.12), ("RL", -.15, .12), ("RR", -.15, -.12))]


def scan(walls, pose, t, mount=(.19, -.06, .32), n=720, span=math.tau):
    """Ray cast a LaserScan from an offset sensor on an upright base."""
    x, y, yaw = pose
    origin = np.array([x, y]) + rotation(yaw) @ mount[:2]
    step, amin = span / n, -span / 2
    angles = amin + np.arange(n) * step + yaw + mount[2]
    cx, sy = np.cos(angles), np.sin(angles)
    ranges = np.full(n, np.inf)
    for x0, y0, x1, y1 in walls:
        ox, oy = [x0, y0] - origin
        dx, dy = x1 - x0, y1 - y0
        det = cx * dy - sy * dx
        good_det = np.where(np.abs(det) > 1e-9, det, np.nan)
        distance = (ox * dy - oy * dx) / good_det
        fraction = (ox * sy - oy * cx) / good_det
        hit = (distance > 0) & (fraction >= 0) & (fraction <= 1)
        ranges[hit] = np.minimum(ranges[hit], distance[hit])
    return Scan(t, ranges, amin, step, .05, 8., mount[:2], mount[2])


def test_forward_and_sideways_motion():
    old = scan(ROOM, (1.5, 1.5, 0.), 1.)
    new = scan(ROOM, (1.52, 1.49, 0.), 1.2)
    motion, why = match_scans(old, new, CFG)
    assert why == "ok"
    np.testing.assert_allclose(motion.twist, [.10, -.05, 0.], atol=.005)
    assert np.all(np.linalg.eigvalsh(motion.covariance) > 0)


def test_near_returns_cannot_vote_for_a_stationary_chassis():
    old = scan(ROOM, (1.5, 1.5, 0.), 1.)
    new = scan(ROOM, (1.54, 1.48, 0.), 1.2)
    for sample in (old, new):
        sample.ranges[20:160] = .25
        sample.ranges[360:460] = .3
    motion, why = match_scans(old, new, CFG)
    assert why == "ok"
    np.testing.assert_allclose(motion.twist, [.20, -.10, 0.], atol=.01)


@pytest.mark.parametrize("span", [math.tau, 1.5 * math.pi])
def test_capture_mount_cancels_false_translation_during_rotation(span):
    old = scan(ROOM, (1.5, 1.5, 0.), 1., span=span)
    new = scan(ROOM, (1.5, 1.5, .06), 1.2, span=span)
    motion, why = match_scans(old, new, CFG, guess=(0., 0., .25))
    assert why == "ok"
    np.testing.assert_allclose(motion.twist, [0., 0., .3], atol=.008)


def test_corridor_covariance_and_singular_rejection():
    corridor = [(-12, -.8, 12, -.8), (-12, .8, 12, .8)]
    old = scan(corridor, (0., 0., 0.), 1.)
    new = scan(corridor, (.08, .02, 0.), 1.2)
    assert match_scans(old, new, CFG)[1] == "singular geometry"
    diverging = [corridor[0], (-12, -.1, 12, 1.82)]
    old = scan(diverging, (0., 0., 0.), 1.)
    new = scan(diverging, (.03, .02, 0.), 1.2)
    motion, why = match_scans(old, new, CFG)
    assert why == "ok"
    assert CFG.singular_eigen_ratio < motion.eigen_ratio < CFG.weak_eigen_ratio
    assert motion.covariance[0, 0] > 50 * motion.covariance[1, 1]
    np.testing.assert_allclose(motion.twist[1:], [.1, 0.], atol=.015)


@pytest.mark.parametrize("inverted", [False, True])
def test_sustained_wheel_slip_changes_filter_and_flag_then_expires(inverted):
    off = Estimator(EstimatorConfig(), WHEELS, .05)
    on = Estimator(EstimatorConfig(), WHEELS, .05)
    sign = -1 if inverted else 1
    still = [WheelMeasurement(w.name, 0., 0., 0.) for w in WHEELS]
    spinning = [WheelMeasurement(w.name, 0., 0., sign * 2.8) for w in WHEELS]
    for i in range(630):
        t = i / 200
        for est in (off, on):
            est.add_imu(t, (0., 0., 0.), (0., 0., sign * GRAVITY))
            if i % 4 == 0:
                est.add_wheels(t, still if t < 1.6 else spinning)
            if est is on and i >= 320 and i % 40 == 0:
                est.add_lidar_scan(scan(ROOM, (1.5, 1.5, 0.), t))
    assert on.inverted == inverted
    assert on.status()["lidar_slip"]
    assert on.counts["lidar_slip_events"] == 1
    assert on.counts["lidar"] > 0
    assert off.counts["lidar"] == 0
    assert on.base_position()[0] < off.base_position()[0]
    assert off.base_twist()[0][0] > .12
    for i in range(630, 760):
        on.add_imu(i / 200, (0., 0., 0.), (0., 0., sign * GRAVITY))
    assert not on.status()["lidar_slip"]
    on.reset()
    assert on._scan_ref is None and not on.status()["lidar_slip"]


def test_late_scans_and_gap_do_not_form_a_pair():
    est = Estimator(EstimatorConfig(), WHEELS, .05)
    est.aligned = True
    est.t = 2.
    assert est.add_lidar_scan(scan(ROOM, (1.5, 1.5, 0.), 1.)) is None
    assert est._scan_ref is None
    est.add_lidar_scan(scan(ROOM, (1.5, 1.5, 0.), 2.))
    est.add_imu(2.15, (0., 0., 0.), (0., 0., GRAVITY))
    assert est._scan_ref is None
    assert not est.lidar_slip()


def test_missing_wheel_interval_prevents_false_slip():
    est = Estimator(EstimatorConfig(), WHEELS, .05)
    est._wheel_history.extend([(1., (.2, 0., 0.)), (1.05, (.2, 0., 0.)),
                               (1.15, (.2, 0., 0.)), (1.2, (.2, 0., 0.))])
    assert est._pair_wheel_twist(1., 1.25) is None
    np.testing.assert_allclose(est._pair_wheel_twist(1.2, 1.25), [.2, 0., 0.])


def test_scan_pair_projects_the_same_interval_residual():
    est = Estimator(EstimatorConfig(), WHEELS, .05)
    est.aligned, est.t = True, 1.31
    old = replace(scan(ROOM, (1.5, 1.5, 0.), 1.0), sweep_s=.10)
    new = replace(scan(ROOM, (1.5, 1.5, 0.), 1.2), sweep_s=.12)
    est.window.extend((t, np.array([0., 0., .1]), np.zeros(3)) for t in (1.04, 1.1, 1.2, 1.27))
    est._wheel_history.extend((t, (.2, 0., .4)) for t in (1.04, 1.1, 1.16, 1.22))
    est._wheel_history.append((1.30, (.215, .01, .4)))
    est._scan_ref = old
    motion = ScanMotion(old.midpoint, new.midpoint, np.array([.18, -.01, .1]), np.diag([.3, .4, .5]), 1.)
    with patch("rover_estimation.estimator.match_scans", return_value=(motion, "ok")) as match, \
         patch.object(est.kf, "update_scan_speed", return_value=0.) as fuse:
        assert est.add_lidar_scan(new) == "ok"
    np.testing.assert_allclose(match.call_args.args[-1], [.2, 0., .1])
    np.testing.assert_allclose(fuse.call_args.args[:2], [-.02, .3])
    np.testing.assert_allclose(fuse.call_args.args[2], [1., 0., 0.])
    bad_yaw = replace(motion, twist=np.array([.18, -.01, .5]))
    with patch("rover_estimation.estimator.match_scans", return_value=(bad_yaw, "ok")), \
         patch.object(est.kf, "update_scan_speed") as fuse:
        assert est._fuse_lidar_pair(old, new) == "gyro disagreement"
    fuse.assert_not_called()
    est._wheel_history[-1] = (1.30, (.36, .03, .4))
    with patch("rover_estimation.estimator.match_scans") as match:
        assert est._fuse_lidar_pair(old, new) == "changing wheel velocity"
    match.assert_not_called()


def test_long_scan_gap_reseeds_without_matching_or_retaining_slip():
    est = Estimator(EstimatorConfig(), WHEELS, .05)
    est.aligned, est.t = True, 2.
    est._scan_ref = scan(ROOM, (1.5, 1.5, 0.), 1.)
    est._slip_until = 2.1
    new = scan(ROOM, (1.5, 1.5, 0.), 1.9)
    with patch("rover_estimation.estimator.match_scans") as match:
        assert est.add_lidar_scan(new) == "scan gap"
    match.assert_not_called()
    assert est._scan_ref is new and not est.lidar_slip()


@pytest.mark.parametrize("instantaneous", [False, True])
def test_scan_callback_retries_capture_tf_and_drops_stale_scan(instantaneous):
    pytest.importorskip("rclpy")
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformException
    from rover_estimation.estimator_node import EstimatorNode

    stamp = Time(seconds=4)
    msg = LaserScan()
    msg.header.stamp, msg.header.frame_id = stamp.to_msg(), "laser_upright"
    msg.scan_time = .1
    accepted, lookups = [], []
    now = 4.1
    transform = TransformStamped().transform
    transform.translation.x, transform.rotation.w = 0.19, 1.

    def lookup(base, frame, capture):
        lookups.append((base, frame, capture.nanoseconds))
        if len(lookups) == 1:
            raise TransformException("waiting on capture transform")
        return SimpleNamespace(transform=transform)

    node = SimpleNamespace(
        base_frame="base_link", pending_scans=deque(), instantaneous_scans=instantaneous,
        get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=round(now * 1e9))),
        scan_tf=SimpleNamespace(lookup_transform=lookup),
        est=SimpleNamespace(t=4.1, aligned=True, cfg=EstimatorConfig(), add_lidar_scan=accepted.append),
    )
    node._drain_scans = lambda: EstimatorNode._drain_scans(node)
    EstimatorNode._on_scan(node, msg)
    assert len(node.pending_scans) == 1 and not accepted
    node._drain_scans()
    assert lookups == [("base_link", "laser_upright", stamp.nanoseconds)] * 2
    assert len(accepted) == 1 and accepted[0].mount_xy == (.19, 0.)
    assert accepted[0].midpoint == pytest.approx(4.0 if instantaneous else 4.05)
    now += CFG.max_age_s
    EstimatorNode._on_scan(node, msg)
    assert not node.pending_scans and len(accepted) == 1 and len(lookups) == 2
