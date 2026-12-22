import math

import numpy as np
import pytest

from rover_autonomy.flip_match import compose, inverse, match_scan, scan_points
from rover_autonomy.flip_recovery import LANDING_TIMEOUT_S, FlipGoalWait, Landing


def room_case():
    # A 5 cm room raster with a corner cut off, plus a rotated map origin.
    grid = np.zeros((140, 180), dtype=np.int8)
    grid[20:120, 20] = grid[20:120, 160] = 100
    grid[20, 20:161] = grid[119, 20:161] = 100
    grid[85:120, 75] = grid[85, 20:76] = 100
    resolution = .05
    sensor = (4.2, 3.1, .63)
    bearings = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    direction = np.array([np.cos(bearings + sensor[2]), np.sin(bearings + sensor[2])])
    distances = np.arange(.1, 8., .005)
    locations = (np.array(sensor[:2])[:, None, None] + direction[:, :, None] * distances) / resolution
    i, j = locations.astype(int)
    hits = grid[j.clip(0, grid.shape[0]-1), i.clip(0, grid.shape[1]-1)] == 100
    ranges = np.where(hits.any(axis=1), distances[hits.argmax(axis=1)], np.inf)
    points = scan_points(ranges, bearings[0], bearings[1] - bearings[0], .1, 8.)
    origin = (-1.6, 2., -.28)
    return grid, resolution, origin, points, compose(origin, sensor)


@pytest.mark.parametrize("dx,dy,dyaw", [(.14, -.12, .09), (-.1, .15, -.13), (0., 0., 0.)])
def test_rotation_and_translation_recovered_without_odometry_travel(dx, dy, dyaw):
    grid, res, origin, points, actual = room_case()
    prior = (actual[0] + dx, actual[1] + dy, actual[2] + dyaw)
    result = match_scan(grid, res, origin, points, prior)
    assert result is not None
    assert math.dist(result.pose[:2], actual[:2]) < .05
    assert abs(result.pose[2] - actual[2]) < math.radians(2)
    # An odometry pose at the same fixed capture time yields a corrected map -> odom.
    odom_laser = (2.4, -.5, .21)
    correction = compose(result.pose, inverse(odom_laser))
    assert compose(correction, odom_laser) == pytest.approx(result.pose)


def test_corridor_with_unconstrained_along_wall_motion_is_rejected():
    grid = np.zeros((100, 260), dtype=np.int8)
    grid[30, :], grid[70, :] = 100, 100
    y = np.repeat([-1., 1.], 60)
    points = np.array([np.tile(np.linspace(-3., 3., 60), 2), y])
    assert match_scan(grid, .05, (0., 0., 0.), points, (6., 2.525, 0.)) is None


def test_rasterized_walls_keep_a_supported_prior_inside_the_winning_basin():
    grid, res, origin, points, prior = room_case()
    # Move the raster by less than half a cell while keeping the true pose.
    origin = (origin[0] - .02, origin[1], origin[2])
    result = match_scan(grid, res, origin, points, prior)
    assert result is not None
    assert result.pose == pytest.approx(prior)
    assert result.inlier_fraction >= .4


def test_expired_landing_scan_leaves_the_window_open_for_a_fresh_scan():
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from unittest.mock import Mock

    from rclpy.duration import Duration
    from rclpy.time import Time
    from rover_autonomy.flip_localization_node import FlipLocalization

    finish = Mock()
    node = SimpleNamespace(landing_stamp=1, deadline=math.inf, pending_scan=(Time(seconds=1), None),
                           landing_attempts=dict(received=1, expired=0, missing_tf=0, unsupported=0),
                           landing_map=object(), correction=object(), source_stamp=0,
                           tolerance=Duration(seconds=.3), get_clock=lambda: Mock(now=lambda: Time(seconds=1.5)),
                           _finish=finish)
    FlipLocalization._update_landing(node)
    assert node.pending_scan is None and node.landing_stamp == 1
    assert node.landing_attempts["expired"] == 1
    finish.assert_not_called()

    node.deadline = -math.inf
    FlipLocalization._update_landing(node)
    finish.assert_called_once_with("no timely post-landing scan")


def test_inconclusive_first_scan_can_retry_within_the_same_landing_window():
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from unittest.mock import Mock

    from rclpy.duration import Duration
    from rclpy.time import Time
    from rover_autonomy.flip_localization_node import FlipLocalization

    base, grid = object(), object()
    first, second = Time(seconds=1), Time(seconds=1.1)
    fit = Mock(side_effect=[None, SimpleNamespace(pose=(1., 2., 0.), inlier_fraction=.5)])
    node = SimpleNamespace(
        landing_stamp=1, deadline=math.inf, pending_scan=(first, SimpleNamespace(header=SimpleNamespace(frame_id="laser"))),
        landing_attempts=dict(received=1, expired=0, missing_tf=0, unsupported=0),
        landing_map=grid, correction=object(), source_stamp=0,
        tolerance=Duration(seconds=.3), get_clock=lambda: Mock(now=lambda: second),
        _scan_frames=Mock(return_value=(base, (0., 0., 0.), (1., 2., 0.))),
        _fit=fit, _finish=Mock(), _set_correction=Mock(), _broadcast=Mock(),
    )
    _, scan = node.pending_scan
    FlipLocalization._update_landing(node)
    assert node.pending_scan is None and node.landing_map is grid and node.deadline == math.inf
    assert node.landing_attempts["unsupported"] == 1
    node._finish.assert_not_called()
    node.pending_scan = second, scan
    FlipLocalization._update_landing(node)
    node._set_correction.assert_called_once_with(second, base, (1., 2., 0.))
    node._finish.assert_called_once_with("upright scan matched to occupancy map", (1., 2., 0.), .5, 0.)


def test_native_pose_must_rejoin_after_landing_at_its_capture_pose():
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from unittest.mock import Mock

    from geometry_msgs.msg import Pose
    from rclpy.time import Time
    from rover_autonomy.flip_localization_node import FlipLocalization

    base = object()
    stamp = Time(seconds=18.296)
    pose = Pose()
    pose.position.x, pose.position.y = .6496, .4129
    pose.orientation.w = 1.
    node = SimpleNamespace(
        correction=object(), source_stamp=14_866_000_000, landing_stamp=17_269_000_000,
        native_rejoin=17_269_000_000, pending_native=(stamp, pose),
        landing=SimpleNamespace(unsettled=False), map=SimpleNamespace(info=SimpleNamespace(resolution=.05)),
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=19)),
        tf=SimpleNamespace(lookup_transform=Mock(return_value=SimpleNamespace(transform=base))),
        odom="odom", base="base_link", _map_base=Mock(return_value=(.3756, .1903, 0.)),
        _report_native=Mock(), _set_correction=Mock(), _broadcast=Mock(), get_logger=Mock(),
    )
    FlipLocalization._update_native(node)
    node.tf.lookup_transform.assert_not_called()
    assert node.pending_native == (stamp, pose)
    node.landing_stamp = None
    FlipLocalization._update_native(node)
    assert node.pending_native is None and node.native_rejoin == 17_269_000_000
    args = node._report_native.call_args.args
    assert args[:2] == ("native_rejected", stamp) and args[2] == pytest.approx(.3531, abs=.0001)
    node._set_correction.assert_not_called()
    node._broadcast.assert_not_called()

    next_stamp = Time(seconds=18.8)
    pose.position.x, pose.position.y = .40, .21
    node.pending_native = next_stamp, pose
    FlipLocalization._update_native(node)
    node.tf.lookup_transform.assert_called_with("odom", "base_link", next_stamp)
    node._set_correction.assert_called_once_with(next_stamp, base, (.40, .21, 0.))
    assert node.native_rejoin is None


def test_no_map_support_and_invalid_returns_are_rejected():
    grid, res, origin, points, actual = room_case()
    assert match_scan(np.full_like(grid, -1), res, origin, points, actual) is None
    empty = scan_points([float("inf"), float("nan"), .05, 12.], 0., .01, .1, 12.)
    assert match_scan(grid, res, origin, empty, actual) is None


def test_landing_edges_include_back_to_same_face_but_exclude_startup_and_old_state():
    state = Landing()
    assert state.observe(1, False) is None
    assert state.observe(2, False) is None
    assert state.observe(3, None) is None
    assert state.observe(2, True) is None
    assert state.observe(4, False) == 4
    assert state.observe(5, True) == 5
    assert state.observe(6, True) is None


def test_mission_wait_matches_landing_and_waits_for_tf_or_uses_bounded_fallback():
    wait = FlipGoalWait()
    wait.observe(1, False, 1.)
    wait.observe(2, None, 2.)
    assert not wait.waiting(2., None)
    wait.observe(3, True, 3.)
    wait.result(2, None)
    assert wait.waiting(3., None)
    wait.result(3, 100)
    assert wait.waiting(4., 99)
    assert wait.correction_to_check(4., 99) is None
    assert wait.correction_to_check(4., 100) == 100
    assert not wait.waiting(4., 100)
    wait.observe(4, False, 5.)
    wait.result(4, None)
    assert not wait.waiting(5., 100)
    wait.observe(5, True, 6.)
    assert wait.waiting(6. + LANDING_TIMEOUT_S - .01, None)
    assert not wait.waiting(6. + LANDING_TIMEOUT_S, None)
