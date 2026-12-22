from array import array
from collections import deque
import math
from types import SimpleNamespace

import pytest

from rover_lidar.scan_geometry import laser_axes, upright


@pytest.mark.parametrize("angle_min", [0., -math.pi])
@pytest.mark.parametrize("yaw,z_down", [(0., False), (0., True), (math.pi, True), (math.pi / 6, True)])
def test_full_circle_keeps_its_grid_and_places_each_return_at_its_physical_bearing(angle_min, yaw, z_down):
    n = 360
    step = math.tau / n
    angle_max = angle_min + (n - 1) * step
    ranges = list(range(n))
    intensity = [i + 1000 for i in ranges]
    out, strengths, amin, amax, tf_yaw = upright(ranges, intensity, angle_min, angle_max, step, yaw, z_down)
    assert (amin, amax, tf_yaw) == (angle_min, angle_max, 0.)
    assert sorted(out) == ranges
    for i, raw in enumerate(out):
        physical = yaw + (-1 if z_down else 1) * (angle_min + raw * step)
        assert math.remainder(amin + i * step - physical, math.tau) == pytest.approx(0.)
        assert strengths[i] == intensity[raw]


def test_partial_scan_mirrors_about_the_projected_laser_heading():
    out = upright([1, 2, 3], [], -0.2, 0.8, 0.5, 0.4, True)
    assert out == ([3, 2, 1], [], -0.8, 0.2, 0.4)


def test_ros_float_arrays_keep_the_same_bins_without_boxing():
    inputs = array("f", [1., 2., 3., 4.]), array("f", [5., 6., 7., 8.])
    bounds = -math.pi, math.pi / 2, math.pi / 2, 0., True
    raw, strength, *angles = upright(*inputs, *bounds)
    expected = upright(*map(list, inputs), *bounds)
    assert isinstance(raw, array) and isinstance(strength, array)
    assert (list(raw), list(strength), *angles) == expected


def test_laser_axes_distinguish_roll_and_pitch_turnovers():
    assert laser_axes(SimpleNamespace(x=1., y=0., z=0., w=0.)) == (0., -1.)
    assert laser_axes(SimpleNamespace(x=0., y=1., z=0., w=0.)) == (math.pi, -1.)


def test_capture_tf_is_retried_and_tilted_or_pre_settle_scans_are_discarded():
    pytest.importorskip("rclpy")
    from geometry_msgs.msg import TransformStamped
    from rclpy.duration import Duration
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformException
    from rover_lidar.scan_upright import ScanUpright
    from rover_interfaces.msg import FlipState

    def at(sec):
        return Time.from_msg(Time(nanoseconds=round(sec * 1e9)).to_msg())

    sent, transforms, requests = [], [], []
    capture = at(5.)
    m = LaserScan()
    m.header.frame_id, m.header.stamp = "laser", capture.to_msg()
    m.ranges = [1., 2., 3.]
    m.angle_min, m.angle_max, m.angle_increment = -.5, .5, .5
    available, tilted = False, False
    now = 5.1

    def lookup(target, source, stamp):
        assert source == "laser" and stamp == capture
        requests.append(target)
        if not available:
            raise TransformException("capture TF is still arriving")
        tf = TransformStamped()
        tf.transform.rotation.x = math.sqrt(.5) if target == "odom" and tilted else 1.
        tf.transform.rotation.w = math.sqrt(.5) if target == "odom" and tilted else 0.
        return tf

    node = SimpleNamespace(
        base="base_link", odom="odom", frame="laser_upright", relayed=False, dropped=0,
        pending=deque(), tf_wait=Duration(seconds=.25), scan_after=at(4.9), flip_state=FlipState.UPRIGHT,
        settle=Duration(seconds=1.), get_clock=lambda: SimpleNamespace(now=lambda: at(now)),
        get_logger=lambda: SimpleNamespace(info=lambda *a, **k: None, debug=lambda *a, **k: None),
        tf=SimpleNamespace(lookup_transform=lookup), pub=SimpleNamespace(publish=sent.append),
        br=SimpleNamespace(sendTransform=transforms.append))
    node._relay = lambda scan, stamp: ScanUpright._relay(node, scan, stamp)
    node._drain_scans = lambda: ScanUpright._drain_scans(node)

    ScanUpright._on_scan(node, m)
    assert not sent and len(node.pending) == 1
    available = True
    node._drain_scans()
    assert requests == ["base_link", "base_link", "odom"]
    assert list(sent[0].ranges) == [3., 2., 1.]
    assert sent[0].header.stamp == transforms[0].header.stamp == m.header.stamp
    assert not node.pending

    tilted = True
    ScanUpright._on_scan(node, m)

    available = False
    ScanUpright._on_scan(node, m)
    now = 5.3
    node._drain_scans()
    assert not node.pending

    now = 5.1
    ScanUpright._on_scan(node, m)
    assert node.pending
    state = FlipState()
    state.state = FlipState.TRANSITION
    ScanUpright._on_flip(node, state)
    assert not node.pending and node.scan_after is None
    state.state, state.header.stamp = FlipState.INVERTED, at(4.1).to_msg()
    ScanUpright._on_flip(node, state)
    assert node.scan_after == at(5.1)
    ScanUpright._on_scan(node, m)
    assert node.dropped == 3 and len(sent) == len(transforms) == 1


def test_own_tyre_returns_are_masked_on_either_face():
    from rover_lidar.scan_geometry import mask_self
    n = 360
    inc = 2 * math.pi / n
    ranges = [math.inf] * n
    ranges[90] = 0.2      # tyre beside a lid LiDAR at the base origin
    ranges[0] = 0.5       # obstacle ahead, outside the body
    ranges[45] = 0.3      # diagonal point at (0.21, 0.21): inside the box
    out = mask_self(ranges, 0.0, inc, 0.0, 0.0, 0.0, (0.265, 0.28))
    assert math.isinf(out[90]) and math.isinf(out[45]) and out[0] == 0.5
    # A rotated relay frame and an offset mount still test the base_link box.
    out = mask_self(ranges, 0.0, inc, 0.1, 0.0, math.pi, (0.265, 0.28))
    assert out[0] == 0.5   # points to x = -0.4: outside
    assert math.isinf(out[90])
