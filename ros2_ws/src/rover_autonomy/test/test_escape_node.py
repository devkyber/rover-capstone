"""Check the selected and diagnostic outputs of the production ROS callbacks."""
import json
import math
import time
from unittest.mock import Mock

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import Point32, PolygonStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from rover_autonomy.escape_node import Escape, moving


def scan(node, front=2.0):
    m = LaserScan()
    m.header.stamp = node.get_clock().now().to_msg()
    m.header.frame_id = "base_link"
    m.angle_min, m.angle_increment = -math.pi, math.pi / 180.0
    m.range_min, m.range_max = 0.05, 10.0
    m.ranges = [2.0] * 360
    m.ranges[0] = 1.0           # nearest surface is behind, preferred escape is forward
    m.ranges[180] = front
    return m


def velocity():
    msg = Twist()
    msg.linear.x = 0.1
    return msg


def test_axis_profile_drops_pursuit_arc_and_smoother_overlap(node):
    node._end("switching control profile")
    node.axis_motion = True
    node.axis_requested = Mock()
    mixed = velocity()
    mixed.angular.z = 0.3
    node._on_requested(mixed)
    requested = node.axis_requested.publish.call_args[0][0]
    assert requested.linear.x == 0.1 and requested.angular.z == 0.0
    node._on_smoothed(mixed)
    assert not moving(node.selected.publish.call_args[0][0])
    node._on_smoothed(requested)
    assert node.selected.publish.call_args[0][0].linear.x == 0.1
    yaw = Twist()
    yaw.angular.z = -0.2
    node._on_requested(yaw)
    assert node.axis_requested.publish.call_args[0][0].angular.z == -0.2


def test_limited_steering_passes_reachable_arcs_and_eases_tight_ones(node):
    import json as _json
    from rover_core.swerve import Wheel
    node._end("switching control profile")
    node.axis_motion = True
    node.axis_requested = Mock()
    d = math.radians
    node.steer_wheels = [Wheel("FL", 0.13975, 0.121, 0.107, d(-96), d(15)),
                         Wheel("FR", 0.13975, -0.121, -0.107, d(-15), d(96)),
                         Wheel("RL", -0.13975, 0.121, 0.107, d(-15), d(96)),
                         Wheel("RR", -0.13975, -0.121, -0.107, d(-96), d(15))]
    arc = velocity()
    arc.angular.z = 0.1                       # 1 m radius: reachable, passed as is
    node._on_requested(arc)
    out = node.axis_requested.publish.call_args[0][0]
    assert out.linear.x == 0.1 and out.angular.z == 0.1
    node._on_smoothed(arc)
    sent = node.selected.publish.call_args[0][0]
    assert sent.linear.x == 0.1 and sent.angular.z == 0.1
    tight = velocity()
    tight.angular.z = 0.5                     # 0.2 m radius: eased to the widest reachable arc
    node._on_requested(tight)
    out = node.axis_requested.publish.call_args[0][0]
    assert out.linear.x == 0.1 and 0.0 < out.angular.z < 0.5


def status(state):
    return String(data=json.dumps({"state": state}))


@pytest.fixture
def node():
    rclpy.init(args=[])
    n = Escape()
    try:
        n.selected, n.recovery = Mock(), Mock()
        n._on_drive(String(data='{"ready":true,"estop":false}'))
        n._on_mission(status("GOTO"))
        fp = PolygonStamped()
        fp.header.stamp = n.get_clock().now().to_msg()
        fp.header.frame_id = "base_link"
        fp.polygon.points = [Point32(x=x, y=y) for x, y in
                             ((0.23, 0.28), (0.23, -0.28), (-0.23, -0.28), (-0.23, 0.28))]
        n._on_footprint(fp)
        assert n.half_len == pytest.approx(0.23) and n.half_wid == pytest.approx(0.28)
        n._on_scan(scan(n))
        odom = Odometry()
        odom.header.stamp = n.get_clock().now().to_msg()
        n._on_odom(odom)
        n._on_nav(velocity())
        n.want_since -= n.wedged_s + 0.1
        n._tick()
        n._tick()
        assert n.escaping and n.recovery.publish.call_args[0][0].linear.x > 0.05
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("fault", ["pause", "cancel", "DONE", "IDLE", "FAILED", "PAUSED",
                                    "human crossing", "scan expired", "stale stamp", "odometry",
                                    "mission lost", "invalid scan", "missing sector", "missing TF",
                                    "teleop", "estop", "bus fault", "drive status lost", "footprint expired", "empty footprint"])
def test_recovery_rechecks_authority_and_observations(node, fault):
    if fault in ("pause", "cancel"):
        node._on_command(String(data=json.dumps({"action": fault})))
    elif fault in ("DONE", "IDLE", "FAILED", "PAUSED"):
        node._on_mission(status(fault))
    elif fault == "human crossing":
        node._on_scan(scan(node, front=node.half_len + node.margin + 0.005))
    elif fault == "scan expired":
        node.scan_until = time.monotonic() - 0.01
    elif fault == "stale stamp":
        m = scan(node)
        m.header.stamp.sec -= 1
        node._on_scan(m)
    elif fault == "odometry":
        node.odom_until = time.monotonic() - 0.01
    elif fault == "mission lost":
        node.mission_until = time.monotonic() - 0.01
    elif fault in ("missing sector", "invalid scan"):
        m = scan(node)
        for i in range(90 if fault == "missing sector" else len(m.ranges)):
            m.ranges[i] = math.nan
        node._on_scan(m)
    elif fault == "missing TF":
        m = scan(node)
        m.header.frame_id = "disconnected_laser"
        node._on_scan(m)
    elif fault == "footprint expired":
        node.footprint_until = -math.inf
    elif fault == "empty footprint":
        node._on_footprint(PolygonStamped())
    elif fault == "bus fault":
        node._on_drive(String(data='{"ready":false,"estop":false}'))
    elif fault == "drive status lost":
        node.drive_until = -math.inf
    elif fault == "teleop":
        node._on_teleop(velocity())
    elif fault == "estop":
        node._on_estop(Bool(data=True))
    node._tick()
    assert node.escaping is None
    assert not moving(node.recovery.publish.call_args[0][0])
    assert not moving(node.selected.publish.call_args[0][0])
    if fault not in ("human crossing", "missing sector"):
        node._on_smoothed(velocity())
        assert not moving(node.selected.publish.call_args[0][0])


def test_canceled_recovery_ignores_late_active_status_until_new_mission(node):
    node._on_command(String(data='{"action":"cancel"}'))
    node._on_mission(status("GOTO"))
    node._on_smoothed(velocity())
    assert not moving(node.selected.publish.call_args[0][0])
    node._on_command(String(data='{"action":"goto"}'))
    node._on_mission(status("GOTO"))
    node._on_smoothed(velocity())
    assert not moving(node.selected.publish.call_args[0][0])
    node._on_command(String(data='{"action":"goto","x":1,"y":0}'))
    node._on_mission(status("GOTO"))
    node._on_smoothed(velocity())
    assert moving(node.selected.publish.call_args[0][0])
    assert not node.escaping


def test_tilted_odom_costmap_uses_forward_planar_pose():
    from types import SimpleNamespace
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    t = TransformStamped()
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
        14.6162565268, 5.4439132704, .4012862195)
    q = t.transform.rotation
    q.x, q.y, q.z, q.w = .0300951470, .0601077793, -.7745641394, -.6289131346
    fp = PolygonStamped()
    fp.header.frame_id = "odom"
    fp.header.stamp.sec = 123
    fp.polygon.points = [Point32(x=x, y=y) for x, y in (
        (14.2992773, 5.6374316), (14.8275576, 5.7493262),
        (14.9332352, 5.2503953), (14.4049559, 5.1385007))]
    n = SimpleNamespace(pending_footprint=fp, tf=Mock(), base="base_link",
                        nominal_half=(.21, .26), _expiry=lambda stamp, age, now: now+age)
    n.tf.lookup_transform.return_value = t
    Escape._update_footprint(n)
    n.tf.lookup_transform.assert_called_once_with("odom", "base_link", Time.from_msg(fp.header.stamp))
    assert (n.half_len, n.half_wid) == pytest.approx((.255, .270), abs=2e-6)
    assert n.pending_footprint is None
    n.pending_footprint = fp
    q.w = float("nan")
    Escape._update_footprint(n)
    assert n.footprint_until == -math.inf


@pytest.mark.parametrize("yaw", [0., -.4, 1.71, -3.13])
def test_planar_footprint_retains_real_asymmetry(yaw):
    from rover_autonomy.escape_node import planar_footprint
    import numpy as np
    p = np.array([[.32, .31], [.32, -.27], [-.28, -.27], [-.28, .31]])
    c, s = math.cos(yaw), math.sin(yaw)
    world = p @ np.array([[c, s], [-s, c]]) + (85., -32.)
    np.testing.assert_allclose(planar_footprint(world, 85., -32., yaw), p, atol=1e-10)
