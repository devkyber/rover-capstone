"""/scan from a LiDAR that turns over with the chassis -> /scan_upright for SLAM and Nav2.

slam_toolbox decides once, when it first sees a laser frame, whether that
laser is upside down. On this chassis the D800 turns over with chassis_link
whenever the rover flips, so after a flip SLAM would read every scan
mirrored (in simulation: SLAM error 0.44 m mean and every goal failed while
inverted). This node republishes each scan in `laser_upright`, a frame on
base_link that is always upright:

  laser z up in base_link:    ranges unchanged
  laser z down (flipped):     ranges reversed, angles negated

    beam at angle a in `laser` points along  psi + a  (z up)
                                        or   psi - a  (z down)
  where psi is the heading of the laser x axis in base_link, so the upright
  scan at angle b = -a holds the same range: the array is just reversed.

laser_upright sits at the laser origin in base_link with yaw psi; it is
published with each scan, so it follows a flip. If the LiDAR is not on the
flip axis its origin moves across the axis when the rover turns over
(y -> -y for a roll flip); slam_toolbox keeps the offset it saw first, so
mount the LiDAR on the flip axis (docs/02).

While the estimator reports TRANSITION or ON_SIDE, and for `settle_s` after
it reports UPRIGHT or INVERTED again, scans are dropped: mid-flip the scan
plane sweeps the floor and ceiling.

Subscribes /scan (LaserScan), /rover/flip_state (FlipState, optional)
Publishes  /scan_upright (LaserScan), TF base_link -> laser_upright
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from rover_interfaces.msg import FlipState


def upright(ranges, angle_min, angle_max, z_down):
    """(ranges, angle_min, angle_max) of the same scan seen from an upright frame."""
    if not z_down:
        return list(ranges), angle_min, angle_max
    return list(ranges)[::-1], -angle_max, -angle_min


class ScanUpright(Node):
    def __init__(self):
        super().__init__("scan_upright")
        p = self.declare_parameter
        self.base = p("base_frame", "base_link").value
        self.frame = p("frame_id", "laser_upright").value
        self.settle_s = float(p("settle_s", 1.0).value)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.br = TransformBroadcaster(self)
        self.flip_ok_since = time.monotonic()
        self.flip_state = None
        self.relayed = False
        self.dropped = 0
        self.pub = self.create_publisher(LaserScan, "/scan_upright", qos_profile_sensor_data)
        self.create_subscription(FlipState, "/rover/flip_state", self._on_flip, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)

    def _on_flip(self, m):
        settled = m.state in (FlipState.UPRIGHT, FlipState.INVERTED)
        if not settled or m.state != self.flip_state:
            self.flip_ok_since = time.monotonic() if settled else math.inf
        self.flip_state = m.state

    def _on_scan(self, m):
        if time.monotonic() - self.flip_ok_since < self.settle_s or self.flip_ok_since == math.inf:
            self.dropped += 1
            self.get_logger().info(f"holding scans: flip state {self.flip_state} not settled",
                                   throttle_duration_sec=10.0)
            return
        try:
            t = self.tf.lookup_transform(self.base, m.header.frame_id, Time())
        except TransformException as e:
            self.get_logger().warn(f"no {self.base} <- {m.header.frame_id} transform yet: {e}",
                                   throttle_duration_sec=10.0)
            return
        q = t.transform.rotation
        w, x, y, z = q.w, q.x, q.y, q.z
        # Columns of the rotation laser -> base: x axis and z axis.
        xa = np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])
        za = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
        if abs(za[2]) < 0.9:                     # laser plane not level: not a usable scan
            self.dropped += 1
            return
        if not self.relayed:
            self.relayed = True
            self.get_logger().info("relaying scans in laser_upright")
        psi = math.atan2(xa[1], xa[0])
        ranges, amin, amax = upright(m.ranges, m.angle_min, m.angle_max, za[2] < 0)
        tr = TransformStamped()
        tr.header.stamp, tr.header.frame_id, tr.child_frame_id = m.header.stamp, self.base, self.frame
        tr.transform.translation = t.transform.translation
        tr.transform.rotation.z, tr.transform.rotation.w = math.sin(psi / 2), math.cos(psi / 2)
        self.br.sendTransform(tr)
        out = LaserScan()
        out.header.stamp, out.header.frame_id = m.header.stamp, self.frame
        out.angle_min, out.angle_max, out.angle_increment = amin, amax, m.angle_increment
        out.time_increment, out.scan_time = m.time_increment, m.scan_time
        out.range_min, out.range_max = m.range_min, m.range_max
        out.ranges = ranges
        out.intensities = list(m.intensities)[::-1] if za[2] < 0 else list(m.intensities)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanUpright()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
