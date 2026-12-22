"""/scan from a LiDAR that turns over with the chassis -> /scan_upright for SLAM and Nav2.

slam_toolbox caches a laser frame's planar extrinsics and bearing grid on
first use. For the D800's full circle, the relay expresses both faces in
the same base-aligned grid. TF follows the physical laser origin, so the
mount needs the same planar offset on both faces (docs/02).

While the estimator reports TRANSITION or ON_SIDE, and for `settle_s` after
it reports UPRIGHT or INVERTED again, scans are dropped: mid-flip the scan
plane sweeps the floor and ceiling.

Subscribes /scan (LaserScan), /rover/flip_state (FlipState, optional)
Publishes  /scan_upright (LaserScan), TF base_link -> laser_upright
"""
from collections import deque
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from rover_interfaces.msg import FlipState

from .scan_geometry import laser_axes, mask_self, upright


class ScanUpright(Node):
    def __init__(self):
        super().__init__("scan_upright")
        p = self.declare_parameter
        self.base = p("base_frame", "base_link").value
        self.odom = p("odom_frame", "odom").value
        self.frame = p("frame_id", "laser_upright").value
        self.settle = Duration(seconds=p("settle_s", 1.0).value)
        self.tf_wait = Duration(seconds=p("tf_wait_s", 0.25).value)
        # Own tyres and body are never obstacles (inverted G run, 2026-12-12).
        self.self_half = (p("self_half_x", 0.265).value, p("self_half_y", 0.28).value)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.br = TransformBroadcaster(self)
        self.scan_after = self.get_clock().now() + self.settle
        self.pending = deque(maxlen=8)
        self.flip_state = None
        self.relayed = False
        self.dropped = 0
        self.pub = self.create_publisher(LaserScan, "/scan_upright", qos_profile_sensor_data)
        self.create_subscription(FlipState, "/rover/flip_state", self._on_flip, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_timer(0.02, self._drain_scans)

    def _on_flip(self, m):
        settled = m.state in (FlipState.UPRIGHT, FlipState.INVERTED)
        if m.state != self.flip_state:
            self.pending.clear()
            self.scan_after = Time.from_msg(m.header.stamp) + self.settle if settled else None
        self.flip_state = m.state

    def _on_scan(self, m):
        stamp = Time.from_msg(m.header.stamp)
        if stamp.nanoseconds == 0:      # TF interprets zero as latest
            return
        if self.scan_after is None or stamp < self.scan_after:
            self.dropped += 1
            self.get_logger().info(f"holding scans: flip state {self.flip_state} not settled",
                                   throttle_duration_sec=10.0)
            return
        self.pending.append((stamp, m))
        self._drain_scans()

    def _drain_scans(self):
        if not self.pending:
            return
        now = self.get_clock().now()
        while self.pending:
            stamp, scan = self.pending[0]
            if now - stamp > self.tf_wait:
                self.dropped += 1
            elif not self._relay(scan, stamp):
                return
            self.pending.popleft()

    def _relay(self, m, stamp):
        try:
            t = self.tf.lookup_transform(self.base, m.header.frame_id, stamp)
            world = self.tf.lookup_transform(self.odom, m.header.frame_id, stamp)
        except TransformException as e:
            self.get_logger().debug(f"waiting for TF at scan capture: {e}", throttle_duration_sec=10.0)
            return False
        psi, base_z = laser_axes(t.transform.rotation)
        _, odom_z = laser_axes(world.transform.rotation)
        if abs(odom_z) < 0.9 or abs(base_z) < 0.9 or odom_z * base_z < 0:
            # The scan plane must be nearly horizontal, and base_link must
            # agree with odom about which way the laser faces.
            self.dropped += 1
            return True
        if not self.relayed:
            self.relayed = True
            self.get_logger().info("relaying scans in laser_upright")
        ranges, intensities, amin, amax, yaw = upright(
            m.ranges, m.intensities, m.angle_min, m.angle_max, m.angle_increment, psi, base_z < 0)
        tr = TransformStamped()
        tr.header.stamp, tr.header.frame_id, tr.child_frame_id = m.header.stamp, self.base, self.frame
        tr.transform.translation = t.transform.translation
        tr.transform.rotation.z, tr.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.br.sendTransform(tr)
        out = LaserScan()
        out.header.stamp, out.header.frame_id = m.header.stamp, self.frame
        out.angle_min, out.angle_max, out.angle_increment = amin, amax, m.angle_increment
        # The relayed bins may be reordered and share one capture-time TF.
        out.time_increment, out.scan_time = 0.0, m.scan_time
        out.range_min, out.range_max = m.range_min, m.range_max
        tx, ty = t.transform.translation.x, t.transform.translation.y
        out.ranges = mask_self(ranges, amin, m.angle_increment, tx, ty, yaw,
                               getattr(self, "self_half", (0.265, 0.28)))
        out.intensities = intensities
        self.pub.publish(out)
        return True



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
