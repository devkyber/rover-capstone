"""Publish scan and map-fit health to the mission layer."""
from dataclasses import fields
import json
from math import hypot, remainder, tau

from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener
from rover_interfaces.msg import Decision, FlipState
from rover_lidar.scan_geometry import laser_axes, raw_bearings

from .flip_recovery import Landing, RECOVERY_DECIDER, VERIFICATION_DECIDER
from .inverted_health import InvertedLimits, inverted_report, scan_quality
from .localization_health import (HealthLimits, LocalizationHealth, PERIOD_S, POSE_TOPIC, TOPIC,
                                  correction, stamp_ns)


def _vertical(q):
    return (2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x),
            1 - 2 * (q.x * q.x + q.y * q.y))


class LocalizationHealthNode(Node):
    def __init__(self):
        super().__init__("localization_health")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "base_link").value
        self.raw_laser_frame = p("raw_laser_frame", "laser").value
        self.base_height = p("base_height", 0.).value
        self.travel_distance = p("minimum_travel_distance", 0.).value
        self.travel_heading = p("minimum_travel_heading", 0.).value
        self.laser_topic = p("scan_topic", "/scan_upright").value
        defaults = HealthLimits()
        self.health = LocalizationHealth(HealthLimits(**{
            f.name: p(f.name, getattr(defaults, f.name)).value for f in fields(defaults)
        }))
        defaults = InvertedLimits()
        self.inverted_limits = InvertedLimits(**{
            f.name: p("inverted_" + f.name, getattr(defaults, f.name)).value for f in fields(defaults)
        })
        self.landing = Landing()
        self.episode = None
        self.scan = self.quality = self.match = self.verified = None
        self.fit_base = self.scan_base = None
        self.fit_stamp = 0
        self.quality_stamp = 0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(String, TOPIC, 1)
        # Deeper best-effort queue: a CPU-starved Python executor overflowed the
        # default depth 5 and lost scans (vehicle 2026-12-11: recorder 10 Hz, here 4 Hz).
        scan_qos = QoSProfile(depth=20, reliability=qos_profile_sensor_data.reliability,
                              durability=qos_profile_sensor_data.durability)
        self.create_subscription(LaserScan, self.laser_topic, self._scan, scan_qos)
        self.create_subscription(TFMessage, "/tf", self._tf, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, POSE_TOPIC, self._pose, qos_profile_sensor_data)
        self.create_subscription(FlipState, "/rover/flip_state", self._flip, 10)
        self.create_subscription(Decision, "/rover/decision", self._match, 10)
        self.create_timer(PERIOD_S, self._publish)

    def _time(self, header):
        now = self.get_clock().now().nanoseconds
        stamp = stamp_ns(header)
        return now * 1e-9, stamp, (now - stamp) * 1e-9

    def _scan(self, msg):
        self.health.scan(*self._time(msg.header))
        if self.episode is not None and stamp_ns(msg.header) >= self.episode:
            self.scan = msg

    def _flip(self, msg):
        stamp = stamp_ns(msg.header)
        if stamp <= self.landing.stamp:
            return
        face = msg.inverted if msg.state in (FlipState.UPRIGHT, FlipState.INVERTED) else None
        landed = self.landing.observe(stamp, face)
        episode = (landed or self.episode or stamp) if face else None
        if episode != self.episode:
            self.episode = episode
            self.scan = self.quality = self.match = self.verified = None
            self.fit_base = self.scan_base = None
            self.fit_stamp = 0
            self.quality_stamp = 0

    def _match(self, msg):
        if msg.decider not in (RECOVERY_DECIDER, VERIFICATION_DECIDER) or msg.action != "matched":
            return
        data = json.loads(msg.inputs_json)
        if self.episode is not None and data["landing_stamp_ns"] == self.episode:
            evidence = data["scan_stamp_ns"], data["inlier_fraction"]
            if msg.decider == RECOVERY_DECIDER:
                self.match = evidence
            else:
                self.verified = evidence

    def _measure_scan(self):
        scan = self.scan
        if scan is None or stamp_ns(scan.header) <= self.quality_stamp:
            return
        stamp = Time.from_msg(scan.header.stamp)
        try:
            physical = self.tf.lookup_transform(self.odom_frame, self.raw_laser_frame, stamp).transform
            mount = self.tf.lookup_transform(self.base_frame, self.raw_laser_frame, stamp).transform
            base = self.tf.lookup_transform(self.odom_frame, self.base_frame, stamp).transform
        except TransformException:
            return  # TF and the scan can arrive in either order.
        yaw, z = laser_axes(mount.rotation)
        offset, sign = raw_bearings(len(scan.ranges), scan.angle_min, scan.angle_increment, yaw, z < 0)
        height = self.base_height + physical.translation.z - base.translation.z
        self.quality = scan_quality(
            scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
            height, _vertical(physical.rotation), offset, sign, self.inverted_limits)
        self.quality_stamp = stamp.nanoseconds
        self.scan_base = base

    def _near_fit(self):
        if self.fit_base is None or self.scan_base is None:
            return False
        a, b = self.fit_base.translation, self.scan_base.translation
        yaw = laser_axes(self.scan_base.rotation)[0] - laser_axes(self.fit_base.rotation)[0]
        return (hypot(b.x - a.x, b.y - a.y) <= self.travel_distance
                and abs(remainder(yaw, tau)) <= self.travel_heading)

    def _remember_fit(self, stamp):
        if stamp <= self.fit_stamp:
            return
        try:
            self.fit_base = self.tf.lookup_transform(
                self.odom_frame, self.base_frame, Time(nanoseconds=stamp)).transform
        except TransformException:
            return
        self.fit_stamp = stamp

    def _tf(self, msg):
        for tf in msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == (self.map_frame, self.odom_frame):
                now, stamp, delay = self._time(tf.header)
                self.health.tf(now, stamp, correction(tf), delay)

    def _pose(self, msg):
        if msg.header.frame_id == self.map_frame:
            now, stamp, delay = self._time(msg.header)
            self.health.covariance(now, stamp, msg.pose.covariance, delay)

    def _publish(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        report = self.health.update(now)
        report["stamp_s"] = now
        report["inverted"] = None
        if self.episode is not None:
            self._measure_scan()
            fresh = 0 <= now - self.quality_stamp * 1e-9 < self.health.limits.degraded_age_s
            report["inverted"] = inverted_report(
                self.episode, now, self.quality if fresh else None, self.match, report,
                self.health.pose_stamp, self.inverted_limits, near_fit=self._near_fit(), verified=self.verified)
            reason = report["inverted"]["reason"]
            if reason == "inverted_b5_match":
                self._remember_fit(self.match[0])
            elif reason == "inverted_map_verified":
                self._remember_fit(self.verified[0])
            elif reason == "inverted_slam_fit":
                self._remember_fit(self.health.pose_stamp)
            report["reasons"].append(reason)
        self.pub.publish(String(data=json.dumps(report, allow_nan=False)))


def main():
    rclpy.init()
    node = LocalizationHealthNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
