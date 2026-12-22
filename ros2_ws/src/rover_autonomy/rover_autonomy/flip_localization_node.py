"""Publish map -> odom and verify the inverted fit between native keyframes."""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from rover_drive.sensor_qos import sensor_input_qos

from rover_interfaces.msg import Decision, FlipState
from rover_lidar.scan_geometry import laser_axes

from .flip_match import agrees_with_prior, compose, inverse, match_scan, scan_points
from .flip_recovery import (FIT_CHECK_PERIOD_S, LANDING_TIMEOUT_S, RECOVERY_DECIDER, SLAM_NATIVE_TF_TOPIC,
                            VERIFICATION_DECIDER, Landing)

NATIVE_POSE_MAX_AGE = Duration(seconds=2.)
# A native fit must rejoin the carried pose after a turnover. Larger
# corrections need the independent landing scan match.
NATIVE_REJOIN_RAD = math.radians(12.)


def _planar(position, orientation):
    return (position.x, position.y, laser_axes(orientation)[0])


def _rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


class FlipLocalization(Node):
    def __init__(self, shared_tf=None):
        super().__init__("flip_localization")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.odom = p("odom_frame", "odom").value
        self.base = p("base_frame", "base_link").value
        self.min_range = p("min_laser_range", 0.).value
        self.max_range = p("max_laser_range", 12.).value
        self.tolerance = Duration(seconds=p("transform_timeout", .3).value)
        self.tf = Buffer() if shared_tf is None else shared_tf
        self.listener = TransformListener(self.tf, self) if shared_tf is None else None
        self.broadcaster = TransformBroadcaster(self)
        self.landing = Landing()
        self.map = self.landing_map = None
        self.landing_stamp = None
        self.landing_attempts = {}
        self.deadline = 0.
        self.pending_scan = self.pending_native = None
        self.native_rejoin = None
        self.inverted_episode = self.verification = None
        self.last_verification = 0
        self.scan_stamp = self.source_stamp = self.published_stamp = 0
        self.correction = None
        self.result_pub = self.create_publisher(Decision, "/rover/decision", 10)
        self.create_subscription(FlipState, "/rover/flip_state", self._on_flip, 10)
        self.create_subscription(OccupancyGrid, "/map", self._on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseWithCovarianceStamped, "pose", self._on_native, 10)
        self.native_tf_sub = self.create_subscription(
            TFMessage, SLAM_NATIVE_TF_TOPIC, self._bootstrap_native_tf, sensor_input_qos)
        self.create_subscription(LaserScan, p("scan_topic", "/scan_upright").value,
                                 self._on_scan, sensor_input_qos)
        self.create_timer(p("publish_period", .05).value, self._update)

    def _on_map(self, message):
        if message.header.frame_id == self.map_frame:
            self.map = message

    def _on_flip(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if stamp <= self.landing.stamp:
            return
        face = message.inverted if message.state in (FlipState.UPRIGHT, FlipState.INVERTED) else None
        landed = self.landing.observe(stamp, face)
        if landed is not None or not face or self.inverted_episode is None:
            self.inverted_episode = (landed or stamp) if face else None
            self.verification = None
        if self.landing.unsettled:
            self.landing_stamp = self.pending_scan = self.landing_map = None
        if landed is not None:
            self.landing_stamp, self.landing_map = landed, self.map
            self.native_rejoin = landed
            self.landing_attempts = dict(received=0, expired=0, missing_tf=0, unsupported=0)
            self.pending_scan = None
            self.deadline = time.monotonic() + LANDING_TIMEOUT_S

    def _on_native(self, message):
        stamp = Time.from_msg(message.header.stamp)
        if (message.header.frame_id == self.map_frame and stamp.nanoseconds > self.source_stamp
                and (self.pending_native is None or stamp > self.pending_native[0])):
            self.pending_native = (stamp, message.pose.pose)
            self._update_native()

    def _bootstrap_native_tf(self, message):
        if self.native_tf_sub is None:
            return
        # A stationary mapper may publish its first accepted pose just once,
        # before DDS has discovered our volatile pose subscription. Its native
        # transform repeats. Require a real occupancy map before accepting it.
        if self.correction is not None or self.map is None or not self.map.data:
            return
        map_stamp = Time.from_msg(self.map.header.stamp).nanoseconds
        now = self.get_clock().now().nanoseconds
        for tf in message.transforms:
            stamp = Time.from_msg(tf.header.stamp).nanoseconds - self.tolerance.nanoseconds
            if (tf.header.frame_id != self.map_frame or tf.child_frame_id != self.odom
                    or not 0 < map_stamp <= stamp or not 0 <= now - stamp < self.tolerance.nanoseconds):
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            translation = np.array([t.x, t.y, t.z])
            quat = np.array([q.x, q.y, q.z, q.w])
            if not np.isfinite(translation).all() or not np.isclose(quat @ quat, 1.):
                continue
            self.correction = translation, Rotation.from_quat(quat)
            self.get_logger().info("initialized map transform from SLAM's repeated transform")
            self._broadcast(changed=True)
            return

    def _on_scan(self, scan):
        stamp = Time.from_msg(scan.header.stamp)
        if stamp.nanoseconds <= self.scan_stamp:
            return
        self.scan_stamp = stamp.nanoseconds
        if self.landing_stamp is not None and stamp.nanoseconds > self.landing_stamp:
            self.landing_attempts["received"] += 1
            if self.pending_scan is not None and self.get_clock().now() - self.pending_scan[0] > self.tolerance:
                self.landing_attempts["expired"] += 1
                self.pending_scan = None
            if self.pending_scan is None:
                self.pending_scan = (stamp, scan)
                self._update()
        elif (self.landing_stamp is None and self.inverted_episode is not None
                and stamp.nanoseconds > self.inverted_episode
                and stamp.nanoseconds - max(self.source_stamp, self.last_verification) >= FIT_CHECK_PERIOD_S * 1e9):
            self.verification = (stamp, scan)
            self._update_verification()

    def _update_native(self):
        if self.pending_native is None:
            return
        stamp, pose = self.pending_native
        now = self.get_clock().now()
        if (stamp.nanoseconds <= self.source_stamp or now - stamp > NATIVE_POSE_MAX_AGE
                or self.landing.unsettled
                or (self.native_rejoin is not None and stamp.nanoseconds < self.native_rejoin)):
            self.pending_native = None
            return
        if self.landing_stamp is not None and self.correction is not None:
            return  # Finish the independent match before trying the native handoff.
        try:
            base = self.tf.lookup_transform(self.odom, self.base, stamp).transform
        except TransformException:
            return
        self.pending_native = None
        native = _planar(pose.position, pose.orientation)
        if self.native_rejoin is not None and self.correction is not None:
            prior = self._map_base(base)
            delta = math.dist(prior[:2], native[:2])
            yaw = abs(math.remainder(prior[2] - native[2], math.tau))
            cell = self.map.info.resolution if self.map is not None else 0.
            if not (delta <= max(.05, 2 * cell) and yaw <= NATIVE_REJOIN_RAD):
                self._report_native("native_rejected", stamp, delta, yaw)
                self.get_logger().info(
                    f"post-flip native pose rejected at {stamp.nanoseconds}: "
                    f"{delta:.3f} m, {math.degrees(yaw):.1f} deg from carried pose")
                return
            self._report_native("native_accepted", stamp, delta, yaw)
        self.native_rejoin = None
        self._set_correction(stamp, base, native)
        self._broadcast(changed=True)

    def _set_correction(self, stamp, base, pose):
        # As in slam_toolbox: map<-base (planar fit) * base<-odom (full TF).
        rotation = Rotation.from_rotvec([0., 0., pose[2]]) * _rotation(base.rotation).inv()
        translation = np.array([pose[0], pose[1], 0.]) - rotation.apply(
            [base.translation.x, base.translation.y, base.translation.z])
        self.correction = (translation, rotation)
        self.source_stamp = stamp.nanoseconds

    def _broadcast(self, changed=False):
        if self.correction is None or not self.scan_stamp:
            return
        # Retire the bootstrap feed without destroy_subscription: destroying it
        # while the multithreaded executor waits on it raised InvalidHandle and
        # killed the mission process on the vehicle (2026-12-12 02:50).
        self.native_tf_sub = None
        stamp = self.scan_stamp + self.tolerance.nanoseconds
        if not changed and stamp <= self.published_stamp:
            return
        self.published_stamp = max(stamp, self.published_stamp + 1)
        transform = TransformStamped()
        transform.header.stamp = Time(nanoseconds=self.published_stamp).to_msg()
        transform.header.frame_id, transform.child_frame_id = self.map_frame, self.odom
        t, q = transform.transform.translation, transform.transform.rotation
        translation, rotation = self.correction
        t.x, t.y, t.z = map(float, translation)
        q.x, q.y, q.z, q.w = map(float, rotation.as_quat())
        self.broadcaster.sendTransform(transform)

    def _update(self):
        self._update_landing()
        self._update_native()
        self._broadcast()
        self._update_verification()

    def _update_verification(self):
        if self.verification is None:
            return
        stamp, scan = self.verification
        if (self.map is None or self.correction is None or stamp.nanoseconds <= self.source_stamp
                or self.get_clock().now() - stamp > self.tolerance):
            self.verification = None
            return
        frames = self._scan_frames(stamp, scan.header.frame_id)
        if frames is None:
            return
        self.verification = None
        self.last_verification = stamp.nanoseconds
        _, _, prior = frames
        match = self._fit(scan, self.map, prior)
        if not agrees_with_prior(match, prior, self.map.info.resolution):
            return
        msg = Decision()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.decider, msg.action = VERIFICATION_DECIDER, "matched"
        msg.reason = "inverted scan agrees with current map transform"
        msg.inputs_json = json.dumps({"landing_stamp_ns": self.inverted_episode,
                                     "scan_stamp_ns": stamp.nanoseconds,
                                     "inlier_fraction": match.inlier_fraction})
        self.result_pub.publish(msg)

    def _update_landing(self):
        if self.landing_stamp is None:
            return
        if time.monotonic() >= self.deadline:
            attempts = self.landing_attempts
            if attempts["unsupported"]:
                reason = "no supported post-landing map fit"
            elif attempts["missing_tf"]:
                reason = "missing capture-time TF for post-landing scan"
            elif attempts["received"]:
                reason = "no timely post-landing scan"
            else:
                reason = "no post-landing scan received"
            self._finish(reason)
            return
        if self.pending_scan is None:
            return
        stamp, scan = self.pending_scan
        grid = self.landing_map
        if grid is None or self.correction is None:
            self._finish("no pre-match map or SLAM pose")
            return
        if stamp.nanoseconds < self.source_stamp:
            self._finish("SLAM already processed a newer scan")
            return
        if self.get_clock().now() - stamp > self.tolerance:
            self.landing_attempts["expired"] += 1
            self.pending_scan = None  # Try the next scan within the same landing window.
            return
        frames = self._scan_frames(stamp, scan.header.frame_id)
        if frames is None:
            # Count distinct scans that waited for TF rather than timer ticks.
            if self.landing_attempts.get("last_tf_wait_ns") != stamp.nanoseconds:
                self.landing_attempts["missing_tf"] += 1
                self.landing_attempts["last_tf_wait_ns"] = stamp.nanoseconds
            return
        base, laser_in_base, prior = frames
        result = self._fit(scan, grid, prior)
        if time.monotonic() >= self.deadline:
            self._finish("map match timed out")
            return
        if result is None:
            # A sparse first scan can be followed by a supported scan in the
            # same landing window. Preserve the captured map and the deadline.
            self.landing_attempts["unsupported"] += 1
            self.pending_scan = None
            return
        base_in_laser = inverse(laser_in_base)
        pose = compose(result.pose, base_in_laser)
        self._set_correction(stamp, base, pose)
        self._broadcast(changed=True)
        correction_m = math.dist(pose[:2], compose(prior, base_in_laser)[:2])
        self._finish("upright scan matched to occupancy map", pose, result.inlier_fraction, correction_m)

    def _scan_frames(self, stamp, frame):
        try:
            base = self.tf.lookup_transform(self.odom, self.base, stamp).transform
            laser = self.tf.lookup_transform(self.base, frame, stamp).transform
        except TransformException:
            return None
        laser_in_base = _planar(laser.translation, laser.rotation)
        return base, laser_in_base, compose(self._map_base(base), laser_in_base)

    def _map_base(self, base):
        t, q = self.correction
        position = t + q.apply([base.translation.x, base.translation.y, base.translation.z])
        heading = (q * _rotation(base.rotation)).as_euler("xyz")[2]
        return (*position[:2], heading)

    def _report_native(self, action, stamp, delta, yaw):
        msg = Decision()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.decider, msg.action, msg.reason = RECOVERY_DECIDER, action, "post-flip native handoff"
        msg.inputs_json = json.dumps({"landing_stamp_ns": self.native_rejoin,
                                     "scan_stamp_ns": stamp.nanoseconds, "correction_m": delta,
                                     "correction_deg": math.degrees(yaw)})
        self.result_pub.publish(msg)

    def _fit(self, scan, grid, prior):
        points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                             max(self.min_range, scan.range_min), min(self.max_range, scan.range_max))
        info = grid.info
        if len(grid.data) != info.width * info.height or not grid.data:
            return None
        occupied = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)
        origin = _planar(info.origin.position, info.origin.orientation)
        return match_scan(occupied, info.resolution, origin, points, prior)

    def _finish(self, reason, pose=None, inliers=None, correction_m=None):
        msg = Decision()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.decider = RECOVERY_DECIDER
        msg.action, msg.reason = ("matched" if pose is not None else "skipped"), reason
        stamp = self.pending_scan[0] if self.pending_scan is not None else None
        if pose is not None:
            msg.goal.header.stamp, msg.goal.header.frame_id = stamp.to_msg(), self.map_frame
            msg.goal.pose.position.x, msg.goal.pose.position.y = map(float, pose[:2])
            msg.goal.pose.orientation.z, msg.goal.pose.orientation.w = math.sin(pose[2]/2), math.cos(pose[2]/2)
        msg.inputs_json = json.dumps({"landing_stamp_ns": self.landing_stamp,
                                      "scan_stamp_ns": stamp.nanoseconds if stamp else None,
                                      "tf_stamp_ns": self.published_stamp if pose is not None else None,
                                      "inlier_fraction": inliers, "correction_m": correction_m,
                                      "attempts": self.landing_attempts})
        self.result_pub.publish(msg)
        self.get_logger().info(f"post-flip localization {msg.action}: {reason}")
        self.landing_stamp = self.pending_scan = self.landing_map = None


def main():
    rclpy.init()
    node = FlipLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
