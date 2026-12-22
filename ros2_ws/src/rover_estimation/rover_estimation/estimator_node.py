"""ROS node around rover_estimation.estimator.Estimator.

Subscribes
  /imu/mpu/data_raw      sensor_msgs/Imu          prediction (200 Hz)
  /imu/mpu/mag           sensor_msgs/MagneticField calibrated relative heading
  /camera/camera/imu     sensor_msgs/Imu          calibrated secondary gyro
  /imu/mpu/status        std_msgs/String          sensor health, passed into status
  /rover/wheel_states    rover_interfaces/WheelStates  body-velocity updates
  /scan_upright         sensor_msgs/LaserScan   scan-pair velocity when usable
  /rover/estimation/reset std_msgs/Empty          forget the run, re-align at rest
Publishes
  /odometry/local        nav_msgs/Odometry   odom -> base_link, 50 Hz
  TF                     odom -> base_link, base_link -> chassis_link
  /rover/flip_state      rover_interfaces/FlipState, 20 Hz (drive node uses it)
  /rover/estimation_status std_msgs/String JSON, 10 Hz (Station telemetry)
"""
from collections import deque
import json
import math
import os
import signal
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan, MagneticField
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from rover_core.swerve import Wheel, WheelMeasurement
from rover_core.face_clock import clock_epoch
from rover_interfaces.msg import FlipState, WheelStates

from .estimator import Estimator, EstimatorConfig
from .imu_cdr import imu_sample
from .imu_calibration import (CALIBRATION_DIR, D455_FILE, D455_TOPIC, MAG_FILE, MAG_TOPIC,
                              MPU_TOPIC, D455Calibration, MagCalibration, load_calibration)
from .lidar_odometry import Scan

FLIP_CODES = {"UPRIGHT": 0, "INVERTED": 1, "ON_SIDE": 2, "TRANSITION": 3}


def _stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def load_drive_config(path):
    with open(path) as f:
        p = yaml.safe_load(f)["drive"]["ros__parameters"]
    wheels = [Wheel(name, float(w["x"]), float(w["y"]), float(w.get("offset", 0.0)))
              for name, w in p["wheels"].items()]
    return wheels, float(p["wheel_radius"]), p.get("flip_axis", "roll")


class EstimatorNode(Node):
    def __init__(self):
        super().__init__("estimator")
        dp = os.path.join(get_package_share_directory("rover_drive"), "config", "rover.yaml")
        drive_cfg = self.declare_parameter("drive_config", dp).value
        rpy = [math.radians(v) for v in self.declare_parameter("imu_rpy_deg", [0.0, 0.0, 0.0]).value]
        pos = list(self.declare_parameter("imu_position", [0.0, 0.0, 0.0]).value)
        cfg = EstimatorConfig()
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.chassis_frame = self.declare_parameter("chassis_frame", "chassis_link").value
        self.instantaneous_scans = self.declare_parameter("instantaneous_scans", False).value

        wheels, radius, axis = load_drive_config(drive_cfg)
        radius = self.declare_parameter("wheel_radius", radius).value
        mag, self.mag_calibration_status = load_calibration(CALIBRATION_DIR / MAG_FILE, MagCalibration)
        d455, self.d455_calibration_status = load_calibration(CALIBRATION_DIR / D455_FILE, D455Calibration)
        self.est = Estimator(cfg, wheels, radius, axis, imu_rpy=rpy, imu_position=pos,
                             mag_calibration=mag, d455_calibration=d455)
        for name, status in (("MPU magnetometer", self.mag_calibration_status),
                             ("D455 gyro", self.d455_calibration_status)):
            if status.startswith("invalid:"):
                self.get_logger().warn(f"{name} calibration {status}")
        self.imu_health = {"ok": False, "error": "no /imu/mpu/status yet"}
        self.last_imu_wall = None
        self.run_id = 0

        self.create_subscription(Imu, MPU_TOPIC, self._on_imu, qos_profile_sensor_data, raw=True)
        if mag is not None:
            self.create_subscription(MagneticField, MAG_TOPIC, self._on_mag, qos_profile_sensor_data)
        if d455 is not None:
            self.create_subscription(Imu, D455_TOPIC, self._on_d455, qos_profile_sensor_data)
        self.create_subscription(String, "/imu/mpu/status", self._on_imu_status, 10)
        self.create_subscription(WheelStates, "/rover/wheel_states", self._on_wheels, 10)
        self.create_subscription(Empty, "/rover/estimation/reset", self._on_reset, 10)
        self.pending_scans = deque(maxlen=4)
        self.scan_tf = Buffer(cache_time=Duration(seconds=1.0))
        self.scan_listener = TransformListener(self.scan_tf, self)
        self.create_subscription(LaserScan, "/scan_upright", self._on_scan, qos_profile_sensor_data)
        self.pub_odom = self.create_publisher(Odometry, "/odometry/local", 10)
        self.pub_flip = self.create_publisher(FlipState, "/rover/flip_state", 10)
        self.pub_status = self.create_publisher(String, "/rover/estimation_status", 10)
        self.tf = TransformBroadcaster(self)
        self.create_timer(0.02, self._publish_pose)
        self.create_timer(0.05, self._publish_flip)
        self.create_timer(0.1, self._publish_status)
        self.get_logger().info(f"estimator: {len(wheels)} wheels, radius {radius} m, flip axis {axis}")

    # ── inputs ──────────────────────────────────────────────────────────
    def _on_imu(self, data):
        self.last_imu_wall = time.monotonic()
        sample = imu_sample(data)
        if sample is not None:
            self.est.add_imu(*sample, face_time=self.last_imu_wall)
            return
        m = deserialize_message(data, Imu)
        self.est.add_imu(_stamp_s(m.header.stamp),
                         (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z),
                         (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z),
                         m.header.frame_id, face_time=self.last_imu_wall)

    def _on_mag(self, m):
        f = m.magnetic_field
        self.est.add_mag(_stamp_s(m.header.stamp), (f.x * 1e6, f.y * 1e6, f.z * 1e6), m.header.frame_id)

    def _on_d455(self, m):
        w = m.angular_velocity
        if m.angular_velocity_covariance[0] != -1.0:
            self.est.add_d455_gyro(_stamp_s(m.header.stamp), (w.x, w.y, w.z), m.header.frame_id)

    def _on_imu_status(self, m):
        try:
            self.imu_health = json.loads(m.data)
        except ValueError:
            pass

    def _on_wheels(self, m):
        t = _stamp_s(m.header.stamp) or self.get_clock().now().nanoseconds * 1e-9
        meas = [WheelMeasurement(w.name, w.steer, w.steer_rate, w.wheel_rate,
                                 0.0 if w.hardware_error else 1.0) for w in m.wheels]
        self.est.add_wheels(t, meas)

    def _on_scan(self, m):
        stamp = Time.from_msg(m.header.stamp)
        if stamp.nanoseconds and m.header.frame_id and self.est.aligned:
            self.pending_scans.append((stamp, m))
            self._drain_scans()

    def _drain_scans(self):
        # Scan and TF arrive on separate subscriptions. Retry without blocking IMU callbacks.
        if not self.pending_scans:
            return
        now = self.get_clock().now().nanoseconds
        max_age = self.est.cfg.lidar.max_age_s
        while self.pending_scans:
            stamp, m = self.pending_scans[0]
            age = (now - stamp.nanoseconds) * 1e-9
            if age < -max_age or age > max_age or not self.est.aligned:
                self.pending_scans.popleft()
                continue
            t = _stamp_s(m.header.stamp)
            sweep_s = 0.0 if self.instantaneous_scans else m.scan_time
            if self.est.t < t + sweep_s / 2:
                return
            try:
                tr = self.scan_tf.lookup_transform(self.base_frame, m.header.frame_id, stamp).transform
            except TransformException:
                return
            self.pending_scans.popleft()
            q = tr.rotation
            yaw = math.atan2(2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.est.add_lidar_scan(Scan(t, m.ranges, m.angle_min, m.angle_increment, m.range_min,
                                        m.range_max, (tr.translation.x, tr.translation.y), yaw, sweep_s))

    def _on_reset(self, _):
        self.pending_scans.clear()
        self.est.reset()
        self.run_id += 1
        self.get_logger().info("estimation reset: hold still to re-align")

    # ── outputs ─────────────────────────────────────────────────────────
    def _imu_fresh(self):
        return self.last_imu_wall is not None and time.monotonic() - self.last_imu_wall < 0.2

    def _publish_pose(self):
        self._drain_scans()
        if not self.est.aligned:
            return
        stamp = self.get_clock().now().to_msg()
        p = self.est.base_position()
        q = self.est.base_quat()
        v, w = self.est.base_twist()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, self.odom_frame, self.base_frame
        pp = o.pose.pose
        pp.position.x, pp.position.y, pp.position.z = map(float, p)
        pp.orientation.w, pp.orientation.x, pp.orientation.y, pp.orientation.z = map(float, q)
        P = self.est.kf.P
        cov = np.zeros((6, 6))
        cov[:3, :3] = P[0:3, 0:3]
        cov[3:, 3:] = P[6:9, 6:9]
        o.pose.covariance = [float(x) for x in cov.ravel()]
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = map(float, v)
        o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = map(float, w)
        tc = np.zeros((6, 6))
        tc[:3, :3] = P[3:6, 3:6]
        tc[3:, 3:] = np.eye(3) * 1e-4
        o.twist.covariance = [float(x) for x in tc.ravel()]
        self.pub_odom.publish(o)
        t1 = TransformStamped()
        t1.header.stamp, t1.header.frame_id, t1.child_frame_id = stamp, self.odom_frame, self.base_frame
        t1.transform.translation.x, t1.transform.translation.y, t1.transform.translation.z = map(float, p)
        r = t1.transform.rotation
        r.w, r.x, r.y, r.z = map(float, q)
        t2 = TransformStamped()
        t2.header.stamp, t2.header.frame_id, t2.child_frame_id = stamp, self.base_frame, self.chassis_frame
        r2 = t2.transform.rotation
        r2.w, r2.x, r2.y, r2.z = map(float, self.est.chassis_quat_in_base())
        self.tf.sendTransform([t1, t2])

    def _publish_flip(self):
        st = self.est.flip_status
        if st is not None and self._imu_fresh():
            f = FlipState()
            f.header.stamp = self.get_clock().now().to_msg()
            f.header.frame_id = self.chassis_frame
            f.state = FLIP_CODES[st.state]
            f.inverted = st.inverted
            f.face_confirmed = st.confirmed_at is not None
            f.face_stamp_ns = round(st.confirmed_at * 1e9) if f.face_confirmed else 0
            f.face_clock_epoch = clock_epoch()
            f.up_z = float(st.up_z)
            self.pub_flip.publish(f)

    def _publish_status(self):
        s = self.est.status()
        fresh = self._imu_fresh()
        s.update(run_id=self.run_id, imu_fresh=fresh, imu=self.imu_health,
                 mag_calibration=self.mag_calibration_status, d455_calibration=self.d455_calibration_status,
                 lidar_slip=fresh and self.est.lidar_slip(self.get_clock().now().nanoseconds * 1e-9),
                 pose_valid=bool(self.est.aligned and fresh))
        if self.est.aligned:
            s["pos"] = [round(float(x), 4) for x in self.est.base_position()]
            s["rpy_deg"] = [round(math.degrees(a), 2) for a in self.est.base_rpy()]
            s["vel"] = [round(float(x), 3) for x in self.est.base_twist()[0]]
        self.pub_status.publish(String(data=json.dumps(s)))


def main():
    rclpy.init()
    node = EstimatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():         # a SIGINT mid-spin can surface as RCLError
            raise
    finally:
        # A second Ctrl+C / SIGINT must not cut the cleanup short (the drive
        # node zeroes wheel speeds and releases torque here).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
