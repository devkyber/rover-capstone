"""ROS node around rover_estimation.estimator.Estimator.

Subscribes
  /imu/mpu/data_raw      sensor_msgs/Imu          prediction (200 Hz)
  /imu/mpu/mag           sensor_msgs/MagneticField heading (only with use_mag)
  /imu/mpu/status        std_msgs/String          sensor health, passed into status
  /rover/wheel_states    rover_interfaces/WheelStates  body-velocity updates
  /rover/estimation/reset std_msgs/Empty          forget the run, re-align at rest
Publishes
  /odometry/local        nav_msgs/Odometry   odom -> base_link, 50 Hz
  TF                     odom -> base_link, base_link -> chassis_link
  /rover/flip_state      rover_interfaces/FlipState, 20 Hz (drive node uses it)
  /rover/estimation_status std_msgs/String JSON, 20 Hz (Station telemetry)
"""
import signal
import json
import math
import os
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, MagneticField
from std_msgs.msg import Empty, String
from tf2_ros import TransformBroadcaster

from rover_core.swerve import Wheel, WheelMeasurement
from rover_interfaces.msg import FlipState, WheelStates

from .estimator import Estimator, EstimatorConfig
from .lidar_odometry import LidarOdomConfig, scan_points, scan_velocity
from .eskf import quat_to_rot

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
        cfg = EstimatorConfig(use_mag=self.declare_parameter("use_mag", False).value)
        self.publish_tf = self.declare_parameter("publish_tf", True).value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.chassis_frame = self.declare_parameter("chassis_frame", "chassis_link").value

        wheels, radius, axis = load_drive_config(drive_cfg)
        radius = self.declare_parameter("wheel_radius", radius).value
        self.est = Estimator(cfg, wheels, radius, axis, imu_rpy=rpy, imu_position=pos)
        self.imu_health = {"ok": False, "error": "no /imu/mpu/status yet"}
        self.last_imu_wall = None
        self.run_id = 0

        self.create_subscription(Imu, "/imu/mpu/data_raw", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(MagneticField, "/imu/mpu/mag", self._on_mag, qos_profile_sensor_data)
        self.create_subscription(String, "/imu/mpu/status", self._on_imu_status, 10)
        self.create_subscription(WheelStates, "/rover/wheel_states", self._on_wheels, 10)
        self.create_subscription(Empty, "/rover/estimation/reset", self._on_reset, 10)
        # LiDAR scan matching as a second velocity source (lidar_odometry.py).
        self.use_lidar_odom = self.declare_parameter("use_lidar_odometry", True).value
        self.lidar_cfg = LidarOdomConfig(sigma=self.declare_parameter("lidar_velocity_sigma", 0.02).value)
        self.lidar_points = self.declare_parameter("lidar_points", 300).value
        self.scans = []                   # (t, points) of the last ~0.5 s
        self.lidar_last = ""
        if self.use_lidar_odom:
            self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.pub_odom = self.create_publisher(Odometry, "/odometry/local", 10)
        self.pub_flip = self.create_publisher(FlipState, "/rover/flip_state", 10)
        self.pub_status = self.create_publisher(String, "/rover/estimation_status", 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_timer(0.02, self._publish_pose)
        self.create_timer(0.05, self._publish_state)
        self.get_logger().info(f"estimator: {len(wheels)} wheels, radius {radius} m, flip axis {axis}")

    # ── inputs ──────────────────────────────────────────────────────────
    def _on_imu(self, m):
        self.last_imu_wall = time.monotonic()
        self.est.add_imu(_stamp_s(m.header.stamp),
                         (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z),
                         (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))

    def _on_mag(self, m):
        f = m.magnetic_field
        self.est.add_mag(_stamp_s(m.header.stamp), (f.x * 1e6, f.y * 1e6, f.z * 1e6))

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
        t = _stamp_s(m.header.stamp) or self.get_clock().now().nanoseconds * 1e-9
        self.lidar_cfg.decimate = max(1, len(m.ranges) // max(1, self.lidar_points))
        pts = scan_points(m.ranges, m.angle_min, m.angle_increment, self.lidar_cfg)
        old = [s for s in self.scans if t - s[0] >= self.lidar_cfg.dt - 0.02]
        self.scans = [s for s in self.scans if t - s[0] < 0.6] + [(t, pts)]
        if not old:
            return
        t0, p0 = old[-1]
        guess = self.est.last.get("wheel_twist") or (0.0, 0.0, 0.0)   # None before the first wheel update
        try:
            v, why = scan_velocity(p0, pts, t - t0, self.lidar_cfg, guess)
        except Exception as e:          # a bad scan must never stop the estimator
            v, why = None, f"error {e}"
        self.lidar_last = why
        if v is not None:
            self.est.add_lidar_velocity(t, v[0], v[1], self.lidar_cfg.sigma)

    def _on_reset(self, _):
        self.est.reset()
        self.run_id += 1
        self.get_logger().info("estimation reset: hold still to re-align")

    # ── outputs ─────────────────────────────────────────────────────────
    def _imu_fresh(self):
        return self.last_imu_wall is not None and time.monotonic() - self.last_imu_wall < 0.2

    def _publish_pose(self):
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
        if self.tf:
            t1 = TransformStamped()
            t1.header.stamp, t1.header.frame_id, t1.child_frame_id = stamp, self.odom_frame, self.base_frame
            t1.transform.translation.x, t1.transform.translation.y, t1.transform.translation.z = map(float, p)
            r = t1.transform.rotation
            r.w, r.x, r.y, r.z = map(float, q)
            t2 = TransformStamped()
            t2.header.stamp, t2.header.frame_id, t2.child_frame_id = stamp, self.base_frame, self.chassis_frame
            r2 = t2.transform.rotation
            if self.est.inverted:   # 180 deg about the flip axis (its own inverse)
                r2.w, r2.x, r2.y, r2.z = (0.0, 1.0, 0.0, 0.0) if self.est.axis == "roll" else (0.0, 0.0, 1.0, 0.0)
            else:
                r2.w = 1.0
            self.tf.sendTransform([t1, t2])

    def _publish_state(self):
        st = self.est.flip_status
        if st is not None and self._imu_fresh():
            f = FlipState()
            f.header.stamp = self.get_clock().now().to_msg()
            f.header.frame_id = self.chassis_frame
            f.state = FLIP_CODES[st.state]
            f.inverted = st.inverted
            f.up_z = float(st.up_z)
            self.pub_flip.publish(f)
        s = self.est.status()
        fresh = self._imu_fresh()
        s.update(run_id=self.run_id, imu_fresh=fresh, imu=self.imu_health,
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
