"""World simulator node: replaces the chassis, MPU-9250, D800, D455 depth and Pico.

The real drive_node (port: sim) runs the servo models and publishes
/rover/wheel_states exactly as on the vehicle. This node moves the chassis
from those wheel readings with the *true* wheel radius and random slip,
stops it at walls, and synthesises the sensors the real nodes would read:

Subscribes
  /rover/wheel_states     rover_interfaces/WheelStates  servo readings from drive_node
  /rover/battery/zero     std_msgs/Empty                 like pico_battery
  /sim/flip               std_msgs/Empty                 turn the chassis over (scenario)
Publishes
  /imu/mpu/data_raw       sensor_msgs/Imu        200 Hz, batches of 4 like the FIFO
  /imu/mpu/status         std_msgs/String        same JSON as imu_node
  /scan                   sensor_msgs/LaserScan  10 Hz, 0.2 deg grid like lidar_node
  /rover/lidar_status     std_msgs/String
  TF (static)             chassis_link -> laser, from rover_lidar/config/lidar.yaml
  /camera/camera/depth/image_rect_raw  sensor_msgs/Image 16UC1 mm, like realsense2_camera
  /camera/camera/depth/camera_info     sensor_msgs/CameraInfo
  TF (static)             camera_link -> camera_depth_optical_frame (the driver's part;
                          chassis_link -> camera_link comes from depth_obstacles)
  /rover/battery          std_msgs/String        same JSON as pico_battery
  /sim/ground_truth       nav_msgs/Odometry      true pose in the start frame
  /sim/status             std_msgs/String        truth, contacts, people (2 Hz)
  /sim/world              std_msgs/String        walls/posts in the start frame (latched)

The chassis has a full 3-D orientation: yaw on the floor times a rotation
about the flip axis (rover.yaml flip_axis). /sim/flip rotates it 180 deg over
flip_duration with the wheels off the floor; the IMU then feels gravity on
the other side, the LiDAR plane sweeps through the floor and ceiling and the
camera turns over with the chassis, so the real estimator, flip classifier,
drive mapping and depth node all see what they would on the vehicle.

The start frame is the world shifted so the rover starts at (0, 0, 0): it is
where odom and the SLAM map begin, so truth and estimates overlay directly.
"""
import json
import math
import os
import random
import signal
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import Empty, String
from tf2_ros import StaticTransformBroadcaster

from rover_core.swerve import Wheel, WheelMeasurement, body_twist
from rover_interfaces.msg import WheelStates

from .world import World

G = 9.80665


def _share(pkg, *parts):
    return os.path.join(get_package_share_directory(pkg), *parts)


def _quat_yaw(yaw):
    return math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)


def _rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _flip_rot(axis, phi):
    c, s = math.cos(phi), math.sin(phi)
    if axis == "pitch":
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _quat_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2),
                              math.sin(p / 2), math.cos(y / 2), math.sin(y / 2))
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def _imu_from_chassis(rpy_deg):
    """Inverse of the sensor-to-chassis mount used by the estimator."""
    return _rot(_quat_rpy(*map(math.radians, rpy_deg))).T


class WorldNode(Node):
    def __init__(self):
        super().__init__("sim_world")
        p = self.declare_parameter
        world_name = p("world", "lab").value
        world_file = world_name if world_name.endswith(".yaml") else _share("rover_sim", "worlds", world_name + ".yaml")
        with open(world_file) as f:
            self.world = World(yaml.safe_load(f))
        self.seed = int(p("seed", 7).value)
        self.rng = np.random.default_rng(self.seed)
        random.seed(self.seed)
        # Truth differs from the configuration on purpose: odometry must not be perfect.
        self.radius_error = p("wheel_radius_error", 0.015).value      # true = config * (1 + err)
        self.slip_sigma = p("slip_sigma", 0.03).value                 # relative speed noise
        self.yaw_slip_sigma = p("yaw_slip_sigma", 0.02).value         # rad/s per m/s
        self.gyro_bias = np.array(p("gyro_bias_dps", [0.6, -0.4, 0.35]).value) * math.pi / 180
        with open(_share("rover_estimation", "config", "estimation.yaml")) as stream:
            mount = yaml.safe_load(stream)["estimator"]["ros__parameters"]["imu_rpy_deg"]
        self.imu_from_chassis = _imu_from_chassis(mount)
        self.gyro_noise = p("gyro_noise_dps", 0.12).value * math.pi / 180
        self.accel_noise = p("accel_noise", 0.03).value
        self.vibration = p("vibration_per_mps", 1.5).value             # m/s^2 rms per m/s
        self.lidar_sigma = p("lidar_sigma", 0.012).value
        self.lidar_dropout = p("lidar_dropout", 0.02).value
        self.footprint = p("footprint_half", [0.21, 0.26]).value      # half length, half width
        self.battery_mah = p("battery_capacity_mah", 5000.0).value
        self.battery_soc = p("battery_start_soc", 0.9).value
        self.base_power = p("base_power_w", 9.0).value                # Jetson + sensors
        self.drive_power = p("drive_power_w_per_mps", 60.0).value
        self.chassis_height = p("chassis_height", 0.08).value         # base_link above the floor
        self.flip_duration = p("flip_duration", 2.0).value
        self.depth_size = [int(v) for v in p("depth_size", [128, 96]).value]
        self.depth_f = p("depth_focal_px", 78.0).value                  # at depth_size
        self.depth_f_full = p("depth_focal_full_px", 390.0).value       # at 640x480, for noise
        self.depth_baseline = p("depth_baseline", 0.095).value
        self.depth_subpixel = p("depth_subpixel", 0.1).value
        self.depth_fill_dropout = p("depth_fill_dropout", 0.05).value
        self.depth_range = p("depth_range", [0.4, 10.0]).value
        self.depth_rate = p("depth_rate", 10.0).value
        self.depth_enabled = bool(p("depth_enabled", True).value)   # false: camera unplugged

        dp = _share("rover_drive", "config", "rover.yaml")
        with open(dp) as f:
            drv = yaml.safe_load(f)["drive"]["ros__parameters"]
        self.wheels = [Wheel(n, float(w["x"]), float(w["y"]), float(w.get("offset", 0.0)))
                       for n, w in drv["wheels"].items()]
        self.radius_cfg = p("wheel_radius", float(drv["wheel_radius"])).value
        self.radius_true = self.radius_cfg * (1.0 + self.radius_error)
        with open(_share("rover_lidar", "config", "lidar.yaml")) as f:
            self.lidar_cfg = yaml.safe_load(f)["lidar"]["ros__parameters"]
        self.lidar_res = math.radians(self.lidar_cfg.get("angle_resolution_deg", 0.2))
        self.lidar_max = float(p("lidar_range_max", 12.0).value)       # indoor returns
        self.lidar_min = float(self.lidar_cfg.get("range_min", 0.05))
        self.axis = drv.get("flip_axis", "roll")
        try:
            with open(_share("rover_autonomy", "config", "depth.yaml")) as f:
                self.depth_cfg = yaml.safe_load(f)["depth_obstacles"]["ros__parameters"]
        except Exception:          # rover_autonomy not installed: no depth camera
            self.depth_cfg = None
        self.R_opt = _rot(_quat_rpy(-math.pi / 2, 0.0, -math.pi / 2))  # optical -> camera_link
        w, h = self.depth_size
        v, u = np.mgrid[0:h, 0:w]
        rays = np.stack([(u - (w - 1) / 2) / self.depth_f, (v - (h - 1) / 2) / self.depth_f,
                         np.ones_like(u, float)], -1).reshape(-1, 3)
        self.depth_norm = np.linalg.norm(rays, axis=1)                 # range -> optical z
        self.depth_rays = rays / self.depth_norm[:, None]

        # Truth in the world frame; published relative to the start pose.
        self.pose = list(self.world.start)
        self.twist = np.zeros(3)          # body vx, vy, wz (true)
        self.acc_body = np.zeros(2)
        self.world_started_ns = time.time_ns()
        self.contacts = 0
        self.contact_kinds = {}
        self.in_contact = False
        self.distance = 0.0
        self.min_clearance = math.inf
        self.wheel_meas = None
        self.wheel_stamp = 0.0
        self.mah_used = 0.0
        self.imu_count = 0
        self.t_last = time.monotonic()
        self.flip_rate = 0.0
        self.phi = 0.0                    # rotation about the flip axis: 0 upright, pi inverted
        self.flip_t0 = None
        self.flip_from = 0.0
        self.flips = 0

        self.pub_imu = self.create_publisher(Imu, "/imu/mpu/data_raw", 50)
        self.pub_imu_status = self.create_publisher(String, "/imu/mpu/status", 1)
        self.pub_scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.pub_lidar_status = self.create_publisher(String, "/rover/lidar_status", 10)
        self.pub_batt = self.create_publisher(String, "/rover/battery", 10)
        self.pub_truth = self.create_publisher(Odometry, "/sim/ground_truth", 10)
        self.pub_status = self.create_publisher(String, "/sim/status", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_world = self.create_publisher(String, "/sim/world", latched)
        self.create_subscription(WheelStates, "/rover/wheel_states", self._on_wheels, 10)
        self.create_subscription(Empty, "/rover/battery/zero", lambda _: setattr(self, "mah_used", 0.0), 10)
        self.create_subscription(Empty, "/sim/flip", self._on_flip, 10)
        self.pub_depth = self.create_publisher(Image, "/camera/camera/depth/image_rect_raw", qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, "/camera/camera/depth/camera_info", qos_profile_sensor_data)
        self._static_tf()
        self._publish_world()

        self.create_timer(0.02, self._physics_and_imu)     # 50 Hz physics, 4 IMU samples each
        self.create_timer(0.1, self._scan)
        if self.depth_cfg is not None and self.depth_enabled:
            self.create_timer(1.0 / self.depth_rate, self._depth)
        self.create_timer(0.1, self._battery)
        self.create_timer(0.5, self._status)
        self.create_timer(1.0, self._sensor_status)
        self.get_logger().info(
            f"world '{self.world.name}': {len(self.world.segments)} segments, {len(self.world.people)} people; "
            f"true wheel radius {self.radius_true:.4f} m (config {self.radius_cfg})")

    # ── frames ────────────────────────────────────────────────────────
    def _to_start(self, x, y, yaw=0.0):
        sx, sy, syaw = self.world.start
        c, s = math.cos(-syaw), math.sin(-syaw)
        dx, dy = x - sx, y - sy
        return c * dx - s * dy, s * dx + c * dy, yaw - syaw

    def _static_tf(self):
        cfg = self.lidar_cfg
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = cfg.get("parent_frame", "chassis_link")
        tf.child_frame_id = cfg.get("frame_id", "laser")
        x, y, z = cfg.get("mount_xyz", [0.0, 0.0, 0.0])
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = float(x), float(y), float(z)
        r = [math.radians(a) for a in cfg.get("mount_rpy_deg", [0.0, 0.0, 0.0])]
        q = _quat_rpy(*r)
        tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = q
        opt = TransformStamped()
        opt.header.stamp = tf.header.stamp
        opt.header.frame_id, opt.child_frame_id = "camera_link", "camera_depth_optical_frame"
        q = _quat_rpy(-math.pi / 2, 0.0, -math.pi / 2)
        opt.transform.rotation.w, opt.transform.rotation.x, opt.transform.rotation.y, opt.transform.rotation.z = q
        self.static = StaticTransformBroadcaster(self)
        self.static.sendTransform([tf, opt])

    def _publish_world(self):
        segs = []
        for x1, y1, x2, y2 in self.world.segments:
            a = self._to_start(x1, y1)
            b = self._to_start(x2, y2)
            segs.append([round(a[0], 3), round(a[1], 3), round(b[0], 3), round(b[1], 3)])
        self.pub_world.publish(String(data=json.dumps({"name": self.world.name, "segments": segs})))

    # ── inputs ────────────────────────────────────────────────────────
    def _on_wheels(self, m):
        self.wheel_meas = [WheelMeasurement(w.name, w.steer, w.steer_rate, w.wheel_rate) for w in m.wheels]
        self.wheel_stamp = time.monotonic()

    # ── physics + IMU ─────────────────────────────────────────────────
    def _physics_and_imu(self):
        now = time.monotonic()
        dt = min(0.1, now - self.t_last)
        self.t_last = now
        self.world.step(dt, (self.pose, self.footprint[0], self.footprint[1]))
        target = np.zeros(3)
        self.flip_rate = 0.0
        if self.flip_t0 is not None:                       # wheels off the floor while turning over
            f = min(1.0, (now - self.flip_t0) / self.flip_duration)
            self.phi = self.flip_from + math.pi * f
            self.flip_rate = math.pi / self.flip_duration
            if f >= 1.0:
                self.phi = math.atan2(math.sin(self.phi), math.cos(self.phi))
                self.flip_t0 = None
                self.get_logger().info(f"landed {'inverted' if self.inverted else 'upright'}")
        elif self.wheel_meas and now - self.wheel_stamp < 0.2:
            res = body_twist(self.wheel_meas, self.wheels, self.radius_true,
                             inverted=self.inverted, axis=self.axis)
            if res is not None:
                target = np.array([res.twist.vx, res.twist.vy, res.twist.wz])
                speed = math.hypot(target[0], target[1])
                if speed > 1e-3 or abs(target[2]) > 1e-3:
                    target[:2] *= 1.0 + self.rng.normal(0.0, self.slip_sigma)
                    target[2] *= 1.0 + self.rng.normal(0.0, self.slip_sigma)
                    target[2] += self.rng.normal(0.0, self.yaw_slip_sigma) * speed
        prev = self.twist.copy()
        self.twist = target
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        nx = x + (c * target[0] - s * target[1]) * dt
        ny = y + (s * target[0] + c * target[1]) * dt
        nyaw = math.atan2(math.sin(yaw + target[2] * dt), math.cos(yaw + target[2] * dt))
        hw = self.footprint
        hit = None if self.flip_t0 is not None else self.world.footprint_hits((nx, ny, nyaw), hw[0], hw[1])
        if hit:
            if not self.in_contact:
                self.contacts += 1
                self.contact_kinds[hit] = self.contact_kinds.get(hit, 0) + 1
                self.get_logger().warn(f"CONTACT #{self.contacts} ({hit}) at ({x:.2f}, {y:.2f}) in the world")
            self.in_contact = True
            self.twist = np.zeros(3)       # wheels slip, chassis stays
        else:
            self.in_contact = False
            self.distance += math.hypot(nx - x, ny - y)
            self.pose = [nx, ny, nyaw]
        self.min_clearance = min(self.min_clearance, self.world.clearance(self.pose))

        # Body acceleration (dv/dt + w x v), smoothed like the chassis mass would.
        dv = (self.twist - prev) / max(dt, 1e-3)
        a = np.array([dv[0] - self.twist[2] * self.twist[1], dv[1] + self.twist[2] * self.twist[0]])
        self.acc_body += (a - self.acc_body) * min(1.0, dt / 0.08)
        self._emit_imu(now, dt)
        self._publish_truth()

    def _emit_imu(self, now, dt):
        n = 4
        stamp_ns = self.get_clock().now().nanoseconds
        speed = math.hypot(self.twist[0], self.twist[1])
        vib = self.vibration * speed
        # Raw MPU messages are in sensor axes. Transform once per FIFO batch.
        sensor_from_base = self.imu_from_chassis @ _flip_rot(self.axis, self.phi).T
        axis = np.array([0.0, 1.0, 0.0]) if self.axis == "pitch" else np.array([1.0, 0.0, 0.0])
        w = sensor_from_base @ (np.array([0.0, 0.0, self.twist[2]]) + axis * self.flip_rate)
        f = sensor_from_base @ np.array([self.acc_body[0], self.acc_body[1], G])
        for k in range(n):
            t_ns = stamp_ns - (n - 1 - k) * 5_000_000
            gyro = w + self.gyro_bias + self.rng.normal(0, self.gyro_noise, 3) \
                + self.rng.normal(0, 0.02 * vib, 3)
            acc = f + self.rng.normal(0, self.accel_noise, 3) + self.rng.normal(0, vib, 3)
            msg = Imu()
            msg.header.frame_id = "imu_mpu"
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t_ns, 1_000_000_000)
            msg.orientation_covariance[0] = -1.0
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, gyro)
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(float, acc)
            self.pub_imu.publish(msg)
        self.imu_count += n

    def _publish_truth(self):
        x, y, yaw = self._to_start(*self.pose)
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id, o.child_frame_id = "sim_start", "sim_base"
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        q = _quat_yaw(yaw)
        o.pose.pose.orientation.w, o.pose.pose.orientation.z = q[0], q[3]
        o.twist.twist.linear.x, o.twist.twist.linear.y = float(self.twist[0]), float(self.twist[1])
        o.twist.twist.angular.z = float(self.twist[2])
        self.pub_truth.publish(o)

    # ── LiDAR ─────────────────────────────────────────────────────────
    def _scan(self):
        cfg = self.lidar_cfg
        n = int(round(2 * math.pi / self.lidar_res))
        beam = -math.pi + self.lidar_res * np.arange(n)        # laser frame, CCW
        dirs = np.stack([np.cos(beam), np.sin(beam), np.zeros(n)], 1)
        origin, R = self._sensor_pose(cfg.get("mount_xyz", [0.0, 0.0, 0.0]),
                                      [math.radians(a) for a in cfg.get("mount_rpy_deg", [0, 0, 0])])
        r = self.world.cast3d(origin, dirs @ R.T, self.lidar_max)
        hit = np.isfinite(r)
        r[hit] += self.rng.normal(0.0, 1.0, hit.sum()) * (self.lidar_sigma + 0.004 * r[hit])
        r[self.rng.random(n) < self.lidar_dropout] = np.inf
        r[r < self.lidar_min] = np.inf
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = cfg.get("frame_id", "laser")
        msg.angle_min = -math.pi
        msg.angle_increment = self.lidar_res
        msg.angle_max = msg.angle_min + self.lidar_res * (n - 1)
        msg.scan_time = 0.1
        msg.time_increment = 0.1 / n
        msg.range_min = self.lidar_min
        msg.range_max = float(cfg.get("range_max", 25.0))
        msg.ranges = [float(v) for v in r]
        self.pub_scan.publish(msg)

    # ── sensor geometry ───────────────────────────────────────────────
    @property
    def inverted(self):
        return math.cos(self.phi) < 0.0

    def _on_flip(self, _):
        if self.flip_t0 is None:
            self.flip_t0 = time.monotonic()
            self.flip_from = self.phi
            self.flips += 1
            self.get_logger().info(f"flip #{self.flips} started")

    def _sensor_pose(self, mount_xyz, mount_rpy):
        """World origin (x, y, z) and rotation (sensor -> world) of a sensor on chassis_link."""
        x, y, yaw = self.pose
        Rwc = _rz(yaw) @ _flip_rot(self.axis, self.phi)
        o = np.array([x, y, self.chassis_height]) + Rwc @ np.asarray(mount_xyz, float)
        return o, Rwc @ _rot(_quat_rpy(*mount_rpy))

    # ── D455 depth (realsense2_camera topics) ─────────────────────────
    def _depth(self):
        cfg = self.depth_cfg
        origin, R = self._sensor_pose(cfg.get("mount_xyz", [0.21, 0.0, 0.0]),
                                      [math.radians(a) for a in cfg.get("mount_rpy_deg", [0, 0, 0])])
        r = self.world.cast3d(origin, self.depth_rays @ (R @ self.R_opt).T, self.depth_range[1])
        z = r / self.depth_norm                                     # optical-axis depth
        ok = np.isfinite(z)
        # Stereo depth error grows with z^2 (Intel tuning guide): z^2 * subpixel / (f * baseline).
        sigma = z[ok] ** 2 * self.depth_subpixel / (self.depth_f_full * self.depth_baseline)
        z[ok] += self.rng.normal(0.0, 1.0, ok.sum()) * sigma
        z[~ok] = 0.0
        z[(z < self.depth_range[0]) | (self.rng.random(z.size) < self.depth_fill_dropout)] = 0.0
        w, h = self.depth_size
        stamp = self.get_clock().now().to_msg()
        img = Image()
        img.header.stamp, img.header.frame_id = stamp, "camera_depth_optical_frame"
        img.height, img.width, img.encoding, img.step = h, w, "16UC1", 2 * w
        img.data = np.clip(z * 1000.0, 0, 65535).astype(np.uint16).tobytes()
        info = CameraInfo()
        info.header = img.header
        info.height, info.width = h, w
        info.k = [self.depth_f, 0.0, (w - 1) / 2, 0.0, self.depth_f, (h - 1) / 2, 0.0, 0.0, 1.0]
        self.pub_info.publish(info)
        self.pub_depth.publish(img)

    # ── battery (pico_battery JSON) ───────────────────────────────────
    def _battery(self):
        speed = math.hypot(self.twist[0], self.twist[1]) + 0.15 * abs(self.twist[2])
        cells = 6
        soc = max(0.0, self.battery_soc - self.mah_used / self.battery_mah)
        ocv = cells * (3.45 + 0.75 * soc)
        power = self.base_power + self.drive_power * speed
        amps = power / ocv
        volts = ocv - 0.08 * amps
        self.mah_used += amps * 0.1 / 3.6
        self.pub_batt.publish(String(data=json.dumps({
            "status": "ok", "age_ms": 0, "sim": True,
            "battery": {"v": round(volts, 3), "a": round(amps, 3), "w": round(volts * amps, 2),
                        "mah": round(self.mah_used, 1), "cell_v": round(volts / cells, 3),
                        "soc": round(soc, 3)}})))

    # ── status ────────────────────────────────────────────────────────
    def _status(self):
        x, y, yaw = self._to_start(*self.pose)
        people = []
        for p in self.world.people:
            px, py, _ = self._to_start(p.pos[0], p.pos[1])
            people.append([round(px, 2), round(py, 2), p.radius])
        self.pub_status.publish(String(data=json.dumps({
            "world": self.world.name, "stamp_ns": self.get_clock().now().nanoseconds,
            "world_started_ns": self.world_started_ns, "truth": [round(x, 3), round(y, 3), round(yaw, 4)],
            "contacts": self.contacts, "contact_kinds": self.contact_kinds, "in_contact": self.in_contact,
            "inverted": self.inverted, "flipping": self.flip_t0 is not None, "flips": self.flips,
            "distance": round(self.distance, 2), "min_clearance": round(self.min_clearance, 3),
            "people": people, "radius_true": self.radius_true})))

    def _sensor_status(self):
        self.pub_imu_status.publish(String(data=json.dumps({
            "ok": True, "error": "", "interface": "sim", "device": "sim",
            "rate_hz": float(self.imu_count), "magnetometer": False, "fifo_overflows": 0})))
        self.imu_count = 0
        self.pub_lidar_status.publish(String(data=json.dumps({
            "ok": True, "error": "", "port": "sim", "rate_hz": 10.0, "bad_crc": 0})))


def main():
    rclpy.init()
    node = WorldNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
