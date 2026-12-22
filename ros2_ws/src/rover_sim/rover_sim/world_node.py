"""World simulator node: replaces the chassis, MPU-9250, D800, D455 depth and Pico.

The real drive_node (port: sim) runs the servo models and publishes
/rover/wheel_states exactly as on the vehicle. This node moves the chassis
from those wheel readings with the *true* wheel radius and random slip,
stops it at walls, and synthesises the sensors the real nodes would read:

Subscribes
  /rover/wheel_states     rover_interfaces/WheelStates  servo readings from drive_node
  /cmd_vel/nav            geometry_msgs/Twist           contact evidence only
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

Wheel contacts set chassis height, roll and pitch. Terrain can initiate a
rollover, and /sim/flip remains available for scripted faults. The simulated
IMU, LiDAR and depth camera move with the chassis. Ground truth retains
level-heading yaw for trajectory scoring and reports elevation as z.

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
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import Empty, String
from tf2_ros import StaticTransformBroadcaster

from rover_core.swerve import Wheel, WheelMeasurement, body_twist
from rover_interfaces.msg import WheelStates
from rover_lidar.wheel_returns import WheelReturnFilter
from .lidar_fault import occlude_inverted_scan

from .depth_noise import StereoNoise
from .terrain import FALLBACK_BELLY_M, ContactEpisodes, TerrainModel, Tumble, wheel_contacts
from .trial_evidence import TRUTH_QUEUE_DEPTH
from .tyre_scan import noisy_ranges, tyre_surface_ranges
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
        with open(_share("rover_estimation", "config", "estimation.yaml")) as f:
            imu_rpy = yaml.safe_load(f)["estimator"]["ros__parameters"]["imu_rpy_deg"]
        self.R_imu_chassis = _rot(_quat_rpy(*(math.radians(a) for a in imu_rpy))).T
        self.gyro_noise = p("gyro_noise_dps", 0.12).value * math.pi / 180
        self.accel_noise = p("accel_noise", 0.03).value
        self.vibration = p("vibration_per_mps", 1.5).value             # m/s^2 rms per m/s
        self.lidar_sigma = p("lidar_sigma", 0.012).value
        self.lidar_dropout = p("lidar_dropout", 0.02).value
        self.footprint = p("footprint_half", [0.21, 0.26]).value      # half length, half width
        self.body_half = p("body_half", [0.0, 0.0]).value
        self.body_vertical = p("body_vertical", [0.0, 0.0]).value
        self.tyre_radius = p("tyre_outer_radius", 0.0).value
        self.tyre_half_width = p("tyre_width", 0.0).value * 0.5
        self.swept_half = p("swept_half", [0.0, 0.0]).value
        self.battery_mah = p("battery_capacity_mah", 5000.0).value
        self.battery_soc = p("battery_start_soc", 0.9).value
        self.base_power = p("base_power_w", 9.0).value                # Jetson + sensors
        self.drive_power = p("drive_power_w_per_mps", 60.0).value
        self.chassis_height = p("chassis_height", 0.08).value         # base_link above the floor
        self.flip_duration = p("flip_duration", 2.0).value
        self.degrade_inverted_lidar = p("degrade_inverted_lidar", False).value
        self.depth_size = [int(v) for v in p("depth_size", [128, 96]).value]
        self.depth_f = p("depth_focal_px", 78.0).value                  # at depth_size
        self.depth_f_full = p("depth_focal_full_px", 390.0).value       # at 640x480, for noise
        self.depth_baseline = p("depth_baseline", 0.095).value
        self.depth_subpixel = p("depth_subpixel", 0.1).value
        self.stereo_noise = StereoNoise(
            p("depth_fill_dropout", 0.05).value,
            self.depth_subpixel / (self.depth_f_full * self.depth_baseline),
            p("depth_grazing_dropout", 0.0).value,
            p("depth_grazing_mirror", 0.0).value,
            p("depth_grazing_deg", 15.0).value,
            p("depth_mirror_depth", 0.10).value,
        )
        self.stereo_rng = np.random.default_rng(np.random.SeedSequence([self.seed, 455]))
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
        self.tyre_filter = None
        self.tyre_error_limit = 0.0
        self.self_hits = 0
        self.lidar_wheel_stamp = 0.0
        mode = p("tyre_filter_mode", "world_only").value
        if mode != "world_only":
            cfg = self.lidar_cfg
            rig = [(w.name, w.x, w.y, w.offset) for w in self.wheels]
            self.tyre_filter = WheelReturnFilter(
                rig, self.radius_cfg, cfg["tyre_echo_half_width"], cfg["tyre_radius_margin"],
                cfg["mount_xyz"], _quat_rpy(*np.radians(cfg["mount_rpy_deg"])),
                round(2*math.pi/self.lidar_res), math.radians(cfg["angle_offset_deg"]),
                tyre_outer_radius=drv["tyre_outer_radius"], tyre_half_width=drv["tyre_width"]/2, mode=mode)
            f = self.tyre_filter
            # A range error moves the endpoint at most that far in both the
            # radial and axial directions. Use the tighter measured allowance.
            self.tyre_error_limit = max(0.0, min(f.radius - f.tyre_radius,
                                                 f.half_width - f.tyre_half_width))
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
        swept = self.swept_half if self.tyre_radius > 0 else self.footprint
        self.terrain = TerrainModel(self.world, self.wheels, self.axis, swept, self.body_half)
        self.steer = {}
        self.support = self.terrain.support(self.pose, self.steer, False)
        self.attitude = self.support.attitude
        self.start_height = self.attitude.z
        self.peak_height = 0.0
        self.peak_tilt = 0.0
        self.tilt_rates = (0.0, 0.0)
        self.twist = np.zeros(3)          # body vx, vy, wz (true)
        self.acc_body = np.zeros(2)
        self.world_started_ns = time.time_ns()
        self.contacts = 0
        self.contact_kinds = {}
        self.contact_kind = None
        self.contact_episodes = ContactEpisodes(self.footprint)
        self.first_contact = None
        self.nav_command = None
        self.distance = 0.0
        self.min_clearance = math.inf
        self.person_interval_gap = math.inf
        self.wheel_meas = None
        self.wheel_stamp = 0.0
        self.mah_used = 0.0
        self.imu_count = 0
        self.last_imu_stamp = None
        self.t_last = time.monotonic()
        self.flip_rate = 0.0
        self.phi = 0.0                    # rotation about the flip axis: 0 upright, pi inverted
        self.tumble = None
        self.flips = 0
        self.last_flip = None

        self.pub_imu = self.create_publisher(Imu, "/imu/mpu/data_raw", 50)
        self.pub_imu_status = self.create_publisher(String, "/imu/mpu/status", 1)
        self.pub_scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        if self.tyre_filter:
            self.pub_external = self.create_publisher(LaserScan, "/scan_external", qos_profile_sensor_data)
        self.pub_lidar_status = self.create_publisher(String, "/rover/lidar_status", 10)
        self.pub_batt = self.create_publisher(String, "/rover/battery", 10)
        self.pub_truth = self.create_publisher(Odometry, "/sim/ground_truth", TRUTH_QUEUE_DEPTH)
        self.pub_depth_truth = self.create_publisher(String, "/sim/depth_truth", 10)
        self.pub_status = self.create_publisher(String, "/sim/status", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_world = self.create_publisher(String, "/sim/world", latched)
        self.create_subscription(WheelStates, "/rover/wheel_states", self._on_wheels, 10)
        self.create_subscription(Twist, "/cmd_vel/nav", self._on_nav_command, 1)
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
        self.pub_world.publish(String(data=json.dumps(self.world.depth_truth(self.footprint))))

    # ── inputs ────────────────────────────────────────────────────────
    def _on_wheels(self, m):
        self.wheel_meas = [WheelMeasurement(w.name, w.steer, w.steer_rate, w.wheel_rate) for w in m.wheels]
        self.steer = {w.name: w.steer for w in self.wheel_meas}
        self.wheel_stamp = time.monotonic()
        if self.tyre_filter:
            self.lidar_wheel_stamp = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
            self.tyre_filter.update_wheels(self.lidar_wheel_stamp, m.wheels)

    def _on_nav_command(self, msg):
        self.nav_command = time.monotonic(), msg.linear.x, msg.linear.y, msg.angular.z

    def _contact(self, pose, points=()):
        if self.tyre_radius <= 0 or self.wheel_meas is None:
            return self.world.footprint_hits(pose, *self.footprint, check_drops=False, check_low=False)
        # A swept box is useful for early rejection, but a straight wheel
        # has considerably less overhang than that box near a doorway.
        if not self.world.footprint_hits(pose, *self.swept_half, check_drops=False, check_low=False):
            return None
        hit = self.world.footprint_hits(pose, *self.body_half, check_drops=False, check_low=False)
        if hit:
            return hit
        points = points or wheel_contacts(self.world, self.wheels, self.steer, pose, self.inverted,
                                          self.axis, sample=False)
        for wheel in points:
            hit = self.world.footprint_hits((wheel.x, wheel.y, wheel.yaw), self.tyre_radius,
                                           self.tyre_half_width, check_drops=False, check_low=False)
            if hit:
                return hit
        return None

    # ── physics + IMU ─────────────────────────────────────────────────
    def _physics_and_imu(self):
        now = time.monotonic()
        dt = min(0.1, now - self.t_last)
        self.t_last = now
        self.world.step(dt, (self.pose, self.footprint[0], self.footprint[1]))
        target = np.zeros(3)
        self.flip_rate = 0.0
        airborne = self.tumble is not None
        if not airborne and self.wheel_meas and now - self.wheel_stamp < 0.2:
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
        old_attitude = self.attitude
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        hit = None
        patch = None
        attempted = None
        if airborne:
            pose, self.attitude, self.phi, landed = self.tumble.at(now)
            self.flip_rate = math.pi / self.tumble.duration
            self.pose = pose
            dx, dy = pose[0] - x, pose[1] - y
            target[:2] = (c*dx + s*dy) / max(dt, 1e-3), (-s*dx + c*dy) / max(dt, 1e-3)
            if dx or dy:
                hit = self._contact(pose)
            if landed:
                self.phi = math.atan2(math.sin(self.phi), math.cos(self.phi))
                self.tumble = None
                self.last_flip["landed_stamp_ns"] = self.get_clock().now().nanoseconds
                self.support = self.terrain.support(self.pose, self.steer, self.inverted)
                self.attitude = self.support.attitude
                self.get_logger().info(f"landed {'inverted' if self.inverted else 'upright'}")
        else:
            attempted = target
            nx = x + (c * target[0] - s * target[1]) * dt
            ny = y + (s * target[0] + c * target[1]) * dt
            nyaw = math.atan2(math.sin(yaw + target[2] * dt), math.cos(yaw + target[2] * dt))
            pose = (nx, ny, nyaw)
            bottom = -self.body_vertical[1] if self.inverted else self.body_vertical[0]
            belly = self.chassis_height + bottom if self.tyre_radius > 0 else FALLBACK_BELLY_M
            ground = self.terrain.advance(self.support, pose, self.steer, self.inverted, belly)
            points = ground.support.contacts if not ground.hit or ground.fall else ()
            obstruction = self._contact(pose, points)
            hit = obstruction or ground.hit
            if obstruction is None:
                patch = ground.hit_patch
            if ground.fall and obstruction is None:
                landing = ground.fall.landing
                landing_points = wheel_contacts(self.world, self.wheels, self.steer, landing,
                                                not self.inverted, self.axis, sample=False)
                landing_hit = self._contact(landing, landing_points)
                if landing_hit is None:
                    self.pose = pose
                    self._start_flip(now, ground.fall.cause, landing, ground.fall.depth)
                else:
                    hit = landing_hit
                    patch = None
            if not hit:
                self.pose, self.support, self.attitude = pose, ground.support, ground.support.attitude
                if self.world.has_terrain:
                    self.peak_tilt = max(self.peak_tilt, math.acos(math.cos(self.attitude.roll)
                                                                  * math.cos(self.attitude.pitch)))
                    self.peak_height = max(self.peak_height, self.attitude.z - self.start_height)
            elif self.tumble is None:
                target = np.zeros_like(target)  # wheel readings continue while the chassis is obstructed
        if self.contact_episodes.observe(hit, patch, self.pose):
            self.contacts += 1
            self.contact_kinds[hit] = self.contact_kinds.get(hit, 0) + 1
            # Read the demand before physics zeros motion on a blocked step.
            command = self.nav_command
            detail = {
                "stamp_ns": self.get_clock().now().nanoseconds,
                "pose_world": [round(x, 4), round(y, 4), round(yaw, 4)],
                "patch_world_xy": [patch.x, patch.y] if patch is not None else None,
                "attempted_twist": [round(float(value), 4) for value in attempted] if attempted is not None else None,
                "nav_twist": command[1:] if command is not None else None,
                "nav_command_age_s": round(now - command[0], 4) if command is not None else None,
            }
            if self.first_contact is None:
                self.first_contact = dict(detail, kind=hit)
            self.get_logger().warn(
                f"CONTACT #{self.contacts} ({hit}) at ({x:.2f}, {y:.2f}) in the world {json.dumps(detail)}")
        self.contact_kind = hit
        self.twist = target
        self.tilt_rates = ((self.attitude.roll - old_attitude.roll) / max(dt, 1e-3),
                           (self.attitude.pitch - old_attitude.pitch) / max(dt, 1e-3))
        self.distance += math.hypot(self.pose[0] - x, self.pose[1] - y)
        self.min_clearance = min(self.min_clearance, self.world.clearance(self.pose))
        if self.world.people:
            self.person_interval_gap = min(self.person_interval_gap,
                                           self.world.person_clearance(self.pose, *self.footprint))

        # Body acceleration (dv/dt + w x v), smoothed like the chassis mass would.
        dv = (self.twist - prev) / max(dt, 1e-3)
        a = np.array([dv[0] - self.twist[2] * self.twist[1], dv[1] + self.twist[2] * self.twist[0]])
        self.acc_body += (a - self.acc_body) * min(1.0, dt / 0.08)
        self._emit_imu(now, dt)
        self._publish_truth()

    def _emit_imu(self, now, dt):
        stamp_ns = self.get_clock().now().nanoseconds
        # The MPU samples between polls, including when a callback runs late.
        # Reconstruct that FIFO cadence instead of losing samples with a fixed
        # four-sample batch. Retain the driver's clamp across clock rewinds.
        n = (4 if self.last_imu_stamp is None or stamp_ns <= self.last_imu_stamp else
             (stamp_ns - self.last_imu_stamp) // 5_000_000)
        speed = math.hypot(self.twist[0], self.twist[1])
        vib = self.vibration * speed
        R_imu_tilt = self.R_imu_chassis @ _flip_rot(self.axis, self.phi).T
        R_imu_base = (R_imu_tilt @ self._tilt_rotation().T
                      if self.attitude.roll or self.attitude.pitch else R_imu_tilt)
        dr, dp = self.tilt_rates
        pitch = self.attitude.pitch
        w_heading = [dr*math.cos(pitch), dp, self.twist[2] - dr*math.sin(pitch)]
        w_imu = R_imu_base @ w_heading
        if self.flip_rate:
            flip_w = [0.0, self.flip_rate, 0.0] if self.axis == "pitch" else [self.flip_rate, 0.0, 0.0]
            w_imu += R_imu_tilt @ flip_w
        f_imu = R_imu_base @ [*self.acc_body, G]
        for k in range(n):
            t_ns = stamp_ns - (n - 1 - k) * 5_000_000
            # Match imu_node's FIFO timestamp contract: delayed timer callbacks
            # can bunch batches together, but samples never move backwards.
            if self.last_imu_stamp is not None and t_ns <= self.last_imu_stamp:
                t_ns = self.last_imu_stamp + 1000
            self.last_imu_stamp = t_ns
            # Publish in the MPU axes, as the hardware driver does. The estimator
            # transforms these samples back to chassis_link.
            gyro = w_imu + self.gyro_bias + self.rng.normal(0, self.gyro_noise, 3) \
                + self.rng.normal(0, 0.02 * vib, 3)
            acc = f_imu + self.rng.normal(0, self.accel_noise, 3) + self.rng.normal(0, vib, 3)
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
        o.pose.pose.position.z = self.attitude.z - self.start_height
        q = _quat_yaw(yaw)
        o.pose.pose.orientation.w, o.pose.pose.orientation.z = q[0], q[3]
        o.twist.twist.linear.x, o.twist.twist.linear.y = float(self.twist[0]), float(self.twist[1])
        o.twist.twist.angular.z = float(self.twist[2])
        self.pub_truth.publish(o)

    # ── LiDAR ─────────────────────────────────────────────────────────
    def _scan(self):
        cfg = self.lidar_cfg
        n = int(round(2 * math.pi / self.lidar_res))
        angle_min = 0.0 if self.tyre_filter else -math.pi
        beam = angle_min + self.lidar_res * np.arange(n)        # laser frame, CCW
        dirs = np.stack([np.cos(beam), np.sin(beam), np.zeros(n)], 1)
        origin, R = self._sensor_pose(cfg.get("mount_xyz", [0.0, 0.0, 0.0]),
                                      [math.radians(a) for a in cfg.get("mount_rpy_deg", [0, 0, 0])])
        world_ranges = self.world.cast3d(origin, dirs @ R.T, self.lidar_max)
        tyres = None
        if self.tyre_filter:
            f = self.tyre_filter
            angles = {w.name: w.steer for w in (self.wheel_meas or [])}
            tyres = tyre_surface_ranges(f.rays, f.origin, self.wheels, angles,
                                       f.tyre_radius, f.tyre_half_width)
        r = noisy_ranges(world_ranges, tyres, self.rng, self.lidar_sigma, self.tyre_error_limit)
        r[self.rng.random(n) < self.lidar_dropout] = np.inf
        r[r < self.lidar_min] = np.inf
        r = occlude_inverted_scan(r, enabled=self.degrade_inverted_lidar,
                                 inverted=self.inverted, airborne=self.tumble is not None)
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = cfg.get("frame_id", "laser")
        msg.angle_min = angle_min
        msg.angle_increment = self.lidar_res
        msg.angle_max = msg.angle_min + self.lidar_res * (n - 1)
        msg.scan_time = 0.1
        msg.time_increment = 0.0 if self.tyre_filter else 0.1 / n
        msg.range_min = self.lidar_min
        msg.range_max = float(cfg.get("range_max", 25.0))
        msg.ranges = [float(v) for v in r]
        self.pub_scan.publish(msg)
        if self.tyre_filter:
            # The world renderer takes one instantaneous wheel/chassis snapshot.
            # Use the measured angle at its sample stamp if fresh. With a stale
            # wheel state the raw tyre is still visible and the CAD mask opens.
            scan_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            snapshot = (self.lidar_wheel_stamp if 0 <= scan_stamp-self.lidar_wheel_stamp <= .045 else scan_stamp)
            indices = self.tyre_filter.mask(r, snapshot, 0.0, beam_bearings=beam)
            self.self_hits = len(indices)
            for i in indices:
                msg.ranges[i] = math.nan
            self.pub_external.publish(msg)

    # ── sensor geometry ───────────────────────────────────────────────
    @property
    def inverted(self):
        return math.cos(self.phi) < 0.0

    def _on_flip(self, _):
        if self.tumble is None:
            self._start_flip(time.monotonic(), "command", self.pose, 0.0)

    def _start_flip(self, now, cause, landing, drop_m):
        end = self.terrain.support(landing, self.steer, not self.inverted).attitude
        self.tumble = Tumble(now, self.flip_duration, tuple(self.pose), tuple(landing),
                             self.attitude, end, self.phi)
        self.flips += 1
        self.last_flip = {"cause": cause, "drop_m": drop_m, "landing": self._to_start(*landing)}
        self.get_logger().info(f"flip #{self.flips} started ({cause})")

    def _tilt_rotation(self):
        return _rot(_quat_rpy(self.attitude.roll, self.attitude.pitch, 0.0))

    def _sensor_pose(self, mount_xyz, mount_rpy):
        """World origin (x, y, z) and rotation (sensor -> world) of a sensor on chassis_link."""
        x, y, yaw = self.pose
        heading = _rz(yaw)
        if self.attitude.roll or self.attitude.pitch:
            heading = heading @ self._tilt_rotation()
        Rwc = heading @ _flip_rot(self.axis, self.phi)
        o = np.array([x, y, self.chassis_height + self.attitude.z]) + Rwc @ np.asarray(mount_xyz, float)
        return o, Rwc @ _rot(_quat_rpy(*mount_rpy))

    # ── D455 depth (realsense2_camera topics) ─────────────────────────
    def _depth(self):
        cfg = self.depth_cfg
        origin, R = self._sensor_pose(cfg.get("mount_xyz", [0.21, 0.0, 0.0]),
                                      [math.radians(a) for a in cfg.get("mount_rpy_deg", [0, 0, 0])])
        directions = self.depth_rays @ (R @ self.R_opt).T
        r = self.world.cast3d(origin, directions, self.depth_range[1])
        z = self.stereo_noise.sample(origin[2], directions, r, self.depth_norm,
                                     *self.depth_range, self.stereo_rng)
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
        if self.pub_depth_truth.get_subscription_count():
            # The single-threaded world still holds the exact pose and people
            # used for this ray cast. Publish only to simulation evaluators.
            self.pub_depth_truth.publish(String(data=json.dumps({
                "stamp_ns": stamp.sec*1_000_000_000 + stamp.nanosec,
                "world_started_ns": self.world_started_ns,
                "pose": self._to_start(*self.pose), "people_xy": self._people_xy()})))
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
    def _people_xy(self):
        return [self._to_start(*p.pos)[:2] for p in self.world.people]

    def _status(self):
        x, y, yaw = self._to_start(*self.pose)
        people = [[round(x, 2), round(y, 2), p.radius]
                  for (x, y), p in zip(self._people_xy(), self.world.people)]
        person_gap, self.person_interval_gap = self.person_interval_gap, math.inf
        self.pub_status.publish(String(data=json.dumps({
            "world": self.world.name, "stamp_ns": self.get_clock().now().nanoseconds,
            "world_started_ns": self.world_started_ns, "truth": [round(x, 3), round(y, 3), round(yaw, 4)],
            "contacts": self.contacts, "contact_kinds": self.contact_kinds, "in_contact": self.contact_kind is not None,
            "contact_steps": self.contact_episodes.steps,
            "first_contact": self.first_contact,
            "inverted": self.inverted, "flipping": self.tumble is not None, "flips": self.flips,
            "last_flip": self.last_flip, "terrain_height_m": self.attitude.z - self.start_height,
            "flip_angle_deg": math.degrees(self.phi),
            "terrain_roll_pitch_deg": [math.degrees(self.attitude.roll), math.degrees(self.attitude.pitch)],
            "peak_ground_tilt_deg": math.degrees(self.peak_tilt), "peak_ground_height_m": self.peak_height,
            "distance": round(self.distance, 2), "min_clearance": round(self.min_clearance, 3),
            "person_clearance_m": round(person_gap, 3) if math.isfinite(person_gap) else None,
            "people": people, "radius_true": self.radius_true})))

    def _sensor_status(self):
        self.pub_imu_status.publish(String(data=json.dumps({
            "ok": True, "error": "", "interface": "sim", "device": "sim",
            "rate_hz": float(self.imu_count), "magnetometer": False, "fifo_overflows": 0})))
        self.imu_count = 0
        self.pub_lidar_status.publish(String(data=json.dumps({
            "ok": True, "error": "", "port": "sim", "rate_hz": 10.0, "bad_crc": 0,
            "tyre_returns": self.self_hits,
            "tyre_filter_mode": self.tyre_filter.mode if self.tyre_filter else "world_only"})))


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
