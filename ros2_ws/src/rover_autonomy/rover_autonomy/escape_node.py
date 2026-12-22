"""Select one autonomy command before Nav2 collision monitoring.

A recovery is a straight slide, measured in local odometry. Recheck its whole
remaining translation against the newest observations before sending each command.
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point32, PolygonStamped, PoseArray, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Bool, String
import tf2_ros

from rover_core.mission_command import normalize_mission_command
from rover_core.swerve import Twist2D, Wheel, limit_twist
from rover_interfaces.msg import MovingPerson, MovingPersonArray

from .controller_profile import smoother_input_topic
from .mission_state import ACTIVE, FINAL_VELOCITY_TOPIC, PRECISION_MISSIONS, drive_deadline
from .floor_support import FLOOR_MAX_AGE_S, UNKNOWN_SPEED, motion_policy
from .escape import (HEADINGS, NAV_SCAN_MAX_AGE_S, choose_heading, drop_free_distance, free_distance, lethal_points,
                     mapped_free_distance, nearest_free, scan_change)
from .moving_obstacles import MovingObstacleTracker
from .terrain import TerrainConfig, drop_motion_limit, swept_limit, wheel_swept_limit
from .reobserve_node import Reobserver

CARDINAL_HEADINGS = (0.0, math.pi / 2, math.pi, -math.pi / 2)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def moving(msg):
    return bool(msg.linear.x or msg.linear.y or msg.angular.z)


def scale_twist(msg, scale):
    command = Twist()
    command.linear.x = msg.linear.x * scale
    command.linear.y = msg.linear.y * scale
    command.angular.z = msg.angular.z * scale
    return command


class Escape(Node):
    def __init__(self, shared_tf=None):
        super().__init__("escape")
        p = self.declare_parameter
        self.axis_motion = p("axis_motion", False).value
        # [[name, x, y, offset, steer_min_rad, steer_max_rad], ...] from drive.launch.py.
        # With it, limited steering drives arcs and crab directions it can reach
        # (rover_core/swerve.py limit_twist); without it the old one-axis profile.
        geometry = json.loads(p("steer_geometry_json", "").value or "[]")
        self.steer_wheels = [Wheel(str(n), float(x), float(y), float(e), float(lo), float(hi))
                             for n, x, y, e, lo, hi in geometry]
        self.half_len = p("half_length", 0.21).value
        self.half_wid = p("half_width", 0.26).value
        self.swept_len = p("swept_half_length", self.half_len).value
        self.swept_wid = p("swept_half_width", self.half_wid).value
        self.nominal_half = (self.half_len, self.half_wid)
        self.footprint_padding = p("footprint_padding", 0.0).value
        self.terrain_cfg = TerrainConfig(**{k: p(k, v).value for k, v in TerrainConfig().__dict__.items()})
        self.use_depth_guard = p("use_depth_guard", True).value
        self.guard_stamp_ns = 0
        self.footprint_until = -math.inf
        self.pending_footprint = None
        footprint_topic = p("footprint_topic", "/local_costmap/published_footprint").value
        self.margin = p("margin", 0.04).value
        self.wedged_s = p("wedged_s", 4.0).value
        self.lethal_s = p("lethal_s", 1.0).value
        self.speed = p("speed", 0.06).value
        self.distance = p("distance", 0.20).value
        self.timeout = p("timeout_s", 6.0).value
        self.cooldown = p("cooldown_s", 8.0).value
        self.sensor_timeout = p("sensor_timeout_s", 0.35).value
        self.require_floor = p("require_floor_support", False).value
        self.unknown_floor_speed = p("unknown_floor_speed", UNKNOWN_SPEED).value
        if not math.isfinite(self.unknown_floor_speed) or self.unknown_floor_speed <= 0:
            raise ValueError("unknown_floor_speed must be finite and greater than zero")
        self.floor_patch, self.floor_until = None, -math.inf
        self.floor_stamp_ns = 0
        self.create_subscription(OccupancyGrid, "/depth/floor_support", self._on_floor, 1)
        self.odom_stamp_age = p("odom_stamp_age_s", 1.0).value
        self.mission_timeout = p("mission_timeout_s", 1.5).value
        self.base = p("base_frame", "base_link").value
        self.odom_frame = p("odom_frame", "odom").value
        self.tf = tf2_ros.Buffer() if shared_tf is None else shared_tf
        self.tfl = tf2_ros.TransformListener(self.tf, self) if shared_tf is None else None
        self.points = np.empty((0, 2))
        self.depth_points = np.empty((0, 2))
        self.depth_until = -math.inf
        self.drop_points = np.empty((0, 2))
        self.drop_stamp_ns = 0
        self.scan_until = self.recovery_scan_until = self.odom_until = self.mission_until = -math.inf
        self.scan_stamp_ns = 0
        self.pending_scan = None
        self.surround_observed = False
        self.pos = self.odom_pose = None
        self.odom_stamp_ns = 0
        self.depth_tf = None
        self.odom_speed = self.odom_wz = self.odom_dist = 0.0
        self.scans = []
        self.drive_until = -math.inf
        self.mission_state = ""
        self.managed = self.await_active = False
        self.operator_hold = self.estopped = False
        self.manual_until = self.nav_until = self.costmap_until = -math.inf
        self.final_request_until = -math.inf
        self.want_since = self.lethal_since = self.costmap = None
        self.costmap_frame = None
        self.escaping = None
        self.vetoed_headings = []
        self.monitor_stop_since = self.last_monitor_stop = None
        self.last_end = -math.inf
        self.forwarding_motion = False
        self.block_reason = ""
        self.goal_active = False
        self.goal = None
        self.last_demand = (0., 0.)
        self.people = MovingObstacleTracker()
        self.people_scan = None
        self.published_people = False
        directions = CARDINAL_HEADINGS if self.axis_motion else HEADINGS
        if self.steer_wheels:
            directions = [h for h in HEADINGS if self._reachable_slide(h)]
        self._view_headings = directions

        self.selected = self.create_publisher(Twist, "/cmd_vel/autonomy_selected", 1)
        collision_topic = p("collision_footprint_topic", "/rover/collision_footprint").value
        self.collision_footprint = self.create_publisher(PolygonStamped, collision_topic, 1)
        self._publish_collision_footprint()
        self.create_timer(.5, self._publish_collision_footprint)
        self.recovery = self.create_publisher(Twist, "/cmd_vel/escape", 1)
        self.events = self.create_publisher(String, "/rover/escape_event", 10)
        latest_observation = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.people_tracks = self.create_publisher(MovingPersonArray, "/people/tracks", latest_observation)
        self.create_subscription(PoseArray, "/people/confirmed", self._on_people, 1)
        self.axis_requested = self.create_publisher(Twist, smoother_input_topic(self.axis_motion), 1)
        self.create_subscription(Twist, "/cmd_vel_nav", self._on_requested, 1)
        self.create_subscription(TwistStamped, FINAL_VELOCITY_TOPIC, self._on_final_request, 1)
        self.create_subscription(Twist, "/cmd_vel_smoothed", self._on_smoothed, 1)
        monitor_topic = p("monitored_velocity_topic", "/cmd_vel/nav").value
        self.create_subscription(Twist, monitor_topic, self._on_monitored, 1)
        self.create_subscription(Twist, "/cmd_vel/teleop", self._on_teleop, 1)
        self.create_subscription(LaserScan, "/scan_upright", self._on_scan, latest_observation)
        self.create_subscription(PolygonStamped, footprint_topic, self._on_footprint, 1)
        self.create_subscription(Odometry, "/odometry/local", self._on_odom, 10)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, 1)
        self.create_subscription(String, "/rover/drive_status", self._on_drive, latest_observation)
        self.create_subscription(String, "/rover/mission_status", self._on_mission, 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.use_depth_guard:
            self.create_subscription(PointCloud2, "/depth/guard", self._on_depth_guard, 1)
            self.create_subscription(PointCloud2, "/depth/drop_lips", self._on_drop_lips, latched)
        self.reobserve = Reobserver(self) if self.use_depth_guard else None
        self.create_subscription(String, "/rover/mission/command", self._on_command, 10)
        self.create_subscription(Bool, "/rover/estop", self._on_estop, latched)
        self.create_timer(0.1, self._tick)

    def _monitor_half(self):
        return max(self.half_len, self.swept_len), max(self.half_wid, self.swept_wid)

    def _physical_half(self):
        # The live costmap footprint includes its configured padding already.
        return tuple(max(nominal, live - self.footprint_padding)
                     for nominal, live in zip(self.nominal_half, (self.half_len, self.half_wid)))

    def _publish_collision_footprint(self):
        msg = PolygonStamped()
        msg.header.frame_id = self.base
        msg.header.stamp = self.get_clock().now().to_msg()
        x, y = self._monitor_half()
        msg.polygon.points = [Point32(x=a, y=b) for a, b in ((x,y), (x,-y), (-x,-y), (-x,y))]
        self.collision_footprint.publish(msg)

    def _expiry(self, stamp, lifetime, now):
        stamp_ns = Time.from_msg(stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        if not stamp_ns or age < -0.05:
            return -math.inf
        return now + lifetime - max(0.0, age)

    def _on_floor(self, msg):
        now = time.monotonic()
        expiry = self._expiry(msg.header.stamp, FLOOR_MAX_AGE_S, now)
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        shape = (msg.info.height, msg.info.width)
        origin = msg.info.origin.position
        q = msg.info.origin.orientation
        res = msg.info.resolution
        if (now >= expiry or msg.header.frame_id != self.base or min(shape) < 1
                or max(shape) > 128 or len(msg.data) != shape[0]*shape[1]
                or not all(map(math.isfinite, (res, origin.x, origin.y))) or res <= 0 or origin.x < 0
                or (q.x, q.y, q.z, abs(q.w)) != (0.0, 0.0, 0.0, 1.0)
                or (now < self.floor_until and stamp_ns < self.floor_stamp_ns)):
            return
        grid = np.asarray(msg.data, np.int8).reshape(shape)
        if stamp_ns == self.floor_stamp_ns:
            # Accept duplicate transport only as additional positive evidence.
            if (now < self.floor_until and self.floor_patch[0].shape == shape
                    and self.floor_patch[1:] == (origin.x, origin.y, res)):
                self.floor_patch[0][grid == 100] = 100
            return
        self.floor_patch = (grid.copy(), origin.x, origin.y, res)
        self.floor_stamp_ns = stamp_ns
        self.floor_until = expiry

    def _apply_floor_policy(self, cmd, now):
        patch = self.floor_patch if self.use_depth_guard and now < self.floor_until else None
        scale, state = motion_policy(patch, cmd.linear.x, cmd.linear.y, cmd.angular.z,
                                     self.half_len, self.half_wid, require_floor=self.require_floor,
                                     unknown_speed=self.unknown_floor_speed, braking=self.terrain_cfg,
                                     wheels=self.steer_wheels,
                                     observation_age=max(0., (self.get_clock().now().nanoseconds-self.floor_stamp_ns)*1e-9))
        if scale == 0:
            reason = "confirmed depth hazard in swept path" if state == "hazard" else "invalid depth-motion input"
            return Twist(), reason
        if self.use_depth_guard and patch is None:
            # A missing exposure leaves low obstacles and lips unseen. Limit
            # the fastest corner as well as the centre, including pure turns.
            speed = math.hypot(cmd.linear.x, cmd.linear.y)
            speed += math.hypot(*self._monitor_half()) * abs(cmd.angular.z)
            if speed > self.unknown_floor_speed:
                scale = min(scale, self.unknown_floor_speed / speed)
        return (cmd if scale == 1 else scale_twist(cmd, scale)), ""

    def _on_scan(self, m):
        now = time.monotonic()
        stamp = Time.from_msg(m.header.stamp)
        expiry = self._expiry(m.header.stamp, NAV_SCAN_MAX_AGE_S, now)
        if stamp.nanoseconds <= self.scan_stamp_ns or now >= expiry:
            return
        self.scan_stamp_ns = stamp.nanoseconds
        r = np.asarray(m.ranges, float)
        ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max) & (r > 0)
        if (not m.header.frame_id or not math.isfinite(m.angle_min) or not math.isfinite(m.angle_increment)
                or not m.angle_increment or not ok.any()):
            self.pending_scan = None
            self.scan_until = self.recovery_scan_until = -math.inf
            self.surround_observed = False
            self.scans.clear()
            return
        # A previous scan may have acquired its transform since it arrived.
        self._update_scan(now)
        self.pending_scan = (m, stamp, expiry, r, ok)
        self._update_scan(now)

    def _update_scan(self, now):
        if self.pending_scan is None:
            return
        m, stamp, expiry, r, ok = self.pending_scan
        if now >= expiry:
            self.pending_scan = None
            return
        try:
            # The relay sends the scan and its capture-time transform separately.
            t = self.tf.lookup_transform(self.base, m.header.frame_id, stamp).transform
        except tf2_ros.TransformException:
            return
        self.pending_scan = None
        if now >= self.recovery_scan_until:
            self.scans.clear()
        a = m.angle_min + np.flatnonzero(ok) * m.angle_increment + yaw_of(t.rotation)
        ranges = r[ok]
        self.points = np.column_stack((ranges * np.cos(a) + t.translation.x,
                                       ranges * np.sin(a) + t.translation.y))
        # A few surviving beams cannot certify a slide. Require observations
        # around the chassis before allowing a recovery in any direction.
        sectors = np.floor(np.mod(a, 2 * math.pi) * (12 / (2 * math.pi))).astype(int)
        self.surround_observed = bool(np.bincount(sectors.clip(0, 11), minlength=12).all())
        self.scan_until = expiry
        self.recovery_scan_until = min(expiry, expiry - NAV_SCAN_MAX_AGE_S + self.sensor_timeout)
        self.scans.append((now, r, self.odom_dist))
        while self.scans and now - self.scans[0][0] > 2.0:
            self.scans.pop(0)
        if (now < self.recovery_scan_until
                and stamp.nanoseconds * 1e-9 - self.people.stamp >= self.people.config.scan_period_s - 1e-6
                and (self.people_scan is None or stamp > self.people_scan[0])):
            self._register_people_scan(now)
            self.people_scan = (stamp, m, self.recovery_scan_until)
            self._register_people_scan(now)

    def _register_people_scan(self, now):
        if self.people_scan is None:
            return
        stamp, scan, expiry = self.people_scan
        if now >= expiry:
            self.people_scan = None
            return
        try:
            t = self.tf.lookup_transform(self.odom_frame, scan.header.frame_id, stamp).transform
        except tf2_ros.TransformException:
            return  # TF and scans can arrive in either order.
        self.people_scan = None
        pose = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        if all(map(math.isfinite, pose)):
            capture = stamp.nanoseconds * 1e-9
            if self.people.observe(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                                   scan.range_max, pose, capture):
                tracks = self.people.predictions(capture)
                if tracks or self.published_people:
                    msg = MovingPersonArray(horizon_s=self.people.config.horizon_s)
                    msg.header.stamp = scan.header.stamp
                    msg.header.frame_id = self.odom_frame
                    msg.people = [MovingPerson(x=float(p.start[0]), y=float(p.start[1]),
                                               vx=float(p.velocity[0]), vy=float(p.velocity[1]),
                                               radius_m=float(p.radius), valid_for_s=p.valid_for,
                                               confirmed=p.confirmed) for p in tracks]
                    self.people_tracks.publish(msg)
                self.published_people = bool(tracks)

    def _on_people(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if msg.header.frame_id == self.odom_frame and 0 <= age <= self.people.config.vision_lifetime_s:
            self.people.confirm([(p.position.x, p.position.y) for p in msg.poses
                                 if math.isfinite(p.position.x) and math.isfinite(p.position.y)], stamp)

    def _on_footprint(self, m):
        self.pending_footprint = m
        self._update_footprint()

    def _update_footprint(self):
        m = self.pending_footprint
        if m is None:
            return
        now = time.monotonic()
        expiry = self._expiry(m.header.stamp, 1.2, now)
        xy = np.asarray([(p.x, p.y) for p in m.polygon.points], dtype=float)
        if now >= expiry or len(xy) < 3 or not np.isfinite(xy).all():
            self.footprint_until = -math.inf
            self.pending_footprint = None
            return
        # The local costmap publishes the oriented footprint in odom. Transform
        # at its own stamp; the matching odometry TF may arrive one callback later.
        try:
            t = self.tf.lookup_transform(self.base, m.header.frame_id, Time.from_msg(m.header.stamp))
        except tf2_ros.TransformException:
            return
        yaw = yaw_of(t.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        x = c * xy[:, 0] - s * xy[:, 1] + t.transform.translation.x
        y = s * xy[:, 0] + c * xy[:, 1] + t.transform.translation.y
        if np.ptp(x) < 1e-5 or np.ptp(y) < 1e-5:
            self.footprint_until = -math.inf
        else:
            self.half_len = max(self.nominal_half[0], float(np.max(np.abs(x))))
            self.half_wid = max(self.nominal_half[1], float(np.max(np.abs(y))))
            self.footprint_until = expiry
        self.pending_footprint = None

    def _on_odom(self, m):
        now = time.monotonic()
        # Fresh by arrival, with a looser bound on the stamp: under CPU load the
        # estimator's messages arrived older than sensor_timeout_s although they never
        # stopped, and escape stood down 1591 times in one run (2026-12-10).
        expiry = now + self.sensor_timeout if self._expiry(m.header.stamp, self.odom_stamp_age, now) > now else -math.inf
        v = m.twist.twist
        pos = (m.pose.pose.position.x, m.pose.pose.position.y)
        yaw = yaw_of(m.pose.pose.orientation)
        if now >= expiry or not all(math.isfinite(a) for a in (*pos, yaw, v.linear.x, v.linear.y, v.angular.z)):
            self.odom_until = -math.inf
            return
        if self.pos is not None and now < self.odom_until:
            self.odom_dist += math.dist(pos, self.pos)
        self.odom_speed, self.odom_wz = math.hypot(v.linear.x, v.linear.y), v.angular.z
        self.pos, self.odom_until = pos, expiry
        self.odom_pose = (*pos, yaw)
        self.odom_stamp_ns = Time.from_msg(m.header.stamp).nanoseconds

    def _on_drive(self, m):
        self.drive_until = drive_deadline(m.data)
        if time.monotonic() >= self.drive_until:
            self._drive_lost()

    def _drive_lost(self):
        # Stop on local drive loss. Mission status owns the pause and resume.
        self._end("drive unavailable")
        self.want_since = self.lethal_since = None

    def _on_mission(self, m):
        now = time.monotonic()
        try:
            status = json.loads(m.data)
            state = status.get("state", "") if isinstance(status, dict) else ""
        except ValueError:
            state = ""
            status = {}
        goal = status.get("goal") if state in ACTIVE else None
        # Nav2 can briefly be between goals while the mission retries the
        # same leg. Keep its rejected directions across that status gap.
        if (goal or state not in ACTIVE) and goal != self.goal:
            self.goal = goal
            self.vetoed_headings.clear()
        self.goal_active = bool(goal)
        if self.reobserve is not None and self.reobserve.active is not None and not self.goal_active:
            self.reobserve.cancel("goal ended", now)
        if state in ACTIVE:
            self.managed = True
            if self.await_active and not self.estopped and now < self.drive_until:
                self.operator_hold = self.await_active = False
        elif self.managed or state == "PAUSED":
            self._end("mission " + str(state))
            self.want_since = self.lethal_since = None
        if state not in PRECISION_MISSIONS:
            self._clear_final_request()
        self.mission_state = state
        self.mission_until = now + self.mission_timeout if state else -math.inf

    def _on_command(self, m):
        try:
            cmd = normalize_mission_command(json.loads(m.data))
        except ValueError:
            return
        if cmd is None:
            return
        action = cmd["action"]
        if action in ("pause", "cancel"):
            self._clear_final_request()
            self.operator_hold, self.await_active = True, False
            self.want_since = self.lethal_since = None
            self._end(action)
        elif (action in ("goto", "patrol", "explore", "home", "resume")
              and not self.estopped and time.monotonic() < self.drive_until):
            self._clear_final_request()
            self._end("new mission command")
            self.vetoed_headings.clear()
            self.want_since = self.lethal_since = None
            self.operator_hold = self.await_active = True
            self.mission_until = -math.inf

    def _on_estop(self, msg):
        self.estopped = msg.data
        if msg.data:
            if self.managed:
                self.operator_hold, self.await_active = True, False
            self._end("E-STOP")
            self.want_since = self.lethal_since = None

    def _on_teleop(self, _msg):
        self.manual_until = time.monotonic() + 1.0
        self._end("teleop")

    def _on_costmap(self, m):
        now = time.monotonic()
        prev_until = self.costmap_until
        self.costmap_until = -math.inf
        if now >= prev_until:
            self.lethal_since = None
        expiry = self._expiry(m.header.stamp, 2.5, now)
        if now >= expiry or self.mission_state not in ACTIVE:
            return
        try:
            t = self.tf.lookup_transform(m.header.frame_id, self.base, Time())
        except tf2_ros.TransformException:
            return
        x, y, res = t.transform.translation.x, t.transform.translation.y, m.info.resolution
        origin = (m.info.origin.position.x, m.info.origin.position.y)
        if res <= 0 or len(m.data) != m.info.height * m.info.width:
            return
        i, j = math.floor((y - origin[1]) / res), math.floor((x - origin[0]) / res)
        if not (0 <= i < m.info.height and 0 <= j < m.info.width):
            return
        self.costmap_until = expiry
        self.costmap_frame = m.header.frame_id
        self.costmap = (np.asarray(m.data, np.int16).reshape(m.info.height, m.info.width),
                        res, origin, (x, y, yaw_of(t.transform.rotation)))
        if m.data[i * m.info.width + j] < 99:
            self.lethal_since = None
        elif self.lethal_since is None:
            self.lethal_since = now

    def _slipping(self):
        if len(self.scans) < 5 or self.scans[-1][0] - self.scans[0][0] < 1.5:
            return False
        (_, r0, d0), (_, r1, d1) = self.scans[0], self.scans[-1]
        return d1 - d0 > 0.04 and scan_change(r0, r1) < 0.01

    def _note_demand(self, m, now):
        self.last_demand = (m.linear.x, m.linear.y)
        asks = math.hypot(m.linear.x, m.linear.y) >= 0.02 or abs(m.angular.z) >= 0.1
        if not asks or self.escaping or self.mission_state not in ACTIVE:
            self.want_since = None
        elif self.want_since is None or now >= self.nav_until:
            self.want_since = now
        self.nav_until = now + self.sensor_timeout

    def _event(self, text):
        self.get_logger().info(text)
        self.events.publish(String(data=text))

    def _on_depth_guard(self, msg):
        now = time.monotonic()
        expiry = self._expiry(msg.header.stamp, self.sensor_timeout, now)
        if now >= expiry or msg.header.frame_id != self.base:
            return
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds <= self.guard_stamp_ns:
            return
        pose = self._depth_pose(stamp)
        if pose is None:
            return
        x, y, yaw = pose
        xy = read_points_numpy(msg, field_names=("x", "y"), skip_nans=True).reshape(-1, 2)
        self.guard_stamp_ns = stamp.nanoseconds
        c, s = math.cos(yaw), math.sin(yaw)
        self.depth_points = xy @ np.array([[c, s], [-s, c]]) + (x, y)
        self.depth_until = expiry

    def _on_drop_lips(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if (msg.header.frame_id != self.odom_frame or stamp <= self.drop_stamp_ns
                or stamp > self.get_clock().now().nanoseconds + 50_000_000):
            return
        points = read_points_numpy(msg, field_names=("x", "y"), skip_nans=False).reshape(-1, 2)
        if np.isfinite(points).all():
            self.drop_points, self.drop_stamp_ns = points, stamp

    def _depth_pose(self, stamp):
        ns = stamp.nanoseconds
        # The guard and reobserver's collision cloud share the depth stamp.
        # Cache the stamped TF only. The odometry fallback can change meanwhile.
        if self.depth_tf is not None and self.depth_tf[0] == ns:
            return self.depth_tf[1]
        try:
            t = self.tf.lookup_transform(self.odom_frame, self.base, stamp).transform
            pose = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        except tf2_ros.TransformException:
            if self.odom_pose is None or abs(self.odom_stamp_ns - ns) > 80_000_000:
                return None
            pose = self.odom_pose
            return pose if all(map(math.isfinite, pose)) else None
        if not all(map(math.isfinite, pose)):
            return None
        if ns:
            self.depth_tf = ns, pose
        return pose

    def _local_depth_points(self, now):
        if now >= self.depth_until:
            return self.depth_points[:0]
        return self._points_in_base(self.depth_points)

    def _points_in_base(self, points):
        if self.odom_pose is None or not len(points):
            return points[:0]
        x, y, yaw = self.odom_pose
        c, s = math.cos(yaw), math.sin(yaw)
        return (points - (x, y)) @ np.array([[c, -s], [s, c]])

    def _recovery_points(self, now):
        return np.concatenate([self.points, self._local_depth_points(now)])

    def _recovery_costmap(self, now, distance):
        if self.costmap is None or now >= self.costmap_until:
            return None, (), self.margin
        try:
            tf = self.tf.lookup_transform(self.costmap_frame, self.base, Time()).transform
        except tf2_ros.TransformException:
            return None, (), self.margin
        grid, res, origin, _ = self.costmap
        pose = tf.translation.x, tf.translation.y, yaw_of(tf.rotation)
        margin = self.margin + res / math.sqrt(2)
        radius = math.hypot(*self._monitor_half()) + margin + distance
        return (grid, res, origin, pose), lethal_points(grid, res, origin, pose, radius), margin

    def _send(self, msg, recovery=False):
        if self.use_depth_guard and moving(msg):
            points = self._local_depth_points(time.monotonic())
            # Only odom-registered geometry on the braking trajectory can limit
            # motion here. A point inside the envelope permits retreat from it.
            age = max(0., (self.get_clock().now().nanoseconds-self.guard_stamp_ns)*1.e-9)
            # Tyres can still be steered out as a straight or crab command starts.
            hx, hy = self._monitor_half()
            scale = swept_limit(points, msg.linear.x, msg.linear.y, msg.angular.z, hx, hy,
                                self.terrain_cfg, age)
            if scale:
                scale = min(scale, wheel_swept_limit(points, msg.linear.x, msg.linear.y, msg.angular.z,
                                                     self.steer_wheels, self.terrain_cfg, age))
            # A retained odom snapshot is placed at the current pose. Only
            # the live cloud's reprojection uses its short sensor-age allowance.
            scale = min(scale, drop_motion_limit(self._points_in_base(self.drop_points),
                        msg.linear.x, msg.linear.y, msg.angular.z, math.hypot(hx, hy), self.terrain_cfg, 0.0))
            if scale < 1.0:
                msg = scale_twist(msg, scale)
        self.forwarding_motion = moving(msg)
        self.selected.publish(msg)
        if recovery:
            if not self.forwarding_motion:
                self.monitor_stop_since = self.last_monitor_stop = None
            self.recovery.publish(msg)

    def _on_monitored(self, msg):
        if self.escaping is None or not self.forwarding_motion:
            return
        if moving(msg):
            self.monitor_stop_since = self.last_monitor_stop = None
            return
        now = time.monotonic()
        if self.last_monitor_stop is None or now - self.last_monitor_stop >= self.sensor_timeout:
            self.monitor_stop_since = now
        self.last_monitor_stop = now
        if now - self.monitor_stop_since >= 0.5:
            self.vetoed_headings.append(self.escaping[1])
            self._end("collision monitor veto")

    def _unvetoed(self, heading):
        # A costmap exit can fall between the regular 15-degree headings.
        return all(abs(math.remainder(heading - vetoed, math.tau)) > math.radians(7.5)
                   for vetoed in self.vetoed_headings)

    def _end(self, reason):
        if self.reobserve is not None:
            self.reobserve.cancel(reason, time.monotonic())
        if self.escaping is not None:
            self.escaping = self.want_since = self.lethal_since = None
            self.monitor_stop_since = self.last_monitor_stop = None
            self.last_end = time.monotonic()
            self._send(Twist(), recovery=True)
            self._event("escape ended: " + reason)
        elif self.forwarding_motion:
            self._send(Twist())

    def _blocked(self, now):
        if self.estopped or self.operator_hold:
            return "operator or mission stop"
        if now >= self.drive_until:
            return "drive unavailable"
        if now < self.manual_until:
            return "teleop"
        if now >= self.scan_until:
            return "scan unavailable"
        if now >= self.odom_until:
            return "odometry unavailable"
        if now >= self.footprint_until:
            return "costmap footprint unavailable"
        if self.managed and self.mission_state not in ACTIVE:
            return "mission inactive"
        if self.managed and now >= self.mission_until:
            return "mission heartbeat expired"
        return ""

    def _limited(self, msg):
        t = limit_twist(Twist2D(msg.linear.x, msg.linear.y, msg.angular.z), self.steer_wheels)
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = t.vx, t.vy, t.wz
        return cmd

    def _reachable_slide(self, heading):
        x, y = math.cos(heading), math.sin(heading)
        cmd = limit_twist(Twist2D(x, y, 0.), self.steer_wheels)
        return abs(cmd.vx-x) + abs(cmd.vy-y) < 1.e-6

    def _on_requested(self, msg):
        if time.monotonic() >= self.final_request_until:
            self.final_request_until = -math.inf
            self._forward_requested(msg)

    def _on_final_request(self, msg):
        now = time.monotonic()
        expiry = self._expiry(msg.header.stamp, self.sensor_timeout, now)
        if (now >= expiry or msg.header.frame_id != self.base
                or self.mission_state not in PRECISION_MISSIONS or self._blocked(now)):
            return
        # Humble's BT can time out waiting for a child action to halt. A
        # fresh pose command takes priority over late Nav2 velocity requests.
        self.final_request_until = expiry
        self._forward_requested(msg.twist)

    def _clear_final_request(self):
        if self.final_request_until != -math.inf:
            self.final_request_until = -math.inf
            self.axis_requested.publish(Twist())

    def _forward_requested(self, msg):
        """Make the selected controller command reachable before smoothing."""
        if not self.axis_motion:
            self.axis_requested.publish(msg)
            return
        x, y, yaw = msg.linear.x, msg.linear.y, msg.angular.z
        cmd = Twist()
        if self.steer_wheels and all(map(math.isfinite, (x, y, yaw))):
            cmd = self._limited(msg)
        elif all(map(math.isfinite, (x, y, yaw))):     # no steering model: one axis at a time
            if x and not y:
                cmd.linear.x = x
            elif y and not x:
                cmd.linear.y = y
            elif not x and not y:
                cmd.angular.z = yaw
        self.axis_requested.publish(cmd)

    def _on_smoothed(self, m):
        if self.reobserve is not None and self.reobserve.exclusive(time.monotonic()):
            return
        if self.escaping is None:
            now = time.monotonic()
            reason = self._blocked(now)
            if not all(map(math.isfinite, (m.linear.x, m.linear.y, m.angular.z))):
                reason = "invalid velocity"
            if not reason and self.steer_wheels:
                m = self._limited(m)          # the smoother's blend between two motions
            elif self.axis_motion and sum(bool(v) for v in (m.linear.x, m.linear.y, m.angular.z)) > 1:
                # Let the previous axis decay before passing the new one.
                reason = reason or "changing motion axis"
            requested_motion = moving(m)
            demand = Twist() if reason else m
            if not reason:
                m, reason = self._apply_floor_policy(m, time.monotonic())
            if requested_motion and reason != self.block_reason:
                if reason:
                    self._event("autonomy held: " + reason)
                self.block_reason = reason
            selected = Twist() if reason else m
            # A collision-monitor stop must not erase evidence that the
            # controller is continuously asking for motion at this waypoint.
            self._note_demand(demand, now)
            self._send(selected)

    def _tick(self):
        self._update_footprint()
        now = time.monotonic()
        self._update_scan(now)
        if self.final_request_until != -math.inf and now >= self.final_request_until:
            self._clear_final_request()
        self._register_people_scan(now)
        blocked = self._blocked(now)
        if now >= self.drive_until:
            self._drive_lost()
            return
        if blocked:
            self._end(blocked)
            self.want_since = self.lethal_since = None
            return
        if self.mission_state not in ACTIVE or now >= self.recovery_scan_until or not self.surround_observed:
            if self.reobserve is not None:
                self.reobserve.cancel("mission or scan coverage unavailable", now)
            if self.escaping:
                self._end("mission or scan coverage unavailable")
            if self.mission_state not in ACTIVE or not self.surround_observed:
                self.want_since = self.lethal_since = None
            return
        if self.escaping is None and self.reobserve is not None and self.reobserve.tick(now):
            return
        drop_radius = math.hypot(*self._monitor_half())
        if self.escaping:
            t0, heading, goal, start = self.escaping
            remaining = goal - math.dist(self.pos, start)
            if remaining <= 0 or now - t0 >= self.timeout:
                self._end("distance reached" if remaining <= 0 else "timeout")
                return
            free = free_distance(self._recovery_points(now), heading, *self._monitor_half(), self.margin,
                                 remaining, physical_half=self._physical_half())
            if free < remaining - 1e-9:
                self._end("obstacle in remaining slide")
                return
            _, mapped, map_margin = self._recovery_costmap(now, remaining)
            if mapped_free_distance(mapped, heading, *self._monitor_half(), map_margin, remaining) < remaining - 1e-9:
                self._end("mapped obstacle in remaining slide")
                return
            if drop_free_distance(self._points_in_base(self.drop_points), heading, drop_radius, remaining) < remaining - 1e-9:
                self._end("drop in remaining slide")
                return
            cmd = Twist()
            x, y = math.cos(heading), math.sin(heading)
            cmd.linear.x = self.speed * x if abs(x) > 1e-9 else 0.0
            cmd.linear.y = self.speed * y if abs(y) > 1e-9 else 0.0
            cmd, reason = self._apply_floor_policy(cmd, now)
            if reason:
                self._end(reason)
                return
            self._send(cmd, recovery=True)
            return
        if now - self.last_end < self.cooldown:
            return
        still = self.odom_speed < 0.01 and abs(self.odom_wz) < 0.03
        slipping = self.want_since is not None and not still and self._slipping()
        if self.want_since is not None and not (still or slipping):
            # The window measures a continuous stall under demand. A brief
            # dip after driving for minutes must not trigger a recovery slide.
            self.want_since = now
        stuck = (self.want_since is not None and now < self.nav_until
                 and now - self.want_since > self.wedged_s)
        lethal = self.lethal_since is not None and now < self.costmap_until and now - self.lethal_since > self.lethal_s
        if not (stuck or lethal):
            return
        drop_points = self._points_in_base(self.drop_points)
        why = ("wedged: wheel slip" if slipping else "wedged") if stuck else "start in lethal space"
        path, want = None, self.distance
        points = self._recovery_points(now)
        map_pose, mapped, map_margin = self._recovery_costmap(now, .4)
        if not stuck and not self.axis_motion and map_pose is not None:
            exit_cell = nearest_free(*map_pose)
            if exit_cell is not None:
                heading, d = exit_cell
                need = min(max(d + 0.10, 0.15), 0.4)
                if self._unvetoed(heading) and free_distance(
                        points, heading, *self._monitor_half(), self.margin, need,
                        physical_half=self._physical_half()) >= need and mapped_free_distance(
                            mapped, heading, *self._monitor_half(), map_margin, need) >= need and drop_free_distance(
                            drop_points, heading, drop_radius, need) >= need:
                    path, want = (heading, need), need
        if path is None:
            headings = [h for h in (CARDINAL_HEADINGS if self.axis_motion else HEADINGS) if self._unvetoed(h)]
            path = choose_heading(points, *self._monitor_half(), self.margin, headings=headings,
                                  physical_half=self._physical_half(), drop_points=drop_points,
                                  drop_radius=drop_radius, map_points=mapped, map_margin=map_margin)
        if path is None:
            self._event(f"{why}, no free direction")
            self.last_end = now
            return
        heading, free = path
        goal = min(want, free)
        self.escaping = (now, heading, goal, self.pos)
        self.lethal_since = None
        self._event(f"{why}: sliding {goal:.2f} m toward {math.degrees(heading):.0f} deg")


def main():
    rclpy.init()
    node = Escape()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
