"""Select one autonomy command before Nav2 collision monitoring.

A recovery is a straight slide, measured in local odometry. Recheck its whole
remaining translation against the newest observations before sending each command.
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import tf2_ros

from rover_core.mission_command import normalize_mission_command
from rover_core.swerve import Twist2D, Wheel, limit_twist

from .mission_state import ACTIVE, drive_deadline
from .escape import HEADINGS, choose_heading, free_distance, nearest_free, scan_change, shorter_slide

CARDINAL_HEADINGS = (0.0, math.pi / 2, math.pi, -math.pi / 2)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def planar_footprint(xy, tx, ty, yaw):
    """Return a costmap polygon to base axes, preserving offsets and padding."""
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.asarray(xy, dtype=float) - (tx, ty)) @ np.array([[c, -s], [s, c]])


def moving(msg):
    return bool(msg.linear.x or msg.linear.y or msg.angular.z)


class Escape(Node):
    def __init__(self):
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
        self.nominal_half = (self.half_len, self.half_wid)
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
        self.odom_stamp_age = p("odom_stamp_age_s", 1.0).value
        self.mission_timeout = p("mission_timeout_s", 1.5).value
        self.base = p("base_frame", "base_link").value
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.points = np.empty((0, 2))
        self.scan_until = self.odom_until = self.mission_until = -math.inf
        self.surround_observed = False
        self.pos = None
        self.odom_speed = self.odom_wz = self.odom_dist = 0.0
        self.scans = []
        self.drive_until = -math.inf
        self.mission_state = ""
        self.managed = self.await_active = False
        self.operator_hold = self.estopped = False
        self.manual_until = self.nav_until = self.costmap_until = -math.inf
        self.want_since = self.lethal_since = self.costmap = None
        self.escaping = None
        self.last_end = -math.inf
        self.forwarding_motion = False
        self.block_reason = ""

        self.selected = self.create_publisher(Twist, "/cmd_vel/autonomy_selected", 1)
        self.recovery = self.create_publisher(Twist, "/cmd_vel/escape", 1)
        self.events = self.create_publisher(String, "/rover/escape_event", 10)
        if self.axis_motion:
            self.axis_requested = self.create_publisher(Twist, "/cmd_vel/axis_requested", 1)
            self.create_subscription(Twist, "/cmd_vel_nav", self._on_requested, 1)
        self.create_subscription(Twist, "/cmd_vel_smoothed", self._on_smoothed, 1)
        self.create_subscription(Twist, "/cmd_vel/nav", self._on_nav, 1)
        self.create_subscription(Twist, "/cmd_vel/teleop", self._on_teleop, 1)
        self.create_subscription(LaserScan, "/scan_upright", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(PolygonStamped, footprint_topic, self._on_footprint, 1)
        self.create_subscription(Odometry, "/odometry/local", self._on_odom, 1)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, 1)
        self.create_subscription(String, "/rover/drive_status", self._on_drive, 1)
        self.create_subscription(String, "/rover/mission_status", self._on_mission, 1)
        self.create_subscription(String, "/rover/mission/command", self._on_command, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/rover/estop", self._on_estop, latched)
        self.create_timer(0.1, self._tick)

    def _expiry(self, stamp, lifetime, now):
        stamp_ns = Time.from_msg(stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        if not stamp_ns or age < -0.05:
            return -math.inf
        return now + lifetime - max(0.0, age)

    def _on_scan(self, m):
        now = time.monotonic()
        expiry = self._expiry(m.header.stamp, self.sensor_timeout, now)
        if now >= self.scan_until:
            self.scans.clear()
        self.scan_until = -math.inf
        self.surround_observed = False
        if now >= expiry or not math.isfinite(m.angle_min) or not math.isfinite(m.angle_increment) or not m.angle_increment:
            return
        r = np.asarray(m.ranges, float)
        ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max) & (r > 0)
        if not ok.any():
            return
        try:
            # scan_upright sends its TF and scan separately. Its latest level
            # transform must still belong to the current sensor time window.
            t = self.tf.lookup_transform(self.base, m.header.frame_id, Time())
        except tf2_ros.TransformException:
            return
        tf_stamp = t.header.stamp
        if tf_stamp.sec or tf_stamp.nanosec:
            expiry = min(expiry, self._expiry(tf_stamp, self.sensor_timeout, now))
        if now >= expiry:
            return
        a = m.angle_min + np.flatnonzero(ok) * m.angle_increment + yaw_of(t.transform.rotation)
        self.points = np.column_stack((r[ok] * np.cos(a) + t.transform.translation.x,
                                       r[ok] * np.sin(a) + t.transform.translation.y))
        # A few surviving beams cannot certify a slide. Require observations
        # around the chassis before allowing a recovery in any direction.
        sectors = np.floor(np.mod(a, 2 * math.pi) * (12 / (2 * math.pi))).astype(int)
        self.surround_observed = len(np.unique(np.clip(sectors, 0, 11))) == 12
        self.scan_until = expiry
        self.scans.append((now, r, self.odom_dist))
        while self.scans and now - self.scans[0][0] > 2.0:
            self.scans.pop(0)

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
            t = self.tf.lookup_transform(m.header.frame_id, self.base, Time.from_msg(m.header.stamp))
        except tf2_ros.TransformException:
            return
        # Nav2 publishes a planar polygon. Invert the same planar pose:
        # using the translation of an inverted 3D TF with yaw-only rotation
        # adds a fictitious offset proportional to tilt and odometry drift.
        q = t.transform.rotation
        position = t.transform.translation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if not (abs(norm - 1.) < 1e-3 and math.isfinite(position.x)
                and math.isfinite(position.y)):
            self.footprint_until = -math.inf
            self.pending_footprint = None
            return
        x, y = planar_footprint(xy, position.x, position.y, yaw_of(q)).T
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
        if now >= expiry or not all(map(math.isfinite, (*pos, v.linear.x, v.linear.y, v.angular.z))):
            self.odom_until = -math.inf
            return
        if self.pos is not None and now < self.odom_until:
            self.odom_dist += math.dist(pos, self.pos)
        self.odom_speed, self.odom_wz = math.hypot(v.linear.x, v.linear.y), v.angular.z
        self.pos, self.odom_until = pos, expiry

    def _on_drive(self, m):
        self.drive_until = drive_deadline(m.data)
        if time.monotonic() >= self.drive_until:
            self._drive_lost()

    def _drive_lost(self):
        if self.managed:
            self.operator_hold, self.await_active = True, False
        self._end("drive unavailable")
        self.want_since = self.lethal_since = None

    def _on_mission(self, m):
        now = time.monotonic()
        try:
            status = json.loads(m.data)
            state = status.get("state", "") if isinstance(status, dict) else ""
        except ValueError:
            state = ""
        if state in ACTIVE:
            self.managed = True
            if self.await_active and not self.estopped and now < self.drive_until:
                self.operator_hold = self.await_active = False
        elif self.managed or state == "PAUSED":
            self._end("mission " + str(state))
            self.want_since = self.lethal_since = None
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
            self.operator_hold, self.await_active = True, False
            self.want_since = self.lethal_since = None
            self._end(action)
        elif (action in ("goto", "patrol", "explore", "home", "resume")
              and not self.estopped and time.monotonic() < self.drive_until):
            self._end("new mission command")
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

    def _on_nav(self, m):
        now = time.monotonic()
        asks = math.hypot(m.linear.x, m.linear.y) >= 0.02 or abs(m.angular.z) >= 0.1
        if not asks or self.escaping or self.mission_state not in ACTIVE:
            self.want_since = None
        elif self.want_since is None or now >= self.nav_until:
            self.want_since = now
        self.nav_until = now + self.sensor_timeout

    def _event(self, text):
        self.get_logger().info(text)
        self.events.publish(String(data=text))

    def _send(self, msg, recovery=False):
        self.forwarding_motion = moving(msg)
        self.selected.publish(msg)
        if recovery:
            self.recovery.publish(msg)

    def _end(self, reason):
        if self.escaping is not None:
            self.escaping = self.want_since = self.lethal_since = None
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

    def _on_requested(self, msg):
        """Make the pure-pursuit command reachable for limited steering."""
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
        if self.escaping is None:
            reason = self._blocked(time.monotonic())
            if not all(map(math.isfinite, (m.linear.x, m.linear.y, m.angular.z))):
                reason = "invalid velocity"
            if not reason and self.steer_wheels:
                m = self._limited(m)          # the smoother's blend between two motions
            elif self.axis_motion and sum(bool(v) for v in (m.linear.x, m.linear.y, m.angular.z)) > 1:
                # Let the previous axis decay before passing the new one.
                reason = reason or "changing motion axis"
            if moving(m) and reason != self.block_reason:
                if reason:
                    self._event("autonomy held: " + reason)
                self.block_reason = reason
            self._send(Twist() if reason else m)

    def _choose_slide(self, headings):
        return choose_heading(self.points, self.half_len, self.half_wid, self.margin, headings=headings)

    def _tick(self):
        self._update_footprint()
        now = time.monotonic()
        if now >= self.drive_until:
            self._drive_lost()
            return
        blocked = self._blocked(now)
        if blocked:
            self._end(blocked)
            self.want_since = self.lethal_since = None
            return
        if self.mission_state not in ACTIVE or not self.surround_observed:
            if self.escaping:
                self._end("mission or scan coverage unavailable")
            self.want_since = self.lethal_since = None
            return
        if self.escaping:
            t0, heading, goal, start = self.escaping
            remaining = goal - math.dist(self.pos, start)
            if remaining <= 0 or now - t0 >= self.timeout:
                self._end("distance reached" if remaining <= 0 else "timeout")
                return
            free = free_distance(self.points, heading, self.half_len, self.half_wid, self.margin, remaining)
            if free < remaining - 1e-9:
                # A shorter safe segment still has to pass all the field
                # checks below. Preserve the old behaviour outside the adapter.
                allowed = shorter_slide(remaining, free) if hasattr(self,"_start_refused") else 0.
                if not allowed:
                    self._end("obstacle in remaining slide")
                    return
                self.escaping = t0, heading, goal-remaining+allowed, start
            cmd = Twist()
            x, y = math.cos(heading), math.sin(heading)
            cmd.linear.x = self.speed * x if abs(x) > 1e-9 else 0.0
            cmd.linear.y = self.speed * y if abs(y) > 1e-9 else 0.0
            self._send(cmd, recovery=True)
            return
        if now - self.last_end < self.cooldown:
            return
        still = self.odom_speed < 0.01 and abs(self.odom_wz) < 0.03
        stuck = (self.want_since is not None and now < self.nav_until and now - self.want_since > self.wedged_s
                 and (still or self._slipping()))
        lethal = self.lethal_since is not None and now < self.costmap_until and now - self.lethal_since > self.lethal_s
        # A controller can refuse every twist before the ordinary wedged
        # timer starts. Only the field adapter has the fresh local evidence.
        refused = (still and hasattr(self, "_start_refused") and self._start_refused(now))
        if not (stuck or lethal or refused):
            return
        why = "blocked start" if refused else ("wedged" if stuck else "start in lethal space")
        path, want = None, self.distance
        if lethal and not stuck and not self.axis_motion:
            exit_cell = nearest_free(*self.costmap)
            if exit_cell is not None:
                heading, d = exit_cell
                need = min(max(d + 0.10, 0.15), 0.4)
                free = free_distance(self.points, heading, self.half_len, self.half_wid, self.margin)
                if free >= need:
                    path, want = (heading, free), need
        if path is None:
            headings = CARDINAL_HEADINGS if self.axis_motion else HEADINGS
            path = self._choose_slide(headings)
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
