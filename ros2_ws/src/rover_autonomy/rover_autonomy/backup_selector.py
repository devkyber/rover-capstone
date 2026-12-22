"""Additional clearance check on Nav2 behaviour requests in the early-backup trial.

Nav2's BackUp asks for straight reverse and counts the distance travelled in
any direction. When the measured reverse is blocked, the selector drives the
same request diagonally backwards or sideways if that direction is measured
clear and the wheels can reach it (`BACKUP_HEADINGS` in backup.py). Only
when no such direction is clear does it hold the request at zero. The
collision monitor still checks every command after this.
"""
import math
import time
import numpy as np

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
import tf2_ros
from rover_core.swerve import Twist2D, limit_twist

from .backup import BACKUP_HEADINGS, EARLY_BACKUP_M, backup_grid_clear, measured_backup_heading
from .escape_node import CARDINAL_HEADINGS, Escape, yaw_of


class BackupSelector(Escape):
    def __init__(self, shared_tf=None):
        super().__init__(shared_tf)
        self.backup_distance = self.declare_parameter("nav2_backup_distance", EARLY_BACKUP_M).value
        self.behavior_output = self.create_publisher(Twist, "/cmd_vel_nav", 1)
        self.create_subscription(Twist, "/cmd_vel/behavior_requested", self._behavior_request, 1)
        self.backup_heading = None
        self.backup_grid_until = -math.inf
        self.backup_grid = None
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self._on_backup_grid, 1)

    def _on_backup_grid(self, msg):
        now = time.monotonic()
        self.backup_grid_until = -math.inf
        until = self._expiry(msg.header.stamp, 2.5, now)
        i, q = msg.info, msg.info.origin.orientation
        if (until <= now or i.width < 1 or i.height < 1 or len(msg.data) != i.width*i.height
                or not math.isfinite(i.resolution) or i.resolution <= 0
                or abs(q.x)+abs(q.y)+abs(q.z)+abs(abs(q.w)-1) > 1e-5):
            return
        origin = i.origin.position.x, i.origin.position.y
        if not all(map(math.isfinite, origin)):
            return
        self.backup_grid = (np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width),
                            i.resolution, origin, msg.header.frame_id)
        self.backup_grid_until = until

    def _end(self, reason):
        if (reason in ("teleop", "E-STOP", "drive unavailable", "pause", "cancel", "new mission command")
                or reason.startswith("mission ")):
            self.backup_heading = None
        super()._end(reason)

    def _backup_clear(self, now, heading, distance):
        if self.costmap is None or now >= min(self.costmap_until, self.backup_grid_until):
            return None
        clear = True
        for grid, res, origin, frame in (self.costmap[:3]+(self.costmap_frame,), self.backup_grid):
            try:
                tf = self.tf.lookup_transform(frame, self.base, Time()).transform
            except tf2_ros.TransformException:
                return None
            pose = tf.translation.x, tf.translation.y, yaw_of(tf.rotation)
            checked = backup_grid_clear(grid, res, origin, pose, heading, distance, self._monitor_half(), self.margin)
            if checked is None:
                return None
            clear &= checked
        return clear and measured_backup_heading(
            self._recovery_points(now), True, True, *self._monitor_half(), self.margin, distance,
            headings=(heading,), drop_points=self._points_in_base(self.drop_points)) is not None

    def _backup_headings(self):
        if self.axis_motion and not self.steer_wheels:
            return [h for h in BACKUP_HEADINGS if min(abs(math.remainder(h - c, math.tau))
                                                       for c in CARDINAL_HEADINGS) < 1e-9]
        if self.steer_wheels:
            return [math.pi, *(h for h in BACKUP_HEADINGS[1:] if self._reachable_slide(h))]
        return [math.pi]  # one-axis profile without a steering model: straight reverse only

    def _behavior_request(self, command):
        # Nav2 BackUp asks for pure -x. Inspect it before the normal wheel limit,
        # velocity smoother, terrain selector and final collision monitor.
        now = time.monotonic()
        valid = all(map(math.isfinite, (command.linear.x, command.linear.y, command.angular.z)))
        if not valid or command.linear.x >= 0 or command.linear.y or command.angular.z:
            self.backup_heading = None
        if not valid or command.linear.x < 0 and (command.linear.y or command.angular.z):
            command, self.backup_heading = Twist(), None
        elif command.linear.x < 0:
            fresh = now < self.recovery_scan_until and self.surround_observed
            heading = None
            # The Twist has no action distance. Check the longest Nav2 request
            # even when this command could be the shorter FollowPath recovery.
            if fresh and self.escaping is None and not self._blocked(now) and not (
                    self.use_depth_guard and now >= self.depth_until):
                if self.backup_heading is not None:
                    h = self.backup_heading - self.odom_pose[2]
                    if not self.steer_wheels and self.axis_motion:
                        h = round(h / (math.pi/2)) * (math.pi/2)
                    x, y = math.cos(h), math.sin(h)
                    projected = (limit_twist(Twist2D(x, y, 0.), self.steer_wheels)
                                 if self.steer_wheels else Twist2D(x, y, 0.))
                    if math.hypot(projected.vx, projected.vy) == 0.:
                        self.behavior_output.publish(Twist())
                        return
                    h = math.atan2(projected.vy, projected.vx)
                    remaining = max(.01, self.backup_distance - np.dot(
                        np.asarray(self.odom_pose[:2])-self.backup_start,
                        [math.cos(self.backup_heading), math.sin(self.backup_heading)]))
                    clear = self._backup_clear(now, h, remaining)
                    if clear:
                        heading = h
                    elif clear is not None:
                        self.backup_heading = None
                if self.backup_heading is None:
                    for h in self._backup_headings():
                        clear = self._backup_clear(now, h, self.backup_distance)
                        if clear is None:
                            break
                        if clear:
                            heading = h
                            break
            speed = -command.linear.x
            command = Twist()
            if heading is not None:
                x, y = math.cos(heading), math.sin(heading)
                command.linear.x = speed * x if abs(x) > 1e-9 else 0.0
                command.linear.y = speed * y if abs(y) > 1e-9 else 0.0
                if heading != math.pi and self.backup_heading is None:
                    self._event(f"reverse blocked: backing {math.degrees(heading):.0f} deg instead")
                if self.backup_heading is None:
                    self.backup_heading = heading + self.odom_pose[2]
                    self.backup_start = self.odom_pose[:2]
        self.behavior_output.publish(command)


def main():
    rclpy.init()
    node = BackupSelector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
