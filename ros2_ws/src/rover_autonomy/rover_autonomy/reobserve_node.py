"""Memory-only re-observation inside the existing pre-monitor velocity selector."""
from collections import deque
from dataclasses import dataclass
import math
import time

import numpy as np
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rover_drive.sensor_qos import sensor_input_qos
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, read_points_numpy
from std_msgs.msg import Header
import tf2_ros

from .depth_pipeline import ReobservationLease
from .escape import free_distance
from .reobservation import CameraView, axes, cell_keys, memory_blockers, plan_view, projected_blockers, turn_clear, wrap


@dataclass
class Inspection:
    targets: np.ndarray
    witnesses: np.ndarray
    destination: np.ndarray
    final_yaw: float
    until: float
    leased: bool = False
    view_stamp: int = 0
    views: int = 0


class Reobserver:
    def __init__(self, node):
        self.node = node
        p = node.declare_parameter
        self.wait = p("reobserve_blocked_s", 2.5).value
        self.turn_speed = p("reobserve_turn_rad_s", .38).value
        self.voxel = p("reobserve_voxel", .05).value
        self.minimum = p("reobserve_min_range", .4).value
        self.monitor_timeout = p("reobserve_monitor_timeout", 1.).value
        if min(self.wait, self.turn_speed, self.voxel, self.minimum, self.monitor_timeout) <= 0:
            raise ValueError("positive re-observation parameters required")
        self.camera = self.active = self.blocked_at = None
        self.unresolved = None
        self.snapshot = None
        self.pending = {k: deque(maxlen=4) for k in ("collision", "candidates")}
        self.arc = self.costmap = None
        self.carrots = deque(maxlen=6)
        if p("reobserve_rpp_arc", False).value:
            node.create_subscription(Path, "/lookahead_collision_arc", self._on_arc, 1)
            node.create_subscription(PointStamped, "/lookahead_point", self._on_carrot, 1)
            node.create_subscription(OccupancyGrid, "/local_costmap/costmap", self._on_grid, 1)
        self.fence_until = self.retry = -math.inf
        self.cancel_stamp_ns = 0
        self.publisher = node.create_publisher(PointCloud2, "/depth/reobserve_request", 1)
        info = p("reobserve_camera_info", "/camera/camera/depth/camera_info").value
        node.create_subscription(CameraInfo, info, self._on_camera, sensor_input_qos)
        node.create_subscription(PointCloud2, "/depth/collision", self._on_collision, 1)
        node.create_subscription(PointCloud2, "/depth/reobserve_candidates", self._on_candidates, 1)

    def _on_arc(self, msg):
        n = self.node
        now = time.monotonic()
        self.arc = None
        expires = n._expiry(msg.header.stamp, n.sensor_timeout, now)
        if msg.header.frame_id != n.odom_frame or not 1 <= len(msg.poses) <= 32 or expires <= now:
            return
        t = Time.from_msg(msg.header.stamp)
        start = n._depth_pose(t)
        xy = np.array([(p.pose.position.x,p.pose.position.y) for p in msg.poses])
        if start is not None and np.isfinite(xy).all():
            self.arc = t.nanoseconds, expires, np.asarray(start), xy

    def _on_carrot(self, msg):
        if msg.header.frame_id != self.node.base:
            return
        x,y = msg.point.x,msg.point.y
        if math.isfinite(x) and math.isfinite(y):
            chord = x*x+y*y
            self.carrots.append((Time.from_msg(msg.header.stamp).nanoseconds, 2*y/chord if chord > .001 else 0.))

    def _on_grid(self, msg):
        n = self.node
        now = time.monotonic()
        self.costmap = None
        expires = n._expiry(msg.header.stamp, .8, now)
        i = msg.info
        q = i.origin.orientation
        if (msg.header.frame_id != n.odom_frame or expires <= now or i.resolution <= 0.
                or not math.isfinite(i.resolution) or len(msg.data) != i.height*i.width
                or abs(q.x)+abs(q.y)+abs(q.z)+abs(abs(q.w)-1.) > 1e-5):
            return
        origin = np.array([i.origin.position.x,i.origin.position.y])
        if np.isfinite(origin).all():
            self.costmap = expires,np.asarray(msg.data,dtype=np.int8).reshape(i.height,i.width),origin,i.resolution

    def _arc_targets(self, now, pose, half, full, candidates):
        if self.arc is None or self.costmap is None or now >= min(self.arc[1], self.costmap[0]):
            return None
        stamp, _, start, arc = self.arc
        curvature = next((k for t,k in reversed(self.carrots) if t == stamp), None)
        if curvature is None:
            return None
        n = self.node
        _,grid,origin,res = self.costmap
        laser = n.points @ axes(pose[2]).T + pose[:2]
        return projected_blockers(arc,curvature,start,grid,origin,res,(n.half_len,n.half_wid),
                                  half+n.margin,full,candidates,laser,self.voxel)

    def _on_camera(self, msg):
        n = self.node
        fx, cx = msg.k[0], msg.k[2]
        if not math.isfinite(fx) or fx <= 0. or not 0 < cx < msg.width-1:
            return
        try:
            tf = n.tf.lookup_transform(n.base, msg.header.frame_id, Time.from_msg(msg.header.stamp)).transform
        except tf2_ros.TransformException:
            return
        q, t = tf.rotation, tf.translation
        # Optical +z expressed in base XY. Roll inversion changes image handedness
        # but not this forward direction. Use the narrower lateral frustum edge.
        dx, dy = 2*(q.x*q.z+q.w*q.y), 2*(q.y*q.z-q.w*q.x)
        horiz = math.hypot(dx, dy)
        tangent = min(cx, msg.width-1-cx)/fx
        if all(map(math.isfinite, (t.x, t.y, tangent, horiz))) and horiz > .1 and tangent > 0.:
            self.camera = CameraView((t.x, t.y), math.atan2(dy, dx),
                                     (self.minimum+self.voxel)/horiz, .85*tangent)

    @staticmethod
    def _xy(msg):
        return np.asarray(read_points_numpy(msg, field_names=("x","y"), skip_nans=True)).reshape(-1, 2)

    def _on_candidates(self, msg):
        if msg.header.frame_id == self.node.odom_frame:
            self._join("candidates", msg, self._xy(msg))

    def _on_collision(self, msg):
        n = self.node
        if msg.header.frame_id != n.base:
            return
        pose = n._depth_pose(Time.from_msg(msg.header.stamp))
        if pose is not None:
            self._join("collision", msg, self._xy(msg) @ axes(pose[2]).T + pose[:2])

    def _join(self, kind, msg, xy):
        n = self.node
        now = time.monotonic()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        until = n._expiry(msg.header.stamp, n.sensor_timeout, now)
        if until <= now or (self.snapshot is not None and stamp <= self.snapshot[0]):
            return
        self.pending[kind].append((stamp, xy))
        other = "collision" if kind == "candidates" else "candidates"
        for t, values in reversed(self.pending[other]):
            if t == stamp:
                data = {kind: xy, other: values}
                self.snapshot = (stamp, until, data["collision"], data["candidates"])
                return

    def _lease(self, points):
        n = self.node
        header = Header(stamp=n.get_clock().now().to_msg(), frame_id=n.odom_frame)
        xyz = np.column_stack((points, np.zeros(len(points))))
        self.publisher.publish(create_cloud_xyz32(header, xyz.tolist()))

    def cancel(self, reason, now):
        self.blocked_at = None
        if self.active is None:
            return
        leased = self.active.leased
        if leased:
            self._lease(self.active.targets[:0])
        self.active = None
        self.node._send(Twist(), recovery=True)
        self.node._event("memory re-observation ended: " + reason)
        self.cancel_stamp_ns = self.node.get_clock().now().nanoseconds
        # Until we see a capture after lease expiry, an older monitor input
        # might still be missing the temporarily separated cells. The input
        # itself expires at source_timeout even if the camera disconnects.
        if leased:
            self.fence_until = now + ReobservationLease.duration + self.monitor_timeout
        self.retry = now + self.node.cooldown

    def exclusive(self, now):
        if (self.snapshot is not None and self.snapshot[0] > self.cancel_stamp_ns+int(1e9*ReobservationLease.duration)
                and now < self.snapshot[1]):
            self.fence_until = -math.inf
        return self.active is not None or now < self.fence_until

    def tick(self, now):
        n = self.node
        if self.active is None and self.exclusive(now):
            return True
        if self.camera is None or self.snapshot is None or now >= self.snapshot[1] or n.odom_pose is None:
            self.cancel("fresh camera observations unavailable", now)
            return self.exclusive(now)
        stamp, _, full, candidates = self.snapshot
        pose = np.asarray(n.odom_pose)
        half = np.maximum([n.half_len, n.half_wid], [n.swept_len, n.swept_wid])
        if self.active is None:
            if now < self.retry or not n.goal_active or n.odom_speed >= .01 or abs(n.odom_wz) >= .03:
                self.blocked_at = None
                return False
            demand = n.last_demand if now < n.nav_until else (0., 0.)
            targets = memory_blockers(full, candidates, pose, n.points, half, n.margin, self.voxel, demand)
            projected = self._arc_targets(now, pose, half, full, candidates)
            if projected is not None:
                # A different source on the projected path vetoes a near-only
                # exception too. A clear/absent arc leaves the base case alone.
                targets = np.unique(np.vstack((targets,projected)),axis=0) if len(projected) else projected
            if not len(targets):
                self.blocked_at = None
                return False
            if self.blocked_at is None:
                self.blocked_at = now
            if now-self.blocked_at < self.wait:
                return False
            local = (full-pose[:2]) @ axes(pose[2])
            local_targets = (targets-pose[:2]) @ axes(pose[2])
            points = np.vstack((n.points, local, local_targets))
            # Limit each slide to actual wheel-feasible headings. The existing
            # swerve limiter checks the requested pure turn on every tick too.
            headings = n._view_headings
            keys = frozenset(cell_keys(targets, self.voxel))
            same_view = (self.unresolved is not None and self.unresolved[0] == keys
                         and np.linalg.norm(pose[:2]-self.unresolved[1][:2]) < self.voxel
                         and abs(wrap(pose[2]-self.unresolved[1][2])) < .15)
            plan = plan_view(local_targets, points, self.camera, half, n.margin, headings,
                             allow_stationary=not same_view)
            if plan is None:
                self.retry = now + n.cooldown
                self.blocked_at = None
                return False
            angle = pose[2]+plan.heading
            destination = pose[:2]+plan.distance*np.array([math.cos(angle), math.sin(angle)])
            duration = 3+2*(plan.distance/n.speed + abs(plan.yaw)/self.turn_speed)
            witnesses = full[np.isin(cell_keys(full,self.voxel),cell_keys(targets,self.voxel))]
            self.active = Inspection(targets.copy(), witnesses.copy(), destination, pose[2]+plan.yaw, now+duration)
            n._event(f"re-observing {len(targets)} memory cells: slide {plan.distance:.2f} m, "
                     f"turn {math.degrees(plan.yaw):.0f} deg")

        action = self.active
        keys = cell_keys(action.targets, self.voxel)
        remaining_keys = np.isin(keys, cell_keys(candidates, self.voxel))
        if not np.all(remaining_keys) or now >= action.until:
            self.cancel("occupancy changed" if not np.all(remaining_keys) else "timeout", now)
            return True
        live = full[~np.isin(cell_keys(full,self.voxel),cell_keys(candidates,self.voxel))]
        live_local = np.vstack(((live-pose[:2]) @ axes(pose[2]), n.points))
        if np.any(np.all(abs(live_local) < half+n.margin, axis=1)):
            self.cancel("live observation in blocking footprint", now)
            return True
        local = (full-pose[:2]) @ axes(pose[2])
        # Retain the actual measured locations in our sweep even while the
        # collision monitor temporarily omits these same cells.
        targets = (np.vstack((action.targets,action.witnesses))-pose[:2]) @ axes(pose[2])
        points = np.vstack((n.points, local, targets))
        offset = (action.destination-pose[:2]) @ axes(pose[2])
        distance, yaw = float(np.linalg.norm(offset)), wrap(action.final_yaw-pose[2])
        cmd = Twist()
        if distance > .012:
            h = math.atan2(offset[1], offset[0])
            speed = min(n.speed, 2*distance)
            cmd.linear.x, cmd.linear.y = speed*math.cos(h), speed*math.sin(h)
            if n.steer_wheels:
                cmd = n._limited(cmd)
                if math.hypot(cmd.linear.x, cmd.linear.y) < .005:
                    self.cancel("slide not reachable", now)
                    return True
                h = math.atan2(cmd.linear.y, cmd.linear.x)
            if free_distance(points,h,*half,n.margin,distance) < distance-1.e-6:
                self.cancel("slide clearance changed", now)
                return True
        elif abs(yaw) > .035:
            if not turn_clear(points, yaw, half, n.margin):
                self.cancel("turn clearance changed", now)
                return True
            cmd.angular.z = math.copysign(min(self.turn_speed, 2*abs(yaw)), yaw)
            if n.steer_wheels:
                cmd = n._limited(cmd)
                if not cmd.angular.z:
                    self.cancel("turn not reachable", now)
                    return True
        else:
            if stamp != action.view_stamp:
                action.view_stamp = stamp
                action.views += 1
            if action.views >= 3:
                self.unresolved = (frozenset(keys), pose.copy())
                self.cancel("view inspected; remaining occupancy retained", now)
                return True
        cmd, reason = n._apply_floor_policy(cmd, now)
        if reason:
            self.cancel(reason, now)
            return True
        if cmd.linear.x or cmd.linear.y or cmd.angular.z:
            self._lease(action.targets)
            action.leased = True
        n._send(cmd, recovery=True)
        return True
