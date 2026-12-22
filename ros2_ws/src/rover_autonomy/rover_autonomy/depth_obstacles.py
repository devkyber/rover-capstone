"""D455 depth -> obstacle, drop edge and floor point clouds for Nav2.

Subscribes
  <depth_topic>        sensor_msgs/Image       16UC1 millimetres (RealSense) or 32FC1 metres
  <info_topic>         sensor_msgs/CameraInfo  intrinsics (read from the camera, not configured)
  /odometry/local      nav_msgs/Odometry       bias-corrected angular twist for retention uncertainty
Publishes
  /depth/obstacles     sensor_msgs/PointCloud2 base_link, current confirmed obstacles and drop edges
  /depth/low_marks     sensor_msgs/PointCloud2 base_link, below-scan static obstacles and drop edges
  /depth/guard         sensor_msgs/PointCloud2 base_link, current and remembered near-field hazards
  /depth/collision     sensor_msgs/PointCloud2 base_link, measured XY for the Humble collision monitor
  /depth/objects       sensor_msgs/PointCloud2 odom, retained occupancy snapshot for Nav2
  /depth/drop_lips     sensor_msgs/PointCloud2 odom, retained drop-only snapshot for wheel clearance
  /depth/floor         sensor_msgs/PointCloud2 base_link, diagnostic measured floor
  /depth/clear         sensor_msgs/PointCloud2 base_link, contiguous observed floor rays
  /depth/floor_support nav_msgs/OccupancyGrid  base_link, current native ground evidence
  /rover/depth_view    std_msgs/String         sampled 3D points and obstacle overlays for Station
  /rover/depth_status  std_msgs/String         JSON, 1 Hz: rate, valid fraction, counts, age
  TF (static)          chassis_link -> camera_link, from config/depth.yaml

The RealSense driver publishes camera_link -> camera_depth_optical_frame; this
node owns where the camera sits on the chassis. Because the mount hangs off
chassis_link, a flip turns the camera over with the chassis (base_link stays
upright). Each image is evaluated at its capture pose. Positive geometry
is registered in odometry across camera motion on either face.
"""
from array import array
from collections import deque
from dataclasses import dataclass
import base64
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField

from std_msgs.msg import Header, String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from rover_drive.sensor_qos import sensor_input_qos

from .depth_filter import DepthConfig
from .depth_pipeline import DepthPipeline, ReobservationLease
from .native_depth import native_depth

PREVIEW_PERIOD_S = 0.25
PREVIEW_POINTS = 2400
CAPTURE_MAX_AGE_S = 0.35
LIVE_PUBLISH_MAX_AGE_S = 0.50
XYZ_FIELDS = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(("x", "y", "z"))]


def xy_cloud(header, xy, height):
    """Pack the synthetic-height costmap cloud without constructing per-point tuples."""
    xyz = np.empty((len(xy), 3), dtype="<f4")
    xyz[:, :2], xyz[:, 2] = xy, height
    return PointCloud2(header=header, height=1, width=len(xy), fields=XYZ_FIELDS,
                       is_bigendian=False, point_step=12, row_step=12*len(xy),
                       data=array("B", xyz.tobytes()), is_dense=True)


def _quat_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2),
                              math.sin(p / 2), math.cos(y / 2), math.sin(y / 2))
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def _rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


@dataclass
class _Capture:
    image: Image
    intr: tuple
    depth: np.ndarray
    scale: float
    received_at: float


def transform_arrays(tf):
    q, t = tf.rotation, tf.translation
    return _rot((q.w, q.x, q.y, q.z)), np.array([t.x, t.y, t.z])


class DepthObstacles(Node):
    def __init__(self, shared_tf=None):
        super().__init__("depth_obstacles")
        p = self.declare_parameter
        self.cfg = DepthConfig(**{k: type(v)(p(k, v).value) for k, v in DepthConfig().__dict__.items()})
        self.base_frame = p("base_frame", "base_link").value
        self.laser_frame = p("laser_frame", "laser").value
        self.period = 1.0 / float(p("process_hz", 10.0).value)
        depth_topic = p("depth_topic", "/camera/camera/depth/image_rect_raw").value
        info_topic = p("info_topic", "/camera/camera/depth/camera_info").value
        self.depth_scale = float(p("depth_scale", 0.001).value)      # m per 16-bit count
        parent = p("parent_frame", "chassis_link").value
        frame = p("frame_id", "camera_link").value
        xyz = [float(v) for v in p("mount_xyz", [0.21, 0.0, 0.0]).value]
        rpy = [math.radians(float(v)) for v in p("mount_rpy_deg", [0.0, 0.0, 0.0]).value]

        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = parent, frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
        q = _quat_rpy(*rpy)
        tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = q
        self.static = StaticTransformBroadcaster(self)
        self.static.sendTransform(tf)

        self.tf = Buffer(cache_time=Duration(seconds=5.0)) if shared_tf is None else shared_tf
        self.listener = TransformListener(self.tf, self) if shared_tf is None else None
        self.pub_patch = self.create_publisher(OccupancyGrid, '/depth/floor_support', 1)
        self.odom_frame = p("retention_frame", "odom").value
        footprint_half = tuple(p("hold_footprint_half", [0.0, 0.0]).value)
        self.pipeline = DepthPipeline(self.cfg, int(p("obstacle_confirm_frames", 3).value),
                                      footprint_half=footprint_half if all(footprint_half) else None,
                                      depth_backend="auto",
                                      on_backend_fallback=self.get_logger().warning)
        self.memory = self.pipeline.memory
        self.create_subscription(Odometry, "/odometry/local", self._on_odometry, sensor_input_qos)
        self.pub_guard = self.create_publisher(PointCloud2, "/depth/guard", 5)
        self.guard_stamp_ns = 0
        self.pub_collision = self.create_publisher(PointCloud2, "/depth/collision", 1)
        self.pub_candidates = self.create_publisher(PointCloud2, "/depth/reobserve_candidates", 1)
        self.reobserve = ReobservationLease()
        self.create_subscription(PointCloud2, "/depth/reobserve_request", self._on_reobserve, 1)
        self.pub_sample = self.create_publisher(Image, "/rover/depth_sample/image", qos_profile_sensor_data)
        self.pub_sample_info = self.create_publisher(CameraInfo, "/rover/depth_sample/camera_info", qos_profile_sensor_data)
        self.sample_at = -math.inf
        self.create_subscription(LaserScan, "/scan_upright", self._on_scan, sensor_input_qos)
        self.retention_queue = deque(maxlen=4)
        self.snapshot_time = -math.inf
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_objects = self.create_publisher(PointCloud2, "/depth/objects", durable)
        self.pub_drop_lips = self.create_publisher(PointCloud2, "/depth/drop_lips", durable)
        self.drop_lips = np.empty((0, 2))
        self.pub_drop_lips.publish(xy_cloud(Header(frame_id=self.odom_frame, stamp=self.get_clock().now().to_msg()),
                                            self.drop_lips, 0.0))
        self.create_timer(0.05, self._update_memory)
        self.last_image_ns = 0
        self.next_frame = 0.0
        self.frames = 0
        self.stats = {}
        self.stamp = None
        self.error = ""
        self.pub_obs = self.create_publisher(PointCloud2, "/depth/obstacles", 5)
        self.pub_low_marks = self.create_publisher(PointCloud2, "/depth/low_marks", 5)
        # Graded terrain cost: crossable but stepped, sloped or rough ground.
        self.pub_caution = self.create_publisher(PointCloud2, "/depth/terrain_caution", qos_profile_sensor_data)
        self.pub_floor = self.create_publisher(PointCloud2, "/depth/floor", 5)
        self.pub_clear = self.create_publisher(PointCloud2, "/depth/clear", 5)
        self.pub_preview = self.create_publisher(String, "/rover/depth_view", qos_profile_sensor_data)
        self.preview_at = -math.inf
        self.pub_status = self.create_publisher(String, "/rover/depth_status", 5)
        self.inputs = [Subscriber(self, Image, depth_topic, qos_profile=sensor_input_qos),
                       Subscriber(self, CameraInfo, info_topic, qos_profile=sensor_input_qos)]
        if p("require_rgbd_pair", False).value:
            # A depth-only frameset can send a filtered image to the native topic
            # in the wrapper fallback. An exact aligned CameraInfo stamp certifies
            # that the depth+RGB branch ran, without copying a second depth image.
            self.inputs.append(Subscriber(self, CameraInfo, "/camera/camera/aligned_depth_to_color/camera_info",
                                          qos_profile=sensor_input_qos))
        self.sync = TimeSynchronizer(self.inputs, queue_size=4)
        self.sync.registerCallback(self._on_depth)
        self.create_timer(1.0, self._status)
        affinity = sorted(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else None
        self.get_logger().info(f"depth obstacles from {depth_topic}, camera {frame} on {parent} at {xyz}, "
                               f"backend {self.pipeline.backend.name}, CPU affinity {affinity}, "
                               f"OpenBLAS threads {os.getenv('OPENBLAS_NUM_THREADS', 'unset')}, "
                               f"OMP threads {os.getenv('OMP_NUM_THREADS', 'unset')}")

    def _on_odometry(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) != (self.odom_frame, self.base_frame):
            return
        q, omega = msg.pose.pose.orientation, msg.twist.twist.angular
        stamp = Time.from_msg(msg.header.stamp).nanoseconds*1.e-9
        yaw = self.memory.twist_yaw
        yaw.add(stamp, yaw.rate((q.w, q.x, q.y, q.z), omega.y, omega.z))

    def _on_depth(self, msg, info, _aligned_info=None):
        now = time.monotonic()
        if now < self.next_frame:
            return
        self.next_frame = max(self.next_frame + self.period, now + 0.2*self.period)
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp_ns)*1e-9
        if not stamp_ns or not (-0.05 <= age < CAPTURE_MAX_AGE_S):
            self.error = "stale camera capture"
            self.pipeline.reset_confirmation()
            return
        if stamp_ns <= self.last_image_ns:
            self.error = "duplicate or out-of-order capture"
            return
        if stamp_ns - self.last_image_ns > CAPTURE_MAX_AGE_S * 1e9:
            self.pipeline.reset_confirmation()
        self.last_image_ns = stamp_ns
        intr = (info.k[0], info.k[4], info.k[2], info.k[5])
        if ((msg.width, msg.height, msg.header.frame_id) != (info.width, info.height, info.header.frame_id)
                or not all(map(math.isfinite, intr)) or min(intr[:2]) <= 0):
            self.error = "depth calibration mismatch"
            self.retention_queue.clear()
            self.pipeline.reset_confirmation()
            return
        try:
            depth, scale = native_depth(msg.data, msg.width, msg.height, msg.step,
                                        msg.encoding, msg.is_bigendian, self.depth_scale)
        except (TypeError, ValueError) as exc:
            self.error = str(exc)
            self.retention_queue.clear()
            self.pipeline.reset_confirmation()
            return
        if len(self.retention_queue) == self.retention_queue.maxlen:
            # Evicting the oldest observation breaks consecutive capture evidence.
            self.pipeline.reset_confirmation()
        self.retention_queue.append(_Capture(msg, intr, depth, scale, now))
        self._update_memory()
        if now-self.sample_at >= .5 and self.pub_sample.get_subscription_count():
            self._publish_sample(depth, intr, msg)
            self.sample_at = now

    def _process_capture(self, capture, camera_tf, odom_tf):
        start = time.monotonic()
        cpu_start = time.thread_time()
        tf_R, tf_t = transform_arrays(camera_tf)
        base_R, base_t = transform_arrays(odom_tf)
        msg = capture.image
        stamp = Time.from_msg(msg.header.stamp)
        stamp_s = stamp.nanoseconds * 1e-9
        capture_age_ms = (self.get_clock().now().nanoseconds-stamp.nanoseconds) * 1.e-6
        def laser_pose():
            try:
                laser_tf = self.tf.lookup_transform(self.base_frame, self.laser_frame, stamp).transform
            except TransformException:
                return None
            return transform_arrays(laser_tf)

        result = self.pipeline.update(stamp_s, capture.depth, capture.scale, capture.intr,
                                      tf_R, tf_t, base_R, base_t, laser_pose=laser_pose)
        pipeline_ms = (time.monotonic() - start)*1000
        pipeline_cpu_ms = (time.thread_time()-cpu_start)*1000
        self.stats = result.stats
        self.stats.update(pipeline_ms=round(pipeline_ms, 2), pipeline_cpu_ms=round(pipeline_cpu_ms, 2),
                          capture_age_ms=round(capture_age_ms, 2),
                          capture_queue_ms=round((start-capture.received_at)*1000, 2),
                          depth_backend=self.pipeline.backend.name)
        header = Header(stamp=msg.header.stamp, frame_id=self.base_frame)
        odom_header = Header(stamp=msg.header.stamp, frame_id=self.odom_frame)
        z = self.cfg.mark_height
        guard_keys = result.extra["guard_odom_keys"]
        candidates = self.memory.reobserve_candidates(guard_keys, stamp_s)
        exclusions = self.reobserve.exclusions(self.get_clock().now().nanoseconds*1.e-9, self.memory, candidates)
        def active(points, keys):
            if not exclusions:
                return points
            return points[[tuple(k) not in exclusions for k in keys]]

        collision = xy_cloud(header, active(result.collision, result.extra["collision_odom_keys"]), z)
        publish_age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) * 1e-9
        self.stats["capture_age_at_publish_ms"] = round(publish_age * 1000, 2)
        if not -.05 <= publish_age < LIVE_PUBLISH_MAX_AGE_S:
            self.stats.update(callback_ms=round((time.monotonic()-start)*1000, 2),
                              callback_cpu_ms=round((time.thread_time()-cpu_start)*1000, 2))
            self.error = "capture expired before live publish"
            return
        # Coordinates and candidate keys belong to the same exposure. Send the
        # safety products before costmaps and previews, even for an empty cloud.
        self.pub_collision.publish(collision)
        self._publish_floor_patch(header, result.patch)
        self._publish_guard(header, active(result.guard, guard_keys))
        centres = (np.asarray(list(candidates)).reshape(-1, 2) + .5) * self.cfg.voxel
        self.pub_candidates.publish(xy_cloud(odom_header, centres, 0.))
        current = np.concatenate((result.obstacles, result.drops))
        self.pub_obs.publish(xy_cloud(header, current, z))
        self.pub_low_marks.publish(xy_cloud(header, result.low_marks, z))
        if base_R is not None:
            caution = self.pipeline.elevation.caution(self.cfg)
            self.stats["terrain_caution_cells"] = len(caution)
            self.pub_caution.publish(xy_cloud(odom_header, caution, 0.))
        if self.pub_floor.get_subscription_count():
            self.pub_floor.publish(xy_cloud(header, result.floor, z))
        self.pub_clear.publish(xy_cloud(header, result.extra["clear"], z))
        if start-self.preview_at >= PREVIEW_PERIOD_S and self.pub_preview.get_subscription_count():
            self._publish_preview(result.extra["points_base"], result.obstacles, result.drops)
            self.preview_at = start
        self.stats.update(callback_ms=round((time.monotonic()-start)*1000, 2),
                          callback_cpu_ms=round((time.thread_time()-cpu_start)*1000, 2))
        self.frames += 1
        self.stamp = stamp
        self.error = ""

    def _publish_guard(self, header, points):
        stamp_ns = Time.from_msg(header.stamp).nanoseconds
        if stamp_ns > self.guard_stamp_ns:
            self.pub_guard.publish(xy_cloud(header, points, self.cfg.mark_height))
            self.guard_stamp_ns = stamp_ns

    def _refresh_retained_guard(self, now):
        # A queued camera frame still belongs to its own pose. Use the latest
        # odom TF to project retained marks, without advancing past that frame
        # in the registration history or giving the old image a fresh stamp.
        refresh_ns = min(self.period, CAPTURE_MAX_AGE_S/2) * 1e9
        if now.nanoseconds - self.guard_stamp_ns < refresh_ns:
            return
        try:
            pose = self.tf.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException:
            return
        stamp_ns = Time.from_msg(pose.header.stamp).nanoseconds
        if (not 0 <= now.nanoseconds - stamp_ns < CAPTURE_MAX_AGE_S/2 * 1e9
                or stamp_ns - self.guard_stamp_ns < refresh_ns):
            return
        rotation, translation = transform_arrays(pose.transform)
        # A gap in native evidence cannot authorize a reobservation exception.
        points = self.memory.guard(np.empty((0, 2)), rotation, translation)
        self._publish_guard(Header(stamp=pose.header.stamp, frame_id=self.base_frame), points)

    def _on_reobserve(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds*1.e-9
        now = self.get_clock().now().nanoseconds*1.e-9
        if msg.header.frame_id != self.odom_frame or not (-.05 <= now-stamp < self.reobserve.duration):
            return
        # These are our own odom voxel centres echoed by the maneuver planner.
        # Reject malformed packets and off-centre coordinates without rounding
        # an unrelated point into a nearby obstacle's key.
        fields = [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
        if (fields != [(f.name, f.offset, f.datatype, f.count) for f in XYZ_FIELDS]
                or msg.is_bigendian or msg.height != 1 or msg.point_step != 12
                or msg.row_step != 12*msg.width or len(msg.data) != msg.row_step):
            return
        xy = np.frombuffer(msg.data, "<f4").reshape(-1,3)[:, :2]
        if not np.isfinite(xy).all():
            return
        keys = np.floor(xy/self.cfg.voxel).astype(np.int64)
        if np.allclose((keys+.5)*self.cfg.voxel, xy, atol=1.e-4, rtol=0):
            self.reobserve.request(stamp, set(map(tuple, keys)))

    def _publish_floor_patch(self, header, floor_patch):
        grid, x0, y0, resolution = floor_patch
        patch = OccupancyGrid(header=header)
        patch.info.resolution = resolution
        patch.info.height, patch.info.width = grid.shape
        patch.info.origin.position.x, patch.info.origin.position.y = x0, y0
        patch.info.origin.orientation.w = 1.0
        patch.data = grid.ravel().tolist()
        self.pub_patch.publish(patch)

    def _on_scan(self, scan):
        stamp = Time.from_msg(scan.header.stamp)
        age = (self.get_clock().now().nanoseconds-stamp.nanoseconds)*1e-9
        if not stamp.nanoseconds or not -.05 <= age < .35 or not scan.header.frame_id:
            return
        try:
            pose = self.tf.lookup_transform(self.odom_frame, scan.header.frame_id, stamp).transform
        except TransformException:
            return
        self.memory.clear_scan(stamp.nanoseconds*1e-9, np.asarray(scan.ranges), scan.angle_min,
                               scan.angle_increment, scan.range_min, scan.range_max, *transform_arrays(pose))

    def _update_memory(self):
        # Look up both transforms at exposure time. Waiting briefly for the
        # estimator preserves the IMU tilt and the odom position of this view.
        updated_geometry = False
        while self.retention_queue:
            capture = self.retention_queue[0]
            header = capture.image.header
            stamp = Time.from_msg(header.stamp)
            age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) * 1e-9
            if not -.05 <= age < CAPTURE_MAX_AGE_S:
                self.retention_queue.popleft()
                self.pipeline.reset_confirmation()
                self.error = "capture expired waiting for transform"
                continue
            try:
                camera_tf = self.tf.lookup_transform(self.base_frame, header.frame_id, stamp).transform
                odom_tf = self.tf.lookup_transform(self.odom_frame, self.base_frame, stamp).transform
            except TransformException:
                self.error = "awaiting capture-time transform"
                break
            self._process_capture(capture, camera_tf, odom_tf)
            self.retention_queue.popleft()
            updated_geometry = True
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        self.memory.expire(now_s)
        # Past the camera freshness window no earlier exposure can be accepted.
        # Track odometry through blackouts without running ahead of queued TF.
        delayed = now-Duration(seconds=CAPTURE_MAX_AGE_S)
        if (not self.retention_queue and self.memory.pose_xy is not None
                and delayed.nanoseconds*1.e-9 > self.memory.pose_stamp):
            try:
                pose = self.tf.lookup_transform(self.odom_frame, self.base_frame, delayed).transform
                self.memory.advance_without_camera(delayed.nanoseconds*1.e-9, *transform_arrays(pose))
                updated_geometry = True
            except TransformException:
                pass
        # Refresh before the last capture ages out at the velocity selector.
        # No floor, vacancy or new collision-monitor measurements come from TF.
        if self.memory.pose_xy is not None and now_s-self.memory.last_stamp >= CAPTURE_MAX_AGE_S/2:
            self._refresh_retained_guard(now)
        # A removal should not wait behind the addition batching interval. A
        # recent sensor capture can wake this path before the 20 Hz timer.
        if self.memory.dirty and (self.memory.withdrawn or now_s-self.snapshot_time >= 0.20):
            header = Header(frame_id=self.odom_frame, stamp=now.to_msg())
            self.pub_objects.publish(xy_cloud(header, self.memory.snapshot(), 0.0))
            self.snapshot_time = now_s
            self.memory.dirty = False
            self.memory.withdrawn = False
        # Drop geometry changes during a capture or when odometry advances.
        if updated_geometry:
            lips = self.memory.drop_snapshot()
            if not np.array_equal(lips, self.drop_lips):
                header = Header(frame_id=self.odom_frame, stamp=now.to_msg())
                self.pub_drop_lips.publish(xy_cloud(header, lips, 0.0))
                self.drop_lips = lips

    def _publish_preview(self, points, obstacles, drops):
        points = points[::max(1, math.ceil(len(points) / PREVIEW_POINTS))]
        xyz = np.rint(points * 100).astype("<i2").tobytes()
        self.pub_preview.publish(String(data=json.dumps({
            "type": "depth_cloud", "xyz_cm": base64.b64encode(xyz).decode("ascii"),
            "points": len(points), "floor_z": -self.cfg.base_height,
            "obstacles": np.round(obstacles[::max(1, math.ceil(len(obstacles) / 300))], 2).tolist(),
            "drops": np.round(drops[::max(1, math.ceil(len(drops) / 150))], 2).tolist(),
        }, separators=(",", ":"))))

    def _publish_sample(self, depth, intrinsics, source):
        """A bounded depth stream for MCAP replay, with matched intrinsics."""
        stride = max(self.cfg.decimation, math.ceil(source.width / 160),
                     math.ceil(source.height / 120))
        pixels = np.ascontiguousarray(depth[::stride, ::stride])
        frame = Image()
        frame.header, frame.encoding, frame.is_bigendian = source.header, source.encoding, source.is_bigendian
        frame.height, frame.width = pixels.shape
        frame.step = pixels.strides[0]
        frame.data = pixels.tobytes()
        fx, fy, cx, cy = (v / stride for v in intrinsics)
        info = CameraInfo()
        info.header, info.height, info.width = frame.header, frame.height, frame.width
        info.k = [fx, 0., cx, 0., fy, cy, 0., 0., 1.]
        info.p = [fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        self.pub_sample_info.publish(info)
        self.pub_sample.publish(frame)

    def _status(self):
        age = None if self.stamp is None else (self.get_clock().now().nanoseconds - self.stamp.nanoseconds) * 1e-9
        self.pub_status.publish(String(data=json.dumps(dict(
            self.stats, ok=self.error == "" and age is not None and -.05 <= age < LIVE_PUBLISH_MAX_AGE_S,
            rate_hz=self.frames, age_s=None if age is None else round(age, 2), error=self.error))))
        self.frames = 0


def main():
    rclpy.init()
    node = DepthObstacles()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
