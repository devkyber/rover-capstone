"""D455 depth -> /depth/obstacles and /depth/floor point clouds for Nav2.

Subscribes
  <depth_topic>        sensor_msgs/Image       16UC1 millimetres (RealSense) or 32FC1 metres
  <info_topic>         sensor_msgs/CameraInfo  intrinsics (read from the camera, not configured)
Publishes
  /depth/obstacles     sensor_msgs/PointCloud2 base_link, low obstacles and drop edges
  /depth/floor         sensor_msgs/PointCloud2 base_link, seen floor (clears old marks)
  /rover/depth_view    std_msgs/String         sampled 3D points and obstacle overlays for Station
  /rover/depth_status  std_msgs/String         JSON, 1 Hz: rate, valid fraction, counts, age
  TF (static)          chassis_link -> camera_link, from config/depth.yaml

The RealSense driver publishes camera_link -> camera_depth_optical_frame; this
node owns where the camera sits on the chassis. Because the mount hangs off
chassis_link, a flip turns the camera over with the chassis (base_link stays
upright), so the same code works on both faces. While the estimator reports TRANSITION
or ON_SIDE, and for 1 s after it settles, frames are dropped (mid-flip the
camera looks at the floor or ceiling). The geometry is in
rover_autonomy.depth_filter.
"""
import base64
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener

from rover_interfaces.msg import FlipState

from .depth_filter import DepthConfig, Persistence, deproject, process, view_clear

PREVIEW_PERIOD_S = 0.25
PREVIEW_POINTS = 2400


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


class DepthObstacles(Node):
    def __init__(self):
        super().__init__("depth_obstacles")
        p = self.declare_parameter
        self.cfg = DepthConfig(**{k: type(v)(p(k, v).value) for k, v in DepthConfig().__dict__.items()})
        self.base_frame = p("base_frame", "base_link").value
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

        self.tf = Buffer(cache_time=Duration(seconds=5.0))
        self.listener = TransformListener(self.tf, self)
        self.info = None
        self.last = 0.0
        self.frames = 0
        self.stats = {}
        self.stamp = None
        self.error = ""
        self.pub_obs = self.create_publisher(point_cloud2.PointCloud2, "/depth/obstacles", 5)
        self.pub_floor = self.create_publisher(point_cloud2.PointCloud2, "/depth/floor", 5)
        self.pub_clear = self.create_publisher(point_cloud2.PointCloud2, "/depth/clear", 5)
        self.persist = Persistence(int(p("persist_frames", 3).value), int(p("persist_need", 2).value),
                                   self.cfg.voxel)
        self.pub_preview = self.create_publisher(String, "/rover/depth_view", qos_profile_sensor_data)
        self.preview_at = -math.inf
        self.pub_status = self.create_publisher(String, "/rover/depth_status", 5)
        self.flip_ok_since = time.monotonic()
        self.flip_state = None
        self.create_subscription(FlipState, "/rover/flip_state", self._on_flip, 10)
        self.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, depth_topic, self._on_depth, qos_profile_sensor_data)
        self.create_timer(1.0, self._status)
        self.get_logger().info(f"depth obstacles from {depth_topic}, camera {frame} on {parent} at {xyz}")

    def _on_flip(self, m):
        settled = m.state in (FlipState.UPRIGHT, FlipState.INVERTED)
        if not settled or m.state != self.flip_state:
            self.flip_ok_since = time.monotonic() if settled else math.inf
        self.flip_state = m.state

    def _on_info(self, msg):
        self.info = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_depth(self, msg):
        now = time.monotonic()
        if self.info is None or now - self.last < 0.8 * self.period:   # tolerate frame jitter
            return
        if now - self.flip_ok_since < 1.0:
            self.error = "flip in progress"
            return
        self.last = now
        try:
            # base_link -> optical is the flip rotation plus static mounts: it changes
            # only when the rover turns over, so the latest transform is the right one
            # (the estimator's stamp is always a little behind the image).
            t = self.tf.lookup_transform(self.base_frame, msg.header.frame_id, Time())
        except TransformException as e:
            self.error = f"tf: {e}"[:120]
            return
        if msg.encoding == "16UC1":
            depth = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width) * self.depth_scale
        elif msg.encoding == "32FC1":
            depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width).astype(float)
        else:
            self.error = f"unsupported encoding {msg.encoding}"
            return
        r = t.transform.rotation
        tr = t.transform.translation
        rotation = _rot((r.w, r.x, r.y, r.z))
        origin = np.array([tr.x, tr.y, tr.z])
        extra = {}
        obs, drops, floor, self.stats = process(depth, self.info, rotation, origin, self.cfg, extra)
        raw = len(obs)
        obs = self.persist.update(obs)
        clear = view_clear(extra["points_base"], origin, obs, self.cfg)
        self.stats.update(obstacles_raw=raw, obstacles=int(len(obs)), clear_bins=int(len(clear)))
        header = Header(stamp=msg.header.stamp, frame_id=self.base_frame)
        z = self.cfg.mark_height
        marks = np.concatenate([obs.reshape(-1, 2), drops.reshape(-1, 2)])
        self.pub_obs.publish(point_cloud2.create_cloud_xyz32(header, [(x, y, z) for x, y in marks]))
        self.pub_floor.publish(point_cloud2.create_cloud_xyz32(header, [(x, y, z) for x, y in floor]))
        self.pub_clear.publish(point_cloud2.create_cloud_xyz32(header, [(x, y, z) for x, y in clear]))
        if now - self.preview_at >= PREVIEW_PERIOD_S and self.pub_preview.get_subscription_count():
            self._publish_preview(depth, rotation, origin, obs, drops)
            self.preview_at = now
        self.frames += 1
        self.stamp = now
        self.error = ""

    def _publish_preview(self, depth, rotation, origin, obstacles, drops):
        rays, z = deproject(depth, *self.info, max(8, self.cfg.decimation))
        points = rays * z[:, None]
        valid = (z >= self.cfg.min_range) & (np.linalg.norm(points, axis=1) <= self.cfg.max_range)
        points = points[valid] @ rotation.T + origin
        points = points[::max(1, math.ceil(len(points) / PREVIEW_POINTS))]
        xyz = np.rint(points * 100).astype("<i2").tobytes()
        self.pub_preview.publish(String(data=json.dumps({
            "type": "depth_cloud", "xyz_cm": base64.b64encode(xyz).decode("ascii"),
            "points": len(points), "floor_z": -self.cfg.base_height,
            "obstacles": np.round(obstacles[::max(1, math.ceil(len(obstacles) / 300))], 2).tolist(),
            "drops": np.round(drops[::max(1, math.ceil(len(drops) / 150))], 2).tolist(),
        }, separators=(",", ":"))))

    def _status(self):
        age = None if self.stamp is None else round(time.monotonic() - self.stamp, 2)
        self.pub_status.publish(String(data=json.dumps(dict(
            self.stats, ok=self.error == "" and self.stamp is not None, rate_hz=self.frames,
            age_s=age, error=self.error))))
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
