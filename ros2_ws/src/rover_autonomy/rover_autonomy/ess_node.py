"""Optional D455 IR -> Light ESS -> geometric obstacle marks. Native D4 owns floor support."""
from array import array
from collections import OrderedDict, deque

import numpy as np
import rclpy
from message_filters import Subscriber, TimeSynchronizer
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Header
from stereo_msgs.msg import DisparityImage
from tf2_ros import Buffer, TransformException, TransformListener

from .depth_filter import DepthConfig, _thin, process
from .depth_obstacles import transform_arrays, xy_cloud
from .depth_pipeline import ConsecutiveSurfaces
from .elevation import RollingElevation
from .ess_stereo import HEIGHT, WIDTH, calibration, metric_depth, prepare_ir
from .native_depth import native_depth


def fresh(now_ns, stamp_ns):
    return stamp_ns > 0 and -50_000_000 <= now_ns - stamp_ns < 350_000_000


def rectified_info(header, projection):
    info = CameraInfo(header=header, width=WIDTH, height=HEIGHT, distortion_model="plumb_bob")
    info.d = [0.0] * 5
    info.r = np.eye(3).ravel()
    info.k = projection[:, :3].ravel()
    info.p = projection.ravel()
    return info


def read_pair(left, right, li, ri):
    if (not left.header.frame_id or not right.header.frame_id or left.header.frame_id == right.header.frame_id
            or li.header.frame_id != left.header.frame_id
            or ri.header.frame_id not in (left.header.frame_id, right.header.frame_id)):
        raise ValueError("IR CameraInfo frame mismatch")
    for msg, info in ((left, li), (right, ri)):
        if (msg.header.stamp != left.header.stamp or info.header.stamp != left.header.stamp
                or (msg.width, msg.height) != (left.width, left.height)
                or (info.width, info.height) != (msg.width, msg.height)
                or msg.encoding not in ("mono8", "8UC1") or msg.step < msg.width
                or len(msg.data) < msg.step * msg.height or not np.allclose(info.r, np.eye(3).ravel())):
            raise ValueError("Expected synchronized factory-rectified Y8 images and calibration")
    pair = calibration(left.width, left.height, li.p, ri.p)
    prepared = []
    for image, projection in ((left, pair.left), (right, pair.right)):
        mono = np.ndarray((image.height, image.width), dtype=np.uint8, buffer=image.data, strides=(image.step, 1))
        rgb = prepare_ir(mono, pair.crop)
        prepared.append((Image(header=image.header, width=WIDTH, height=HEIGHT, step=3*WIDTH,
                               encoding="rgb8", data=array("B", rgb.tobytes())),
                         rectified_info(image.header, projection)))
    return pair, prepared


class EssStereo(Node):
    def __init__(self):
        import cv2
        cv2.setNumThreads(1)  # Avoid a second CPU worker pool alongside inference and D4 geometry.
        super().__init__("ess_stereo")
        p = self.declare_parameter
        self.cfg = DepthConfig(**{k: type(v)(p(k, v).value) for k, v in DepthConfig().__dict__.items()})
        self.cfg.mark_drops = False
        self.base = p("base_frame", "base_link").value
        self.odom = p("retention_frame", "odom").value
        frames = int(p("obstacle_confirm_frames", 3).value)
        self.surfaces = ConsecutiveSurfaces(frames, self.cfg.voxel)
        self.elevation = RollingElevation(confirm_frames=frames)  # private to estimates
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.last_pair = self.last_result = 0
        self.pending = OrderedDict()
        self.captures = deque(maxlen=3)
        self.create_timer(.05, self._drain)
        self.inputs = []
        for kind, suffix in ((Image, "image_rect_raw"), (CameraInfo, "camera_info")):
            for camera in ("infra1", "infra2"):
                self.inputs.append(Subscriber(self, kind, f"/camera/camera/{camera}/{suffix}",
                                              qos_profile=qos_profile_sensor_data))
        self.sync = TimeSynchronizer(self.inputs, queue_size=4)
        self.sync.registerCallback(self._pair)
        # The release-3.2 NITROS subscribers request reliable delivery.
        self.ir = [(self.create_publisher(Image, f"/depth/ess/{side}/image_rect", 2),
                    self.create_publisher(CameraInfo, f"/depth/ess/{side}/camera_info", 2))
                   for side in ("left", "right")]
        self.create_subscription(DisparityImage, "/depth/ess/disparity", self._disparity, qos_profile_sensor_data)
        self.depth = self.create_publisher(Image, "/depth/ess/image_rect", qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, "/depth/ess/camera_info", qos_profile_sensor_data)
        self.marks = self.create_publisher(PointCloud2, "/depth/ess/obstacles", 2)

    def _pair(self, left, right, li, ri):
        ns = Time.from_msg(left.header.stamp).nanoseconds
        # Bound the two RGB uploads on an overloaded Orin. 15 Hz source -> 7.5 Hz ESS.
        if not fresh(self.get_clock().now().nanoseconds, ns) or ns - self.last_pair < 120_000_000:
            return
        try:
            pair, images = read_pair(left, right, li, ri)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5)
            return
        self.last_pair = ns
        self.pending[ns] = (pair, images[0][1])
        if len(self.pending) > 4:
            self.pending.popitem(last=False)
        for (image_pub, info_pub), (image, info) in zip(self.ir, images):
            info_pub.publish(info)
            image_pub.publish(image)

    def _disparity(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        ns = stamp.nanoseconds
        cached = self.pending.pop(ns, None)
        if cached is None or ns <= self.last_result or not fresh(self.get_clock().now().nanoseconds, ns):
            return
        pair, info = cached
        image = msg.image
        if (msg.header.frame_id != info.header.frame_id or image.header.stamp != msg.header.stamp
                or image.header.frame_id not in ("", msg.header.frame_id) or image.encoding != "32FC1"):
            return
        try:
            pixels, _ = native_depth(image.data, image.width, image.height, image.step, image.encoding,
                                     image.is_bigendian, 1.0)
            win = msg.valid_window
            metres = metric_depth(pixels, pair, msg.f, msg.t, msg.min_disparity, msg.max_disparity,
                                  (win.x_offset, win.y_offset, win.width, win.height))
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5)
            return
        self.last_result = ns
        self.info.publish(info)
        if self.depth.get_subscription_count():
            self.depth.publish(Image(header=info.header, width=WIDTH, height=HEIGHT, encoding="32FC1",
                                     step=WIDTH*4, data=array("B", metres.astype("<f4", copy=False).tobytes())))
        intr = (info.k[0], info.k[4], info.k[2], info.k[5])
        if len(self.captures) == self.captures.maxlen:
            self.surfaces.reset()
        self.captures.append((info.header, metres, intr))
        self._drain()

    def _drain(self):
        # The estimator may publish capture-time odometry after disparity arrives.
        # Resolve both transforms in capture order within the same freshness bound.
        now = self.get_clock().now().nanoseconds
        while self.captures:
            header, metres, intr = self.captures[0]
            stamp = Time.from_msg(header.stamp)
            if not fresh(now, stamp.nanoseconds):
                self.surfaces.reset()
                self.captures.popleft()
                continue
            try:
                camera = self.tf.lookup_transform(self.base, header.frame_id, stamp).transform
                chassis = self.tf.lookup_transform(self.odom, self.base, stamp).transform
            except TransformException:
                break
            self.captures.popleft()
            rotation, origin = transform_arrays(camera)
            base_pose = transform_arrays(chassis)
            stamp_s = stamp.nanoseconds*1.e-9
            evidence = {}
            process(metres, intr, rotation, origin, self.cfg, evidence, odom_pose=base_pose,
                    elevation=self.elevation, stamp_s=stamp_s)
            witnesses = self.surfaces.update(stamp_s, evidence["obstacle_points_base"], *base_pose)
            marks = _thin(witnesses[:, :2], self.cfg.voxel)
            self.marks.publish(xy_cloud(Header(frame_id=self.base, stamp=header.stamp), marks, self.cfg.mark_height))


def main():
    rclpy.init()
    node = EssStereo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
