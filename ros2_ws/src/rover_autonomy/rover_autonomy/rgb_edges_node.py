"""Bounded, optional colour evidence for the current native depth frame."""
from collections import deque

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformException

from .rgb_edges import corroborated_cells


class RgbEdges:
    def __init__(self, node, tf, publish_late):
        self.tf = tf
        self.publish_late = publish_late
        self.images = deque(maxlen=2)
        self.infos = deque(maxlen=2)
        self.pending = None
        self.enabled = node.declare_parameter("rgb_confirmation", True).value
        if self.enabled:
            node.create_subscription(Image, "/camera/camera/color/image_raw",
                                     lambda m: self._receive(self.images, m), qos_profile_sensor_data)
            node.create_subscription(CameraInfo, "/camera/camera/color/camera_info",
                                     lambda m: self._receive(self.infos, m), qos_profile_sensor_data)

    def _receive(self, queue, msg):
        queue.append(msg)
        if self.pending is not None and self.pending[0].stamp == msg.header.stamp:
            self._match(late=True)

    def confirm(self, depth_msg, points_base, rotation, origin, voxel):
        self.pending = None
        if not self.enabled or not len(points_base):
            return np.empty((0, 2))
        stride = max(1, (len(points_base) + 4095) // 4096)
        self.pending = depth_msg.header, points_base[::stride].copy(), rotation, origin, voxel
        return self._match(late=False)

    def _match(self, late):
        header, base, rotation, origin, voxel = self.pending
        stamp = header.stamp
        image = next((m for m in reversed(self.images) if m.header.stamp == stamp), None)
        info = next((m for m in reversed(self.infos) if m.header.stamp == stamp), None)
        empty = np.empty((0, 2))
        if image is None or info is None:
            return empty
        self.pending = None
        if (image.header.frame_id != info.header.frame_id or image.encoding not in ("rgb8", "bgr8")
                or info.distortion_model != "plumb_bob"
                or len(info.d) != 5 or image.width != info.width or image.height != info.height
                or image.step < image.width * 3 or len(image.data) < image.height * image.step
                or info.k[0] <= 0 or info.k[4] <= 0):
            return empty
        try:
            # This transform is internal to the rigid D455. Reuse the exact
            # depth-to-base transform used to classify this frame.
            tf = self.tf.lookup_transform(image.header.frame_id, header.frame_id,
                                          Time()).transform
        except TransformException:
            return empty
        rgb = np.ndarray((image.height, image.width, 3), dtype=np.uint8,
                         buffer=image.data, strides=(image.step, 3, 1))
        p = (base - origin) @ rotation
        q = tf.rotation
        xyz = np.array([q.x, q.y, q.z])
        cross = 2 * np.cross(xyz, p)
        tr = tf.translation
        color = p + q.w * cross + np.cross(xyz, cross) + (tr.x, tr.y, tr.z)
        cells = corroborated_cells(base, color, rgb, info.k, info.d, voxel)
        if late and len(cells):
            self.publish_late(stamp, cells)
        return cells
