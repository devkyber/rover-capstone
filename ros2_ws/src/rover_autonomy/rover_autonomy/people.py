"""D455 NanoDet people detector with capture-time LiDAR range confirmations."""
import math
import struct

import numpy as np

from .person_inference import Detector, INPUT_SIZE, MODEL_NAME

PERSON = 0
CONFIDENCE = .45
NMS_IOU = .60
CLASSES = 80
DISTANCE_BINS = np.arange(8, dtype=np.float32)
RGB_MEAN = np.array([103.53, 116.28, 123.675], np.float32)
RGB_STD = np.array([57.375, 57.12, 58.395], np.float32)
MIN_IMAGE_AGE_NS = 60_000_000
MAX_IMAGE_AGE_NS = 350_000_000
_STAMP_CDR = {b"\x00\x00": struct.Struct(">iI"), b"\x00\x01": struct.Struct("<iI")}


def image_stamp_ns(payload):
    """Image starts with Header.stamp, just after the ROS 2 CDR encapsulation."""
    codec = _STAMP_CDR.get(payload[:2])
    if codec is None or len(payload) < 4 + codec.size:
        return None
    seconds, nanos = codec.unpack_from(payload, 4)
    return seconds * 1_000_000_000 + nanos if nanos < 1_000_000_000 else None


def letterbox(img):
    """Match OpenCV Zoo's RGB NanoDet input and retain the pixel mapping."""
    import cv2

    h, w = img.shape[:2]
    nh = max(1, INPUT_SIZE * h // max(h, w))
    nw = max(1, INPUT_SIZE * w // max(h, w))
    py, px = (INPUT_SIZE - nh) // 2, (INPUT_SIZE - nw) // 2
    out = np.zeros((INPUT_SIZE, INPUT_SIZE, 3), np.uint8)
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA)
    out[py:py + nh, px:px + nw] = resized
    # OpenCV writes planar RGB directly, avoiding two full-size HWC float arrays.
    blob = cv2.dnn.blobFromImage(out, mean=tuple(map(float, RGB_MEAN)), swapRB=True)
    blob /= RGB_STD[None, :, None, None]
    return blob, (nw / w, nh / h), (px, py)


def nms(boxes, scores, iou):
    """Greedy non-maximum suppression; boxes (N, 4) x0 y0 x1 y1."""
    order = scores.argsort()[::-1]
    keep = []
    while len(order):
        i = order[0]
        keep.append(i)
        xx0 = np.maximum(boxes[i, 0], boxes[order[1:], 0])
        yy0 = np.maximum(boxes[i, 1], boxes[order[1:], 1])
        xx1 = np.minimum(boxes[i, 2], boxes[order[1:], 2])
        yy1 = np.minimum(boxes[i, 3], boxes[order[1:], 3])
        inter = np.clip(xx1 - xx0, 0, None) * np.clip(yy1 - yy0, 0, None)
        area = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
        ov = inter / (area[i] + area[order[1:]] - inter + 1e-9)
        order = order[1:][ov < iou]
    return keep


def nanodet_heads(outputs):
    """Pair class and distance tensors by grid size independently of backend order."""
    heads = {}
    for output in outputs:
        if output.ndim == 3 and output.shape[0] == 1:
            output = output[0]
        if output.ndim != 2 or output.shape in heads:
            raise ValueError(f"unexpected NanoDet output shape {output.shape}")
        heads[output.shape] = output
    levels = []
    for stride in (8, 16, 32, 64):
        grid = INPUT_SIZE // stride
        if stride == 64:
            # OpenCV Zoo's decoder accepts exports with three or four levels.
            if len(heads) == 6:
                break
            if ((grid + 1) ** 2, CLASSES) in heads:
                grid += 1
        count = grid ** 2
        levels.append((stride, grid, heads[(count, CLASSES)], heads[(count, 4 * len(DISTANCE_BINS))]))
    if len(heads) != 2 * len(levels):
        raise ValueError("unexpected number of NanoDet outputs")
    return levels


def decode_nanodet(outputs, shape, scale, pad, conf=CONFIDENCE):
    """Decode only anchors whose highest-scoring class is COCO person."""
    boxes = []
    scores = []
    for stride, grid, classes, distances in nanodet_heads(outputs):
        probability = classes[:, PERSON]
        confident = np.flatnonzero(np.isfinite(probability) & (probability >= conf))
        hits = confident[classes[confident].argmax(axis=1) == PERSON]
        if not len(hits):
            continue
        logits = distances[hits].reshape(-1, 4, len(DISTANCE_BINS))
        weights = np.exp(logits - logits.max(axis=-1, keepdims=True))
        offsets = (weights @ DISTANCE_BINS / weights.sum(axis=-1)) * stride
        centers = np.c_[hits % grid, hits // grid] * stride + (stride - 1) / 2
        corners = np.c_[centers - offsets[:, :2], centers + offsets[:, 2:]]
        corners = (corners - np.tile(pad, 2)) / np.tile(scale, 2)
        corners = np.clip(corners, 0, np.tile([shape[1] - 1, shape[0] - 1], 2))
        valid = np.isfinite(corners).all(axis=1) & (corners[:, 2:] > corners[:, :2]).all(axis=1)
        boxes.extend(corners[valid])
        scores.extend(probability[hits[valid]])
    if not boxes:
        return np.empty((0, 5))
    boxes, scores = np.asarray(boxes), np.asarray(scores)
    keep = nms(boxes, scores, NMS_IOU)
    return np.c_[boxes[keep], scores[keep]]


def detect_people(detector, image):
    blob, scale, pad = letterbox(image)
    return decode_nanodet(detector(blob), image.shape[:2], scale, pad)


def pixel_bearing(u, v, fx, fy, cx, cy, rotation):
    """Bearing (rad, base_link) of the colour-camera ray through pixel (u, v).

    rotation: 3x3 optical -> base_link (TF, includes the upside-down mount)."""
    ray = rotation @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    return math.atan2(ray[1], ray[0])


def range_in_sector(scan_xy, bearing, half_width, pct=20.0, max_range=8.0):
    """Range of the nearest-ish return within bearing +- half_width; None if empty."""
    if not len(scan_xy):
        return None
    a = np.arctan2(scan_xy[:, 1], scan_xy[:, 0])
    d = np.abs((a - bearing + math.pi) % (2 * math.pi) - math.pi)
    r = np.hypot(scan_xy[:, 0], scan_xy[:, 1])
    sel = r[(d <= half_width) & (r < max_range)]
    if not len(sel):
        return None
    return float(np.percentile(sel, pct))


def ring(x, y, radius, n=12):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.c_[x + radius * np.cos(a), y + radius * np.sin(a)]


def image_bgr(data, height, width, step, encoding, rotate_180):
    encoding = encoding.lower()
    if encoding not in ("rgb8", "bgr8", "rgba8", "bgra8"):
        return None
    channels = 4 if "a" in encoding else 3
    if len(data) != step * height or step < width * channels or min(width, height) <= 0:
        return None
    img = np.frombuffer(data, np.uint8).reshape(height, step)[:, :width * channels]
    img = img.reshape(height, width, channels)[:, :, :3]
    if encoding.startswith("rgb"):
        img = img[:, :, ::-1]
    return np.ascontiguousarray(img[::-1, ::-1] if rotate_180 else img)


def create_people_node(shared_tf=None):
    from collections import deque
    import json
    from pathlib import Path
    import time

    import tf2_ros
    from ament_index_python.packages import get_package_share_directory
    from rclpy.clock import ClockType
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from geometry_msgs.msg import Pose, PoseArray
    from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header, String
    from .moving_obstacles import transform_xy
    from rover_drive.sensor_qos import sensor_input_qos
    from rover_lidar.scan_geometry import laser_axes

    def quat_rot(q):
        x, y, z, w = q.x, q.y, q.z, q.w
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    class People(Node):
        def __init__(self):
            super().__init__("people")
            p = self.declare_parameter
            self.model = Path(get_package_share_directory("rover_autonomy")) / "models" / MODEL_NAME
            self.mark_radius = p("mark_radius", 0.30).value
            self.base = p("base_frame", "base_link").value
            self.odom = p("odom_frame", "odom").value
            self.max_inference_hz = p("max_inference_hz", 3.0).value
            if not math.isfinite(self.max_inference_hz) or self.max_inference_hz <= 0:
                raise ValueError("max_inference_hz must be positive and finite")
            self.det = None
            if self.model.is_file():
                try:
                    self.det = Detector(self.model, nanodet_heads)
                    self.get_logger().info(f"people: {self.model} on {self.det.backend}")
                    for failure in self.det.failures:
                        self.get_logger().warn(failure)
                except Exception as e:
                    self.get_logger().error(f"people: cannot load {self.model}: {e}")
            else:
                self.get_logger().error(f"people: missing {self.model}; export the ONNX before building rover_autonomy")
            self.tf = tf2_ros.Buffer() if shared_tf is None else shared_tf
            self.listener = tf2_ros.TransformListener(self.tf, self) if shared_tf is None else None
            self.info = None
            self.images, self.scans = deque(maxlen=4), deque(maxlen=4)
            self.last = 0.0
            self.last_image_ns = 0
            self.pub = self.create_publisher(String, "/people/detections", 10)
            self.pub_pts = self.create_publisher(PointCloud2, "/people/points", 10)
            self.confirmed = self.create_publisher(PoseArray, "/people/confirmed", 1)
            if self.det is None:
                return
            self.create_subscription(CameraInfo, "/camera/camera/color/camera_info",
                                     lambda m: setattr(self, "info", m), sensor_input_qos)
            self.create_subscription(LaserScan, "/scan_upright", self.scans.append, sensor_input_qos)
            image_qos = QoSProfile(depth=1, reliability=sensor_input_qos.reliability,
                                   durability=sensor_input_qos.durability)
            # A raw take avoids converting the pixel array on frames we won't infer on.
            self.create_subscription(Image, "/camera/camera/color/image_raw", self._on_image,
                                     image_qos, raw=True)
            self._image_timer = self.create_timer(.05, self._process_image)
            self._image_timer.cancel()

        def _on_image(self, payload):
            stamp = image_stamp_ns(payload)
            if stamp is None or stamp <= self.last_image_ns or any(t == stamp for t, _ in self.images):
                return
            self.images.append((stamp, payload))
            if self._image_timer.is_canceled():
                self._image_timer.reset()

        def _process_image(self):
            now = time.monotonic()
            clock = self.get_clock().now().nanoseconds
            self.images = deque(((t, data) for t, data in self.images
                                 if t > self.last_image_ns and clock - t <= MAX_IMAGE_AGE_NS), maxlen=4)
            if not self.images:
                self._image_timer.cancel()
                return
            if self.info is None or not self.scans:
                return
            if now - self.last < 1.0 / min(self.max_inference_hz, self.det.rate_hz):
                return
            # Allow capture-time TF and a nearby scan to arrive before inference.
            for stamp_ns, payload in reversed(self.images):
                if clock - stamp_ns >= MIN_IMAGE_AGE_NS:
                    break
            else:
                return
            stamp = Time(nanoseconds=stamp_ns, clock_type=ClockType.ROS_TIME)
            scan_stamp, scan = min(((Time.from_msg(s.header.stamp), s) for s in self.scans),
                                   key=lambda sample: abs((sample[0] - stamp).nanoseconds))
            if not scan_stamp.nanoseconds or abs((stamp - scan_stamp).nanoseconds) > 150_000_000:
                return
            try:
                t = self.tf.lookup_transform(self.base, self.info.header.frame_id, stamp).transform
                b = self.tf.lookup_transform(self.odom, self.base, stamp).transform
                laser = self.tf.lookup_transform(self.odom, scan.header.frame_id, scan_stamp).transform
            except tf2_ros.TransformException:
                return
            self.last, self.last_image_ns = now, stamp_ns
            m = deserialize_message(payload, Image)
            if (m.width, m.height, m.header.frame_id) != (self.info.width, self.info.height,
                                                         self.info.header.frame_id):
                return
            rotation = quat_rot(t.rotation)
            rotate = rotation[2, 1] > 0.
            img = image_bgr(m.data, m.height, m.width, m.step, m.encoding, rotate)
            if img is None:
                return
            t0 = time.monotonic()
            backend = self.det.backend
            boxes = detect_people(self.det, img)
            if self.det.backend != backend:
                self.get_logger().warn(f"people: switched from {backend} to {self.det.backend}")
            ms = (time.monotonic() - t0) * 1000
            k = self.info.k
            fx, fy, cx, cy = k[0], k[4], k[2], k[5]
            if fx <= 0 or fy <= 0:
                return
            width = m.width
            people, ring_pts = [], []
            confirmed = PoseArray(header=Header(stamp=m.header.stamp, frame_id=self.odom))
            if len(boxes):
                r = np.asarray(scan.ranges)
                ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max) & (r > 0.)
                a = scan.angle_min + np.flatnonzero(ok) * scan.angle_increment
                xy = np.c_[r[ok] * np.cos(a), r[ok] * np.sin(a)]
                world = transform_xy(xy, (laser.translation.x, laser.translation.y, laser_axes(laser.rotation)[0]))
                base_xy = (b.translation.x, b.translation.y)
                base_yaw = laser_axes(b.rotation)[0]
                camera_xy = np.array([t.translation.x, t.translation.y])
                scan_xy = transform_xy(world - base_xy, (0., 0., -base_yaw)) - camera_xy
            for x0, _, x1, _, sc in boxes:
                u = (x0 + x1) / 2
                if rotate:   # back to the raw image the intrinsics and TF describe
                    u, x0, x1 = width - 1 - u, width - 1 - x1, width - 1 - x0
                bearing = pixel_bearing(u, cy, fx, fy, cx, cy, rotation)
                half = abs(math.remainder(pixel_bearing(x1, cy, fx, fy, cx, cy, rotation) -
                                          pixel_bearing(x0, cy, fx, fy, cx, cy, rotation), math.tau)) / 2
                r = range_in_sector(scan_xy, bearing, max(half, math.radians(2)))
                if r is None:
                    continue
                x, y = camera_xy + r * np.array([math.cos(bearing), math.sin(bearing)])
                people.append({"x": round(x, 2), "y": round(y, 2), "conf": round(float(sc), 2)})
                ring_pts.append(ring(x, y, self.mark_radius))
                world_x, world_y = transform_xy(np.array([[x, y]]), (*base_xy, base_yaw))[0]
                pose = Pose()
                pose.position.x, pose.position.y, pose.orientation.w = float(world_x), float(world_y), 1.
                confirmed.poses.append(pose)
            self.pub.publish(String(data=json.dumps({"people": people, "backend": self.det.backend,
                                                     "ms": round(ms, 1)})))
            hdr = Header(stamp=m.header.stamp, frame_id=self.base)
            pts = np.vstack(ring_pts) if ring_pts else np.zeros((0, 2))
            xyz = np.c_[pts, np.full(len(pts), 0.3)].astype(np.float32)
            self.pub_pts.publish(point_cloud2.create_cloud_xyz32(hdr, xyz.tolist()))
            if confirmed.poses:
                self.confirmed.publish(confirmed)

        def destroy_node(self):
            if self.det is not None:
                self.det.close()
            return super().destroy_node()

    return People()


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    node = create_people_node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
