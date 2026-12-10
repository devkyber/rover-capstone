"""People detection: D455 colour + LiDAR range -> people positions in base_link.

The costmap sees a person as two leg-sized LiDAR blobs, the same as a chair,
and inflates them the same: the rover passes a walking person at 0.45 m and
cannot know they will move. This node finds people in the colour image with
a YOLO detector (COCO class 0, an exported ONNX model, e.g. YOLOv8n at
320x320) and gives each one a position, so the autonomy can keep a larger
distance (`/people/points` as a costmap source with its own inflation).

Range comes from the LiDAR, not the depth image: colour and depth are not
aligned on the rover, and a low D455 sees legs and the floor around them
poorly, while the D800 sees legs at 0.15-12 m. For a box with centre column
u:

    bearing = atan2 of the colour ray (u, image centre row) turned into base_link
    range   = the 20th percentile of /scan_upright within the box's angular width
              (the nearest leg, not the wall behind the gap between them)

    /people/detections  std_msgs/String  {"people": [{"x", "y", "conf"}], "backend", "ms"}
    /people/points      PointCloud2      a ring of points (radius `mark_radius`)
                                         around each person, base_link

Inference backend, the first that loads: onnxruntime (TensorRT, CUDA, then
CPU providers), else OpenCV DNN. No model file -> the node logs once and
stays idle; it never stops the rover. Detections are an aid, not a safety
function: the LiDAR costmap and collision monitor stay in charge.
"""
import math

import numpy as np

PERSON = 0


def letterbox(img, size):
    """Resize keeping aspect into size x size; returns (CHW float32 0..1, scale, pad_x, pad_y)."""
    import cv2
    h, w = img.shape[:2]
    s = min(size / h, size / w)
    nh, nw = int(round(h * s)), int(round(w * s))
    out = np.full((size, size, 3), 114, np.uint8)
    py, px = (size - nh) // 2, (size - nw) // 2
    out[py:py + nh, px:px + nw] = cv2.resize(img, (nw, nh))
    return out[:, :, ::-1].transpose(2, 0, 1).astype(np.float32)[None] / 255.0, s, px, py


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


def decode_yolo(out, conf=0.4, iou=0.5, scale=1.0, pad=(0, 0)):
    """YOLOv8 output (1, 4 + classes, N) -> person boxes (x0, y0, x1, y1, score) in image pixels."""
    o = np.asarray(out)[0]
    if o.shape[0] > o.shape[1]:
        o = o.T
    cx, cy, w, h = o[:4]
    score = o[4 + PERSON]
    k = score > conf
    if not k.any():
        return np.zeros((0, 5))
    b = np.c_[cx[k] - w[k] / 2, cy[k] - h[k] / 2, cx[k] + w[k] / 2, cy[k] + h[k] / 2]
    b = (b - np.array([pad[0], pad[1], pad[0], pad[1]])) / scale
    s = score[k]
    keep = nms(b, s, iou)
    return np.c_[b[keep], s[keep]]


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


class Detector:
    """onnxruntime (TensorRT/CUDA/CPU) or OpenCV DNN, whichever loads."""

    def __init__(self, path, size):
        self.size, self.backend = size, None
        try:
            import onnxruntime as ort
            prov = [p for p in ("TensorrtExecutionProvider", "CUDAExecutionProvider",
                                "CPUExecutionProvider") if p in ort.get_available_providers()]
            self.sess = ort.InferenceSession(path, providers=prov)
            self.name = self.sess.get_inputs()[0].name
            self.backend = "onnxruntime:" + self.sess.get_providers()[0]
            return
        except Exception:
            pass
        import cv2
        self.net = cv2.dnn.readNetFromONNX(path)
        self.backend = "opencv"

    def __call__(self, blob):
        if self.backend.startswith("onnxruntime"):
            return self.sess.run(None, {self.name: blob})[0]
        self.net.setInput(blob)
        return self.net.forward()


def main():
    import json
    import os
    import time

    import rclpy
    import tf2_ros
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header, String

    def quat_rot(q):
        x, y, z, w = q.x, q.y, q.z, q.w
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    class People(Node):
        def __init__(self):
            super().__init__("people")
            p = self.declare_parameter
            self.model = os.path.expanduser(p("model", "~/rover-capstone/models/yolov8n_320.onnx").value)
            self.size = p("input_size", 320).value
            self.conf = p("confidence", 0.45).value
            self.rate = p("rate_hz", 5.0).value
            self.mark_radius = p("mark_radius", 0.30).value
            self.base = p("base_frame", "base_link").value
            self.flip = p("rotate_180", True).value      # the D455 is mounted upside down
            self.det = None
            if os.path.exists(self.model):
                try:
                    self.det = Detector(self.model, self.size)
                    self.get_logger().info(f"people: {self.model} on {self.det.backend}")
                except Exception as e:
                    self.get_logger().error(f"people: cannot load {self.model}: {e}")
            else:
                self.get_logger().warn(f"people: no model at {self.model}; idle")
            self.tf = tf2_ros.Buffer()
            tf2_ros.TransformListener(self.tf, self)
            self.info = None
            self.scan_xy = np.zeros((0, 2))
            self.last = 0.0
            self.create_subscription(CameraInfo, "/camera/camera/color/camera_info",
                                     lambda m: setattr(self, "info", m), 1)
            self.create_subscription(LaserScan, "/scan_upright", self._on_scan, qos_profile_sensor_data)
            self.create_subscription(Image, "/camera/camera/color/image_raw", self._on_image,
                                     qos_profile_sensor_data)
            self.pub = self.create_publisher(String, "/people/detections", 10)
            self.pub_pts = self.create_publisher(PointCloud2, "/people/points", 10)

        def _on_scan(self, m):
            try:
                t = self.tf.lookup_transform(self.base, m.header.frame_id, rclpy.time.Time())
            except Exception:
                return
            r = np.asarray(m.ranges, float)
            a = m.angle_min + np.arange(len(r)) * m.angle_increment
            ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
            pts = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())]
            R = quat_rot(t.transform.rotation)
            tr = t.transform.translation
            self.scan_xy = (pts @ R.T + [tr.x, tr.y, tr.z])[:, :2]

        def _on_image(self, m):
            now = time.monotonic()
            if self.det is None or self.info is None or now - self.last < 1.0 / self.rate:
                return
            self.last = now
            try:
                t = self.tf.lookup_transform(self.base, m.header.frame_id, rclpy.time.Time())
            except Exception:
                return
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
            if m.encoding.lower().startswith("rgb"):
                img = img[:, :, ::-1]
            if self.flip:
                img = img[::-1, ::-1]
            t0 = time.monotonic()
            blob, s, px, py = letterbox(np.ascontiguousarray(img), self.size)
            boxes = decode_yolo(self.det(blob), self.conf, 0.5, s, (px, py))
            ms = (time.monotonic() - t0) * 1000
            k = self.info.k
            fx, fy, cx, cy = k[0], k[4], k[2], k[5]
            R = quat_rot(t.transform.rotation)
            W, H = m.width, m.height
            people, ring_pts = [], []
            for x0, y0, x1, y1, sc in boxes:
                u = (x0 + x1) / 2
                if self.flip:   # back to the raw image the intrinsics and TF describe
                    u, x0, x1 = W - 1 - u, W - 1 - x1, W - 1 - x0
                b = pixel_bearing(u, cy, fx, fy, cx, cy, R)
                half = abs(pixel_bearing(x1, cy, fx, fy, cx, cy, R) -
                           pixel_bearing(x0, cy, fx, fy, cx, cy, R)) / 2
                r = range_in_sector(self.scan_xy, b, max(half, math.radians(2)))
                if r is None:
                    continue
                x, y = r * math.cos(b), r * math.sin(b)
                people.append({"x": round(x, 2), "y": round(y, 2), "conf": round(float(sc), 2)})
                ring_pts.append(ring(x, y, self.mark_radius))
            self.pub.publish(String(data=json.dumps({"people": people, "backend": self.det.backend,
                                                     "ms": round(ms, 1)})))
            hdr = Header(stamp=m.header.stamp, frame_id=self.base)
            pts = np.vstack(ring_pts) if ring_pts else np.zeros((0, 2))
            xyz = np.c_[pts, np.full(len(pts), 0.3)].astype(np.float32)
            self.pub_pts.publish(point_cloud2.create_cloud_xyz32(hdr, xyz.tolist()))

    rclpy.init()
    node = People()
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
