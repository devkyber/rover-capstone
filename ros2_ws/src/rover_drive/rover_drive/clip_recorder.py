"""Event clips: the camera data around the moments that matter, not all of it.

The run bag (run_recorder) keeps every small topic all the time but no raw
camera data: recording D455 depth for a whole evening filled 45 GB on
2026-12-09. This node keeps the last `pre_s` seconds of depth (and colour)
in memory, thinned to `rate_hz`, and writes them, plus `post_s` seconds
after, as an MCAP clip when something worth learning from happens:

    teleop     the operator took over while a mission was running
               (an intervention: what the autonomy did is the label)
    estop      E-STOP pressed
    escape     the unstick behaviour fired (rover_autonomy/escape.py)
    failed     the mission entered FAILED
    manual     /rover/clip/command {"reason": "..."} (Station or CLI)

    <run folder>/clips/<HHMMSS>_<reason>/   MCAP, zstd; plus the small topics
                                            of the same window are in the run bag

At most one clip per `min_gap_s`. Memory: depth 640x480x2 = 0.6 MB a frame,
30 s at 5 Hz = 92 MB; colour 640x480x3 at 2 Hz adds 55 MB. Messages are kept
serialized, so writing a clip costs no conversion.
Status/events: /rover/clip_event (String JSON).
"""
import collections
import datetime
import json
import os
import threading
import time

import rclpy
import rosbag2_py
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from .sensor_qos import sensor_input_qos
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist

STREAMS = {   # topic: (type name, class, rate key)
    "/camera/camera/depth/image_rect_raw": ("sensor_msgs/msg/Image", Image, "depth_hz"),
    "/camera/camera/color/image_raw": ("sensor_msgs/msg/Image", Image, "color_hz"),
    # Keep these small messages at source rate: native depth needs the exact
    # aligned CameraInfo stamp to certify that RGB was present in its frameset.
    "/camera/camera/depth/camera_info": ("sensor_msgs/msg/CameraInfo", CameraInfo, None),
    "/camera/camera/color/camera_info": ("sensor_msgs/msg/CameraInfo", CameraInfo, None),
    "/camera/camera/aligned_depth_to_color/camera_info": ("sensor_msgs/msg/CameraInfo", CameraInfo, None),
}


class ClipRecorder(Node):
    def __init__(self):
        super().__init__("clip_recorder")
        p = self.declare_parameter
        self.pre_s = p("pre_s", 30.0).value
        self.post_s = p("post_s", 10.0).value
        self.min_gap_s = p("min_gap_s", 60.0).value
        self.rates = {"depth_hz": p("depth_hz", 5.0).value, "color_hz": p("color_hz", 2.0).value}
        self.root = os.path.expanduser(p("video_root", "~/rover-capstone/logs/clips").value)
        self.buf = collections.deque()           # (t, topic, serialized bytes)
        self.last_kept = {}
        self.lock = threading.Lock()
        self.session = None
        self.mission_active = False
        self.last_mission_state = None
        self.last_clip = -1e9
        self.pending = None                      # (reason, trigger time)
        for topic, (_, cls, key) in STREAMS.items():
            self.create_subscription(cls, topic, lambda m, t=topic, k=key: self._on_raw(t, k, m),
                                     sensor_input_qos, raw=True)
        self.create_subscription(Twist, "/cmd_vel/teleop", self._on_teleop, 10)
        self.create_subscription(Bool, "/rover/estop", self._on_estop, 10)
        self.create_subscription(String, "/rover/escape_event", self._on_escape, 10)
        self.create_subscription(String, "/rover/mission_status", self._on_mission, 10)
        self.create_subscription(String, "/rover/recorder/status", self._on_run, 10)
        self.create_subscription(String, "/rover/clip/command", self._on_command, 10)
        self.pub = self.create_publisher(String, "/rover/clip_event", 10)
        self.create_timer(0.5, self._tick)

    # ── buffer ───────────────────────────────────────────────────────
    def _on_raw(self, topic, key, data):
        now = time.monotonic()
        if key is not None and now - self.last_kept.get(topic, 0.0) < 1.0 / self.rates[key] - 0.01:
            return
        self.last_kept[topic] = now
        with self.lock:
            self.buf.append((time.time_ns(), topic, data))
            horizon = time.time_ns() - int((self.pre_s + self.post_s + 5) * 1e9)
            while self.buf and self.buf[0][0] < horizon:
                self.buf.popleft()

    # ── triggers ─────────────────────────────────────────────────────
    def _on_escape(self, m):
        if not m.data.startswith("autonomy held:"):
            self.trigger("escape")

    def _on_teleop(self, m):
        moving = abs(m.linear.x) + abs(m.linear.y) + abs(m.angular.z) > 1e-3
        if moving and self.mission_active:
            self.trigger("teleop")

    def _on_estop(self, m):
        if m.data:
            self.trigger("estop")

    def _on_mission(self, m):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        if not isinstance(s, dict) or not isinstance(s.get("state"), str):
            return
        state = s["state"]
        self.mission_active = state in ("GOTO", "EXPLORE", "PATROL", "RETURN")
        # A temporary hold such as "turn blocked" must leave the clip
        # window available for an actual failure, including "no route".
        if state == "FAILED" and self.last_mission_state != state:
            self.trigger("failed")
        self.last_mission_state = state

    def _on_run(self, m):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        self.session = s.get("session_dir") if s.get("active") else None

    def _on_command(self, m):
        try:
            reason = json.loads(m.data).get("reason", "manual")
        except (ValueError, AttributeError):
            reason = "manual"
        self.trigger(str(reason)[:24] or "manual", force=True)

    def trigger(self, reason, force=False):
        now = time.monotonic()
        if self.pending or (not force and now - self.last_clip < self.min_gap_s):
            return
        self.pending = (reason, time.time_ns(), now)
        self._event({"event": "triggered", "reason": reason})

    def _event(self, d):
        self.get_logger().info(json.dumps(d))
        self.pub.publish(String(data=json.dumps(d)))

    # ── writing ──────────────────────────────────────────────────────
    def _tick(self):
        if not self.pending or time.monotonic() - self.pending[2] < self.post_s:
            return
        reason, t_ns, _ = self.pending
        self.pending, self.last_clip = None, time.monotonic()
        lo, hi = t_ns - int(self.pre_s * 1e9), t_ns + int(self.post_s * 1e9)
        with self.lock:
            msgs = [m for m in self.buf if lo <= m[0] <= hi]
        if not msgs:
            self._event({"event": "empty", "reason": reason})
            return
        base = os.path.join(self.session, "clips") if self.session else self.root
        stamp = datetime.datetime.fromtimestamp(t_ns / 1e9).strftime("%H%M%S")
        path = os.path.join(base, f"{stamp}_{reason}")
        threading.Thread(target=self._write, args=(path, msgs, reason), daemon=True).start()

    def _write(self, path, msgs, reason):
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            w = rosbag2_py.SequentialWriter()
            w.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap", storage_preset_profile="zstd_fast"),
                   rosbag2_py.ConverterOptions("", ""))
            for topic, (tname, _, _) in STREAMS.items():
                w.create_topic(rosbag2_py.TopicMetadata(name=topic, type=tname, serialization_format="cdr"))
            for t, topic, data in msgs:
                w.write(topic, data, t)
            del w
            self._event({"event": "saved", "reason": reason, "path": path, "messages": len(msgs)})
        except Exception as e:                    # disk full, rosbag2 errors: report, keep running
            self._event({"event": "error", "reason": reason, "error": str(e)})


def main():
    rclpy.init()
    node = ClipRecorder()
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
