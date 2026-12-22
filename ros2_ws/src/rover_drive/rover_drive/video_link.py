"""Station video: D455 colour image -> H.264 on ws://<jetson>:8001/video.

The camera topic is subscribed while a Station watches or RECORD runs.
Recording alone uses half the configured frame rate. Stats for the
Station's CAMERA health chip go out on /rover/video_status (JSON, 1 Hz):
{"fps", "mbps", "viewers", "error", "recording": {...}}.

RECORD on the Station (/rover/video/command {"action": "start"|"stop"})
saves the same H.264 to video_<time>.mp4 in the current run folder
(run_recorder), or logs/video/ when no run is recording. Encoding keeps
running while a recording is on, with or without viewers.
"""
import datetime
import os
import time
import json
import socketserver
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.serialization import deserialize_message
from .sensor_qos import sensor_input_qos
from sensor_msgs.msg import Image
from std_msgs.msg import String

from . import camera_stream, websocket


class VideoLink(Node):
    def __init__(self):
        super().__init__("video_link")
        p = self.declare_parameter
        self.port = p("video_port", 8001).value
        self.topic = p("camera_topic", "/camera/camera/color/image_raw").value
        self.video = camera_stream.H264Stream(
            p("video_width", 1280).value, p("video_height", 800).value,
            p("video_fps", 30).value, p("video_kbps", 4000).value,
            on_event=lambda text: self.get_logger().info(text),
            rotate_180=p("video_rotate_180", False).value)
        self._sub = None
        self._next_record_frame = 0.0
        self._demand_lock = threading.Lock()
        self._demand_changed = self.create_guard_condition(self._subscription)
        self.pub_status = self.create_publisher(String, "/rover/video_status", 10)
        self.video_root = os.path.expanduser(p("video_root", "~/rover-capstone/logs/video").value)
        self._session = None
        self._file = None            # last VideoFile, kept to report "saved"
        self._rec_status = "idle"
        self._rec_error = ""
        self.create_subscription(String, "/rover/recorder/status", self._on_run, 10)
        self.create_subscription(String, "/rover/video/command", self._on_command, 10)
        self.create_timer(1.0, self._status)

        link = self

        class Handler(socketserver.BaseRequestHandler):
            def handle(self):
                link._handle(self.request)

        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True

        self._server = Server(("0.0.0.0", self.port), Handler)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.get_logger().info(f"video on port {self.port}")

    def _subscription(self):
        want = camera_stream.available() and self.video.watching()
        if want and self._sub is None:
            qos = QoSProfile(depth=1, reliability=sensor_input_qos.reliability,
                             durability=sensor_input_qos.durability)
            self._sub = self.create_subscription(Image, self.topic, self._on_image, qos, raw=True)
        elif not want and self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None
            self._next_record_frame = 0.0

    def _notify_demand(self):
        with self._demand_lock:
            if self._demand_changed is not None:
                self._demand_changed.trigger()

    def _on_image(self, payload):
        with self.video._lock:
            viewed = bool(self.video._viewers)
            recording = self.video.recording is not None
        if not viewed and not recording:
            return
        now = time.monotonic()
        # Use the stream's existing admission deadline before copying pixels
        # into a typed Image. Its push() still validates the frame and rate.
        if now < self.video._next_due - .010:
            return
        if viewed:
            self._next_record_frame = 0.0
        elif now < self._next_record_frame - .010:
            return
        else:
            period = 2.0 / self.video.fps
            self._next_record_frame = max(self._next_record_frame + period, now + period - .010)
        m = deserialize_message(payload, Image)
        self.video.push(m.width, m.height, m.encoding, m.data)

    # ── recording ────────────────────────────────────────────────────
    def _on_run(self, m):
        try:
            run = json.loads(m.data)
        except ValueError:
            return
        self._session = run.get("session_dir") if run.get("active") else None

    def _on_command(self, m):
        try:
            action = json.loads(m.data).get("action")
        except (ValueError, AttributeError):
            return
        if action == "start" and self.video.recording is None:
            folder = self._session or self.video_root
            try:
                os.makedirs(folder, exist_ok=True)
                path = os.path.join(folder, datetime.datetime.now().strftime("video_%H%M%S.mp4"))
                self._file = camera_stream.VideoFile(path)
            except Exception as e:          # GStreamer errors are not one class
                self._rec_status, self._rec_error = "error", f"cannot start video file: {e}"
                return
            self._rec_status, self._rec_error = "recording", ""
            self._next_record_frame = 0.0
            with self.video._lock:
                self.video.recording = self._file
            self._notify_demand()
            self.get_logger().info(f"video recording to {self._file.path}")
        elif action == "stop" and self.video.recording is not None:
            f = self.video.recording
            with self.video._lock:
                self.video.recording = None
            self._notify_demand()
            self._rec_status = "saving"

            def finish():
                f.close()
                self._rec_status = "error" if f.error else "saved"
                self._rec_error = f.error
                self.get_logger().info(f"video saved: {f.path} ({f.size()} bytes)")
            threading.Thread(target=finish, daemon=True).start()

    def _recording_state(self):
        f = self._file
        state = {"available": camera_stream.available(), "status": self._rec_status,
                 "requested": self.video.recording is not None, "error": self._rec_error or None,
                 "gaps": 0, "dropped": 0, "segments": 1 if f else 0}
        if f is not None:
            state.update(directory=os.path.dirname(f.path), file=os.path.basename(f.path),
                         synced_bytes=f.size(), skipped=f.skipped, close_complete=f.close_complete,
                         elapsed_s=round(time.monotonic() - f.started, 1))
            if self._rec_status == "recording" and f.size() == 0:
                state["status"] = "waiting"
        return state

    def _status(self):
        st = self.video.stats() or {"fps": 0.0, "mbps": 0.0}
        with self.video._lock:
            st["viewers"] = len(self.video._viewers)
        st["error"] = self.video.error
        st["recording"] = self._recording_state()
        self.pub_status.publish(String(data=json.dumps(st)))

    def _handle(self, sock):
        try:
            ws = websocket.accept(sock)
        except OSError:
            return
        if ws is None or ws.path != "/video":
            if ws is not None:
                ws.close()
            return
        viewer = camera_stream.Viewer(ws)
        self.video.add(viewer)
        self._notify_demand()

        def drain():                       # notice the page closing the socket
            try:
                while ws.recv() is not None:
                    pass
            except (OSError, ValueError):
                pass
            viewer.close()

        ws.sock.settimeout(None)
        threading.Thread(target=drain, daemon=True).start()
        try:
            viewer.run()
        except (OSError, ValueError):
            pass
        finally:
            viewer.close()
            self.video.remove(viewer)
            self._notify_demand()
            ws.close()

    def destroy_node(self):
        with self._demand_lock:
            self._demand_changed = None
        if self.video.recording is not None:   # finish the MP4 before exiting
            f = self.video.recording
            self.video.recording = None
            f.close()
        self._server.shutdown()
        super().destroy_node()


def main():
    rclpy.init()
    node = VideoLink()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():         # a SIGINT mid-spin can surface as RCLError
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
