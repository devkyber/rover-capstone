"""Station video: D455 colour image -> H.264 on ws://<jetson>:8001/video.

A process of its own, separate from station_link on port 8000: decoding a
1280x800 RGB image 30 times a second and encoding it in software uses a
whole CPU core, and in the same Python process it would delay drive
commands and telemetry.

The camera topic is subscribed only while a Station watches. Stats for the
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
from rclpy.qos import qos_profile_sensor_data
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
        self.pub_status = self.create_publisher(String, "/rover/video_status", 10)
        self.video_root = os.path.expanduser(p("video_root", "~/rover-capstone/logs/video").value)
        self._session = None
        self._file = None            # last VideoFile, kept to report "saved"
        self._rec_status = "idle"
        self._rec_error = ""
        self.create_subscription(String, "/rover/recorder/status", self._on_run, 10)
        self.create_subscription(String, "/rover/video/command", self._on_command, 10)
        self.create_timer(0.5, self._subscription)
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
        want = self.video.watching()
        if want and self._sub is None:
            self._sub = self.create_subscription(Image, self.topic, self._on_image, qos_profile_sensor_data)
        elif not want and self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None

    def _on_image(self, m):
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
            with self.video._lock:
                self.video.recording = self._file
            self.get_logger().info(f"video recording to {self._file.path}")
        elif action == "stop" and self.video.recording is not None:
            f = self.video.recording
            with self.video._lock:
                self.video.recording = None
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
            ws.close()

    def destroy_node(self):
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
