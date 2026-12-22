"""Per-run logs on the Jetson SSD: one folder per run, a ROS bag inside.

    ~/rover-capstone/logs/runs/<YYYYMMDD-HHMMSS>_<name>/
        bag/            rosbag2, MCAP storage (ros2 bag info bag/)
        recorder.log    ros2 bag's own output
        run.json        name, start/stop time, the config files in force
        config/         copies of rover.yaml, estimation.yaml, lidar.yaml
        video_*.mp4     camera recordings made during this run (video_link)

A run starts when the runtime starts ("boot") and on every Station NEW RUN;
NEW RUN closes the previous run first. STOP LOG closes the current run and
records nothing until the next NEW RUN.

Recorded: IMU, magnetometer, wheel states, odometry, TF, LiDAR scan, drive
commands, flip state, autonomy topics (map, plan, mission, the depth layer's
obstacle clouds) and every status topic, in MCAP with zstd chunk compression.
Raw D455 depth (640x480 16-bit 30 Hz, ~1 GB per minute) only in a depth run:
a run whose name contains "depth" (Station NEW RUN "floor_depth") or a
command with "depth": true. Keep those to a minute or two of the scene that
matters: on 2026-12-09 recording depth all evening filled 45 GB. Not the raw
colour images; the colour camera is kept by RECORD as H.264 video.

Commands: /rover/recorder/command, JSON {"action": "new_run"|"stop", "name"}.
Status: /rover/recorder/status, JSON at 1 Hz in the shape the Station's
recording badge reads (status, active, session_dir, run_id, bytes, error).
"""
import datetime
import json
import os
import re
import shutil
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

TOPICS = [
    "/imu/mpu/data_raw", "/imu/mpu/mag", "/imu/mpu/status",
    "/rover/wheel_states", "/rover/drive_status", "/rover/estimation_status",
    "/rover/flip_state", "/rover/battery", "/rover/lidar_status", "/rover/video_status",
    "/odometry/local", "/tf", "/tf_static", "/scan",
    "/local_costmap/published_footprint", "/cmd_vel_nav", "/cmd_vel_smoothed", "/cmd_vel/autonomy_selected",
    "/cmd_vel/teleop", "/cmd_vel/nav", "/cmd_vel/escape", "/rover/escape_event", "/rover/clip_event",
    "/rover/estop", "/rover/manual_inverted",
    "/scout/status", "/scout/result", "/scout/raw",  # never replay input or keepalive
    # autonomy (rover_autonomy) and simulation truth (rover_sim), when running
    "/map", "/plan", "/rover/decision", "/rover/mission_status", "/rover/mission/command",
    "/sim/ground_truth", "/sim/status", "/sim/world", "/sim/flip", "/rover/depth_status",
    "/depth/obstacles", "/depth/floor",          # depth layer output (small clouds)
    # D455 calibration: small, and needed to replay a depth run.
    "/camera/camera/depth/camera_info", "/camera/camera/color/camera_info",
    "/camera/camera/extrinsics/depth_to_color",
]
# Depth runs only (640x480 16-bit, 30 Hz, about 18 MB/s).
DEPTH_TOPICS = ["/camera/camera/depth/image_rect_raw"]
CONFIGS = [("rover_drive", "rover.yaml"), ("rover_estimation", "estimation.yaml"),
           ("rover_lidar", "lidar.yaml"), ("rover_autonomy", "nav2.yaml"),
           ("rover_autonomy", "slam.yaml"), ("rover_autonomy", "depth.yaml"), ("rover_sim", "sim.yaml")]


def safe_name(name):
    name = re.sub(r"[^A-Za-z0-9._-]+", "_", (name or "").strip())[:40].strip("_")
    return name or "run"


def dir_bytes(path):
    total = 0
    for root, _, files in os.walk(path):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return total


class RunRecorder(Node):
    def __init__(self):
        super().__init__("run_recorder")
        p = self.declare_parameter
        self.root = os.path.expanduser(p("log_root", "~/rover-capstone/logs/runs").value)
        self.start_on_boot = p("start_on_boot", True).value
        self.proc = None
        self.session = None
        self.topics = TOPICS
        self.run_id = None
        self.started = None
        self.status = "closed"
        self.error = ""
        self.pub = self.create_publisher(String, "/rover/recorder/status", 10)
        self.create_subscription(String, "/rover/recorder/command", self._on_command, 10)
        self.create_timer(1.0, self._tick)
        if self.start_on_boot:
            self._start("boot")

    # ── runs ─────────────────────────────────────────────────────────
    def _start(self, name, depth=False):
        self._stop()
        depth = bool(depth) or "depth" in (name or "").lower()
        self.topics = TOPICS + (DEPTH_TOPICS if depth else [])
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        self.run_id = f"{stamp}_{safe_name(name)}"
        self.session = os.path.join(self.root, self.run_id)
        try:
            os.makedirs(os.path.join(self.session, "config"), exist_ok=True)
            for pkg, fname in CONFIGS:
                try:
                    src = os.path.join(get_package_share_directory(pkg), "config", fname)
                    shutil.copy(os.path.realpath(src), os.path.join(self.session, "config", fname))
                except (OSError, LookupError):
                    pass
            self.started = time.time()
            self._write_meta(name)
            # zstd_fast: MCAP chunk compression, about a third of the size for scans
            # and IMU at little CPU; depth images compress less (~2x).
            cmd = ["ros2", "bag", "record", "-s", "mcap", "--storage-preset-profile", "zstd_fast",
                   "-o", os.path.join(self.session, "bag"),
                   "--max-cache-size", "8388608"] + self.topics
            # Own process group, so stopping it never signals this node.
            self._log = open(os.path.join(self.session, "recorder.log"), "w")
            self.proc = subprocess.Popen(cmd, stdout=self._log, stderr=subprocess.STDOUT,
                                         start_new_session=True)
            self.status, self.error = "starting", ""
            self.get_logger().info(f"run {self.run_id}: recording to {self.session}")
        except OSError as e:
            self.status, self.error, self.proc = "error", f"cannot start recording: {e}", None
            self.get_logger().error(self.error)

    def _stop(self):
        if self.proc is None:
            return
        self.status = "closing"
        self._publish()
        try:
            os.killpg(self.proc.pid, signal.SIGINT)   # rosbag2 closes the file cleanly on SIGINT
            self.proc.wait(timeout=10)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.error = "recorder did not close in 10 s; bag may be incomplete"
        self.proc = None
        self._log.close()
        self._write_meta(None, stopped=time.time())
        self.status = "closed"
        self.get_logger().info(f"run {self.run_id}: closed")

    def _write_meta(self, name, stopped=None):
        path = os.path.join(self.session, "run.json")
        meta = {}
        if os.path.exists(path):
            try:
                with open(path) as f:
                    meta = json.load(f)
            except (OSError, ValueError):
                meta = {}
        if name is not None:
            meta.update(run_id=self.run_id, name=name, started=self.started,
                        started_iso=datetime.datetime.fromtimestamp(self.started).isoformat(timespec="seconds"),
                        topics=self.topics)
        if stopped is not None:
            meta.update(stopped=stopped, duration_s=round(stopped - (self.started or stopped), 1))
        with open(path, "w") as f:
            json.dump(meta, f, indent=2)

    # ── interface ────────────────────────────────────────────────────
    def _on_command(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        if cmd.get("action") == "new_run":
            self._start(cmd.get("name") or "run", cmd.get("depth", False))
        elif cmd.get("action") == "stop":
            self._stop()

    def _tick(self):
        if self.proc is not None and self.proc.poll() is not None:
            self._log.close()
            try:
                with open(os.path.join(self.session, "recorder.log")) as f:
                    err = f.read().strip().splitlines()
            except OSError:
                err = []
            self.error = "recorder exited: " + (err[-1] if err else f"code {self.proc.returncode}")
            self.get_logger().error(self.error)
            self.proc = None
            self.status = "error"
        elif self.proc is not None:
            self.status = "recording" if dir_bytes(os.path.join(self.session, "bag")) > 0 else "starting"
        self._publish()

    def _publish(self):
        active = self.proc is not None
        size = dir_bytes(self.session) if self.session and os.path.isdir(self.session) else 0
        self.pub.publish(String(data=json.dumps({
            "status": self.status, "active": active, "session_dir": self.session or "",
            "run_id": self.run_id, "bytes": size,
            "elapsed_s": round(time.time() - self.started, 1) if active and self.started else None,
            "error": self.error or None})))

    def destroy_node(self):
        self._stop()
        super().destroy_node()


def main():
    rclpy.init()
    node = RunRecorder()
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
