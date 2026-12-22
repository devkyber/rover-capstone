"""Per-run logs on the Jetson SSD: one folder per run, a ROS bag inside.

    ~/rover-capstone/logs/runs/<YYYYMMDD-HHMMSS>_<name>/
        bag/            rosbag2, MCAP storage (ros2 bag info bag/)
        recorder.log    ros2 bag's own output
        run.json        provenance, effective parameters, bag counts and gaps
        config/         snapshots of installed YAML and recorder QoS
        video_*.mp4     camera recordings made during this run (video_link)

A run starts when the runtime starts ("boot") and on every Station NEW RUN;
NEW RUN closes the previous run first. STOP LOG closes the current run and
records nothing until the next NEW RUN.

Recorded: IMU, magnetometer, wheel states, odometry, TF, LiDAR scan, drive
commands, flip state, autonomy topics (map, plan, mission, the depth layer's
obstacle clouds) and every status topic, in MCAP with zstd chunk compression.
Depth sample and calibrated intrinsics are recorded at up to 160x120 and 2 Hz.
Raw D455 depth (640x480 16-bit at 15 Hz is 553 MB/min before compression) only in a depth run:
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
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
import yaml

from .parameter_snapshot import ParameterSnapshot
from .platform_status import PLATFORM_TOPIC, PlatformSampler
from .recording_topics import BEST_EFFORT_TOPICS, COSTMAP_STREAMS, DEFAULT_RECORD_COSTMAPS
from .recording_topics import CostmapSampler, recording_topics
from .run_manifest import close_manifest, closing_recording, start_manifest, write_manifest

SIZE_SAMPLE_PERIOD_S = 5.0


def safe_name(name):
    name = re.sub(r"[^A-Za-z0-9._-]+", "_", (name or "").strip())[:40].strip("_")
    return name or "run"


def run_sizes(path):
    """Return the total and MCAP subtree bytes in one traversal."""
    path = os.fspath(path)
    bag = os.path.join(path, "bag")
    total = bag_total = 0
    for root, _, files in os.walk(path):
        subtotal = 0
        for f in files:
            try:
                subtotal += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
        total += subtotal
        if root == bag or root.startswith(bag + os.sep):
            bag_total += subtotal
    return total, bag_total


class RunRecorder(Node):
    def __init__(self):
        super().__init__("run_recorder")
        p = self.declare_parameter
        self.root = os.path.expanduser(p("log_root", "~/rover-capstone/logs/runs").value)
        self.record_costmaps = p("record_costmaps", DEFAULT_RECORD_COSTMAPS).value
        self.launch_file = p("launch_file", "").value
        self.launch_arguments = json.loads(p("launch_arguments_json", "{}").value)
        self.proc = None
        self.session = None
        self.manifest = None
        self.snapshot = None
        self.run_id = None
        self.started_mono = None
        self._size_bytes = 0
        self._size_at = -float("inf")
        self.status = "closed"
        self.error = ""
        self._log = None
        self.costmaps = []
        self.platform = PlatformSampler()
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.low_impact_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(String, "/rover/recorder/status", 10)
        self.platform_pub = self.create_publisher(String, PLATFORM_TOPIC, self.low_impact_qos)
        self.create_subscription(String, "/rover/recorder/command", self._on_command, 10)
        self.create_timer(1.0, self._tick, clock=self.steady_clock)
        self._start("boot", automatic=True)

    # ── runs ─────────────────────────────────────────────────────────
    def _start(self, name, depth=False, automatic=False):
        self._stop()
        depth = depth is True or "depth" in name.lower()
        topics = recording_topics(depth=depth, costmaps=self.record_costmaps)
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        base = f"{stamp}_{safe_name(name)}"
        self.session, self.manifest, self.snapshot = None, None, None
        self.run_id = None
        self._size_bytes = 0
        self._size_at = -float("inf")
        self.started_mono = time.monotonic()
        self.status, self.error = "starting", ""
        try:
            # Two identically named commands in the same second get separate bags.
            index = 1
            while True:
                run_id = base if index == 1 else f"{base}_{index:02}"
                session = Path(self.root) / run_id
                try:
                    session.mkdir(parents=True)
                    break
                except FileExistsError:
                    index += 1
            self.run_id, self.session = run_id, str(session)
            self.manifest = start_manifest(
                session, name, topics, {"native_depth": depth, "ir": False, "costmaps": self.record_costmaps},
                self.launch_file, self.launch_arguments, get_package_share_directory)
            qos = session / "config" / "recorder_qos.yaml"
            qos.write_text(yaml.safe_dump({topic: {"reliability": "best_effort", "depth": 10}
                                           for topic in BEST_EFFORT_TOPICS}))
            if self.record_costmaps:
                self._start_costmaps()
            # zstd_fast: MCAP chunk compression, about a third of the size for scans
            # and IMU at little CPU; depth images compress less (~2x).
            cmd = ["ros2", "bag", "record", "-s", "mcap", "--storage-preset-profile", "zstd_fast",
                   "-o", str(session / "bag"), "--max-cache-size", "8388608",
                   "--qos-profile-overrides-path", str(qos), *topics]
            if hasattr(os, "nice"):
                cmd = ["nice", "-n", "5", *cmd]
            # Own process group, so stopping it never signals this node.
            self._log = (session / "recorder.log").open("w")
            self.proc = subprocess.Popen(cmd, stdout=self._log, stderr=subprocess.STDOUT,
                                         start_new_session=True)
        except (OSError, RCLError) as exc:
            self._finish("start_failed", None, f"cannot start recording: {exc}")
            return
        try:
            self.snapshot = ParameterSnapshot(self, self.manifest, session, automatic)
        except Exception as exc:
            self._snapshot_failed(exc)
        self.get_logger().info(f"run {self.run_id}: recording to {self.session}")

    def _start_costmaps(self):
        for stream in COSTMAP_STREAMS:
            sampler = CostmapSampler(stream)
            pub = self.create_publisher(OccupancyGrid, stream.output, self.low_impact_qos)
            def forward(sampler=sampler, pub=pub):
                data = sampler.take()
                if data is not None:
                    pub.publish(data)
            sub = self.create_subscription(OccupancyGrid, stream.source, sampler.offer, self.low_impact_qos, raw=True)
            timer = self.create_timer(stream.period_s, forward, clock=self.steady_clock)
            self.costmaps.append((sampler, sub, pub, timer))

    def _stop(self, shutting_down=False):
        if self.proc is None:
            return
        if self.proc.poll() is not None:
            if shutting_down and self.proc.returncode == 0:
                self._finish("closed", self.proc.returncode, None)
            else:
                self._finish("recorder_exited", self.proc.returncode, self._exit_error())
            return
        self.status = "closing"
        self._publish()
        status, error = "closed", None
        try:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)   # lets rosbag2 finish the MCAP index
            except ProcessLookupError:
                pass
            if self.proc.wait(timeout=8) != 0:
                status, error = "recorder_exited", self._exit_error()
        except subprocess.TimeoutExpired:
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                pass
            status, error = "forced", "recorder did not close in 8 s; bag may be incomplete"
        self._finish(status, self.proc.returncode, error)

    def _exit_error(self):
        try:
            with open(os.path.join(self.session, "recorder.log"), "rb") as stream:
                stream.seek(max(0, os.fstat(stream.fileno()).st_size - 4096))
                lines = stream.read().decode(errors="replace").strip().splitlines()
        except OSError:
            lines = []
        return f"recorder exited ({self.proc.returncode})" + (f": {lines[-1]}" if lines else "")

    def _snapshot_failed(self, exc):
        if self.snapshot:
            self.snapshot.finish()
        self.manifest["parameter_snapshot_status"] = "error"
        self.manifest["parameter_snapshot_error"] = str(exc)
        self.get_logger().warning(f"run parameter snapshot failed: {exc}")

    def _finish(self, status, returncode, error):
        stopped, elapsed = time.time(), time.monotonic() - self.started_mono
        self.proc = None
        if self._log:
            self._log.close()
            self._log = None
        drops = {}
        for sampler, sub, pub, timer in self.costmaps:
            drops[sampler.stream.output] = sampler.oversize_drops
            self.destroy_timer(timer)
            self.destroy_subscription(sub)
            self.destroy_publisher(pub)
        self.costmaps.clear()
        if self.snapshot:
            self.snapshot.finish()
            self.snapshot = None
        if self.manifest:
            try:
                close_manifest(self.session, self.manifest, status, returncode, error,
                               stopped=stopped, duration_s=elapsed, oversize_drops=drops)
                status = self.manifest["close_status"]
                error = error or self.manifest["topic_stats_error"]
            except OSError as exc:
                error = f"could not close manifest: {exc}"
        self.status, self.error = ("error" if error else "closed"), error or ""
        self._refresh_size(time.monotonic(), force=True)
        if error:
            self.get_logger().error(error)
        else:
            self.get_logger().info(f"run {self.run_id}: {status}")

    # ── interface ────────────────────────────────────────────────────
    def _on_command(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(cmd, dict):
            return
        if cmd.get("action") == "new_run":
            self._start(str(cmd.get("name") or "run"), cmd.get("depth", False))
        elif cmd.get("action") == "stop":
            self._stop()

    def _tick(self):
        try:
            payload = self.platform.sample(self.root)
            payload["stamp_ns"] = self.get_clock().now().nanoseconds
            self.platform_pub.publish(String(data=json.dumps(payload)))
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f"platform status unavailable: {exc}", throttle_duration_sec=60.)
        if self.proc is not None and self.proc.poll() is not None:
            self._finish("recorder_exited", self.proc.returncode, self._exit_error())
        elif self.proc is not None:
            if self.snapshot and not self.snapshot.written:
                try:
                    if self.snapshot.poll(time.monotonic()):
                        write_manifest(self.session, self.manifest)
                except Exception as exc:
                    self._snapshot_failed(exc)
        self._refresh_size(time.monotonic())
        self._publish()

    def _refresh_size(self, now, *, force=False):
        starting = self.proc is not None and self.status == "starting"
        if self.session and (force or starting or now - self._size_at >= SIZE_SAMPLE_PERIOD_S):
            self._size_bytes, bag_bytes = run_sizes(self.session)
            self._size_at = now
            if starting and bag_bytes:
                self.status = "recording"

    def _publish(self):
        if not rclpy.ok(context=self.context):
            return
        active = self.proc is not None
        try:
            self.pub.publish(String(data=json.dumps({
                "status": self.status, "active": active, "session_dir": self.session or "",
                "run_id": self.run_id, "bytes": self._size_bytes,
                "elapsed_s": round(time.monotonic() - self.started_mono, 1) if active else None,
                "error": self.error or None})))
        except RCLError:
            if rclpy.ok(context=self.context):
                raise

    def destroy_node(self):
        with closing_recording():
            self._stop(shutting_down=True)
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
