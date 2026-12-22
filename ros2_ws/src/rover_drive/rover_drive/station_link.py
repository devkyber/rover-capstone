"""Station link: the old Rover Station protocol, served from ROS 2.

The laptop runs station/station.py (page on localhost, so the browser's H.264
decoder works) and the page connects straight to this node:

    ws://<jetson>:8000/control   station -> rover  drive, estop, flip, ping   (JSON)
                                 rover -> station  hello once, telemetry 20 Hz
    ws://<jetson>:8001/video     rover -> station  H.264 of the D455 colour image,
                                 served by video_link.py (its own process)
    ws://<jetson>:8000/depth     rover -> station  sampled D455 point cloud on request

Protocol and WebSocket code come from devkyber/Rover (rover/station_link.py,
rover/websocket.py at 3f83e65), cut down to what this vehicle has.

Commands map to ROS:
    drive {forward, turn, side} (-1..1, turn/side + = right) -> /cmd_vel/teleop
    estop {on}                                               -> /rover/estop
    flip {inverted}                                          -> /rover/manual_inverted
    mission {action, ...}                                    -> /rover/mission/command
The page sends drive 20 times a second even at rest; only non-zero commands
and the first zero after them are published, so a Station that is merely
open does not block autonomy (drive_node gives teleop priority for 1 s).
Map, path and mission state: station_autonomy.py.
drive_node stops the wheels when no command arrives for teleop_timeout_s, so a
dropped link or a frozen page stops the rover. Releasing every input sends
zero; E-STOP always stops.
"""
import signal
import collections
import itertools
import json
import math
import os
import socket
import socketserver
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

from rover_interfaces.msg import FaceCorrection, WheelStates
from rover_core.face_clock import clock_epoch

from . import websocket
from .recording_topics import STATION_LINK_TOPIC
from .station_autonomy import AutonomyRelay
from .sensor_qos import sensor_input_qos

# Measurement size of each ESKF update: the expected mean NIS (chi-square dof).
NIS_DOF = {"wheel": 3, "zupt": 3, "zaru": 3, "gravity": 3, "mag": 1}
NIS_WINDOW_S = 3.0

NAMES = {"FL": ("front-left", "L"), "FR": ("front-right", "R"),
         "RL": ("rear-left", "L"), "RR": ("rear-right", "R")}
CLIENT_TIMEOUT_S = 5.0


def _cpu_temp():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return int(f.read()) / 1000.0
    except (OSError, ValueError):
        return None


class StationLink(Node):
    def __init__(self, shared_tf=None):
        super().__init__("station_link")
        p = self.declare_parameter
        self.port = p("port", 8000).value
        self.max_yaw_rate = p("max_yaw_rate", 1.0).value     # rad/s at full stick
        self.telemetry_hz = p("telemetry_hz", 20.0).value
        self.battery_low_v = p("battery_low_v", 21.0).value
        self._battery = None
        self._battery_at = -1e9
        self._video = None
        self._video_at = -1e9
        self.boot = f"{int(time.time())}-{os.getpid()}"
        self.t0 = time.monotonic()

        self._lock = threading.Lock()
        self._stations = set()            # not _clients: rclpy.Node uses that name
        self._depth_clients = 0
        self._depth_subscription = None
        self._events = collections.deque(maxlen=20)
        self._link_samples = collections.deque(maxlen=32)
        self._connection_ids = itertools.count(1)
        self._event_id = 0
        self._cmd = dict(forward=0.0, turn=0.0, side=0.0, lift=0.0, pan=0.0, stale=False, estop=False)
        self._inverted = False
        self._status = {}
        self._depth_preview = None
        self._temp_c = None
        self._temp_at = -math.inf
        self._wheels = None
        self._wheel_subscription = None
        self._wheel_count = 0
        self._wheel_hz = 0.0
        self._wheel_hz_at = time.monotonic()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel/teleop", 10)
        self.pub_estop = self.create_publisher(Bool, "/rover/estop", latched)
        self.pub_inv = self.create_publisher(FaceCorrection, "/rover/manual_inverted", latched)
        # The running drive also owns the manual flip fallback across link restarts.
        self.create_subscription(String, "/rover/drive_status", self._on_status, 10)
        self._depth_clients_changed = self.create_guard_condition(self._sync_depth_subscription)
        self.create_subscription(String, "/rover/estimation_status", self._on_estimation, 10)
        self.pub_reset = self.create_publisher(Empty, "/rover/estimation/reset", 10)
        self.create_subscription(String, "/rover/battery", self._on_battery, 10)
        self.pub_zero = self.create_publisher(Empty, "/rover/battery/zero", 10)
        self._est = None
        self._nis_hist = {}
        self._est_stamp = None
        self._telemetry_timer = self.create_timer(1.0 / self.telemetry_hz, self._publish_telemetry)
        self._telemetry_timer.cancel()
        self._telemetry_clients_changed = self.create_guard_condition(self._sync_telemetry_timer)
        self.create_subscription(String, "/rover/video_status", self._on_video, 10)
        self.create_subscription(String, "/rover/recorder/status", self._on_recorder, 10)
        self.pub_recorder = self.create_publisher(String, "/rover/recorder/command", 10)
        self.pub_link_status = self.create_publisher(
            String, STATION_LINK_TOPIC, QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(1.0, self._publish_link_status)
        self.pub_video_cmd = self.create_publisher(String, "/rover/video/command", 10)
        self._recorder = None
        self._recorder_at = -1e9
        self._drive_zero_sent = False
        self.autonomy = AutonomyRelay(self, self._broadcast, shared_tf=shared_tf)

        link = self

        class Handler(socketserver.BaseRequestHandler):
            def handle(self):
                link._handle(self.request)

        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True

        self._server = Server(("0.0.0.0", self.port), Handler)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.event(f"station link on port {self.port}")

    # ── ROS inputs ────────────────────────────────────────────────────
    def _on_depth_preview(self, msg):
        if len(msg.data) <= 48000:
            self._depth_preview = (time.monotonic(), msg.data)

    def _sync_depth_subscription(self):
        # The producer only serializes a preview while it has a subscriber.
        with self._lock:
            if self._depth_clients and self._depth_subscription is None:
                self._depth_subscription = self.create_subscription(
                    String, "/rover/depth_view", self._on_depth_preview, sensor_input_qos)
            elif not self._depth_clients and self._depth_subscription is not None:
                self.destroy_subscription(self._depth_subscription)
                self._depth_subscription = None
                self._depth_preview = None

    def _on_status(self, msg):
        try:
            self._status = json.loads(msg.data)
            self._status_at = time.monotonic()
            if "estop" in self._status:
                with self._lock:
                    self._cmd["estop"] = self._status["estop"]
        except ValueError:
            pass

    def _on_estimation(self, msg):
        try:
            self._est = json.loads(msg.data)
            self._est_stamp = time.monotonic()
        except ValueError:
            return
        now = self._est_stamp
        for name, value in (self._est.get("nis") or {}).items():
            hist = self._nis_hist.setdefault(name, collections.deque())
            hist.append((now, float(value)))
            while hist and hist[0][0] < now - NIS_WINDOW_S:
                hist.popleft()

    def _nis_fields(self):
        """{name: [mean over the last 3 s, expected mean]} as the Station's FILTER CHECK wants."""
        now = time.monotonic()
        out = {}
        for name, hist in self._nis_hist.items():
            recent = [v for t, v in hist if t >= now - NIS_WINDOW_S]
            if recent:
                out[name] = [round(sum(recent) / len(recent), 2), NIS_DOF.get(name, 3)]
        return out

    def _estimation_fields(self):
        e = self._est
        if e is None or time.monotonic() - self._est_stamp > 1.0:
            return {"state_override": None, "align": 0.0, "imu": {"status": "off"},
                    "pos": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0], "pose_valid": False,
                    "pose_estimate_available": False, "attitude_estimate_available": False,
                    "nis": {}, "estimation_status": None}
        imu_ok = bool(e.get("imu", {}).get("ok")) and e.get("imu_fresh")
        valid = bool(e.get("pose_valid"))
        # No wheel data: attitude is real, position is not (the estimator holds it).
        position = valid and bool(e.get("position_valid", True))
        rpy = e.get("rpy_deg", [0.0, 0.0, 0.0])
        return {
            "state_override": None if e.get("aligned") else ("aligning" if imu_ok else None),
            "align": e.get("align", 0.0),
            "imu": {"status": "ok" if imu_ok else "lost", "generation": e.get("run_id"),
                    "rate_hz": e.get("imu", {}).get("rate_hz"), "error": e.get("imu", {}).get("error")},
            "pos": e.get("pos", [0.0, 0.0, 0.0]), "rpy": rpy,
            "pose_valid": position, "pose_estimate_available": position,
            "attitude_estimate_available": valid, "gyro_bias": e.get("gyro_bias"),
            "attitude_estimate": {"rpy": rpy, "gyro_bias": e.get("gyro_bias"), "degraded": False},
            "nis": self._nis_fields(), "run_id": e.get("run_id"),
            "estimation_status": {"imu_source": "mpu9250", "flip_state": e.get("flip_state"),
                                  "still": e.get("still"), "slip_rms": e.get("slip_rms"),
                                  "wheel_skip": e.get("wheel_skip")},
        }

    def _on_wheels(self, msg):
        self._wheels = msg
        self._wheel_count += 1
        now = time.monotonic()
        if now - self._wheel_hz_at >= 1.0:
            self._wheel_hz = self._wheel_count / (now - self._wheel_hz_at)
            self._wheel_count, self._wheel_hz_at = 0, now

    def event(self, text):
        self.get_logger().info(text)
        with self._lock:
            self._event_id += 1
            self._events.append([self._event_id, text])

    def _on_battery(self, m):
        try:
            self._battery = json.loads(m.data)
            self._battery_at = time.monotonic()
        except ValueError:
            pass

    def _pico_fields(self):
        b = self._battery if time.monotonic() - self._battery_at < 1.0 else None
        if b is None:
            return {"status": "lost", "battery": None, "servo_us": None, "failsafe": None}
        # failsafe False: this vehicle drives no servos from the Pico, so its
        # failsafe flag is expected and not an operator warning.
        return {"status": b.get("status", "lost"), "battery": b.get("battery"),
                "servo_us": None, "failsafe": False, "ina_age_ms": b.get("age_ms")}

    # ── camera ────────────────────────────────────────────────────────
    def _on_video(self, m):
        try:
            self._video = json.loads(m.data)
            self._video_at = time.monotonic()
        except ValueError:
            pass

    def _on_recorder(self, m):
        try:
            self._recorder = json.loads(m.data)
            self._recorder_at = time.monotonic()
        except ValueError:
            pass

    def _recording_fields(self):
        """Run recorder status for the Station's log badge, or None if it is not running."""
        if time.monotonic() - self._recorder_at > 3.0:
            return None
        rec = dict(self._recorder)
        rec["written"] = rec.get("bytes", 0)     # the badge shows it as MB
        return rec

    def _video_recording_fields(self):
        if time.monotonic() - self._video_at > 3.0:
            return None
        return (self._video or {}).get("recording")

    def _camera_fields(self):
        """None when video_link is not running; fps 0 when nobody watches."""
        if time.monotonic() - self._video_at > 3.0:
            return None
        v = self._video
        return {"fps": v.get("fps", 0.0), "mbps": v.get("mbps", 0.0),
                "viewers": v.get("viewers", 0), "error": v.get("error", "")}

    # ── telemetry ─────────────────────────────────────────────────────
    def _hello(self):
        st = self._status
        return {"type": "hello", "boot": self.boot,
                "wheels": [{"id": i + 1, "name": NAMES[n][0], "side": NAMES[n][1]}
                           for i, n in enumerate(NAMES)],
                "max_speed_mps": st.get("max_speed", 0.17),
                "track_m": st.get("track_m"), "wheelbase_m": st.get("wheelbase_m"),
                "wheel_radius_m": st.get("wheel_radius"),
                "loop_hz": 50.0, "pico": "real", "camera": self._camera_fields() is not None, "video_port": 8001,
                "alignment_s": 1.0, "battery": {"low_v": self.battery_low_v}}

    def _telemetry(self):
        now = time.monotonic()
        if now - self._temp_at >= 1.0:
            self._temp_c = _cpu_temp()
            self._temp_at = now
        st = self._status
        radius = st.get("wheel_radius") or 0.0
        speeds, currents, steer = [0.0] * 4, [0.0] * 4, [0.0] * 4
        if self._wheels is not None:
            by = {w.name: w for w in self._wheels.wheels}
            for i, n in enumerate(NAMES):
                w = by.get(n)
                if w:
                    speeds[i] = w.wheel_rate * radius
                    currents[i] = w.drive_current
                    steer[i] = math.degrees(w.steer)
        with self._lock:
            cmd = dict(self._cmd)
            events = list(self._events)
            stations = len(self._stations)
        moving = any(abs(v) > 0.005 for v in speeds)
        est = self._estimation_fields()
        override = est.pop("state_override")
        steering_limit = st.get("steering_limit", "")
        bus_failures = st.get("bus_failures", 0)
        drive_error = st.get("error", "no drive status")
        if st.get("ready"):
            motors = "retrying" if bus_failures else "ok"
            if bus_failures:
                drive_error = st.get("last_bus_error", "")
        elif st.get("steering_aligning"):
            motors = "aligning"
        elif steering_limit:
            motors = "off"
        else:
            motors = "fault" if bus_failures else "lost"
        out = {
            "type": "telemetry", "t": time.monotonic() - self.t0,
            "state": override or ("moving" if moving else "idle"),
            "cmd": cmd, "motors": motors,
            "drive_error": drive_error,
            "steering_limit": steering_limit,
            "wheel_speed": speeds, "wheel_current": currents, "steer_deg": steer,
            "inverted": bool(st.get("inverted", self._inverted)),
            "flip_state": st.get("flip_state", "UPRIGHT"),
            "flip_source": st.get("flip_source", "manual"),
            "manual_face_ack": st.get("manual_face_ack"),
            "events": events, "stations": stations,
            "loop": {"hz": self._wheel_hz, "dropped": 0}, "imu_stale": 0,
            "camera": self._camera_fields(), "pico": self._pico_fields(),
            "temp_c": self._temp_c, "wifi_dbm": None, "recording": self._recording_fields(),
            # Layer 0 cut-off latch (battery_guard): shown even if the voltage
            # rebounds or the battery report drops out while it holds.
            "battery_protection": ({"level": "stop", "voltage_v": None,
                                    "stale": time.monotonic() - getattr(self, "_status_at", 0.0) > 2.0}
                                   if st.get("battery_critical") is True else None),
            "video_recording": self._video_recording_fields(),
        }
        out.update(est)
        out["nav"] = self.autonomy.telemetry_fields()
        return out

    def _publish_telemetry(self):
        with self._lock:
            clients = list(self._stations)
        if not clients:
            return
        text = json.dumps(self._telemetry(), separators=(",", ":"))
        for ws in clients:
            try:
                ws.send(text)
            except OSError:
                ws.close()

    def _sync_telemetry_timer(self):
        # Socket threads wake the executor, which owns the timer. Read the
        # current set so coalesced connect/disconnect notifications are safe.
        with self._lock:
            if not self._stations:
                self._telemetry_timer.cancel()
                if self._wheel_subscription is not None:
                    self.destroy_subscription(self._wheel_subscription)
                    self._wheel_subscription = self._wheels = None
            else:
                if self._wheel_subscription is None:
                    self._wheel_count, self._wheel_hz = 0, 0.0
                    self._wheel_hz_at = time.monotonic()
                    self._wheel_subscription = self.create_subscription(
                        WheelStates, "/rover/wheel_states", self._on_wheels, 10)
                if self._telemetry_timer.is_canceled():
                    self._telemetry_timer.reset()

    # ── commands ──────────────────────────────────────────────────────
    def _broadcast(self, text):
        with self._lock:
            clients = list(self._stations)
        for ws in clients:
            try:
                ws.send(text)
            except OSError:
                ws.close()

    def _drive(self, forward, turn, side):
        zero = forward == 0.0 and turn == 0.0 and side == 0.0
        if zero and self._drive_zero_sent:
            return                         # at rest: leave the wheels to autonomy
        self._drive_zero_sent = zero
        vmax = self._status.get("max_speed", 0.17)
        msg = Twist()
        msg.linear.x = forward * vmax
        msg.linear.y = -side * vmax            # page: side + = right; ROS: y + = left
        msg.angular.z = -turn * self.max_yaw_rate   # page: turn + = right; ROS: z + = left
        self.pub_cmd.publish(msg)

    def _queue_link_sample(self, kind, connection, **fields):
        self._link_samples.append({"kind": kind, "connection": connection, "stamp_ns": time.time_ns(), **fields})

    def _publish_link_status(self):
        # Socket threads only append to this bounded queue. They never wait for a
        # bag subscriber or perform diagnostic I/O when handling a control message.
        for _ in range(len(self._link_samples)):
            self.pub_link_status.publish(String(data=json.dumps(self._link_samples.popleft())))

    def _on_message(self, ws, msg, connection=None):
        kind = msg.get("type")
        if kind == "ping":
            ws.send(json.dumps({"type": "pong", "id": msg.get("id"),
                                "face_stamp_ns": str(time.monotonic_ns()),
                                "face_clock_epoch": clock_epoch()}))
            if connection and msg.get("reconnected") is True:
                self._queue_link_sample("reconnected", connection)
            rtt = msg.get("rtt_ms")
            if connection and type(rtt) in (int, float) and 0 <= rtt <= 10_000:
                now = time.monotonic()
                if now - getattr(ws, "_last_rtt_sample", -math.inf) >= 0.9:
                    ws._last_rtt_sample = now
                    self._queue_link_sample("rtt", connection, rtt_ms=round(rtt, 2))
        elif kind == "drive":
            vals = [float(msg.get(k, 0.0)) for k in ("forward", "turn", "side")]
            if not all(math.isfinite(v) for v in vals):
                return
            vals = [max(-1.0, min(1.0, v)) for v in vals]
            with self._lock:
                if self._cmd["estop"]:
                    return
                self._cmd.update(forward=vals[0], turn=vals[1], side=vals[2])
            self._drive(*vals)
        elif kind == "drive_release":
            with self._lock:
                self._cmd.update(forward=0.0, turn=0.0, side=0.0)
            self._drive(0.0, 0.0, 0.0)
        elif kind == "estop":
            on = bool(msg.get("on", True))
            with self._lock:
                changed = self._cmd["estop"] != on
                self._cmd.update(estop=on, forward=0.0, turn=0.0, side=0.0)
            self.pub_estop.publish(Bool(data=on))
            self._drive(0.0, 0.0, 0.0)
            if changed:
                self.event("E-STOP ON -- drive commands ignored" if on else "E-STOP released")
        elif kind == "flip":
            # The page stamps the click in the synchronized rover steady clock.
            # Missing/old-epoch packets must never become fresh at receipt.
            try:
                stamp = int(msg["face_stamp_ns"])
            except (KeyError, ValueError, TypeError):
                return
            if (msg.get("face_clock_epoch") != clock_epoch() or stamp < 0
                    or stamp > time.monotonic_ns() + 100_000_000):
                return
            self._inverted = bool(msg.get("inverted", False))
            correction = FaceCorrection()
            correction.header.stamp = self.get_clock().now().to_msg()
            correction.face_confirmed = True
            correction.face_stamp_ns = stamp
            correction.face_clock_epoch = msg["face_clock_epoch"]
            correction.inverted = self._inverted
            self.pub_inv.publish(correction)
            self.event("Inverted mapping " + ("ON" if self._inverted else "OFF") + " (manual)")
        elif kind == "new_run":
            name = str(msg.get("tag") or msg.get("name") or "run")[:40]
            self.pub_recorder.publish(String(data=json.dumps({"action": "new_run", "name": name})))
            self.pub_reset.publish(Empty())
            self.event(f"NEW RUN '{name}': new log folder, estimate reset, hold still to align")
        elif kind == "stop_log":
            self.pub_recorder.publish(String(data=json.dumps({"action": "stop"})))
            self.event("STOP LOG: run log closed; NEW RUN starts the next one")
        elif kind in ("video_start", "video_stop"):
            action = "start" if kind == "video_start" else "stop"
            self.pub_video_cmd.publish(String(data=json.dumps({"action": action})))
            self.event("Video recording " + ("requested" if action == "start" else "stopping, saving MP4"))
        elif kind == "zero_battery":
            self.pub_zero.publish(Empty())
            self.event("Battery mAh count restarted")
        elif kind == "mission":
            text = self.autonomy.handle(msg)
            if text:
                self.event(text)
        elif kind == "jumper":
            self.event(f"{kind}: not available on the capstone stack yet")

    # ── sockets ───────────────────────────────────────────────────────
    def _handle(self, sock):
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(CLIENT_TIMEOUT_S)
        try:
            ws = websocket.accept(sock)
        except OSError:
            return
        if ws is None:
            return
        try:
            if ws.path == "/control":
                self._serve_control(ws)
            elif ws.path == "/depth":
                self._serve_depth(ws)
        except (OSError, ValueError):
            pass
        finally:
            ws.close()

    def _serve_depth(self, ws):
        with self._lock:
            self._depth_clients += 1
            if self._depth_clients_changed is not None:
                self._depth_clients_changed.trigger()
        try:
            self._stream_depth(ws)
        finally:
            with self._lock:
                self._depth_clients -= 1
                if self._depth_clients_changed is not None:
                    self._depth_clients_changed.trigger()

    def _stream_depth(self, ws):
        last_stamp = 0.0
        while True:
            text = ws.recv()
            if text is None:
                return
            msg = json.loads(text)
            if not isinstance(msg, dict) or msg.get("type") != "ping":
                continue
            ws.send(json.dumps({"type": "pong", "id": msg.get("id")}))
            latest = self._depth_preview
            if latest and latest[0] - last_stamp >= 0.20 and time.monotonic() - latest[0] < 1.0:
                last_stamp, payload = latest
                ws.send(payload)

    def _serve_control(self, ws):
        connection = f"{self.boot}/{next(self._connection_ids)}"
        self._queue_link_sample("connected", connection)
        self.event("Station control connected")
        try:
            ws.send(json.dumps(self._hello()))
            self.autonomy.on_connect(ws.send)
            with self._lock:
                self._stations.add(ws)
                if self._telemetry_clients_changed is not None:
                    self._telemetry_clients_changed.trigger()
            while True:
                text = ws.recv()
                if text is None:
                    return
                msg = json.loads(text)
                if isinstance(msg, dict):
                    self._on_message(ws, msg, connection)
        finally:
            with self._lock:
                self._stations.discard(ws)
                if self._telemetry_clients_changed is not None:
                    self._telemetry_clients_changed.trigger()
            self._queue_link_sample("disconnected", connection)
            self.event("Station control disconnected")

    def destroy_node(self):
        self._server.shutdown()
        with self._lock:
            self._telemetry_clients_changed = None
            self._depth_clients_changed = None
        super().destroy_node()


def main():
    rclpy.init()
    node = StationLink()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():         # a SIGINT mid-spin can surface as RCLError
            raise
    finally:
        # A second Ctrl+C / SIGINT must not cut the cleanup short (the drive
        # node zeroes wheel speeds and releases torque here).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
