"""Run field test steps from the sourced ROS 2 workspace on the Jetson."""

import argparse
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import socket
import subprocess
import sys
import time
from collections import Counter
from datetime import datetime, timezone


SERVICE = "rover-capstone.service"
SCRIPT = Path(__file__).resolve()
DEPTH = "/camera/camera/depth/image_rect_raw"
ODOM = "/odometry/local"
SENSORS = ("/scan", "/scan_upright", DEPTH, "/depth/collision", ODOM)
COSTMAPS = ("/global_costmap/costmap", "/local_costmap/costmap")
MARKS = ("/depth/low_marks", "/depth/objects", "/depth/obstacles",
         "/depth/collision", "/depth/guard", "/depth/terrain_caution", "/depth/clear")
MOTION = ("D", "E", "F", "G", "H")
PARKED_CELL_MIN = 3.55  # Field-test admission limit for a parked pack.
FRESH_S = 1.5
CONTROL_WAIT_S = 12.0
LEASE_TIMEOUT_S = 3.0
LOG_EVENTS = {
    "controller_missed_rate": r"controller.{0,60}missed.{0,60}rate",
    "no_valid_path": r"no valid path",
    "timestamps_differ": r"timestamps? differ",
    "scan_unavailable": r"scan unavailable",
    "backup": r"\b(back[ _-]?up|backing up)\b",
}


class StepError(Exception):
    pass


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def relative_goal(pose, distance):
    x, y, heading = pose
    return {"action": "goto", "x": x + distance * math.cos(heading),
            "y": y + distance * math.sin(heading)}


class Measurements:
    def __init__(self):
        self.count = Counter()
        self.age_ms = {topic: Counter() for topic in SENSORS}
        self.previous = None
        self.length = self.stopped = self.covered = 0.0
        self.low = self.high = None

    def sensor(self, topic, stamp, now):
        self.count[topic] += 1
        if stamp > 0:
            # Millisecond bins keep the endurance log compact.
            age = max(-60., min(60., now - stamp))
            self.age_ms[topic][round(age * 1000)] += 1

    def odom(self, stamp, x, y, speed, turn):
        values = (stamp, x, y, speed, turn)
        if stamp <= 0 or not all(map(math.isfinite, values)):
            return
        if self.previous is not None:
            last, px, py, was_stopped = self.previous
            dt = stamp - last
            if dt <= 0:
                return
            if dt <= 0.5:
                self.covered += dt
                self.length += math.hypot(x - px, y - py)
                self.stopped += dt * was_stopped
        self.previous = stamp, x, y, speed < 0.02 and abs(turn) < 0.1
        self.low = speed if self.low is None else min(self.low, speed)
        self.high = speed if self.high is None else max(self.high, speed)

    def report(self, seconds):
        def percentile(bins, fraction):
            rank = math.ceil(bins.total() * fraction)
            for value, count in sorted(bins.items()):
                rank -= count
                if rank <= 0:
                    return value / 1000
            return None

        return {
            "time_s": seconds,
            "path_length_m": self.length if self.covered else None,
            "odom_covered_s": self.covered,
            "stop_time_fraction": self.stopped / self.covered if self.covered else None,
            "min_speed_mps": self.low, "max_speed_mps": self.high,
            "sensors": {
                topic: {
                    "samples": self.count[topic],
                    "rate_hz": self.count[topic] / seconds if seconds > 0 else None,
                    "age_p50_s": percentile(bins, 0.5), "age_p90_s": percentile(bins, 0.9),
                } for topic, bins in self.age_ms.items()
            },
        }


def journal_counts(start, end, run=subprocess.run):
    try:
        journal = run(
            ["journalctl", "-u", SERVICE, "--since", f"@{start:.6f}", "--until", f"@{end:.6f}",
             "--no-pager", "-o", "cat", "--case-sensitive=no",
             "--grep", "|".join(f"({pattern})" for pattern in LOG_EVENTS.values())],
            capture_output=True, text=True, errors="replace", timeout=10, check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        return None, str(error)
    # journalctl --grep returns 1 for an empty match set.
    if journal.returncode not in (0, 1) or journal.stderr.strip():
        return None, journal.stderr.strip() or f"journalctl exited {journal.returncode}"
    counts = dict.fromkeys(LOG_EVENTS, 0)
    for line in journal.stdout.splitlines():
        for key, pattern in LOG_EVENTS.items():
            counts[key] += bool(re.search(pattern, line, re.IGNORECASE))
    return counts, None


def ascii_costmap(grid, pose, radius):
    """Sample at grid resolution in a window centered on the robot's cell."""
    info = grid.info
    resolution = info.resolution
    if not math.isfinite(resolution) or resolution <= 0:
        raise StepError("invalid costmap resolution")
    heading = yaw(info.origin.orientation)
    dx, dy = pose[0] - info.origin.position.x, pose[1] - info.origin.position.y
    c, s = math.cos(heading), math.sin(heading)
    col = math.floor((c * dx + s * dy) / resolution)
    row = math.floor((-s * dx + c * dy) / resolution)
    if not (0 <= col < info.width and 0 <= row < info.height):
        raise StepError("robot pose lies outside the costmap")
    stride = max(1, math.ceil(radius / (20 * resolution)))
    cells = math.ceil(radius / (stride * resolution))
    rows = []
    for j in range(row + cells * stride, row - cells * stride - 1, -stride):
        line = []
        for i in range(col - cells * stride, col + cells * stride + 1, stride):
            if (i, j) == (col, row):
                char = "R"
            elif not (0 <= i < info.width and 0 <= j < info.height):
                char = " "
            else:
                cost = grid.data[j * info.width + i]
                char = "?" if cost < 0 else "." if cost == 0 else "#" if cost >= 99 else "+"
            line.append(char)
        rows.append("".join(line))
    return "\n".join(rows), stride * resolution


def floor_plane(points):
    import numpy as np

    candidates = points[np.isfinite(points).all(axis=1) & (points[:, 2] < 0.05)]
    if len(candidates) < 30:
        raise StepError("too few floor candidates")
    rng = np.random.default_rng(0)
    points = candidates[rng.choice(len(candidates), 6000, replace=False)] if len(candidates) > 6000 else candidates
    best, count = None, 0
    for _ in range(160):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-9 or abs(normal[2]) / norm < 0.9:
            continue
        mask = np.abs(np.einsum("ij,j->i", points, normal) - a @ normal) < 0.01 * norm
        matches = int(mask.sum())
        if matches > count:
            best, count = points[mask], matches
    if count < max(30, len(points) // 5):
        raise StepError("insufficient floor plane support")
    design = np.column_stack((best[:, :2], np.ones(count)))
    coeff, _, rank, _ = np.linalg.lstsq(design, best[:, 2], rcond=None)
    if rank != 3:
        raise StepError("floor points do not span a plane")
    a, b, c = map(float, coeff)
    x, y = np.median(best[:, :2], axis=0)
    return {
        "z_coefficients": [a, b, c], "pitch_deg": math.degrees(math.atan(a)),
        "roll_deg": math.degrees(math.atan(b)), "floor_below_base_m": float(-(a * x + b * y + c)),
        "median_xy_m": [float(x), float(y)], "candidates": len(candidates), "fitted_points": len(points),
        "inliers": count, "rms_m": float(np.sqrt(np.mean((best[:, 2] - design @ coeff) ** 2))),
    }


def depth_points(image, info, transform):
    import numpy as np
    from rover_autonomy.depth_filter import deproject

    if (info.width, info.height, info.header.frame_id) != (image.width, image.height, image.header.frame_id):
        raise StepError("camera calibration does not match depth image")
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if not all(map(math.isfinite, (fx, fy, cx, cy))) or min(fx, fy) <= 0:
        raise StepError("invalid camera intrinsics")
    kind = {"16UC1": ("u2", 0.001), "32FC1": ("f4", 1.0)}.get(image.encoding)
    if kind is None:
        raise StepError(f"unsupported depth encoding {image.encoding}")
    code, scale = kind
    dtype = np.dtype((">" if image.is_bigendian else "<") + code)
    depth = np.ndarray((image.height, image.width), dtype=dtype, buffer=image.data,
                       strides=(image.step, dtype.itemsize))
    rays, metres = deproject(depth, fx, fy, cx, cy, 6)
    metres = metres * scale
    valid = (metres > 0.4) & (metres < 2.5)
    optical = rays[valid] * metres[valid, None]
    q = transform.rotation
    xyz = np.array([q.x, q.y, q.z])
    twice = 2 * np.cross(xyz, optical)
    return optical + q.w * twice + np.cross(xyz, twice) + np.array([
        transform.translation.x, transform.translation.y, transform.translation.z,
    ])


def runtime_dir():
    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    if domain < 0:
        raise StepError("invalid ROS_DOMAIN_ID")
    path = Path(f"/tmp/rover-vehicle-steps-{os.getuid()}-{domain}")
    path.mkdir(mode=0o700, exist_ok=True)
    if path.is_symlink() or path.stat().st_uid != os.getuid() or path.stat().st_mode & 0o077:
        raise StepError(f"unsafe holder directory {path}")
    return path


def exclusive_file(path):
    import fcntl

    stream = path.open("a+")
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        stream.close()
        raise StepError(f"already in use: {path}") from None
    return stream


class StopLease:
    """Persistent holder owns the stop publisher. A lost client restores hold."""

    def __init__(self, directory):
        self.directory = directory
        self.peer = None
        self.keepalive_at = math.inf

    def connect(self):
        deadline = time.monotonic() + 8
        child = None
        while time.monotonic() < deadline:
            peer = socket.socket(socket.AF_UNIX)
            peer.settimeout(2)
            try:
                peer.connect(str(self.directory / "hold.sock"))
            except (ConnectionRefusedError, FileNotFoundError):
                peer.close()
            else:
                self.peer = peer
                return
            if child is None:
                with (self.directory / "hold.log").open("ab") as log:
                    child = subprocess.Popen(
                        [sys.executable, "-B", str(SCRIPT), "_holder"],
                        stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True,
                    )
                # An existing holder may still be finishing its startup.
                time.sleep(0.25)
            else:
                time.sleep(0.1)
        raise StepError(f"E-STOP holder unavailable, see {self.directory / 'hold.log'}")

    def send(self, command):
        if self.peer is None:
            self.connect()
        try:
            self.peer.sendall(command)
            if self.peer.recv(1) != command:
                raise StepError("invalid E-STOP holder acknowledgement")
            self.keepalive_at = time.monotonic() + 0.5 if command in (b"R", b"K") else math.inf
        except (OSError, StepError):
            self.close()
            raise

    def check(self):
        if self.peer is None or select.select([self.peer], [], [], 0)[0]:
            self.close()
            raise StepError("lost connection to the E-STOP holder")
        if time.monotonic() >= self.keepalive_at:
            self.send(b"K")

    def close(self):
        self.keepalive_at = math.inf
        if self.peer is not None:
            self.peer.close()
            self.peer = None


def serve_stop(listener, publish_stop, cancel_mission, interrupted, clock=time.monotonic):
    """One connected runner at a time. Hold at 2 Hz while parked."""
    peer, last_hold = None, -math.inf
    last_contact = -math.inf
    held = True
    try:
        while not interrupted():
            readers = [listener] if peer is None else [peer]
            ready = select.select(readers, [], [], 0.1)[0]
            if ready and peer is None:
                peer, _ = listener.accept()
                peer.settimeout(0.25)
            elif ready:
                try:
                    command = peer.recv(1)
                    if command not in (b"R", b"P", b"C", b"K"):
                        raise ConnectionError("runner disconnected")
                    last_contact = clock()
                    if command != b"K":
                        held = command != b"R"
                        publish_stop(held)
                        last_hold = last_contact
                    if command == b"C":
                        cancel_mission()
                    peer.sendall(command)
                except (ConnectionError, TimeoutError):
                    peer.close()
                    peer, held = None, True
                    publish_stop(True)
                    cancel_mission()
                    last_hold = clock()
            if not held and clock() - last_contact >= LEASE_TIMEOUT_S:
                peer.close()
                peer, held = None, True
                publish_stop(True)
                cancel_mission()
                last_hold = clock()
            if held and clock() - last_hold >= 0.5:
                publish_stop(True)
                last_hold = clock()
    finally:
        try:
            publish_stop(True)
            cancel_mission()
        finally:
            if peer is not None:
                peer.close()


def holder_main(directory, interrupted):
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool, String

    with exclusive_file(directory / "hold.pid") as pid:
        pid.seek(0)
        pid.truncate()
        pid.write(f"{os.getpid()}\n")
        pid.flush()
        path = directory / "hold.sock"
        path.unlink(missing_ok=True)
        rclpy, node = start_ros("vehicle_step_hold")
        try:
            pub = node.create_publisher(Bool, "/rover/estop",
                                        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            mission = node.create_publisher(String, "/rover/mission/command", 10)
            with socket.socket(socket.AF_UNIX) as listener:
                listener.bind(str(path))
                listener.listen(1)
                serve_stop(listener, lambda held: pub.publish(Bool(data=held)),
                           lambda: mission.publish(String(data='{"action":"cancel"}')), interrupted)
            from rclpy.duration import Duration
            pub.wait_for_all_acked(Duration(seconds=0.5))
            mission.wait_for_all_acked(Duration(seconds=0.5))
        finally:
            path.unlink(missing_ok=True)
            node.destroy_node()
            rclpy.try_shutdown()


def start_ros(name):
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    return rclpy, rclpy.create_node(name, enable_rosout=False, start_parameter_services=False)


class Rover:
    def __init__(self, rclpy, node, step):
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.time import Time
        from rover_drive.battery_guard import cell_voltage
        from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformException, TransformListener

        self.rclpy, self.node = rclpy, node
        self.Time, self.TransformException = Time, TransformException
        self.measure = self.drive = self.mission = self.battery = self.depth = None
        self.latest, self.seen, self.grids, self.marks = {}, {}, {}, {}
        self.image = self.info = None
        self.path_recording = True
        self.odom_motion = None
        self.tf = Buffer(node=node)
        self.listener = TransformListener(self.tf, node)
        self.pub = node.create_publisher(String, "/rover/mission/command", 10)
        self.String = String
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def battery(msg):
            cell, valid = cell_voltage(msg.data)
            self.battery = cell if valid and cell is not None and 2.0 < cell < 4.5 else None
            self.seen["battery"] = time.monotonic()

        node.create_subscription(String, "/rover/battery", battery, latest)
        for key, topic in (("drive", "/rover/drive_status"), ("mission", "/rover/mission_status"),
                           ("depth", "/rover/depth_status")):
            node.create_subscription(String, topic, lambda msg, key=key: self.status(key, msg), latest)
        for topic, msg_type in zip(SENSORS, (LaserScan, LaserScan, Image, PointCloud2, Odometry)):
            node.create_subscription(msg_type, topic, lambda msg, topic=topic: self.sensor(topic, msg, step), latest)
        if step == "floor":
            node.create_subscription(CameraInfo, "/camera/camera/depth/camera_info",
                                     lambda msg: setattr(self, "info", msg), latest)
        if step == "costmap":
            for topic in COSTMAPS:
                node.create_subscription(OccupancyGrid, topic,
                                         lambda msg, topic=topic: self.grids.update({topic: msg}), latched)
            for topic in MARKS:
                if topic != "/depth/collision":
                    node.create_subscription(PointCloud2, topic,
                                             lambda msg, topic=topic: self.mark(topic, msg), latest)

    def status(self, key, msg):
        try:
            value = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(value, dict):
            setattr(self, key, value)
            self.seen[key] = time.monotonic()

    def mark(self, topic, msg):
        self.marks[topic] = {"points": msg.width * msg.height, "frame": msg.header.frame_id,
                             "age_s": self.now_s() - stamp_s(msg.header.stamp)}

    def sensor(self, topic, msg, step):
        stamp = stamp_s(msg.header.stamp)
        self.latest[topic] = stamp
        if self.measure is not None:
            self.measure.sensor(topic, stamp, self.now_s())
        if topic == ODOM:
            pos, twist = msg.pose.pose.position, msg.twist.twist
            speed, turn = math.hypot(twist.linear.x, twist.linear.y), twist.angular.z
            self.odom_motion = speed, turn
            if self.measure is not None and self.path_recording:
                self.measure.odom(stamp, pos.x, pos.y, speed, turn)
        elif topic == DEPTH and step == "floor":
            self.image = msg
        elif topic == "/depth/collision" and step == "costmap":
            self.mark(topic, msg)

    def now_s(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def fresh(self, key, since=-math.inf):
        seen = self.seen.get(key, -math.inf)
        return seen > since and time.monotonic() - seen < FRESH_S

    def good_sensors(self):
        now = self.now_s()
        return all(stamp > 0 and -0.1 <= now - stamp < FRESH_S
                   for stamp in (self.latest.get(topic, 0) for topic in SENSORS))

    def transform(self, frame, source, stamp=None):
        when = self.Time.from_msg(stamp) if stamp is not None else self.Time()
        try:
            return self.tf.lookup_transform(frame, source, when)
        except self.TransformException:
            return None

    def pose(self, frame="map"):
        tf = self.transform(frame, "base_link")
        if tf is None or not -0.1 <= self.now_s() - stamp_s(tf.header.stamp) < FRESH_S:
            return None
        loc = tf.transform.translation
        pose = loc.x, loc.y, yaw(tf.transform.rotation)
        return pose if all(map(math.isfinite, pose)) else None

    def send(self, payload):
        self.pub.publish(self.String(data=json.dumps(payload)))

    def spin(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.05)


class Steps:
    def __init__(self, rover, stop, interrupted, clock=time.monotonic):
        self.rover, self.stop, self.interrupted, self.clock = rover, stop, interrupted, clock
        self.motion = False
        self.deadline = math.inf

    def tick(self, deadline, waiting, cleanup=False, check_lease=True):
        now = self.clock()
        if not cleanup and self.interrupted():
            raise StepError("interrupted")
        if now >= min(deadline, self.deadline):
            raise StepError(f"timeout waiting for {waiting}")
        if check_lease:
            self.stop.check()
        self.rover.spin()
        if self.motion:
            if not self.rover.fresh("drive") or self.rover.drive.get("estop") is not False:
                raise StepError("drive status lost or E-STOP applied during motion")
            if self.rover.drive.get("battery_critical"):
                raise StepError("drive reports critical battery")

    def wait(self, condition, waiting, *, deadline=math.inf, cleanup=False):
        while True:
            self.tick(deadline, waiting, cleanup)
            value = condition()
            if value:
                return value

    def battery(self):
        return self.rover.battery if self.rover.fresh("battery") else None

    def parked_battery(self):
        cell = self.wait(self.battery, "fresh battery voltage", deadline=self.clock() + CONTROL_WAIT_S)
        if cell < PARKED_CELL_MIN:
            raise StepError(f"parked battery {cell:.3f} V/cell is below {PARKED_CELL_MIN:.2f} V")
        return cell

    def hold(self, *, cancel, cleanup=False):
        self.motion = False
        since = self.clock()
        command = b"C" if cancel else b"P"
        try:
            self.stop.send(command)
        except (OSError, StepError):
            if not cleanup:
                raise
            self.stop.close()
            self.stop.send(command)

        last = self.clock()

        def confirmed():
            nonlocal last
            r = self.rover
            drive = r.fresh("drive", since) and r.drive.get("estop") is True
            mission = (r.fresh("mission", since) and r.mission.get("estop") is True
                       and r.mission.get("state") == "IDLE"
                       and r.mission.get("detail") == "cancelled by the operator")
            if drive and (mission or not cancel):
                return True
            # The volatile mission subscriber may still be discovering the holder.
            if cancel and self.clock() - last >= 0.75:
                self.stop.send(command)
                last = self.clock()
            return False

        self.wait(confirmed, "Layer 0 E-STOP" + (" and mission cancel" if cancel else ""),
                  deadline=self.clock() + CONTROL_WAIT_S, cleanup=cleanup)

    def release(self):
        self.parked_battery()
        since = self.clock()
        self.stop.send(b"R")
        r = self.rover
        self.wait(lambda: self.clock() - since >= 0.6 and r.fresh("drive", since)
                  and r.drive.get("estop") is False and r.drive.get("ready") is True
                  and not r.drive.get("battery_critical") and r.fresh("mission", since)
                  and r.mission.get("drive_ready") is True,
                  "released and aligned drive", deadline=since + CONTROL_WAIT_S)
        self.motion = True

    def command(self, cmd):
        since = self.clock()
        self.rover.send(cmd)
        return since

    def status(self, since):
        if not self.rover.fresh("mission"):
            raise StepError("mission status lost")
        if not self.rover.fresh("mission", since):
            return {}
        status = self.rover.mission
        if status.get("state") in ("FAILED", "ABORTED", "CANCELED", "IDLE"):
            if status.get("state") != "IDLE" or self.clock() - since > 2:
                raise StepError(f"mission {status.get('state')}: {status.get('detail', '')}")
        if status.get("state") == "PAUSED" and status.get("pause_cause") != "drive":
            raise StepError(f"mission paused: {status.get('detail', '')}")
        return status

    def finish(self, since, target):
        def done():
            st = self.status(since)
            if st.get("state") != "DONE":
                return None
            detail = st.get("detail", "")
            if target == "goal" and detail == "goal reached":
                return st
            if target == "home" and detail.startswith("home reached"):
                return st
            # The last outbound DONE can still be in flight when home is sent.
            if self.clock() - since > 2:
                raise StepError(f"expected {target} completion, got {detail}")
            return None

        return self.wait(done, f"{target} completion")

    def home(self):
        return self.finish(self.command({"action": "home"}), "home")

    def explore_home(self, seconds):
        since = self.command({"action": "explore"})

        def exploring_or_returning():
            state = self.status(since)
            return state if state.get("state") in ("EXPLORE", "RETURN") else None

        self.wait(exploring_or_returning, "explore acknowledgement", deadline=since + CONTROL_WAIT_S)
        until = self.clock() + seconds
        while True:
            status = self.status(since)
            if status.get("state") == "RETURN" or (status.get("state") == "DONE"
                                                   and status.get("detail", "").startswith("home reached")):
                return self.finish(since, "home"), True
            if self.clock() >= until:
                return self.home(), False
            self.tick(self.deadline, "exploration interval")

    def hand_flip(self, stdin, result):
        self.hold(cancel=False)
        r = self.rover
        self.wait(lambda: r.odom_motion is not None
                  and -0.1 <= r.now_s() - r.latest.get(ODOM, 0) < FRESH_S
                  and r.odom_motion[0] < 0.02 and abs(r.odom_motion[1]) < 0.1,
                  "stationary odometry before handling", deadline=self.clock() + CONTROL_WAIT_S)
        result["inverted_before_flip"] = self.rover.drive.get("inverted")
        self.rover.path_recording = False
        self.rover.measure.previous = None
        print("E-STOP held. Hand-flip the rover, set it down, clear the area, then press Enter.", flush=True)

        def confirmed():
            if not select.select([stdin], [], [], 0)[0]:
                return False
            if not stdin.readline():
                raise StepError("operator input closed during hand flip")
            return True

        self.wait(confirmed, "operator hand flip confirmation")
        self.release()
        result["inverted_after_flip"] = self.rover.drive.get("inverted")
        self.rover.path_recording = True
        return self.home()

    def driving_step(self, args, result, stdin):
        r = self.rover
        self.wait(lambda: r.pose() and r.good_sensors() and r.fresh("mission")
                  and r.mission.get("nav_ready") is True and r.mission.get("home"),
                  "live sensors, map pose, Nav2 and mission home",
                  deadline=self.clock() + CONTROL_WAIT_S)
        result["home_xy_m"] = r.mission["home"][:2]
        result["battery_start_cell_v"] = self.wait(
            self.battery, "fresh battery voltage", deadline=self.clock() + CONTROL_WAIT_S)
        if args.step == "G" and not stdin.isatty():
            raise StepError("step G requires an interactive SSH terminal (ssh -t)")
        self.release()
        if args.step in ("D", "E", "G"):
            start = r.pose()
            if start is None:
                raise StepError("map pose lost before outbound goal")
            goal = relative_goal(start, args.x)
            result["outbound_goal_xy_m"] = [goal["x"], goal["y"]]
            self.finish(self.command(goal), "goal")
            pose = r.pose()
            result["outbound_error_m"] = math.dist(pose[:2], result["outbound_goal_xy_m"]) if pose else None
            if args.step == "G":
                terminal = self.hand_flip(stdin, result)
                result["retrace_completed"] = terminal.get("detail") == "home reached via retrace"
                if not result["retrace_completed"] or not (
                    result["inverted_before_flip"] is False and result["inverted_after_flip"] is True
                ):
                    raise StepError("G requires an upright-to-inverted landing and a completed breadcrumb retrace")
            else:
                terminal = self.home()
        elif args.step == "F":
            terminal, result["early_return"] = self.explore_home(args.seconds)
        else:
            until = self.clock() + args.seconds
            result["loops_completed"] = 0
            while True:
                terminal, early = self.explore_home(min(args.leg_seconds, max(0., until - self.clock())))
                result["loops_completed"] += 1
                self.parked_battery()
                if self.clock() >= until:
                    break
                if early:
                    raise StepError("autonomy returned early during endurance; see mission status")
        result["mission_terminal"] = dict(terminal)


def empty_result(step):
    return {"step": step, "success": False, "error": None, "cleanup_error": None,
            "battery_start_cell_v": None, "battery_end_cell_v": None, "final_error_m": None,
            "estop_and_cancel_confirmed": False,
            **Measurements().report(0)}


def run_step(args, rover, stop, interrupted, *, clock=time.monotonic, stdin=sys.stdin):
    """Run with a single cleanup path, including failed admission and interrupts."""
    steps = Steps(rover, stop, interrupted, clock)
    result = empty_result(args.step)
    began_at = clock()
    deadline = began_at + args.timeout
    try:
        steps.deadline = deadline
        if args.step == "preflight":
            service = subprocess.run(["systemctl", "is-active", SERVICE], capture_output=True, text=True,
                                     timeout=5, check=False)
            result["service"] = service.stdout.strip() or service.stderr.strip()
            result["service_active"] = service.returncode == 0 and service.stdout.strip() == "active"
        else:
            steps.hold(cancel=True)
        began_at = clock()
        rover.measure = Measurements()
        if args.step in MOTION:
            steps.driving_step(args, result, stdin)
        else:
            run_diagnostic(args, steps, result)
        result["success"] = True
    except (Exception, KeyboardInterrupt) as error:
        result["error"] = str(error) or type(error).__name__
    finally:
        ended_at = clock()
        result.setdefault("mission_terminal", dict(rover.mission) if rover.mission is not None else None)
        # Restore the hold before computing diagnostics or collecting journal logs.
        samples, rover.measure = rover.measure, None
        steps.deadline = math.inf
        try:
            steps.hold(cancel=True, cleanup=True)
            result["estop_and_cancel_confirmed"] = True
        except Exception as error:
            result["success"] = False
            result["cleanup_error"] = str(error)
        result.update((samples or Measurements()).report(ended_at - began_at))
        result["battery_end_cell_v"] = steps.battery()
        if "home_xy_m" in result and (pose := rover.pose()) is not None:
            result["final_error_m"] = math.dist(pose[:2], result["home_xy_m"])
    return result


def run_diagnostic(args, steps, result):
    r = steps.rover
    result["battery_start_cell_v"] = steps.battery()
    end = steps.clock() + args.seconds
    frames, previous = [], None
    while steps.clock() < end:
        steps.tick(steps.deadline, args.step, check_lease=args.step != "preflight")
        if args.step == "floor" and len(frames) < 6 and r.image is not None and r.info is not None:
            image = r.image
            stamp = stamp_s(image.header.stamp)
            if previous is not None and stamp < previous + 0.5:
                continue
            tf = r.transform("base_link", image.header.frame_id, image.header.stamp)
            if tf is not None:
                frames.append(depth_points(image, r.info, tf.transform))
                previous = stamp
    if args.step == "preflight":
        result["nodes"] = sorted({f"{ns.rstrip('/')}/{name}" for name, ns in r.node.get_node_names_and_namespaces()})
        depth = r.depth if r.fresh("depth") else {}
        result["depth_backend"] = depth.get("depth_backend")
        result["depth_status"] = depth
        result["estop"] = r.drive.get("estop") if r.fresh("drive") else None
        result["battery_start_cell_v"] = steps.battery()
        if result["battery_start_cell_v"] is None:
            raise StepError("fresh parked battery voltage unavailable")
        if result["battery_start_cell_v"] < PARKED_CELL_MIN:
            raise StepError(f"parked battery is below {PARKED_CELL_MIN:.2f} V/cell")
        if (not result["service_active"] or result["estop"] is not True
                or not result["depth_backend"] or depth.get("ok") is not True
                or not r.good_sensors() or any(r.measure.count[topic] < 2 for topic in SENSORS)):
            raise StepError("parked preflight failed; see service, E-STOP, depth and sensor fields")
    elif args.step == "floor":
        import numpy as np

        if len(frames) < 2:
            raise StepError("insufficient depth frames with matching camera transforms")
        report = floor_plane(np.concatenate(frames))
        report["frames"] = len(frames)
        radius = r.drive.get("wheel_radius") if r.fresh("drive") else None
        if type(radius) in (float, int) and math.isfinite(radius) and radius > 0:
            report["expected_floor_below_base_m"] = radius
            report["height_error_m"] = radius - report["floor_below_base_m"]
        result["floor"] = report
    else:
        result["costmaps"] = {}
        result["depth_marks"] = {topic: r.marks.get(topic) for topic in MARKS}
        for topic in COSTMAPS:
            grid = r.grids.get(topic)
            pose = r.pose(grid.header.frame_id) if grid is not None else None
            if pose is None:
                raise StepError(f"{topic} or robot pose in its frame is unavailable")
            age = r.now_s() - stamp_s(grid.header.stamp)
            if not -0.1 <= age < FRESH_S:
                raise StepError(f"{topic} is stale ({age:.2f} s)")
            drawing, spacing = ascii_costmap(grid, pose, args.radius)
            result["costmaps"][topic] = {"frame": grid.header.frame_id, "spacing_m": spacing,
                                         "age_s": age, "ascii": drawing}
            print(f"{topic} in {grid.header.frame_id}, {spacing:.3f} m/character\n{drawing}", flush=True)


def number(value):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("expected a positive finite number")
    return result


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="step", required=True)
    for name, help_text in (
        ("preflight", "park, verify telemetry and check battery"),
        ("D", "drive X metres forward relative to the robot, then home"),
        ("E", "drive X metres forward past the placed obstacle, then home"),
        ("F", "explore for N seconds, then home"),
        ("G", "drive X metres, hold for a hand flip, then return home"),
        ("H", "repeat explore and return legs for an endurance interval"),
        ("floor", "fit the observed floor plane while parked"),
        ("costmap", "dump local and global occupancy around the parked robot"),
    ):
        cmd = commands.add_parser(name, help=help_text)
        cmd.add_argument("--output", type=Path, required=True, help="new JSON report path")
        cmd.add_argument("--timeout", type=number, help="overall step deadline in seconds")
        if name in ("D", "E", "G"):
            cmd.add_argument("x", type=number, metavar="X", help="outbound distance in metres")
        if name in ("preflight", "floor", "costmap", "F", "H"):
            defaults = {"preflight": 8, "floor": 6, "costmap": 6, "H": 1800}
            cmd.add_argument("--seconds", type=number, default=defaults.get(name), required=name == "F")
        if name == "H":
            cmd.add_argument("--leg-seconds", type=number, default=120)
        if name == "costmap":
            cmd.add_argument("--radius", type=number, default=1.0, help="window radius in metres")
    args = parser.parse_args(argv)
    if args.timeout is None:
        args.timeout = getattr(args, "seconds", 0) + (180 if args.step in MOTION else 30)
    return args


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    holder = argv == ["_holder"]
    args = None if holder else parse_args(argv)
    signals = []
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda signum, _frame: signals.append(signum))
    directory = runtime_dir()
    if holder:
        holder_main(directory, lambda: bool(signals))
        return 0
    with exclusive_file(directory / "runner.lock"), args.output.open("x", encoding="utf-8") as output:
        start = time.time()
        stop = StopLease(directory)
        rclpy, node = None, None
        try:
            # Park even if telemetry setup fails.
            try:
                stop.send(b"C")
            except (OSError, StepError):
                if args.step != "preflight":
                    raise
            rclpy, node = start_ros("vehicle_steps")
            rover = Rover(rclpy, node, args.step)
            result = run_step(args, rover, stop, lambda: bool(signals))
        except (Exception, KeyboardInterrupt) as error:
            result = empty_result(args.step)
            result["error"] = str(error) or type(error).__name__
            try:
                stop.send(b"C")
            except (OSError, StepError) as cleanup_error:
                result["cleanup_error"] = str(cleanup_error)
        finally:
            stop.close()
            if node is not None:
                node.destroy_node()
                rclpy.try_shutdown()
        result["started_at"] = datetime.fromtimestamp(start, timezone.utc).isoformat()
        result["journal_counts"], result["journal_error"] = journal_counts(start, time.time())
        if signals:
            result.update(success=False, signal=signal.Signals(signals[0]).name)
        json.dump(result, output, indent=2, allow_nan=False)
        output.write("\n")
    status = "PASS" if result["success"] else "FAIL"
    ages = ",".join(f"{topic}={stats['age_p50_s']}/{stats['age_p90_s']}"
                    for topic, stats in result["sensors"].items())
    error = " ".join((result.get("cleanup_error") or result.get("error") or "").split())
    print(f"{args.step} {status} time_s={result.get('time_s', 0):.1f} "
          f"path_m={result.get('path_length_m')} final_error_m={result.get('final_error_m')} "
          f"stop_fraction={result.get('stop_time_fraction')} "
          f"speed_min/max_mps={result['min_speed_mps']}/{result['max_speed_mps']} "
          f"journal={json.dumps(result['journal_counts'], separators=(',', ':'))} "
          f"sensor_age_p50/p90_s={ages} "
          f"battery_cell_v={result.get('battery_start_cell_v')}->{result.get('battery_end_cell_v')} "
          f"report={args.output} {error}", flush=True)
    return 128 + signals[0] if signals else int(not result["success"])


if __name__ == "__main__":
    raise SystemExit(main())
