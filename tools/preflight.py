#!/usr/bin/env python3
"""Pre-drive preflight, run ON the rover (ROS 2 Humble, rclpy). Read-only.

Samples the live graph for --seconds (default 10), prints one PASS/FAIL table
and exits 1 if any check fails. It only subscribes, reads TF and calls the
lifecycle get_state services. It never publishes a command, never touches the
E-STOP and never changes a parameter.

    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
    python3 tools/preflight.py [--seconds 10] [--expect upright|inverted]

The evaluation (`evaluate`) is pure: it takes a `Samples` record and returns
results, so tools/test_preflight.py runs it without ROS. Topic names, JSON
fields and node names come from ros2_ws/src (see docs/03_setup.md, preflight).
"""
import argparse
import json
import math
import os
import shutil
import sys
import time
from dataclasses import dataclass, field

# Thresholds. Each has a one-line reason; the nominal rates come from the code.
RATE_MIN_HZ = {
    "/scan": 8.0,                              # STL-27L turns at 10 Hz; below 8 the monitor and SLAM starve
    "/scan_upright": 8.0,                      # derived from /scan, feeds both costmaps and the collision monitor
    "/imu/mpu/data_raw": 150.0,                # MPU-9250 FIFO at 200 Hz (rover_imu SAMPLE_HZ); the ESKF needs it
    "/camera/camera/depth/image_rect_raw": 12.0,  # D455 depth profile is 15 fps (rover.yaml camera_fps)
    "/depth/collision": 8.0,                   # native depth pipeline runs at 10 Hz (depth.yaml process_hz)
    "/rover/drive_status": 4.0,                # drive node publishes at 5 Hz; mission drops drive after 1 s
    "/rover/battery": 8.0,                     # Pico bridge publishes at 10 Hz; the drive battery guard needs fresh data
}
MAP_ODOM_MIN_HZ = 8.0       # per-run bar in the team brief; slam.yaml publishes at 20 Hz
ODOM_BASE_MIN_HZ = 10.0     # estimator pose feeds the controller; well under its nominal rate
TF_MAX_AGE_S = 0.5          # a transform older than this means the producer has stalled
TF_FUTURE_S = 0.2           # stamps further ahead than this mean a clock mismatch
MIN_CELL_V = 3.60           # loaded cell volts; cut-off is 3.3 (rover.yaml), keep margin for a full test day
MAX_DRIVE_RAW = 70          # vehicle speed cap for this build (team brief); config default is 135
MAX_DRIVE_RAW_TOL = 1.0     # status max_speed is a float; allow rounding only
STEER_TOL_DEG = 4.0         # parked, steering was aligned at start-up: wheels must read straight ahead
MIN_DISK_FREE_GIB = 10.0    # same floor as tools/preflight_rover.sh; one run with depth fills several GiB
CPU_MEAN_MAX_PCT = 65.0     # mean over the window; the 3.5-core budget of six is 58 %, leave headroom
TEMP_MAX_C = 80.0           # Orin Nano throttles from the mid 80s; keep clear of it
RECORDER_MIN_BYTES = 1      # a bag that is recording has written something
STATUS_MAX_AGE_S = 3.0      # a JSON status topic older than this is treated as missing
LIFECYCLE_NODES = ("controller_server", "planner_server", "behavior_server", "collision_monitor")
LIFECYCLE_TIMEOUT_S = 3.0   # per get_state call
LOG_ROOT = os.path.expanduser(os.environ.get("ROVER_LOG_ROOT", "~/rover-capstone/logs/runs"))

TF_MAP_ODOM = ("map", "odom")
TF_ODOM_BASE = ("odom", "base_link")
STATUS_TOPICS = ("/rover/drive_status", "/rover/mission_status", "/rover/recorder/status", "/rover/platform_status")
GIB = 1024.0 ** 3
VEL_TO_RADS = 0.229 * 2.0 * math.pi / 60.0   # rover_drive/cpp/swerve.hpp vel_to_rads (XH430 goal velocity unit)


@dataclass
class Samples:
    """Everything the checks need. Times are monotonic seconds."""
    window_s: float = 10.0
    end_t: float = 0.0
    arrivals: dict = field(default_factory=dict)       # topic -> [receive time]
    last_msg: dict = field(default_factory=dict)       # JSON status topic -> (receive time, dict)
    battery_cell_v: list = field(default_factory=list)  # cell_v from /rover/battery with status ok
    tf_arrivals: dict = field(default_factory=dict)    # (parent, child) -> [receive time]
    tf_age_s: dict = field(default_factory=dict)       # (parent, child) -> now - newest stamp, seconds
    lifecycle: dict = field(default_factory=dict)      # node -> label or None
    map_info: tuple = None                             # (width, height, known cells) of the newest /map
    flip: dict = None                                  # {"state": int, "inverted": bool}
    recorder_bytes: list = field(default_factory=list)  # bytes from /rover/recorder/status, in order
    platform: list = field(default_factory=list)       # /rover/platform_status dicts in the window
    disk_free_bytes: float = None                      # fallback when platform status has no log disk


@dataclass
class Result:
    name: str
    ok: bool
    detail: str


def rate_hz(times):
    if len(times) < 2 or times[-1] <= times[0]:
        return 0.0
    return (len(times) - 1) / (times[-1] - times[0])


def _stale(times, end_t, min_hz):
    """True when the stream stopped before the window ended."""
    return not times or end_t - times[-1] > max(1.0, 3.0 / min_hz)


def check_rate(name, times, min_hz, end_t):
    hz = rate_hz(times)
    if _stale(times, end_t, min_hz):
        return Result(name, False, f"{hz:.1f} Hz, stalled or silent (need >= {min_hz:g})")
    return Result(name, hz >= min_hz, f"{hz:.1f} Hz (need >= {min_hz:g})")


def _fresh_status(s, topic):
    item = s.last_msg.get(topic)
    if not item:
        return None
    t, msg = item
    if s.end_t - t > STATUS_MAX_AGE_S or not isinstance(msg, dict):
        return None
    return msg


def evaluate(s, expect="upright"):
    """All checks as a list of Result, in table order."""
    r = []
    labels = {
        "/scan": "rate /scan (LiDAR)", "/scan_upright": "rate /scan_upright",
        "/imu/mpu/data_raw": "rate IMU", "/camera/camera/depth/image_rect_raw": "rate D455 depth image",
        "/depth/collision": "rate /depth/collision", "/rover/drive_status": "rate drive status",
        "/rover/battery": "rate battery",
    }
    for topic, hz in RATE_MIN_HZ.items():
        r.append(check_rate(labels[topic], s.arrivals.get(topic, []), hz, s.end_t))

    # Battery
    if not s.battery_cell_v:
        r.append(Result("battery cell voltage", False, "no valid /rover/battery report"))
    else:
        low = min(s.battery_cell_v)
        r.append(Result("battery cell voltage", low >= MIN_CELL_V, f"min {low:.2f} V/cell (need >= {MIN_CELL_V:.2f})"))

    # TF
    for key, min_hz, label in ((TF_MAP_ODOM, MAP_ODOM_MIN_HZ, "TF map->odom"),
                               (TF_ODOM_BASE, ODOM_BASE_MIN_HZ, "TF odom->base_link")):
        times, age = s.tf_arrivals.get(key, []), s.tf_age_s.get(key)
        hz = rate_hz(times)
        if age is None or not times:
            r.append(Result(label, False, "transform not available"))
            continue
        fresh = -TF_FUTURE_S <= age <= TF_MAX_AGE_S
        ok = fresh and hz >= min_hz and not _stale(times, s.end_t, min_hz)
        r.append(Result(label, ok, f"{hz:.1f} Hz (need >= {min_hz:g}), age {age:.2f} s (need <= {TF_MAX_AGE_S:g})"))

    # SLAM map
    if s.map_info is None:
        r.append(Result("SLAM publishing /map", False, "no /map message"))
    else:
        w, h, known = s.map_info
        r.append(Result("SLAM publishing /map", w > 0 and h > 0 and known > 0, f"{w}x{h} cells, {known} known"))

    # Drive status
    d = _fresh_status(s, "/rover/drive_status")
    if d is None:
        for name in ("drive ready, no bus failures", "steering near commanded", "E-STOP readable and released",
                     "max_drive_raw cap"):
            r.append(Result(name, False, "no fresh /rover/drive_status"))
    else:
        failures, err, bus = d.get("bus_failures"), d.get("error"), d.get("last_bus_error")
        ok = d.get("ready") is True and failures == 0 and not err and not bus and d.get("battery_critical") is not True
        r.append(Result("drive ready, no bus failures", ok,
                        f"ready={d.get('ready')} bus_failures={failures} error={err or '-'} last_bus_error={bus or '-'} "
                        f"battery_critical={d.get('battery_critical')}"))
        r.append(_steering(d))
        estop = d.get("estop")
        r.append(Result("E-STOP readable and released", estop is False,
                        {True: "E-STOP is engaged", False: "readable, released"}.get(estop, f"unreadable ({estop!r})")))
        r.append(_cap(d))

    # Nav2 lifecycle
    for node in LIFECYCLE_NODES:
        label = s.lifecycle.get(node)
        r.append(Result(f"lifecycle {node}", label == "active", f"state {label or 'no answer'}"))

    # Mission
    m = _fresh_status(s, "/rover/mission_status")
    if m is None:
        r.append(Result("mission node ready", False, "no fresh /rover/mission_status"))
    else:
        ok = m.get("nav_ready") is True and m.get("drive_ready") is True and m.get("state") == "IDLE"
        r.append(Result("mission node ready", ok,
                        f"state={m.get('state')} nav_ready={m.get('nav_ready')} drive_ready={m.get('drive_ready')} "
                        f"estop={m.get('estop')}"))

    # Flip
    f = s.flip
    want_inv = expect == "inverted"
    if f is None:
        r.append(Result(f"flip state {expect}", False, "no /rover/flip_state"))
    else:
        want_state = 1 if want_inv else 0
        ok = f.get("state") == want_state and bool(f.get("inverted")) == want_inv
        r.append(Result(f"flip state {expect}", ok, f"state={f.get('state')} inverted={f.get('inverted')}"))

    r.append(_disk(s))
    r.append(_recorder(s))
    r.extend(_platform(s))
    return r


def _steering(d):
    angles = d.get("steer_deg")
    if not isinstance(angles, dict) or len(angles) != 4:
        return Result("steering near commanded", False, "steer_deg missing from drive status")
    worst = max(abs(float(v)) for v in angles.values())
    ok = (worst <= STEER_TOL_DEG and d.get("steering_aligning") is not True and d.get("steering_blocked") is not True)
    return Result("steering near commanded", ok,
                  f"worst {worst:.1f} deg from straight (need <= {STEER_TOL_DEG:g}), "
                  f"aligning={d.get('steering_aligning')} blocked={d.get('steering_blocked')}")


def _cap(d):
    speed, radius = d.get("max_speed"), d.get("wheel_radius")
    try:
        raw = float(speed) / (VEL_TO_RADS * float(radius))
    except (TypeError, ValueError, ZeroDivisionError):
        return Result("max_drive_raw cap", False, f"max_speed/wheel_radius unreadable ({speed!r}, {radius!r})")
    ok = abs(raw - MAX_DRIVE_RAW) <= MAX_DRIVE_RAW_TOL
    return Result("max_drive_raw cap", ok, f"effective {raw:.1f} (need {MAX_DRIVE_RAW}), max_speed {float(speed):.3f} m/s")


def _disk(s):
    free = None
    for p in reversed(s.platform):
        value = (p.get("log_disk") or {}).get("free_bytes") if isinstance(p, dict) else None
        if isinstance(value, (int, float)):
            free = float(value)
            break
    if free is None:
        free = s.disk_free_bytes
    if free is None:
        return Result("disk free (log partition)", False, "free space unknown")
    return Result("disk free (log partition)", free / GIB >= MIN_DISK_FREE_GIB,
                  f"{free / GIB:.1f} GiB free (need >= {MIN_DISK_FREE_GIB:g})")


def _recorder(s):
    rec = _fresh_status(s, "/rover/recorder/status")
    if rec is None:
        return Result("run recorder writing a bag", False, "no fresh /rover/recorder/status")
    size = s.recorder_bytes
    grew = len(size) >= 2 and size[-1] > size[0]
    ok = (rec.get("status") == "recording" and rec.get("active") is True and not rec.get("error")
          and (size[-1] if size else 0) >= RECORDER_MIN_BYTES and grew)
    return Result("run recorder writing a bag", ok,
                  f"status={rec.get('status')} active={rec.get('active')} bytes={size[-1] if size else 0} "
                  f"growth={size[-1] - size[0] if len(size) >= 2 else 0} error={rec.get('error') or '-'}")


def _platform(s):
    rows = [p for p in s.platform if isinstance(p, dict)]
    if not rows:
        return [Result("CPU load", False, "no /rover/platform_status"), Result("temperature", False, "no /rover/platform_status")]
    means = []
    for p in rows:
        cores = [v for v in (p.get("cpu_pct_by_core") or {}).values() if isinstance(v, (int, float))]
        if cores:
            means.append(sum(cores) / len(cores))
    if means:
        mean = sum(means) / len(means)
        cpu = Result("CPU load", mean <= CPU_MEAN_MAX_PCT, f"mean {mean:.0f} % over {len(means)} samples (need <= {CPU_MEAN_MAX_PCT:g})")
    else:
        cpu = Result("CPU load", False, "no CPU figures in platform status")
    temps = [v for p in rows for v in (p.get("temperature_c") or {}).values() if isinstance(v, (int, float))]
    throttled = any(p.get("reported_throttling") is True for p in rows)
    if temps:
        hot = max(temps)
        temp = Result("temperature", hot <= TEMP_MAX_C and not throttled,
                      f"max {hot:.0f} C (need <= {TEMP_MAX_C:g}), throttling={'yes' if throttled else 'no'}")
    else:
        temp = Result("temperature", False, "no temperature in platform status")
    return [cpu, temp]


def format_table(results):
    width = max(len(x.name) for x in results)
    lines = [f"{'CHECK':<{width}}  RESULT  DETAIL", "-" * (width + 40)]
    for x in results:
        lines.append(f"{x.name:<{width}}  {'PASS' if x.ok else 'FAIL':<6}  {x.detail}")
    failed = [x.name for x in results if not x.ok]
    lines.append("-" * (width + 40))
    lines.append("OVERALL: PASS" if not failed else f"OVERALL: FAIL ({len(failed)}): " + ", ".join(failed))
    return "\n".join(lines)


def exit_code(results):
    return 0 if results and all(x.ok for x in results) else 1


# ---------------------------------------------------------------- ROS side ---

def collect(seconds):
    """Subscribe, read TF, query lifecycle states. Publishes nothing."""
    import rclpy
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Image, Imu, LaserScan, PointCloud2
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException, TransformListener
    from rover_interfaces.msg import FlipState

    rclpy.init()
    node = rclpy.create_node("rover_preflight_check", enable_rosout=False, start_parameter_services=False)
    s = Samples(window_s=seconds)
    mono = time.monotonic

    def stamp(topic):
        s.arrivals.setdefault(topic, []).append(mono())

    def sub(msg_type, topic, qos=qos_profile_sensor_data, cb=None):
        node.create_subscription(msg_type, topic, cb or (lambda m, t=topic: stamp(t)), qos)

    sub(LaserScan, "/scan")
    sub(LaserScan, "/scan_upright")
    sub(Imu, "/imu/mpu/data_raw")
    sub(Image, "/camera/camera/depth/image_rect_raw")
    sub(PointCloud2, "/depth/collision")

    def on_battery(m):
        stamp("/rover/battery")
        try:
            data = json.loads(m.data)
            if data.get("status") == "ok":
                s.battery_cell_v.append(float(data["battery"]["cell_v"]))
        except (ValueError, KeyError, TypeError, AttributeError):
            pass

    def on_json(topic):
        def cb(m):
            if topic == "/rover/drive_status":
                stamp(topic)
            try:
                data = json.loads(m.data)
            except ValueError:
                return
            s.last_msg[topic] = (mono(), data)
            if topic == "/rover/recorder/status" and isinstance(data, dict) and isinstance(data.get("bytes"), (int, float)):
                s.recorder_bytes.append(data["bytes"])
            if topic == "/rover/platform_status":
                s.platform.append(data)
        return cb

    sub(String, "/rover/battery", cb=on_battery)
    for topic in STATUS_TOPICS:
        sub(String, topic, qos=10, cb=on_json(topic))

    def on_tf(m):
        for t in m.transforms:
            key = (t.header.frame_id.lstrip("/"), t.child_frame_id.lstrip("/"))
            if key in (TF_MAP_ODOM, TF_ODOM_BASE):
                s.tf_arrivals.setdefault(key, []).append(mono())

    node.create_subscription(TFMessage, "/tf", on_tf, 100)

    def on_map(m):
        s.map_info = (m.info.width, m.info.height, sum(1 for v in m.data if v >= 0))

    node.create_subscription(OccupancyGrid, "/map", on_map,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(FlipState, "/rover/flip_state",
                             lambda m: setattr(s, "flip", {"state": int(m.state), "inverted": bool(m.inverted)}), 10)

    tf = Buffer()
    listener = TransformListener(tf, node)
    clients = {n: node.create_client(GetState, f"/{n}/get_state") for n in LIFECYCLE_NODES}

    deadline = mono() + seconds
    while mono() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    s.end_t = mono()

    for key in (TF_MAP_ODOM, TF_ODOM_BASE):
        try:
            transform = tf.lookup_transform(key[0], key[1], Time())
            s.tf_age_s[key] = (node.get_clock().now().nanoseconds - Time.from_msg(transform.header.stamp).nanoseconds) / 1e9
        except TransformException:
            pass
    listener.unregister()

    for name, client in clients.items():
        if not client.wait_for_service(timeout_sec=1.0):
            s.lifecycle[name] = None
            continue
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=LIFECYCLE_TIMEOUT_S)
        s.lifecycle[name] = future.result().current_state.label if future.done() and future.result() else None

    if s.disk_free_bytes is None:
        probe = LOG_ROOT
        while not os.path.exists(probe) and probe != os.path.dirname(probe):
            probe = os.path.dirname(probe)
        try:
            s.disk_free_bytes = float(shutil.disk_usage(probe).free)
        except OSError:
            pass
    node.destroy_node()
    rclpy.try_shutdown()
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description="Read-only rover preflight; exits 1 on any FAIL.")
    ap.add_argument("--seconds", type=float, default=10.0, help="sampling window (default 10)")
    ap.add_argument("--expect", choices=("upright", "inverted"), default="upright", help="expected flip state")
    args = ap.parse_args(argv)
    if args.seconds < 3:
        ap.error("--seconds must be at least 3 so rates can be judged")
    t0 = time.monotonic()
    results = evaluate(collect(args.seconds), expect=args.expect)
    print(format_table(results))
    print(f"({time.monotonic() - t0:.0f} s)")
    return exit_code(results)


if __name__ == "__main__":
    sys.exit(main())
