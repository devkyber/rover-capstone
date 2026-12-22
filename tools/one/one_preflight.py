#!/usr/bin/env python3
"""S27 S7c preflight adapted to One, run ON the rover (ROS 2 Humble, rclpy). Read-only.

Samples the live graph for --seconds (default 10), prints one PASS/FAIL table
and exits 1 if any check fails. It reads ROS, host, release and recorder
evidence without publishing commands or changing parameters/E-STOP. Queries
share the sample window; a 115 s Linux watchdog bounds the entire check.

    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
    python3 tools/one/one_preflight.py [--seconds 10] [--expect upright|inverted]

The evaluation (`evaluate`) is pure: it takes a `Samples` record and returns
results, so tools/one/test_kit.py runs it without ROS. Topic names, JSON
fields and node names come from ros2_ws/src (see docs/03_setup.md, preflight).
"""
import argparse
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path
from dataclasses import dataclass, field

# Thresholds. Each has a one-line reason; the nominal rates come from the code.
RATE_MIN_HZ = {
    "/scan": 8.0,                              # D800 turns at 10 Hz; below 8 the monitor and SLAM starve
    "/scan_upright": 8.0,                      # derived from /scan, feeds pilot and the collision monitor
    "/imu/mpu/data_raw": 150.0,                # MPU-9250 FIFO at 200 Hz (rover_imu SAMPLE_HZ); the ESKF needs it
    "/camera/camera/depth/image_rect_raw": 12.0,  # D455 depth profile is 15 fps (rover.yaml camera_fps)
    "/depth/collision": 8.0,                   # native depth pipeline runs at 10 Hz (depth.yaml process_hz)
    "/rover/drive_status": 4.0,                # drive node publishes at 5 Hz; mission drops drive after 1 s
    "/rover/battery": 8.0,                     # Pico bridge publishes at 10 Hz; the drive battery guard needs fresh data
}
MAP_ODOM_MIN_HZ = 8.0       # per-run bar in the team brief; one update per valid scan
ODOM_BASE_MIN_HZ = 10.0     # estimator pose feeds the controller; well under its nominal rate
TF_MAX_AGE_S = 0.5          # a transform older than this means the producer has stalled
TF_FUTURE_S = 0.2           # stamps further ahead than this mean a clock mismatch
MIN_CELL_V = 3.60           # loaded cell volts; cut-off is 3.3 (rover.yaml), keep margin for a full test day
MAX_DRIVE_RAW = 70          # vehicle speed cap for this build (team brief); required readback
STEER_TOL_DEG = 4.0         # feedback must agree with the held setpoints, including sideways parking
MIN_DISK_FREE_GIB = 10.0    # same floor as tools/preflight_rover.sh; one run with depth fills several GiB
CPU_MEAN_MAX_PCT = 65.0     # mean over the window; the 3.5-core budget of six is 58 %, leave headroom
TEMP_MAX_C = 80.0           # Orin Nano throttles from the mid 80s; keep clear of it
RECORDER_MIN_BYTES = 1      # a bag that is recording has written something
STATUS_MAX_AGE_S = 3.0      # a JSON status topic older than this is treated as missing
LIFECYCLE_NODES = ("velocity_smoother", "collision_monitor")
LOG_ROOT = os.path.expanduser(os.environ.get("ROVER_LOG_ROOT", "~/rover-capstone/logs/one"))

TF_MAP_ODOM = ("map", "odom")
TF_ODOM_BASE = ("odom", "base_link")
STATUS_TOPICS = ("/rover/drive_status", "/rover/mission_status", "/rover/recorder/status", "/rover/platform_status")
HEALTH_TOPICS = ("/imu/mpu/status", "/rover/lidar_status", "/rover/depth_status")
PILOT_TOPIC = "/rover/mission_status"
SENSOR_MAX_AGE_S = 0.5      # capture and steering feedback must reach live consumers
MIN_RAM_AVAILABLE = 512 * 1024**2
PREFLIGHT_LIMIT_S = 115.0   # leaves 5 s for reporting before the two-minute bar
GIB = 1024.0 ** 3
VEL_TO_RADS = 0.229 * 2.0 * math.pi / 60.0   # rover_drive/cpp/swerve.hpp vel_to_rads (XH430 goal velocity unit)
def tf_observation_age(key, stamp_age, offset_s=None):
    if key != TF_MAP_ODOM:
        return stamp_age
    if type(offset_s) not in (int, float) or not math.isfinite(offset_s) or offset_s < 0:
        return math.inf
    return stamp_age + offset_s


def status_qos(topic, sensor_qos):
    return sensor_qos


@dataclass
class Samples:
    """Everything the checks need. Times are monotonic seconds."""
    window_s: float = 10.0
    end_t: float = 0.0
    arrivals: dict = field(default_factory=dict)       # topic -> [receive time]
    last_msg: dict = field(default_factory=dict)       # JSON status topic -> (receive time, dict)
    battery_cell_v: list = field(default_factory=list)  # cell_v from /rover/battery with status ok
    battery_valid_at: float = None                    # receipt of latest finite, valid cell voltage
    tf_arrivals: dict = field(default_factory=dict)    # (parent, child) -> [receive time]
    tf_age_s: dict = field(default_factory=dict)       # (parent, child) -> now - newest stamp, seconds
    map_odom_offset_s: float = 0.  # capture-stamped TF
    lifecycle: dict = field(default_factory=dict)      # node -> label or None
    map_info: tuple = None                             # (width, height, known cells) of the newest /map
    flip: dict = None                                  # {"state": int, "inverted": bool}
    flip_received_t: float = None
    flip_age_s: float = None                           # capture age at receipt
    recorder_bytes: list = field(default_factory=list)  # bytes from /rover/recorder/status, in order
    platform: list = field(default_factory=list)       # /rover/platform_status dicts in the window
    disk_free_bytes: float = None                      # fallback when platform status has no log disk
    drive_cap_raw: int = None                          # exact /drive parameter readback
    capture_ages: dict = field(default_factory=dict)    # ROS receive time - header stamp
    health: dict = field(default_factory=dict)          # JSON reports within the window
    runtime_faults: list = field(default_factory=list)
    wheel_feedback: list = field(default_factory=list) # (receive time, name -> hardware error bits)
    steering_feedback: list = field(default_factory=list) # (receive time, capture age, name -> radians)
    pilot: list = field(default_factory=list)
    polygons: dict = field(default_factory=dict)
    monitor_hull: tuple = ()


@dataclass
class Result:
    name: str
    ok: bool
    detail: str


class PreflightTimeout(Exception):
    """Only the top-level reporter handles the wall-clock watchdog."""


def rate_hz(times):
    if len(times) < 2 or times[-1] <= times[0]:
        return 0.0
    return (len(times) - 1) / (times[-1] - times[0])


def _stale(times, end_t, min_hz):
    """True when the stream stopped before the window ended."""
    return not times or end_t - times[-1] > max(1.0, 3.0 / min_hz)


def check_rate(name, times, min_hz, end_t, window_s=10.0):
    start = end_t - window_s
    valid = window_s > 0 and all(_number(t) for t in times)
    samples = sorted(t for t in times if start <= t <= end_t) if valid else []
    # Count over the entire window, including silent startup/tail periods.
    hz = len(samples) / window_s if valid else 0.0
    boundaries = [start, *samples, end_t]
    gap = max(b-a for a, b in zip(boundaries, boundaries[1:]))
    limit = max(1.0, 3.0 / min_hz)
    return Result(name, bool(samples) and hz >= min_hz and gap <= limit,
                  f"{hz:.1f} Hz over {window_s:g} s (need >= {min_hz:g}), max gap {gap:.2f} s (limit {limit:g})")


def _fresh_status(s, topic):
    item = s.last_msg.get(topic)
    if not item:
        return None
    t, msg = item
    if not _number(t) or not 0 <= s.end_t - t <= STATUS_MAX_AGE_S or not isinstance(msg, dict):
        return None
    return msg


def evaluate(s, expect="upright", expected_cap=MAX_DRIVE_RAW):
    """All checks as a list of Result, in table order."""
    r = []
    labels = {
        "/scan": "rate /scan (LiDAR)", "/scan_upright": "rate /scan_upright",
        "/imu/mpu/data_raw": "rate IMU", "/camera/camera/depth/image_rect_raw": "rate D455 depth image",
        "/depth/collision": "rate /depth/collision", "/rover/drive_status": "rate drive status",
        "/rover/battery": "rate battery",
    }
    for topic, hz in RATE_MIN_HZ.items():
        r.append(check_rate(labels[topic], s.arrivals.get(topic, []), hz, s.end_t, s.window_s))

    # Battery
    if (not s.battery_cell_v or not _number(s.battery_cell_v[-1])
            or not _number(s.battery_valid_at) or not 0 <= s.end_t - s.battery_valid_at <= SENSOR_MAX_AGE_S):
        r.append(Result("battery cell voltage", False, "no fresh valid /rover/battery voltage"))
    else:
        latest = s.battery_cell_v[-1]
        r.append(Result("battery cell voltage", latest >= MIN_CELL_V, f"latest valid {latest:.2f} V/cell (need >= {MIN_CELL_V:.2f})"))

    # TF
    for key, min_hz, label in ((TF_MAP_ODOM, MAP_ODOM_MIN_HZ, "TF map->odom"),
                               (TF_ODOM_BASE, ODOM_BASE_MIN_HZ, "TF odom->base_link")):
        times, age = s.tf_arrivals.get(key, []), s.tf_age_s.get(key)
        if age is None or not times:
            r.append(Result(label, False, "transform not available"))
            continue
        age = tf_observation_age(key, age, s.map_odom_offset_s)
        fresh = _number(age) and -TF_FUTURE_S <= age <= TF_MAX_AGE_S
        rate = check_rate(label, times, min_hz, s.end_t, s.window_s)
        r.append(Result(label, fresh and rate.ok, f"{rate.detail}; observation age {age:.2f} s (need <= {TF_MAX_AGE_S:g})"))

    # SLAM map
    if s.map_info is None:
        r.append(Result("pilot publishing /map", False, "no /map message"))
    else:
        w, h, known = s.map_info
        r.append(Result("pilot publishing /map", w > 0 and h > 0 and known > 0, f"{w}x{h} cells, {known} known"))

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
        steering = _steering(d)
        if s.steering_feedback:
            received, _, angles = s.steering_feedback[-1]
            if _number(received) and set(angles) == {"FL", "FR", "RL", "RR"} and all(map(_number, angles.values())):
                actual = _steering({**d, "steer_deg": {k: math.degrees(v) for k, v in angles.items()}})
                steering = Result(steering.name, steering.ok and actual.ok,
                                  steering.detail + "; wheel feedback: " + actual.detail)
        r.append(steering)
        estop = d.get("estop")
        r.append(Result("E-STOP readable and released", estop is False,
                        {True: "E-STOP is engaged", False: "readable, released"}.get(estop, f"unreadable ({estop!r})")))
        r.append(_cap(d, expected_cap, s.drive_cap_raw, require_readback=True))

    # Nav2 lifecycle
    for node in LIFECYCLE_NODES:
        label = s.lifecycle.get(node)
        r.append(Result(f"lifecycle {node}", label == "active", f"state {label or 'no answer'}"))

    # Mission
    m = _fresh_status(s, "/rover/mission_status")
    if m is None:
        r.append(Result("mission node ready", False, "no fresh /rover/mission_status"))
    else:
        ok = (m.get("nav_ready") is True and m.get("drive_ready") is True
              and m.get("state") in {"IDLE", "DONE", "CANCELLED"} and m.get("estop") is not True)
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
        fresh = (_number(s.flip_received_t) and _number(s.flip_age_s)
                 and 0 <= s.end_t - s.flip_received_t <= SENSOR_MAX_AGE_S
                 and -TF_FUTURE_S <= s.flip_age_s + s.end_t - s.flip_received_t <= SENSOR_MAX_AGE_S)
        ok = fresh and f.get("state") == want_state and f.get("inverted") is want_inv
        receipt_age = s.end_t - s.flip_received_t if _number(s.flip_received_t) else None
        r.append(Result(f"flip state {expect}", ok,
                        f"state={f.get('state')} inverted={f.get('inverted')} receipt_age={receipt_age} s capture_age_at_receipt={s.flip_age_s} s"))

    r.append(_disk(s))
    r.append(_recorder(s))
    r.extend(_platform(s))
    r.extend(_acquisition(s))
    r.extend(pilot_checks(s))
    return r


def _steering(d):
    angles = d.get("steer_deg")
    held = d.get("steer_command_deg")
    wheels = {"FL", "FR", "RL", "RR"}
    if (not isinstance(angles, dict) or not isinstance(held, dict)
            or set(angles) != wheels or set(held) != wheels
            or not all(type(v) in (float, int) and math.isfinite(v) for v in (*angles.values(), *held.values()))):
        return Result("steering near commanded", False,
                      "measured/held steer_deg/steer_command_deg unavailable; fresh feedback alone cannot certify command agreement")
    worst = max(abs(angles[k] - held[k]) for k in wheels)
    ok = worst <= STEER_TOL_DEG and not d.get("steering_aligning") and not d.get("steering_blocked")
    return Result("steering near commanded", ok,
                  f"worst {worst:.1f} deg from held command (need <= {STEER_TOL_DEG:g}), "
                  f"aligning={d.get('steering_aligning')} blocked={d.get('steering_blocked')}")


def _number(x):
    return type(x) in (int, float) and math.isfinite(x)


def _acquisition(s):
    results = []
    for topic in ("/scan", "/scan_upright", "/imu/mpu/data_raw",
                  "/camera/camera/depth/image_rect_raw", "/depth/collision"):
        ages = s.capture_ages.get(topic, [])
        ok = bool(ages) and all(_number(a) and -TF_FUTURE_S <= a <= SENSOR_MAX_AGE_S for a in ages)
        received = s.arrivals.get(topic, [])
        latest_age = ages[-1] + s.end_t - received[-1] if ages and received else math.inf
        ok = ok and _number(latest_age) and -TF_FUTURE_S <= latest_age <= SENSOR_MAX_AGE_S
        detail = f"{len(ages)} stamps; range {min(ages):.3f}..{max(ages):.3f} s" if ages and all(map(_number, ages)) else "missing/invalid capture stamps"
        results.append(Result("capture freshness " + topic, ok, detail + f"; latest capture now {latest_age:.3f} s old"))
    for topic, counters in ((HEALTH_TOPICS[0], ("fifo_overflows",)),
                            (HEALTH_TOPICS[1], ("crc_errors",)),
                            (HEALTH_TOPICS[2], ("stale_inputs", "tf_lookup_misses"))):
        msg = _fresh_status(s, topic)
        rows = s.health.get(topic, [])
        ok = (msg is not None and len(rows) >= 2
              and all(isinstance(x, dict) and x.get("ok") is True and not x.get("error") for x in rows))
        bad = []
        for key in counters:
            values = [x.get(key) if isinstance(x, dict) else None for x in rows]
            valid = len(values) >= 2 and all(type(v) is int and v >= 0 for v in values)
            # depth_node.cpp::report resets these counters every second. MPU
            # and LiDAR counters are cumulative; historical errors may be stable.
            stable = valid and (all(v == 0 for v in values) if topic == HEALTH_TOPICS[2] else len(set(values)) == 1)
            if not stable:
                bad.append(key)
        if topic == HEALTH_TOPICS[2]:
            ok = ok and all(_number(x.get("age_s")) and 0 <= x["age_s"] <= SENSOR_MAX_AGE_S for x in rows)
        results.append(Result("driver health " + topic, ok and not bad,
                              f"ok={(msg or {}).get('ok')} error={(msg or {}).get('error')} faulty/missing counters={bad}"))
    battery = _fresh_status(s, "/rover/battery") or {}
    age = battery.get("age_ms")
    received = s.last_msg.get("/rover/battery", (s.end_t, {}))[0]
    fresh = (_number(age) and _number(received) and 0 <= age
             and 0 <= s.end_t - received and age / 1000 + s.end_t - received <= SENSOR_MAX_AGE_S)
    results.append(Result("Pico sample freshness", battery.get("status") == "ok" and fresh,
                          f"Pico age {age} ms plus receipt age (limit {SENSOR_MAX_AGE_S:g} s)"))
    results.append(Result("live deadlines and TF errors", not s.runtime_faults,
                          "; ".join(s.runtime_faults[:3]) or "no deadline/heartbeat/TF errors in sample window"))
    wheels = s.wheel_feedback
    ok = bool(wheels) and 0 <= s.end_t - wheels[-1][0] <= SENSOR_MAX_AGE_S and all(
        set(values) == {"FL", "FR", "RL", "RR"} and all(type(v) is int and v == 0 for v in values.values())
        for _, values in wheels)
    results.append(Result("motor hardware status", ok,
                          f"{len(wheels)} reports; four zero masks (Layer 0 bus/ready check also required)"))
    feedback = s.steering_feedback
    fresh = False
    if feedback:
        received, age, angles = feedback[-1]
        fresh = (0 <= s.end_t - received <= SENSOR_MAX_AGE_S and _number(age)
                 and -TF_FUTURE_S <= age + s.end_t - received <= SENSOR_MAX_AGE_S
                 and set(angles) == {"FL", "FR", "RL", "RR"} and all(map(_number, angles.values())))
    results.append(Result("steering feedback fresh", fresh,
                          "fresh four-wheel capture required; missing/stale feedback masks 88% of depth rays"))
    return results


def monitor_hull(root):
    """Load the ordered APPROACH vertices from this release. Missing evidence fails closed."""
    import yaml
    try:
        path = root / "ros2_ws/src/rover_autonomy/config/nav2.yaml"
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        flat = config["collision_monitor"]["ros__parameters"]["FootprintApproach"]["points"]
        if isinstance(flat, list) and len(flat) == 16 and all(_number(v) for v in flat):
            return tuple(zip(flat[::2], flat[1::2]))
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
        pass
    return ()


def _matches_monitor(points, expected):
    # PolygonStamped stores float32. Allow a cyclic start, preserving edges and winding.
    return len(points) == len(expected) == 8 and any(
        all(math.dist(point, expected[(i + offset) % 8]) <= 1e-6
            for i, point in enumerate(points))
        for offset in range(8))


def pilot_checks(s):
    rows = s.pilot
    elapsed = rows[-1][0] - rows[0][0] if len(rows) >= 2 else 0.
    counts = [m.get("pilot_scans") for _, m in rows]
    ages = [m.get("scan_age_s") for _, m in rows]
    times = [m.get("pilot_ms") for _, m in rows]
    rate = 0.
    if elapsed > 0 and all(type(v) is int for v in counts) and counts == sorted(counts):
        rate = (counts[-1]-counts[0])/elapsed
    ok = (rate >= RATE_MIN_HZ["/scan_upright"] and elapsed >= .7*s.window_s
          and all(_number(age) and 0 <= age < .35 for age in ages)
          and all(_number(ms) and 0 <= ms < 50 for ms in times))
    results = [Result("pilot throughput and age", ok,
                      f"{rate:.2f} Hz over {elapsed:.1f}s, latest ages {ages[-3:]}, callback ms {times[-3:]}")]
    for topic in ("/rover/pilot_footprint", "/rover/collision_footprint"):
        t, frame, points = s.polygons.get(topic, (-math.inf, "", []))
        valid = (0 <= s.end_t-t < 1.2 and frame == "base_link"
                 and all(_number(x) and _number(y) for x,y in points)
                 and {(x > 0, y > 0) for x,y in points} == {(True,True),(True,False),(False,True),(False,False)}
                 and all(abs(x) > .2 and abs(y) > .2 for x,y in points))
        if topic == "/rover/collision_footprint":
            valid = valid and _matches_monitor(points, s.monitor_hull)
        else:
            valid = valid and len(points) == 4
        results.append(Result(topic, valid, f"{frame} {points}"))
    return results


def _cap(d, expected_cap=MAX_DRIVE_RAW, readback=None, require_readback=False):
    speed, radius = d.get("max_speed"), d.get("wheel_radius")
    if not _number(speed) or not _number(radius) or radius <= 0:
        return Result("max_drive_raw cap", False, f"max_speed/wheel_radius unreadable ({speed!r}, {radius!r})")
    # Status speed is rounded to 3 decimals by Layer 0. It corroborates, but
    # cannot replace, the exact integer parameter in preflight admission.
    expected_speed = expected_cap * VEL_TO_RADS * radius
    matches = abs(speed - expected_speed) <= 0.000500000001
    exact = type(readback) is int and readback == expected_cap
    ok = 0 < expected_cap <= 70 and matches and (exact or not require_readback)
    return Result("max_drive_raw cap", ok,
                  f"parameter={readback!r} (need exactly {expected_cap:g}); max_speed={speed:.3f} m/s; "
                  + ("live parameter required" if require_readback else "status speed corroboration only"))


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
    if not rows or _fresh_status(s, "/rover/platform_status") is None:
        return [Result(name, False, "no fresh /rover/platform_status") for name in ("CPU load", "temperature", "RAM headroom")]
    means = []
    for p in rows:
        cores = [v for v in (p.get("cpu_pct_by_core") or {}).values() if _number(v)]
        if cores:
            means.append(sum(cores) / len(cores))
    if means:
        mean = sum(means) / len(means)
        cpu = Result("CPU load", mean <= CPU_MEAN_MAX_PCT, f"mean {mean:.0f} % over {len(means)} samples (need <= {CPU_MEAN_MAX_PCT:g})")
    else:
        cpu = Result("CPU load", False, "no CPU figures in platform status")
    temps = [v for p in rows for v in (p.get("temperature_c") or {}).values() if _number(v)]
    throttled = any(p.get("reported_throttling") is True for p in rows)
    if temps:
        hot = max(temps)
        temp = Result("temperature", hot <= TEMP_MAX_C and not throttled,
                      f"max {hot:.0f} C (need <= {TEMP_MAX_C:g}), throttling={'yes' if throttled else 'no'}")
    else:
        temp = Result("temperature", False, "no temperature in platform status")
    ram = [p.get("ram_available_bytes") for p in rows]
    memory_ok = bool(ram) and all(_number(v) and v >= MIN_RAM_AVAILABLE for v in ram)
    return [cpu, temp, Result("RAM headroom", memory_ok,
                             f"minimum {min(ram)/1024**2:.0f} MiB" if ram and all(map(_number, ram)) else "RAM available unknown")]


def host_checks(source_root, run=subprocess.run, deadline=None):
    """Read-only Linux checks; missing commands, tools or permissions fail."""
    results = []
    source_root = Path(source_root).resolve()

    def command(args, timeout=5):
        remaining = timeout if deadline is None else min(timeout, deadline - time.monotonic())
        if remaining <= 0:
            raise ValueError("host inspection deadline expired")
        result = run(args, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                     check=True, timeout=remaining)
        if re.search("permission denied|not seeing messages|no journal files", result.stderr, re.I):
            raise ValueError(result.stderr.strip())
        return result.stdout.strip()

    try:
        output = command(["systemctl", "show", "rover-capstone.service",
                          "--property=ActiveState,SubState,MainPID,NRestarts,After,Wants,Requires,ExecStart,ActiveEnterTimestampMonotonic"])
        fields = dict(line.split("=", 1) for line in output.splitlines() if "=" in line)
        active_since = float(fields["ActiveEnterTimestampMonotonic"]) / 1e6
        stable = (fields.get("ActiveState") == "active" and fields.get("SubState") == "running"
                  and int(fields.get("MainPID", "0")) > 0 and int(fields.get("NRestarts", "-1")) == 0
                  and 0 < active_since <= time.monotonic() - 10)
        independent = all(key in fields and "network-online.target" not in fields[key].split()
                          for key in ("After", "Wants", "Requires"))
        release = source_root.parent
        current = release.parent.parent / "current"
        entrypoint = str(current / "run_frozen.sh")
        consumes = current.is_symlink() and current.resolve() == release and entrypoint in fields.get("ExecStart", "")
        service_results = [Result("service stable since boot", stable,
                                  f"state={fields.get('ActiveState')} restarts={fields.get('NRestarts')} (need 0; >=10 s active)"),
                           Result("boot independent of Wi-Fi", independent, "After/Wants/Requires must omit network-online.target"),
                           Result("service uses frozen current", consumes, entrypoint)]
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        service_results = [Result(name, False, str(exc)) for name in
                           ("service stable since boot", "boot independent of Wi-Fi", "service uses frozen current")]
    results.extend(service_results)
    try:
        synced = command(["timedatectl", "show", "--property=NTPSynchronized", "--value"])
        results.append(Result("system clock synchronized", synced == "yes", f"NTPSynchronized={synced}"))
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        results.append(Result("system clock synchronized", False, str(exc)))
    try:
        kernel = command(["journalctl", "--quiet", "-k", "-b", "--since=-2min", "--no-pager", "-o", "cat"])
        pattern = r"usb .*disconnect|reset (?:high|full|super|low)[ -]?speed USB|tty.*(?:disconnect|error)|under.?voltage|brownout|out of memory|oom-kill|I/O error|thermal.*throttl"
        faults = [line for line in kernel.splitlines() if re.search(pattern, line, re.I)]
        results.append(Result("kernel transport and power faults", not faults, "; ".join(faults[:3]) or "none in last 2 min"))
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        results.append(Result("kernel transport and power faults", False, str(exc)))
    try:
        tool = Path(__file__).with_name("deploy_frozen.py")
        command([sys.executable, str(tool), "verify", "--root", str(source_root.parent.parent.parent),
                 "--release", source_root.parent.name], timeout=35)
        results.append(Result("frozen source and install hashes", True, source_root.parent.name))
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        results.append(Result("frozen source and install hashes", False, str(exc)))
    try:
        from ament_index_python.packages import get_package_prefix
        install = source_root / "ros2_ws/install"
        packages = ("rover_drive", "rover_autonomy", "rover_estimation", "rover_lidar", "rover_imu", "rover_interfaces", "rover_depth_layer")
        wrong = [p for p in packages if Path(get_package_prefix(p)).resolve() != install.resolve()]
        results.append(Result("active ROS overlay matches release", not wrong, str(wrong) or str(install)))
    except (ImportError, LookupError, OSError) as exc:
        results.append(Result("active ROS overlay matches release", False, str(exc)))
    return results


def recording_checks(log_root, active_session, source_root, deadline=None):
    """Check identity and prior MCAP closure without writing or repairing bags."""
    bad, identity = [], False

    def within_budget():
        if deadline is not None and time.monotonic() >= deadline:
            raise ValueError("recording inspection deadline expired")

    try:
        root = Path(log_root).expanduser().resolve()
        active = Path(active_session).expanduser().resolve() if active_session else None
        if active is None or active == root or not active.is_relative_to(root):
            raise ValueError("active recorder directory missing/outside log root")
        manifest = json.loads((active / "run.json").read_text())
        build = manifest.get("build") or {}
        source_root = Path(source_root).resolve()
        source = json.loads((source_root / "frozen-source.json").read_text())
        commit = source.get("commit")
        identity = (isinstance(commit, str) and re.fullmatch(r"[0-9a-f]{40}", commit) is not None
                    and build.get("git_sha") == commit and build.get("build_id") == source_root.parent.name)
        for session in root.iterdir():
            within_budget()
            if not session.is_dir() or session.resolve() == active or session.name.startswith("."):
                continue
            if session.is_symlink():
                bad.append(session.name + ": symlink recording")
                continue
            previous = json.loads((session / "run.json").read_text())
            count = 0
            for segment in (session / "bag").glob("*.mcap"):
                within_budget()
                count += 1
                if segment.is_symlink() or segment.stat().st_size < 37:
                    bad.append(session.name + ": short/symlink MCAP")
                    continue
                with segment.open("rb") as stream:
                    stream.seek(-37, 2)
                    tail = stream.read(37)
                if tail[:9] != b"\x02\x14\0\0\0\0\0\0\0" or tail[-8:] != b"\x89MCAP0\r\n":
                    bad.append(session.name + ": unfinished MCAP")
            if previous.get("close_status") != "closed" or not count:
                bad.append(session.name + ": not closed/no MCAP")
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
        bad.append(str(exc))
    return [Result("recorder frozen build identity", identity, "active run.json must match the frozen commit and release ID"),
            Result("previous recordings finalized", not bad, "; ".join(bad[:5]) or "prior manifests and MCAP footers closed")]


@contextmanager
def runtime_limit(seconds=PREFLIGHT_LIMIT_S):
    """Linux wall-clock guard also interrupts a blocked read/ROS operation."""
    if not hasattr(signal, "setitimer"):
        yield  # Host unit tests run on Windows; the rover uses Linux.
        return
    def expired(signum, frame):
        raise PreflightTimeout("preflight exceeded 115 s wall-clock budget")
    previous = signal.signal(signal.SIGALRM, expired)
    signal.setitimer(signal.ITIMER_REAL, seconds)
    try:
        yield
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous)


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


def collect(seconds):
    """Subscribe, read TF, query lifecycle states. Publishes nothing."""
    import rclpy
    from lifecycle_msgs.srv import GetState
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import Log, ParameterType
    from geometry_msgs.msg import PolygonStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Image, Imu, LaserScan, PointCloud2
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException, TransformListener
    from rover_interfaces.msg import FlipState, WheelStates

    rclpy.init()
    node = rclpy.create_node("rover_preflight_check", enable_rosout=False, start_parameter_services=False)
    s = Samples(window_s=seconds)
    mono = time.monotonic

    def stamp(topic):
        s.arrivals.setdefault(topic, []).append(mono())

    def sub(msg_type, topic, qos=qos_profile_sensor_data, cb=None):
        node.create_subscription(msg_type, topic, cb or (lambda m, t=topic: stamp(t)), qos)

    def capture_age(msg):
        return (node.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) / 1e9

    def stamped(topic):
        def cb(msg):
            stamp(topic)
            s.capture_ages.setdefault(topic, []).append(capture_age(msg))
        return cb

    for msg_type, topic in ((LaserScan, "/scan"), (LaserScan, "/scan_upright"),
                            (Imu, "/imu/mpu/data_raw"), (Image, "/camera/camera/depth/image_rect_raw"),
                            (PointCloud2, "/depth/collision")):
        sub(msg_type, topic, cb=stamped(topic))

    def on_battery(m):
        stamp("/rover/battery")
        try:
            data = json.loads(m.data)
            if isinstance(data, dict):
                s.last_msg["/rover/battery"] = (mono(), data)
            if data.get("status") == "ok":
                value = data["battery"]["cell_v"]
                age = data.get("age_ms")
                if _number(value) and _number(age) and 0 <= age <= 1000 * SENSOR_MAX_AGE_S:
                    s.battery_cell_v.append(value)
                    s.battery_valid_at = mono()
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
            if topic == PILOT_TOPIC and isinstance(data, dict):
                s.pilot.append((mono(), data))
            if topic == "/rover/recorder/status" and isinstance(data, dict) and isinstance(data.get("bytes"), (int, float)):
                s.recorder_bytes.append(data["bytes"])
            if topic == "/rover/platform_status":
                s.platform.append(data)
            if topic in HEALTH_TOPICS:
                s.health.setdefault(topic, []).append(data)
        return cb

    sub(String, "/rover/battery", cb=on_battery)
    def footprint(topic, msg):
        s.polygons[topic] = (mono(), msg.header.frame_id, [(p.x,p.y) for p in msg.polygon.points])

    for topic in ("/rover/pilot_footprint", "/rover/collision_footprint"):
        sub(PolygonStamped, topic, cb=lambda msg, name=topic: footprint(name, msg))
    for topic in (*STATUS_TOPICS, *HEALTH_TOPICS):
        sub(String, topic, qos=status_qos(topic, qos_profile_sensor_data), cb=on_json(topic))

    def on_log(msg):
        pattern = r"missed.*(?:rate|deadline)|control loop missed|heartbeat.*(?:expired|lost|miss)|CRITICAL FAILURE|extrapolation|unable to transform|failed to get.*transform|inflation radius.*smaller"
        if re.search(pattern, msg.msg, re.I):
            s.runtime_faults.append(f"{msg.name}: {msg.msg[:200]}")
    sub(Log, "/rosout", qos=100, cb=on_log)

    def on_wheels(msg):
        received = mono()
        # A duplicate name must not be silently collapsed into four valid wheels.
        values = {w.name: w.hardware_error for w in msg.wheels} if len(msg.wheels) == 4 else {}
        angles = {w.name: w.steer for w in msg.wheels} if len(msg.wheels) == 4 else {}
        s.wheel_feedback.append((received, values))
        s.steering_feedback.append((received, capture_age(msg), angles))
    sub(WheelStates, "/rover/wheel_states", qos=10, cb=on_wheels)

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
    def on_flip(msg):
        s.flip = {"state": int(msg.state), "inverted": bool(msg.inverted)}
        s.flip_received_t, s.flip_age_s = mono(), capture_age(msg)
    node.create_subscription(FlipState, "/rover/flip_state", on_flip, 10)

    tf = Buffer()
    listener = TransformListener(tf, node)
    clients = {n: node.create_client(GetState, f"/{n}/get_state") for n in LIFECYCLE_NODES}
    parameter_specs = {"cap": ("/drive/get_parameters", ["max_drive_raw"])}
    parameter_clients = {name: node.create_client(GetParameters, path) for name, (path, _) in parameter_specs.items()}
    lifecycle_futures, parameter_futures = {}, {}

    deadline = mono() + seconds
    while mono() < deadline:
        for name, client in clients.items():
            if name not in lifecycle_futures and client.service_is_ready():
                lifecycle_futures[name] = client.call_async(GetState.Request())
        for name, client in parameter_clients.items():
            if name not in parameter_futures and client.service_is_ready():
                parameter_futures[name] = client.call_async(GetParameters.Request(names=parameter_specs[name][1]))
        rclpy.spin_once(node, timeout_sec=min(0.05, max(0., deadline - mono())))
    s.end_t = mono()

    for key in (TF_MAP_ODOM, TF_ODOM_BASE):
        try:
            transform = tf.lookup_transform(key[0], key[1], Time())
            s.tf_age_s[key] = (node.get_clock().now().nanoseconds - Time.from_msg(transform.header.stamp).nanoseconds) / 1e9
        except TransformException:
            pass
    listener.unregister()

    for name, future in lifecycle_futures.items():
        if future.done() and not future.exception() and future.result():
            s.lifecycle[name] = future.result().current_state.label
    for name, future in parameter_futures.items():
        if not future.done() or future.exception() or not future.result():
            continue
        values = future.result().values
        if name == "cap" and len(values) == 1 and values[0].type == ParameterType.PARAMETER_INTEGER:
            s.drive_cap_raw = values[0].integer_value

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
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    ap.add_argument("--json", action="store_true", help="machine-readable report on stdout")
    args = ap.parse_args(argv)
    if args.seconds < 3:
        ap.error("--seconds must be at least 3 so rates can be judged")
    if not math.isfinite(args.seconds) or args.seconds > 60:
        ap.error("sample at most 60 seconds")
    t0 = time.monotonic()
    results, identity, samples = [], {}, None
    try:
        with runtime_limit():
            samples = collect(args.seconds)
            samples.monitor_hull = monitor_hull(args.root)
            results = evaluate(samples, expect=args.expect, expected_cap=MAX_DRIVE_RAW)
            results.extend(host_checks(args.root, deadline=t0 + 100))
            recorder = _fresh_status(samples, "/rover/recorder/status") or {}
            results.extend(recording_checks(LOG_ROOT, recorder.get("session_dir"), args.root, t0 + 105))
            elapsed = time.monotonic() - t0
            results.append(Result("preflight duration", elapsed < PREFLIGHT_LIMIT_S,
                                  f"{elapsed:.1f} s; budget <{PREFLIGHT_LIMIT_S:g} s"))
    except (PreflightTimeout, OSError, ValueError, RuntimeError, ImportError) as exc:
        results.append(Result("preflight completed within budget", False, str(exc)))
    if args.json:
        print(json.dumps({"pass": exit_code(results) == 0, "cap": MAX_DRIVE_RAW, **identity,
                          "map_odom_offset_s": samples.map_odom_offset_s if samples else None,
                          "checks": [vars(r) for r in results], "seconds": time.monotonic() - t0}))
    else:
        print(format_table(results))
        print(f"({time.monotonic() - t0:.0f} s)")
    return exit_code(results)


if __name__ == "__main__":
    sys.exit(main())
