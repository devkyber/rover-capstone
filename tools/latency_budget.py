#!/usr/bin/env python3
"""Measure the live Humble rover from a read-only, same-host ROS subscriber.

Run with the vehicle workspace sourced, during a sustained FollowPath leg.
The sensor-to-write estimates use evidence published before the associated
monitor output. The graph carries no per-command input lineage.
"""

import argparse
from bisect import bisect_right
from contextlib import ExitStack
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct
import time


NS = 1_000_000_000
SENSOR_HZ = 8.0
WHEEL_AGE_P90_MS = 200.0
MISS_LOG = "Control loop missed its desired rate"


@dataclass(frozen=True)
class Stage:
    name: str
    topic: str
    message: str
    stamp: str = "header"


STAGES = (
    Stage("d455_depth", "/camera/camera/depth/image_rect_raw", "Image", "cdr_header"),
    Stage("depth_collision", "/depth/collision", "PointCloud2"),
    Stage("scan_upright", "/scan_upright", "LaserScan"),
    Stage("odometry", "/odometry/local", "Odometry"),
    Stage("map_to_odom", "/tf", "TFMessage", "transform"),
    Stage("controller", "/cmd_vel_nav", "Twist", "dds"),
    Stage("smoothed", "/cmd_vel_smoothed", "Twist", "dds"),
    Stage("escape_recovery", "/cmd_vel/escape", "Twist", "dds"),
    Stage("escape_selected", "/cmd_vel/autonomy_selected", "Twist", "dds"),
    Stage("monitor_output_drive_input", "/cmd_vel/nav", "Twist", "dds"),
    Stage("drive_write", "/rover/drive_status", "String", "wheel_write"),
    Stage("wheel_states", "/rover/wheel_states", "WheelStates"),
)
SENSORS = ("depth_collision", "scan_upright")
MONITOR = "monitor_output_drive_input"
LOG = Stage("controller_log", "/rosout", "Log", "log")


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def image_stamp_ns(data):
    # The serialized sensor_msgs/Image begins with Header.stamp. Reading only
    # those fields avoids constructing a Python array for every Z16 frame.
    if len(data) < 12:
        return 0
    encoding = data[:2]
    if encoding not in (b"\x00\x00", b"\x00\x01"):
        return 0
    sec, nanosec = struct.unpack_from("<iI" if encoding[1] else ">iI", data, 4)
    return sec * NS + nanosec if nanosec < NS else 0


def age_summary(ages_ns):
    ordered = sorted(ages_ns)
    if not ordered:
        return dict(samples=0, p50_ms=None, p90_ms=None, max_ms=None)
    return dict(samples=len(ordered), p50_ms=ordered[math.ceil(len(ordered) * .5) - 1] / 1e6,
                p90_ms=ordered[math.ceil(len(ordered) * .9) - 1] / 1e6, max_ms=ordered[-1] / 1e6)


@dataclass(frozen=True)
class Sample:
    received_ns: int
    source_ns: int
    published_ns: int
    autonomy_write: bool = False


class Budget:
    def __init__(self, controller_hz):
        if not math.isfinite(controller_hz) or controller_hz <= 0:
            raise ValueError("controller cadence must be positive and finite")
        self.controller_hz = controller_hz
        self.samples = {stage.name: [] for stage in STAGES}
        self.last_write = 0
        self.warnings = []

    def receive(self, stage, message, info, received_ns):
        published = info.get("source_timestamp", 0)
        if not 0 < published <= received_ns:
            published = 0
        source, autonomy = 0, False
        if stage.stamp == "dds":
            source = published
        elif stage.stamp == "cdr_header":
            source = image_stamp_ns(message)
        elif stage.stamp == "header":
            source = stamp_ns(message.header.stamp)
        elif stage.stamp == "transform":
            for transform in message.transforms:
                if (transform.header.frame_id, transform.child_frame_id) == ("map", "odom"):
                    source = stamp_ns(transform.header.stamp)
                    self.samples[stage.name].append(Sample(received_ns, max(0, source), published))
            return
        elif stage.stamp == "wheel_write":
            try:
                write = json.loads(message.data).get("wheel_write") or {}
                source = int(write.get("stamp_ns", 0))
                autonomy = write.get("source") == "nav"
            except (ValueError, TypeError, AttributeError):
                return
            if not self.last_write < source <= received_ns:
                return
            self.last_write = source
        elif stage.stamp == "log":
            if message.name == "controller_server" and MISS_LOG in message.msg:
                self.warnings.append(stamp_ns(message.stamp) or received_ns)
            return
        if not 0 < source <= received_ns:
            source = 0
        self.samples[stage.name].append(Sample(received_ns, source, published, autonomy))

    def wheel_ages(self, writes):
        # First join the successful write to the preceding monitor publication,
        # then join that decision to the last earlier publication of each source.
        # Sorting on publication time avoids relying on cross-topic take order.
        def timeline(name):
            return sorted((s.published_ns, s.source_ns) for s in self.samples[name]
                          if 0 < s.source_ns <= s.published_ns)

        monitors = [published for published, _ in timeline(MONITOR)]
        evidence = {name: timeline(name) for name in SENSORS}
        ages = {name: [] for name in SENSORS}
        for write in writes:
            i = bisect_right(monitors, write.source_ns) - 1
            if i < 0:
                continue
            for name, captures in evidence.items():
                j = bisect_right(captures, (monitors[i], write.source_ns)) - 1
                if j >= 0:
                    ages[name].append(write.source_ns - captures[j][1])
        return {name: age_summary(values) for name, values in ages.items()}

    def report(self, start_ns, end_ns, *, controller_log_discovered):
        duration = (end_ns - start_ns) / NS
        stages = {}
        observed = {}
        for stage in STAGES:
            samples = [s for s in self.samples[stage.name] if start_ns <= s.received_ns < end_ns]
            observed[stage.name] = samples
            receipts = [start_ns, *(s.received_ns for s in samples), end_ns]
            ages = age_summary(s.received_ns - s.source_ns for s in samples if s.source_ns)
            unique = len({s.source_ns for s in samples if s.source_ns})
            stages[stage.name] = dict(topic=stage.topic, timestamp=stage.stamp, messages=len(samples),
                                      rate_hz=len(samples) / duration, unique_stamp_hz=unique / duration,
                                      max_receipt_gap_ms=max(b - a for a, b in zip(receipts, receipts[1:])) / 1e6,
                                      **ages)
        writes = [s for s in observed["drive_write"] if s.autonomy_write]
        end_to_end = self.wheel_ages(writes)
        misses = sum(start_ns <= stamp < end_ns for stamp in self.warnings)
        controller = observed["controller"]
        source_times = sorted({s.source_ns for s in controller if s.source_ns})
        # A receive gap can also mean a DDS or probe loss. Count publication
        # gaps separately from Nav2's own deadline warnings.
        gaps = sum(b - a > 1.5 * NS / self.controller_hz for a, b in zip(source_times, source_times[1:]))
        checks = {
            "sensor_delivery": all(stages[name]["unique_stamp_hz"] >= SENSOR_HZ for name in SENSORS),
            "wheel_age": bool(writes) and all(entry["samples"] == len(writes)
                                            and entry["p90_ms"] <= WHEEL_AGE_P90_MS
                                            for entry in end_to_end.values()),
            # One publication may straddle the measurement boundary.
            "controller": (controller_log_discovered and len(source_times) >= self.controller_hz * duration - 1
                           and len(source_times) >= 2 and misses == 0 and gaps == 0),
        }
        return dict(start_ns=start_ns, end_ns=end_ns, duration_s=duration, stages=stages, end_to_end=end_to_end,
                    sampled_autonomy_writes=len(writes), controller_warnings=misses,
                    controller_publish_gaps=gaps, controller_log_discovered=controller_log_discovered,
                    targets=dict(sensor_hz=SENSOR_HZ, controller_hz=self.controller_hz,
                                 controller_misses=0, wheel_age_p90_ms=WHEEL_AGE_P90_MS),
                    checks=checks, passed=all(checks.values()))


def read_graph(node, wait_set_type, types, qos, budget, seconds, warmup):
    subscriptions = [(stage, node.create_subscription(types[stage.message], stage.topic, lambda _: None, qos,
                                                       raw=stage.stamp == "cdr_header"))
                     for stage in (*STAGES, LOG)]
    # Humble's executor callback discards MessageInfo. Take from the same ROS
    # subscriptions through Humble's wait set to obtain DDS source timestamps.
    with ExitStack() as stack:
        stack.enter_context(node.context.handle)
        for _, sub in subscriptions:
            stack.enter_context(sub.handle)
        wait_set = wait_set_type(len(subscriptions), 0, 0, 0, 0, 0, node.context.handle)
        start_mono = time.monotonic_ns() + int(warmup * NS)
        start_wall = time.time_ns() + int(warmup * NS)
        duration = int(seconds * NS)
        end_mono = start_mono + duration
        while (remaining := end_mono - time.monotonic_ns()) > 0:
            wait_set.clear_entities()
            for _, sub in subscriptions:
                wait_set.add_subscription(sub.handle)
            wait_set.wait(min(remaining, NS // 4))
            ready = set(wait_set.get_ready_entities("subscription"))
            for stage, sub in subscriptions:
                if sub.handle.pointer in ready:
                    taken = sub.handle.take_message(sub.msg_type, sub.raw)
                    if taken is not None:
                        budget.receive(stage, *taken, time.time_ns())
        del wait_set
    if abs((time.time_ns() - start_wall) - (time.monotonic_ns() - start_mono)) > 20_000_000:
        raise RuntimeError("system clock jumped during capture; repeat with a stable clock")
    log_discovered = any(endpoint.node_name == "controller_server"
                         for endpoint in node.get_publishers_info_by_topic(LOG.topic))
    return budget.report(start_wall, start_wall + duration, controller_log_discovered=log_discovered)


def table(report):
    def value(number):
        return "--" if number is None else f"{number:.1f}"

    lines = [f"{'Stage':<28} {'Hz':>6} {'New Hz':>7} {'N age':>6} {'p50 ms':>8} {'p90 ms':>8} {'Max ms':>8} {'Gap ms':>8}"]
    for stage, row in report["stages"].items():
        cols = [value(row[key]) for key in ("p50_ms", "p90_ms", "max_ms", "max_receipt_gap_ms")]
        lines.append(f"{stage:<28} {row['rate_hz']:6.1f} {row['unique_stamp_hz']:7.1f} {row['samples']:6}"
                     + "".join(f" {col:>8}" for col in cols))
    for source, row in report["end_to_end"].items():
        lines.append(f"{source} capture to sampled wheel write p90 = {value(row['p90_ms'])} ms "
                     f"({row['samples']}/{report['sampled_autonomy_writes']} matched)")
    lines.append(f"Controller warnings = {report['controller_warnings']}, publication gaps = "
                 f"{report['controller_publish_gaps']}, rosout endpoint = {report['controller_log_discovered']}")
    lines.extend(f"{check}: {'PASS' if passed else 'FAIL'}" for check, passed in report["checks"].items())
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=60.0, help="sample duration in seconds")
    parser.add_argument("--warmup", type=float, default=3.0, help="discovery and join warmup in seconds")
    parser.add_argument("--output", type=Path, default=Path("latency-budget.json"))
    args = parser.parse_args(argv)
    if not math.isfinite(args.seconds) or args.seconds < 1 or not math.isfinite(args.warmup) or args.warmup < 0:
        parser.error("--seconds must be at least 1 and --warmup must be nonnegative and finite")

    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Log
    from rclpy.impl.implementation_singleton import rclpy_implementation
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rover_interfaces.msg import WheelStates
    from sensor_msgs.msg import Image, LaserScan, PointCloud2
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    types = {cls.__name__: cls for cls in (Twist, Odometry, Log, WheelStates, Image, LaserScan,
                                         PointCloud2, String, TFMessage)}
    nav2_config = Path(get_package_share_directory("rover_autonomy")) / "config" / "nav2.yaml"
    with nav2_config.open(encoding="utf-8") as stream:
        controller_hz = yaml.safe_load(stream)["controller_server"]["ros__parameters"]["controller_frequency"]
    budget = Budget(controller_hz)
    rclpy.init(args=[])
    node = rclpy.create_node("latency_budget", enable_rosout=False, start_parameter_services=False)
    try:
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        print(f"Measuring for {args.seconds:g} s after {args.warmup:g} s of warmup.", flush=True)
        report = read_graph(node, rclpy_implementation.WaitSet, types, qos, budget, args.seconds, args.warmup)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(table(report))
    print(f"JSON written to {args.output}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
