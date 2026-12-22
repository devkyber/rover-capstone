# /// script
# requires-python = ">=3.11"
# dependencies = ["mcap-ros2-support", "lz4", "zstandard"]
# ///
"""Run the live health classifier on boot-bag receipt time, without ROS."""
import argparse
from collections import Counter
from heapq import merge
import json
import math
from pathlib import Path
import sys

from mcap_ros2.reader import read_ros2_messages

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_autonomy"))
from rover_autonomy.localization_health import (LEVELS, PERIOD_S, POSE_TOPIC, LocalizationHealth,
                                                correction, stamp_ns)


def stats(values):
    if not values:
        return None
    values = sorted(values)
    return {key: round(values[math.ceil(p * len(values)) - 1], 4)
            for key, p in (("p50", .5), ("p95", .95), ("max", 1.))}


def records(bag):
    streams = [read_ros2_messages(str(path), topics=["/tf", "/scan", "/scan_upright", POSE_TOPIC])
               for path in sorted(bag.glob("*.mcap"))]
    yield from merge(*streams, key=lambda record: record.log_time_ns)


def evaluate(bag):
    health = LocalizationHealth()
    ticks, episodes, reasons, signals = Counter(), Counter(), Counter(), Counter()
    raw_times, direct_scans, relay_scans, events, jumps, rates = [], [], [], [], [], []
    start_ns = None

    def observation(now, receipt, kind, header, value=None):
        stamp = stamp_ns(header)
        return now, kind, stamp, value, (receipt - stamp) * 1e-9

    for r in records(bag):
        if start_ns is None:
            start_ns = r.log_time_ns
        now = (r.log_time_ns - start_ns) * 1e-9
        m, topic = r.ros_msg, r.channel.topic
        if topic == "/scan":
            raw_times.append(now)
        elif topic == "/scan_upright":
            direct_scans.append(observation(now, r.log_time_ns, "scan", m.header))
        elif topic == POSE_TOPIC and m.header.frame_id == "map":
            events.append(observation(now, r.log_time_ns, "covariance", m.header, m.pose.covariance))
            signals["pose"] += 1
        elif topic == "/tf":
            for tf in m.transforms:
                parent, child = tf.header.frame_id, tf.child_frame_id
                if (parent, child) == ("map", "odom"):
                    events.append(observation(now, r.log_time_ns, "tf", tf.header, correction(tf)))
                    signals["map_odom"] += 1
                elif (parent, child) == ("base_link", "laser_upright"):
                    relay_scans.append(observation(now, r.log_time_ns, "scan", tf.header))

    scans = direct_scans or relay_scans
    first_tf = next((t for t, kind, stamp, value, _ in events if kind == "tf" and stamp > 0 and value), None)
    last_state = None
    if scans and first_tf is not None:
        # The boot files also include time before the autonomy process starts.
        # Score from the first evidence of both running inputs until the last raw scan.
        first_tick = max(scans[0][0], first_tf)
        end = raw_times[-1] if raw_times else max(events[-1][0], scans[-1][0])
        count = max(0, math.floor((end - first_tick) / PERIOD_S) + 1)
        timeline = merge(events, scans, key=lambda event: event[0])
        event = next(timeline, None)
        for n in range(count):
            tick = first_tick + PERIOD_S * n
            while event is not None and event[0] <= tick:
                now, kind, stamp, value, delay = event
                if kind == "scan":
                    health.scan(now, stamp, delay)
                elif kind == "tf":
                    jump = health.tf(now, stamp, value, delay)
                    if jump is not None:
                        jumps.append(jump)
                else:
                    health.covariance(now, stamp, value, delay)
                event = next(timeline, None)
            snapshot = health.update(tick)
            state = snapshot["state"]
            ticks[state] += 1
            reasons.update(snapshot["reasons"])
            if state != last_state:
                episodes[state] += 1
                last_state = state
            if snapshot["scan_hz"] is not None:
                rates.append(snapshot["scan_hz"])

    return {"run": bag.parent.name, "raw_scans": len(raw_times),
            "raw_scan_hz": round((len(raw_times) - 1) / (raw_times[-1] - raw_times[0]), 3)
            if len(raw_times) > 1 and raw_times[-1] > raw_times[0] else None,
            "raw_scan_gap_s": stats([b - a for a, b in zip(raw_times, raw_times[1:])]),
            "upright_scans": len(scans), "upright_source": "/scan_upright" if direct_scans else
            "laser_upright_tf" if relay_scans else None,
            "upright_gap_s": stats([b[0] - a[0] for a, b in zip(scans, scans[1:])]),
            "map_odom_messages": signals["map_odom"], "covariance_messages": signals["pose"],
            "upright_rate_hz": stats(rates), "nonzero_jumps": len(jumps),
            "jump_m": stats([j[0] for j in jumps]), "jump_deg": stats([j[1] for j in jumps]),
            "ticks": {s: ticks[s] for s in LEVELS} if last_state else None,
            "episodes": {s: episodes[s] for s in LEVELS} if last_state else None,
            "reasons": dict(reasons)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    bags = sorted(path for path in args.root.glob("*/bag") if any(path.glob("*.mcap")))
    if not bags:
        parser.error("no boot bags found")
    report = {"period_s": PERIOD_S, "runs": [evaluate(bag) for bag in bags]}
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
