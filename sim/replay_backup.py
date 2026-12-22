"""Replay the first FollowPath failure against measured rear clearance and sim truth.

The projected 15 cm backup uses the historical person's positions. Actuator
tracking, potential changes to the person's behaviour and subsequent replans
require the separate navigation_matrix.py --study recovery closed-loop trial.
"""
import argparse
import bisect
import json
import math
from pathlib import Path
import re
import sys

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

from planner_geometry import ROOT, SIM, World, load_yaml, yaw
sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_autonomy"))
from rover_autonomy.backup import EARLY_BACKUP_M, EARLY_BACKUP_MPS, measured_reverse


def log_times(log, text):
    return [float(m.group(1)) for line in log.splitlines() if text in line and
            (m := re.search(r"\[(\d+\.\d+)\]", line))]


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def xy_cloud(message):
    fields = {f.name: f for f in message.fields}
    if message.header.frame_id != "base_link" or any(fields[k].datatype != 7 for k in ("x", "y")):
        raise ValueError("only float32 base_link guard points supported")
    dtype = ">f4" if message.is_bigendian else "<f4"
    return np.column_stack([np.ndarray((message.height, message.width), dtype=dtype,
        buffer=bytes(message.data), offset=fields[k].offset, strides=(message.row_step, message.point_step)).ravel()
        for k in ("x", "y")]) if message.width and message.height else np.empty((0, 2))


def evaluate(bag, launch_log):
    log = launch_log.read_text(encoding="utf-8", errors="replace")
    failures = log_times(log, "Failed to make progress")
    backups = log_times(log, "Running backup")
    if not failures:
        return {"first_controller_failure": None, "evaluation": "never triggered"}
    failure = failures[0]
    topics = ["/rover/mission_status", "/scan", "/depth/guard", "/tf", "/sim/status", "/cmd_vel/nav"]
    scan = cloud = transform = None
    statuses, status_times, reverse = [], [], []
    mission_start = mission_end = None
    with bag.open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        for _, channel, raw, message in reader.iter_decoded_messages(topics=topics):
            t = raw.log_time * 1e-9
            if channel.topic == "/rover/mission_status":
                state = json.loads(message.data)["state"]
                if state == "GOTO" and mission_start is None:
                    mission_start = t
                if state == "RETURN" and mission_end is None and mission_start is not None:
                    mission_end = t
            if channel.topic == "/sim/status":
                statuses.append(json.loads(message.data))
                status_times.append(t)
            if channel.topic == "/cmd_vel/nav" and message.linear.x < -0.01:
                reverse.append(t)
            if t > failure:
                continue
            if channel.topic == "/scan":
                scan = message
            if channel.topic == "/depth/guard":
                cloud = message
            if channel.topic == "/tf":
                for tf in message.transforms:
                    if tf.header.frame_id == "base_link" and tf.child_frame_id == "laser_upright":
                        transform = tf
    if mission_start is None or failure < mission_start or (mission_end is not None and failure >= mission_end):
        return {"evaluation": "first controller failure outside outbound leg"}
    baseline = next((t for t in backups if t >= mission_start and (mission_end is None or t < mission_end)), None)
    result = {"earliest_early_request_s": round(failure - mission_start, 3),
              "observed_standard_request_s": round(baseline - mission_start, 3) if baseline else None,
              "observed_reverse_delivered_within_8s": any(baseline <= t < baseline + 8 for t in reverse)
              if baseline else None}
    status_index = bisect.bisect_right(status_times, failure) - 1
    if scan is None or transform is None or status_index < 0:
        return {**result, "evaluation": "missing sensor data"}
    status = statuses[status_index]
    if status.get("inverted") or status.get("flipping"):
        return {**result, "evaluation": "raw-to-upright replay requires an upright snapshot"}
    ranges = np.asarray(scan.ranges)
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max) & (ranges > 0)
    angles = scan.angle_min + np.flatnonzero(valid) * scan.angle_increment + yaw(transform.transform.rotation)
    surround = len(np.unique(np.floor(angles % math.tau * 12 / math.tau))) == 12
    points = np.column_stack((ranges[valid] * np.cos(angles) + transform.transform.translation.x,
                              ranges[valid] * np.sin(angles) + transform.transform.translation.y))
    if cloud is not None and -0.05 <= failure - stamp(cloud) < 0.45:
        points = np.vstack([points, xy_cloud(cloud)])
    nav_config = load_yaml(ROOT / "ros2_ws/src/rover_autonomy/config/nav2.yaml")
    swept = nav_config["collision_monitor"]["ros__parameters"]["FootprintApproach"]["points"]
    half = max(map(abs, swept[::2])), max(map(abs, swept[1::2]))
    fresh = all(-0.05 <= failure - stamp(m) < 0.35 for m in (scan, transform))
    available = measured_reverse(points, surround, fresh, *half, 0.04)
    result["measured_rear_clear"] = bool(available)
    if not available:
        return {**result, "evaluation": "held at first request"}
    # Independent truth projection only. The depth/scan measurements above
    # determine permission and the simulator truth is used strictly for scoring.
    world = World(load_yaml(SIM / "worlds" / (status["world"] + ".yaml")))
    wx, wy, wh = world.start
    if wh != 0:
        raise ValueError("expected axis-aligned start")
    x, y, h = status["truth"]
    travel_time = EARLY_BACKUP_M / EARLY_BACKUP_MPS
    hits = set()
    for t in np.linspace(0, travel_time, 40):
        i = bisect.bisect_right(status_times, failure + t) - 1
        if failure + t - status_times[i] > 0.75:
            return {**result, "evaluation": "ground truth gap"}
        for person, (px, py, _) in zip(world.people, statuses[i]["people"]):
            person.pos = np.array([px + wx, py + wy])
        distance = EARLY_BACKUP_MPS * t
        pose = (wx + x - distance*math.cos(h), wy + y - distance*math.sin(h), h)
        contact = world.footprint_hits(pose, *half)
        if contact:
            hits.add(contact)
    result.update(evaluation="projected", projected_distance_m=EARLY_BACKUP_M,
                  projection_contact_kinds=sorted(hits))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("launch_log", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.write_text(json.dumps(evaluate(args.bag, args.launch_log), indent=2), encoding="utf-8")
