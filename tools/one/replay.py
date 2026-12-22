"""Read-only MCAP shadow of One. No ROS graph, hardware or simulated outcomes.

Pair exact laser transforms with recorded scans. Interpolate odometry over
at most 100 ms, requiring both endpoints before the command deadline.
Archive timing represents recorder delivery, not live subscriber arrival.
"""
import argparse
from bisect import bisect_left
from collections import Counter
import json
import math
from pathlib import Path
import struct
from time import perf_counter

from mcap.exceptions import EndOfFile
from mcap.reader import NonSeekingReader
import numpy as np
from rosbags.typesys import Stores, get_typestore, get_types_from_msg
import yaml

from rover_autonomy.one.session import Session, UprightScan
from rover_drive.controller import VEL_TO_RADS


def stamp(msg):
    t = msg.header.stamp
    return t.sec*10**9 + t.nanosec


def pose(p, q):
    return p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def interpolate(t, stamps, poses):
    i = bisect_left(stamps, t)
    if i < len(stamps) and stamps[i] == t:
        return poses[t]
    if not 0 < i < len(stamps) or stamps[i]-stamps[i-1] > 100_000_000:
        return None
    a, b = stamps[i-1:i+1]
    left, right = poses[a], poses[b]
    delta = np.subtract(right[1], left[1])
    delta[2] = math.remainder(delta[2], math.tau)
    return max(left[0], right[0]), left[1]+delta*((t-a)/(b-a))


def load(path, counts):
    # Reader adapted from rover-zero 5d26b96 bench/replay.py.
    types = get_typestore(Stores.ROS2_HUMBLE)
    topics = ["/scan_upright", "/tf", "/odometry/local", "/rover/mission/command",
              "/depth/objects", "/depth/drop_lips", "/rover/estop"]
    poses, lasers, events = {}, {}, []
    with path.open("rb") as stream:
        try:
            for schema, channel, msg in NonSeekingReader(stream).iter_messages(
                    topics=topics, log_time_order=False):
                if schema.name not in types.types:
                    types.register(get_types_from_msg(schema.data.decode().replace("\r", ""), schema.name))
                data = types.deserialize_cdr(msg.data, schema.name)
                topic, now = channel.topic, msg.log_time
                if topic == "/tf":
                    for tf in data.transforms:
                        if (tf.header.frame_id, tf.child_frame_id) == ("base_link", "laser_upright"):
                            lasers[stamp(tf)] = now, pose(tf.transform.translation, tf.transform.rotation)
                elif topic == "/odometry/local":
                    p = data.pose.pose
                    if data.header.frame_id == "odom" and data.child_frame_id == "base_link":
                        poses[stamp(data)] = now, pose(p.position, p.orientation)
                elif topic == "/scan_upright":
                    counts["scans"] += 1
                    events.append((now, topic, data))
                else:
                    events.append((now, topic, data))
        except (EndOfFile, EOFError, struct.error):
            if stream.tell() < path.stat().st_size:
                raise
            counts["unfinished"] += 1
    return poses, lasers, events


def replay(path, drive, *, reconstruct=False):
    counts = Counter()
    poses, lasers, events = load(path, counts)
    times = sorted(poses)
    metadata = dict(run=path.parents[1].name,
                    pairing="offline reconstruction" if reconstruct else "recorded delivery")
    if reconstruct:
        mounts = {tuple(mount) for _, mount in lasers.values()}
        if len(mounts) != 1:
            return dict(**metadata, skipped="non-constant or absent mount")
        fixed, = mounts
        counts["mount_samples"] = len(lasers)
    session = Session(drive["max_drive_raw"]*VEL_TO_RADS*drive["wheel_radius"], drive["nav_timeout_s"])
    queue = []
    for now, topic, data in events:
        if topic != "/scan_upright":
            queue.append((now, topic, data))
            continue
        t = stamp(data)
        odom = interpolate(t, times, poses)
        if not reconstruct and t not in lasers:
            counts["missing_mount"] += 1
            continue
        if not odom:
            counts["missing_odom"] += 1
            continue
        # Diagnostic only. Recovered geometry cannot certify timely delivery.
        delivered = now if reconstruct else max(now, odom[0], lasers[t][0])
        mount = fixed if reconstruct else lasers[t][1]
        queue.append((delivered, "scan", (t, odom[1], mount, data)))
    elapsed, ages = [], []
    estop = False
    for now, topic, data in sorted(queue, key=lambda event: event[0]):
        if topic == "/rover/mission/command":
            accepted = session.request(json.loads(data.data), not estop, now/1e9)
            counts["accepted" if accepted else "rejected"] += 1
        elif topic == "/rover/estop":
            estop = data.data
            if estop:
                session.command({"action":"cancel"}, False)
        elif topic.startswith("/depth/"):
            if data.header.frame_id == "odom" and data.point_step == 12 and not data.is_bigendian:
                session.marks[topic.rsplit("/", 1)[-1]] = np.frombuffer(data.data, "<f4").reshape(-1, 3)[:, :2]
                counts["depth_snapshots"] += 1
        else:
            t, odom, mount, scan = data
            ages.append((now-t)*1e-6)
            if not 0 <= now-t < session.deadline*1e9 or t/1e9 <= session.stamp:
                counts["late_or_duplicate"] += 1
                continue
            start = perf_counter()
            v = session.step(now/1e9, t/1e9, odom, UprightScan(scan, mount))
            elapsed.append((perf_counter()-start)*1000)
            counts[session.pilot.reason] += 1
            counts["moving_request"] += int(bool(v.x or v.y or v.w))
    return dict(**metadata, counts=dict(counts), paired=len(elapsed),
                pilot_ms_p50_p95_max=np.percentile(elapsed, [50,95,100]).tolist() if elapsed else None,
                paired_input_age_p90_ms=float(np.percentile(ages,90)) if ages else None)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--reconstruct", action="store_true",
                        help="diagnostic only, assume constant measured mount and ignore TF/odom delivery delay")
    args = parser.parse_args()
    cfg = Path(__file__).resolve().parents[2]/"ros2_ws/src/rover_drive/config/rover.yaml"
    drive = yaml.safe_load(cfg.read_text(encoding="utf8"))["drive"]["ros__parameters"]
    for path in sorted(args.root.glob("*/bag/bag_0.mcap")):
        print(json.dumps(replay(path, drive, reconstruct=args.reconstruct)), flush=True)
