# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "mcap-ros2-support", "zstandard", "lz4"]
# ///
"""Check relative odometry registration against timestamped simulation truth.

uv run sim/check_retention_model.py path/to/bag_0.mcap --output check.json
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from mcap_ros2.reader import read_ros2_messages

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_autonomy"))
from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.retained_objects import OdometryYaw, RetainedObjects


def poses(bag):
    channels = {"/odometry/local": {}, "/sim/ground_truth": {}}
    rates = {}
    for record in read_ros2_messages(str(bag), topics=channels):
        msg = record.ros_msg
        pose = msg.pose.pose
        p, q = pose.position, pose.orientation
        yaw = np.arctan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        channels[record.channel.topic][stamp] = p.x, p.y, yaw
        if record.channel.topic == "/odometry/local":
            w = msg.twist.twist.angular
            rates[stamp] = OdometryYaw.rate((q.w,q.x,q.y,q.z), w.y, w.z)
    if any(len(rows) < 2 for rows in channels.values()):
        raise ValueError("both stamped odometry and simulation truth are required")
    start = max(min(rows) for rows in channels.values())
    end = min(max(rows) for rows in channels.values())
    timeline = np.arange(start, end, .1)
    valid = np.ones(len(timeline), dtype=bool)
    views = []
    for rows in channels.values():
        ts = np.array(sorted(rows))
        data = np.array([rows[t] for t in ts])
        data[:, 2] = np.unwrap(data[:, 2])
        j = np.clip(np.searchsorted(ts, timeline), 1, len(ts)-1)
        valid &= ts[j]-ts[j-1] <= .25
        views.append(np.column_stack([np.interp(timeline, ts, component) for component in data.T]))
    rate_ts = np.asarray(sorted(rates))
    trace = OdometryYaw()
    gyro = np.full((len(timeline), 2), np.nan)
    cursor = 0
    for i,t in enumerate(timeline):
        end = min(int(np.searchsorted(rate_ts,t))+1, len(rate_ts))
        while cursor < end:
            ts = rate_ts[cursor]
            trace.add(ts, rates[ts])
            cursor += 1
        estimate = trace.at(t)
        if estimate is not None:
            gyro[i] = estimate
    return views[0], views[1], valid, gyro


def score(bag):
    odom, truth, valid, gyro = poses(bag)
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(odom[:, :2], axis=0), axis=1))]
    a = np.r_[0., np.cumsum(np.abs(np.diff(odom[:, 2])))]
    gaps = np.r_[0, np.cumsum(~valid)]
    samples = []
    for offset in (2, 4, 8, 16, 32, 64):
        first = np.arange(0, len(odom)-offset, 3)
        first = first[gaps[first+offset+1] == gaps[first]]
        last = first+offset
        yaw = truth[first, 2]-odom[first, 2]
        c, sn = np.cos(yaw), np.sin(yaw)
        dx, dy = (odom[last, :2]-odom[first, :2]).T
        aligned = np.column_stack((c*dx-sn*dy, sn*dx+c*dy))
        error = np.linalg.norm(aligned-(truth[last, :2]-truth[first, :2]), axis=1)
        heading = np.abs((truth[last, 2]-truth[first, 2]) - (odom[last, 2]-odom[first, 2]))
        delta = np.where(gyro[first, 0] == gyro[last, 0],
                         np.abs(gyro[last, 1]-gyro[first, 1]-(odom[last, 2]-odom[first, 2])), np.nan)
        # Include stationary windows. They expose attitude drift at rest.
        samples.append(np.column_stack((s[last]-s[first], a[last]-a[first], error, heading, delta)))
    s, a, error, heading, delta = np.concatenate(samples).T
    cfg = DepthConfig()
    result = {}
    for r in (.6, 1.6, 4.):
        bound = s*cfg.odom_position_drift + a*cfg.odom_turn_position_drift
        bound += (r+s)*(s*cfg.odom_heading_drift + a*cfg.odom_turn_heading_drift)
        available = np.isfinite(delta)
        budget = np.where(available, 1., min(1.,RetainedObjects.collision_horizon_m/r))*cfg.registration_error_m
        keep = bound + (r+s)*np.where(available,delta,0.) <= budget
        residual = (error+(r+s)*heading)[keep]
        result[str(r)] = dict(retained=len(residual), total=len(s), twist_available=int(available.sum()),
                              p99_error_m=round(float(np.quantile(residual,.99)),4) if len(residual) else None,
                              above_15cm=int(np.count_nonzero(residual > .15)))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, nargs="+")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    data = [{"bag": str(bag), "range_m": score(bag)} for bag in args.bag]
    rendered = json.dumps(data, indent=2)
    if args.output:
        args.output.write_text(rendered+"\n", encoding="utf8")
    print(rendered)
