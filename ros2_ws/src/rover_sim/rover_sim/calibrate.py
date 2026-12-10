"""Measure sensor noise from a run bag and suggest rover_sim settings.

  ros2 run rover_sim calibrate <run>/bag [--out report.json]

Uses the parts of the run where the rover stands still (every drive servo
below 0.05 rad/s, or the whole bag when no wheel data was recorded, as on a
bench with the drive servos missing):

  IMU   gyro mean (bias) and per-sample standard deviation per axis,
        accelerometer standard deviation and |a| (gravity scale), sample rate
  LiDAR per-beam range standard deviation over time vs mean range, fitted as
        sigma = a + b * range; dropout rate of beams that usually return;
        scan rate and beams per scan

Applied to a simulation bag it must give back the values in sim.yaml
(gyro_noise_dps, lidar_sigma, lidar_dropout), which checks the method;
applied to a vehicle bag it gives measured values for sim.yaml.
"""
import argparse
import json
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = ("/imu/mpu/data_raw", "/scan", "/rover/wheel_states")


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
    out = {t: [] for t in TOPICS}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        out[topic].append((t_ns * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return out


def still_intervals(wheels, gap=0.5):
    """[(t0, t1)] where every drive servo turns slower than 0.05 rad/s."""
    if not wheels:
        return None
    spans, start, last = [], None, None
    for t, m in wheels:
        still = all(abs(w.wheel_rate) < 0.05 for w in m.wheels)
        if still and start is None:
            start = t
        if (not still or (last is not None and t - last > gap)) and start is not None:
            spans.append((start, last if not still else t))
            start = None if not still else t
        last = t
    if start is not None:
        spans.append((start, last))
    return [(a + 1.0, b - 1.0) for a, b in spans if b - a > 4.0]     # drop the edges


def inside(t, spans):
    return spans is None or any(a <= t <= b for a, b in spans)


def imu_stats(samples, spans):
    s = [(t, m) for t, m in samples if inside(t, spans)]
    if len(s) < 200:
        return None
    g = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for _, m in s])
    a = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for _, m in s])
    stamps = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in s])
    dt = np.diff(stamps)
    rate = 1.0 / np.median(dt[dt > 0]) if (dt > 0).any() else None
    return {"samples": len(s), "rate_hz": round(float(rate), 1) if rate else None,
            "gyro_bias_dps": np.round(np.degrees(g.mean(0)), 3).tolist(),
            "gyro_noise_dps": np.round(np.degrees(g.std(0)), 4).tolist(),
            "accel_noise": np.round(a.std(0), 4).tolist(),
            "accel_norm": round(float(np.linalg.norm(a.mean(0))), 4)}


def lidar_stats(scans, spans):
    """Per-beam statistics inside each standstill separately (the scene differs
    between stops), pooled afterwards."""
    groups = [[m for t, m in scans if a <= t <= b] for a, b in spans] if spans else [[m for _, m in scans]]
    groups = [g for g in groups if len(g) >= 20]
    if not groups:
        return None
    s = [m for g in groups for m in g]
    n = min(len(m.ranges) for m in s)
    means, stds, drop_num, drop_den, returns = [], [], 0, 0, []
    for g in groups:
        r = np.array([np.asarray(m.ranges[:n], float) for m in g])
        r[(r < g[0].range_min) | (r > g[0].range_max)] = np.inf
        finite = np.isfinite(r)
        returns.append(finite.sum(1).mean())
        usual = finite.mean(0) > 0.8                 # beams that normally return
        drop_num += int((~finite[:, usual]).sum())
        drop_den += int(usual.sum()) * len(g)
        for k in np.nonzero(usual)[0]:
            v = r[finite[:, k], k]
            if len(v) > 10:
                means.append(v.mean())
                stds.append(v.std())
    dropout = drop_num / drop_den if drop_den else None
    finite = np.array(returns)
    means, stds = np.array(means), np.array(stds)
    fit = None
    if len(means) > 20:
        # Robust line sigma = a + b r: least squares after dropping the top 5 %
        # (beams on edges jump between two surfaces).
        keep = stds < np.percentile(stds, 95)
        A = np.stack([np.ones(keep.sum()), means[keep]], 1)
        (a, b), *_ = np.linalg.lstsq(A, stds[keep], rcond=None)
        fit = {"sigma_at_0m": round(float(a), 4), "per_m": round(float(b), 4),
               "beams_used": int(keep.sum())}
    stamps = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in s])
    rate = 1.0 / np.median(np.diff(stamps))
    return {"scans": len(s), "rate_hz": round(float(rate), 2), "beams": n,
            "angle_increment_deg": round(math.degrees(s[0].angle_increment), 4),
            "standstills": len(groups),
            "returns_per_scan": round(float(finite.mean()), 1),
            "dropout": round(dropout, 4) if dropout is not None else None,
            "median_std_m": round(float(np.median(stds)), 4) if len(stds) else None,
            "range_m": [round(float(means.min()), 2), round(float(means.max()), 2)] if len(means) else None,
            "sigma_fit": fit}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--out")
    args = ap.parse_args()
    data = read(args.bag)
    spans = still_intervals(data["/rover/wheel_states"])
    rep = {"bag": args.bag,
           "still_intervals_s": None if spans is None else [[round(a, 1), round(b, 1)] for a, b in spans],
           "imu": imu_stats(data["/imu/mpu/data_raw"], spans),
           "lidar": lidar_stats(data["/scan"], spans)}
    text = json.dumps(rep, indent=2)
    print(text)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text + "\n")
