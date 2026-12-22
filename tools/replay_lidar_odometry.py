# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard"]
# ///
"""Read-only A/B replay of the local ESKF against the recorded SLAM trajectory."""
import argparse
from bisect import bisect_left
from collections import Counter, deque
import json
import math
from pathlib import Path
import sys
from time import perf_counter_ns

from mcap_ros2.reader import read_ros2_messages
import numpy as np
import yaml

from replay_d455 import ROOT, lidar_evidence, odometry, stamp, transform, vehicle_pose

for package in ("rover_core", "rover_estimation"):
    sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / package))

from rover_core.swerve import Wheel, WheelMeasurement
from rover_estimation.eskf import wrap
from rover_estimation.estimator import Estimator, EstimatorConfig
from rover_estimation.lidar_odometry import Scan, rotation


IMU = "/imu/mpu/data_raw"
WHEELS = "/rover/wheel_states"
RESET = "/rover/estimation/reset"
ODOM = "/odometry/local"


def xyz(v):
    return (v.x, v.y, v.z)


def make_estimator(run):
    def parameters(file, node):
        path = run / "config" / file
        return yaml.safe_load(path.read_text(encoding="utf-8"))[node]["ros__parameters"]

    e, d = parameters("estimation.yaml", "estimator"), parameters("rover.yaml", "drive")
    wheels = [Wheel(name, w["x"], w["y"], w.get("offset", 0.0)) for name, w in d["wheels"].items()]
    return Estimator(EstimatorConfig(), wheels, d["wheel_radius"],
                     d.get("flip_axis", "roll"), np.deg2rad(e["imu_rpy_deg"]), e["imu_position"])


def upright_inputs(run, trajectory):
    # Use recorded upright scans or the field replay's wheel-echo reconstruction
    # with exact-stamp relay TF. Undo its odom projection to supply base extrinsics.
    durations = {}
    times, samples = lidar_evidence(run, trajectory, scan_durations=durations)
    source_counts = Counter()
    inputs = []
    for receipt, data in zip(times, samples):
        t, ranges, amin, step, rmin, rmax, rot, pos, _, source = data
        body = vehicle_pose(round(t * 1e9), trajectory)
        if body is None:
            continue
        mount_xy = (body[:3, :3].T @ (pos - body[:3, 3]))[:2]
        mount_rot = body[:3, :3].T @ rot
        yaw = math.atan2(mount_rot[1, 0], mount_rot[0, 0])
        inputs.append((receipt, Scan(t, ranges, amin, step, rmin, rmax, tuple(mount_xy), yaw,
                                    durations[t])))
        source_counts[source] += 1
    gaps = np.diff(sorted(durations))
    cadence = {"scan_hz": float(1 / np.mean(gaps)), "max_scan_gap_ms": float(1000 * max(gaps))} if len(gaps) else {}
    return inputs, source_counts, cadence


def stats(values):
    if not len(values):
        return None
    return dict(mean=float(np.mean(values)), p50=float(np.median(values)),
                p95=float(np.percentile(values, 95)), last=float(values[-1]))


def relative_windows(times, corrections, duration):
    """One start per second; stable if map <- odom stays within 2 cm and 1°."""
    last = -math.inf
    for i, t in enumerate(times):
        if t < last + 1.0:
            continue
        j = bisect_left(times, t + duration, lo=i+1)
        if j == len(times) or times[j] > t + duration + 0.1:
            continue
        if max(np.diff(times[i:j+1])) > 0.1:
            continue
        change = corrections[i:j+1] - corrections[i]
        angle = (change[:, 2] + math.pi) % math.tau - math.pi
        stable = (np.max(np.hypot(*change[:, :2].T)) <= 0.02
                  and np.max(np.abs(angle)) <= math.radians(1))
        yield i, j, stable
        last = t


def trajectory_errors(samples):
    """Align once per reset. Score relative translation over 1 s and 10 s windows."""
    errors = {metric: ([], []) for metric in
              ("start_aligned_m", "relative_1s_m", "stable_relative_1s_m", "relative_10s_m")}
    for rows in samples:
        if not rows:
            continue
        times, off, on, reference, correction = zip(*rows)
        ref = np.asarray(reference)
        short = list(relative_windows(times, np.asarray(correction), 1.0))
        long = list(relative_windows(times, np.asarray(correction), 10.0))
        for index, estimate in enumerate((off, on)):
            est = np.asarray(estimate)
            aligned = (est[:, :2] - est[0, :2]) @ rotation(ref[0, 2] - est[0, 2]).T + ref[0, :2]
            errors["start_aligned_m"][index].extend(np.linalg.norm(aligned - ref[:, :2], axis=1))
            for windows, metric in ((short, "relative_1s_m"), (long, "relative_10s_m")):
                for i, j, stable in windows:
                    ref_step = rotation(-ref[i, 2]) @ (ref[j, :2] - ref[i, :2])
                    est_step = rotation(-est[i, 2]) @ (est[j, :2] - est[i, :2])
                    error = float(np.linalg.norm(est_step - ref_step))
                    errors[metric][index].append(error)
                    if stable and metric == "relative_1s_m":
                        errors["stable_relative_1s_m"][index].append(error)
    return {"samples": len(errors["start_aligned_m"][0]),
            "samples_1s": len(errors["relative_1s_m"][0]),
            "samples_stable_1s": len(errors["stable_relative_1s_m"][0]),
            "samples_10s": len(errors["relative_10s_m"][0]),
            **{metric: dict(zip(("off", "on"), map(stats, values))) for metric, values in errors.items()}}


def replay(run):
    bags = sorted((run / "bag").glob("*.mcap"))
    if len(bags) != 1:
        raise ValueError(f"{run.name}: expected a single MCAP segment, found {len(bags)}")
    trajectory = odometry(run)
    scans, sources, cadence = upright_inputs(run, trajectory)
    off, on = make_estimator(run), make_estimator(run)
    estimators = off, on
    cursor, pending = 0, deque(maxlen=4)
    reasons = Counter()
    timing, attempts = [], []
    status_counts = Counter()
    samples = [[]]
    slam = None
    correction = None
    moving = 0
    for rec in read_ros2_messages(str(bags[0]), topics=[IMU, WHEELS, RESET, ODOM, "/tf"]):
        m = rec.ros_msg
        topic = rec.channel.topic
        now = rec.log_time_ns
        while cursor < len(scans) and scans[cursor][0] <= now:
            if on.aligned:
                pending.append(scans[cursor][1])
            cursor += 1
        while pending and (on.t >= pending[0].midpoint or now * 1e-9 - pending[0].t > on.cfg.lidar.max_age_s):
            scan = pending.popleft()
            if now * 1e-9 - scan.t > on.cfg.lidar.max_age_s:
                reasons["expired"] += 1
                continue
            start = perf_counter_ns()
            why = on.add_lidar_scan(scan)
            ms = (perf_counter_ns() - start) * 1e-6
            timing.append(ms)
            if why is not None:
                attempts.append(ms)
                reasons[why] += 1

        if topic == IMU:
            t = stamp(m.header) * 1e-9
            for est in estimators:
                est.add_imu(t, xyz(m.angular_velocity), xyz(m.linear_acceleration))
        elif topic == WHEELS:
            t = (stamp(m.header) or now) * 1e-9
            measurements = [WheelMeasurement(w.name, w.steer, w.steer_rate, w.wheel_rate,
                                                 0.0 if w.hardware_error else 1.0) for w in m.wheels]
            for est in estimators:
                est.add_wheels(t, measurements)
        elif topic == RESET:
            status_counts.update(on.counts)
            for est in estimators:
                est.reset()
            pending.clear()
            samples.append([])
        elif topic == "/tf":
            for tf in m.transforms:
                if (tf.header.frame_id, tf.child_frame_id) == ("map", "odom"):
                    slam = transform(tf.transform)
                    correction = (*slam[:2, 3], math.atan2(slam[1, 0], slam[0, 0]))
        elif all(e.aligned for e in estimators) and slam is not None and (
                m.header.frame_id, m.child_frame_id) == ("odom", "base_link"):
            # Latest map correction received at the time of the recorded odom sample.
            p, q = m.pose.pose.position, m.pose.pose.orientation
            ref_pos = slam[:3, :3] @ xyz(p) + slam[:3, 3]
            ref_yaw = correction[2] + math.atan2(
                2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.y ** 2 + q.z ** 2))
            estimates = [(*e.base_position()[:2], e.base_rpy()[2]) for e in estimators]
            samples[-1].append((stamp(m.header) * 1e-9, *estimates, (*ref_pos[:2], wrap(ref_yaw)), correction))
            v = m.twist.twist.linear
            moving += math.hypot(v.x, v.y) > 0.02

    status_counts.update(on.counts)
    return {"run": run.name, "upright_scans": dict(sources), **cadence, "pair_results": dict(reasons),
            "slip_detections": status_counts["lidar_slip_events"],
            "ms_per_scan": stats(timing), "ms_per_attempted_pair": stats(attempts),
            "moving_reference_samples": int(moving), **trajectory_errors(samples)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("--run", action="append", help="Select one or more run directory names")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    runs = [args.runs / name for name in args.run] if args.run else sorted(
        path for path in args.runs.iterdir() if (path / "bag").is_dir())
    if not runs:
        parser.error("no run directories with a bag")
    report = []
    for run in runs:
        result = replay(run)
        report.append(result)
        print(json.dumps(result), flush=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
