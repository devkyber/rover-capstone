# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard"]
# ///
"""Audit the vehicle tyre mask and Humble LiDAR-only monitor on escape clips.

The boot bag supplies scans, encoders, TF and commands. The native depth
exposures define the same command windows as replay_d455.py. No depth points
are supplied to the monitor. This audit does not label materials or objects.
"""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from dataclasses import dataclass
import json
from pathlib import Path

from mcap_ros2.reader import read_ros2_messages
import numpy as np
import yaml

import replay_d455 as replay
from audit_lidar_tyres import calibration_samples, load_inputs, stop_bins, tyre_gap


@dataclass
class BeamAudit:
    removed: np.ndarray
    supported: np.ndarray
    gap_m: np.ndarray

    @property
    def in_envelope(self):
        return self.supported & (self.gap_m <= 1e-9)


def audit_beams(raw, masked, recorded, mount, states, receipt, wheels, radius, width, offset):
    """Independently check the binned endpoints in the physical chassis frame."""
    stamp, arrival, scan = recorded
    ranges = np.asarray(scan.ranges)
    # The archive's reconstruction keeps upright order and reverses inverted
    # order. Check the index pairing before using either stream for attribution.
    reverse = raw[2] < 0
    expected = ranges[::-1] if reverse else ranges
    if not np.array_equal(raw[1], expected, equal_nan=True):
        raise ValueError("reconstructed monitor bins do not match raw scan ordering")
    retained = masked[1][::-1] if reverse else masked[1]
    removed = np.isfinite(ranges) & np.isnan(retained)
    if not np.array_equal(ranges[~removed], retained[~removed], equal_nan=True):
        raise ValueError("mask modified a beam it did not mark unknown")

    theta = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    phase = np.mod(offset - theta, 2*np.pi) / (2*np.pi)
    beam_time = stamp/1e9 + phase*scan.scan_time
    received = bisect_right(receipt, min(arrival, stamp + round(scan.scan_time*1e9)))
    history = states[max(0, received-32):received]
    supported = np.zeros(len(ranges), dtype=bool)
    gaps = np.full(len(ranges), np.inf)
    if len(history):
        t = history[:, 0]
        # Match the driver's clock-reset behavior and nearest-sample deadline.
        resets = np.flatnonzero(np.diff(t) < 0)
        if resets.size:
            history = history[resets[-1]+1:]
            t = history[:, 0]
        j = np.searchsorted(t, beam_time)
        age = np.minimum(abs(beam_time - t[np.maximum(j-1, 0)]),
                         abs(beam_time - t[np.minimum(j, len(t)-1)]))
        supported = (age <= .045) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        s = supported
        rays = np.column_stack((ranges[s]*np.cos(theta[s]), ranges[s]*np.sin(theta[s]), np.zeros(s.sum())))
        xyz = rays @ mount[:3, :3].T + mount[:3, 3]
        steering = np.column_stack([np.interp(beam_time[s], t, a) for a in history[:, 1:].T])
        gaps[s] = tyre_gap(xyz, steering, list(wheels.values()), radius, width)
    if reverse:
        return BeamAudit(removed[::-1], supported[::-1], gaps[::-1])
    return BeamAudit(removed, supported, gaps)


def clip_exposures(path, odom, chassis):
    """Use the archived native-depth timing gates without running perception."""
    arrivals, captures = [], []
    for rec in read_ros2_messages(str(path), topics=[replay.DEPTH]):
        capture = replay.stamp(rec.ros_msg.header)
        age = rec.log_time_ns - capture
        arrivals.append(rec.log_time_ns)
        captures.append(capture if (-50_000_000 <= age < 350_000_000
                        and replay.vehicle_pose(capture, odom) is not None
                        and replay.vehicle_pose(capture, chassis) is not None) else None)
    if not arrivals:
        raise ValueError(f"no native depth exposures to delimit {path.parent.name}")
    return arrivals, captures


def clip_commands(exposures, timeline, odom, raw, masked, audits, config):
    arrivals, captures = exposures
    times, commands, _ = timeline
    half = np.max(np.abs(np.reshape(config["FootprintApproach"]["points"], (-1, 2))), axis=0)
    counts = Counter(translations=0, raw_stops=0, raw_slows=0, masked_stops=0, masked_slows=0,
                     masked_static_stops=0, outside_envelope_stops=0, outside_envelope_slows=0,
                     masked_interventions_matched_outside_envelope=0, missing_scan=0, missing_odometry=0)
    witnesses = defaultdict(set)
    empty = np.empty((0, 3))
    for i in range(bisect_left(times, arrivals[0]), bisect_right(times, arrivals[-1])):
        t, cmd = times[i], commands[i]
        capture = captures[bisect_right(arrivals, t)-1]
        if capture is None or not 0 <= t-capture < 350_000_000 or np.hypot(*cmd[:2]) <= 1e-6:
            continue
        counts["translations"] += 1
        body = replay.vehicle_pose(t, odom)
        if body is None:
            counts["missing_odometry"] += 1
            continue
        _, points, fresh = replay.monitor_points(empty, body, t, raw, config)
        if not fresh:
            counts["missing_scan"] += 1
            continue
        _, filtered, _ = replay.monitor_points(empty, body, t, masked, config)
        j = bisect_right(raw[0], t)-1
        sample = raw[1][j]
        audit = audits[j]
        ranges, lo, hi = sample[1], sample[4], sample[5]
        valid = (ranges >= lo) & (ranges <= hi)
        outside = points[(audit.supported & ~audit.in_envelope)[valid]]
        scales = {}
        for label, xyz in (("raw", points), ("masked", filtered), ("outside_envelope", outside)):
            scale = scales[label] = replay.monitor_scale(xyz, cmd, config)
            counts[label+"_stops"] += scale == 0
            counts[label+"_slows"] += 0 < scale < 1
        counts["masked_interventions_matched_outside_envelope"] += (
            scales["masked"] < 1 and scales["masked"] == scales["outside_envelope"])
        if scales["masked"] == 0:
            approach = config["FootprintApproach"]
            inside = np.all((filtered >= -half) & (filtered < half), axis=1)
            counts["masked_static_stops"] += int(inside.sum() >= approach["max_points"])
            witnesses[j].update(map(int, stop_bins(masked[1][j], body, np.asarray(cmd), approach)))
    evidence = [(audits[j], sorted(bins)) for j, bins in witnesses.items()]
    gaps = [gap for a, bins in evidence for gap in a.gap_m[bins] if np.isfinite(gap)]
    return dict(counts, masked_stop_scans=len(witnesses),
                masked_stop_beams=sum(len(bins) for _, bins in evidence),
                masked_stop_beams_in_envelope=sum(int(a.in_envelope[bins].sum()) for a, bins in evidence),
                masked_stop_beams_missing_steering=sum(int((~a.supported[bins]).sum()) for a, bins in evidence),
                stop_beam_gap_mm_min_p50_max=(1000*np.percentile(gaps, [0, 50, 100])).tolist() if gaps else [])


def wheel_face_residuals(stamps, raw, mount, states, receipt, wheels, vehicle, lidar, odom):
    """Measure range residuals by motion using rays through the CAD silhouette."""
    cohorts = defaultdict(dict)
    for stamp in stamps:
        capture, _, scan = raw[stamp]
        period = scan.scan_time
        start = replay.vehicle_pose(capture, odom)
        end = replay.vehicle_pose(capture + round(period*1e9), odom)
        if start is None or end is None or period <= 0:
            continue
        speed = np.linalg.norm(end[:2, 3]-start[:2, 3])/period
        relative = start[:3, :3].T @ end[:3, :3]
        yaw_rate = abs(np.arctan2(relative[1, 0], relative[0, 0]))/period
        motion = "stationary" if speed < .01 and yaw_rate < .03 else "moving"
        cohorts[motion][stamp] = raw[stamp]

    result = {}
    for motion, samples in cohorts.items():
        rows = calibration_samples(samples, mount, states, receipt, wheels, vehicle, lidar)
        result[motion] = {"scans": len(samples), "wheels": {}}
        for name in wheels:
            residual = [r["residual"] * 1000 for r in rows if r["wheel"] == name]
            if residual:
                result[motion]["wheels"][name] = dict(
                    scan_wheel_samples=len(residual), signed_mm_p10_p50_p90=np.percentile(residual, [10, 50, 90]).tolist())
    return result


def replay_run(run):
    odom, chassis = replay.odometry(run), replay.chassis_poses(run)
    timeline = replay.read_commands(run)
    _, _, config = replay.command_guard_config()
    root = replay.ROOT / "ros2_ws/src"
    lidar = yaml.safe_load((root/"rover_lidar/config/lidar.yaml").read_text(encoding="utf8"))["lidar"]["ros__parameters"]
    vehicle = yaml.safe_load((root/"rover_drive/config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    recorded = yaml.safe_load((run/"config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    if recorded["wheel_radius"] != vehicle["wheel_radius"]:
        raise ValueError("the vehicle mask audit requires a recording with the configured wheel size")
    wheels = vehicle["wheels"]
    radius = vehicle["wheel_radius"] + lidar["tyre_radius_margin"]
    width = lidar["tyre_echo_half_width"]
    raw = replay.lidar_evidence(run, odom, tyre_filter_mode="off")
    masked = replay.lidar_evidence(run, odom, tyre_filter_mode="calibrated_echo")
    if raw[0] != masked[0] or [s[0] for s in raw[1]] != [s[0] for s in masked[1]]:
        raise ValueError("masked and unmasked monitor streams must have identical timestamps")
    clips = {path.parent.name: clip_exposures(path, odom, chassis) for path in sorted((run/"clips").glob("*/*.mcap"))}
    if not clips:
        raise ValueError("no escape clips in boot recording")
    windows = {name: range(max(0, bisect_right(raw[0], a[0])-1), bisect_right(raw[0], a[-1]))
               for name, (a, _) in clips.items()}
    indices = sorted(set().union(*windows.values()))
    if not all(windows.values()):
        raise ValueError("a recorded clip has no paired scans")
    stamp = {i: round(raw[1][i][0]*1e9) for i in indices}
    messages, mount, states, receipt = load_inputs(run, set(stamp.values()), wheels)
    audits = {i: audit_beams(raw[1][i], masked[1][i], messages[stamp[i]], mount, states, receipt,
                             wheels, radius, width, np.deg2rad(lidar["angle_offset_deg"])) for i in indices}
    report = dict(run=run.name, command_topic=replay.SELECTED, echo_radius_m=radius, echo_half_width_m=width,
                  working_source_sha256=replay.production_fingerprint(), clips={})
    for name, exposures in clips.items():
        window = windows[name]
        result = clip_commands(exposures, timeline, odom, raw, masked, audits, config)
        result.update(paired_scans=len(window), masked_beams=sum(int(audits[i].removed.sum()) for i in window),
                      removed_without_envelope_support=sum(int((audits[i].removed & ~audits[i].in_envelope).sum())
                                                           for i in window),
                      wheel_face_residuals=wheel_face_residuals([stamp[i] for i in window], messages, mount, states,
                                                               receipt, wheels, vehicle, lidar, odom))
        report["clips"][name] = result
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="archived boot directory containing bag/ and clips/")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    report = replay_run(args.run)
    output = json.dumps(report, indent=2)
    if args.output:
        args.output.write_text(output + "\n", encoding="utf8")
    print(output)
    return int(any(not clip["translations"] or clip["removed_without_envelope_support"]
                   or clip["missing_scan"] or clip["missing_odometry"] for clip in report["clips"].values()))


if __name__ == "__main__":
    raise SystemExit(main())
