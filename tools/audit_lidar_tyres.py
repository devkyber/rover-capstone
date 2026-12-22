# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard"]
# ///
"""Attribute stop-causing recorded laser endpoints to time-matched CAD wheel outlines.

Run beside the same replay sources that generated the supplied stop audit. The
input must contain upright reconstructed scans and the paired raw scanner topic.
"""
import argparse
from bisect import bisect_right
from collections import defaultdict
import json
from pathlib import Path

from mcap_ros2.reader import read_ros2_messages
import numpy as np
import yaml

import replay_d455 as replay


def stop_bins(sample, body, cmd, config):
    _, ranges, amin, inc, lo, hi, rotation, origin = sample[:8]
    ids = np.flatnonzero((ranges >= lo) & (ranges <= hi))
    angles = amin + ids * inc
    scan = np.column_stack((ranges[ids]*np.cos(angles), ranges[ids]*np.sin(angles), np.zeros(len(ids))))
    points = (((scan @ rotation.T + origin) - body[:3, 3]) @ body[:3, :3])[:, :2]
    half = np.max(np.abs(np.reshape(config["points"], (-1, 2))), axis=0)
    inside = np.all((points >= -half) & (points < half), axis=1)
    if np.count_nonzero(inside) >= config["max_points"]:
        return ids[inside]
    # Humble also returns a zero time-to-contact for its first predicted pose.
    dt = config["simulation_time_step"]
    turn = cmd[2]*dt
    c, s = np.cos(turn), np.sin(turn)
    first = (points-cmd[:2]*dt) @ np.array([[c, -s], [s, c]])
    inside = np.all((first >= -half) & (first < half), axis=1)
    if np.count_nonzero(inside) <= config["max_points"]:
        raise ValueError("recorded stop and reconstructed laser polygon disagree")
    return ids[inside]


def tyre_gap(points, steering, wheels, radius, half_width):
    """Distance [m] from a measured endpoint to the nearest finite tyre cylinder."""
    gaps = []
    for k, wheel in enumerate(wheels):
        a = steering[:, k]
        c, s = np.cos(a), np.sin(a)
        dx, dy = points[:, 0]-wheel["x"], points[:, 1]-wheel["y"]
        axial = np.abs(-dx*s + dy*c-wheel["offset"])
        radial = np.hypot(dx*c + dy*s, points[:, 2])
        gaps.append(np.hypot(np.maximum(0., axial-half_width), np.maximum(0., radial-radius)))
    return np.min(gaps, axis=0)


def front_ranges(theta, steering, wheel, origin, radius, half_width):
    """First horizontal ray intersection with the two slabs of a tyre's scan-plane section."""
    dx, dy = origin[0]-wheel["x"], origin[1]-wheel["y"]
    c, s = np.cos(steering), np.sin(steering)
    along, across = dx*c+dy*s, -dx*s+dy*c-wheel["offset"]
    extent = np.sqrt(max(0., radius**2-origin[2]**2))
    direction = theta-steering
    lo, hi = [], []
    for start, slope, size in [(along, np.cos(direction), extent), (across, np.sin(direction), half_width)]:
        parallel = abs(slope) < 1e-12
        divisor = np.where(parallel, 1., slope)
        a, b = (-size-start)/divisor, (size-start)/divisor
        lo.append(np.where(parallel, np.where(abs(start)<=size, -np.inf, np.inf), np.minimum(a,b)))
        hi.append(np.where(parallel, np.where(abs(start)<=size, np.inf, -np.inf), np.maximum(a,b)))
    first = np.maximum(0., np.maximum(lo[0], lo[1]))
    intersects = (first <= np.minimum(hi[0], hi[1])) & (abs(origin[2]) < radius)
    return np.where(intersects, first, np.inf)


def load_inputs(run, stamps, names):
    """Keep only selected raw scans, plus the encoder stream in their time span."""
    raw, states, receipt, mount = {}, [], [], None
    bag = str(next((run/"bag").glob("*.mcap")))
    for rec in read_ros2_messages(bag, topics=["/tf_static"]):
        for tf in rec.ros_msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == ("chassis_link", "laser"):
                mount = replay.transform(tf.transform)
    if mount is None:
        raise ValueError("missing archived laser mount")
    begin, end = min(stamps)-2_000_000_000, max(stamps)+2_000_000_000
    for rec in read_ros2_messages(bag, topics=["/scan", "/rover/wheel_states"], start_time=begin, end_time=end):
        msg = rec.ros_msg
        t = replay.stamp(msg.header)
        if rec.channel.topic == "/scan":
            # laser_evidence stores seconds as float64. Round both keys identically.
            if round(t/1e9*1e9) in stamps:
                raw[round(t/1e9*1e9)] = t, rec.log_time_ns, msg
        else:
            angles = {w.name:w.steer for w in msg.wheels}
            if all(np.isfinite(angles.get(n, np.nan)) for n in names):
                states.append([t/1e9] + [angles[n] for n in names])
                receipt.append(rec.log_time_ns)
    return raw, mount, np.asarray(states), receipt


def counts(bins, raw, mount, states, receipt, rig, cad, lidar):
    result = defaultdict(list)
    restored = defaultdict(list)
    angles = []
    if not np.allclose(mount[:3, 2], [0., 0., 1.], atol=1e-6):
        raise ValueError("scan-plane calibration diagnostic requires a horizontal scanner in chassis")
    for stamp, ids in bins.items():
        t, arrival, msg = raw[stamp]
        ix = np.array(sorted(ids))
        theta = msg.angle_min + ix*msg.angle_increment
        r = np.asarray(msg.ranges)[ix]
        rays = np.column_stack((r*np.cos(theta), r*np.sin(theta), np.zeros(len(ix))))
        points = rays @ mount[:3, :3].T + mount[:3, 3]
        beam = t/1e9 + msg.scan_time*np.mod(np.deg2rad(lidar["angle_offset_deg"])-theta, 2*np.pi)/(2*np.pi)
        received = bisect_right(receipt, min(arrival, t+round(msg.scan_time*1e9)))
        hist = states[max(0, received-32):received]
        if len(hist) == 0 or np.any(np.diff(hist[:, 0]) < 0):
            raise ValueError("no ordered steering for this scan")
        timely = np.min(abs(beam[:, None]-hist[:, 0]), axis=1) <= .045
        j = np.searchsorted(hist[:, 0], beam)
        before = hist[np.maximum(0, j-1), 0]
        after = hist[np.minimum(len(hist)-1, j), 0]
        bracket = ((after == beam) | ((before <= beam) & (beam <= after)
                   & (beam-before <= .045) & (after-beam <= .045)))
        steering = np.column_stack([np.interp(beam, hist[:, 0], a) for a in hist[:, 1:].T])
        result["fresh"].append(timely)
        result["range_m"].append(r)
        result["body_xy"].append(np.all(abs(points[:, :2]) <= cad["body_half"], axis=1))
        chassis = ((points[:, 2] >= cad["body_vertical"][0]) & (points[:, 2] <= cad["body_vertical"][1]))
        result["body_solid"].append(result["body_xy"][-1] & chassis)
        # Mis-signed steering is a diagnostic counterfactual only.
        for label, value in [("cad", steering), ("sign_reversed_cad", -steering)]:
            result[label].append(tyre_gap(points, value, rig, cad["tyre_outer_radius"], cad["tyre_width"]/2))
        result["echo_envelope"].append(tyre_gap(points, steering, rig,
                                       cad["wheel_radius"]+lidar["tyre_radius_margin"], lidar["tyre_echo_half_width"]))
        # Previously masked residuals are diagnostic candidates, not labelled tyre returns.
        formerly_masked = (result["echo_envelope"][-1] == 0) & timely
        bearing = np.arctan2(points[:,1]-mount[1,3], points[:,0]-mount[0,3])
        faces = np.stack([front_ranges(bearing, steering[:, k], wheel, mount[:3, 3],
                                      cad["tyre_outer_radius"], cad["tyre_width"]/2)
                          for k,wheel in enumerate(rig)], axis=1)
        nearest = faces.min(axis=1)
        restored["no_encoder_bracket"].append(formerly_masked & ~bracket)
        restored["outside_tyre_bearings"].append(formerly_masked & bracket & ~np.isfinite(nearest))
        in_front = formerly_masked & bracket & (nearest > r+3e-8) & np.isfinite(nearest)
        restored["in_front"].append(in_front)
        restored["in_front_mm"].append(1000*(nearest[in_front]-r[in_front]))
        restored["ray_crosses"].append(formerly_masked & bracket & (nearest <= r+3e-8))
        angles.append(steering)
    values = {k:np.concatenate(v) for k, v in result.items()}
    fresh = values["fresh"]
    front = np.concatenate(restored["in_front_mm"])
    return {
        "unique_scans": len(bins), "contributing_endpoints": len(fresh), "timely_encoder": int(fresh.sum()),
        "inside": {k:int(np.sum((values[k] == 0) & fresh)) for k in ("cad", "echo_envelope", "sign_reversed_cad")},
        "cad_gap_mm_min_p50_max": (1000*np.percentile(values["cad"][fresh], [0, 50, 100])).tolist(),
        "echo_gap_mm_min_p50_max": (1000*np.percentile(values["echo_envelope"][fresh], [0, 50, 100])).tolist(),
        "range_m_min_p50_max": np.percentile(values["range_m"], [0, 50, 100]).tolist(),
        "within_chassis_xy": int(values["body_xy"].sum()), "within_chassis_box": int(values["body_solid"].sum()),
        "measured_steer_deg_min_max_by_wheel": np.rad2deg(np.percentile(np.concatenate(angles), [0, 100], axis=0)).T.tolist(),
        "previously_masked": {k:int(np.concatenate(v).sum()) for k,v in restored.items() if k != "in_front_mm"},
        "shortfall_to_first_cad_surface_mm_p10_p50_p90": np.percentile(front, [10,50,90]).tolist() if len(front) else []
    }


def calibration_samples(raw, mount, states, receipt, wheels, cad, lidar):
    """One observation per wheel and scan, selected by predicted bearing alone."""
    rows = []
    origin = mount[:3, 3]
    yaw = np.arctan2(mount[1, 0], mount[0, 0])
    for stamp, (t, arrival, scan) in sorted(raw.items()):
        r = np.asarray(scan.ranges)
        angle = scan.angle_min + np.arange(len(r))*scan.angle_increment
        phase = np.mod(np.deg2rad(lidar["angle_offset_deg"])-angle, 2*np.pi)/(2*np.pi)
        beam = t/1e9 + scan.scan_time*phase
        received = bisect_right(receipt, min(arrival,t+round(scan.scan_time*1e9)))
        hist = states[max(0, received-32):received]
        if len(hist) < 2:
            continue
        j = np.searchsorted(hist[:,0], beam)
        valid = ((j > 0) & (j < len(hist)) & np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max))
        valid &= (beam-hist[np.maximum(0,j-1),0] <= .045) & (hist[np.minimum(j,len(hist)-1),0]-beam <= .045)
        for k, (name, wheel) in enumerate(wheels.items()):
            steer = np.interp(beam, hist[:,0], hist[:,k+1])
            def face(bearing, origin):
                return front_ranges(bearing, steer, wheel, origin, cad["tyre_outer_radius"], cad["tyre_width"]/2)
            bearing = angle+yaw
            first = face(bearing, origin)
            # Omit angular silhouettes. External range is deliberately not gated
            # against the expected CAD distance when selecting these observations.
            inner = valid & np.isfinite(first) & np.isfinite(face(bearing-.015, origin)) & np.isfinite(face(bearing+.015, origin))
            shifted_x = face(bearing, origin+np.array([.0001,0.,0.]))
            shifted_y = face(bearing, origin+np.array([0.,.0001,0.]))
            inner &= np.isfinite(shifted_x) & np.isfinite(shifted_y)
            if inner.sum() < 5:
                continue
            rows.append(dict(wheel=name, steer_deg=float(np.rad2deg(np.median(steer[inner]))),
                             residual=float(np.median(r[inner]-first[inner])),
                             jac=[float(np.median((v[inner]-first[inner])/.0001)) for v in (shifted_x,shifted_y)]+[1.]))
    return rows


def cross_validate(samples):
    """Fit scanner x/y and a common range offset on one clip, score the other."""
    output = {}
    for clip, rows in samples.items():
        other = [r for k, v in samples.items() if clip != k for r in v]
        if not other or not rows:
            continue
        train = np.asarray([r["jac"] for r in rows])
        y = np.asarray([r["residual"] for r in rows])
        shift = np.zeros(3)
        for _ in range(8):
            # Huber weights, 5 mm turnover. Held-out samples never influence the estimate.
            weights = np.sqrt(.005 / np.maximum(.005, abs(y-train@shift)))
            shift = np.linalg.lstsq(train*weights[:,None], y*weights, rcond=None)[0]
        test = np.asarray([r["jac"] for r in other])
        actual = np.asarray([r["residual"] for r in other])
        groups = {}
        for wheel in sorted({r["wheel"] for r in other}):
            for group, lo, hi in [("straight",0.,3.), ("turning",3.,25.), ("turned",25.,180.)]:
                idx = np.array([r["wheel"]==wheel and lo <= abs(r["steer_deg"]) < hi for r in other])
                if np.any(idx):
                    groups[wheel+"_"+group] = {"samples": int(idx.sum()),
                        "signed_residual_mm_p50": float(1000*np.median(actual[idx])),
                        "corrected_signed_residual_mm_p50": float(1000*np.median((actual-test@shift)[idx]))}
        output[clip] = {"training_scan_wheels":len(rows), "held_out_scan_wheels":len(other),
                       "fit_mount_dx_dy_common_range_offset_mm": (1000*shift).tolist(),
                       "held_out_absolute_error_before_mm_p50_p90": (1000*np.percentile(abs(actual),[50,90])).tolist(),
                       "held_out_absolute_error_after_mm_p50_p90": (1000*np.percentile(abs(actual-test@shift),[50,90])).tolist(),
                       "held_out_groups": groups}
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("audit", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    def config(path):
        return yaml.safe_load(path.read_text(encoding="utf8"))
    root = replay.ROOT/"ros2_ws/src"
    cad = config(root/"rover_sim/config/d200_geometry.yaml")
    drive = config(root/"rover_drive/config/rover.yaml")["drive"]["ros__parameters"]
    cad.update({k: drive[k] for k in ("tyre_outer_radius", "tyre_width") if k in drive})
    lidar = config(root/"rover_lidar/config/lidar.yaml")["lidar"]["ros__parameters"]
    if config(args.run/"config/rover.yaml")["drive"]["ros__parameters"]["wheel_radius"] != cad["wheel_radius"]:
        raise ValueError("D200 CAD audit requires a D200 capture")
    odom = replay.odometry(args.run)
    audit = json.loads(args.audit.read_text(encoding="utf8"))
    arrival, scans = replay.lidar_evidence(args.run, odom, tyre_filter_mode=audit.get("tyre_filter_override"))
    approach = replay.command_guard_config()[2]["FootprintApproach"]
    summary, samples = {}, {}
    for clip, data in audit["clips"].items():
        bins = defaultdict(set)
        held = [r for r in data["commands"] if r["downstream"].get("source") == "lidar"]
        for row in held:
            t = row["t"]
            scan = scans[bisect_right(arrival, t)-1]
            if scan[2] != 0 or scan[-1] != "reconstructed":
                raise ValueError("raw-bin audit supports reconstructed upright scans with angle_min zero")
            indices = stop_bins(scan, replay.vehicle_pose(t, odom), np.asarray(row["twist"])*row["downstream"]["selector_scale"], approach)
            bins[round(scan[0]*1e9)].update(map(int, indices))
        entry = {"held_commands":len(held)}
        selected = {round(scans[bisect_right(arrival,r["t"])-1][0]*1e9) for r in data["commands"]
                    if r["translating"] and r["downstream"].get("fresh_lidar")}
        wheels = drive["wheels"]
        raw, mount, states, receipt = load_inputs(args.run, selected, wheels)
        samples[clip] = calibration_samples(raw, mount, states, receipt, wheels, cad, lidar)
        if bins:
            entry.update(counts(bins, raw, mount, states, receipt, list(wheels.values()), cad, lidar))
        summary[clip] = entry
    summary["held_out_calibration"] = cross_validate(samples)
    args.output.write_text(json.dumps(summary, indent=2)+"\n", encoding="utf8")


if __name__ == "__main__":
    main()
