"""Offline audit of tyre-adjacent returns. Never publishes or edits a scan.

Use a recording and the matching configuration directory. With /scan_external
we measure delivered data. Older recordings reconstruct the steering mask,
without knowledge of executor timing. The outer box is diagnostic only.
"""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_lidar"))
from rover_lidar.wheel_returns import WheelReturnFilter


def stamp(v):
    s = v.header.stamp
    return s.sec * 1_000_000_000 + s.nanosec


def correlate(scans, statuses, commands):
    """Pair by recorder time. Never fill gaps with zero or use stale EXPLORE."""
    states = [s[0] for s in statuses]
    times = [c[0] for c in commands]
    scans = sorted(scans)
    stamps = [s[0] for s in scans]
    rows = {key: dict(commands=Counter(), reasons=Counter(), no_route_recent=Counter())
            for key in ("band_hit", "band_clear")}
    for k, (t, hit) in enumerate(scans):
        i = bisect_right(states, t) - 1
        if i < 0 or t - states[i] > 750_000_000 or statuses[i][1] != "EXPLORE":
            continue
        row = rows["band_hit" if hit else "band_clear"]
        row["reasons"][statuses[i][2] or "unreported"] += 1
        if statuses[i][2] == "no route":
            start = t - 1_000_000_000
            j0 = bisect_left(stamps, start)
            window = scans[j0:k+1]
            # Require coverage before calling an interval clear.
            if any(seen for _, seen in window):
                prior = "hit"
            elif (window[0][0] - start > 200_000_000 or
                  any(b[0] - a[0] > 200_000_000 for a, b in zip(window, window[1:]))):
                prior = "unknown"
            else:
                prior = "clear"
            row["no_route_recent"][prior] += 1
        j = bisect_left(times, t)
        kind = "missing"
        if j < len(times) and times[j] - t <= 200_000_000:
            # Don't attribute a command from a subsequent mission.
            if all(s[1] == "EXPLORE" for s in statuses[i+1:bisect_right(states, times[j])]):
                kind = commands[j][1]
        row["commands"][kind] += 1
    return rows


def audit(path, config):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    def params(file, key):
        return yaml.safe_load((config/file).read_text(encoding="utf8"))[key]["ros__parameters"]

    drive = params("rover.yaml", "drive")
    lidar = params("lidar.yaml", "lidar")
    shape = params("nav2.yaml", "collision_monitor")["FootprintApproach"]
    half = np.asarray(drive["footprint_half"])
    vertices = np.abs(np.array(shape["points"]).reshape(-1, 2))
    outer = vertices.max(axis=0)
    diagonal = vertices.sum(axis=1).max()
    if any(lidar["mount_rpy_deg"]) or lidar["angle_offset_deg"]:
        raise ValueError("This audit supports a level D800 with zero angular offset only")
    wheels = [(name, v["x"], v["y"], v["offset"]) for name, v in drive["wheels"].items()]
    sensors = ["/scan", "/scan_external", "/rover/wheel_states", "/rover/mission_status", "/cmd_vel/nav"]
    statuses, commands, hits = [], [], []
    samples, scans, external = [], [], {}
    with path.open("rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        for _, channel, msg, data in reader.iter_decoded_messages(topics=sensors):
            if channel.topic == "/rover/mission_status":
                state = json.loads(data.data)
                statuses.append((msg.log_time, state.get("state"), state.get("pilot_reason")))
                continue
            if channel.topic == "/cmd_vel/nav":
                kind = ("translate" if np.hypot(data.linear.x, data.linear.y) > .001 else
                        "rotate" if abs(data.angular.z) > .001 else "zero")
                commands.append((msg.log_time, kind))
                continue
            t = stamp(data)
            if channel.topic == "/rover/wheel_states":
                samples.append((t, {w.name: w.steer for w in data.wheels if not w.hardware_error}))
            elif channel.topic == "/scan_external":
                external[t] = (np.asarray(data.ranges, dtype=np.float32), msg.log_time)
            else:
                if data.angle_min != 0 or not np.isclose(data.angle_increment*len(data.ranges), 2*np.pi):
                    raise ValueError("Unexpected raw scan geometry")
                scans.append((t, data.scan_time, np.asarray(data.ranges, dtype=np.float32), msg.log_time))
    if not scans or not samples:
        raise ValueError("Need raw scans and steering measurements")
    bins = len(scans[0][2])
    mask = WheelReturnFilter(wheels, drive["wheel_radius"], lidar["tyre_echo_half_width"],
                             lidar["tyre_radius_margin"], lidar["mount_xyz"], (1, 0, 0, 0), bins, 0.)
    samples.sort(key=lambda r: r[0])
    times = np.array([s[0] for s in samples])
    counts = Counter(raw_scans=len(scans))
    groups = {key: Counter() for key in ("straight", "steered", "other")}
    j = 0
    for t, duration, raw, logged in sorted(scans, key=lambda r: r[0]):
        while j < len(samples) and samples[j][0] <= t + duration*1e9:
            mask.update(samples[j][0]*1e-9, samples[j][1])
            j += 1
        if external:
            if t not in external:
                counts["missing_external"] += 1
                continue
            filtered, logged = external[t]
        else:
            filtered = raw.copy()
            filtered[mask.mask(raw, t*1e-9, duration)] = np.nan
        counts["paired"] += 1
        i = int(np.searchsorted(times, t + duration*5e8))
        group = "other"
        if i < len(samples) and abs(times[i]-t-duration*5e8) <= 45e6:
            angles = np.abs(np.degrees(list(samples[i][1].values())))
            if len(angles) == len(wheels):
                if angles.max() < 10:
                    group = "straight"
                elif angles.max() >= 45:
                    group = "steered"
        row = groups[group]
        row["scans"] += 1
        for key, ranges in (("raw", raw), ("filtered", filtered)):
            indices = np.flatnonzero((ranges >= lidar["range_min"]) &
                                     (ranges <= np.linalg.norm(outer)+np.linalg.norm(mask.origin)))
            xy = np.abs(mask.origin[:2] + mask.rays[:2, indices].T*ranges[indices, None])
            band = ((xy > half).any(axis=1) & (xy <= outer).all(axis=1) &
                    (xy.sum(axis=1) <= diagonal))
            row[key+"_points"] += int(band.sum())
            row[key+"_scans"] += int(band.any())
            if key == "filtered":
                hits.append((logged, bool(band.any())))
    if not counts["paired"]:
        raise ValueError("No matching external scans")
    return dict(source="recorded" if external else "reconstructed", coverage=counts,
                config_folder=config.parent.name,
                groups=groups, inner_half_m=half.tolist(), outer_vertices_m=shape["points"],
                explore_by_scan=correlate(hits, statuses, commands))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mcap", type=Path)
    p.add_argument("config", type=Path)
    args = p.parse_args()
    print(json.dumps(audit(args.mcap, args.config), indent=2))
