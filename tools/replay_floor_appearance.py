# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard"]
# ///
"""Offline RGB floor appearance learned from wheel contact locations in earlier views.

Run: uv run tools/replay_floor_appearance.py path/to/20261210-151147_boot --output floor.json
Scores are appearance similarities. This experiment publishes no navigation data.
"""
import argparse
from collections import Counter, deque
from dataclasses import dataclass
import json
from pathlib import Path
from time import perf_counter

import numpy as np
import yaml
from mcap_ros2.reader import read_ros2_messages

from replay_d455 import (CINFO, COLOR, DEPTH, DINFO, RGB_LABELS, ROOT, calibration,
                         chassis_poses, intrinsics, odometry, stamp, vehicle_pose)


def project(world, camera, info, *, rectified=False):
    """Return visible source indices, unrotated sensor pixels and axial range."""
    xyz = (world - camera[:3, 3]) @ camera[:3, :3]
    indices = np.flatnonzero(xyz[:, 2] > 0.1)
    x, y = (xyz[indices, :2] / xyz[indices, 2:3]).T
    if rectified:
        fx, fy, cx, cy = info.p[0], info.p[5], info.p[2], info.p[6]
    else:
        if info.distortion_model != "plumb_bob" or len(info.d) != 5:
            raise ValueError("expected five plumb_bob coefficients in raw color calibration")
        k1, k2, p1, p2, k3 = info.d
        r = x*x + y*y
        s = 1 + r * (k1 + r * (k2 + r*k3))
        x, y = (x*s + 2*p1*x*y + p2*(r + 2*x*x),
                y*s + p1*(r + 2*y*y) + 2*p2*x*y)
        fx, fy, cx, cy = intrinsics(info)
    u = np.rint(fx*x + cx).astype(int)
    v = np.rint(fy*y + cy).astype(int)
    keep = (u >= 2) & (u < info.width-2) & (v >= 2) & (v < info.height-2)
    return indices[keep], u[keep], v[keep], xyz[indices[keep], 2]


def features(image, u, v):
    """Two colour differences, brightness and a four-neighbour texture estimate."""
    values = image[v, u].astype(np.float32)
    r, g, b = values.T
    edges = sum(np.abs(image[v+j, u+i].astype(np.float32)-values).mean(axis=1)
                for i, j in ((-2, 0), (2, 0), (0, -2), (0, 2))) / 4
    return np.column_stack(((r-g)/15, (b-g)/15, (r+2*g+b)/160, edges/12))


class FloorAppearance:
    """Compare with recent wheel-patch examples. An empty model abstains."""
    def __init__(self):
        self.patches = deque(maxlen=128)

    def learn(self, rows):
        self.patches.extend(rows)

    def matches(self, samples):
        if len(self.patches) < 12:
            return None
        distance = samples[:, None] - np.asarray(self.patches, dtype=np.float32)
        return np.min(np.einsum("ijk,ijk->ij", distance, distance), axis=1) <= 1.


def visible_tracks(world, depth_view, depth_info, depth_mm):
    """A foreground depth anywhere in a 3x3 patch occludes the colour pseudo-label."""
    idx, u, v, z = project(world, depth_view, depth_info, rectified=True)
    samples = np.stack([depth_mm[v+j, u+i] for i in (-1, 0, 1) for j in (-1, 0, 1)])
    known = (samples > 0).any(axis=0)
    nearer = ((samples > 0) & (samples < (z-.04)*1000)).any(axis=0)
    # Report missing returns separately for the two-view appearance check.
    # A reflected range substantially beyond the floor cannot train this model.
    supported = (np.abs(samples.astype(float) - z*1000) <= 40).any(axis=0)
    return idx[supported & ~nearer], idx[~known], int(nearer.sum())


@dataclass
class View:
    stamp: int
    color_camera: np.ndarray
    depth_camera: np.ndarray
    color: np.ndarray
    depth: np.ndarray


def paired(bag):
    """Keep every RGB view and its nearest already-received native range image."""
    pending = deque(maxlen=4)
    for rec in read_ros2_messages(str(bag), topics=[COLOR, DEPTH]):
        msg = rec.ros_msg
        if rec.channel.topic == DEPTH:
            pending.append(msg)
            continue
        t = stamp(msg.header)
        match = min(pending, key=lambda m: abs(t-stamp(m.header)), default=None)
        yield msg, match if match and abs(t-stamp(match.header)) <= 110_000_000 else None


def camera_info(bag):
    infos = {}
    for rec in read_ros2_messages(str(bag), topics=[CINFO, DINFO]):
        info = rec.ros_msg
        previous = infos.get(rec.channel.topic)
        if previous and (info.k, info.p, info.d, info.width, info.height) != (
                previous.k, previous.p, previous.d, previous.width, previous.height):
            raise ValueError("camera calibration changed during clip")
        infos[rec.channel.topic] = info
    return infos[CINFO], infos[DINFO]


def images(color, depth):
    if color.encoding not in ("rgb8", "bgr8") or (depth and depth.encoding != "16UC1"):
        raise ValueError("expected RGB8/BGR8 and native 16UC1 millimetres")
    rgb = np.frombuffer(color.data, np.uint8).reshape(color.height, color.step)
    rgb = rgb[:, :color.width*3].reshape(color.height, color.width, 3)
    mm = None
    if depth:
        dtype = ">u2" if depth.is_bigendian else "<u2"
        mm = np.frombuffer(depth.data, dtype).reshape(depth.height, depth.step//2)[:, :depth.width]
    return (rgb if color.encoding == "rgb8" else rgb[:, :, ::-1]), mm


def recorded_wheels(run):
    rows = []
    for rec in read_ros2_messages(str(next((run/"bag").glob("*.mcap"))), topics=["/rover/wheel_states"]):
        m = rec.ros_msg
        valid = {w.name: w.steer for w in m.wheels if not w.hardware_error and np.isfinite(w.steer)}
        rows.append((stamp(m.header), valid))
    rows.sort(key=lambda row: row[0])
    return np.asarray([t for t, _ in rows]), [w for _, w in rows]


def contacts(chassis, wheels, vehicle):
    """Wheel projections used only on near-level poses in this offline experiment."""
    points = []
    for name, w in vehicle["wheels"].items():
        if name not in wheels:
            continue
        angle = wheels[name]
        points.append([w["x"]-w["offset"]*np.sin(angle), w["y"]+w["offset"]*np.cos(angle), 0.])
    xyz = np.asarray(points).reshape(-1, 3) @ chassis[:3, :3].T + chassis[:3, 3]
    xyz[:, 2] -= vehicle["wheel_radius"]
    return xyz


def learn_tracks(model, points, history, time_ns, rgb_info, depth_info, counters):
    """Teach at most once per reached pose, using only pre-contact photographs."""
    weak_views = {}
    for old in history:
        if time_ns-old.stamp < 250_000_000:
            break
        kept, missing, occluded = visible_tracks(points, old.depth_camera, depth_info, old.depth)
        counters["occluded_projections"] += occluded
        counters["missing_depth_projections"] += len(missing)
        _, cu, cv, _ = project(points[kept], old.color_camera, rgb_info)
        if len(cu):
            model.learn(features(old.color, cu, cv))
            counters["learned_samples"] += len(cu)
            return True
        # For missing stereo, require two separated views of the same later
        # contact patch with consistent appearance. Keep weak counts separate.
        indices, cu, cv, _ = project(points[missing], old.color_camera, rgb_info)
        weak = []
        for key, row in zip(missing[indices], features(old.color, cu, cv)):
            previous = weak_views.get(key)
            if previous is None:
                weak_views[key] = (row, old.color_camera[:3, 3])
            elif (np.linalg.norm(previous[1]-old.color_camera[:3, 3]) >= .04
                  and np.linalg.norm(previous[0]-row) <= .65):
                weak.append((row+previous[0])/2)
        if weak:
            model.learn(weak)
            counters["weak_samples"] += len(weak)
            return True
    return False


def label_pixels(info, label):
    _, x1, y1, x2, y2, _ = label
    u = info.width-1-np.rint(np.linspace(x1, x2, 9)).astype(int)
    v = info.height-1-np.rint(np.linspace(y1, y2, 9)).astype(int)
    return u, v


def replay(bag, poses, chassis_trajectory, wheels, vehicle, mount, color_from_depth):
    rgb_info, d_info = camera_info(bag)
    wheel_times, wheel_states = wheels
    labels = {}
    if bag.parent.name == "151956_escape":
        for idx, rec in enumerate(read_ros2_messages(str(bag), topics=[COLOR])):
            if idx in RGB_LABELS:
                labels[stamp(rec.ros_msg.header)] = RGB_LABELS[idx]
    model = FloorAppearance()
    history = deque(maxlen=16)
    counters, labelled, elapsed = Counter(), [], []
    last_contact, last_kept, last_seen = None, 0, 0
    floor_grid = np.array([[x, y, -vehicle["wheel_radius"]] for x in np.linspace(.3, 2, 22)
                           for y in np.linspace(-vehicle["footprint_half"][1], vehicle["footprint_half"][1], 9)])
    optical = mount @ np.linalg.inv(color_from_depth)
    for color, depth in paired(bag):
        t = stamp(color.header)
        counters["rgb_frames"] += 1
        now = perf_counter()
        body, relative = vehicle_pose(t, poses), vehicle_pose(t, chassis_trajectory)
        if t <= last_seen or body is None or relative is None:
            continue
        last_seen = t
        chassis = body @ relative
        if abs(chassis[2, 2]) < np.cos(np.deg2rad(8)):
            continue
        rgb, mm = images(color, depth)
        view = None
        if depth:
            td = stamp(depth.header)
            db, dr = vehicle_pose(td, poses), vehicle_pose(td, chassis_trajectory)
            if db is not None and dr is not None:
                view = View(t, chassis @ optical, db @ dr @ mount, rgb, mm)
                counters["paired"] += 1
        world = floor_grid @ body[:3, :3].T + body[:3, 3]
        _, u, v, _ = project(world, chassis @ optical, rgb_info)
        matches = model.matches(features(rgb, u, v))
        counters["usable_views"] += 1
        if matches is not None and len(matches):
            counters["scored_views"] += 1
            counters["grid_probes"] += len(matches)
            counters["floor_like"] += int(matches.sum())
        if t in labels:
            label = labels[t]
            verdict = model.matches(features(rgb, *label_pixels(rgb_info, label)))
            labelled.append(dict(kind=label[0], stamp_ns=t, samples=9,
                                 matches=None if verdict is None else int(verdict.sum())))
        # Learn AFTER scoring this image. Project a newly reached footprint into
        # one older exposure that saw it before contact, with independent depth.
        while history and t-history[0].stamp > 8_000_000_000:
            history.popleft()
        i = int(np.searchsorted(wheel_times, t, side="right"))-1
        if (i >= 0 and t-wheel_times[i] <= 100_000_000 and history
                and (last_contact is None or np.linalg.norm(chassis[:2, 3]-last_contact) >= .025)):
            points = contacts(chassis, wheel_states[i], vehicle)
            if learn_tracks(model, points, history, t, rgb_info, d_info, counters):
                counters["learned_poses"] += 1
                last_contact = chassis[:2, 3].copy()
        if view is not None and t-last_kept >= 250_000_000:
            history.append(view)
            last_kept = t
        elapsed.append((perf_counter()-now)*1000)
    return dict(clip=bag.parent.name, counts=dict(counters), labelled_nonfloor=labelled,
                median_p95_host_ms=np.percentile(elapsed, [50, 95]).round(2).tolist() if elapsed else [])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    vehicle = yaml.safe_load((ROOT/"ros2_ws/src/rover_drive/config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    captured = yaml.safe_load((args.run/"config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    if captured["wheel_radius"] != vehicle["wheel_radius"]:
        raise ValueError("this footprint experiment expects D200 capture geometry")
    mount, rgb_tf, _ = calibration(args.run)
    args_common = (odometry(args.run), chassis_poses(args.run), recorded_wheels(args.run), vehicle, mount, rgb_tf)
    results = [replay(bag, *args_common) for bag in sorted((args.run/"clips").glob("*/*.mcap"))]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(dict(run=args.run.name, clips=results), indent=2), encoding="utf8")
    for row in results:
        print(row["clip"], row["counts"], row["median_p95_host_ms"])


if __name__ == "__main__":
    main()
