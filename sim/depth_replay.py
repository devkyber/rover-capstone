#!/usr/bin/env python3
"""Replay recorded D455 depth through the production depth filter, offline.

  python3 sim/depth_replay.py logs/vehicle_runs/depth_samples/<clip> [--every 5] [--png out.png]

For each depth frame (every n-th):
  * the floor plane is fitted (RANSAC, then least squares) to points the
    configured mount puts within 0.10 m of the floor and within 2 m: its
    offset and normal give the camera's real height and tilt;
  * rover_autonomy.depth_filter.process runs with depth.yaml as configured,
    and again with the fitted height and tilt, to show how many obstacle and
    drop cells each mount produces.
Assumes the chassis is level on the floor (it was, in the lab).
The PNG shows one frame: depth, and the pixels the configured mount calls
obstacles (red) or floor (green).
"""
import argparse
import math
import os
import sys

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from rover_autonomy.depth_filter import DepthConfig, deproject, process

R_CL_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)   # optical -> camera_link (RealSense)


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def load_cfg(path):
    p = yaml.safe_load(open(path))["depth_obstacles"]["ros__parameters"]
    cfg = DepthConfig()
    for k in cfg.__dataclass_fields__:
        if k in p:
            setattr(cfg, k, type(getattr(cfg, k))(p[k]))
    return cfg, p["mount_xyz"], p["mount_rpy_deg"], p.get("depth_scale", 0.001)


def fit_floor(pts):
    """Plane n.p + d = 0 with n up; RANSAC then least squares on inliers."""
    rng = np.random.default_rng(0)
    best = None
    for _ in range(300):
        s = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if abs(n[2]) < math.cos(math.radians(20)):
            continue
        inl = np.abs((pts - s[0]) @ n) < 0.01
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 50:
        return None
    q = pts[best]
    c = q.mean(0)
    n = np.linalg.svd(q - c)[2][-1]
    if n[2] < 0:
        n = -n
    return n, -n @ c, best.sum() / len(pts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("clip")
    ap.add_argument("--config", default=os.path.join(os.path.dirname(__file__), "..", "ros2_ws", "src",
                                                     "rover_autonomy", "config", "depth.yaml"))
    ap.add_argument("--every", type=int, default=5)
    ap.add_argument("--png")
    a = ap.parse_args()
    cfg, mxyz, mrpy, scale = load_cfg(a.config)
    R0 = rpy(*[math.radians(v) for v in mrpy]) @ R_CL_OPT
    t0 = np.array(mxyz, float)

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.clip, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/camera/camera/depth/image_rect_raw",
                                                  "/camera/camera/depth/camera_info"]))
    Img, Info = get_message("sensor_msgs/msg/Image"), get_message("sensor_msgs/msg/CameraInfo")
    K, frames, i = None, [], 0
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic.endswith("camera_info"):
            K = deserialize_message(data, Info).k
            continue
        i += 1
        if K is None or i % a.every:
            continue
        m = deserialize_message(data, Img)
        frames.append(np.frombuffer(m.data, np.uint16).reshape(m.height, m.width) * scale)
    if not frames:
        sys.exit("no depth frames")
    intr = (K[0], K[4], K[2], K[5])
    print(f"{len(frames)} frames, fx {K[0]:.1f}, mount {mxyz} rpy {mrpy}, base_height {cfg.base_height}")

    heights, pitches, rolls, inl = [], [], [], []
    counts_cfg, counts_fit = [], []
    for z in frames:
        rays, zz = deproject(z, *intr, 2)
        ok = (zz > cfg.min_range) & (zz < 2.0)
        pts = (rays[ok] * zz[ok, None]) @ R0.T + t0              # base_link, configured mount
        h = pts[:, 2] + cfg.base_height
        cand = pts[np.abs(h) < 0.10]
        f = fit_floor(cand) if len(cand) > 100 else None
        if f:
            n, d, frac = f
            # floor in base_link is n.p + d = 0; camera at t0: its height above the floor
            heights.append(n @ t0 + d + 0.0)
            pitches.append(math.degrees(math.atan2(n[0], n[2])))
            rolls.append(math.degrees(math.atan2(n[1], n[2])))
            inl.append(frac)
        o, dr, fl, st = process(z, intr, R0, t0, cfg)
        counts_cfg.append((st["obstacles"], st["drops"], st["floor"]))
    H, P, Rl = np.median(heights), np.median(pitches), np.median(rolls)
    print(f"floor fits {len(heights)}/{len(frames)}: camera {H:.3f} m above the fitted floor "
          f"(config: {t0[2] + cfg.base_height:.3f}); floor tilt in base_link pitch {P:+.2f} deg, roll {Rl:+.2f} deg")
    # corrected mount: rotate so the fitted floor is level, height = fitted height
    Rc = rpy(math.radians(-Rl), math.radians(P), 0) @ R0
    tc = t0.copy()
    tc[2] = H - cfg.base_height
    for z in frames:
        o, dr, fl, st = process(z, intr, Rc, tc, cfg)
        counts_fit.append((st["obstacles"], st["drops"], st["floor"]))
    c0, c1 = np.median(counts_cfg, 0), np.median(counts_fit, 0)
    print(f"per frame (median) obstacles / drops / floor cells: configured {c0.astype(int).tolist()}, "
          f"fitted mount {c1.astype(int).tolist()}")
    print(f"corrected mount_rpy_deg ~ [{mrpy[0] - Rl:.1f}, {mrpy[1] + P:.1f}, {mrpy[2]:.1f}], "
          f"camera height {H:.3f} m above the floor")

    if a.png:
        import cv2
        z = frames[len(frames) // 2]
        v = np.clip(z / 3.0 * 255, 0, 255).astype(np.uint8)
        img = cv2.applyColorMap(v, cv2.COLORMAP_TURBO)
        img[z == 0] = 0
        rays, zz = deproject(z, *intr, 1)
        pts = (rays * zz[:, None]) @ R0.T + t0
        h = (pts[:, 2] + cfg.base_height).reshape(z.shape)
        valid = (z >= cfg.min_range) & (z <= cfg.max_range)
        band = cfg.noise_k * cfg.noise_coeff * (z ** 2)
        obst = valid & (h >= np.maximum(cfg.obstacle_min, band)) & (h <= cfg.obstacle_max)
        floor = valid & (np.abs(h) < np.maximum(cfg.floor_band, band))
        over = img.copy()
        over[obst] = (0, 0, 255)
        over[floor] = (0, 200, 0)
        out = np.hstack([img, over])
        if mrpy[0] == 180.0:
            out = np.hstack([cv2.rotate(img, cv2.ROTATE_180), cv2.rotate(over, cv2.ROTATE_180)])
        cv2.imwrite(a.png, out)
        print("wrote", a.png)


if __name__ == "__main__":
    main()
