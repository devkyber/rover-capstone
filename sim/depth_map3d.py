#!/usr/bin/env python3
"""3-D point map from a recorded depth clip: every depth frame placed at the
rover pose recorded with it.

  python3 sim/depth_map3d.py <clip> --out map.ply [--png map.png]
      [--height 0.071 --pitch -3.2]     # camera height / tilt from sim/depth_replay.py

Pose: /tf map -> odom (SLAM) times /odometry/local (odom -> base_link) when
the clip has SLAM, else odometry alone. Camera mount: depth.yaml, with the
height and pitch overridden by the floor fit. Points are kept to 0.4-3.5 m,
voxel-thinned to 2 cm and written as a coloured PLY (colour = height).
"""
import argparse
import math
import os

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

R_CL_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("clip")
    ap.add_argument("--out", required=True)
    ap.add_argument("--png")
    ap.add_argument("--height", type=float, default=None, help="camera height above the floor, m")
    ap.add_argument("--pitch", type=float, default=0.0, help="deg, from the floor fit")
    ap.add_argument("--config", default=os.path.join(os.path.dirname(__file__), "..", "ros2_ws", "src",
                                                     "rover_autonomy", "config", "depth.yaml"))
    a = ap.parse_args()
    p = yaml.safe_load(open(a.config))["depth_obstacles"]["ros__parameters"]
    mx, mrpy, base_h = p["mount_xyz"], p["mount_rpy_deg"], p["base_height"]
    cam_h = a.height if a.height is not None else mx[2] + base_h
    R_bo = rpy(math.radians(mrpy[0]), math.radians(mrpy[1] + a.pitch), math.radians(mrpy[2])) @ R_CL_OPT
    t_bo = np.array([mx[0], mx[1], cam_h])            # floor-referenced: z is height above the floor

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.clip, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/camera/camera/depth/image_rect_raw",
                                                  "/camera/camera/depth/camera_info",
                                                  "/odometry/local", "/tf"]))
    Img, Info = get_message("sensor_msgs/msg/Image"), get_message("sensor_msgs/msg/CameraInfo")
    Odom, TF = get_message("nav_msgs/msg/Odometry"), get_message("tf2_msgs/msg/TFMessage")
    K, odom, m2o, frames = None, [], [], []
    while r.has_next():
        topic, data, t = r.read_next()
        t *= 1e-9
        if topic.endswith("camera_info"):
            K = deserialize_message(data, Info).k
        elif topic == "/odometry/local":
            m = deserialize_message(data, Odom).pose.pose
            odom.append((t, m.position.x, m.position.y, yaw_of(m.orientation)))
        elif topic == "/tf":
            for tr in deserialize_message(data, TF).transforms:
                if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                    q = tr.transform
                    m2o.append((t, q.translation.x, q.translation.y, yaw_of(q.rotation)))
        else:
            m = deserialize_message(data, Img)
            frames.append((t, np.frombuffer(m.data, np.uint16).reshape(m.height, m.width) * 0.001))
    odom, m2o = np.array(odom), np.array(m2o) if m2o else None
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    pts_all = []
    path = []
    for t, z in frames:
        i = min(np.searchsorted(odom[:, 0], t), len(odom) - 1)
        _, x, y, th = odom[i]
        if m2o is not None:
            j = max(0, min(np.searchsorted(m2o[:, 0], t), len(m2o) - 1))
            _, mx_, my_, mth = m2o[j]
            x, y = mx_ + math.cos(mth) * x - math.sin(mth) * y, my_ + math.sin(mth) * x + math.cos(mth) * y
            th += mth
        path.append((x, y))
        v, u = np.mgrid[0:z.shape[0]:2, 0:z.shape[1]:2]
        d = z[::2, ::2]
        ok = (d > 0.4) & (d < 3.5)
        po = np.c_[(u[ok] - cx) / fx * d[ok], (v[ok] - cy) / fy * d[ok], d[ok]]
        pb = po @ R_bo.T + t_bo
        c, s = math.cos(th), math.sin(th)
        pw = np.c_[x + c * pb[:, 0] - s * pb[:, 1], y + s * pb[:, 0] + c * pb[:, 1], pb[:, 2]]
        pts_all.append(pw[(pw[:, 2] > -0.05) & (pw[:, 2] < 2.0)])
    P = np.concatenate(pts_all)
    key = np.floor(P / 0.02).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True)
    P = P[idx]
    h = np.clip(P[:, 2] / 1.2, 0, 1)
    col = (np.c_[255 * h, 255 * (1 - np.abs(h - 0.5) * 2), 255 * (1 - h)]).astype(np.uint8)
    with open(a.out, "w") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(P)}\nproperty float x\nproperty float y\n"
                "property float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
        for (x, y, zz), (rr, gg, bb) in zip(P, col):
            f.write(f"{x:.3f} {y:.3f} {zz:.3f} {rr} {gg} {bb}\n")
    path = np.array(path)
    print(f"{len(frames)} frames, path {np.sum(np.hypot(*np.diff(path, axis=0).T)):.2f} m, "
          f"{len(P)} points, SLAM pose: {m2o is not None}, wrote {a.out}")
    if a.png:
        import cv2
        W = 900
        imgs = []
        lo, hi = P[:, :2].min(0) - 0.2, P[:, :2].max(0) + 0.2
        s = (W - 20) / max(hi - lo)
        top = np.full((int((hi[1] - lo[1]) * s) + 20, W, 3), 20, np.uint8)
        order = np.argsort(P[:, 2])
        for (x, y, zz), cc in zip(P[order], col[order]):
            top[int((hi[1] - y) * s) + 10, int((x - lo[0]) * s) + 10] = cc[::-1]
        for (x0, y0), (x1, y1) in zip(path[:-1], path[1:]):
            cv2.line(top, (int((x0 - lo[0]) * s) + 10, int((hi[1] - y0) * s) + 10),
                     (int((x1 - lo[0]) * s) + 10, int((hi[1] - y1) * s) + 10), (255, 255, 255), 2)
        cv2.putText(top, "top view (colour = height 0 .. 1.2 m), white = rover path", (10, 25), 0, 0.6, (255, 255, 255), 1)
        imgs.append(top)
        # oblique view from behind the start, looking along +x
        az, el = math.radians(-35), math.radians(30)
        Rv = rpy(0, 0, az)
        Q = (P - np.r_[P[:, :2].mean(0), 0]) @ Rv
        yv, zv = Q[:, 1], Q[:, 2] * math.cos(el) - Q[:, 0] * math.sin(el)
        depth = Q[:, 0] * math.cos(el) + Q[:, 2] * math.sin(el)
        s2 = (W - 40) / (yv.max() - yv.min())
        Hh = int((zv.max() - zv.min()) * s2) + 40
        ob = np.full((Hh, W, 3), 20, np.uint8)
        for k in np.argsort(-depth):
            cv2.circle(ob, (int((yv[k] - yv.min()) * s2) + 20, int((zv.max() - zv[k]) * s2) + 20), 1,
                       tuple(int(c) for c in col[k][::-1]), -1)
        cv2.putText(ob, "oblique view", (10, 25), 0, 0.6, (255, 255, 255), 1)
        imgs.append(ob)
        cv2.imwrite(a.png, np.vstack(imgs))
        print("wrote", a.png)


if __name__ == "__main__":
    main()
