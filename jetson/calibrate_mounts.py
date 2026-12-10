#!/usr/bin/env python3
"""Measure the LiDAR and D455 mounts on the real rover while it drives (by hand or a mission).

  source /opt/ros/humble/setup.bash && source ~/rover-capstone/ros2_ws/install/setup.bash
  OMP_NUM_THREADS=1 nice -n 19 python3 ~/rover-capstone/jetson/calibrate_mounts.py --seconds 90

The ICP pass at the end is CPU-heavy; run it at low priority on one thread or it
starves Nav2 (2026-12-10: action-server timeouts during a mission).

Drive on a flat floor in a room with walls: some straight forward driving and
a few turns on the spot. Read-only: it subscribes and prints, it commands
nothing and writes no config.

LiDAR (`rover_lidar/config/lidar.yaml`):
  Consecutive scans in the frame of /scan are matched with 2-D ICP. The wheel
  odometry (/odometry/local, chassis-frame twist) says how the chassis moved.
  The angle between the scan translation and the chassis translation is the
  error in `angle_offset_deg`, and their length ratio the error in the
  effective wheel radius (`rover_drive/config/rover.yaml`); the sign of the scan rotation against the
  chassis yaw says whether the scan is mirrored (sensor upside down: roll 180).
IMU:
  The yaw rate from the estimator's odometry (IMU + wheels) is compared with
  the ICP rotation, which needs no IMU: opposite signs mean the IMU yaw is wrong.
D455 (`rover_autonomy/config/depth.yaml`):
  A plane is fitted to the depth points; its normal in camera_link gives the
  camera's roll and pitch relative to the floor (chassis assumed level), its
  distance the camera height above the floor.
"""
import argparse
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan


def icp2d(src, dst, iters=25):
    """Rigid 2-D transform (R, t) with R @ src + t ~ dst (point-to-point ICP)."""
    R, t = np.eye(2), np.zeros(2)
    cur = src.copy()
    for _ in range(iters):
        d = ((cur[:, None, :] - dst[None, :, :]) ** 2).sum(-1)
        j = d.argmin(1)
        keep = d[np.arange(len(cur)), j] < 0.15 ** 2
        if keep.sum() < 30:
            return None
        a, b = cur[keep], dst[j[keep]]
        ma, mb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ma).T @ (b - mb))
        Ri = (U @ Vt).T
        if np.linalg.det(Ri) < 0:
            Vt[-1] *= -1
            Ri = (U @ Vt).T
        ti = mb - Ri @ ma
        cur = (Ri @ cur.T).T + ti
        R, t = Ri @ R, Ri @ t + ti
    return R, t


class Calib(Node):
    def __init__(self):
        super().__init__("calibrate_mounts")
        self.scans, self.odom, self.planes = [], [], []
        self.info = None
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry/local", self.on_odom, 50)
        self.create_subscription(CameraInfo, "/camera/camera/depth/camera_info", self.on_info, 5)
        self.create_subscription(Image, "/camera/camera/depth/image_rect_raw", self.on_depth,
                                 qos_profile_sensor_data)
        self.last_depth = 0.0

    def on_odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.odom.append((t, m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z))

    def on_scan(self, m):
        r = np.asarray(m.ranges, float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        # The Ø200 tyres reach the scan plane 0.21-0.28 m out and move with the
        # sensor, which would pull ICP toward "no motion": keep only r > 0.35 m.
        ok = np.isfinite(r) & (r > 0.35) & (r < 6.0)
        p = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])][::2]
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.scans.append((t, p))

    def on_info(self, m):
        self.info = m

    def on_depth(self, m):
        now = time.monotonic()
        if self.info is None or now - self.last_depth < 1.0 or m.encoding not in ("16UC1", "mono16"):
            return
        self.last_depth = now
        z = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)[::4, ::4] * 0.001
        k = self.info.k
        v, u = np.mgrid[0:m.height:4, 0:m.width:4]
        ok = (z > 0.3) & (z < 3.0)
        x = (u[ok] - k[2]) / k[0] * z[ok]
        y = (v[ok] - k[5]) / k[4] * z[ok]
        pts = np.c_[x, y, z[ok]]                    # optical: x right, y down, z forward
        if len(pts) < 300:
            return
        best = None                                   # RANSAC plane
        rng = np.random.default_rng(0)
        for _ in range(200):
            s = pts[rng.choice(len(pts), 3, replace=False)]
            n = np.cross(s[1] - s[0], s[2] - s[0])
            if np.linalg.norm(n) < 1e-6:
                continue
            n /= np.linalg.norm(n)
            d = -n @ s[0]
            if abs(n[1]) < math.cos(math.radians(40)):
                continue                              # optical y is the camera's up/down axis
            inl = np.abs(pts @ n + d) < 0.015
            if best is None or inl.sum() > best[0]:
                best = (inl.sum(), inl)
        if best is None:
            return
        inl = best[1]
        if inl.sum() < 0.15 * len(pts):
            return                                    # no dominant plane (wall or clutter)
        q = pts[inl]
        c = q.mean(0)
        n = np.linalg.svd(q - c)[2][-1]
        if n @ c > 0:
            n = -n                                    # normal from the floor toward the camera
        h = -(n @ c)                                  # camera distance from the plane
        nl = np.array([n[2], -n[0], -n[1]])           # optical -> camera_link (x fwd, y left, z up)
        if abs(nl[2]) < math.cos(math.radians(40)):
            return                                    # not floor-like: a wall or a box face
        if h < 0.03 or h > 0.6:
            return                                    # the camera is low on this rover
        self.planes.append((h, nl, inl.sum() / len(pts)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=90.0)
    a = ap.parse_args()
    rclpy.init()
    n = Calib()
    t_end = time.monotonic() + a.seconds
    print(f"recording {a.seconds:.0f} s: drive straight forward a few times and turn on the spot")
    while time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    print(f"got {len(n.scans)} scans, {len(n.odom)} odometry, {len(n.planes)} floor fits")

    od = np.array(n.odom) if n.odom else np.zeros((0, 4))
    ang, rot, scale = [], [], []
    for (t0, p0), (t1, p1) in zip(n.scans[::10], n.scans[10::10]):      # 1 s apart
        sel = (od[:, 0] >= t0) & (od[:, 0] < t1)
        if sel.sum() < 5:
            continue
        dt = t1 - t0
        vx, vy, wz = od[sel, 1].mean(), od[sel, 2].mean(), od[sel, 3].mean()
        res = icp2d(p1, p0)                           # scan1 -> scan0: motion of the sensor
        if res is None:
            continue
        R, t = res
        dth = math.atan2(R[1, 0], R[0, 0])
        if math.hypot(vx, vy) * dt > 0.06 and abs(wz) < 0.08:
            ang.append(math.degrees(math.atan2(t[1], t[0]) - math.atan2(vy, vx)))
            scale.append(float(np.hypot(*t)) / (math.hypot(vx, vy) * dt))
        if abs(wz) * dt > math.radians(10):
            rot.append(np.sign(dth) == np.sign(wz))

    print("\n== LiDAR")
    if ang:
        a_ = (np.array(ang) + 180) % 360 - 180
        med = float(np.median(a_))
        print(f"  straight segments {len(a_)}: scan moves {med:+.1f} deg from chassis motion "
              f"(spread {np.percentile(a_, 25):+.1f}..{np.percentile(a_, 75):+.1f})")
        print(f"  -> angle_offset_deg should change by {-med:+.1f}")
        sc = float(np.median(scale))
        print(f"  scan distance / wheel-odometry distance = {sc:.3f} "
              f"(spread {np.percentile(scale, 25):.3f}..{np.percentile(scale, 75):.3f})")
        print(f"  -> effective wheel_radius = configured x {sc:.3f}")
    else:
        print("  no straight driving seen: drive forward 0.5 m or more")
    if rot:
        agree = float(np.mean(rot))
        print(f"  turns {len(rot)}: scan rotation agrees with odometry yaw in {100 * agree:.0f} %")
        print("  -> " + ("not mirrored" if agree > 0.8 else "MIRRORED: scan or IMU yaw sign is wrong" if agree < 0.2
                         else "unclear"))
    else:
        print("  no turns seen: turn on the spot")

    print("\n== D455 floor")
    if n.planes:
        h = np.median([p[0] for p in n.planes])
        nl = np.median(np.array([p[1] for p in n.planes]), axis=0)
        nl /= np.linalg.norm(nl)
        pitch = math.degrees(-math.asin(max(-1, min(1, nl[0]))))
        roll = math.degrees(math.atan2(nl[1], nl[2]))
        print(f"  {len(n.planes)} fits: camera {h:.3f} m above the floor, roll {roll:+.1f} deg, pitch {pitch:+.1f} deg")
        print(f"  -> mount_rpy_deg: [{roll:.1f}, {pitch:.1f}, 0.0]; mount_xyz z = {h:.3f} - base_height")
    else:
        print("  no floor plane: point the camera at open floor")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
