"""LiDAR scan matching -> chassis velocity, a second velocity source beside the wheels. No ROS.

Wheels measure what the tyres do; when they slip or the chassis is wedged
they keep turning and the wheel velocity is wrong (on 2026-12-09 the lab
simulation pushed into a wall tip for 85 s with the wheels turning). The
scan measures the room. Two scans `dt` apart (0.2 s) are matched with 2-D
point-to-line ICP (PL-ICP), warm-started from the wheel/IMU motion:

    R, t  with  R p_new + t ~ p_old   (laser frame = chassis frame, mount yaw 0)
    v     = t / dt,  w = atan2(R10, R00) / dt       (the chassis' own motion)

Accepted only when the match is trustworthy:
  * at least `min_points` points in both scans within `max_range`;
  * at least `min_inlier_frac` of them matched within `inlier_dist` after
    convergence, and the RMS of those matches below `max_rms`
    (people walking, glass, too little overlap fail here);
  * not degenerate: a wall or a corridor constrains motion only across it.
    The surface normals (from neighbouring beams) are summed as n n^T; the
    ratio of its eigenvalues must exceed `min_eig_ratio`. In a corridor all
    normals point across it, the ratio is ~0, and the match is refused.
The estimator then fuses (vx, vy) with sigma `sigma` through the same gated
body-velocity update as the wheels (eskf.update_body_velocity).

Worked example: a 4 x 3 m room, the rover moving forward at 0.10 m/s. In
0.2 s the walls shift 2 cm toward the rover; ICP returns t = (0.020, 0.000),
v = (0.10, 0.00) m/s. Facing a single long wall 1 m ahead with nothing else
in range, the points lie on a line: eigenvalue ratio ~0, rejected (sliding
along the wall would look the same as standing still).
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass
class LidarOdomConfig:
    dt: float = 0.2                  # s between matched scans
    max_range: float = 6.0           # m
    min_range: float = 0.15          # m (own wheels and frame closer than this)
    decimate: int = 3                # use every n-th beam
    iterations: int = 20
    inlier_dist: float = 0.05        # m, after convergence
    min_points: int = 60
    min_inlier_frac: float = 0.6
    max_rms: float = 0.02            # m
    min_eig_ratio: float = 0.05      # degenerate (one wall / corridor) below this
    sigma: float = 0.02              # m/s, velocity measurement noise
    max_speed: float = 1.0           # m/s: a faster "motion" is a bad match


def scan_points(ranges, angle_min, angle_increment, cfg):
    r = np.asarray(ranges, float)[::cfg.decimate]
    a = angle_min + np.arange(len(ranges))[::cfg.decimate] * angle_increment
    ok = np.isfinite(r) & (r > cfg.min_range) & (r < cfg.max_range)
    return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]


def normal_ratio(pts, max_gap=0.15):
    """min/max eigenvalue of sum(n n^T) over surface normals of an ordered scan."""
    if len(pts) < 5:
        return 0.0
    tang = pts[2:] - pts[:-2]
    gap = np.hypot(*tang.T)
    ok = (gap > 1e-4) & (gap < max_gap)
    if ok.sum() < 5:
        return 0.0
    tg = tang[ok] / gap[ok, None]
    n = np.c_[-tg[:, 1], tg[:, 0]]
    ev = np.linalg.eigvalsh(n.T @ n)
    return float(ev[0] / max(ev[1], 1e-9))


def normals(pts, max_gap=0.15):
    """Unit normals of an ordered scan from its neighbours; NaN where the gap is too big."""
    n = np.full_like(pts, np.nan)
    if len(pts) < 3:
        return n
    tang = pts[2:] - pts[:-2]
    gap = np.hypot(*tang.T)
    ok = (gap > 1e-4) & (gap < max_gap)
    tg = np.where(ok[:, None], tang / np.maximum(gap, 1e-9)[:, None], np.nan)
    n[1:-1] = np.c_[-tg[:, 1], tg[:, 0]]
    return n


def icp(src, dst, R0=None, t0=None, iterations=20, max_dist=0.3):
    """Point-to-line ICP: (R, t) with R src + t ~ dst, minimising the distance of
    each moved point to the line through its nearest dst point (dst ordered as
    scanned, for the normals). Point-to-point ICP is biased on sampled walls:
    after a move the beams hit other spots on the same wall; in a test room it
    recovered only 60 % of a 2 cm step. Returns (R, t, moved src, matched dst)."""
    th = 0.0 if R0 is None else math.atan2(R0[1, 0], R0[0, 0])
    t = np.zeros(2) if t0 is None else np.asarray(t0, float).copy()
    nd = normals(dst)
    good = np.isfinite(nd[:, 0])
    if good.sum() < 10:
        return None
    D, N = dst[good], nd[good]
    gate = max_dist
    for _ in range(iterations):
        c, s_ = math.cos(th), math.sin(th)
        R = np.array([[c, -s_], [s_, c]])
        cur = src @ R.T + t
        d2 = ((cur[:, None, :] - D[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(1)
        keep = np.sqrt(d2[np.arange(len(cur)), j]) < gate
        if keep.sum() < 10:
            return None
        n, q, p, pc = N[j[keep]], D[j[keep]], src[keep], cur[keep]
        r = ((pc - q) * n).sum(1)
        dR = np.c_[-s_ * p[:, 0] - c * p[:, 1], c * p[:, 0] - s_ * p[:, 1]]   # d(R p)/d theta
        J = np.c_[n[:, 0], n[:, 1], (dR * n).sum(1)]
        dx = np.linalg.lstsq(J, -r, rcond=None)[0]
        t += dx[:2]
        th += dx[2]
        gate = max(gate * 0.7, 0.05)
        if np.abs(dx).max() < 1e-5:
            break
    c, s_ = math.cos(th), math.sin(th)
    R = np.array([[c, -s_], [s_, c]])
    cur = src @ R.T + t
    d2 = ((cur[:, None, :] - D[None, :, :]) ** 2).sum(-1)
    j = d2.argmin(1)
    q, n = D[j], N[j]
    return R, t, cur, cur - ((cur - q) * n).sum(1)[:, None] * n   # foot points on the lines


def scan_velocity(old_pts, new_pts, dt, cfg, guess=(0.0, 0.0, 0.0)):
    """Chassis velocity (vx, vy, wz) from two scans dt apart, or (None, reason)."""
    if len(old_pts) < cfg.min_points or len(new_pts) < cfg.min_points:
        return None, "few points"
    vx, vy, wz = guess
    th = wz * dt
    R0 = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    res = icp(new_pts, old_pts, R0, (vx * dt, vy * dt), cfg.iterations)
    if res is None:
        return None, "no match"
    R, t, cur, ref = res
    err = np.hypot(*(cur - ref).T)
    inl = err < cfg.inlier_dist
    frac = float(inl.mean())
    if frac < cfg.min_inlier_frac:
        return None, f"inliers {frac:.2f}"
    rms = float(np.sqrt(np.mean(err[inl] ** 2)))
    if rms > cfg.max_rms:
        return None, f"rms {rms:.3f}"
    if normal_ratio(old_pts) < cfg.min_eig_ratio:
        return None, "degenerate"
    v = t / dt
    if math.hypot(*v) > cfg.max_speed:
        return None, "too fast"
    return (float(v[0]), float(v[1]), math.atan2(R[1, 0], R[0, 0]) / dt), f"ok {frac:.2f}/{rms:.3f}"
