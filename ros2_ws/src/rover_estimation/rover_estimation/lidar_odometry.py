"""Bounded planar point-to-line ICP on capture-time upright LaserScan pairs."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class LidarOdomConfig:
    interval_s: float = 0.18         # adjacent pair intervals, about 5 Hz at 10 Hz input
    max_interval_s: float = 0.35
    max_age_s: float = 0.25           # scan capture to filter update
    max_points: int = 200
    min_points: int = 45
    min_range: float = 0.45          # discard close returns, including residual tyre echoes
    max_range: float = 6.0
    max_surface_gap: float = 0.20
    beam_search: int = 5              # neighbouring reference bins on either side
    iterations: int = 5
    correspondence_m: float = 0.15
    inlier_m: float = 0.06
    huber_m: float = 0.02
    min_inlier_fraction: float = 0.60
    max_rms_m: float = 0.027
    convergence: float = 0.0003
    weak_eigen_ratio: float = 0.06
    singular_eigen_ratio: float = 0.0001
    yaw_scale_m: float = 1.0          # nondimensionalize Hessian with a fixed lever arm
    linear_sigma: float = 0.045       # m/s floor for correlated returns and sweep distortion
    yaw_sigma: float = 0.07           # rad/s, for validating rotation against the gyro
    max_speed: float = 1.0
    max_yaw_rate: float = 2.5


@dataclass(frozen=True)
class Scan:
    t: float
    ranges: object
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    mount_xy: tuple
    mount_yaw: float
    sweep_s: float = 0.0

    @property
    def midpoint(self):
        return self.t + self.sweep_s / 2


@dataclass(frozen=True)
class ScanMotion:
    start: float
    end: float
    twist: np.ndarray               # vx, vy, wz in upright base_link
    covariance: np.ndarray          # full covariance of twist
    eigen_ratio: float


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def _points(scan, cfg):
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + scan.mount_yaw + np.arange(len(ranges)) * scan.angle_increment
    valid = (np.isfinite(ranges) & (ranges >= max(scan.range_min, cfg.min_range))
             & (ranges <= min(scan.range_max, cfg.max_range)))
    r = np.where(valid, ranges, np.nan)
    return np.column_stack((r * np.cos(angles), r * np.sin(angles))) + scan.mount_xy


def _normals(points, circular, cfg):
    before = points - np.roll(points, 1, axis=0)
    after = np.roll(points, -1, axis=0) - points
    tangent = before + after
    length = np.hypot(*tangent.T)
    good = ((length > 1e-4) & (np.hypot(*before.T) < cfg.max_surface_gap)
            & (np.hypot(*after.T) < cfg.max_surface_gap))
    if not circular:
        good[[0, -1]] = False
    return np.column_stack((-tangent[:, 1], tangent[:, 0])) / np.where(good, length, np.nan)[:, None]


def _correspondences(source, target, normals, old, circular, delta, offsets, limit):
    rotated = source @ rotation(delta[2]).T
    moved = rotated + delta[:2]
    x, y = (moved - old.mount_xy).T
    bearing = np.arctan2(y, x) - old.mount_yaw - old.angle_min
    # Wrap around the centre of the reference sweep, including partial spans.
    centre = (len(target) - 1) * old.angle_increment / 2
    bearing = (bearing - centre + math.pi) % math.tau - math.pi + centre
    bins = np.rint(bearing / old.angle_increment).astype(int)[:, None] + offsets
    if circular:
        bins %= len(target)
        valid = np.isfinite(normals[bins, 0])
    else:
        valid = (bins >= 0) & (bins < len(target))
        bins = np.clip(bins, 0, len(target) - 1)
        valid &= np.isfinite(normals[bins, 0])
    dx = moved[:, None, 0] - target[bins, 0]
    dy = moved[:, None, 1] - target[bins, 1]
    distances = dx ** 2 + dy ** 2
    distances[~valid] = np.inf
    cols = distances.argmin(axis=1)
    rows = np.flatnonzero(distances[np.arange(len(source)), cols] < limit ** 2)
    cols = cols[rows]
    n = normals[bins[rows, cols]]
    residual = dx[rows, cols] * n[:, 0] + dy[rows, cols] * n[:, 1]
    lever = rotated[rows]
    jacobian = np.column_stack((n, lever[:, 0] * n[:, 1] - lever[:, 1] * n[:, 0]))
    return residual, jacobian


def _twist(delta, dt):
    # SE(2) log: undo the arc swept by a constant body twist over the pair.
    half = delta[2] / 2
    scale = half / math.sin(half) if abs(half) > 1e-6 else 1.0
    return np.r_[scale * (rotation(-half) @ delta[:2]), delta[2]] / dt


def match_scans(old, new, cfg, guess=(0., 0., 0.)):
    """Fit new base into old base; return motion plus a diagnostic reason."""
    dt = new.midpoint - old.midpoint
    if not cfg.interval_s <= dt <= cfg.max_interval_s:
        return None, "scan gap"
    for scan in (old, new):
        if (len(scan.ranges) < cfg.min_points or scan.angle_increment <= 0
                or not np.isfinite([scan.angle_min, scan.angle_increment, scan.mount_yaw,
                                    *scan.mount_xy]).all()):
            return None, "invalid scan"
    target = _points(old, cfg)
    circular = math.isclose(len(target) * old.angle_increment, math.tau,
                            abs_tol=0.01 * old.angle_increment)
    normals = _normals(target, circular, cfg)
    points = _points(new, cfg)
    stride = math.ceil(len(points) / cfg.max_points)
    source = points[::stride]
    source = source[np.isfinite(source[:, 0])]
    if min(len(source), np.count_nonzero(np.isfinite(normals[:, 0]))) < cfg.min_points:
        return None, "few points"

    offsets = np.arange(-cfg.beam_search, cfg.beam_search + 1)
    scale = np.array([1., 1., 1. / cfg.yaw_scale_m])
    delta = np.asarray(guess) * dt               # wheel prior for correspondence search only
    delta = np.clip(delta, -0.5 * np.array([cfg.max_speed, cfg.max_speed, cfg.max_yaw_rate]) * dt,
                    0.5 * np.array([cfg.max_speed, cfg.max_speed, cfg.max_yaw_rate]) * dt)
    for _ in range(cfg.iterations):
        r, j = _correspondences(source, target, normals, old, circular, delta, offsets,
                                cfg.correspondence_m)
        if len(r) < cfg.min_points:
            return None, "few correspondences"
        j *= scale
        # Huber weights reduce the influence of a secondary surface or moving returns.
        weights = cfg.huber_m / np.maximum(cfg.huber_m, np.abs(r))
        jt = j.T * weights
        eigen, axes = np.linalg.eigh(jt @ j)
        if eigen[0] <= cfg.singular_eigen_ratio * eigen[-1]:
            return None, "singular geometry"
        inverse = np.where(eigen >= cfg.weak_eigen_ratio * eigen[-1], 1 / eigen, 0.)
        step = scale * (axes @ (-inverse * (axes.T @ (jt @ r))))
        delta += step
        if np.max(np.abs(step)) < cfg.convergence:
            break

    r, j = _correspondences(source, target, normals, old, circular, delta, offsets, cfg.inlier_m)
    good = np.abs(r) < cfg.inlier_m
    if np.count_nonzero(good) < max(cfg.min_points, cfg.min_inlier_fraction * len(source)):
        return None, "few inliers"
    rms2 = float(np.mean(r[good] ** 2))
    if rms2 > cfg.max_rms_m ** 2:
        return None, "large residual"
    j = j[good] * scale
    eigen, axes = np.linalg.eigh(j.T @ j)
    ratio = float(eigen[0] / eigen[-1])
    if ratio <= cfg.singular_eigen_ratio:
        return None, "singular geometry"
    if abs(delta[2]) > cfg.max_yaw_rate * dt:
        return None, "yaw rate limit"
    twist = _twist(delta, dt)
    if math.hypot(*twist[:2]) > cfg.max_speed:
        return None, "speed limit"

    # Residual variance / Hessian plus an empirical floor for correlated returns.
    variance = max(rms2, 0.005 ** 2) / eigen
    variance[eigen < cfg.weak_eigen_ratio * eigen[-1]] += (cfg.max_speed * dt) ** 2
    axes *= scale[:, None]
    pose_cov = (axes * variance) @ axes.T
    # Propagate the full covariance through the small SE(2) log.
    d = np.eye(3) * 1e-5
    jac = np.column_stack([(_twist(delta + e, dt) - _twist(delta - e, dt)) / 2e-5 for e in d])
    cov = jac @ pose_cov @ jac.T + np.diag(np.square([cfg.linear_sigma, cfg.linear_sigma, cfg.yaw_sigma]))
    return ScanMotion(old.midpoint, new.midpoint, twist, cov, ratio), "ok"
