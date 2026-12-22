"""Bounded planar scan matching against an existing occupancy map."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates


def compose(a, b):
    """Compose parent-from-child planar poses."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c*b[0] - s*b[1], a[1] + s*b[0] + c*b[1],
            math.remainder(a[2] + b[2], math.tau))


def inverse(pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (-c*pose[0] - s*pose[1], s*pose[0] - c*pose[1], -pose[2])


def scan_points(ranges, angle_min, increment, range_min, range_max):
    indices = np.arange(0, len(ranges), max(1, math.ceil(len(ranges) / 160)))
    r = np.asarray(ranges)[indices]
    valid = np.isfinite(r) & (r >= range_min) & (r < range_max)
    angles = angle_min + increment*indices[valid]
    return r[valid] * np.array([np.cos(angles), np.sin(angles)])


@dataclass(frozen=True)
class Match:
    pose: tuple
    inlier_fraction: float


def agrees_with_prior(match, prior, resolution):
    """A bounded fit supports the current transform within map sampling error."""
    return (match is not None and math.dist(match.pose[:2], prior[:2]) <= 2 * resolution
            and abs(math.remainder(match.pose[2] - prior[2], math.tau)) <= math.radians(5))


_TRANSLATION = .24  # per map axis, metres
_YAW = math.radians(12)
_CLIP_DISTANCE = .18


def _candidates(xy, angles, centre):
    offsets = np.stack(np.meshgrid(xy, xy, angles, indexing="ij"), axis=-1).reshape(-1, 3)
    return centre + offsets


def match_scan(grid, resolution, origin, points, prior):
    """Return the laser pose in map near prior, or None for weak/ambiguous matches.

    Only occupied cell centres seed the distance field. The search and field
    have caps independent of map size.
    """
    if (points.shape[1] < 30 or not .01 <= resolution <= .10
            or not np.isfinite(points).all() or not np.isfinite(prior).all()
            or not np.isfinite(origin).all()):
        return None
    seed = np.asarray(compose(inverse(origin), prior))
    radius = np.linalg.norm(points, axis=0).max() + math.sqrt(2)*_TRANSLATION + _CLIP_DISTANCE + resolution
    low = np.maximum(0, np.floor((seed[:2] - radius) / resolution)).astype(int)
    high = np.minimum(grid.shape[::-1], np.ceil((seed[:2] + radius) / resolution)).astype(int)
    if np.any(high <= low) or np.prod(high - low) > 350_000:
        return None
    occupied = grid[low[1]:high[1], low[0]:high[0]] >= 65
    if not occupied.any():
        return None
    field = distance_transform_edt(~occupied, sampling=resolution)

    def distances(poses):
        x, y, yaw = poses.T[:, :, None]
        c, s = np.cos(yaw), np.sin(yaw)
        u = (x + c*points[0] - s*points[1]) / resolution - low[0] - .5
        v = (y + s*points[0] + c*points[1]) / resolution - low[1] - .5
        return map_coordinates(field, [v, u], order=1, mode="constant", cval=_CLIP_DISTANCE)

    def score(poses):
        return np.square(np.minimum(distances(poses) / _CLIP_DISTANCE, 1.)).mean(axis=1)

    coarse = _candidates(np.linspace(-_TRANSLATION, _TRANSLATION, 9), np.linspace(-_YAW, _YAW, 7), seed)
    coarse_cost = score(coarse)
    # Refine the best coarse basin with a 15 mm / 1 degree grid.
    fine = _candidates(np.linspace(-.06, .06, 9), np.radians(np.arange(-4, 5)), coarse[coarse_cost.argmin()])
    bounds = np.array([_TRANSLATION, _TRANSLATION, _YAW])
    fine = fine[(np.abs(fine - seed) <= bounds + 1e-9).all(axis=1)]
    fine_cost = score(fine)
    best_i = fine_cost.argmin()
    best = fine[best_i]
    # A basin this close to an edge can be part of a better match outside our window.
    if np.any(np.abs(best - seed) >= bounds - 1e-9):
        return None
    candidates = np.concatenate([coarse, fine])
    costs = np.concatenate([coarse_cost, fine_cost])
    offset = candidates - best
    other = (np.linalg.norm(offset[:, :2], axis=1) >= .09) | (abs(offset[:, 2]) >= math.radians(5))
    if np.any(costs[other] < fine_cost[best_i] + .012):
        return None  # weak geometry or competing pose (e.g. corridor along its axis)
    inlier_distance = max(.06, resolution)
    min_support = max(.4, 25 / points.shape[1])
    inliers = (distances(best[None, :])[0] <= inlier_distance).mean()
    if inliers < min_support:
        return None
    # A rasterized wall can pull a good prior toward a cell centre. Within a
    # cell and two fine yaw steps, prefer the smallest correction with support
    # and clipped RMS error within the map's uniform binning uncertainty.
    shift = seed - best
    if math.hypot(*shift[:2]) <= resolution and abs(shift[2]) <= math.radians(2) + 1e-9:
        nearby = best + np.linspace(0., 1., 9)[1:, None] * shift
        d = distances(nearby)
        rms = np.sqrt(np.square(np.minimum(d, _CLIP_DISTANCE)).mean(axis=1))
        fractions = (d <= inlier_distance).mean(axis=1)
        limit = _CLIP_DISTANCE * math.sqrt(fine_cost[best_i]) + resolution / math.sqrt(12)
        eligible = np.flatnonzero((rms <= limit) & (fractions >= min_support))
        if len(eligible):
            best, inliers = nearby[eligible[-1]], fractions[eligible[-1]]
    return Match(compose(origin, best), float(inliers))
