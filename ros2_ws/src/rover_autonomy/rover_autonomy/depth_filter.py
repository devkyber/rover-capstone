"""D455 depth image -> obstacle, drop and floor points in base_link. No ROS.

The D800 scans one horizontal plane. Anything lower (a cable tray, a kerb,
a toppled bin) and any place where the floor ends (a stairwell, a dock
edge) is invisible to it. The depth camera sees both. For every kept pixel:

    p_optical = z * [(u - cx) / fx, (v - cy) / fy, 1]
    p_base    = R p_optical + t            (TF at the image time)
    h         = p_base.z + base_height     (height above the floor)

    obstacle_min <= h <= obstacle_max  -> obstacle at (x, y)
    h < -drop_min                      -> the floor is missing: mark where
                                          the ray crossed the floor plane,
                                          i.e. just past the edge
    |h| < floor_band                   -> seen floor, used to clear old marks,
                                          but only within floor_clear_range:
                                          a low camera sees floor *behind* a
                                          low box (from about 2.7x its distance
                                          for a 5 cm box at 8 cm), and the
                                          clearing rays to that floor would
                                          erase the box (simulation: the rover
                                          then drove into a cable tray)

A deep opening returns nothing within range (or nothing at all), so the
"below the floor" test alone misses it. Every pixel whose ray should meet
the floor within `expect_floor_range` is therefore checked: no return, or a
return farther than the floor would be, means the floor is missing there
(the doc 14 rule: unobserved floor is not drivable). A drop cell needs
`missing_min_pixels` such pixels so that single depth holes on a dark or
shiny floor do not stop the rover; a large dark patch still will.

Worked example: camera 0.10 m above the floor, level. A pixel 1.4 m ahead
with h = 0.03 m (a 5 cm cable tray) is an obstacle. A pixel whose ray ends
at h = -0.50 m, 3.0 m along the ray, crossed the floor plane at
0.10 / 0.60 of that length = 0.5 m ahead: a drop cell is marked 0.5 m
ahead, at the edge, not 3 m away on the lower floor.

Stereo depth error grows with range squared, sigma(r) = noise_coeff * r^2
(Intel: subpixel / (focal_px * baseline), 0.0027 /m for the D455 at
640x480). Every height threshold is therefore max(fixed value, noise_k *
sigma(r)): a 5 cm tray is found reliably within about 2 m, and floor noise
far away is not mistaken for obstacles.

All output points are put at z = mark_height in base_link so the Nav2
obstacle layer and collision monitor keep them (their height filters are
set around that value), and are thinned to one per voxel cell.
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass
class DepthConfig:
    decimation: int = 4            # use every n-th pixel in u and v
    min_range: float = 0.4         # m, D455 min-Z at 640x480 is ~0.4 m
    max_range: float = 4.0         # m, error grows with z^2; beyond this obstacles are left to the LiDAR
    base_height: float = 0.08      # m, base_link above the floor (PLACEHOLDER until measured)
    obstacle_min: float = 0.02     # m above floor: lower bumps are driven over
    obstacle_max: float = 0.25     # m: the rover's height plus margin; taller is the LiDAR's
    drop_min: float = 0.06         # m below floor that counts as a drop
    floor_band: float = 0.02       # m: |h| inside this is floor
    floor_clear_range: float = 1.2 # m: only floor this close clears marks
    # No-return pixels looking above the horizon become clearing rays to
    # floor_clear_range (Nav2's convention: an out-of-range reading is +Inf,
    # free to max range, not discarded). With the lens 5 cm up, the shiny lab
    # floor returned nothing, so no floor point ever cleared a mark and the
    # rover was boxed in by stale ones (2026-12-09). Rays below the horizon
    # are left alone: their missing return may be a dark low box.
    no_return_clear: bool = True
    no_return_min_elev_deg: float = 2.0
    noise_coeff: float = 0.0027    # 1/m, stereo sigma = noise_coeff * r^2
    noise_k: float = 3.0           # thresholds are at least noise_k sigma
    voxel: float = 0.05            # m, output thinning
    mark_height: float = 0.10      # m, z of output points in base_link
    expect_floor_range: float = 1.2   # m ahead: closer floor must be seen (0 disables)
    missing_min_pixels: int = 3       # per voxel, before missing floor counts as a drop
    # A shiny floor mirrors the room: the reflection's depth lies below the floor
    # and was marked as a drop at 0.4-1.1 m in front of the parked rover
    # (2026-12-10). False keeps those returns as clearing evidence only.
    mark_drops: bool = True
    # View clearing: per azimuth bin, every cell up to the nearest return at or
    # below obstacle_max (an obstacle, floor, or a mirror's floor crossing) is
    # free, so a mark that is no longer seen is erased even where the floor
    # itself returns no depth. Bins with no low return clear nothing.
    clear_bin_deg: float = 2.0
    clear_max_range: float = 3.0      # m from the camera


def deproject(depth_m, fx, fy, cx, cy, step):
    """Optical-frame rays (N, 3) with z = 1 for every decimated pixel, and the
    measured depth per pixel (0 or nan = no return)."""
    h, w = depth_m.shape
    v, u = np.mgrid[0:h:step, 0:w:step]
    z = np.nan_to_num(depth_m[0:h:step, 0:w:step].astype(float).ravel(), nan=0.0)
    rays = np.stack([(u.ravel() - cx) / fx, (v.ravel() - cy) / fy, np.ones(u.size)], axis=1)
    return rays, z


def missing_floor(rays_base, ranges, origin_base, cfg):
    """xy cells (K, 2) where the floor should be seen but is not.

    rays_base are the optical rays with z_optical = 1, rotated into base_link,
    so |ray| converts a range into optical depth. The camera's minimum is on
    optical depth (min-Z), not on range: floor whose optical depth is under
    min_range (+10 %) is not expected (a range test there marked a false
    drop ring 0.4 m ahead of the rover in simulation)."""
    if cfg.expect_floor_range <= 0 or not len(rays_base):
        return np.zeros((0, 2))
    o = np.asarray(origin_base, float)
    ho = o[2] + cfg.base_height
    norm = np.linalg.norm(rays_base, axis=1)
    d = rays_base / norm[:, None]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.where(d[:, 2] < -1e-3, ho / -d[:, 2], np.inf)    # range to the floor plane
    reach = np.hypot(d[:, 0], d[:, 1]) * t
    expect = np.isfinite(t) & (reach <= cfg.expect_floor_range) & (t / norm >= 1.1 * cfg.min_range)
    farther = (ranges <= 0) | (ranges > t * 1.15 + 0.05)
    hit = expect & farther
    xy = o[:2] + d[hit, :2] * t[hit, None]
    if not len(xy):
        return np.zeros((0, 2))
    keys = np.floor(xy / cfg.voxel).astype(np.int64)
    uniq, count = np.unique(keys, axis=0, return_counts=True)
    return (uniq[count >= cfg.missing_min_pixels] + 0.5) * cfg.voxel


def classify(points_base, origin_base, cfg):
    """Split base_link points into (obstacles, drops, floor), each (K, 2) xy.

    origin_base: camera position in base_link, used to find where a ray that
    went below the floor crossed the floor plane."""
    p = np.asarray(points_base, float)
    if not len(p):
        e = np.zeros((0, 2))
        return e, e, e
    h = p[:, 2] + cfg.base_height
    o = np.asarray(origin_base, float)
    band = cfg.noise_k * cfg.noise_coeff * np.sum((p - o) ** 2, axis=1)   # k sigma at this range
    obstacle = (h >= np.maximum(cfg.obstacle_min, band)) & (h <= cfg.obstacle_max)
    drop = h < -np.maximum(cfg.drop_min, band)
    floor = (np.abs(h) < np.maximum(cfg.floor_band, band)) & \
        (np.hypot(p[:, 0] - o[0], p[:, 1] - o[1]) <= cfg.floor_clear_range)
    ho = o[2] + cfg.base_height                     # camera height above the floor
    d = p[drop] - o
    with np.errstate(divide="ignore", invalid="ignore"):
        s = ho / (ho - h[drop])                     # fraction of the ray at the floor plane
    s = np.clip(np.nan_to_num(s), 0.0, 1.0)
    edge = o[:2] + d[:, :2] * s[:, None]
    return _thin(p[obstacle, :2], cfg.voxel), _thin(edge, cfg.voxel), _thin(p[floor, :2], cfg.voxel)


def _thin(xy, voxel):
    if not len(xy):
        return np.zeros((0, 2))
    keys = np.floor(xy / voxel).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return (keys[np.sort(idx)] + 0.5) * voxel


def free_rays(rays_base, z, origin_base, cfg):
    """(K, 2) xy points at floor_clear_range along no-return rays aimed above the horizon."""
    if not cfg.no_return_clear:
        return np.zeros((0, 2))
    d = rays_base[z <= 0]
    if not len(d):
        return np.zeros((0, 2))
    d = d / np.linalg.norm(d, axis=1, keepdims=True)
    d = d[d[:, 2] >= math.sin(math.radians(cfg.no_return_min_elev_deg))]
    horiz = np.hypot(d[:, 0], d[:, 1])
    d = d[horiz > 1e-3]
    if not len(d):
        return np.zeros((0, 2))
    p = np.asarray(origin_base, float) + d / np.hypot(d[:, 0], d[:, 1])[:, None] * cfg.floor_clear_range
    return _thin(p[:, :2], cfg.voxel)


def view_clear(points_base, origin_base, obstacles, cfg):
    """(K, 2) xy endpoints, one per azimuth bin, of the free view in this frame.

    points_base: every kept return in base_link. A return at or below
    obstacle_max ends the free view at its horizontal distance; one below the
    floor (a reflection) ends it where its ray crossed the floor. The endpoint
    stops one voxel short of the nearest obstacle so the obstacle's own cell
    is never cleared."""
    p = np.asarray(points_base, float)
    if not len(p) or cfg.clear_bin_deg <= 0:
        return np.zeros((0, 2))
    o = np.asarray(origin_base, float)
    h = p[:, 2] + cfg.base_height
    low = h <= cfg.obstacle_max
    p, h = p[low], h[low]
    ho = o[2] + cfg.base_height
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(h < 0.0, ho / (ho - h), 1.0)            # mirror: stop at the floor crossing
    d = (p[:, :2] - o[:2]) * np.clip(np.nan_to_num(s), 0.0, 1.0)[:, None]
    dist = np.hypot(d[:, 0], d[:, 1])
    if not len(dist):
        return np.zeros((0, 2))
    az = np.arctan2(d[:, 1], d[:, 0])
    width = math.radians(cfg.clear_bin_deg)
    bins = np.floor(az / width).astype(np.int64)
    uniq, inv = np.unique(bins, return_inverse=True)
    reach = np.zeros(len(uniq))
    np.maximum.at(reach, inv, dist)
    if len(obstacles):
        ob = np.asarray(obstacles, float) - o[:2]
        ob_bins = np.floor(np.arctan2(ob[:, 1], ob[:, 0]) / width).astype(np.int64)
        idx = np.searchsorted(uniq, ob_bins)
        hit = (idx < len(uniq)) & (uniq[np.minimum(idx, len(uniq) - 1)] == ob_bins)
        np.minimum.at(reach, idx[hit], np.hypot(ob[hit, 0], ob[hit, 1]) - cfg.voxel)
    reach = np.minimum(reach, cfg.clear_max_range)
    keep = reach > cfg.voxel
    a = (uniq[keep] + 0.5) * width
    return o[:2] + np.stack([np.cos(a), np.sin(a)], axis=1) * reach[keep, None]


class Persistence:
    """Keep an obstacle cell only when it was also seen in `need - 1` of the last
    `frames - 1` frames, within one voxel (the rover moves ~2 cm per frame).
    Single-frame stereo speckle on a shiny floor never reaches the costmap."""

    def __init__(self, frames=3, need=2, voxel=0.05):
        self.frames, self.need, self.voxel = frames, need, voxel
        self.history = []

    def update(self, xy):
        xy = np.asarray(xy, float).reshape(-1, 2)
        keys = np.floor(xy / self.voxel).astype(np.int64)
        seen = [tuple(k) for k in keys]
        if self.need <= 1:
            out = xy
        else:
            count = np.zeros(len(keys), int)
            for past in self.history:
                count += np.array([any((kx + dx, ky + dy) in past for dx in (-1, 0, 1) for dy in (-1, 0, 1))
                                   for kx, ky in seen], dtype=int) if seen else np.zeros(0, int)
            out = xy[count >= self.need - 1] if len(xy) else xy
        self.history = (self.history + [set(seen)])[-(self.frames - 1):] if self.frames > 1 else []
        return out


def process(depth_m, intrinsics, rotation, translation, cfg, extra=None):
    """Depth image (metres, 0 = invalid) -> obstacles, drops, floor, stats.

    intrinsics: (fx, fy, cx, cy) of the full image; rotation (3, 3) and
    translation (3,) take optical-frame points into base_link. A dict passed as
    `extra` receives "points_base", every kept return, for view_clear."""
    fx, fy, cx, cy = intrinsics
    rays, z = deproject(depth_m, fx, fy, cx, cy, cfg.decimation)
    R, t = np.asarray(rotation, float), np.asarray(translation, float)
    pts = rays * z[:, None]
    rng = np.linalg.norm(pts, axis=1)
    keep = (z > 0) & (z >= cfg.min_range) & (rng <= cfg.max_range)     # min on optical depth, like min-Z
    points_base = pts[keep] @ R.T + t
    obstacles, drops, floor = classify(points_base, t, cfg)
    if not cfg.mark_drops:
        drops = np.zeros((0, 2))
    gone = missing_floor(rays @ R.T, np.where(z > 0, rng, 0.0), t, cfg)
    free = free_rays(rays @ R.T, z, t, cfg)
    if len(free):
        floor = _thin(np.concatenate([floor.reshape(-1, 2), free]), cfg.voxel)
    if len(gone) and cfg.mark_drops:
        drops = _thin(np.concatenate([drops, gone]), cfg.voxel)
    if extra is not None:
        extra["points_base"] = points_base
    return obstacles, drops, floor, {
        "valid_fraction": round(float((z > 0).mean()) if len(z) else 0.0, 3),
        "obstacles": int(len(obstacles)), "drops": int(len(drops)), "floor": int(len(floor)),
        "missing_floor": int(len(gone)), "free_rays": int(len(free))}
