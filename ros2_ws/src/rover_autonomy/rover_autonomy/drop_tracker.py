"""Positive evidence for a recessed surface and temporal confirmation of its upper lip."""
from collections import deque
import math

import numpy as np


LIP_RANGE_BIN = 0.08  # metres of radial support represented by one lip bin


def recessed_support(azimuth, radius, depression, n_angles, n_ranges, radial_step, cfg,
                     row_angle=0.01, camera_height=0.105):
    """Mark radial bins with measured lower support, excluding a vertical face alone.

    Within two adjoining bearings, at least three nearby range cells need two native
    samples each at nearly the same depth below the wheel plane. Two overlapping
    height bands allow a level surface to fall on a quantisation boundary.
    """
    surface = np.zeros((n_angles, n_ranges), bool)
    deep = depression >= cfg.drop_min
    if np.count_nonzero(deep) < 6:
        return surface
    az = azimuth[deep]
    rbin = np.minimum((radius[deep]/radial_step).astype(np.int64), n_ranges-1)
    height = depression[deep]
    band = max(4*cfg.floor_band, 0.25*cfg.drop_min)
    # A vertical side wall spans several radial bins at oblique incidence.
    # Its vertical spread in the same horizontal cell excludes it as support.
    lowest, highest = np.full(surface.shape, np.inf), np.full(surface.shape, -np.inf)
    np.minimum.at(lowest, (az, rbin), height)
    np.maximum.at(highest, (az, rbin), height)
    level_cell = (highest[az, rbin]-lowest[az, rbin]) < 2*band
    az, rbin, height = az[level_cell], rbin[level_cell], height[level_cell]
    for offset in (0., band/2):
        level = np.floor((height+offset)/band).astype(np.int64)
        # Overlapping azimuth pairs avoid splitting a narrow lower surface at
        # an arbitrary polar-bin seam. Every contributing sample remains native.
        groups = level*n_angles + az
        neighbour = level*n_angles + (az-1) % n_angles
        keys, count = np.unique(np.concatenate((groups*n_ranges+rbin, neighbour*n_ranges+rbin)),
                                return_counts=True)
        occupied = keys[count >= 2]
        # A rectified image samples angular rows. On a horizontal surface at height H below
        # the lens the radial spacing is approximately d(theta) * (r²+H²)/H.
        first, middle, last = occupied[:-2], occupied[1:-1], occupied[2:]
        r = (middle % n_ranges + .5)*radial_step
        h = np.maximum(camera_height + ((middle//n_ranges)//n_angles+.5)*band-offset, cfg.drop_min)
        spacing = np.maximum(2, np.ceil(1.5*row_angle*(r*r+h*h)/(h*radial_step)))
        middle = middle[(middle-first <= spacing) & (last-middle <= spacing) & (first//n_ranges == last//n_ranges)]
        bearing = (middle//n_ranges) % n_angles
        surface[bearing, middle % n_ranges] = True
        surface[(bearing+1) % n_angles, middle % n_ranges] = True
    return surface


def drop_geometry(floor, crossings, lower_xy, depression, origin, cfg, *, row_angle=.01,
                  camera_height=.105, fitted_floor=None):
    """Return upper XYZ for drop proposals and measured upper XY for crest caution.

    Crossings locate the intersection of a below-ground ray with the expected
    upper surface. Lower XY/depression refer to the actual stereo return.
    Lethal proposals need a measured recessed face and lower support or a
    deep vertical face. A partly observed descent can still prompt a slowdown.
    """
    empty = np.empty((0, 3)), np.empty((0, 2))
    if not cfg.mark_drops or not len(floor) or not len(crossings):
        return empty
    na = math.ceil(360/cfg.clear_bin_deg)
    dr = LIP_RANGE_BIN
    nr = math.ceil(cfg.max_range/dr)+1
    j = np.arange(2, min(nr-5, math.ceil(cfg.floor_clear_range/dr)))
    if not len(j):
        return empty

    def polar(xy):
        delta = xy[:, :2]-origin[:2]
        az = ((np.arctan2(delta[:, 1], delta[:, 0])+math.pi)*(na/(2*math.pi))).astype(int) % na
        radius = np.hypot(delta[:, 0], delta[:, 1])
        return az, radius, np.minimum((radius/dr).astype(int), nr-1)

    def count(az, radial, use=None):
        key = az*nr+radial
        return np.bincount(key if use is None else key[use], minlength=na*nr).reshape(na, nr)

    az, _, crossed = polar(crossings)
    _, radius, measured = polar(lower_xy)
    floor_az, floor_r, floor_bin = polar(floor)
    upper = count(floor_az, floor_bin)
    shallow = count(az, measured, depression < 0.5*cfg.drop_min)
    middle = count(az, measured, (depression >= 0.5*cfg.drop_min) & (depression < cfg.drop_min))
    deep = count(az, measured, depression >= cfg.drop_min)
    face = np.ones((na, nr-1), bool)
    for counts in (shallow, middle, deep):
        face &= counts[:, :-1]+counts[:, 1:] >= 2
    # At grazing incidence the far wall can hide the bottom. Multiple deep
    # returns must reinforce the same vertical span as the shallow returns.
    deep_span = count(az, measured, depression >= 2*cfg.drop_min)
    deep_face = face & (deep_span[:, :-1]+deep_span[:, 1:] >= 2)
    behind = count(az, crossed, depression >= .45*cfg.drop_min)
    upper_end = ((upper[:, j-2] >= 2) & (upper[:, j-1] >= 2)
                 & (behind[:, j-2] == 0) & (behind[:, j-1] == 0)
                 & (upper[:, j+1] == 0) & (upper[:, j+2] == 0))
    deep_cross = count(az, crossed, depression >= cfg.drop_min)
    deep_near_lip = deep_cross[:, j]+deep_cross[:, j+1]+deep_cross[:, j+2] >= 3
    break_with_face = (upper_end & (behind[:, j+1] >= 2) & (behind[:, j+2] >= 2)
                       & deep_near_lip
                       & np.logical_or.accumulate(face[:, ::-1], axis=1)[:, ::-1][:, j+1])
    has_deep_face = np.logical_or.accumulate(deep_face[:, ::-1], axis=1)[:, ::-1][:, j+1]
    # Rays hitting a vertical wall can cross the upper plane in one range bin.
    behind_lip = behind[:, j]+behind[:, j+1]+behind[:, j+2]
    deep_break = upper_end & (behind_lip >= 4) & deep_near_lip & has_deep_face
    lower_surface = recessed_support(az, radius, depression, na, nr, dr, cfg, row_angle, camera_height)
    # In a narrow wheel-track opening a sidewall can hide the bottom on one
    # side of the same lip. An adjacent bearing may see the recessed floor.
    lower_nearby = lower_surface | np.roll(lower_surface, 1, axis=0) | np.roll(lower_surface, -1, axis=0)
    has_lower = np.logical_or.accumulate(lower_nearby[:, ::-1], axis=1)[:, ::-1][:, j+1]
    # A measured descending shoulder, followed by two unobserved radial bins,
    # can identify a crest for a slowdown even before the bottom is visible.
    # Flat ground ending in dropout lacks the two progressively lower surfaces.
    low, high = np.full((na, nr), np.inf), np.full((na, nr), -np.inf)
    np.minimum.at(low, (az, measured), depression)
    np.maximum.at(high, (az, measured), depression)
    observed = upper+shallow+middle+deep
    shoulder = (upper_end & (shallow[:, j+1] >= 2) & (high[:, j+1] < .6*cfg.drop_min)
                & ((shallow+middle)[:, j+2] >= 2) & (high[:, j+2] < cfg.drop_min)
                & (low[:, j+2] > high[:, j+1]+cfg.floor_band)
                & (observed[:, j+3] == 0) & (observed[:, j+4] == 0))

    def adjoining(mask, *, both_sides=False):
        nearby = mask.copy()
        nearby[:, 1:] |= mask[:, :-1]
        nearby[:, :-1] |= mask[:, 1:]
        left, right = np.roll(nearby, 1, axis=0), np.roll(nearby, -1, axis=0)
        return mask & (left & right if both_sides else left | right)

    candidate = ((adjoining(break_with_face) & has_lower)
                 | adjoining(deep_break, both_sides=True))
    caution = adjoining((break_with_face & ~has_lower) | shoulder) & ~candidate
    projected = empty[0]
    if fitted_floor is not None:
        # At grazing incidence the foreground can be inside stereo Min-Z.
        # Locate the nearer end of a measured deep face by its upper-plane
        # ray crossings. Strong, adjoining returns still have to agree in
        # odometry across exposures before a projected lip becomes lethal.
        very_deep = depression >= 2*cfg.drop_min
        crossing_count = count(az, crossed, very_deep)
        face_ahead = np.logical_or.accumulate(deep_face[:, ::-1], axis=1)[:, ::-1]
        bins = np.arange(nr-1)
        supported = ((crossing_count[:, :-1] >= 4) & (crossing_count[:, 1:] >= 4)
                     & face_ahead & (upper[:, :-1] == 0)
                     & (bins*dr < cfg.floor_clear_range))
        supported = adjoining(supported, both_sides=True)
        first = np.min(np.where(supported, bins, nr), axis=1)
        pick = very_deep & (crossed == first[az])
        near = crossings[pick]
        if len(near):
            # Keep the nearest crossing in each qualifying bearing.
            rays = az[pick]
            order = np.lexsort((np.linalg.norm(near-origin[:2], axis=1), rays))
            _, indices = np.unique(rays[order], return_index=True)
            xy = near[order[indices]]
            projected = np.column_stack((xy, fitted_floor[2] + (xy-origin[:2]) @ fitted_floor[:2]))
    if not (candidate.any() or caution.any()):
        return projected, empty[1]
    # Return actual native upper points. A synthetic bin centre can land on
    # the opposite side of a narrow one-wheel lip.
    farthest = np.full((na, nr), -np.inf)
    np.maximum.at(farthest, (floor_az, floor_bin), floor_r)
    selected = np.flatnonzero(floor_r == farthest[floor_az, floor_bin])
    row = np.full((na, nr), -1, int)
    np.maximum.at(row, (floor_az[selected], floor_bin[selected]), selected)

    def upper_points(mask):
        angle, col = np.nonzero(mask)
        radial = j[col]
        chosen = np.where(row[angle, radial] >= 0, row[angle, radial], row[angle, radial-1])
        return floor[np.unique(chosen)]

    return np.concatenate((upper_points(candidate), projected)), upper_points(caution)[:, :2]


class DropTracker:
    """Confirm current native lips with repeated XYZ evidence in a short capture window."""

    def __init__(self, frames=3, tolerance=0.075, max_gap_s=0.35, window_s=1.0):
        if (not isinstance(frames, int) or frames < 2 or not math.isfinite(tolerance)
                or tolerance <= 0 or not math.isfinite(max_gap_s) or max_gap_s <= 0
                or not math.isfinite(window_s) or window_s < max_gap_s):
            raise ValueError("invalid drop confirmation settings")
        self.history = deque(maxlen=max(16, frames-1))
        self.frames = frames
        self.tolerance = tolerance
        self.max_gap_s = max_gap_s
        self.window_s = max(window_s, (frames-1)*max_gap_s)
        self.last_stamp = None

    def reset(self):
        self.history.clear()
        self.last_stamp = None

    def _matches(self, current, old):
        if not len(old):
            return np.zeros(len(current), bool)
        matched = np.empty(len(current), bool)
        # Typical input contains a handful of lip cells. Limit intermediate
        # storage even for unusually long or fragmented edges.
        for start in range(0, len(current), 32):
            batch = current[start:start+32]
            delta = batch[:, None, :] - old[None, :, :]
            matched[start:start+len(batch)] = np.any(
                np.einsum("ijk,ijk->ij", delta, delta) <= self.tolerance**2, axis=1)
        return matched

    def update(self, stamp_s, candidates_base, base_to_odom_rotation, base_to_odom_translation):
        """Return confirmed upper-lip XY in this capture's base frame. No pose means no evidence."""
        empty = np.empty((0, 2))
        if not math.isfinite(stamp_s) or base_to_odom_rotation is None or base_to_odom_translation is None:
            self.reset()
            return empty
        if self.last_stamp is not None:
            elapsed = stamp_s - self.last_stamp
            if elapsed <= 0:  # duplicate/late callbacks never count as another exposure
                return empty
            if elapsed >= self.max_gap_s:
                self.reset()
        rotation = np.asarray(base_to_odom_rotation)
        translation = np.asarray(base_to_odom_translation)
        base = np.asarray(candidates_base).reshape(-1, 3)
        if (rotation.shape != (3, 3) or translation.shape != (3,) or not np.isfinite(rotation).all()
                or not np.isfinite(translation).all() or not np.isfinite(base).all()):
            self.reset()
            return empty
        world = base @ rotation.T + translation
        self.last_stamp = stamp_s
        while self.history and stamp_s - self.history[0][0] > self.window_s:
            self.history.popleft()
        if not len(world):
            return empty
        # Grazing rays can miss a narrow lip in intervening exposures. Count
        # distinct captures that measured this same XYZ, including this one.
        votes = np.ones(len(world), dtype=int)
        for _, old in self.history:
            votes += self._matches(world, old)
        self.history.append((stamp_s, world))
        return base[votes >= self.frames, :2]
