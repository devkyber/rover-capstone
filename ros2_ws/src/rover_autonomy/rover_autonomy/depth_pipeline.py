"""Camera-time depth decisions shared by the ROS producer, replay and simulation."""
from collections import deque
from dataclasses import dataclass

import numpy as np

from .depth_filter import DepthBackend, _thin, decision_patch, forward_patch_stats, process
from .drop_tracker import DropTracker, LIP_RANGE_BIN
from .elevation import RollingElevation
from .retained_objects import RetainedObjects, _keys, _packed


_VOXEL_BITS = 21
_VOXEL_LIMIT = 1 << (_VOXEL_BITS - 1)
_VOXEL_MASK = (1 << _VOXEL_BITS) - 1
_VOXEL_SHIFTS = np.array([[2 * _VOXEL_BITS], [_VOXEL_BITS], [0]])
_WIDE_KEY = np.dtype((np.void, 3 * np.dtype(np.int64).itemsize))
_NO_WIDE_KEYS = np.empty(0, dtype=_WIDE_KEY)
_EMPTY_SURFACE_PHASES = ((np.empty(0, dtype=np.int64), _NO_WIDE_KEYS),) * 8
_NEIGHBOUR_VOXELS = np.array([(x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)])


def _voxel_keys(bins):
    x, y, z = bins.T & _VOXEL_MASK
    return (x << (2 * _VOXEL_BITS)) | (y << _VOXEL_BITS) | z


def _present_in(keys, history, phase, column):
    matched = np.ones(len(keys), dtype=bool)
    for older in history:
        sorted_keys = older[phase][column]
        if not len(sorted_keys):
            matched.fill(False)
            break
        idx = np.searchsorted(sorted_keys, keys)
        matched &= (idx < len(sorted_keys)) & (keys == sorted_keys[np.minimum(idx, len(sorted_keys)-1)])
    return matched


class ConsecutiveSurfaces:
    """Match native 3-D witnesses over consecutive captures in the odom frame."""

    def __init__(self, frames, voxel):
        if frames < 2:
            raise ValueError("obstacle confirmation requires at least two captures")
        self.history = deque(maxlen=frames - 1)
        self.voxel = voxel
        self.last_stamp = None

    def reset(self):
        self.history.clear()
        self.last_stamp = None

    def update(self, stamp, points, rotation, translation):
        if rotation is None or translation is None:
            self.reset()
            return points[:0]
        if self.last_stamp is not None:
            if stamp <= self.last_stamp:
                return points[:0]
            if stamp - self.last_stamp >= .35:
                self.reset()
        self.last_stamp = stamp
        if not len(points):
            self.history.append(_EMPTY_SURFACE_PHASES)
            return points
        fixed = points @ rotation.T + translation
        # Two staggered bins per axis tolerate jitter at voxel boundaries.
        # Each witness must share the SAME bin in all required exposures.
        half_cells = np.floor(2 * fixed / self.voxel).astype(np.int64)
        confirmed = np.zeros(len(points), dtype=bool)
        current = []
        ready = len(self.history) == self.history.maxlen
        # Integer searches avoid comparing 24-byte records for ordinary odometry.
        all_fit = half_cells.min() >= -2 * _VOXEL_LIMIT and half_cells.max() < 2 * _VOXEL_LIMIT - 1
        if all_fit:
            # Each packed axis has only two variants. Shift each once and
            # combine the same fields across all eight phase combinations.
            xyz = half_cells.T
            low = ((xyz // 2) & _VOXEL_MASK) << _VOXEL_SHIFTS
            high = (((xyz + 1) // 2) & _VOXEL_MASK) << _VOXEL_SHIFTS
        for i in range(8):
            if all_fit:
                x = high[0] if i & 1 else low[0]
                y = high[1] if i & 2 else low[1]
                z = high[2] if i & 4 else low[2]
                keys = x | y | z
                current.append((np.unique(keys), _NO_WIDE_KEYS))
                if ready:
                    confirmed |= _present_in(keys, self.history, i, 0)
            else:
                # Outlying coordinates retain exact keys with all three int64 indices.
                phase = (i & 1, (i >> 1) & 1, i >> 2)
                bins = (half_cells + phase) // 2
                fit = ((bins >= -_VOXEL_LIMIT) & (bins < _VOXEL_LIMIT)).all(axis=1)
                keys = _voxel_keys(bins[fit])
                wide = bins[~fit].view(_WIDE_KEY).ravel()
                current.append((np.unique(keys), np.unique(wide)))
                if ready:
                    confirmed[fit] |= _present_in(keys, self.history, i, 0)
                    confirmed[~fit] |= _present_in(wide, self.history, i, 1)
        self.history.append(current)
        return points[confirmed]


class NearFieldMemory(RetainedObjects):
    """Blind-zone guard ported from codex/terrain-autonomy ee39c88, depth_filter.py.

    Use the same odometry cells and positive-vacancy decisions as Nav2. This
    prevents a second cache from reviving a person after Nav2 removed its mark.
    """
    def drop_snapshot(self):
        """Confirmed odom lips with a fixed allowance toward the observed upper side."""
        points = [(np.asarray(key)+.5)*self.voxel if geometry is None
                  else geometry[0][:2]-.5*LIP_RANGE_BIN*geometry[1]
                  for key, geometry in self.drops.items()]
        return np.asarray(points).reshape(-1, 2)

    def clouds(self, current, rotation, translation):
        """Return (XY, original odom keys) for braking and measured collision votes."""
        radius = self.collision_horizon_m
        near = self._near(translation, radius)
        keys = set(near)
        if len(current):
            keys.update(self.current_keys & self.cells.keys())
        keys = list(keys)
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        into_base = np.array([[c, -s], [s, c]])
        empty = np.empty((0,2))
        brake, measured = empty, empty
        ids = np.empty((0,2), dtype=int)
        if keys:
            ends = np.stack([self.cells[key].witnesses[:,:2] for key in keys]) - translation[:2]
            distance = np.linalg.norm(ends, axis=2)
            rows = np.arange(len(keys))
            closer = distance.argmin(axis=1)
            r = distance[rows, closer]
            fresh = np.array([self.cells[k].seen == self.last_stamp for k in keys])
            take = (r <= radius) | (bool(len(current)) & fresh)
            r = r[take]
            measured = ends[rows[take],closer[take]]
            ids = np.asarray(keys)[take]
            direction = measured / np.maximum(r[:,None], 1.e-9)
            centres = (ids+.5)*self.voxel - translation[:2]
            # Project the nearer extent of the native sampling footprint and
            # registered cell onto the measured bearing. Only the velocity
            # selector receives the margins. Reobservation and the collision
            # monitor need one measured vote in the original voxel.
            centre_range = np.einsum("ij,ij->i", centres, direction)
            half_extent = .5*self.voxel*np.abs(direction).sum(axis=1)
            if self.turn_holds:
                held = np.array([keys[i] in self.turn_holds for i in rows[take]], dtype=bool)
                # Keep the extra guard standoff small so it leaves room for
                # separating slides alongside the swept tyre footprint.
                half_extent[held] += min(self.config.registration_error_m, .25*self.voxel)
            face = np.maximum(0., np.minimum(r,centre_range)-half_extent)
            brake = np.where((r <= radius)[:,None],face[:,None]*direction,measured)

        lip_ids, lip_brake, lip_measured = [], [], []
        for key, geometry in self.drops.items():
            delta = (np.asarray(key)+.5)*self.voxel-translation[:2]
            if delta @ delta > radius**2 and not (len(current) and key in self.current_drop_keys):
                continue
            point = (np.nan, np.nan)
            if geometry is not None:
                lip, toward_recess = geometry
                point = lip[:2]-translation[:2]
                inward = point-.5*LIP_RANGE_BIN*toward_recess
                delta = inward if inward @ inward < point @ point else point
            lip_ids.append(key)
            lip_brake.append(delta)
            lip_measured.append(point)
        if lip_ids:
            ids = np.concatenate((ids, lip_ids))
            brake = np.concatenate((brake, lip_brake))
            measured = np.concatenate((measured, lip_measured))

        def cloud(points):
            if not lip_ids:
                return points @ into_base, ids
            # A physical surface and a confirmed lip can share the same cell.
            # Each consumer gets at most one vote. A legacy lip without its
            # measured XYZ can limit the selector but supplies no monitor vote.
            valid = np.isfinite(points).all(axis=1)
            selected, groups = points[valid], ids[valid]
            if len(selected):
                order = np.lexsort((np.einsum("ij,ij->i",selected,selected),groups[:,1],groups[:,0]))
                first = np.r_[True,np.any(np.diff(groups[order],axis=0),axis=1)]
                idx = order[first]
                selected, groups = selected[idx], groups[idx]
            return selected @ into_base, groups

        return cloud(brake), cloud(measured)

    def guard(self, current, rotation, translation, *, collision=False, return_keys=False):
        brake, measured = self.clouds(current, rotation, translation)
        cloud = measured if collision else brake
        return cloud if return_keys else cloud[0]

    def reobserve_candidates(self, keys, stamp):
        """Return memory-only occupied cells, retaining all current-sensor vetoes."""
        protected = self.native_support | self.drops.keys()
        if abs(stamp-self.scan_stamp) < .35:
            protected |= self.lidar_keys
        return (set(map(tuple, keys)) & self.cells.keys()) - protected


class ReobservationLease:
    """Temporary per-cell exceptions to the selector and monitor for a separating maneuver."""

    duration = .30

    def __init__(self):
        self.stamp = -np.inf
        self.since = {}

    def request(self, stamp, keys):
        if stamp < self.stamp:
            return
        previous = self.since if stamp-self.stamp < self.duration else {}
        self.since = {k: previous.get(k, stamp) for k in keys}
        self.stamp = stamp

    def exclusions(self, now, memory, candidates):
        if not (0 <= now-self.stamp < self.duration and -.05 <= now-memory.scan_stamp < .35):
            return set()
        return {k for k in self.since.keys() & candidates
                if memory.cells[k].support_stamp < self.since[k] and k not in memory.lidar_keys}


@dataclass
class DepthResult:
    obstacles: np.ndarray
    drops: np.ndarray
    low_marks: np.ndarray
    guard: np.ndarray
    collision: np.ndarray
    floor: np.ndarray
    patch: tuple
    extra: dict
    stats: dict


class DepthPipeline:
    def __init__(self, cfg, obstacle_frames=3, drop_frames=None, *, footprint_half=None,
                 depth_backend="numpy", on_backend_fallback=None):
        self.cfg = cfg
        self.backend = DepthBackend(depth_backend, on_fallback=on_backend_fallback)
        self.surfaces = ConsecutiveSurfaces(obstacle_frames, cfg.voxel)
        self.lips = DropTracker(cfg.drop_confirm_frames if drop_frames is None else drop_frames,
                                tolerance=1.5*cfg.voxel)
        self.elevation = RollingElevation(confirm_frames=obstacle_frames)
        self.memory = NearFieldMemory(cfg.voxel, config=cfg, footprint_half=footprint_half)

    def reset_confirmation(self):
        self.surfaces.reset()
        self.lips.reset()

    def _low_static_obstacles(self, stamp, obstacles, witnesses, points, odom_pose, laser_pose):
        if not len(obstacles):
            return obstacles[:0]
        # The live producer supplies a capture-time lookup. Replay has the pose.
        if callable(laser_pose):
            laser_pose = laser_pose()
        if laser_pose is None:
            return obstacles[:0]
        laser_R, laser_t = laser_pose
        normal = laser_R[:, 2]
        if abs(normal[2]) < .9:
            return obstacles[:0]
        # Orient the scan plane's normal up even when the scanner is inverted.
        normal = normal * np.sign(normal[2])
        limit = laser_t @ normal - self.cfg.low_mark_margin
        # Near the scan-plane crossing, range noise and voxel boundaries can
        # put returns on the same vertical face in adjoining cells. A tall
        # native neighbour vetoes persistent map placement only. The complete
        # confirmed surface still reaches the retained and braking layers.
        tall = np.einsum("ij,j->i", points, normal) >= limit
        voxel = self.cfg.voxel
        tall_keys = _keys(points[tall, :2], voxel)
        _, unique = np.unique(_packed(tall_keys), return_index=True)
        tall_cells = tall_keys[unique]
        veto = (tall_cells[:, None, :] + _NEIGHBOUR_VOXELS).reshape(-1, 2)
        transient = self.memory.transient_keys(stamp)
        if transient:
            base_R, base_t = odom_pose
            odom_xy = witnesses @ base_R[:2].T + base_t[:2]
            moving = [tuple(key) in transient for key in _keys(odom_xy, voxel)]
            veto = np.concatenate((veto, _keys(witnesses[moving, :2], voxel)))
        return obstacles[~np.isin(_packed(_keys(obstacles, voxel)), _packed(veto))]

    def update(self, stamp_s, depth, scale, intr, rotation, origin, base_R, base_t, *, laser_pose=None):
        extra = {}
        pose = None if base_R is None or base_t is None else (base_R, base_t)
        raw, _, floor, stats = process(depth, intr, rotation, origin, self.cfg, extra,
                                       depth_scale=scale, odom_pose=pose, elevation=self.elevation,
                                       stamp_s=stamp_s, backend=self.backend)
        witnesses = self.surfaces.update(stamp_s, extra["obstacle_points_base"], base_R, base_t)
        extra["confirmed_obstacle_points_base"] = witnesses
        obstacles = _thin(witnesses[:, :2], self.cfg.voxel)
        drops = self.lips.update(stamp_s, extra["drop_candidates_base"], base_R, base_t)
        marks = np.concatenate((obstacles, drops))
        if pose is not None:
            qualified = dict(extra, obstacle_points_base=witnesses,
                             unconfirmed_native_support=extra["obstacle_points_base"])
            self.memory.update(stamp_s, qualified, obstacles, drops, depth, scale, intr,
                               self.cfg, base_R, base_t, base_R @ rotation, base_R @ origin + base_t)
            (guard, guard_keys), (collision, collision_keys) = self.memory.clouds(marks, base_R, base_t)
            extra.update(guard_odom_keys=guard_keys, collision_odom_keys=collision_keys)
        else:
            guard = collision = marks
        low_static = self._low_static_obstacles(stamp_s, obstacles, witnesses, extra["points_base"], pose, laser_pose)
        low_marks = np.concatenate((low_static, drops))
        # The patch describes this exposure. A remembered point is already
        # checked at metric resolution on the commanded braking trajectory
        # (/depth/guard) and occupies Nav2's odom-registered object layer.
        patch = decision_patch(extra, obstacles, drops, origin, self.cfg)
        crest = extra.get("crest_caution_base", ())
        if len(crest):
            grid, x0, y0, res = patch
            ij = np.floor((np.asarray(crest)[:, :2] - [x0, y0])/res).astype(int)
            h, w = grid.shape
            ix, iy = ij[(ij[:, 0]>=0) & (ij[:, 0]<w) & (ij[:, 1]>=0) & (ij[:, 1]<h)].T
            grid = grid.copy()
            grid[iy, ix] = np.maximum(grid[iy, ix], 50)
            patch = grid, x0, y0, res
        stats.update(obstacles_raw=len(raw), obstacles=len(obstacles), drops=len(drops),
                     guard_cells=len(guard), **forward_patch_stats(patch, self.cfg.corridor_half_width))
        extra["floor_patch"] = patch
        return DepthResult(obstacles, drops, low_marks, guard, collision, floor, patch, extra, stats)
