"""Retained D455 object cells in odometry. Removing an object gives no floor evidence."""
from dataclasses import dataclass, field
from collections import deque
import math

import numpy as np

from .depth_filter import DepthConfig, floor_residual


_PIXEL_DU = np.tile(np.arange(-1, 2), 3)
_PIXEL_DV = np.repeat(np.arange(-1, 2), 3)


class OdometryYaw:
    """Integral of the bias-corrected base twist, sampled at camera/TF time."""
    def __init__(self):
        self.samples = deque(maxlen=128)
        self.segment = 0

    @staticmethod
    def rate(q, omega_y, omega_z):
        # Rz(yaw) Ry(pitch) Rx(roll); base_link selects the axes on either face.
        if (not .99 < sum(v*v for v in q) < 1.01
                or not math.isfinite(omega_y) or not math.isfinite(omega_z)):
            return None
        w, x, y, z = q
        sin_roll_cos_pitch = 2*(w*x+y*z)
        cos_roll_cos_pitch = 1-2*(x*x+y*y)
        cos_pitch2 = sin_roll_cos_pitch**2 + cos_roll_cos_pitch**2
        if cos_pitch2 < .64:
            return None
        return (omega_y*sin_roll_cos_pitch + omega_z*cos_roll_cos_pitch)/cos_pitch2

    def add(self, stamp, rate):
        if not math.isfinite(stamp) or (self.samples and stamp <= self.samples[-1][0]):
            return
        integral = 0.
        if self.samples:
            t, old_rate, integral, _ = self.samples[-1]
            if rate is None or old_rate is None or stamp-t > .10:
                self.segment += 1
                integral = 0.
            else:
                integral += .5*(rate+old_rate)*(stamp-t)
        self.samples.append((stamp, rate, integral, self.segment))

    def at(self, stamp):
        """Interpolate only across a continuous bracket, never across an outage."""
        later = None
        for t, rate, integral, segment in reversed(self.samples):
            if t == stamp:
                return None if rate is None else (segment, integral)
            if t < stamp:
                if later is None or later[3] != segment or rate is None:
                    return None
                # Partial trapezoid under the linearly interpolated angular rate.
                dt = stamp-t
                return segment, integral + dt*(rate+.5*dt*(later[1]-rate)/(later[0]-t))
            later = t, rate, integral, segment
        return None


def _keys(xy, voxel):
    return np.floor(xy / voxel).astype(np.int32)


def _packed(keys):
    return (keys[:, 0].astype(np.int64) << 32) | keys[:, 1].astype(np.uint32)


def _key_set(xy, voxel):
    keys = _keys(xy, voxel)
    _, first = np.unique(_packed(keys), return_index=True)
    return set(map(tuple, keys[first].tolist()))


@dataclass(slots=True)
class _Cell:
    witnesses: np.ndarray
    profile: tuple
    seen: float
    first: float
    stable: bool = False
    vacancy_votes: int = 0
    last_vote: float = -math.inf
    upper_vacant: float = -math.inf
    owner: int = -1
    prior_view: int | None = None
    anchor: tuple | None = None
    support_stamp: float = -math.inf
    passed_under_footprint: bool = False
    turn_supported: bool = False


@dataclass
class _Track:
    center: np.ndarray
    anchor: np.ndarray
    seen: float
    keys: set
    identity: int
    recent: dict = field(default_factory=dict)
    profiles: dict = field(default_factory=dict)
    moving_profiles: dict = field(default_factory=dict)
    frames: int = 1
    moving_until: float = -math.inf
    vacated: bool = False


def _components(cells):
    """Connected native marks on a coarse XY lattice; used only for motion evidence."""
    buckets = {}
    for x, y in cells:
        buckets.setdefault((x//2, y//2), set()).add((x, y))
    groups = []
    while buckets:
        k, members = buckets.popitem()
        stack = [k]
        while stack:
            x, y = stack.pop()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    adj = (x+dx, y+dy)
                    other = buckets.pop(adj, None)
                    if other is not None:
                        stack.append(adj)
                        members.update(other)
        groups.append(members)
    return groups


def _moving_shapes(recent):
    """Index measured intervals by relative position within a moving component."""
    indexed = {}
    for x, y, low, high in recent:
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                indexed.setdefault((x+dx, y+dy), []).append((low, high))
    return indexed


def _matches_shape(shape, indexed):
    x, y, low, high = shape
    return any(abs(low-lo) <= 1 and abs(high-hi) <= 1
               for lo, hi in indexed.get((x, y), ()))


def _eligible(cell, shape, indexed):
    # A native sightline previously through this same volume establishes a
    # new arrival. A nearer occluder reveals background with no such proof.
    return cell.prior_view == 1 or (cell.prior_view == 0 and _matches_shape(shape, indexed))


class RetainedObjects:
    """Retain near-field hazards and corroborate persistent map objects across views.

    Moving status needs displaced, uniquely associated clusters and positively
    vacated former cells in odometry. A separate deadline limits near cells
    held after turning exhausts their registration budget.
    """
    collision_horizon_m = 1.65
    turn_hold_s = 15.0
    drop_hold_s = 60.0         # bounded revisit after a confirmed lip leaves view
    drop_hold_travel_m = 7.0   # integrated odometry since the last confirmed view

    def __init__(self, voxel, moving_timeout=0.75, *, config=None, footprint_half=None):
        self.voxel = float(voxel)
        self.moving_timeout = float(moving_timeout)
        self.tile_size = max(1, round(1.0/voxel))
        self.cells = {}
        self.current_keys = set()
        self.current_drop_keys = set()
        self.native_support = set()
        self.lidar_keys = set()
        self.drop_anchors = {}
        self.drop_holds = {}        # {drop key: deadline} for edges past their turn budget
        self.config = DepthConfig(voxel=voxel) if config is None else config
        self.footprint_half = footprint_half
        self.travel = 0.0
        self.turn = 0.0
        self.signed_turn = 0.0
        self.twist_yaw = OdometryYaw()
        self.yaw_difference = None
        self.pose_stamp = -math.inf
        self.pose_xy = None
        self.pose_yaw = 0.0
        self.tiles = {}
        # Odom cell -> (measured upper-lip XYZ, unit XY toward recessed side).
        self.drops = {}
        self.floor_votes = set()
        self.expiring = {}
        self.recently_vacated = {}
        self.turn_holds = {}
        # Baseline corroboration selects the strictness of witnessed vacancy.
        self.single_view = {}
        self.vacancy_radius = self.collision_horizon_m
        self.last_eye = None
        self.blind_profile = None
        self.tracks = []
        self.component_keys = set()
        self.components = []
        self.history = deque(maxlen=4)
        self.next_identity = 0
        self.last_stamp = -math.inf
        self.scan_stamp = -math.inf
        self.scan_votes = set()
        self.dirty = True
        self.withdrawn = False

    def _record_pose(self, stamp, rotation, translation):
        if stamp <= self.pose_stamp:
            return
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        if self.pose_xy is not None:
            turn = math.remainder(yaw-self.pose_yaw, math.tau)
            self.travel += math.dist(translation[:2], self.pose_xy)
            self.turn += abs(turn)
            self.signed_turn += turn
        gyro = self.twist_yaw.at(stamp)
        self.yaw_difference = (gyro[0], gyro[1]-self.signed_turn) if gyro is not None else None
        self.pose_stamp, self.pose_xy, self.pose_yaw = stamp, translation[:2].copy(), yaw

    def _anchor(self, distance):
        return self.travel, self.turn, distance, self.yaw_difference

    def _registration_error(self, anchor):
        if anchor is None:
            return 0., 0., self.config.registration_error_m
        s, a, r, prior = anchor
        travel, turn = self.travel-s, self.turn-a
        cfg = self.config
        yaw = cfg.odom_heading_drift*travel
        budget = cfg.registration_error_m
        now = self.yaw_difference
        if prior is not None and now is not None and prior[0] == now[0]:
            yaw += abs(now[1]-prior[1])
        elif r > self.collision_horizon_m:
            # No continuous twist integral. Protect the near blind approach;
            # reduce the allowed map-registration error at longer lever arms.
            budget *= self.collision_horizon_m/r
        # Angular error at a lever arm r moves its endpoint by at most r*yaw.
        # The current range can be up to last-witness range plus path length.
        independent = cfg.odom_position_drift*travel + (r+travel)*yaw
        turn_error = turn*(cfg.odom_turn_position_drift + (r+travel)*cfg.odom_turn_heading_drift)
        return independent + turn_error, independent, budget

    def _expire_registration(self, stamp):
        supported = self.lidar_keys if abs(stamp-self.scan_stamp) < .35 else set()
        keys = list(supported & self.cells.keys())
        if keys:
            centres = (np.asarray(keys)+.5)*self.voxel
            for k, distance in zip(keys, np.linalg.norm(centres-self.pose_xy, axis=1)):
                cell = self.cells[k]
                cell.anchor = self._anchor(distance)
                if self.scan_stamp > cell.support_stamp:
                    cell.support_stamp = self.scan_stamp
                    cell.passed_under_footprint = False
                self.turn_holds.pop(k, None)
        self._record_footprint_overlap()
        radius = min(self.vacancy_radius, self.collision_horizon_m)
        withdrawn = []
        for k, cell in self.cells.items():
            held = k in self.turn_holds
            if cell.seen == stamp and not held:
                continue  # re-anchored at this capture
            error, independent, budget = self._registration_error(cell.anchor)
            if not held and error <= budget:
                continue
            if (not cell.passed_under_footprint
                    and (held or (cell.turn_supported and independent <= budget))
                    and math.dist(((k[0]+.5)*self.voxel, (k[1]+.5)*self.voxel), self.pose_xy) <= radius):
                # With no fresh witness, leave time to separate and collect
                # two vacancy votes, including after the cell comes into view.
                self.turn_holds.setdefault(k, stamp+self.turn_hold_s)
            else:
                withdrawn.append(k)
        for k in withdrawn:
            self._remove(k)
        for k, anchor in list(self.drop_anchors.items()):
            error, independent, budget = self._registration_error(anchor)
            held = k in self.drop_holds
            if not held and error <= budget:
                continue
            # A turn beside a lip can hide it until a return from the other
            # side of the corner. Keep the fixed mark through that revisit.
            if held:
                retain = (stamp < self.drop_holds[k]
                          and self.travel - anchor[0] <= self.drop_hold_travel_m)
            else:
                near = math.dist(((k[0]+.5)*self.voxel, (k[1]+.5)*self.voxel), self.pose_xy) <= radius
                retain = near and independent <= budget
            if retain:
                self.drop_holds.setdefault(k, stamp+self.drop_hold_s)
                continue
            self.drop_holds.pop(k, None)
            del self.drops[k], self.drop_anchors[k]
            self.floor_votes.discard(k)
            self.dirty = self.withdrawn = True

    def _record_footprint_overlap(self):
        if self.footprint_half is None:
            return
        # Include a voxel diagonal in the tile query, then test native
        # positions so quantisation cannot move a beside-the-rover return inside.
        radius = math.hypot(*self.footprint_half) + math.sqrt(2)*self.voxel
        keys = [key for key in self._near(self.pose_xy, radius)
                if not self.cells[key].passed_under_footprint]
        if not keys:
            return
        c, s = math.cos(self.pose_yaw), math.sin(self.pose_yaw)
        into_base = np.array([[c, -s], [s, c]])
        witnesses = np.stack([self.cells[key].witnesses[:, :2] for key in keys])
        # A grazing overlap can be a real obstacle beside a tyre. Require
        # a witness inside the footprint by half a registration cell before
        # using the passage as evidence against an ageing mark.
        interior = np.asarray(self.footprint_half) - self.voxel / 2
        inside = (np.abs((witnesses-self.pose_xy) @ into_base) < interior).all(axis=2)
        for i in np.flatnonzero(inside.any(axis=1)):
            self.cells[keys[i]].passed_under_footprint = True

    def advance_without_camera(self, stamp, rotation, translation):
        """Apply registration limits even while camera data is absent."""
        if stamp > self.pose_stamp:
            self._record_pose(stamp, rotation, translation)
            self._expire_registration(stamp)

    def snapshot(self):
        keys = self.cells.keys() | self.drops
        return (np.array(list(keys), dtype=np.float32).reshape(-1, 2) + 0.5)*self.voxel

    def _tile(self, k):
        return k[0]//self.tile_size, k[1]//self.tile_size

    def _near(self, origin, distance):
        span = self.voxel*self.tile_size
        low = np.floor((origin[:2]-distance)/span).astype(int)
        high = np.floor((origin[:2]+distance)/span).astype(int)
        return [k for i in range(low[0], high[0]+1) for j in range(low[1], high[1]+1)
                for k in self.tiles.get((i, j), ())]

    def _remove(self, key):
        if self.cells.pop(key, None) is None:
            return
        tile = self._tile(key)
        self.tiles[tile].remove(key)
        if not self.tiles[tile]:
            del self.tiles[tile]
        self.expiring.pop(key, None)
        self.turn_holds.pop(key, None)
        self.single_view.pop(key, None)
        self.dirty = True
        self.withdrawn = True

    def expire(self, stamp):
        self.recently_vacated = {k: deadline for k, deadline in self.recently_vacated.items()
                                 if stamp < deadline}
        expired = {k for k, deadline in self.expiring.items() if stamp >= deadline}
        expired.update(k for k, deadline in self.turn_holds.items() if stamp >= deadline)
        for key in expired:
            self._remove(key)
        return len(expired)

    def transient_keys(self, stamp):
        """Odom cells with an active motion or witnessed-vacancy deadline."""
        return {k for deadlines in (self.expiring, self.recently_vacated)
                for k, deadline in deadlines.items() if stamp < deadline}

    def clear_scan(self, stamp, ranges, angle_min, increment, rmin, rmax, rotation, origin):
        """Withdraw scan-height witnesses on two measured rays beyond their cell.

        The D800 beam over a shoe gives no information about the shoe. Only a
        cell whose entire recorded height interval is in the scan plane can
        be withdrawn here. Native depth owns the other heights and drop edges.
        """
        if stamp <= self.scan_stamp:
            return
        previous = self.scan_votes if stamp-self.scan_stamp < .35 else set()
        self.scan_stamp, self.scan_votes = stamp, set()
        self.lidar_keys = set()
        if len(ranges) < 3 or increment <= 0 or not np.isfinite([angle_min, increment, rmin, rmax]).all():
            return
        # An occupied laser endpoint in the same registered XY voxel is an
        # independent collision witness. A ray passing above a low shoe isn't.
        finite = np.flatnonzero(np.isfinite(ranges) & (ranges >= rmin) & (ranges <= min(4., rmax)))
        theta = angle_min+increment*finite
        laser_xy = ranges[finite, None]*np.column_stack((np.cos(theta), np.sin(theta)))
        world_xy = laser_xy @ rotation[:2, :2].T + origin[:2]
        self.lidar_keys = _key_set(world_xy, self.voxel)
        horizon = min(4.0, rmax)
        keys = [k for k in self._near(origin, horizon) if self.cells[k].seen < stamp]
        if not keys:
            return
        witnesses = (np.stack([self.cells[k].witnesses for k in keys])-origin) @ rotation
        in_plane = np.all(np.abs(witnesses[:, :, 2]) <= .01, axis=1)
        center = witnesses[:, :, :2].mean(axis=1)
        distance = np.linalg.norm(center, axis=1)
        bearing = np.mod(np.arctan2(center[:, 1], center[:, 0])-angle_min, 2*math.pi)
        index = np.rint(bearing/increment).astype(int)
        eligible = np.flatnonzero(in_plane & (distance >= rmin) & (distance <= horizon)
                                  & (index >= 1) & (index < len(ranges)-1))
        if len(eligible):
            measured = ranges[index[eligible, None] + np.arange(-1, 2)]
            past = np.all(np.isfinite(measured) & (measured <= rmax) &
                          (measured > distance[eligible, None]+2*self.voxel), axis=1)
            self.scan_votes = {keys[i] for i in eligible[past]}
            for k in self.scan_votes & previous:
                self._remove(k)

    def _observe(self, stamp, points_base, marks, base_R, base_t, *, floor_plane=None, face_points=()):
        if not len(marks) or not len(points_base):
            return set()
        voxel = self.voxel
        native = points_base[np.isin(_packed(_keys(points_base[:, :2], voxel)),
                                     _packed(_keys(marks, voxel)))]
        if not len(native):
            return set()
        xyz = native @ base_R.T + base_t
        keys = _keys(xyz[:, :2], voxel)
        packed = _packed(keys)
        order = np.lexsort((xyz[:, 2], packed))
        _, start, count = np.unique(packed[order], return_index=True, return_counts=True)
        # Keep low and high physical surfaces in one XY cell separate. Seeing
        # beyond only the top of a former leg cannot erase a short object below.
        lower = order[start]
        upper = order[start+count-1]
        # A flat repeatable patch may be a floor reflection. Credit a top
        # above measured ground, or a compact native face in the same voxel.
        turn_geometry = np.zeros(len(upper), dtype=bool)
        cfg = self.config
        if floor_plane is not None:
            top = native[upper]
            eye = (self.last_eye-base_t) @ base_R
            height = top[:, 2] - (top[:, :2]-eye[:2]) @ floor_plane[:2] - floor_plane[2]
            turn_geometry |= height > cfg.climbable_height + cfg.floor_band
        if len(face_points):
            face_xy = face_points @ base_R[:2, :].T + base_t[:2]
            turn_geometry |= np.isin(packed[lower], _packed(_keys(face_xy, voxel)))
        seen = set()
        distances = np.maximum(np.linalg.norm(xyz[lower,:2]-base_t[:2], axis=1),
                               np.linalg.norm(xyz[upper,:2]-base_t[:2], axis=1))
        witnesses_by_cell = np.stack((xyz[lower], xyz[upper]), axis=1)
        profiles = np.rint(witnesses_by_cell[:, :, 2]/voxel).astype(int).tolist()
        for key, witnesses, distance, geometry, profile in zip(
                map(tuple, keys[lower].tolist()), witnesses_by_cell, distances, turn_geometry, profiles):
            seen.add(key)
            if key not in self.cells:
                self.tiles.setdefault(self._tile(key), set()).add(key)
                self.dirty = True
            previous = self.cells.get(key)
            low, high = witnesses[:, 2]
            turn_supported = bool(geometry or (previous and previous.turn_supported
                                               and abs(high-previous.witnesses[1, 2]) <= cfg.floor_band))
            if self.last_eye is not None:
                eye_x, eye_y = self.last_eye[:2]
                if previous is None:
                    self.single_view[key] = eye_x, eye_y, low, high, stamp
                elif key in self.single_view:
                    x, y, old_low, old_high, started = self.single_view[key]
                    # The same measured vertical interval from two camera
                    # positions separated by 25 cm. Pure rotation
                    # about the optical centre adds no translational baseline.
                    if (stamp-started >= .8 and (x-eye_x)**2+(y-eye_y)**2 >= .25**2 and
                            high >= old_low-voxel/2 and low <= old_high+voxel/2):
                        del self.single_view[key]
                        turn_supported = True
            first = previous.first if previous and stamp-previous.seen <= 0.35 else stamp
            # A second of direct evidence in the same odometry cell protects
            # it from another track. Stamp subtraction at epoch time carries
            # sub-microsecond roundoff around this inclusive threshold.
            stable = bool((previous and previous.stable) or stamp-first >= 1.0-1.e-6)
            if previous and previous.stable:
                # An occluder can expose only the top of a previously stable
                # surface. Its remembered low witness still needs a vacancy.
                if previous.witnesses[0, 2] < witnesses[0, 2]:
                    witnesses[0] = previous.witnesses[0]
                    profile[0] = previous.profile[0]
                if previous.witnesses[1, 2] > witnesses[1, 2]:
                    witnesses[1] = previous.witnesses[1]
                    profile[1] = previous.profile[1]
            # Quantise the low and high measured surfaces at the same metric
            # resolution as XY. A flat patch need not share a tall object's
            # motion even when it lies within the object's height range.
            self.cells[key] = _Cell(witnesses, tuple(profile), stamp, first, stable,
                                    owner=previous.owner if previous else -1,
                                    prior_view=previous.prior_view if previous else None, anchor=self._anchor(distance),
                                    support_stamp=stamp, turn_supported=turn_supported)
            self.turn_holds.pop(key, None)
            if stable:
                self.expiring.pop(key, None)
        return seen

    def _vacancies(self, keys, optical_R, optical_t, raw, scale, intr, cfg, base_R, base_t, plane,
                   foreground=None, partial=False):
        if not keys:
            return np.zeros((0, 2), bool)
        world = np.stack([self.cells[k].witnesses for k in keys]).reshape(-1, 3)
        optical = (world-optical_t) @ optical_R
        z = optical[:, 2]
        fx, fy, cx, cy = intr
        u = np.rint(fx*optical[:, 0]/np.maximum(z, 0.01) + cx).astype(int)
        v = np.rint(fy*optical[:, 1]/np.maximum(z, 0.01) + cy).astype(int)
        h, w = raw.shape
        ok = ((z >= cfg.min_range) & (z <= cfg.max_range)
              & (u >= 1) & (u < w-1) & (v >= 1) & (v < h-1))
        idx = np.flatnonzero(ok)
        if len(idx):
            # The original measured point lies clearly in front of *all* raw
            # returns in the 3x3 neighborhood. Zero, occlusion and background
            # interpolated by the Viewer's filters cannot prove vacancy.
            px = u[idx, None]+_PIXEL_DU
            py = v[idx, None]+_PIXEL_DV
            measured = raw[py, px].astype(np.float32)*scale
            margin = np.maximum(2*self.voxel, cfg.noise_k*cfg.noise_coeff*z[idx]**2)
            if foreground is not None:
                foreground.reshape(-1)[idx] = np.all((measured >= cfg.min_range) &
                                                     (measured < (z[idx]-margin)[:,None]), axis=1)
            # Glossy floors can return coherent virtual depths behind an old
            # shoe. Check the *observed endpoints* against local floor height.
            # Optical z is measured in metres, so residual is affine along a
            # pixel ray. No second point cloud or repeated plane fit is needed.
            a, b, c = (0., 0., -cfg.base_height) if plane is None else plane
            normal_optical = np.array([-a, -b, 1.]) @ base_R.T @ optical_R
            # fit_floor centers XY at the optical eye. At that point x-ox
            # and y-oy vanish even when the camera has a horizontal lever arm.
            eye_z = ((optical_t-base_t) @ base_R)[2]
            normal_ray = (normal_optical[0]*(px-cx)/fx +
                          normal_optical[1]*(py-cy)/fy + normal_optical[2])
            minimum = cfg.floor_band + cfg.plane_height_tolerance if plane is None else -cfg.floor_band
            physical = eye_z-c + measured*normal_ray >= minimum
            past = ((measured > (z[idx]+margin)[:, None]) &
                    (measured <= cfg.max_range) & physical)
            positive = np.all(past,axis=1)
            if partial:
                # For far single-view marks only, tolerate missing neighbours
                # around a *measured* centre pixel. Every observed neighbour
                # must see physical background; foreground and reflections
                # veto the vote. Both original heights need two captures.
                far = np.sum((world[:,:2]-base_t[:2])**2,axis=1) > self.vacancy_radius**2
                single = np.repeat([k in self.single_view for k in keys],2)
                absent = (measured == 0.) | ~np.isfinite(measured)
                positive |= (far[idx] & single[idx] & past[:,4] & (past.sum(axis=1) >= 5)
                             & np.all(past | absent, axis=1))
            ok[idx] = positive
        return ok.reshape(-1, 2)

    def _floor_vacancies(self, keys, extra, raw, scale, intr, cfg, base_R, base_t,
                         camera_R, camera_t, upper_clear):
        """Direct floor evidence at both witness locations, using native pixels."""
        vacant = np.zeros(len(keys), bool)
        plane = extra.get("observed_floor_plane")
        if plane is None or not keys:
            return vacant
        origin = (camera_t-base_t) @ base_R
        witnesses = np.stack([self.cells[k].witnesses for k in keys])
        local = (witnesses-base_t) @ base_R
        near = np.linalg.norm(local[:, :, :2]-origin[:2], axis=2).max(axis=1) <= cfg.floor_clear_range
        height = floor_residual(local.reshape(-1, 3), origin, plane).reshape(-1, 2)
        # An overhead surface requires independent evidence its top is gone.
        candidates = np.flatnonzero(near & ((height.max(axis=1) <= self.voxel) | upper_clear))
        if not len(candidates):
            return vacant
        ground = local[candidates].reshape(-1, 3)
        ground[:, 2] -= height[candidates].ravel()
        optical = (ground @ base_R.T + base_t-camera_t) @ camera_R
        fx, fy, cx, cy = intr
        z = optical[:, 2]
        u = np.rint(fx*optical[:, 0]/np.maximum(z, .01) + cx).astype(int)
        v = np.rint(fy*optical[:, 1]/np.maximum(z, .01) + cy).astype(int)
        h, w = raw.shape
        idx = np.flatnonzero((z >= cfg.min_range) & (u >= 1) & (u < w-1) & (v >= 1) & (v < h-1))
        if not len(idx):
            return vacant
        px, py = u[idx, None]+_PIXEL_DU, v[idx, None]+_PIXEL_DV
        measured = raw[py, px].astype(np.float64)*scale
        valid = np.isfinite(measured) & (measured >= cfg.min_range) & (measured <= cfg.max_range)
        rays = np.stack(((px-cx)/fx, (py-cy)/fy, np.ones_like(measured)), axis=-1)
        base = (rays*np.where(valid, measured, 0.)[..., None]) @ (base_R.T @ camera_R).T + origin
        residual = floor_residual(base.reshape(-1, 3), origin, plane).reshape(measured.shape)
        band = cfg.floor_support_band
        odom_xy = base @ base_R[:2].T + base_t[:2]
        targets = witnesses[candidates, :, :2].reshape(-1, 2)[idx]
        same_cell = (_keys(odom_xy, self.voxel) == _keys(targets, self.voxel)[:, None]).all(axis=2)
        delta = odom_xy-targets[:, None]
        close = np.einsum("ijk,ijk->ij", delta, delta) <= (self.voxel/2)**2
        support = valid & (np.abs(residual) <= band) & same_cell & close
        seen = np.zeros(len(ground), bool)
        seen[idx] = (support.sum(axis=1) >= 2) & ~np.any(valid & (residual > band), axis=1)
        clear = candidates[seen.reshape(-1, 2).all(axis=1)]
        if not len(clear):
            return vacant
        # A second ray through the same low cell can still see a partial
        # obstacle. A measured lip or current LiDAR return also owns its cell.
        points = extra["points_base"]
        above = points[floor_residual(points, origin, plane) > band]
        lips = extra.get("drop_candidates_base")
        if lips is not None and len(lips):
            above = np.concatenate((above, lips))
        occupied = _key_set(above @ base_R[:2].T + base_t[:2], self.voxel)
        protected = self.native_support | self.drops.keys()
        if abs(self.last_stamp-self.scan_stamp) < .35:
            protected |= self.lidar_keys
        protected |= occupied
        vacant[clear] = [keys[i] not in protected for i in clear]
        return vacant

    def _motion(self, stamp, seen, vacated, upper_vacancies):
        if seen != self.component_keys:
            self.component_keys = seen.copy()
            self.components = _components(seen)
        groups = self.components
        # Association uncertainty rises with clutter. Bound the pairwise
        # motion search while preserving all positive marks and vacancy tests.
        if max(len(groups), len(self.tracks)) > 128:
            self.tracks = []
            for key in seen:
                self.expiring.pop(key, None)
            return
        centers = np.array([np.mean(list(g), axis=0)*self.voxel for g in groups]).reshape(-1, 2)
        old = [t for t in self.tracks if stamp-t.seen <= 0.45]
        matches = {}
        if groups and old:
            prior = np.array([t.center for t in old])
            dist = np.linalg.norm(centers[:, None]-prior, axis=2)
            for i, j in enumerate(dist.argmin(axis=1)):
                gate = 0.08 + 1.8*(stamp-old[j].seen)
                if (i == np.argmin(dist[:, j]) and dist[i, j] <= gate and
                        np.count_nonzero(dist[i] < dist[i, j]+self.voxel) == 1 and
                        np.count_nonzero(dist[:, j] < dist[i, j]+self.voxel) == 1):
                    size_ratio = (len(groups[i])+1)/(len(old[j].keys)+1)
                    if 0.5 <= size_ratio <= 2.0:
                        matches[i] = old[j]
        tracks = []
        for i, keys in enumerate(groups):
            center = centers[i]
            t = matches.get(i)
            if t is None:
                t = _Track(center, center, stamp, set(), self.next_identity)
                self.next_identity += 1
            else:
                t.frames += 1
            sources = t.recent.keys() & vacated
            t.vacated |= bool(sources)
            # Two independent tall cells from this component can also prove
            # that its upper surface moved. Both need two consecutive native
            # views of physical background. Lower cells retain their own owner.
            upper = t.recent.keys() & upper_vacancies
            if len(upper) >= 2:
                t.vacated = True
                sources |= upper
            # A walker can temporarily join an unrelated surface in XY.
            # Only the low/high profiles of *visibly vacated* old cells
            # transfer moving status, with one voxel of viewpoint tolerance.
            t.moving_profiles = {p: when for p, when in t.moving_profiles.items() if stamp-when <= 1.2}
            t.moving_profiles.update((t.profiles[k], stamp) for k in sources)
            occupancy = _moving_shapes(t.moving_profiles)
            # Keep the last 3 s of this one component's occupancy. A parked
            # person can start moving after the camera's view of their silhouette
            # has changed. A second track cannot retire a prior owner's cells.
            t.recent = {k: when for k, when in t.recent.items() if stamp-when <= 3.0}
            t.profiles = {k: p for k, p in t.profiles.items() if k in t.recent}
            t.recent.update(dict.fromkeys(keys, stamp))
            cx, cy = np.rint(center/self.voxel).astype(int)
            t.profiles.update((k, (k[0]-cx, k[1]-cy, *self.cells[k].profile)) for k in keys)
            for k in keys:
                if not self.cells[k].stable or self.cells[k].owner < 0:
                    self.cells[k].owner = t.identity
            displacement = np.linalg.norm(center-t.anchor)
            if t.frames >= 3 and t.vacated and displacement >= max(0.12, 2*self.voxel):
                t.moving_until = stamp + 0.65
                t.anchor = center
                t.vacated = False
                # Retire the trail only after a witnessed displacement. Long
                # static surfaces merging into a mover must not inherit its timer.
                for k, when in t.recent.items():
                    cell = self.cells.get(k)
                    if cell is None or cell.owner != t.identity or not _eligible(cell, t.profiles[k], occupancy):
                        continue
                    # A formerly stationary cell may follow its own proven
                    # moving track once the top of its original volume is
                    # positively vacant. Another static track keeps its cell.
                    if not cell.stable or (k not in seen and stamp-cell.upper_vacant <= 0.35):
                        self.expiring[k] = when + self.moving_timeout
            for k in keys:
                if (stamp < t.moving_until and not self.cells[k].stable
                        and _eligible(self.cells[k], t.profiles[k], occupancy)):
                    self.expiring[k] = stamp + self.moving_timeout
                else:
                    self.expiring.pop(k, None)
            t.center, t.seen, t.keys = center, stamp, keys
            tracks.append(t)
        self.tracks = tracks

    def update(self, stamp, extra, marks, drops, raw, scale, intr, cfg,
               base_R, base_t, camera_R, camera_t):
        """Accept one capture, all transforms evaluated at its stamp in odometry."""
        if stamp <= self.last_stamp:
            return
        previous_stamp = self.last_stamp
        consecutive = stamp-previous_stamp <= 0.35
        self.last_stamp = stamp
        self.last_eye = camera_t
        self._record_pose(stamp, base_R, base_t)
        # Rotate the eroded near face of the optical frustum into the body.
        # A protective disk around the *base* then covers the blind range
        # after any yaw, plus the measured-floor stopping strip and one cell
        # diagonal for discretisation. Recompute on sensor profile changes.
        if getattr(cfg, "floor_check_length", None) is not None:
            camera_in_base = base_R.T @ camera_R
            lever = (camera_t-base_t) @ base_R
            profile = (tuple(intr), raw.shape, cfg.min_range, cfg.floor_check_length,
                       tuple(np.round(camera_in_base.ravel(), 6)), tuple(np.round(lever, 6)))
            if profile != self.blind_profile:
                self.blind_profile = profile
                fx, fy, cx, cy = intr
                height, width = raw.shape
                rays = np.array([[(u-cx)/fx, (v-cy)/fy, 1.]
                                 for u in (0,width-1) for v in (0,height-1)])
                corners = cfg.min_range*rays @ camera_in_base.T + lever
                self.vacancy_radius = (np.linalg.norm(corners[:,:2],axis=1).max()
                                       + cfg.floor_check_length + math.sqrt(2)*self.voxel)
        # The axle fallback gives local height evidence. It cannot establish
        # gravity-registered geometry for holding a mark through odometry drift.
        seen = self._observe(stamp, extra["obstacle_points_base"], marks, base_R, base_t,
                             floor_plane=extra.get("gravity_floor_plane", extra["floor_plane"]),
                             face_points=extra.get("obstacle_face_points_base", ()))
        self.current_keys = seen
        self.native_support = seen
        native = extra.get("unconfirmed_native_support")
        if native is not None and len(native):
            world_xy = native @ base_R[:2, :].T + base_t[:2]
            self.native_support = seen | (_key_set(world_xy, self.voxel) & self.cells.keys())
            for key in self.native_support-seen:
                delta = (np.asarray(key)+.5)*self.voxel-base_t[:2]
                self.cells[key].anchor = self._anchor(np.linalg.norm(delta))
                self.cells[key].support_stamp = stamp
                self.cells[key].passed_under_footprint = False
                self.turn_holds.pop(key, None)
        new = [k for k in seen if self.cells[k].prior_view is None]
        if new:
            arrived = np.zeros(len(new), bool)
            hidden = np.zeros(len(new), bool)
            for prior_stamp, pose in self.history:
                if stamp-prior_stamp > 0.5:
                    continue
                foreground = np.zeros((len(new),2), bool)
                vacancy = self._vacancies(new, *pose, foreground=foreground)
                # Even when the ground is uncertain, a measured return through
                # the upper surface can witness arrival. Retiring an already
                # static cell still requires both low and high vacancies.
                arrived |= vacancy[:,1]
                hidden |= foreground.any(axis=1)
            for k, state in zip(new, np.where(arrived, 1, np.where(hidden, -1, 0))):
                self.cells[k].prior_view = int(state)
        candidates = [k for k in self._near(camera_t, cfg.max_range) if k not in seen]
        vacated = set()
        upper_vacancies = set()
        rays = self._vacancies(candidates, camera_R, camera_t, raw, scale, intr,
                              cfg, base_R, base_t, extra["floor_plane"], partial=True)
        ground = self._floor_vacancies(candidates, extra, raw, scale, intr, cfg, base_R, base_t,
                                      camera_R, camera_t, rays[:, 1])
        for k, (low_clear, high_clear), floor_clear in zip(candidates, rays, ground):
            cell = self.cells[k]
            if high_clear:
                if (consecutive and cell.upper_vacant == previous_stamp and
                        cell.witnesses[1,2]-cell.witnesses[0,2] > self.voxel):
                    upper_vacancies.add(k)
                cell.upper_vacant = stamp
            prior_vote = consecutive and cell.last_vote == previous_stamp
            cell.vacancy_votes = ((cell.vacancy_votes if prior_vote else 0) + 1
                                  if floor_clear or (low_clear and high_clear) else 0)
            cell.last_vote = stamp
            if cell.vacancy_votes >= 2:
                vacated.add(k)
                self.recently_vacated[k] = stamp + self.moving_timeout
                self._remove(k)
        self._motion(stamp, seen, vacated, upper_vacancies)
        self.history.append((stamp, (camera_R, camera_t, raw, scale, intr, cfg,
                                     base_R, base_t, extra["floor_plane"])))

        # The upper lip is itself floor. Seeing just that floor again says
        # nothing about support on the far side of the edge.
        new_drops = set()
        if len(drops):
            heights = {tuple(p[:2]): p[2] for p in extra.get("drop_candidates_base", ())}
            for xy in drops:
                height = heights.get(tuple(xy))
                lip = base_R @ np.append(xy, -cfg.base_height if height is None else height) + base_t
                key = tuple(_keys(lip[:2], self.voxel))
                new_drops.add(key)
                self.drop_anchors[key] = self._anchor(np.linalg.norm(lip[:2]-base_t[:2]))
                self.drop_holds.pop(key, None)
                if key not in self.drops:
                    self.dirty = True
                    self.drops[key] = None
                if self.drops[key] is None and height is not None:
                    ray = lip[:2] - camera_t[:2]
                    distance = np.linalg.norm(ray)
                    if distance > self.voxel:
                        self.drops[key] = lip, ray/distance
        self.current_drop_keys = new_drops
        witnessed = self._bridged_drops(extra, new_drops, cfg, base_R, base_t)
        removals = witnessed & self.floor_votes if consecutive else set()
        for key in removals:
            del self.drops[key]
            self.drop_anchors.pop(key, None)
            self.drop_holds.pop(key, None)
        self.dirty |= bool(removals)
        self.withdrawn |= bool(removals)
        self.floor_votes = witnessed - removals
        self._expire_registration(stamp)
        self.expire(stamp)

    def _bridged_drops(self, extra, new_drops, cfg, base_R, base_t):
        floor = extra["floor_points_base"]
        if not self.drops or not len(floor):
            return set()
        support = floor @ base_R.T + base_t
        veto = extra["support_veto"]
        if len(veto):
            conflict = np.column_stack((veto, np.full(len(veto), -cfg.base_height))) @ base_R.T + base_t
            conflict[:, 2] = np.nan  # veto all affected bins, regardless of height
            support = np.concatenate((support, conflict))

        # Group the current exposure once. An old edge outside observed tiles
        # costs a dictionary lookup; many edges share the same native samples.
        span = 4*self.voxel
        tiles = _keys(support[:, :2], span)
        packed = _packed(tiles)
        order = packed.argsort()
        _, starts = np.unique(packed[order], return_index=True)
        groups = {tuple(tiles[indices[0]]): support[indices] for indices in np.split(order, starts[1:])}
        slope = math.tan(math.radians(cfg.grade_limit_deg))
        tolerance = 2*cfg.floor_band
        witnessed = set()
        for key, geometry in self.drops.items():
            if geometry is None or key in new_drops:
                continue
            lip, direction = geometry
            tx, ty = _keys(lip[:2], span)
            nearby = [groups[(i, j)] for i in range(tx-1, tx+2) for j in range(ty-1, ty+2)
                      if (i, j) in groups]
            if not nearby:
                continue
            samples = np.concatenate(nearby) - lip
            along = samples[:, :2] @ direction
            lateral = samples[:, 1]*direction[0] - samples[:, 0]*direction[1]
            in_track = ((np.abs(lateral) <= .65*self.voxel) &
                        (along >= -.5*self.voxel) & (along < 2.5*self.voxel))
            along, z = along[in_track], samples[in_track, 2]
            if len(z) < 9 or not np.all(np.abs(z) <= tolerance + slope*np.abs(along)):
                continue
            bins = np.floor(along/self.voxel+.5).astype(int)
            if np.min(np.bincount(bins, minlength=3)) < 3:
                continue
            # Two adjoining bins must also agree with each other. Neither a
            # recessed bottom nor multi-height returns describe a drivable bridge.
            levels = [z[bins == i] for i in range(3)]
            if (all(np.ptp(b) <= tolerance+slope*self.voxel for b in levels)
                    and np.max(np.abs(np.diff([np.median(b) for b in levels]))) <= tolerance+slope*self.voxel):
                witnessed.add(key)
        return witnessed

    def add_late(self, stamp, native, marks, base_R, base_t):
        if stamp == self.last_stamp:
            self.current_keys.update(self._observe(stamp, native, marks, base_R, base_t))
