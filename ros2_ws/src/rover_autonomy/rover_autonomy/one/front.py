"""Look at the intended travel direction before autonomous translation."""
from collections import deque
from functools import lru_cache
from math import pi
from pathlib import Path

import yaml
import numpy as np

from ..floor_support import UNKNOWN_SPEED
from ..terrain import TerrainConfig, braking_limit
from .drive import Twist
from .mapping import LOCAL_DEPTH_HALF, RES, cell, metric, rotate


TURN_RADIUS = .46
TURN_START = .24
TURN_RELEASE = .11


@lru_cache(maxsize=1)
def review_ranges():
    """Body-centred distances for a centred D455 floor observation."""
    cfg = Path(__file__).resolve().parents[2]/"config/depth.yaml"
    if not cfg.is_file():
        from ament_index_python.packages import get_package_share_directory
        cfg = Path(get_package_share_directory("rover_autonomy"))/"config/depth.yaml"
    camera = yaml.safe_load(cfg.read_text(encoding="utf8"))["depth_obstacles"]["ros__parameters"]
    offset = np.linalg.norm(camera["mount_xyz"][:2])
    return (offset + camera["min_range"] + camera["voxel"],
            offset + camera["floor_clear_range"] - camera["voxel"])


@lru_cache(maxsize=1)
def pivot_geometry():
    """Use the same swept tyre rectangle and horizon as the collision monitor."""
    cfg = Path(__file__).resolve().parents[2]/"config/nav2.yaml"
    if not cfg.is_file():
        from ament_index_python.packages import get_package_share_directory
        cfg = Path(get_package_share_directory("rover_autonomy"))/"config/nav2.yaml"
    approach = yaml.safe_load(cfg.read_text(encoding="utf8"))["collision_monitor"]["ros__parameters"]["FootprintApproach"]
    half, cut = monitor_geometry(approach["points"])
    horizon = float(approach["time_before_collision"])
    if not np.isfinite(horizon) or horizon <= 0:
        raise ValueError("inconsistent pivot horizon")
    return half, cut, horizon


def pivot_radius():
    """Distance to the furthest corner of the configured bevelled footprint."""
    (x, y), cut, _ = pivot_geometry()
    return max(np.hypot(x-cut, y), np.hypot(x, y-cut))


def monitor_geometry(vertices):
    """Share the configured symmetric 45 degree bevel with the native publisher."""
    pts = np.asarray(vertices, dtype=float).reshape(-1, 2)
    half = np.max(abs(pts), axis=0)
    cut = float(half.sum() - np.max(np.sum(abs(pts), axis=1)))
    if (not np.isfinite(half).all() or np.linalg.norm(half) >= TURN_RADIUS
            or not 0. <= cut < min(half)):
        raise ValueError("inconsistent pivot geometry")
    x, y = half
    expected = {(sx*a, sy*b) for sx in (-1, 1) for sy in (-1, 1)
                for a, b in ((x-cut, y), (x, y-cut))}
    if (len(pts) != len(expected)
            or not np.allclose(sorted(map(tuple, pts)), sorted(expected), rtol=0., atol=1.e-12)):
        raise ValueError("expected symmetric collision footprint")
    return half, cut


def pivot_arc_clear(points, yaw, half, cut):
    """Exact signed sweep of the monitor polygon around the chassis origin.

    Along an edge, radial reach has no interior maximum. Check endpoints
    of the requested arc and all vertex bearings crossed along the way.
    Opposite vertices repeat every pi. A tangency counts as contact.
    """
    if not len(points):
        return True
    if not np.isfinite(yaw) or not np.isfinite(points).all():
        return False
    x, y = half
    vertices = ((x-cut, y), (x, y-cut))
    r2 = np.sum(points*points, axis=1)
    mask = r2 <= max(a*a+b*b for a, b in vertices) + 1.e-12
    if not mask.any():
        return True
    near, r2 = points[mask], r2[mask]
    for at in (near, rotate(near, -yaw)):
        inside = (abs(at) <= half+1.e-12).all(axis=1)
        if (inside & (abs(at).sum(axis=1) <= x+y-cut+1.e-12)).any():
            return False
    angle = np.arctan2(near[:, 1], near[:, 0])
    if yaw < 0:
        angle = -angle
    for a, b in vertices:
        corner = np.arctan2(b, a)
        sweep = np.minimum((angle-corner) % pi, (angle+corner) % pi)
        if ((r2 <= a*a+b*b+1.e-12) & (sweep <= abs(yaw)+1.e-12)).any():
            return False
    return True


class FrontView:
    def __init__(self, half_width, *, half_length=None):
        self.half_width = half_width
        self.self_half = None if half_length is None else np.array([half_length, half_width])
        self.blocker = None
        self.floor_mark = None
        self.object_only = False
        self.pivot_snapshot = self.pivot_objects = None
        self.turn_half, self.turn_cut, self.horizon = pivot_geometry()
        self.pivot_radius = pivot_radius()
        if self.self_half is not None and not (
                np.isfinite(self.self_half).all() and (self.self_half > 0.).all()
                and (self.self_half < self.turn_half).all()
                and self.self_half.sum() < self.turn_half.sum()-self.turn_cut):
            raise ValueError("invalid mounted self footprint")
        self.frames = deque(maxlen=3)
        self.patch_geometry = None
        self.braking = TerrainConfig()
        self.sides = deque(maxlen=3)
        self.recheck_floor = False
        self.stage_start = None
        self.recent_hits = deque(maxlen=8)
        self.pivot_hits = np.empty((0, 2))
        self.after = -np.inf
        self.headings = deque(maxlen=32)
        self.last_seen = -np.inf
        self.turn_sign = 0.

    def reset(self):
        self.pivot_snapshot = self.pivot_objects = None
        self.floor_mark = None
        self.stage_start = None
        self.recent_hits.clear()
        self.pivot_hits = np.empty((0, 2))
        self.sides.clear()
        self.frames.clear()
        self.headings.clear()
        self.turn_sign = 0.

    def observe(self, stamp, grid, y, resolution, *, x=None):
        if not np.isfinite(stamp) or stamp <= max(self.after, self.last_seen):
            return
        self.last_seen = stamp
        self.floor_mark = None
        if (grid.ndim != 2 or not np.isfinite(y) or not np.isfinite(resolution)
                or resolution <= 0. or grid.shape[1] < 2):
            self.frames.clear()
            self.sides.clear()
            self.recheck_floor = True
            return
        centers = y + (np.arange(len(grid))+.5)*resolution
        inside = abs(centers) < self.half_width
        corridor = grid[inside]
        if x is not None and np.isfinite(x):
            # Keep the measured patch origin. Cell centres are approximate,
            # and a 100 can represent either a surface or a drop lip.
            col, row = np.nonzero((corridor == 100).T)
            if len(col):
                self.floor_mark = (x+(col[0]+.5)*resolution, centers[inside][row[0]])
        # An obstructed outer strip can suggest a new camera view, never
        # clearance. Offset the sightline away from that strip only.
        side = 0
        if (len(corridor) and len(corridor)*resolution >= 2*self.half_width
                and np.isin(corridor, [-1, 0, 100]).all()):
            marks = centers[inside][(corridor == 100).any(axis=1)]
            if len(marks):
                for sign in (-1, 1):
                    opposite = corridor[centers[inside]*sign > 0]
                    if ((marks*sign < -self.half_width*.5).all() and len(opposite)
                            and (opposite == 0).mean() >= .5):
                        side = sign
        self.sides.append((stamp, side))
        located = x is not None and np.isfinite(x) and x > 0.
        # A measured obstacle in a later column does not invalidate the
        # ground in front of it. The closest strip is the last chance to
        # observe a hazard before it enters the stereo blind zone.
        if (not len(corridor) or len(corridor)*resolution < 2*self.half_width
                or y > -self.half_width or y+len(grid)*resolution < self.half_width
                or (x is not None and not located)
                or not np.isin(corridor, [-1, 0, 50, 100]).all()
                or (corridor[:, 0] > 0).any() or (not located and (corridor > 0).any())):
            self.recheck_floor = True
            self.frames.clear()
            return
        geometry = (x, y, resolution, corridor.shape)
        if self.patch_geometry != geometry:
            self.frames.clear()
            self.patch_geometry = geometry
        self.patch_y = centers[inside][0] - resolution/2
        self.frames.append((stamp, corridor))

    def missing_strip(self, now):
        """Locate a persistently unseen track for an in-place observation."""
        if (len(self.frames) != 3 or now-self.frames[0][0] > .55
                or not -.05 <= now-self.frames[-1][0] < .30
                or self.frames[0][0] <= self.after):
            return None
        x, _, pitch, (height, _) = self.patch_geometry
        samples = np.stack([patch for _, patch in self.frames])
        if x is None or height < 3 or (samples > 0).any():
            return None
        right, centre, left = np.array_split(np.arange(height), 3)
        repeated = (samples == 0).sum(axis=0) >= 2
        for rows in (centre, right, left):
            # Isolated valid cells can alternate between columns while
            # the track remains unobserved. A complete recent capture
            # rules out reacting to a short dropout.
            if not repeated[rows].any() and ((samples[:, rows] == 0).sum(axis=(1, 2)) <= 1).all():
                y = self.patch_y + (rows.mean()+.5)*pitch
                return np.array([[x+.5*pitch, y], [x+1.5*pitch, y]])
        return None

    def repeated_bins(self):
        samples = np.stack([patch == 0 for _, patch in self.frames])
        return samples[-1] & (samples.sum(axis=0) >= 2)

    def observed_heading(self, tangent, tolerance):
        """Aim along a measured floor strip near the planned departure."""
        x, _, pitch, (height, width) = self.patch_geometry
        useful = self.repeated_bins()
        cols = np.arange(width)
        distance = x+(cols+.5)*pitch
        # Reserve enough angular displacement to see a different strip
        # even if steering releases at the near end of the tolerance.
        for angle in np.arange(4*tolerance, TURN_START, tolerance/2)[::-1]*np.sign(tangent):
            if abs(angle-tangent) > TURN_RELEASE:
                continue
            y = distance*np.tan(angle)
            rows = np.floor((y-self.patch_y)/pitch).astype(int)
            if (rows >= 0).all() and (rows < height).all() and useful[rows, cols].all():
                return angle
        return None

    def enters_floor_view(self, points):
        """Would one cell of travel bring a complete distant row into view?"""
        x, _, pitch, (height, width) = self.patch_geometry
        if x is None or len(self.frames) != 3 or any((p > 0).any() for _, p in self.frames):
            return False
        distant = points[..., 0].max(axis=1) >= x+width*pitch
        col = np.floor((points[..., 0]-RES-x)/pitch).astype(int)
        row = np.floor((points[..., 1]-self.patch_y)/pitch).astype(int)
        inside = (row >= 0) & (row < height) & (col >= 0) & (col < width)
        seen = inside & self.repeated_bins()[row.clip(0, height-1), col.clip(0, width-1)]
        return bool((distant & seen.all(axis=1)).any())

    def floor_angles(self, points, tolerance):
        """Rank views by repeatable camera bins, never by assumed free space.

        Points are rows of samples spanning each suspected edge. Count a
        row only if every sample projects to a useful bin both at the aim
        and at early release. A new capture must still decide clearance.
        """
        x, _, pitch, (height, width) = self.patch_geometry
        if x is None:
            return ()
        useful = self.repeated_bins()
        steps = np.arange(3*tolerance, pi/4, tolerance)
        # Compare with both the present view and the next straight grid
        # cell. Don't brake for a pivot if continuing can gain as much.
        angles = np.r_[0., 0., np.column_stack((steps, -steps)).ravel()]
        turns = np.stack((angles, angles-np.sign(angles)*tolerance))[:, :, None, None]
        c, s = np.cos(turns), np.sin(turns)
        u, v = points[..., 0], points[..., 1]
        col = np.floor((u*c+v*s-x)/pitch).astype(int)
        col[:, 1] = np.floor((u-x-RES)/pitch).astype(int)
        row = np.floor((v*c-u*s-self.patch_y)/pitch).astype(int)
        inside = (row >= 0) & (row < height) & (col >= 0) & (col < width)
        seen = inside & useful[row.clip(0, height-1), col.clip(0, width-1)]
        complete = seen.all(axis=(0, 3))
        count = complete.sum(axis=1)
        # Avoid spending the one inspection on an isolated member of a
        # larger group. Track the closest edge the view actually covers.
        better = (2*count > len(points)) & (count > max(count[:2]))
        indices = np.flatnonzero(better)
        return [(angles[i], complete[i].argmax())
                for i in indices[np.argsort(-count[indices], kind="stable")]]

    def recent_floor_mark(self, now):
        if self.last_seen > self.after and -.05 <= now-self.last_seen < .30:
            return self.floor_mark
        return None

    def floor_limit(self, now, request=None):
        if (len(self.frames) < 2 or not -.05 <= now-self.frames[-1][0] < .30):
            return 0.
        full = len(self.frames) == 3 and now-self.frames[0][0] <= .55
        if full:
            self.recheck_floor = False
        if self.recheck_floor or now-self.frames[-2][0] > .55:
            return 0.
        x, _, resolution, shape = self.patch_geometry
        samples = np.stack([p for _, p in self.frames])
        if not full:
            samples = samples[-2:]
        if x is None:
            return self.support_limit(samples == 0, full)
        # Bound travel until the next decision AND braking on stale input.
        # Stop before the limiting cell can disappear into the blind zone
        # or be reached by a projecting corner, whichever happens first.
        radius = np.linalg.norm(self.turn_half)
        ratio = 1. if request is None else 1. + abs(request.w)*radius/request.x
        age = max(0., now-self.frames[-1][0])
        best = 0.
        for count in range(1, shape[1]+1):
            if ((samples[:, :, count-1] > 0).any()
                    or not (samples[-1, :, count-1] == 0).any()):
                break
            distance = count*resolution - max(0., radius-x)
            cap = min(distance/self.horizon, braking_limit(distance, self.braking, age))/ratio
            if cap <= best:
                continue
            best = max(best, min(cap, self.support_limit(samples[:, :, :count] == 0, full)))
            if request is not None and best >= request.x:
                break
        return best

    @staticmethod
    def support_limit(samples, full):
        if full:
            # Keep full speed tied to repeated measurements in the same cells.
            coverage = np.sum(samples, axis=0) >= 2
            current = coverage & samples[-1]
            if (coverage.any(axis=0).all()
                    and all(b.any() for b in np.array_split(current, 3))):
                if coverage.mean() >= .6 and coverage.any(axis=1).all():
                    return np.inf
                return UNKNOWN_SPEED / 2
        # Early crawl needs support at every distance in each third on both
        # captures. Match a one-row shift inside that third only, never across
        # tracks or along the direction of travel.
        previous, latest = samples[-2:]
        repeated = []
        for a, b in zip(np.array_split(previous, 3), np.array_split(latest, 3)):
            near = a.copy()
            near[1:] |= a[:-1]
            near[:-1] |= a[1:]
            repeated.append((near & b).any(axis=0))
        repeated = np.array(repeated)
        if repeated.all() or (full and repeated.any(axis=0).all() and repeated.any(axis=1).all()):
            return UNKNOWN_SPEED / 2
        return 0.

    def clear(self, now):
        return self.floor_limit(now) > 0.

    def track_pivot(self, now, pose, hits):
        # One missed beam must not restart a pivot and discard the floor
        # observations needed to drive forward. Only remember the swept
        # circle, in world coordinates, without painting the occupancy map.
        while self.recent_hits and now-self.recent_hits[0][0] > .35:
            self.recent_hits.popleft()
        close = hits[np.sum(hits**2, axis=1) < TURN_RADIUS**2]
        if len(close):
            self.recent_hits.append((now, rotate(close, pose[2])+pose[:2]))
        if self.recent_hits:
            world = np.vstack([p for _, p in self.recent_hits])
            self.pivot_hits = rotate(world-pose[:2], -pose[2])
        else:
            self.pivot_hits = np.empty((0, 2))

    def track_turn_depth(self, now, pose, grid, depth, previous, *, paused_review=False,
                         prepare_review=False):
        """Keep known objects classified through a rotating crop corner.

        Lip and object publications are independent. Never infer identity
        from proximity to a lip. Carry only the same odom IDs through a
        stationary pivot, with all lips distant in both coordinate frames.
        """
        prior = self.pivot_snapshot
        self.pivot_snapshot = self.pivot_objects = None
        self.object_only = False
        if depth is None or "drop_lips" not in depth or not depth.keys() <= {"objects", "drop_lips"}:
            return
        lips = depth["drop_lips"]
        mapped = rotate(grid.depth_centres["drop_lips"]-pose[:2], -pose[2])
        if not np.isfinite(lips).all() or len(mapped) != len(lips):
            return
        self.object_only = not any((abs(p) < LOCAL_DEPTH_HALF).all(axis=1).any()
                                   for p in (lips, mapped))
        if (not len(lips) or "objects" not in grid.depth_anchors
                or "drop_lips" not in grid.depth_anchors
                or any((np.linalg.norm(p, axis=1) <= LOCAL_DEPTH_HALF+RES).any()
                       for p in (lips, mapped))):
            return
        lip_ids = grid.depth_anchors["drop_lips"][0]
        ids, centres = grid.depth_anchors["objects"]
        # A diagonal start can already have a distant lip in a crop
        # corner. Collect a stationary baseline for a goal inspection.
        # This first sample cannot classify a sweep.
        preparing = prepare_review and previous == Twist()
        if self.object_only or (preparing and prior is None):
            self.pivot_snapshot = now, pose[:2].copy(), lip_ids, ids
            return
        if prior is None or previous.x or previous.y or not (previous.w or paused_review or preparing):
            return
        stamp, origin, previous_lips, previous_ids = prior
        if (not 0 < now-stamp <= .35 or np.linalg.norm(pose[:2]-origin) >= RES
                or not np.array_equal(lip_ids, previous_lips)):
            return
        # Independent withdrawals can remove a door while the lip stays.
        # Any new or reacquired object requires fresh classification.
        if not np.array_equal(ids, previous_ids) and not np.isin(ids, previous_ids).all():
            return
        self.pivot_snapshot = now, origin, previous_lips, ids
        # Include both live and retained coordinates, without rounding
        # or pairing by nearest neighbour. Unknown cells stay unpaired.
        local = depth["objects"]
        near = (abs(local) <= TURN_RADIUS).all(axis=1)
        delta = centres-pose[:2]
        close = (abs(delta) <= TURN_RADIUS+RES).all(axis=1)
        self.pivot_objects = np.vstack((local[near], rotate(delta[close], -pose[2])))
        # During a stopped inspection, preserve measured identities only.
        # Zero rate does not authorise either turn in continuing_turn().
        self.pivot_rate = previous.w

    def resume_review(self, direction):
        if self.pivot_objects is not None and not self.pivot_rate:
            self.pivot_rate = direction

    def continuing_turn(self, rate):
        return self.pivot_objects is not None and rate is not None and rate*self.pivot_rate > 0

    def turn_clear(self, hits=(), low=(), *, rate=None, inspection=False):
        self.blocker = None
        # Unclassified marks and drop lips retain the full circular veto.
        depth = np.asarray(low).reshape(-1, 2)
        depth = depth[np.sum(depth*depth, axis=1) <= TURN_RADIUS**2]
        if len(depth) and not self.object_only:
            unknown = depth
            if self.continuing_turn(rate) or (inspection and self.inspection_ready()):
                known = self.pivot_objects
                match = np.isin(depth[:, 0]+1j*depth[:, 1], known[:, 0]+1j*known[:, 1])
                unknown = depth[~match]
            if len(unknown):
                self.blocker = ("depth", unknown[np.sum(unknown**2, axis=1).argmin()])
                return False
        # The radius is a broad-phase query. A point outside the requested
        # arc cannot hit a tyre just because a full revolution would reach it.
        near = []
        for pts in (hits, self.pivot_hits):
            if len(pts):
                p = np.asarray(pts)
                near.append(p[np.sum(p*p, axis=1) <= TURN_RADIUS**2])
        lidar_count = sum(map(len, near))
        if len(depth):
            near.append(depth)
        if not any(map(len, near)):
            return True
        obstacles = np.vstack(near)
        # View selection asks if either direction is open. Every actual
        # request below checks its signed rate again, including slower turns.
        rates = (-.38, .38) if rate is None else (rate,)
        def clear(points, r):
            return pivot_arc_clear(points, r*self.horizon, self.turn_half, self.turn_cut)

        if any(clear(obstacles, r) for r in rates):
            return True
        if rate is not None:
            # Find a point actually intersecting this sweep. The closest
            # return can be on the side we are turning away from.
            source = "lidar"
            if clear(obstacles[:lidar_count], rate):
                source, obstacles = "depth", obstacles[lidar_count:]
            else:
                obstacles = obstacles[:lidar_count]
            while len(obstacles) > 1:
                mid = len(obstacles)//2
                obstacles = obstacles[mid:] if clear(obstacles[:mid], rate) else obstacles[:mid]
            self.blocker = (source, obstacles[0])
        return False

    def inspection_ready(self):
        return self.pivot_objects is not None and not self.pivot_rate

    def glance(self, now):
        if (len(self.sides) == 3 and now-self.sides[0][0] <= .55
                and -.05 <= now-self.sides[-1][0] < .30
                and len({s for _, s in self.sides}) == 1):
            if self.sides[-1][1]:
                return self.sides[-1][1]
            # Three hazard-free views agree on an unseen outer strip.
            # A glance toward the supported side grants no translation.
            if len(self.frames) == 3:
                sides = []
                for _, patch in self.frames:
                    if (patch > 0).any():
                        return 0
                    right, center, left = np.array_split(patch == 0, 3)
                    if not center.any(axis=0).all():
                        return 0
                    if not right.any() and left.any(axis=0).all():
                        sides.append(1)
                    elif not left.any() and right.any(axis=0).all():
                        sides.append(-1)
                    else:
                        return 0
                if len(set(sides)) == 1:
                    return sides[0]
        return 0

    def face(self, delta):
        if abs(delta) > TURN_START or (self.turn_sign and abs(delta) > TURN_RELEASE):
            if not self.turn_sign or abs(delta) < 2.8:
                self.turn_sign = 1. if delta > 0 else -1.
            return Twist(w=self.turn_sign*min(.38, 1.25*abs(delta)))
        self.turn_sign = 0.
        return None

    def staging(self, now, pose):
        if self.stage_start is None:
            return False
        started, origin = self.stage_start
        return (0 <= now-started <= 8. and np.linalg.norm(pose[:2]-origin[:2]) < .60
                and np.cos(pose[2]-origin[2]) >= .995)

    def turn_approach(self, grid, pose, hits, low, now, speed):
        """Move straight to measured turning room, preserving the mission goal."""
        if self.stage_start is not None:
            _, previous = self.stage_start
            if (np.linalg.norm(pose[:2]-previous[:2]) > .75
                    or np.cos(pose[2]-previous[2]) < .9):
                self.stage_start = None
        obs = [p for p in (hits, low, self.pivot_hits) if len(p)]
        if not obs:
            return None
        measured = np.vstack(obs)
        nearest = np.min(np.linalg.norm(measured, axis=1))
        if nearest >= TURN_RADIUS:
            self.stage_start = None
            return None
        # Only a side or rear obstruction may motivate moving into the
        # forward corridor. Never infer free floor from a missing return.
        if (self.stage_start is not None and not self.staging(now, pose)) or not self.clear(now):
            return None
        started, origin = self.stage_start or (now, pose)
        travel = np.linalg.norm(pose[:2]-origin[:2])
        # Require observed free cells across the complete strip of new
        # ground and a clear destination circle. Recheck on each scan.
        centre = cell(pose[:2])
        radius = int(np.ceil(1.25/RES))
        if np.any(centre < radius) or np.any(centre+radius >= grid.low.shape):
            return None
        box = tuple(slice(i-radius, i+radius+1) for i in centre)
        evidence = grid.evidence[box]
        xy = rotate(metric(np.indices(evidence.shape).reshape(2,-1).T+centre-radius)-pose[:2], -pose[2])
        occupied = (evidence >= 3) | grid.low[box] | grid.drops[box]
        mapped = xy[occupied.ravel()]
        obstacles = np.vstack((measured, mapped))
        drops = xy[grid.drops[box].ravel()]
        low_cells = xy[grid.low[box].ravel()]
        unseen = xy[evidence.ravel() >= 0]
        x, y = xy.T
        unknown = (x >= .24) & (abs(y) <= .32) & (evidence.ravel() >= 0)
        advance = min(speed, .10)
        # A measured corner bounds a full pivot. Account for the whole
        # square of a rasterized observation and any residual forward travel
        # during the monitor horizon. Keep the larger unclassified depth veto.
        pad = RES / np.sqrt(2.)
        room = self.pivot_radius
        depth_room = TURN_RADIUS if not self.object_only else room
        low = np.asarray(low)

        def intrudes(points, radius, step):
            if not len(points):
                return False
            delta = points[:, 0]-np.clip(points[:, 0], step, step+advance*self.horizon)
            return np.any(delta**2 + points[:, 1]**2 <= radius**2 + 1.e-12)

        for step in np.arange(.10, .61-travel, RES):
            # Check the whole candidate plus one collision-monitor horizon.
            # A drop beyond that stop cannot veto a shorter way to turn.
            if len(drops):
                end = step + advance*self.horizon
                dx = drops[:, 0]-np.clip(drops[:, 0], 0., end)
                if np.any(dx**2+drops[:, 1]**2 <= .43**2 + 1.e-12):
                    break
            if (unknown & (x <= step+.31)).any():
                break
            dx = obstacles[:, 0]-np.clip(obstacles[:, 0], 0., step)
            if ((abs(dx) <= .31) & (abs(obstacles[:, 1]) <= .32)).any():
                break
            if (not intrudes(measured, room, step)
                    and not intrudes(mapped, room+pad, step)
                    and not intrudes(low_cells, depth_room+pad, step)
                    and not intrudes(drops, TURN_RADIUS+pad, step)
                    and not intrudes(low, depth_room, step)
                    and not intrudes(unseen, TURN_RADIUS, step)):
                if self.stage_start is None:
                    self.stage_start = (now, pose.copy())
                return Twist(x=advance)
        return None

    def track_heading(self, now, yaw):
        # Compare against headings during the actual capture window. A
        # long gentle bend need not discard three fresh, aligned views.
        if self.headings and self.headings[-1] == (now, yaw):
            return
        if not self.headings or now-self.headings[-1][0] > .55:
            self.after = now
            self.frames.clear()
            self.headings.clear()
        self.headings.append((now, yaw))
        while len(self.headings) > 1 and self.headings[1][0] < now-.55:
            self.headings.popleft()
        for i in range(len(self.headings)-2, -1, -1):
            if abs((yaw-self.headings[i][1]+pi) % (2*pi)-pi) > .10:
                self.after = max(self.after, self.headings[i+1][0])
                while self.frames and self.frames[0][0] <= self.after:
                    self.frames.popleft()
                break

    def filter(self, v, now, yaw, hits, low=()):
        self.track_heading(now, yaw)
        if v.x < 0 or v.y:
            return Twist(), "direction outside camera"
        if not v.x and v.w:
            # The corner sweeps a larger circle than straight-line travel.
            # Hold if a measured point is inside the rotation envelope.
            if not self.turn_clear(hits, low, rate=v.w):
                return Twist(), "turn blocked"
            self.after = now
            self.frames.clear()
            self.sides.clear()
        if v.x > 0:
            limit = self.floor_limit(now, v)
            if not limit:
                return Twist(), "waiting for D455 floor"
            if v.x > limit:
                return Twist(limit, 0., v.w*limit/v.x), None
        return v, None
