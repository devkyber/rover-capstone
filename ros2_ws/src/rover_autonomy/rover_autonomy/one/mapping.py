"""Local metric mapping. Array axes are x, y throughout."""
from dataclasses import dataclass
from math import cos, sin

import numpy as np
from scipy.spatial import cKDTree

from . import native

RES = .05
LOCAL_DEPTH_HALF = .9
# Cover the full 30 m hallway from an origin near either end, on either axis.
ORIGIN = 640
SIZE = ORIGIN * 2


def cell(xy):
    return np.rint(np.asarray(xy) / RES).astype(int) + ORIGIN


def metric(index):
    return (np.asarray(index) - ORIGIN) * RES


def rotate(points, yaw):
    c, s = cos(yaw), sin(yaw)
    return np.asarray(points) @ np.array(((c, s), (-s, c)))


def outside_body(rays, front=None):
    """Exclude possible self returns from registration and mapping only."""
    if front is not None:
        # In base_link after projection (including a flipped chassis). The
        # current polygon applies to every scan, not a fixed list of bearings.
        x, y = np.abs(rays).T
        hx, hy = front.turn_half
        return (x > hx) | (y > hy) | (x+y > hx+hy-front.turn_cut)
    return (abs(rays[:, 0]) >= .255) | (abs(rays[:, 1]) >= .27)


def integrate(pose, v, dt):
    x, y, yaw = pose
    mid = yaw + .5 * dt * v.w
    return np.array((x + dt * (cos(mid)*v.x - sin(mid)*v.y),
                     y + dt * (sin(mid)*v.x + cos(mid)*v.y), yaw + dt * v.w))


@dataclass
class Scan:
    angles: np.ndarray
    ranges: np.ndarray
    limit: float = 8.

    def range_window(self, point, inverted=False):
        """Distance to a body-frame point and the three beams around it."""
        distance = np.linalg.norm(point)
        if not np.isfinite(distance) or distance <= RES or len(self.angles) < 3:
            return None
        bearing = np.arctan2(point[1], point[0]) * (-1 if inverted else 1)
        error = np.abs((np.asarray(self.angles)-bearing+np.pi) % (2*np.pi)-np.pi)
        # Keep invalid samples in the angular ordering. A shadow at the
        # old bearing must not be filled by distant returns on either side.
        i = error.argmin()
        indices = np.array([i-1, i, (i+1) % len(error)])
        ranges = np.asarray(self.ranges)[indices]
        if not np.all(error[indices]*distance < RES/2) or not np.isfinite(ranges).all():
            return None
        return distance, np.minimum(ranges, self.limit)

    def sees_past(self, point, inverted=False):
        """Require fresh ranges through a previous obstruction before resuming a view."""
        window = self.range_window(point, inverted)
        return window is not None and bool(window[1].min() > window[0]+RES)

    def hits(self, inverted):
        r = np.asarray(self.ranges)
        ok = np.isfinite(r) & (r > .05) & np.isfinite(self.angles)
        a = np.asarray(self.angles)[ok] * (-1 if inverted else 1)
        d = np.minimum(self.limit, r[ok])
        return np.column_stack((d * np.cos(a), d * np.sin(a))), r[ok] < self.limit


class Grid:
    def __init__(self):
        self.evidence = np.zeros((SIZE, SIZE), np.int8)
        self.low = np.zeros_like(self.evidence, bool)
        self.drops = np.zeros_like(self.low)
        self.depth_centres = {}
        self.depth_anchors = {}
        self.local_lips = None
        self.bounds = np.array([[ORIGIN-10]*2, [ORIGIN+10]*2])
        self.reference = None

    def update(self, pose, rays, hit, low=()):
        points = rotate(rays, pose[2]) + pose[:2]
        dest = cell(points)
        src = cell(pose[:2])
        if np.any(src < 1) or np.any(src >= SIZE-1):
            raise ValueError("outside map")
        self.bounds[0] = np.minimum(self.bounds[0], dest.min(axis=0))
        self.bounds[1] = np.maximum(self.bounds[1], dest.max(axis=0))
        if native.clear is None:
            self.clear_rays(src, dest)
        else:
            native.clear_rays(self.evidence, src, dest)
        valid = hit & ((dest >= 0) & (dest < SIZE)).all(axis=1)
        x, y = dest[valid].T
        self.evidence[x, y] = np.minimum(12, np.maximum(0, self.evidence[x, y]) + 5)
        if len(low):
            marks = cell(rotate(low, pose[2]) + pose[:2])
            self.low[tuple(marks.clip(0, SIZE-1).T)] = True

    def clear_rays(self, src, dest):
        """Rasterize towards each endpoint, excluding the last cell."""
        delta = dest - src
        lengths = np.maximum(1, abs(delta).max(axis=1))
        k = np.arange(lengths.max())
        i, j = np.nonzero(k < lengths[:, None])
        xy = src + np.rint(delta[i] * (j / lengths[i])[:, None]).astype(int)
        x, y = xy.clip(0, SIZE-1).T
        self.evidence[x, y] = np.maximum(-6, self.evidence[x, y] - 6)

    def crop(self):
        a, b = self.bounds.clip(2, SIZE-3)
        return tuple(slice(u-2, v+3) for u, v in zip(a, b))

    def project_depth(self, pose, depth, odom_marks=None):
        """Place new depth marks at the corrected pose. Preserve retained map positions.

        A full snapshot repeats old odom coordinates even after the vehicle
        has turned or slipped. Applying today's map correction to yesterday's
        points moves walls through the map. Use exact source XY pairs as
        identities, separately for objects and lips. A withdrawal owns the
        lifetime of the anchor. Local guards still see the odom projection.
        """
        self.low.fill(False)
        self.drops.fill(False)
        self.depth_centres.clear()
        self.local_lips = None
        anchors = {}
        local = []
        for key, points in depth.items():
            local.append(points[(abs(points) < LOCAL_DEPTH_HALF).all(axis=1)])
            world = rotate(points, pose[2]) + pose[:2]
            if odom_marks is not None and len(points):
                source = odom_marks[key]
                # Read-only snapshots may be reordered. Sort exact pairs
                # once per replacement, independent of map quantization.
                ids = source[:, 0].astype(complex)
                ids.imag = source[:, 1]
                old = self.depth_anchors.get(key)
                if old is not None:
                    previous, positions = old
                    idx = np.minimum(previous.searchsorted(ids), len(previous)-1)
                    retained = previous[idx] == ids
                    world[retained] = positions[idx[retained]]
                order = ids.argsort()
                anchors[key] = ids[order], world[order]
                # A camera view follows the current odom projection.
                # Keep its rows paired with the persistent map anchors.
                if key == "drop_lips":
                    self.local_lips = points[order]
            cells = cell(world)
            keep = ((cells >= 0) & (cells < SIZE)).all(axis=1)
            self.depth_centres[key] = world[keep]
            cells = cells[keep]
            self.low[tuple(cells.T)] = True
            if key == "drop_lips":
                self.drops[tuple(cells.T)] = True
        self.depth_anchors = anchors
        return np.concatenate(local) if local else ()

    def nearby_low(self, xy, *, exact_objects=False):
        # Enclose the rotated 0.9 m half-box used by the swept guard,
        # including quantization of both the centre and the marked cells.
        radius = int(np.ceil(np.sqrt(2.) * LOCAL_DEPTH_HALF / RES)) + 1
        centre = cell(xy)
        offset = np.maximum(0, centre - radius)
        box = tuple(map(slice, offset, centre + radius + 1))
        cells = np.argwhere(self.low[box]) + offset
        objects = self.depth_centres.get("objects")
        if not exact_objects or not len(cells) or objects is None or not len(objects):
            return metric(cells) - xy
        # Match the original map projection, before any round trip through
        # the current body frame. Preserve every point sharing a cell, all
        # drop cells, and any occupancy without a measured counterpart.
        delta = objects-xy
        points = objects[(abs(delta) <= (radius+1)*RES).all(axis=1)]
        width = self.low.shape[1]
        marked = cell(points)
        paired = np.isin(cells[:, 0]*width + cells[:, 1], marked[:, 0]*width + marked[:, 1])
        keep = ~paired | self.drops[tuple(cells.T)]
        return np.vstack((metric(cells[keep]), points)) - xy

    def reference_scan(self, pose, hits):
        # Fit tangents to neighbouring returns before grid quantization.
        # Reject discontinuities, tiny baselines and arcs around corners.
        cloud = rotate(hits, pose[2]) + pose[:2]
        windows = np.lib.stride_tricks.sliding_window_view(cloud, 21, axis=0)
        axis = np.arange(-10., 11.)
        tangent = windows @ (axis * (20. / (axis @ axis)))
        lengths = np.linalg.norm(tangent, axis=1)
        middle = cloud[10:-10]
        bend = np.linalg.norm(.5*(cloud[20:] + cloud[:-20]) - middle, axis=1)
        ok = (lengths > .065) & (lengths < .86) & (bend < .048)
        if ok.sum() > 40:
            normals = tangent[ok, ::-1] * [-1., 1.] / lengths[ok, None]
            self.reference = pose.copy(), cKDTree(middle[ok]), normals
        return pose

    def correct(self, pose, hits):
        """Bounded point-to-line fit seeded by ESKF motion, in the session frame."""
        if len(hits) < 55:
            return pose
        if self.reference is None:
            return self.reference_scan(pose, hits)
        origin, tree, normals = self.reference
        result = pose.copy()
        for _ in range(3):
            local = rotate(hits[::3], result[2])
            world = local + result[:2]
            distance, index = tree.query(world, distance_upper_bound=.16)
            ok = distance < .16
            if ok.sum() < max(30, len(local)*.26):
                return self.reference_scan(pose, hits)
            n = normals[index[ok]]
            residual = np.sum((tree.data[index[ok]] - world[ok])*n, axis=1)
            x, y = local[ok].T
            jacobian = np.column_stack((n, x*n[:, 1] - y*n[:, 0]))
            # Trust the wheel prediction along poorly observed corridors.
            # Downweight changed surfaces and moving objects.
            weighted = jacobian.T / (1. + (residual/.04)**2)
            delta = np.linalg.solve(weighted @ jacobian + np.diag([55., 55., 5.]),
                                    weighted @ residual)
            result += .85*np.clip(delta, [-.03, -.03, -.025], [.03, .03, .025])
            if np.linalg.norm(delta) < .001:
                break
        if np.linalg.norm(result[:2] - origin[:2]) > .65 or abs(result[2] - origin[2]) > .65:
            self.reference_scan(result, hits)
        return result


@dataclass
class Track:
    xy: np.ndarray
    velocity: np.ndarray
    stamp: float
    observations: int = 1
    moving_until: float = -1.
    history: tuple = ()

    @property
    def moving(self):
        return self.observations >= 3 and .13 < np.linalg.norm(self.velocity) < 1.8

    def at(self, now):
        return self.xy + self.velocity * (now - self.stamp)


def scan_centers(points, pose):
    """Reference arc centres in greedy association order."""
    breaks = np.flatnonzero(np.sum(np.diff(points, axis=0)**2, axis=1) > .16**2) + 1
    groups = np.split(points, breaks)
    if len(groups) > 1 and np.linalg.norm(points[0] - points[-1]) < .16:
        groups[0] = np.vstack((groups.pop(), groups[0]))
    for group in groups:
        if len(group) < 3:
            continue
        span = np.linalg.norm(group[-1] - group[0])
        if not .05 < span < .65:
            continue
        # A continuous sweep around a room can have a short chord at
        # the scan seam. Its centroid follows the sensor like a walker.
        center = group.mean(axis=0)
        # Even the most unevenly sampled compact arc must fit within
        # one full diameter of its mean. Keep all raw hits for guarding.
        if (np.sum((group-center)**2, axis=1) >= .65**2).any():
            continue
        unit = center - pose[:2]
        distance = np.linalg.norm(unit)
        if distance <= 4:
            yield center + min(.17, span * .42) * unit / max(.01, distance)


def track_clusters(now, pose, hits, previous):
    """Associate compact lidar arcs in world coordinates, without simulator IDs."""
    points = rotate(hits, pose[2]) + pose[:2]
    if not len(points):
        return []
    available = [t for t in previous if 0 < now - t.stamp <= .65]
    # A prediction is constant for the entire scan. Reject distant pairs
    # before allocating residual vectors, keeping the original greedy order.
    predictions = [t.at(now) for t in available]
    coordinates = [p.tolist() for p in predictions]
    result = []
    extract = native.scan_centers if native.centers is not None else scan_centers
    for center in extract(points, pose):
        x, y = center.tolist()
        match, best = None, .28
        for i, (a, b) in enumerate(coordinates):
            if abs(a-x) <= .28 and abs(b-y) <= .28:
                distance = np.linalg.norm(predictions[i] - center)
                if distance < best:
                    match, best = i, distance
        if match is not None:
            predictions.pop(match)
            coordinates.pop(match)
            t = available.pop(match)
            dt = now - t.stamp
            # Short scan intervals should not amplify beam jitter into a walker.
            # Preserve the 5 Hz response for slower updates and reacquisition.
            alpha = .28 * min(1., round(dt/.2, 6))
            vel = (1-alpha)*t.velocity + alpha*(center-t.xy)/dt
            moving_until = t.moving_until
            if t.observations >= 4 and .2 < np.linalg.norm(vel) < 1.5 and vel @ t.velocity > .035:
                moving_until = now + 4.
            result.append(Track(center, vel, now, t.observations+1, moving_until,
                                tuple(q for q in (*t.history, (t.stamp, t.xy)) if now-q[0] <= 2.)))
        else:
            result.append(Track(center, np.zeros(2), now))
    return result + available
