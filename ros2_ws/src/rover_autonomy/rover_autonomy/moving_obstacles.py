"""Capture-time LiDAR tracking and constant-velocity estimates, without ROS."""
from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np


@dataclass(frozen=True)
class MovingObstacleConfig:
    horizon_s: float = 2.0
    scan_period_s: float = .18
    track_lifetime_s: float = .50
    vision_lifetime_s: float = 1.5
    min_speed_mps: float = .10
    max_speed_mps: float = 2.0
    cluster_gap_m: float = .13
    max_cluster_size_m: float = .65
    max_range_m: float = 3.0
    association_m: float = .30
    vacancy_margin_m: float = .12
    max_tracks: int = 24


@dataclass(frozen=True)
class _Scan:
    ranges: np.ndarray
    angle_min: float
    increment: float
    range_min: float
    range_max: float
    pose: tuple

    @property
    def wrap(self):
        n = len(self.ranges)
        return n if abs(self.increment) * (n + 1) >= math.tau else 0

    def free_at(self, point, margin):
        dx, dy = point - self.pose[:2]
        distance = math.hypot(dx, dy)
        if not self.range_min <= distance <= self.range_max - margin:
            return False
        bearing = (math.atan2(dy, dx) - self.pose[2] - self.angle_min) * np.sign(self.increment)
        beam = round((bearing % math.tau) / abs(self.increment))
        indices = np.arange(beam - 1, beam + 2)
        if self.wrap:
            indices %= self.wrap
        elif indices[0] < 0 or indices[-1] >= len(self.ranges):
            return False
        # Finite returns beyond the old location certify vacancy. Missing,
        # occluded and filtered beams cannot establish that a target moved.
        measured = self.ranges[indices]
        return bool(np.all((measured > distance + margin) & (measured <= self.range_max)))


def transform_xy(points, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + (x, y)


def _clusters(points, beams, wrap, origin, config):
    """Group adjacent returns before size gating, including the full-scan seam."""
    if len(points) < 3:
        return np.empty((0, 2)), np.empty(0)
    gaps = np.diff(points, axis=0)
    breaks = np.flatnonzero((np.sum(gaps * gaps, axis=1) > config.cluster_gap_m**2)
                            | (np.diff(beams) > 2)) + 1
    groups = np.split(points, breaks)
    if (wrap and len(groups) > 1 and beams[0] + wrap - beams[-1] <= 2
            and math.dist(points[0], points[-1]) <= config.cluster_gap_m):
        groups[0] = np.concatenate((groups[-1], groups[0]))
        groups.pop()
    compact = [group for group in groups if len(group) >= 3
               and np.linalg.norm(np.ptp(group, axis=0)) <= config.max_cluster_size_m]
    if not compact:
        return np.empty((0, 2)), np.empty(0)
    centers = np.array([group.mean(axis=0) for group in compact])
    radii = np.array([np.max(np.hypot(*(group - center).T)) for group, center in zip(compact, centers)])
    order = np.argsort(np.hypot(*(centers - origin).T))[:config.max_tracks]
    return centers[order], radii[order]


@dataclass
class _Track:
    # Independent 1-D [position, velocity] filters share the same covariance.
    state: np.ndarray
    radius: float
    stamp: float
    covariance: np.ndarray = field(default_factory=lambda: np.diag([.035**2, .6**2]))
    samples: deque = field(default_factory=lambda: deque(maxlen=5))
    moving: bool = False
    verified_at: float = -math.inf
    confirmed_at: float = -math.inf

    def position(self, stamp):
        return self.state[0] + (stamp - self.stamp) * self.state[1]

    def update(self, center, radius, stamp, scan, config):
        dt = stamp - self.stamp
        transition = np.array([[1., dt], [0., 1.]])
        accel = np.array([.5 * dt**2, dt])
        predicted = transition @ self.covariance @ transition.T + .9**2 * np.outer(accel, accel)
        gain = predicted[:, 0] / (predicted[0, 0] + .035**2)
        self.state = transition @ self.state + gain[:, None] * (center - self.position(stamp))
        self.covariance = predicted - np.outer(gain, predicted[0])
        self.radius, self.stamp = radius, stamp
        self.samples.append((stamp, center, scan))
        speed = math.hypot(*self.state[1])
        self.moving = False
        if len(self.samples) < 4 or not config.min_speed_mps <= speed <= config.max_speed_mps:
            return
        middle_t, middle, _ = self.samples[len(self.samples) // 2]
        start_t, start, start_scan = self.samples[0]
        direction = self.state[1] / speed
        interval_speeds = ((middle - start) @ direction / (middle_t - start_t),
                           (center - middle) @ direction / (stamp - middle_t))
        # Check both directions of occupancy change. A centroid sliding along
        # a static surface, or a swap at an occlusion edge, cannot qualify on
        # displacement alone. Allow a newly occluded view of a verified mover.
        if min(interval_speeds) < config.min_speed_mps:
            return
        if (scan.free_at(start, config.vacancy_margin_m)
                and start_scan.free_at(center, config.vacancy_margin_m)):
            self.verified_at = stamp
        self.moving = stamp - self.verified_at < config.track_lifetime_s


@dataclass(frozen=True)
class Prediction:
    start: np.ndarray
    velocity: np.ndarray
    radius: float
    valid_for: float
    confirmed: bool


class MovingObstacleTracker:
    def __init__(self, config=MovingObstacleConfig()):
        self.config = config
        self.stamp = -math.inf
        self.tracks = []

    def observe(self, ranges, angle_min, increment, range_min, range_max, pose, stamp):
        if stamp - self.stamp < self.config.scan_period_s - 1e-6:
            return False
        self.stamp = stamp
        ranges = np.asarray(ranges)
        scan = _Scan(ranges, angle_min, increment, range_min, range_max, pose)
        beams = np.flatnonzero((ranges >= range_min) & (ranges > 0)
                              & (ranges <= min(range_max, self.config.max_range_m)))
        a, r = angle_min + beams * increment, ranges[beams]
        world = transform_xy(np.column_stack((r * np.cos(a), r * np.sin(a))), pose)
        centers, radii = _clusters(world, beams, scan.wrap, pose[:2], self.config)
        tracks = [track for track in self.tracks if stamp - track.stamp < self.config.track_lifetime_s]
        matched_tracks, matched_clusters = set(), set()
        if tracks and len(centers):
            predicted = np.array([track.position(stamp) for track in tracks])
            delta = predicted[:, None] - centers
            distances = np.sum(delta * delta, axis=2)
            rows, cols = np.where(distances <= self.config.association_m**2)
            for k in np.argsort(distances[rows, cols]):
                i, j = rows[k], cols[k]
                if i not in matched_tracks and j not in matched_clusters:
                    tracks[i].update(centers[j], radii[j], stamp, scan, self.config)
                    matched_tracks.add(i)
                    matched_clusters.add(j)
        self.tracks = [track for i, track in enumerate(tracks) if i in matched_tracks or track.moving]
        for j, (center, radius) in enumerate(zip(centers, radii)):
            if len(self.tracks) == self.config.max_tracks:
                break
            if j not in matched_clusters:
                track = _Track(np.array([center, [0., 0.]]), radius, stamp)
                track.samples.append((stamp, center, scan))
                self.tracks.append(track)
        return True

    def confirm(self, points, stamp):
        """Associate camera/LiDAR positions only with fresh, nearby LiDAR tracks."""
        for point in points:
            candidates = [(math.dist(point, t.position(stamp)), i) for i, t in enumerate(self.tracks)
                          if abs(stamp - t.stamp) < self.config.track_lifetime_s]
            distance, index = min(candidates, default=(math.inf, -1))
            if distance <= self.config.association_m:
                track = self.tracks[index]
                track.confirmed_at = max(track.confirmed_at, stamp)

    def predictions(self, stamp):
        c = self.config
        return [Prediction(t.position(stamp), t.state[1], t.radius,
                           c.track_lifetime_s - (stamp - t.stamp),
                           0 <= stamp - t.confirmed_at <= c.vision_lifetime_s)
                for t in self.tracks if t.moving and 0 <= stamp - t.stamp < c.track_lifetime_s]
