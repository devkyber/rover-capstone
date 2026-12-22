"""Predict compact D455 returns in odom without modifying static occupancy."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse.csgraph import connected_components

from .mapping import RES, rotate, Track


def centers(xy):
    # The depth producer has already removed the fitted floor and own tyres.
    # Separate adjacent leg-sized clusters from walls and single noisy voxels.
    if len(xy) < 2:
        return np.empty((0, 2))
    tree = cKDTree(xy)
    graph = tree.sparse_distance_matrix(tree, .105, output_type="coo_matrix")
    n, labels = connected_components(graph, directed=False)
    count = np.bincount(labels, minlength=n)
    candidates = []
    for i in np.flatnonzero((count >= 2) & (count <= 48)):
        points = xy[labels == i]
        if np.linalg.norm(np.ptp(points, axis=0)) <= .36:
            candidates.append(points.mean(axis=0))
    return np.asarray(candidates).reshape(-1, 2)


@dataclass
class Motion:
    stamp: float = -float("inf")
    frames: tuple = ()
    tracks: tuple = ()

    def update(self, stamp, points):
        if stamp <= self.stamp or not np.isfinite(points).all():
            return
        self.stamp = stamp
        current = centers(points)
        # Two skipped 10 Hz captures can put three valid observations
        # 0.44 s apart. Bound each interval separately below. Never extend
        # the lifetime of a reported track to fill missing observations.
        self.frames = tuple(f for f in self.frames if stamp - f[0] <= .50)
        self.frames = (*self.frames[-2:], (stamp, current))
        found = []
        if len(self.frames) == 3 and all(len(p) for _, p in self.frames):
            (t0, p0), (t1, p1), (t2, p2) = self.frames
            if min(t1-t0, t2-t1) >= .04 and max(t1-t0, t2-t1) <= .25:
                # Match each exposure once. Require a coherent displacement
                # twice, so stationary furniture cannot be paired at will.
                d, indices = cKDTree(p1).query(p2, distance_upper_bound=.30)
                used, taken = set(), set()
                first = cKDTree(p0)
                for i in d.argsort():
                    j = indices[i]
                    if not .025 < d[i] < .30 or j in used:
                        continue
                    v = (p2[i]-p1[j])/(t2-t1)
                    error, k = first.query(p1[j]-v*(t1-t0))
                    if error > .075 or k in taken:
                        continue
                    u = (p1[j]-p0[k])/(t1-t0)
                    speed = (p2[i]-p0[k])/(t2-t0)
                    if u @ v > .03 and .25 < np.linalg.norm(speed) <= 2.4:
                        found.append(Track(p2[i], speed, stamp, observations=3))
                        used.add(j)
                        taken.add(k)
        for old in self.tracks:
            if stamp-old.stamp < .25 and all(np.linalg.norm(t.xy-old.at(stamp)) > .22 for t in found):
                found.append(old)
        self.tracks = tuple(found[:24])

    def local(self, stamp, odom):
        for t in self.tracks:
            if -.15 <= stamp-t.stamp <= .25:
                yield (rotate(t.at(stamp)-odom[:2], -odom[2]),
                       rotate(t.velocity, -odom[2]))


LIDAR_MOTION_AGE = .35


def anticipate(pose, moving, depth, now):
    """Short-lived local velocities. Never write predictions to occupancy."""
    tracks = list(depth)
    for t in moving:
        if now-t.stamp > LIDAR_MOTION_AGE:
            continue
        xy = rotate(t.at(now)-pose[:2], -pose[2])
        if np.linalg.norm(xy) < 3. and not any(np.linalg.norm(xy-a) < .23 for a, _ in tracks):
            tracks.append((xy, rotate(t.velocity, -pose[2])))
    return tracks


CROSSING_DISTANCE = .63
APPROACH_DISTANCE = .77
PREDICTION_HORIZON = 1.2


@dataclass
class WalkingLine:
    """Stage short of transverse traffic without leaving observed floor."""
    point: np.ndarray
    velocity: np.ndarray
    stamp: float
    pivot_exposed: bool = True
    estimate: Track | None = None

    def pace(self, xy, now):
        # Orthogonal distance to the observed line, independent of a
        # heading change. Distribute remaining room over the approach.
        v = self.velocity
        offset = self.point-xy
        t = -(offset @ v)/(v @ v)
        gap = np.linalg.norm(offset+t*v)
        return max(0., gap-APPROACH_DISTANCE)/max(1., t-(now-self.stamp))

    def projection(self, pose, now):
        estimate = self.estimate
        delta = (self.point if estimate is None else estimate.xy)-pose[:2]
        elapsed = now-(self.stamp if estimate is None else estimate.stamp)
        v = self.velocity if estimate is None else estimate.velocity
        t = -(delta @ v)/(v @ v)
        exit_time = t+APPROACH_DISTANCE/np.linalg.norm(v)
        # Stop projecting at the far side of the crossing. A distant
        # wall on the extension of this line cannot be a new approach.
        return rotate(delta+min(elapsed, exit_time)*v, -pose[2]), delta+t*v, elapsed > exit_time

    def observe(self, pose, now, point, velocity):
        # Keep the staging constraint independent of association. A noisy
        # first velocity must not decide the bearing several seconds later.
        world = pose[:2]+rotate(point, pose[2])
        measured = rotate(velocity, pose[2])
        prior = self.estimate or Track(self.point, self.velocity, self.stamp)
        dt = now-prior.stamp
        if dt <= 0 or measured @ measured < 1.e-6:
            return
        if measured @ prior.velocity <= 0.:
            self.estimate = Track(world, measured, now)
            return
        weight = dt/(dt+.2)
        centre = prior.at(now)
        self.estimate = Track(centre+weight*(world-centre),
                              prior.velocity+weight*(measured-prior.velocity), now)

    def crossing_visible(self, pose, crossing, scan, inverted):
        """A missing pedestrian can slow down or speed up in the blind area."""
        estimate = self.estimate
        if estimate is None:
            return True
        # Cover the section of the line inside the approach distance.
        # A single beam through the nominal future position cannot clear
        # an occlusion elsewhere in this section.
        radius2 = APPROACH_DISTANCE**2 - crossing @ crossing
        if radius2 <= 0:
            return True
        span = np.sqrt(radius2)
        axis = estimate.velocity/np.linalg.norm(estimate.velocity)
        steps = np.linspace(-span, span, 1+int(np.ceil(2*span/RES)))
        points = rotate(crossing+steps[:, None]*axis, -pose[2])
        return all(scan.sees_past(point, inverted) for point in points)

    def cleared(self, pose, now, tracks, scan, inverted):
        expected, crossing, exited = self.projection(pose, now)
        # Turning changes the wheel envelope even without translation.
        # Keep the current orientation near a pedestrian's line. A fresh
        # ray through the prediction permits the usual signed pivot checks.
        gap = np.linalg.norm(crossing)
        close = gap <= CROSSING_DISTANCE or (self.pivot_exposed and gap <= APPROACH_DISTANCE)
        for point, velocity in tracks:
            if np.linalg.norm(point-expected) < .28:
                self.observe(pose, now, point, velocity)
                self.pivot_exposed = close or np.linalg.norm(point) <= CROSSING_DISTANCE
                # A pedestrian can turn back before reaching our path.
                # Follow the reversal while they are still nearby instead
                # of extrapolating across the aisle in the old direction.
                if (np.linalg.norm(point) <= APPROACH_DISTANCE
                        and rotate(velocity, pose[2]) @ self.velocity < 0):
                    self.point = pose[:2]+rotate(point, pose[2])
                    self.velocity = rotate(velocity, pose[2])
                    self.stamp = now
                return np.linalg.norm(point) > APPROACH_DISTANCE and point @ velocity > 0
        visible = self.crossing_visible(pose, crossing, scan, inverted)
        self.pivot_exposed = close and (not visible or not scan.sees_past(expected, inverted))
        # An occluded approach has not passed. After the expected exit
        # require current sight through the last point and crossing.
        last = self.point if self.estimate is None else self.estimate.xy
        return (exited and visible and scan.sees_past(rotate(last-pose[:2], -pose[2]), inverted)
                and scan.sees_past(rotate(crossing, -pose[2]), inverted))


def closing_track(track, pose, scan, inverted):
    """Fit a short approach before the smoothed velocity has converged.

    A person walking nearly along a ray can still hide the former return.
    Only use this extra evidence for an incoming track, never as proof
    that a pedestrian has left. Require coherent motion and a decrease
    in the measured ranges at the original bearing.
    """
    if len(track.history) < 3:
        return None
    latest = track.xy-pose[:2]
    for i in range(len(track.history)-3, -1, -1):
        stamp, start = track.history[i]
        dt = track.stamp-stamp
        if dt > .65:
            break
        if dt < .2 or np.linalg.norm(start-pose[:2])-np.linalg.norm(latest) < .20:
            continue
        window = scan.range_window(rotate(start-pose[:2], -pose[2]), inverted)
        if window is None:
            continue
        distance, ranges = window
        delta = track.xy-start
        if (ranges.max() > distance-.20 or ranges.min() < distance-np.linalg.norm(delta)-.20
                or np.linalg.norm(delta) > 1.8*dt):
            continue
        velocity = delta/dt
        if velocity @ track.velocity <= 0 or latest @ velocity >= 0:
            continue
        if all(np.linalg.norm(point-start-(t-stamp)*velocity) < .04
               for t, point in track.history[i+1:]):
            # Grazing a wall can move a whole segment's estimated centre
            # toward the scanner. A steep range discontinuity at the
            # new bearing cannot corroborate a compact advancing surface.
            current = scan.range_window(rotate(latest, -pose[2]), inverted)
            if current is None or np.ptp(current[1]) > RES:
                return None
            return velocity
    return None


def line_tracks(pose, now, depth, moving, scan, inverted):
    """A changing slice of a fixed wall can have an apparent velocity.

    Require a current LiDAR track and evidence at a previous bearing:
    either a verified approach or sight through a vacated position.
    The ordinary near-field forecast still receives every track.
    """
    yield from depth
    for track in moving:
        if track.stamp != now or track.observations < 4:
            continue
        local = rotate(track.xy-pose[:2], -pose[2])
        # A smoothed laser velocity can still point the old way just
        # after a reversal. Do not create a second, opposing pedestrian
        # at the same measured depth position.
        if any(np.linalg.norm(local-point) < 2*RES for point, _ in depth):
            continue
        closing = closing_track(track, pose, scan, inverted)
        if closing is not None:
            yield local, rotate(closing, -pose[2])
        for stamp, point in reversed(track.history):
            dt = now-stamp
            if dt > 1.2:
                break
            if (np.linalg.norm(track.xy-point) > .20 and np.linalg.norm(track.at(stamp)-point) < .12
                    and scan.sees_past(rotate(point-pose[:2], -pose[2]), inverted)):
                yield local, rotate(track.velocity, -pose[2])
                break


def walking_line(previous, pose, now, tracks, scan, inverted, speed):
    """Follow measured crossing traffic and limit only the approach."""
    if previous is not None and previous.cleared(pose, now, tracks, scan, inverted):
        previous = None
    for point, velocity in tracks:
        x, y = point
        u, w = velocity
        if (not np.isfinite((point, velocity)).all() or abs(w) < .23 or abs(u) > .5*abs(w)
                or x <= 0 or abs(y) > 2.1 or y*w >= 0 or point @ velocity >= 0):
            continue
        t = -(point @ velocity)/(velocity @ velocity)
        if t > 4. or not 0 < x+t*u <= APPROACH_DISTANCE+speed*t:
            continue
        candidate = WalkingLine(pose[:2]+rotate(point, pose[2]), rotate(velocity, pose[2]), now,
                                np.linalg.norm(point+t*velocity) <= CROSSING_DISTANCE)
        if (previous is None or candidate.pace(pose[:2], now) < previous.pace(pose[:2], now)
                or (candidate.pivot_exposed and not previous.pivot_exposed)):
            if previous is not None:
                candidate.estimate = previous.estimate
            previous = candidate
    return previous


def crossing_lines(previous, pose, now, tracks, scan, inverted, speed):
    """Associate each departure with only one approaching pedestrian."""
    groups = []
    for point, velocity in tracks:
        if not np.isfinite((point, velocity)).all():
            continue
        # A depth and a laser estimate can represent the same person.
        # Opposing motions at the same position remain distinct.
        for group in groups:
            origin, direction = group[0]
            if direction @ velocity > 0 and np.linalg.norm(point-origin) < .23:
                group.append((point, velocity))
                break
        else:
            groups.append([(point, velocity)])
    pairs = []
    for i, line in enumerate(previous):
        expected, crossing, _ = line.projection(pose, now)
        estimate = line.estimate
        prior = line.velocity if estimate is None else estimate.velocity
        for j, group in enumerate(groups):
            point, velocity = group[0]
            distance = np.linalg.norm(expected-point)
            if distance < .28:
                reversing = rotate(velocity, pose[2]) @ prior < 0
                # A second walker leaving in the opposite direction
                # cannot release a hidden approach. Reversals need a
                # continuous, nearby observation.
                if reversing:
                    stamp = line.stamp if estimate is None else estimate.stamp
                    if np.linalg.norm(point) > APPROACH_DISTANCE or now-stamp > LIDAR_MOTION_AGE:
                        continue
                    # A real reversal can lag the prediction along its
                    # path. A large sideways shift or overshoot is a
                    # different observation, even within the usual gate.
                    error = rotate(point-expected, pose[2])
                    lag = min(0., error @ prior)/(prior @ prior)
                    if np.linalg.norm(error-lag*prior) > 2*RES:
                        continue
                if (estimate is not None and now-estimate.stamp > LIDAR_MOTION_AGE
                        and np.linalg.norm(point) > APPROACH_DISTANCE
                        and not line.crossing_visible(pose, crossing, scan, inverted)):
                    continue
                pairs.append((reversing, distance, i, j))
    matches = {}
    for _, _, i, j in sorted(pairs):
        if i not in matches and groups[j]:
            matches[i], groups[j] = groups[j], []
    updates = [(line, matches.get(i, ())) for i, line in enumerate(previous)]
    updates.extend((None, group) for group in groups if group)
    lines = [walking_line(line, pose, now, group, scan, inverted, speed)
             for line, group in updates]
    return sorted((line for line in lines if line is not None),
                  key=lambda line: (line.pace(pose[:2], now), not line.pivot_exposed))


def entry_risk(tracks):
    """Do not start inside a crossing or while a track is closing on the rover."""
    for xy, velocity in tracks:
        # A departing track outside the crossing distance may clear the
        # start. A stopped or tangential track is not evidence of departure.
        radial = float(xy @ velocity)
        if radial > 0.:
            if np.linalg.norm(xy) <= CROSSING_DISTANCE:
                return True
            continue
        t = min(PREDICTION_HORIZON, -radial / max(1.e-9, velocity @ velocity))
        if np.linalg.norm(xy + velocity*t) <= APPROACH_DISTANCE:
            return True
    return False


def approach_scale(command, tracks):
    """Ease off early as relative time to a close encounter falls.

    Inspired by Karamouzas et al. (2014), doi:10.1103/PhysRevLett.113.238701.
    The thresholds and continuous ramp are local to this rover.
    """
    scale = 1.
    for xy, velocity in tracks:
        relative = velocity - (command.x, command.y)
        closing = -xy @ relative
        if closing <= 0 or xy @ (command.x, command.y) <= 0:
            continue
        speed2 = max(1.e-6, relative @ relative)
        disc = closing**2 - speed2*(xy @ xy - APPROACH_DISTANCE**2)
        if disc <= 0:
            continue
        ttc = (closing - np.sqrt(disc))/speed2
        scale = min(scale, float(np.clip((ttc-.25)/1.85, 0., 1.)))
    return scale


def crossing_risk(command, tracks):
    """Check relative approach including crab and reverse, never create motion."""
    if not tracks or not (command.x or command.y or command.w):
        return False
    for xy, velocity in tracks:
        relative = velocity - (command.x, command.y)
        approach = -xy @ relative
        if approach <= 0:
            continue
        closest = min(PREDICTION_HORIZON, approach / max(1.e-6, relative @ relative))
        if np.linalg.norm(xy + closest*relative) < CROSSING_DISTANCE:
            return True
    return False
