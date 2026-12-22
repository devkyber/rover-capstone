"""Estimate the interval between passes on a straight walking path."""
from dataclasses import dataclass
from math import pi

import numpy as np

from .drive import Twist
from .mapping import cell, metric, rotate


@dataclass
class Lane:
    axis: int
    line: float
    lo: float
    hi: float
    speed: float
    stamp: float

    def observe(self, track, now):
        a, b = self.axis, 1-self.axis
        if abs(track.xy[b]-self.line) > .14 or not self.lo-.85 < track.xy[a] < self.hi+.85:
            return
        self.lo = min(self.lo, track.xy[a])
        self.hi = max(self.hi, track.xy[a])
        self.stamp = now

    def window(self, now, tracks, at, direction):
        """Seconds to the next outbound pass and its estimated return."""
        a, b = self.axis, 1-self.axis
        samples = [t.xy[a] for t in tracks if t.stamp == now
                   and abs(t.xy[b]-self.line) < .14 and t.observations >= 3
                   and direction*t.velocity[a] > .55*self.speed
                   and abs(t.velocity[b]) < .12]
        if not samples or max(samples)-min(samples) > .4:
            return None
        # A scan can split a moving object into two legs.
        end = self.hi if direction > 0 else self.lo
        first = direction*(at-np.mean(samples))/self.speed
        return first, first + 2*direction*(end-at)/self.speed

    def approaching_end(self, pose, velocity, moving):
        """Allow for a walker turning back at the end of a corridor."""
        if self.hi-self.lo < 2.:
            return False
        a, b = self.axis, 1-self.axis
        for t in moving:
            if abs(t.xy[b]-self.line) > .13 or abs(t.velocity[a]) < .23:
                continue
            end = self.hi if t.velocity[a] > 0 else self.lo
            d = pose[:2].copy()
            d[a] -= end
            d[b] -= self.line
            distance = np.linalg.norm(d)
            closing = -d @ velocity
            if d[a]*t.velocity[a] <= 0 or distance >= 1.18 or closing <= 0:
                continue
            remaining = abs(t.xy[a]-end)
            if remaining < 2.15:
                return True
            # Reserve space for a reversal on a direct approach. A rover
            # already skirting the endpoint should finish clearing it.
            if (self.hi-self.lo > 2.9 and distance < 1.
                    and closing > .35*distance*np.linalg.norm(velocity)
                    and remaining < 7.*abs(t.velocity[a])):
                return True
        return False


def learn(lanes, t, now, delta, elapsed):
    """Limit inference to sustained motion parallel to a map axis."""
    a = int(abs(delta[1]) > abs(delta[0]))
    b = 1-a
    speed = abs(delta[a])/elapsed
    if not .24 < speed < .9 or abs(delta[b]) > .07 or abs(t.velocity[b]) > .075:
        return
    line = t.xy[b] - .5*delta[b]
    lane = next((p for p in lanes if p.axis == a and abs(p.line-line) < .13
                 and p.lo-1. < t.xy[a] < p.hi+1.), None)
    if lane is None:
        lane = Lane(a, line, t.xy[a], t.xy[a], speed, now)
        lanes.append(lane)
    lane.line += .05*(line-lane.line)
    lane.speed += .08*(speed-lane.speed)
    lane.lo = min(lane.lo, t.xy[a]-delta[a], t.xy[a])
    lane.hi = max(lane.hi, t.xy[a]-delta[a], t.xy[a])
    lane.stamp = now


@dataclass
class Passage:
    lane: Lane
    side: float
    at: float
    direction: int
    start: float
    max_speed: float
    released: bool = False
    aligned: bool = False
    low: bool = False
    dock: np.ndarray | None = None
    staging: bool = False
    established: bool = False
    approach: tuple[float, float] | None = None

    @classmethod
    def propose(cls, lanes, pose, route, now, grid, goal, exploring, max_speed):
        for lane in lanes:
            a, b = lane.axis, 1-lane.axis
            offset = pose[b]-lane.line
            if now-lane.stamp > 6 or abs(offset) > 2.55:
                continue
            low = grid.low.any()
            if not low and (lane.hi-lane.lo < 2.9 or abs(offset) > 1.52):
                continue
            if low and lane.hi-lane.lo < .85:
                continue
            side = np.sign(offset)
            across = (route[:, b]-lane.line)*side
            if across.min() > -.55:
                continue
            at = route[np.argmax(across <= 0), a]
            # An approach along the walking line needs a new staging point
            # before turning across it. Aim through the far-side opening.
            flank = exploring and abs(offset) < .73 and across.min() < -.8
            if flank:
                if not (.60 < max(pose[a]-lane.hi, lane.lo-pose[a]) < 1.25):
                    continue
                at = route[np.argmax(across <= -.8), a]
            elif abs(offset) < .73 or abs(pose[a]-at) > 1.1:
                continue
            if not low and not lane.lo+.25 < at < lane.hi-.25:
                continue
            direction = 1 if lane.hi-at > at-lane.lo else -1
            candidate = cls(lane, side, at, direction, now, max_speed)
            if low:
                candidate.established = lane.hi-lane.lo > 2.9
                if not candidate.terrain(grid, pose):
                    continue
            else:
                candidate.staging = flank
                if exploring and abs(offset) > .73:
                    at = route[np.argmin(abs(across-.8)), a]
                candidate.at = at-.12*direction
                if exploring and not candidate.open_exit(grid, candidate.at):
                    # The near approach can run alongside the walking lane,
                    # beyond its endpoint or facing a wall beside the door.
                    if across.min() > -.8:
                        continue
                    exit_at = route[np.argmin(abs(across+.8)), a]
                    candidate.direction = 1 if lane.hi-exit_at > exit_at-lane.lo else -1
                    candidate.at = exit_at-.12*candidate.direction
                    if not candidate.open_exit(grid, candidate.at):
                        candidate.at = exit_at
                        if not candidate.open_exit(grid, candidate.at):
                            continue
                    candidate.staging = True
                if abs(candidate.at-pose[a]) < .35 and not exploring:
                    candidate.at = pose[a]-.145*direction
                if (goal is not None and len(goal) == 3 and -.88 < candidate.gap(goal) < -.76
                        and abs(goal[a]-at) < .32):
                    # Use the far side of the arrival tolerance, so the rover
                    # can wait for a return command clear of the walker.
                    candidate.dock = np.array(goal[:2], float)
                    candidate.dock[b] -= .094*side
                    candidate.at = goal[a]-.14*direction
            return candidate

    def open_exit(self, grid, at):
        """Check a straight strip from the observed lane to the far side."""
        if not self.lane.lo < at < self.lane.hi:
            return False
        path = np.empty((2, 2))
        path[:, self.lane.axis] = at
        path[:, 1-self.lane.axis] = self.lane.line, self.lane.line-self.side*1.04
        indices = cell(path)
        lo, hi = indices.min(axis=0)-6, indices.max(axis=0)+7
        if np.any(lo < 0) or np.any(hi > grid.evidence.shape):
            return False
        strip = tuple(map(slice, lo, hi))
        return not (grid.evidence[strip] >= 3).any() and not grid.low[strip].any()

    def terrain(self, grid, pose):
        # Look for a straight strip past the mapped low hazards. Reserve
        # 2.16 m toward the far end, then check the available time at release.
        lane = self.lane
        a, b = lane.axis, 1-lane.axis
        marks = metric(np.argwhere(grid.low))
        for direction, end in ((-1, lane.lo), (1, lane.hi)):
            at = end-direction*2.16
            near = marks[abs(marks[:, b]-lane.line) < 1.35, a]
            # A partial track can start mid-stride. For a route blocked by
            # a low object, stage parallel to its edge until both ends are seen.
            if direction == -1:
                central = near[abs(near-pose[a]) < .32]
                if len(central):
                    at = central.max()+.42
            behind = (at-near)*(-direction)
            limits = behind[(behind > .26) & (behind < .72)]
            if len(limits):
                at += direction*(limits.min()-.42)
            if abs(at-pose[a]) > 1.05:
                continue
            if direction == 1 and lane.hi-lane.lo < 2.9:
                continue
            if lane.hi-lane.lo > 2.9 and not lane.lo+.3 < at < lane.hi-.3:
                continue
            path = np.zeros((45, 2))
            path[:, a] = at
            path[:, b] = np.linspace(pose[b], lane.line-self.side*.93, len(path))
            ij = cell(path)
            i, j = ij.min(axis=0)-6
            u, v = ij.max(axis=0)+7
            if min(i, j) < 0 or max(u, v) > len(grid.low):
                continue
            if grid.low[i:u, j:v].any() or (grid.evidence[i:u, j:v] > 2).any():
                continue
            self.at, self.direction, self.low = at, direction, True
            return True
        return False

    def gap(self, pose):
        return (pose[1-self.lane.axis]-self.lane.line)*self.side

    def pace(self, pose, tracks, now):
        if self.released:
            return self.max_speed
        speed = self.approach_speed(pose, tracks, now)
        if self.established and not self.released:
            # A brief loss of direction at a turnaround should not cause a
            # burst of speed. Braking and the timed crossing remain immediate.
            if self.approach is not None:
                previous, stamp = self.approach
                speed = min(speed, previous + .04*max(0., now-stamp))
            self.approach = speed, now
        return speed

    def approach_speed(self, pose, tracks, now):
        gap = self.gap(pose)
        window = self.lane.window(now, tracks, self.at, self.direction)
        room = max(0., gap-1.02)
        span = self.lane.hi-self.lane.lo
        # On low terrain give a slow walker one extra 5 Hz scan to clear.
        lag = .6 if self.low else .4
        lead = (.25 if self.lane.speed > .38 else -lag) + (gap-1.)/self.max_speed
        # Spread the approach over the next pass when the current one is
        # already out of reach. A reflected forecast can pace, never release.
        if self.established and span > 2.9:
            if window is None:
                reverse = self.lane.window(now, tracks, self.at, -self.direction)
                arrival = reverse[1] if reverse else None
            elif window[0] < lead-.45:
                arrival = window[0] + 2*span/self.lane.speed
            else:
                arrival = None
            if arrival is not None and arrival > 0:
                return min(self.max_speed, room/(arrival+.4))
        if self.low and gap > 1.60:
            return self.max_speed
        if window is not None:
            first, second = window
            # Slower walkers take longer to clear the front corners.
            # Wait for the passing instant to fall inside a narrow window.
            if (span > 2.9 and lead-.45 < first < lead
                    and second > (gap+.67)/self.max_speed):
                self.released = True
                return self.max_speed
            if first > 0:
                return min(self.max_speed, room/max(1., first))
        return min(.055, room*.5) if self.low else min(self.max_speed, room*.28)

    def command(self, pose, moving, now, nominal):
        a = self.lane.axis
        gap = self.gap(pose)
        error = self.at-pose[a]
        yaw = pi/2 if a == 0 else 0.
        delta = (yaw-pose[2]+pi/2) % pi-pi/2
        sign = -self.side*np.sign(rotate([1., 0.], pose[2])[1-a])
        if not self.released:
            if not self.staging and not self.low and abs(error) > .23:
                if gap >= 1.16:
                    return nominal
                local = rotate(np.eye(2)[a]*error, -pose[2])
                if abs(local[1]) < .255*abs(local[0]):
                    return Twist(float(np.sign(local[0])*self.max_speed))
                self.staging = True
            if abs(delta) > .04:
                return Twist(w=float(np.clip(1.6*delta, -.54, .54)))
            if self.staging and gap < 1.00 and abs(error) > .10:
                return Twist(-sign*self.max_speed, 0., delta)
            if not self.aligned and abs(error) > .022:
                lateral = rotate(np.eye(2)[a]*error, -pose[2])[1]
                return Twist(y=float(np.clip(2*lateral, -self.max_speed, self.max_speed)))
        self.staging = False
        self.aligned = True
        speed = self.pace(pose, moving, now)
        if self.dock is not None and self.released and gap < -.70:
            dist = gap-self.gap(self.dock)
            if dist <= .018:
                lateral = rotate(self.dock-pose[:2], -pose[2])[1]
                return Twist(y=float(np.clip(3*lateral, -self.max_speed, self.max_speed)))
            speed = min(self.max_speed, 3*dist)
        return Twist(sign*speed, 0., float(np.clip(delta, -.10, .10)) if speed else 0.)
