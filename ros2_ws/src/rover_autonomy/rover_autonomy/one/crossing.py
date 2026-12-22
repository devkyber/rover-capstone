"""Open-space sidesteps in a fixed local frame, with no walker IDs or schedules."""
from dataclasses import dataclass
from math import hypot, pi

import numpy as np

from .drive import Twist
from .mapping import RES, cell, rotate


def open_strip(grid, start, yaw, offsets, pad=8, min_seen=.65):
    """Check the full corridor including the retreat and the far exit."""
    if grid is None:
        return np.zeros(len(offsets), bool)
    i, j = cell(start + rotate(offsets, yaw)).T
    margin = np.arange(-pad, pad+1)
    ix, iy = i[:, None, None]+margin[:, None], j[:, None, None]+margin
    if min(ix.min(), iy.min()) < 0 or max(ix.max(), iy.max()) >= len(grid.low):
        return np.zeros(len(offsets), bool)
    area = grid.evidence[ix, iy]
    clear = ~((area > 2) | grid.low[ix, iy] | grid.drops[ix, iy]).any(axis=(1, 2))
    return clear & ((area < 0).mean(axis=(1, 2)) > min_seen)


def look_angle(hits):
    """Find a heading exposing both diagonal scan shadows in open space."""
    if len(hits) < 60 or np.min(np.linalg.norm(hits, axis=1)) < 1.45:
        return 0.
    angles = np.arctan2(hits[:, 1], hits[:, 0])
    # Use occupied angular bins: isolated stray returns do not fill a gap.
    counts, edges = np.histogram(angles, bins=36, range=(-pi/2, pi/2))
    width = edges[1] - edges[0]
    gaps = []
    for side in (counts[18:], counts[:18][::-1]):
        seen = np.flatnonzero(side >= 2)
        if len(seen) < 2 or seen[0] > 1 or seen[-1] < 16:
            return 0.
        gaps.append((np.diff(seen).max()-1)*width)
    return min(.60, max(gaps)) if min(gaps) >= .35 else 0.


@dataclass
class Look:
    origin: float
    angle: float
    start: float
    returning: bool = False
    sighting: tuple | None = None
    extent: float = 0.

    def observe(self, pose, moving, now):
        # Measurements made while looking sideways may be occluded again
        # before the chassis returns to its approach heading.
        if len(moving) != 1:
            return
        track = moving[0]
        u, v = rotate(track.velocity, -self.origin)
        x, y = rotate(track.xy-pose[:2], -self.origin)
        # A transverse cluster emerging from a tyre shadow may already be
        # closer than the front edge. Start a checked retreat while the
        # velocity estimate converges. Release still needs a return pass.
        minimum = .16 if x < .45 else .25
        if (track.stamp == now and track.observations >= 4 and abs(u) < .12
                and minimum < abs(v) < .85 and .10 < x < 1.55 and y*v < 0):
            if self.sighting is None or now-self.sighting[2] > 1.5:
                self.sighting = (track.xy.copy(), v, now)
                # The first reliable velocity comes later than the first
                # visible arc. Use only this track's recent, collinear
                # observations, never an assumed turnaround or schedule.
                self.extent = 0.
                for t, point in reversed(track.history):
                    dx, dy = rotate(point-track.xy, -self.origin)
                    if (not 0 < now-t <= 1.6 or abs(dx) > .24 or dy*v > 0
                            or abs(dy + v*(now-t)) > .20):
                        break
                    self.extent = max(self.extent, abs(dy))

    def passage(self, pose, grid, now, speed):
        if self.sighting is None:
            return None
        point, velocity, stamp = self.sighting
        x, y = rotate(point-pose[:2], -self.origin)
        if now-stamp > 3. or x < .10 or abs(y) < .5:
            return None
        sign = np.sign(velocity)
        # Keep moving parallel to the detected path on the near side.
        # Reserve space for turning and require observed free ground.
        steps = np.arange(0., 2.4+RES/2, RES)
        path = np.column_stack((np.zeros_like(steps), sign*steps))
        clear = open_strip(grid, pose[:2], self.origin, path, pad=9)
        reach = (np.count_nonzero(np.logical_and.accumulate(clear))-1)*RES
        if reach < 1.1:
            return None
        return Crossing(np.array([*pose[:2],self.origin]),x,sign*reach,now,speed,
                        observed_end=y-sign*self.extent, walk_speed=abs(velocity))

    def command(self, yaw, now):
        if now-self.start > 5.:
            return None
        target = self.origin if self.returning else self.origin+self.angle
        error = (target-yaw+pi) % (2*pi)-pi
        if abs(error) < .06:
            if self.returning:
                return None
            self.returning = True
        return Twist(w=float(np.clip(error*3, -.54, .54)))


@dataclass
class Crossing:
    origin: np.ndarray
    line: float
    lane: float
    start: float
    max_speed: float
    released: bool = False
    released_at: float = 0.
    aligned: bool = False
    observed_end: float | None = None
    walk_speed: float = 0.
    passed_at: float | None = None
    return_at: float = 0.
    aborted: bool = False

    @classmethod
    def near_pass(cls, pose, goal, moving, now, max_speed):
        # For a track first exposed close to the crossing there is no room
        # for the long sidestep. Keep the approach line and use the same
        # receding-track release and live guard as the longer manoeuvre.
        dx, dy = rotate(np.asarray(goal[:2])-pose[:2], -pose[2])
        for track in moving:
            if track.stamp != now or track.observations < 4:
                continue
            x, y = rotate(track.xy-pose[:2], -pose[2])
            u, w = rotate(track.velocity, -pose[2])
            if not (.76 < x < 1.27 and abs(y) < 2.1 and dx > x+1.25 and abs(dy) < .33
                    and abs(u) < .15 and abs(w) > .23):
                continue
            if any(np.linalg.norm(other.xy-track.xy) > .5 for other in moving):
                continue
            return cls(pose.copy(), x, -np.sign(w), now, max_speed, aligned=True)
        return None

    @classmethod
    def propose(cls, grid, pose, goal, moving, now, max_speed):
        if len(moving) != 1 or goal is None:
            return None
        track = moving[0]
        x, _ = rotate(track.xy-pose[:2], -pose[2])
        u, w = rotate(track.velocity, -pose[2])
        dx, dy = rotate(np.array(goal[:2])-pose[:2], -pose[2])
        if .10 < x < 1.55 and dx > x+1.2 and abs(dy) < .32:
            scope = Look(pose[2], 0., now)
            scope.observe(pose, moving, now)
            return scope.passage(pose, grid, now, max_speed)
        if grid.low.any():
            return None
        # Only use this manoeuvre on long straight approaches. Leave enough
        # space on both sides of the estimated walking line for staging.
        if (now != track.stamp or track.observations < 6 or abs(w) < .3 or abs(u) > .1*abs(w)
                or abs(dy) > .12 or not 1.55 < abs(x) < 2.6 or dx*np.sign(x)-abs(x) < 1.55):
            return None
        # Cross toward the trailing side to gain time before a possible reversal.
        lane = -np.sign(w)*1.38
        exit_x = x + np.sign(x)*1.23
        waypoints = [[0., 0.], [0., lane], [exit_x, lane], [exit_x, 0.]]
        path = np.concatenate([np.linspace(a, b, 72) for a, b in zip(waypoints, waypoints[1:])])
        ix, iy = cell(pose[:2]+rotate(path, pose[2])).T
        margin = np.arange(-8, 9)
        i = ix[:, None, None]+margin[:, None]
        j = iy[:, None, None]+margin
        if min(i.min(), j.min()) < 0 or max(i.max(), j.max()) >= len(grid.low):
            return None
        evidence = grid.evidence[i, j]
        if np.any(evidence > 2) or np.mean(evidence < 0) < .95:
            return None
        return cls(pose.copy(), x, lane, now, max_speed)

    def slide(self, yaw, speed):
        # Residual turn after steering alignment and a persistent crab bias
        # displaced the rover into the walking line. Correct in the original
        # observation frame, with a proportional bound as translation ends.
        error = (self.origin[2]-yaw+pi) % (2*pi)-pi
        bound = .48*abs(speed)
        return Twist(y=speed, w=float(np.clip(1.4*error, -bound, bound)))

    def command(self, pose, goal, moving, now, last, delivery_ready=True, grid=None):
        """Return None to rejoin the planner. All twists still need the footprint check."""
        yaw = self.origin[2]
        # A long wait must not consume the time needed to clear the path.
        sign = np.sign(self.line)
        dx, dy = rotate(pose[:2]-self.origin[:2], -yaw)
        gap = (self.line-dx)*sign
        elapsed = now - (self.released_at if self.released else self.start)
        if (self.aborted or elapsed > (32 if self.released else 45)
                or abs((pose[2]-yaw+pi) % (2*pi)-pi) > .15):
            if self.released and gap < -1.08 and not self.aborted:
                return None  # already on the far side, clear of the observed path
            # Do not rejoin ordinary pursuit across a known walking line.
            self.aborted = True
            return Twist()
        # The drive may have expired while we were still on the near side.
        # Reacquire a receding track before entering. Never impose a wait
        # in the lane itself (0.80 m leaves ~0.32 m beyond body + walker).
        if self.released and not delivery_ready and gap >= .80:
            self.released = False
            self.start = now
        for track in moving:
            x, y = rotate(track.at(now)-pose[:2], -yaw)
            if abs(x*sign-gap) > .3 and hypot(x, y) < 1.45 and track.moving_until >= now:
                return Twist()

        # On the far side, crab back to the original alignment before finishing.
        if gap < -1.08:
            if abs(dy) < .016 or (abs(last.x) > .01 and gap < -1.20):
                dest = rotate(np.array(goal[:2])-pose[:2], -pose[2])
                if sign*dest[0] > .04 and abs(dest[1]) < .05:
                    return Twist(sign*min(self.max_speed, dest[0]*sign))
                return None
            return self.slide(pose[2], float(np.clip(-3.*dy, -self.max_speed, self.max_speed)))
        if self.observed_end is not None and not self.released:
            # Release behind an observed return pass, with enough time to
            # clear the strip before the track could come back from the
            # furthest observed point. Retained depth must also be clear.
            side = np.sign(self.lane)
            if gap < .90:
                # A late track can put the stopping point inside the walking
                # path. Back away only along an observed, unoccupied strip.
                back = np.column_stack((np.linspace(0.,gap-.98,20),np.zeros(20)))
                if open_strip(grid, pose[:2], yaw, back, min_seen=.85).all():
                    return Twist(-self.max_speed)
                return Twist()
            for track in moving:
                x, y = rotate(track.xy-self.origin[:2], -yaw)
                u, w = rotate(track.velocity, -yaw)
                if (track.stamp != now or track.observations < 4 or abs(x-self.line) > .19
                        or abs(u) > .14 or abs(w) < .22):
                    continue
                self.walk_speed = .8*self.walk_speed+.2*abs(w)
                if side*w < 0 and side*(dy-y) > .32:
                    self.passed_at = now
                    self.return_at = now+(abs(y-self.observed_end)+abs(dy-self.observed_end))/self.walk_speed
                elif side*w > 0:
                    self.passed_at = None
            if self.passed_at is not None and now-self.passed_at < 4. and delivery_ready:
                remaining = self.return_at-now
                if remaining > (gap+.85)/self.max_speed + 1. and grid is not None:
                    samples = np.column_stack((np.linspace(0.,gap+1.08,48),np.zeros(48)))
                    if open_strip(grid, pose[:2], yaw, samples).all():
                        self.released, self.released_at = True, now
            if not self.released:
                return self.slide(pose[2], float(np.clip(2.*(self.lane-dy),-self.max_speed,self.max_speed)))
            self.aligned = True
        if not self.aligned and gap > 1.3 and abs(dy-self.lane) > .035:
            return self.slide(pose[2], float(np.clip(3.*(self.lane-dy), -self.max_speed, self.max_speed)))

        # Approach the staging line without creeping through it. Require a
        # fresh track moving away on the selected side to begin the traverse.
        if not self.released:
            for track in moving:
                x, y = rotate(track.xy-pose[:2], -yaw)
                _, w = rotate(track.velocity, -yaw)
                if (track.stamp == now and abs(x*sign-gap) < .15 and w*self.lane < -.26
                        and 0 < -y*np.sign(self.lane) < .55 and gap < 1.16):
                    # Don't assume full traverse speed through repeated
                    # watchdog gaps. Wait outside the lane for another pass.
                    if not delivery_ready:
                        self.start = now
                        return Twist()
                    self.released = True
                    self.released_at = now
            if not self.released:
                return Twist(sign*min(self.max_speed, max(0., 2*(gap-1.035))))
        return Twist(sign*self.max_speed)
