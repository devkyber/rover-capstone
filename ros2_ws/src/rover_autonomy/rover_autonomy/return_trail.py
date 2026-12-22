"""Bounded, session-local map hints. Nav2 plans every leg on the live map."""
from collections import deque
import math

import numpy as np


class HomeProgress:
    """Observe the actual destination across Nav2 preemptions, per HOME request."""

    def __init__(self):
        self.history = deque(maxlen=32)
        self.check_after = -math.inf
        self.attempts = deque(maxlen=6)

    def observe(self, now, pose, home):
        xy = tuple(pose[:2])
        if self.history:
            stamp, prev, _ = self.history[-1]
            if not 0 <= now-stamp <= 2. or math.dist(prev, xy) > .6:
                self.history.clear()
        self.history.append((now, xy, math.dist(xy, home[:2])))
        while len(self.history) > 1 and now-self.history[1][0] >= 6.:
            self.history.popleft()

    def stalled(self, now):
        if not self.history or now < self.check_after:
            return False
        start, prev, before = self.history[0]
        _, xy, remaining = self.history[-1]
        # A moving bend can temporarily increase range. Do not cut across it.
        if (now-start < 6. or before-remaining >= .16 or math.dist(prev, xy) > .32
                or any(math.dist(p, xy) > .10 for t, p, _ in self.history if now-t <= 1.5)):
            return False
        return not any(now-t < 18. and math.dist(p, xy) < .45 for t, p in self.attempts)

    def candidate(self, now, trail, pose, home, grid, res, origin, clearance, failed):
        """Rank nearby outbound samples. A hint needs a free approach on today's map."""
        self.check_after = now + 1.
        if not 0. < res <= .15 or not trail or not all(map(math.isfinite, (*pose, *home, *origin))):
            return None
        p = np.array(pose[:2])
        h, w = grid.shape
        cx, cy = np.floor((p-origin)/res).astype(int)
        if not (0 <= cx < w and 0 <= cy < h):
            return None
        r = math.ceil((1.6+clearance+.25)/res)
        left, bottom = max(0, cx-r), max(0, cy-r)
        y, x = np.nonzero(grid[bottom:cy+r+1, left:cx+r+1] >= 65)
        rel = (np.column_stack((x+left, y+bottom))+.5)*res+origin-p
        required = np.minimum(np.linalg.norm(rel, axis=1), clearance)
        remaining = math.dist(p, home[:2])
        best = None
        for xy in reversed(trail):
            length = math.dist(p, xy)
            gain = remaining-math.dist(xy, home[:2])
            if not .55 <= length <= 1.6 or gain < .35 or remaining-gain < .45:
                continue
            if any(math.dist(xy, old) < .35 for old in failed):
                continue
            dx, dy = (xy-p)/length
            x, y = np.floor((np.linspace(p, xy, math.ceil(2*length/res)+1)-origin)/res).astype(int).T
            if x.min() < 0 or y.min() < 0 or x.max() >= w or y.max() >= h:
                continue
            values = grid[y, x]
            if np.any((values < 0) | (values > 25)):
                continue
            along, side = rel @ (dx, dy), rel @ (-dy, dx)
            gaps = np.hypot(side, along-np.clip(along, 0., length))
            end = np.hypot(side, along-length).min(initial=clearance+.25)
            if end < clearance+res/math.sqrt(2) or np.any(gaps < required-1.e-9):
                continue
            yaw = math.atan2(dy, dx)
            score = gain + end - .12*abs(math.remainder(yaw-pose[2], math.tau))
            if best is None or score > best[0]:
                best = score, (*xy, yaw)
        return best[1] if best else None


class ReturnTrail:
    def __init__(self):
        self.points = deque(maxlen=512)
        self.last = None

    def observe(self, pose, now):
        xy = tuple(pose[:2])
        if not all(map(math.isfinite, xy)):
            self.points.clear()
            self.last = None
            return
        if self.last is not None:
            prev, stamp = self.last
            if not 0 <= now - stamp <= 2.0 or math.dist(prev, xy) > 0.6:
                self.points.clear()
        self.last = (xy, now)
        if not self.points or math.dist(self.points[-1], xy) >= 0.30:
            self.points.append(xy)

    def intermediate(self, pose, home, grid, resolution, origin):
        """One nearby earlier free cell with measurable progress toward home.

        A historical pose is not clearance evidence. No direct wheel commands,
        driving backwards, map replacement or persistent odometry replay.
        """
        if home is None or not resolution > 0 or not all(map(math.isfinite, (*pose, *home, *origin))):
            return None
        remaining = math.dist(pose[:2], home[:2])
        for xy in reversed(self.points):
            if not 0.75 <= math.dist(pose[:2], xy) <= 2.5:
                continue
            if not 0.5 <= math.dist(xy, home[:2]) <= remaining - 0.4:
                continue
            x, y = (math.floor((v - o) / resolution) for v, o in zip(xy, origin))
            if 0 <= y < grid.shape[0] and 0 <= x < grid.shape[1] and 0 <= grid[y, x] <= 25:
                return xy
        return None
