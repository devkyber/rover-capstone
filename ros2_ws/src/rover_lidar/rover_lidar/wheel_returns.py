"""Identify laser endpoints in a tyre using the encoder angle at each beam."""
from collections import deque
import math

import numpy as np


class WheelReturnFilter:
    def __init__(self, wheels, radius, echo_half_width, radius_margin, origin, mount_q, bins, offset):
        self.wheels = wheels  # (name, pivot x, pivot y, signed axle offset)
        self.radius = radius + radius_margin
        self.half_width = echo_half_width
        self.origin = np.asarray(origin, dtype=float)
        self.history = deque(maxlen=32)
        angles = np.arange(bins) * (2 * math.pi / bins)
        w, x, y, z = mount_q
        # Laser x/y axes in the chassis frame. The wheel model stays in this
        # frame when the vehicle flips.
        axes = np.array([[1 - 2*(y*y + z*z), 2*(x*y - w*z)],
                         [2*(x*y + w*z), 1 - 2*(x*x + z*z)],
                         [2*(x*z - w*y), 2*(y*z + w*x)]])
        self.rays = axes @ np.array([np.cos(angles), np.sin(angles)])
        # The scanner acquires clockwise. ScanAssembler bins counterclockwise.
        self.phase = np.mod(offset - angles, 2 * math.pi) / (2 * math.pi)
        self.max_range = (max(math.hypot(px, py) + abs(e) for _, px, py, e in wheels)
                          + math.hypot(self.radius, self.half_width) + np.linalg.norm(self.origin))

    def update(self, stamp, angles):
        if self.history and stamp < self.history[-1][0]:
            self.history.clear()
        if self.history and stamp == self.history[-1][0]:
            self.history.pop()
        if all(math.isfinite(angles.get(name, math.nan)) for name, *_ in self.wheels):
            self.history.append((stamp, [angles[w[0]] for w in self.wheels]))

    def mask(self, ranges, start, period):
        """Return indices of self hits. A beam without timely encoders is preserved."""
        r = np.asarray(ranges)
        ix = np.flatnonzero((r > 0) & (r <= self.max_range))
        if not self.history or not ix.size:
            return ix[:0]
        stamps, samples = zip(*self.history)
        stamps = np.asarray(stamps)
        sample_time = start + self.phase[ix] * period
        right = np.searchsorted(stamps, sample_time)
        before = stamps[np.maximum(0, right - 1)]
        after = stamps[np.minimum(len(stamps) - 1, right)]
        timely = np.minimum(abs(before - sample_time), abs(after - sample_time)) <= 0.045
        ix, sample_time = ix[timely], sample_time[timely]
        x, y, z = self.origin[:, None] + self.rays[:, ix] * r[ix]
        inside = np.zeros(len(ix), dtype=bool)
        for (_, px, py, offset), steering in zip(self.wheels, np.asarray(samples).T):
            a = np.interp(sample_time, stamps, steering)
            c, s = np.cos(a), np.sin(a)
            along = (x - px)*c + (y - py)*s
            across = -(x - px)*s + (y - py)*c - offset
            inside |= (along*along + z*z <= self.radius**2) & (abs(across) <= self.half_width)
        return ix[inside]
