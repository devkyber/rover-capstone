"""Identify laser endpoints in a tyre using the encoder angle at each beam."""
from collections import deque
import math

import numpy as np


FILTER_MODES = ("calibrated_echo", "cad_solid", "cad_echo", "off")


class WheelReturnFilter:
    def __init__(self, wheels, radius, echo_half_width, radius_margin, origin, mount_q, bins, offset,
                 *, tyre_outer_radius=0.0, tyre_half_width=0.0, mode="calibrated_echo"):
        if mode not in FILTER_MODES:
            raise ValueError(f"unknown tyre filter mode {mode!r}")
        self.mode = mode
        self.wheels = wheels  # (name, pivot x, pivot y, signed axle offset)
        self.radius = radius + radius_margin
        self.half_width = echo_half_width
        self.tyre_radius = tyre_outer_radius
        self.tyre_half_width = tyre_half_width
        self.origin = np.asarray(origin, dtype=float)
        self.history = deque(maxlen=32)
        self.edge_candidates = []
        angles = np.arange(bins) * (2 * math.pi / bins)
        w, x, y, z = mount_q
        # Laser x/y axes in the chassis frame. The wheel model stays in this
        # frame when the vehicle flips.
        self.axes = np.array([[1 - 2*(y*y + z*z), 2*(x*y - w*z)],
                         [2*(x*y + w*z), 1 - 2*(x*x + z*z)],
                         [2*(x*z - w*y), 2*(y*z + w*x)]])
        self.rays = self._directions(angles)
        self.bin_edges = (self._directions(angles - math.pi/bins), self._directions(angles + math.pi/bins))
        # The scanner acquires clockwise. ScanAssembler bins counterclockwise.
        self.phase = np.mod(offset - angles, 2 * math.pi) / (2 * math.pi)
        self.angular_offset = offset
        self.bin_deviation = 2*math.sin(math.pi/(2*bins))
        self.ambiguous_phase = np.minimum(self.phase, 1.0 - self.phase) <= 0.5/bins
        self.max_range = (max(math.hypot(px, py) + abs(e) for _, px, py, e in wheels)
                          + math.hypot(self.radius, self.half_width) + np.linalg.norm(self.origin))

    def _directions(self, bearings):
        return self.axes @ np.array([np.cos(bearings), np.sin(bearings)])

    def update_wheels(self, stamp, wheels):
        """Do not interpolate the outline through a faulted encoder sample."""
        self.update(stamp, {w.name: w.steer for w in wheels if w.hardware_error == 0})

    def update(self, stamp, angles):
        if not math.isfinite(stamp):
            return
        if self.history and stamp < self.history[-1][0]:
            self.history.clear()
        if self.history and stamp == self.history[-1][0]:
            self.history.pop()
        values = [angles.get(name, math.nan) for name, *_ in self.wheels]
        self.history.append((stamp, [v if math.isfinite(v) else math.nan for v in values]))

    def _calibrated_mask(self, r, start, period):
        """Only the calibrated band masks points. Edge candidates stay observable."""
        ix = np.flatnonzero((r > 0) & (r <= self.max_range))
        if not self.history or not ix.size:
            return ix[:0]
        stamps, samples = zip(*self.history)
        stamps = np.asarray(stamps)
        sample_time = start + self.phase[ix]*period
        right = np.searchsorted(stamps, sample_time)
        before = stamps[np.maximum(0, right-1)]
        after = stamps[np.minimum(len(stamps)-1, right)]
        timely = np.minimum(abs(before-sample_time), abs(after-sample_time)) <= 0.045
        left = np.maximum(0, right[timely]-1)
        right = np.minimum(len(stamps)-1, right[timely])
        ix, sample_time = ix[timely], sample_time[timely]
        x, y, z = self.origin[:, None] + self.rays[:, ix]*r[ix]
        inside = np.zeros(len(ix), dtype=bool)
        for (_, px, py, offset), steering in zip(self.wheels, np.asarray(samples).T):
            a = np.interp(sample_time, stamps, steering)
            c, s = np.cos(a), np.sin(a)
            along = (x-px)*c + (y-py)*s
            across = -(x-px)*s + (y-py)*c - offset
            inside |= (along*along + z*z <= self.radius**2) & (abs(across) <= self.half_width)
            if len(r) != 1800 or self.tyre_radius <= 0 or self.tyre_half_width <= 0:
                continue
            dx, dy, dz = self.rays[:, ix]
            eligible = (~inside & (along*along + z*z <= self.radius**2)
                        & (across*(-s*dx+c*dy) > 0.)
                        & (abs(across) <= self.half_width+2*self.tyre_half_width)
                        & (sample_time >= stamps[left]) & (sample_time <= stamps[right])
                        & (sample_time-stamps[left] <= .045) & (stamps[right]-sample_time <= .045)
                        & (abs(steering[left]-steering[right]) <= .01))
            j = np.flatnonzero(eligible)
            if not len(j):
                continue
            u = (self.origin[0]-px)*c[j]+(self.origin[1]-py)*s[j]
            v = -(self.origin[0]-px)*s[j]+(self.origin[1]-py)*c[j]-offset
            mask = np.ones(len(j), dtype=bool)
            for edge in self.bin_edges:
                ex, ey, ez = edge[:, ix[j]]
                mask &= self._intersects_tyre(u, v, ex*c[j]+ey*s[j], -ex*s[j]+ey*c[j], ez, r[ix[j]])
            for k in j[mask]:
                if self._edge_profile(r, ix[k], px, py, offset, c[k], s[k]):
                    self.edge_candidates.append(int(ix[k]))
        if self.edge_candidates:
            self.edge_candidates = sorted(set(self.edge_candidates)-set(ix[inside]))
        return ix[inside]

    def _edge_profile(self, r, i, px, py, offset, c, s):
        """Match the range ramp at the far edge of a masked tyre in a 0.2 degree scan."""
        if i < 9 or i+9 >= len(r):
            return False
        for sign in (-1, 1):
            start = i-9*sign
            if not np.isfinite(r[start]) or r[i]-r[start] < .045:
                continue
            x, y, z = self.origin+self.rays[:, start]*r[start]
            a = (x-px)*c+(y-py)*s
            b = -(x-px)*s+(y-py)*c-offset
            if abs(b) > self.half_width or a*a+z*z > self.radius**2:
                continue
            profile = r[start:i+sign:sign]
            if not np.isfinite(profile).all():
                continue
            step = np.diff(profile)
            if step.min() < -.020 or step.max() > .041 or (step > 0.).sum() < 6:
                continue
            for k in range(1, 6):
                val = r[i+k*sign]
                if val >= max(.4, r[i]+.10):
                    return True
                if not r[i]-.025 <= val <= r[i]+.041:
                    break
        return False

    def _intersects_tyre(self, along, across, dx, dy, dz, distance):
        """Does the segment from laser to endpoint cross the finite CAD cylinder?

        Clip the beam to the axle-width slab. Within that interval its closest
        point to the axle must reach the outer tread radius. A nearby object
        seen beside or in front of the tyre cannot pass this test.
        """
        parallel = abs(dy) < 1e-12
        divisor = np.where(parallel, 1.0, dy)
        near = (-self.tyre_half_width - across) / divisor
        far = (self.tyre_half_width - across) / divisor
        first = np.maximum(0.0, np.where(parallel, 0.0, np.minimum(near, far)))
        # One float32 range ULP at rover-scale covers numeric roundoff at contact.
        end = distance + 3e-8
        last = np.minimum(end, np.where(parallel, end, np.maximum(near, far)))
        crosses_slab = (first <= last) & (~parallel | (abs(across) <= self.tyre_half_width))
        radial_speed_sq = dx*dx + dz*dz
        closest = -(along*dx + self.origin[2]*dz) / np.maximum(radial_speed_sq, 1e-24)
        t = np.clip(closest, first, last)
        radius_sq = (along + t*dx)**2 + (self.origin[2] + t*dz)**2
        return crosses_slab & (radius_sq <= (self.tyre_radius + 3e-8)**2)

    def mask(self, ranges, start, period, *, beam_bearings=None):
        """Return indices of self hits. A beam without timely encoders is preserved."""
        self.edge_candidates = []
        r = np.asarray(ranges)
        if self.mode == "off":
            return np.empty(0, dtype=int)
        if self.mode == "calibrated_echo":
            return self._calibrated_mask(r, start, period)
        if beam_bearings is None:
            valid_bearing = ~self.ambiguous_phase
        else:
            bearings = np.asarray(beam_bearings, dtype=float)
            valid_bearing = np.isfinite(bearings)
        ix = np.flatnonzero((r > 0) & (r <= self.max_range) & valid_bearing)
        if not self.history or not ix.size or self.tyre_radius <= 0 or self.tyre_half_width <= 0:
            return ix[:0]
        stamps, samples = zip(*self.history)
        stamps = np.asarray(stamps)
        if beam_bearings is None:
            phase = self.phase[ix]
        else:
            clockwise = np.mod(self.angular_offset - bearings[ix], 2*math.pi)
            # A float32 encoding of the configured zero may exceed it by one
            # half-ULP. The next physical packet angle is much farther away.
            at_zero = np.minimum(clockwise, 2*math.pi-clockwise) <= 2.5e-7
            phase = np.where(at_zero, 0.0, clockwise/(2*math.pi))
        sample_time = start + phase * period
        right = np.searchsorted(stamps, sample_time)
        before = stamps[np.maximum(0, right - 1)]
        after = stamps[np.minimum(len(stamps) - 1, right)]
        # Do not extrapolate a moving wheel across the ends of history or
        # interpolate through an encoder outage just because one side is fresh.
        timely = ((sample_time == after) | ((before <= sample_time) & (sample_time <= after)
                  & (sample_time - before <= 0.045) & (after - sample_time <= 0.045)))
        ix, sample_time = ix[timely], sample_time[timely]
        inside = np.zeros(len(ix), dtype=bool)
        ux, uy, uz = self.rays[:, ix] if beam_bearings is None else self._directions(bearings[ix])
        distance = r[ix]
        z = self.origin[2] + distance*uz
        if self.mode == "cad_solid":
            # With only a binned scan, every possible endpoint must be in the
            # physical outline. Bound its displacement from bin centre.
            pad = self.bin_deviation*distance if beam_bearings is None else 0.0
            radius_limit = self.tyre_radius - pad
            width_limit = self.tyre_half_width - pad
        else:
            radius_limit, width_limit = self.radius, self.half_width
        for (_, px, py, offset), steering in zip(self.wheels, np.asarray(samples).T):
            a = np.interp(sample_time, stamps, steering)
            c, s = np.cos(a), np.sin(a)
            along = (self.origin[0] - px)*c + (self.origin[1] - py)*s
            across = -(self.origin[0] - px)*s + (self.origin[1] - py)*c - offset
            dx, dy = ux*c + uy*s, -ux*s + uy*c
            in_envelope = (((along + distance*dx)**2 + z*z <= (radius_limit + 3e-8)**2)
                           & (abs(across + distance*dy) <= width_limit + 3e-8))
            if self.mode == "cad_solid":
                inside |= in_envelope
                continue
            candidates = np.flatnonzero(in_envelope & ~inside)
            if not candidates.size:
                continue
            i = candidates
            if beam_bearings is not None:
                inside[i] = self._intersects_tyre(along[i], across[i], dx[i], dy[i], uz[i], distance[i])
            else:
                # The raw packet's bearing was rounded to a scan bin. The CAD
                # cylinder is convex: if both boundary segments reach the tyre,
                # every intervening ray reaches it before the measured range.
                crosses = np.ones(len(i), dtype=bool)
                for rays in self.bin_edges:
                    ex, ey, ez = rays[:, ix[i]]
                    crosses &= self._intersects_tyre(along[i], across[i], ex*c[i] + ey*s[i],
                                                     -ex*s[i] + ey*c[i], ez, distance[i])
                inside[i] = crosses
        return ix[inside]
