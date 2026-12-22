"""Recheck a suspected manual lift at a parked GOTO destination.

Works only on post-arrival, drive-confirmed E-stop observations. No command
publisher. A different face alone cannot establish that the place is the same.
"""
import math
import numpy as np


def profile(points):
    """Nearest non-chassis return in each 3-degree bin in upright base_link."""
    out = np.full(120, np.inf)
    x, y = np.asarray(points).T
    r = np.hypot(x, y)
    keep = (r > .55) & (r < 6.)
    angle = np.mod(np.arctan2(y[keep], x[keep]), math.tau)
    bins = (angle * len(out) / math.tau).astype(int) % len(out)
    np.minimum.at(out, bins, r[keep])
    return out


def match(before, after, delta):
    """Require coverage in both scans and agreement around the rover."""
    shift = round(delta * len(before) / math.tau)
    b = np.roll(after, shift)
    both = np.isfinite(before) & np.isfinite(b)
    if both.sum() < max(40, .60 * (np.isfinite(before) | np.isfinite(b)).sum()):
        return False
    hit = both.copy()
    hit[both] = np.abs(before[both]-b[both]) <= .14
    return hit.sum() >= .72 * both.sum() and (hit.reshape(8, -1).sum(axis=1) >= 3).sum() >= 6


class FlipReview:
    def __init__(self):
        self.reference = None
        self.pending = False
        self.completed = None
        self.last_scan = None
        self.face = None
        self.face_time = self.motion_at = -math.inf
        self.tilt_at = -math.inf
        self.after = None
        self.deadline = -math.inf
        self.count = 0

    def observe_face(self, now, state, inverted, up_z, confirmed):
        settled = (confirmed and state in (0, 1) and bool(state) == inverted and
                   math.isfinite(up_z) and (.85 <= (-up_z if inverted else up_z) <= 1.1))
        self.face = state if settled else None
        self.face_time = now
        if not settled:
            self.motion_at = now
            self.after = None
            self.count = 0
        if state in (2, 3) and abs(up_z) < .65:
            self.tilt_at = now

    def suspect(self, now, arrival, stopped):
        if self.pending:
            return True
        if (not stopped or not arrival or not self.reference or self.reference[0] != arrival
                or now-self.reference[1] > 3. or arrival == self.completed):
            return False
        self.pending = True
        self.deadline = now+20.
        self.count = 0
        self.after = None
        return True

    def sample(self, now, arrival, stopped, quiet, pose, scan_id, points):
        if self.pending and (not arrival or arrival != self.reference[0] or now >= self.deadline):
            return "invalid"
        if not arrival or arrival == self.completed:
            self.reference = None
            return
        if self.reference and self.reference[0] != arrival:
            self.reference = None
        if self.face is None or now-self.face_time > .35 or not quiet:
            self.after = None
            self.count = 0
            return
        if pose is None or not all(map(math.isfinite, pose)) or points is None:
            return
        if scan_id == self.last_scan:
            return
        self.last_scan = scan_id
        if not self.pending:
            if self.reference and self.face != self.reference[2]:
                return
            if now-self.motion_at >= .5:
                self.reference = arrival, now, self.face, tuple(pose), profile(points)
            return
        _, before, face, original, scene = self.reference
        if self.face == face or self.tilt_at <= before or now-self.motion_at < .55:
            return
        if self.after is None:
            self.after = now
            return
        yaw = math.remainder(pose[2]-original[2], math.tau)
        if (math.dist(original[:2], pose[:2]) > .18 or abs(yaw) > .35
                or not match(scene, profile(points), yaw)):
            self.count = 0
            return
        self.count += 1
        if self.count >= 4 and now-self.after >= .5:
            self.pending = False
            self.completed = arrival
            self.reference = None
            return "verified"
