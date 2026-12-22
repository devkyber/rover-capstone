"""Planar laser geometry shared by the scan relay and its tests."""
from array import array
import math


def laser_axes(q):
    """Projected heading of the laser x axis and the vertical component of z."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return (math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z)),
            1 - 2 * (x * x + y * y))


def full_circle(count, increment):
    return (count > 1 and increment > 0
            and math.isclose(count * increment, math.tau, abs_tol=0.01 * increment))


def raw_bearings(count, angle_min, increment, yaw, z_down):
    """Return offset and sign taking relayed bearings back to physical rays."""
    if full_circle(count, increment):
        if z_down:
            return 2 * angle_min + round((yaw - 2 * angle_min) / increment) * increment, -1
        return -round(yaw / increment) * increment, 1
    return 0., -1 if z_down else 1


def upright(ranges, intensities, angle_min, angle_max, increment, yaw, z_down):
    """Ranges, intensities, angle bounds and TF yaw for the upright scan."""
    # LaserScan exposes float32 arrays. Preserve that representation so the
    # outgoing message needn't box and unbox every beam through a Python list.
    if not isinstance(ranges, array):
        ranges = list(ranges)
    if not isinstance(intensities, array):
        intensities = list(intensities)
    n = len(ranges)
    if full_circle(n, increment):
        # SLAM caches both the laser extrinsics and the bearing grid. For the
        # D800's full circle, index into that same grid with yaw fixed at zero.
        if z_down:
            start = (n - 1 - round((yaw - 2 * angle_min) / increment)) % n
            ranges, intensities = ranges[::-1], intensities[::-1]
        else:
            start = -round(yaw / increment) % n
        return (ranges[start:] + ranges[:start], intensities[start:] + intensities[:start],
                angle_min, angle_max, 0.0)
    # Partial sweeps keep their exact bearings and the projected laser yaw.
    if z_down:
        return ranges[::-1], intensities[::-1], -angle_max, -angle_min, yaw
    return ranges, intensities, angle_min, angle_max, yaw

def mask_self(ranges, angle_min, increment, tx, ty, yaw, half):
    """Set returns inside the rover's own straight-tyre box (base_link) to inf.

    Inverted, the lid LiDAR sits near the floor and its plane cuts the raised
    tyres; those returns vetoed every retrace in vehicle run G (2026-12-12).
    """
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = half
    out = list(ranges)
    for i, r in enumerate(out):
        if not math.isfinite(r):
            continue
        a = angle_min + i * increment
        lx, ly = r * math.cos(a), r * math.sin(a)
        if abs(tx + c * lx - s * ly) < hx and abs(ty + s * lx + c * ly) < hy:
            out[i] = math.inf
    return out
