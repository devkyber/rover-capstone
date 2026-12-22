"""Offline branch comparison for measured, gravity-aligned surface profiles.

No ROS or drive calls. Samples run from near to far in the viewing direction.
Each row contains measured ground heights in metres across the wheel tracks.
Unknown heights are NaN. A smooth profile is evidence, never a drive permit.
"""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class Profile:
    kind: str
    grade_deg: float | None = None


def evaluate(heights, *, spacing, max_grade_deg, tolerance, max_step):
    h = np.asarray(heights, float)
    if not all(math.isfinite(k) and k > 0 for k in
               (spacing, max_grade_deg, tolerance, max_step)) or max_grade_deg >= 90:
        raise ValueError("invalid profile parameters")
    if h.ndim != 2 or min(h.shape) < 3 or len(h) < 6:
        return Profile("unknown")
    # A measured discontinuity on a single track outweighs missing returns.
    delta = np.diff(h, axis=0)
    if np.any(np.abs(delta) >= max_step):
        return Profile("step")
    if not np.isfinite(h).all():
        return Profile("unknown")
    if np.max(np.ptp(h, axis=1)) > 2*tolerance:
        return Profile("uneven")
    x = (np.arange(len(h)) - (len(h)-1)/2) * spacing
    slope = (x @ h) / (x @ x)
    grade = np.degrees(np.arctan(slope))
    if np.any(np.abs(grade) > max_grade_deg):
        return Profile("steep")
    residual = h - h.mean(axis=0) - x[:, None]*slope
    if np.max(np.abs(residual)) > tolerance:
        return Profile("uneven")
    # A staircase can fit a line globally. Check all local intervals too.
    rise = np.max(np.abs(delta))
    if rise > spacing*math.tan(math.radians(max_grade_deg)) + tolerance:
        return Profile("uneven")
    angle = float(np.median(grade))
    total = np.ptp(x)*slope
    if np.all(np.abs(total) < 2*tolerance):
        return Profile("level", angle)
    if not (np.all(total > 2*tolerance) or np.all(total < -2*tolerance)):
        return Profile("unknown")
    return Profile("uphill" if angle > 0 else "downhill", angle)


def ramp_candidate(history, direction, *, localized, drop_monitor, forbidden):
    """Compare independent, already time-aligned views of a marked branch."""
    if (not localized or not drop_monitor or forbidden
            or direction not in ("uphill", "downhill") or len(history) < 3):
        return False
    return all(p.kind == direction for p in history[-3:])
