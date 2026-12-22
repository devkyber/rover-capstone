"""Shared steering envelope for the field monitor and recovery.

The live body rectangle and a rounded rectangle spanning all steering
pivots overlap. Their union preserves the recesses between the two.
"""
import math
from functools import lru_cache

import numpy as np


def diagonal_command(v, yaw_rate, x, y, fraction=1.):
    """Share pursuit between crab translation and yaw, at unchanged speed.

    A circular pursuit arc starts in the direction of travel. With crab
    angle a and lookahead bearing b, curvature scales by sin(b-a)/sin(b).
    Taper to pure yaw steering for sharp bends.
    """
    if not all(map(math.isfinite, (v, yaw_rate, x, y))) or v <= 0. or x <= 0.:
        return None
    bearing = math.atan2(y, x)
    if yaw_rate*bearing <= 0. or abs(bearing) >= math.radians(35):
        return None
    # Give the wheels most of a shallow correction. Keep some yaw to
    # follow long curves and taper smoothly before a sharp turn.
    phase = max(0., (abs(bearing)-math.radians(15))/math.radians(20))
    taper = .5*(1.+math.cos(math.pi*phase))
    # Carry more of a shallow correction laterally while still tapering
    # to the turn controller. The field adapter checks steering feasibility.
    angle = .94*bearing*taper*fraction
    return (v*math.cos(angle), v*math.sin(angle),
            yaw_rate*math.sin(bearing-angle)/math.sin(bearing))


def steering_envelope(config, wheels):
    x, y, radius = np.max(np.abs(wheels), axis=0)
    if len(wheels) != 4 or min(x, y, radius) <= 0 or not np.isfinite(wheels).all():
        raise ValueError("invalid steering geometry")
    # Retain the same forward clearance as the configured straight tyre.
    clearance = config["footprint_half"][0]-x-max(config["wheel_radius"], config["tyre_outer_radius"])
    if clearance <= 0:
        raise ValueError("no configured longitudinal tyre clearance")
    return float(x), float(y), float(radius+clearance)


@lru_cache(maxsize=16)
def outline(active, envelope):
    x, y, radius = envelope
    a, b = active[0]-x, active[1]-y
    if min(a, b, radius) <= 0 or not np.isfinite((*active, *envelope)).all():
        raise ValueError("invalid live body or steering envelope")
    # Polygon chords circumscribe the round sweep. Include the exact
    # rectangle corner and the two crossings to retain the concavities.
    n = 24
    outer = radius/math.cos(math.pi/(4*n))
    angles = [math.atan2(b, a), *np.linspace(0., math.pi/2, n+1)]
    if a < outer:
        angles.append(math.acos(a/outer))
    if b < outer:
        angles.append(math.asin(b/outer))
    quadrant = []
    for angle in sorted(angles):
        c, s = math.cos(angle), math.sin(angle)
        r = max(outer, min(a/max(c, 1.e-12), b/max(s, 1.e-12)))
        p = x+r*c, y+r*s
        if not quadrant or math.dist(p, quadrant[-1]) > 1.e-9:
            quadrant.append(p)
    top = quadrant + [(-u, v) for u, v in reversed(quadrant)]
    return tuple(reversed(top + [(u, -v) for u, v in reversed(top)]))


def rounded_room(points, heading, envelope, margin, limit, *, cells=False, wheel_radius=None):
    """Continuous entry into a rounded rectangle for a cardinal slide.

    Expand the steering sweep by a cell's circumscribed radius for the
    map. A cell already in the allowance may slide alongside or recede.
    Live observations inside the complete mechanical sweep never certify
    travel. Inside its additional allowance require strict separation.
    """
    p = np.asarray(points, float).reshape(-1, 2)
    if not len(p):
        return limit if cells else 0.
    if not np.isfinite(p).all() or not math.isfinite(heading):
        return 0.
    x, y, r = envelope
    axis = np.array([math.cos(heading), math.sin(heading)])
    if min(abs(axis)) > 1.e-8:
        return 0.
    along = p @ axis
    cross = abs(p @ [-axis[1], axis[0]])
    front, side = (x, y) if abs(axis[0]) > .5 else (y, x)
    lateral = np.maximum(0., cross-side)
    if not cells:
        hard = r if wheel_radius is None else wheel_radius
        if not 0. < hard <= r:
            return 0.
        radial = np.hypot(np.maximum(0., abs(along)-front), lateral)
        # In the rear cap, -along-front increases exactly by the slide
        # distance. No point on the side or leading cap gets this exception.
        if (radial <= hard).any() or ((radial <= r) & (along >= -front)).any():
            return 0.
    # A point alongside the pivot segment has constant or increasing
    # separation throughout translation. Beyond its end the cap is round.
    mask = (along > front+1.e-10) & (lateral < r+margin)
    if not mask.any():
        return limit
    entry = along[mask]-front-np.sqrt(np.maximum(0., (r+margin)**2-lateral[mask]**2))
    return max(0., float(entry.min(initial=limit)))


def path_bearing(goal, carrot, now):
    """Use a fresh local path tangent when it is consistent with the goal."""
    if carrot is not None:
        expiry, x, y = carrot
        if (now < expiry and all(map(math.isfinite, (x, y)))
                and math.hypot(x, y) >= .18):
            bearing = math.atan2(y, x)
            if math.cos(bearing-goal) > .5:
                return bearing
    return goal


def prefer_progress(current, candidate, bearing, limit):
    """Rank already cleared translations by progress on the current path."""
    if candidate is None:
        return False
    if current is None:
        return True
    heading, room = candidate
    usable = min(room, limit)
    prior = min(current[1], limit)
    if usable < min(.08, prior) or usable < .6*prior:
        return False
    # Avoid changing between two nearly equivalent directions.
    progress = usable*math.cos(heading-bearing)
    return progress > max(0., prior*math.cos(current[0]-bearing)) + .001


class CrabBlend:
    """Hysteresis for entering a diagonal, without coasting on stale requests."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.last = -math.inf
        self.lateral = 0.
        self.active = False

    def accept(self, now, lateral):
        # The vehicle smoother cuts lateral speeds below 1 cm/s.
        # Enter only on two consistent requests above the noise band.
        if not (math.isfinite(lateral) and abs(lateral) >= .01):
            self.reset()
            return False
        continuous = 0. < now-self.last <= .2 and self.lateral*lateral > 0.
        self.active = continuous and (self.active or
                                      min(abs(self.lateral), abs(lateral)) >= .012)
        self.last, self.lateral = now, lateral
        return self.active


def prefer_new_lane(options, previous, now, pose):
    """Avoid undoing a just-completed slide, even across frontier changes."""
    if not previous or pose is None:
        return options
    end, start = previous
    if not 0 <= now-end < 12.:
        return options
    x, y = start[0]-pose[0], start[1]-pose[1]
    if not .06 <= math.hypot(x,y) <= .26:
        return options
    back = math.atan2(y,x)-pose[2]
    return tuple(h for h in options if math.cos(h-back) < .85)


def turn_rank(clearance, travel, margin, progress):
    """Prefer enough clearance at a short offset over excess travel."""
    # A marginal opening must never outrank one meeting the full margin.
    return (clearance >= margin, min(clearance, 2*margin) - .12*travel + .04*progress)


def other_exits(options, attempts, now, pose, *, fallback=False):
    """Prefer alternatives for six seconds. Recheck a sole exit sooner.

    Apply the shorter window to every final pick, including projected
    diagonals. The accelerated retry is for a different direction only.
    """
    if not attempts or pose is None:
        return options
    window = 3. if fallback else 6.
    recent = [h for stamp, xy, h in attempts
              if 0. <= now-stamp < window and math.dist(xy, pose[:2]) < .12]
    return tuple(a for a in options
                 if all(abs(math.remainder(pose[2]+a-h, math.tau)) > .3 for h in recent))


def retry_after_abort(attempts, now, pose):
    """One quicker re-evaluation, never a sustained high-rate retry loop."""
    if not attempts or pose is None:
        return False
    stamp, start, _ = attempts[-1]
    if not 0. <= now-stamp < 3.5 or math.dist(start, pose[:2]) >= .12:
        return False
    return not any(0. <= now-t < 6. and math.dist(xy, pose[:2]) < .12
                   for t, xy, _ in attempts[:-1])


def toward_route(path, options, bearing, limit, checked):
    """Compare only validated directions by progress in the next stroke."""
    if path is None or not math.isfinite(bearing):
        return path
    for h in options:
        if math.cos(h-bearing) < .5 or h == path[0]:
            continue
        candidate = checked((h,))
        if prefer_progress(path, candidate, bearing, limit):
            path = candidate
    return path


def side_opening(points, half, margin, options, checked, limit, bearing):
    """Shortest checked side step that opens a forward lane past a corner.

    Rank exits only. A measured gap in front does not authorize driving it.
    The new Nav2 command still needs fresh observations at the endpoint.
    """
    if not math.isfinite(bearing) or math.cos(bearing) < .35:
        return None
    p = np.asarray(points, float).reshape(-1, 2)
    if not len(p) or not np.isfinite(p).all():
        return None
    hx, hy = half
    # Include points alongside the nose as well as just ahead of it.
    band = p[(p[:, 0] >= hx-margin) & (p[:, 0] < hx+limit+margin), 1]
    width = hy + margin
    if not len(band) or np.min(abs(band)) >= width:
        return None
    best = None
    for h in options:
        if abs(math.cos(h)) > 1.e-6:
            continue
        sign = math.sin(h)
        # Travel past the nearest interfering corner on this side.
        relevant = sign*band
        d = max(.06, float(relevant[abs(relevant)<width].max()) + width + .01)
        if d > limit or np.min(abs(relevant-d)) < width:
            continue
        candidate = checked((h,))
        if not candidate or candidate[1] < d:
            continue
        cost = d - .04*sign*math.sin(bearing)
        if best is None or cost < best[0]:
            best = cost, h, d
    return best[1:] if best else None
