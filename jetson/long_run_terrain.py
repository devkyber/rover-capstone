"""Field terrain evidence in odom. No evidence here may clear a costmap."""
from collections import deque
import math

import numpy as np


class LiftEvidence:
    """Rotation about transverse axes during sustained wheel standstill."""
    def __init__(self):
        self.samples = deque()
        self.still_since = self.last_wheel = -math.inf
        self.still = False

    def wheels(self, t, rates):
        quiet = len(rates) == 4 and all(abs(x) < .12 for x in rates)
        if not quiet or not self.still or not 0 < t-self.last_wheel <= .15:
            self.still_since = t
            self.samples.clear()
        self.still, self.last_wheel = quiet, t

    def update(self, t, wx, wy):
        if (not self.still or not -.05 <= t-self.last_wheel <= .15
                or not math.isfinite(math.hypot(wx, wy))):
            self.samples.clear()
            return False
        if self.samples and not 0 < t-self.samples[-1][0] <= .08:
            self.samples.clear()
        self.samples.append((t, min(1.5, math.hypot(wx, wy))))
        while t-self.samples[0][0] > 1.:
            self.samples.popleft()
        if t-self.samples[0][0] < .9 or t-self.still_since < .9:
            return False
        return sum(v for _, v in self.samples) > .34*len(self.samples)


def sparse_descent(points, height, cfg):
    """Fit the actual ray distances on a descent, never fill empty height bins.

    At grazing incidence the inter-ray gap grows with distance. Require a
    continuous plane anchored at the wheel plane or at a measured toe in
    all five lateral strips. Return no fit for missing strips or steps.
    """
    x, y, z = points.T
    width = cfg.terrain_half_width
    near = (x >= .3) & (x < cfg.terrain_range) & (abs(y) <= width)
    x, y, h = x[near], y[near], z[near]+height
    if len(x) < 60 or not np.isfinite(h).all():
        return None
    # A return above the plane (riser) or below it (recess) vetoes the fit.
    dx = x-x.mean()
    if dx@dx < .1:
        return None
    grade = float(dx@(h-h.mean())/(dx@dx))
    b = float(np.mean(h-grade*x))
    if (not 4. <= math.degrees(math.atan(-grade)) <= cfg.terrain_max_ramp_deg
            or np.max(abs(h-grade*x-b)) > .009
            or abs(b) > .018 and abs(grade*x.min()+b) > .012):
        return None
    strips = np.clip(np.floor(5*(y+width)/(2*width)),0,4)
    for i in range(5):
        dist = np.sort(x[strips==i])
        if (len(dist)<8 or dist[0]>.75 or dist[-1]-dist[0]<.55
                or np.diff(dist).max()>.30 or len(np.unique(np.round(dist/.04)))<6):
            return None
    return float(x.min()), float(x.max()), grade, b


def broad_riser(points, height, cfg):
    """A flight viewed head-on can expose only vertical faces and no tread."""
    x,y,z = points.T
    width = cfg.terrain_half_width
    h = z+height
    keep = (x>=.25)&(x<cfg.terrain_range)&(abs(y)<width)&(h>=.005)&(h<.35)
    if keep.sum()<40:
        return None
    bins = np.floor(x[keep]/.04).astype(int)
    strips = np.floor((y[keep]+width)*5/(2*width)).astype(int).clip(0,4)
    heights = h[keep]
    keys = bins*5+strips
    upper = np.full((int(bins.max())+1)*5,-np.inf)
    lower = np.full_like(upper,np.inf)
    np.maximum.at(upper,keys,heights)
    np.minimum.at(lower,keys,heights)
    faces = ((upper-lower)>.065).reshape(-1,5)
    rows = np.flatnonzero(faces.all(axis=1))
    return float(rows[0]*.04) if len(rows) else None


class TerrainHistory:
    """Short observation consensus for grade entry and persistent measured edges."""
    def __init__(self):
        self.time = -math.inf
        self.count = 0
        self.sign = 0
        self.previous = None
        self.edges = {}
        self.risers = {}
        self.previous_kind = None
        self.uncertain = {}
        self.ramp = False
        self.clear_count = 0

    def snapshot(self):
        # Positive faces still belong in the planner. They are physically
        # different from a lip that can swallow a tyre during steering.
        return {"edges": list(self.edges.values()) + [p for _, p in self.uncertain.values()],
                "risers": list(self.risers.values())}

    def update(self, t, status, pose, cfg, *, measured_drop):
        if t <= self.time:
            return None
        if t-self.time > .45:
            self.previous = None
            self.count = self.clear_count = 0
        self.time = t
        kind = status.kind
        grade = status.ramp.grade if kind == 'ramp' and status.floor_observed else 0.
        sign = int(np.sign(grade))
        self.count = self.count+1 if sign and sign == self.sign else int(bool(sign))
        self.sign = sign
        self.clear_count = self.clear_count+1 if kind == 'clear' and status.floor_observed else 0
        if self.count >= 3:
            self.ramp = True
        elif self.clear_count >= 4:
            self.ramp = False

        # Never turn an unobserved ray or the scalar forward range into
        # a permanent obstacle. Require two matching odom observations.
        edge = None
        changed = False
        live = []
        # A blind edge is a temporary no-go line, not a mapped staircase.
        if kind in ('drop', 'riser', 'steep_grade', 'unobserved_edge') and status.hazard_x is not None:
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            width = cfg.terrain_half_width
            lo, hi = -width, width
            if status.edge_y:
                lo, hi = min(status.edge_y)-.03, max(status.edge_y)+.03
            d = status.hazard_x
            live = [(x+d*c-v*s, y+d*s+v*c) for v in np.linspace(lo, hi, 1+math.ceil((hi-lo)/.03))]
            edge = live[len(live)//2]
            if (self.previous is not None and math.dist(edge, self.previous) < .12
                    and (kind != 'drop' or measured_drop)
                    and (kind != 'riser' or self.previous_kind == 'riser')):
                for point in live:
                    key = tuple(round(k/.025) for k in point)
                    if kind == 'unobserved_edge':
                        changed |= key not in self.uncertain
                        self.uncertain[key] = t+5., point
                    elif kind == 'riser':
                        if key not in self.risers:
                            self.risers[key] = point
                            changed = True
                    elif key not in self.edges:
                        self.edges[key] = point
                        changed = True
        expired = [k for k, (end, _) in self.uncertain.items() if end < t]
        for key in expired:
            del self.uncertain[key]
        changed |= bool(expired)
        self.previous = edge
        self.previous_kind = kind
        return dict(t=t, kind=kind, x=status.hazard_x, grade=grade, ramp=self.ramp,
                    confirmed=self.count >= 3, support=bool(status.floor_observed),
                    live=live), changed


def speed_scale(report, now, twist, cfg, forward_limit, release):
    """Reduce a complete twist without changing its curvature or crab angle."""
    x, y, w = twist
    speed = math.hypot(x, y)
    if not report or not -.05 <= now-report['t'] <= .45:
        release.update(max(speed, .001), 0., now)
        return 0.
    kind = report['kind']
    cap = math.inf
    if kind == 'ramp' or report['ramp']:
        cap = cfg.terrain_ramp_speed
        if not report['support'] or kind in ('unobserved', 'unobserved_edge'):
            cap = 0.
        elif kind == 'ramp' and not report['confirmed']:
            cap *= .5
    if kind == 'unobserved' and not report['ramp']:
        # No permission to clear or accelerate. Existing floor policy and
        # live drop guard still apply on sparse, reflective level ground.
        cap = cfg.terrain_ramp_speed
    if kind == 'unobserved_edge' and x > 0:
        cap = 0.
    if x > 0 and report['x'] is not None and kind in ('drop', 'steep_grade', 'riser'):
        cap = min(cap, cfg.terrain_ramp_speed, forward_limit(kind, report['x'], now-report['t'])*speed/x)
    # Count rotation in the speed budget, including a pure turn on a grade.
    demand = speed + abs(w)*cfg.terrain_half_width
    limit = release.update(demand, cap, now)
    return min(1., limit/demand) if demand else 1.
