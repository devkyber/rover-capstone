"""Forward traversability from measured depth in base_link. No ROS dependency."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class TerrainConfig:
    terrain_range: float = 1.85
    terrain_half_width: float = 0.28
    terrain_cell: float = 0.10
    terrain_floor_band: float = 0.027
    terrain_max_ramp_deg: float = 10.0
    terrain_ramp_speed: float = 0.10
    terrain_drop_height: float = 0.07
    terrain_guard_margin: float = 0.12
    terrain_brake_mps2: float = 0.35
    terrain_latency_s: float = 0.25
    # A depth-derived command can remain active until the next update.
    terrain_command_period_s: float = 0.32

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError("terrain ranges, thresholds and braking parameters must be positive")
        if self.terrain_cell >= self.terrain_range / 5.0:
            raise ValueError("terrain cell is too large for the ramp profile")


@dataclass(frozen=True)
class Ramp:
    start: float
    end: float
    grade: float
    intercept: float

    def surface(self, points, base_height, band):
        x, _, z = points.T
        return ((x >= self.start) & (x <= self.end)
                & (np.abs(z + base_height - self.grade * x - self.intercept) <= band))


@dataclass(frozen=True)
class Terrain:
    kind: str
    floor_observed: bool
    hazard_x: float | None = None
    ramp: Ramp | None = None
    observed_floor_to: float = 0.0
    edge_y: tuple[float, ...] = ()

    def status(self):
        return {
            "kind": self.kind, "floor_observed": self.floor_observed,
            "hazard_x": None if self.hazard_x is None else round(self.hazard_x, 3),
            "slope_deg": None if self.ramp is None else round(math.degrees(math.atan(self.ramp.grade)), 1),
            "observed_floor_to": round(self.observed_floor_to, 3),
            "edge_y": [round(y, 3) for y in self.edge_y],
        }


def _surface_profile(points, cfg):
    """Low quantile per cell, then a height profile across both wheel tracks."""
    width = cfg.terrain_half_width
    cell = cfg.terrain_cell
    cols = 5
    rows = math.ceil(cfg.terrain_range / cell)
    heights = np.full((rows, cols), np.nan)
    if len(points):
        x, y, h = points.T
        i = np.floor(x / cell).astype(int)
        j = np.clip(np.floor((y + width) * cols / (2 * width)).astype(int), 0, cols - 1)
        key = i * cols + j
        order = np.lexsort((h, key))
        cells, starts, size = np.unique(key[order], return_index=True, return_counts=True)
        enough = size >= 3
        lo = starts[enough] + (size[enough] - 1) // 4
        heights.flat[cells[enough]] = h[order[lo]]
    count = np.isfinite(heights).sum(axis=1)
    broad = (count >= 4) & np.isfinite(heights[:, 0]) & np.isfinite(heights[:, -1])
    profile = np.full(rows, np.nan)
    values = heights[broad]
    if len(values):
        level = np.nanmedian(values, axis=1)
        level[np.nanmax(values, axis=1) - np.nanmin(values, axis=1) > 0.055] = np.nan
        profile[broad] = level
    return profile


def _ramp(profile, cfg):
    candidates = []
    for n in (4, 3):
        dx = (np.arange(n) - (n - 1) / 2) * cfg.terrain_cell
        for start in range(len(profile) - n + 1):
            h = profile[start:start + n]
            if not np.isfinite(h).all():
                continue
            grade = float(dx @ h / (dx @ dx))
            if abs(grade) < math.tan(math.radians(4.0)):
                continue
            rise = np.diff(h) * np.sign(grade)
            if np.min(rise) <= 0.005 or np.max(rise) > 0.043 or rise.sum() < 0.022:
                continue
            mean = float(h.mean())
            offset = mean - grade * (start + n / 2) * cfg.terrain_cell
            residual = np.abs(h - grade * dx - mean)
            if residual.max() > (0.012 if n == 4 else 0.006):
                continue
            candidates.append((float(residual.mean()), start, grade, offset, n))
        if candidates:
            break
    if not candidates:
        return None
    # Refit the part of the surface with the least model error. A window
    # straddling the first flat-to-ramp transition underestimates the grade.
    _, start, grade, offset, n = min(candidates)
    end = start + n
    rows_x = (np.arange(len(profile)) + 0.5) * cfg.terrain_cell
    match = np.abs(profile - grade * rows_x - offset) <= 0.018
    while start > 0 and match[start-1]:
        start -= 1
    while end < len(profile) and match[end]:
        end += 1
    return Ramp(start * cfg.terrain_cell, end * cfg.terrain_cell, grade, offset)


def _leg_pair(points):
    """Pair of similar-depth vertical clusters. Posts can have this shape too."""
    high = points[points[:, 2] >= 0.25]
    if len(high) < 14:
        return None
    near_x = np.quantile(high[:, 0], 0.12)
    front = points[(points[:, 0] <= near_x + 0.20) & (points[:, 2] >= 0.06)]
    front = front[np.argsort(front[:, 1])]
    columns = np.split(front, np.flatnonzero(np.diff(front[:, 1]) > 0.065) + 1)
    legs = [p for p in columns if len(p) >= 7 and np.ptp(p[:, 1]) <= 0.155
            and np.min(p[:, 2]) <= 0.17 and np.max(p[:, 2]) >= 0.27]
    for a, b in zip(legs, legs[1:]):
        if 0.13 <= np.median(b[:, 1]) - np.median(a[:, 1]) <= 0.53 \
                and abs(np.median(a[:, 0]) - np.median(b[:, 0])) <= 0.16:
            return float(min(a[:, 0].min(), b[:, 0].min()))
    return None


def _drop_edge(points, floor_points, profile, origin, base_height, cfg):
    floor = np.flatnonzero(np.abs(profile) <= cfg.terrain_floor_band)
    below = points[points[:, 2] <= -cfg.terrain_drop_height]
    if not len(below) or len(floor_points) < 8:
        return np.empty((0, 2))
    height = origin[2] + base_height
    if height <= 0:
        return np.empty((0, 2))
    edges = origin[:2] + (below[:, :2] - origin[:2]) * (height / (height - below[:, 2]))[:, None]
    edges = edges[(edges[:, 0] >= 0.2) & (edges[:, 0] < cfg.terrain_range)
                  & (np.abs(edges[:, 1]) <= cfg.terrain_half_width + .09)]
    # Require measured lower returns and measured foreground floor. A lip
    # can cross just one tyre track at a corner, so also check local support.
    cols = np.floor(edges[:, 0] / cfg.terrain_cell).astype(int)
    for i in np.unique(cols):
        near_floor = floor[(floor < i) & (floor >= i - 4)]
        edge = edges[cols == i]
        if len(near_floor) >= 2 and len(edge) >= 12 and np.ptp(edge[:, 1]) >= 0.32:
            return edge
        edge = edge[np.argsort(edge[:, 1])]
        for strip in np.split(edge, np.flatnonzero(np.diff(edge[:, 1]) > .064) + 1):
            if len(strip) < 9 or np.ptp(strip[:, 1]) < .082:
                continue
            x = float(np.median(strip[:, 0]))
            lower, upper = strip[0, 1] - .05, strip[-1, 1] + .05
            y_ok = (floor_points[:, 1] >= lower) & (floor_points[:, 1] <= upper)
            near = floor_points[y_ok & (floor_points[:, 0] >= x - .42) & (floor_points[:, 0] < x - .045)]
            if len(near) >= 10 and np.ptp(near[:, 0]) >= .093:
                return strip
    return np.empty((0, 2))


def _ramp_continuation(points, corridor, profile, base_height, cfg, previous):
    estimate, rotation, translation = previous
    fixed = points @ rotation + translation
    width = np.abs(fixed[:, 1]) < cfg.terrain_half_width + .04
    extension = Ramp(estimate.start - .12, estimate.end + .30, estimate.grade, estimate.intercept)
    match = width & extension.surface(fixed, base_height, .018)
    visible = points[match & corridor].copy()
    visible[:, 2] += base_height
    supported = np.flatnonzero(np.isfinite(_surface_profile(visible, cfg)))
    incline_seen = len(supported) >= 2 and supported[0] <= 8 and np.any(np.diff(supported) == 1)

    # At the crest the lens can already be looking past the incline. A broad
    # flat landing has to meet the remembered plane near its measured end.
    # A horizontal surface with an offset (a step) does not satisfy this test.
    for index in np.flatnonzero(np.isfinite(profile[:10])):
        patch = profile[index:index+4]
        rows = np.flatnonzero(np.isfinite(patch))
        if len(rows) < 2 or np.ptp(patch[rows]) > .014:
            continue
        if rows[-1] > 2 and len(rows) == 2 and not incline_seen:
            continue
        level = float(np.median(patch[rows]))
        position = ((index + .5) * cfg.terrain_cell * rotation[0]) + translation
        height_fixed = float(position[2] + level)
        intersection = (height_fixed - estimate.intercept) / estimate.grade
        if not estimate.end - .24 <= intersection <= estimate.end + .28:
            continue
        if not -.16 <= position[0] - intersection <= .55:
            continue
        landing = width & (fixed[:, 0] >= intersection - .10) & (np.abs(points[:, 2] + base_height - level) <= .018)
        return match | landing, level
    return (match, 0.0) if incline_seen else None


def assess(points, origin, base_height, cfg, previous=None):
    """Return an assessment, the matched ramp pixels and observed drop edges.

    Heights are evaluated in base_link. Only a broad, continuously observed
    surface can be graded as a ramp. Local bumps and uncertain support stay in
    obstacle avoidance, regardless of whether they resemble an object we know.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    x, y, z = points.T
    corridor = ((x >= 0.20) & (x < cfg.terrain_range) & (np.abs(y) < cfg.terrain_half_width))
    h = points[corridor].copy()
    h[:, 2] += base_height
    profile = _surface_profile(h[np.abs(h[:, 2]) <= 0.40], cfg)
    near = (np.arange(len(profile)) + 0.5) * cfg.terrain_cell < 1.00
    support = bool(np.count_nonzero((np.abs(profile) <= cfg.terrain_floor_band) & near) >= 2)
    ramp = _ramp(profile, cfg)
    safe_ramp = ramp is not None and abs(ramp.grade) <= math.tan(math.radians(cfg.terrain_max_ramp_deg))
    continued = False
    floor_level = 0.0
    surface = np.zeros(len(points), dtype=bool)
    if safe_ramp:
        # Check the residual per pixel, so a bump on the ramp remains a mark.
        continuation = Ramp(ramp.start - 0.08, ramp.end + 0.35, ramp.grade, ramp.intercept)
        surface = (x >= 0.20) & (np.abs(y) < cfg.terrain_half_width) & continuation.surface(points, base_height, 0.017)
        if previous is not None and (match := _ramp_continuation(points, corridor, profile, base_height, cfg, previous)):
            landing, floor_level = match
            surface |= landing
    elif ramp is None and previous is not None:
        match = _ramp_continuation(points, corridor, profile, base_height, cfg, previous)
        if match is not None:
            surface, floor_level = match
            ramp, safe_ramp, continued = previous[0], True, True
    # A ray can cross a nearby lip and hit the floor or a riser much further
    # away. Project that return before applying the near-field corridor.
    floor_height = base_height - floor_level
    below = points[(z + floor_height <= -cfg.terrain_drop_height) & ~surface].copy()
    below[:, 2] += floor_height
    measured_floor = points[(np.abs(z + floor_height) <= cfg.terrain_floor_band)
                            & (x >= .2) & (x < cfg.terrain_range)
                            & (np.abs(y) <= cfg.terrain_half_width + .15)]
    strong_drop = _drop_edge(below, measured_floor, profile - floor_level, np.asarray(origin), floor_height, cfg)
    if len(strong_drop):
        sides = np.linspace(strong_drop[:, 1].min(), strong_drop[:, 1].max(), 5)
        return Terrain("drop", support, float(strong_drop[:, 0].min()), edge_y=tuple(sides)), surface, strong_drop
    leg = _leg_pair(h)
    if leg is not None:
        return Terrain("leg_like", support, leg), surface, strong_drop
    if ramp and not safe_ramp:
        return Terrain("steep_grade", support, ramp.start, ramp), surface, strong_drop

    dx = np.diff(profile)
    jump = np.flatnonzero(dx >= 0.045)
    if len(jump):
        # A wide riser is handled as a stop even if the next tread is hidden.
        return Terrain("riser", support, float((jump[0] + 1) * cfg.terrain_cell)), surface, strong_drop
    obstacle = corridor & ~surface & (z + base_height >= 0.032) & (z + base_height < 0.45)
    if np.count_nonzero(obstacle) >= 12:
        # Ignore isolated high pixels. The per-frame costmap still sees them.
        yy, xx = y[obstacle], x[obstacle]
        cells, count = np.unique(np.floor(np.c_[xx, yy] / 0.08), axis=0, return_counts=True)
        confirmed = cells[count >= 5, 0]
        if len(confirmed):
            return Terrain("obstacle", support, float(confirmed.min() * 0.08), ramp), surface, strong_drop
    if safe_ramp:
        return Terrain("ramp", continued or support or ramp.start < 0.85, ramp=ramp), surface, strong_drop
    near_floor = np.flatnonzero(np.abs(profile) <= cfg.terrain_floor_band)
    if len(near_floor) >= 3 and np.all(np.diff(near_floor[-3:]) == 1):
        last = (near_floor[-1] + 1) * cfg.terrain_cell
        if 0.7 <= last <= cfg.terrain_range - 0.40 and not np.isfinite(profile[near_floor[-1]+1:]).any():
            seen = h[(h[:, 0] > last + 0.04) & (h[:, 0] < last + 0.48)
                     & (np.abs(h[:, 2]) <= cfg.terrain_floor_band)]
            if len(seen) < 10 or np.ptp(seen[:, 1]) < 0.24:
                return Terrain("unobserved_edge", False, float(last)), surface, strong_drop
    observed_to = 0.0
    if support:
        runs = np.split(near_floor, np.flatnonzero(np.diff(near_floor) != 1) + 1)
        observed_to = max(((run[-1] + 1) * cfg.terrain_cell
                           for run in runs if len(run) >= 2 and run[0] * cfg.terrain_cell < .85), default=0.0)
    return Terrain("clear" if support else "unobserved", support, observed_floor_to=observed_to), surface, strong_drop


class TerrainObserver:
    """Recheck the last supported ramp in the camera's new pose."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.last_ramp = None

    def update(self, points, origin, base_height, pose=None, allow_continuation=True):
        level = None
        previous = None
        if pose is not None:
            orientation, p = pose
            yaw = math.atan2(orientation[1, 0], orientation[0, 0])
            c, s = math.cos(yaw), math.sin(yaw)
            r = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            level = r.T @ orientation
            points = points @ level.T
            origin = origin @ level.T
            pose = (r, p)
        if allow_continuation and pose is not None and self.last_ramp is not None:
            ramp, old_rotation, old_position = self.last_ramp
            translation = (p - old_position) @ old_rotation
            rotation = r.T @ old_rotation
            if abs(translation[1]) < .14 and -.10 <= translation[0] <= .83 and rotation[0, 0] >= .94:
                previous = (ramp, rotation, translation)
            else:
                self.last_ramp = None
        result, surface, edges = assess(points, origin, base_height, self.cfg, previous)
        if (allow_continuation and pose is not None and result.kind == "ramp"
                and (previous is None or result.ramp is not previous[0])):
            self.last_ramp = (result.ramp, *pose)
        if level is not None and len(edges):
            floor = np.column_stack((edges, np.full(len(edges), -base_height)))
            edges = (floor @ level)[:, :2]
        return result, surface, edges


_DEPTH_TOLERANCE_M = .018
SWEEP_PADDING_M = .027  # each side of the footprint tested against depth returns
_TERMINAL_CRAWL_MPS = .018


def _stop_distance(delay, decel):
    """Clearance at which even the terminal crawl must begin its final stop."""
    return _DEPTH_TOLERANCE_M + _TERMINAL_CRAWL_MPS * (delay + _TERMINAL_CRAWL_MPS / (2 * decel))


def braking_limit(distance, cfg, age=0.0):
    """Maximum speed that can stop within distance after sensing/actuation lag."""
    delay = cfg.terrain_latency_s + max(0.0, age)
    decel = cfg.terrain_brake_mps2
    if distance < _stop_distance(delay, decel):
        return 0.0
    # Begin decelerating early enough to hold this command for one sensor
    # update. Near the surface, a shorter positive crawl remains available.
    delay += cfg.terrain_command_period_s
    available = distance - _DEPTH_TOLERANCE_M
    return 2 * available / (delay + math.sqrt(delay**2 + 2 * available / decel))


def forward_limit(kind, hazard_x, blind_x, half_length, cfg, age=0.0):
    """Cap speed before the front of the rover reaches a recorded hazard."""
    if hazard_x is None:
        return cfg.terrain_ramp_speed if kind == "ramp" else math.inf
    stand_off = half_length + cfg.terrain_guard_margin
    if kind in ("drop", "riser", "steep_grade", "leg_like", "obstacle", "unobserved_edge"):
        stand_off = max(stand_off, blind_x + 0.05)
    cap = braking_limit(hazard_x - stand_off, cfg, age)
    return min(cap, cfg.terrain_ramp_speed) if kind == "leg_like" else cap


def swept_limit(points, vx, vy, wz, hx, hy, cfg, age, *, circular=False):
    """Scale a twist against confirmed marks across its braking trajectory."""
    radius = hx if circular else math.hypot(hx, hy)
    speed = math.hypot(vx, vy) + (0.0 if circular else radius * abs(wz))
    if speed <= 1e-6 or not len(points):
        return 1.0
    delay = cfg.terrain_latency_s + max(0.0, age)
    horizon = delay + speed / (2 * cfg.terrain_brake_mps2) + cfg.terrain_command_period_s
    steps = max(3, math.ceil(horizon / .04))
    # At very low requested speeds still sweep the terminal capture distance.
    # Keep the original number of samples as the time horizon increases.
    horizon = max(horizon, (_stop_distance(delay, cfg.terrain_brake_mps2) + .003) / speed)
    nearby = points[np.linalg.norm(points, axis=1) <= radius + speed * horizon + .05]
    if not len(nearby):
        return 1.0

    times = np.linspace(.04, horizon, steps)
    yaw = times * wz
    c, s = np.cos(yaw), np.sin(yaw)
    if abs(wz) > 1e-5:
        a, b = s / wz, (1 - c) / wz
    else:
        a, b = times, np.zeros_like(times)
    x = nearby[:, 0] - (a * vx - b * vy)[:, None]
    y = nearby[:, 1] - (b * vx + a * vy)[:, None]
    # Leave half a voxel for quantized centres. A point already inside the
    # envelope permits separation if the motion does not drive it deeper.
    hx, hy = hx + SWEEP_PADDING_M, hy + SWEEP_PADDING_M
    if circular:
        initial = np.linalg.norm(nearby, axis=1) - hx
        gap = np.hypot(x, y) - hx
    else:
        initial = np.maximum(np.abs(nearby[:, 0]) - hx, np.abs(nearby[:, 1]) - hy)
        gap = np.maximum(np.abs(x * c[:, None] + y * s[:, None]) - hx,
                         np.abs(y * c[:, None] - x * s[:, None]) - hy)
    hit = gap < np.minimum(0.0, initial - .003)
    if not circular:
        # At a corner, the nearest side can dominate the signed gap for the
        # entire motion. Also check entry into the unpadded swept envelope.
        hit |= (initial >= -SWEEP_PADDING_M) & (gap < -SWEEP_PADDING_M)
    hit = np.any(hit, axis=1)
    if not np.any(hit):
        return 1.0
    cap = braking_limit(speed * times[np.flatnonzero(hit)[0]], cfg, age)
    return min(1.0, cap / speed)


def drop_motion_limit(points, vx, vy, wz, radius, cfg, age):
    """Limit motion approaching a confirmed lip using the full tyre sweep."""
    if wz and math.hypot(vx, vy) <= 1e-6:
        # At this centre position an in-place turn could swing a tyre over
        # the lip. A separating translation can still leave the keep-out.
        if np.any(np.linalg.norm(points, axis=1) <= radius + SWEEP_PADDING_M):
            return 0.0
    return swept_limit(points, vx, vy, wz, radius, radius, cfg, age, circular=True)


def wheel_swept_limit(points, vx, vy, wz, wheels, cfg, age, cell_margin=0.0):
    """Brake for marks approached by any steering pivot's moving contact envelope."""
    if not len(points):
        return 1.0
    scale = 1.0
    for wheel in wheels:
        # Enclose the contact offset at any steer angle, including during a
        # steering transition. The envelope mirrors with the symmetric chassis.
        reach = abs(wheel.offset) + cell_margin
        scale = min(scale, swept_limit(points - (wheel.x, wheel.y), vx - wz*wheel.y,
                                       vy + wz*wheel.x, wz, reach, reach, cfg, age, circular=True))
        if scale == 0:
            break
    return scale


class TerrainRelease:
    """Resume gradually after a terrain hold. A lower cap applies immediately."""

    def __init__(self, acceleration=.4):
        self.acceleration = acceleration
        self.previous = math.inf
        self.stamp = -math.inf

    def update(self, demand, allowed, now):
        dt = min(.20, max(0.0, now - self.stamp))
        speed = min(allowed, self.previous + self.acceleration * dt)
        tracking = self.previous < math.inf
        self.previous = speed if speed < demand or (tracking and demand == 0) else math.inf
        self.stamp = now
        return speed


class DropMemory:
    """Anchor confirmed edges in local odometry through the near-camera blind zone."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.points = np.empty((0, 2))

    @staticmethod
    def _frame(pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([x, y]), np.array([[c, -s], [s, c]])

    def observe(self, pose, kind, hazard_x, floor_to=0.0, edge_y=()):
        if pose is None:
            return
        origin, rotation = self._frame(pose)
        if kind == "drop" and hazard_x is not None:
            width = self.cfg.terrain_half_width
            sides = edge_y or (-width, 0.0, width)
            boundary = np.column_stack((np.full(len(sides), hazard_x), sides))
            fixed = boundary @ rotation.T + origin
            if len(self.points):
                near = np.linalg.norm(fixed[:, None, :] - self.points[None, :, :], axis=2).min(axis=1) < .08
                fixed = fixed[~near]
            self.points = np.concatenate([self.points, fixed])[-48:]
        elif kind == "clear" and floor_to > 0:
            relative = (self.points - origin) @ rotation
            reobserved = ((relative[:, 0] >= .45) & (relative[:, 0] <= floor_to - .12)
                          & (np.abs(relative[:, 1]) <= self.cfg.terrain_half_width + 1e-9))
            self.points = self.points[~reobserved]

    def limit(self, pose, vx, vy, blind_x, half_length, half_width, turn_radius=None):
        if pose is None or not len(self.points):
            return math.inf
        origin, rotation = self._frame(pose)
        rel = (self.points - origin) @ rotation
        speed = math.hypot(vx, vy)
        if speed < 1e-6:
            radius = math.hypot(half_length, half_width) if turn_radius is None else turn_radius
            return 0.0 if np.any(np.linalg.norm(rel, axis=1) <= radius) else math.inf
        ux, uy = vx / speed, vy / speed
        along = rel @ [ux, uy]
        across = np.abs(-rel[:, 0] * uy + rel[:, 1] * ux)
        path_half_width = half_width * abs(ux) + half_length * abs(uy)
        in_path = (along >= 0.0) & (across <= path_half_width + .06)
        if not np.any(in_path):
            return math.inf
        reach = half_length * abs(ux) + half_width * abs(uy)
        # A sideways/reverse escape has a visible drop only through the known
        # local map. The camera's forward range applies to forward approaches.
        return forward_limit("drop", float(along[in_path].min()), blind_x if ux > .5 else 0.0,
                             reach, self.cfg)
