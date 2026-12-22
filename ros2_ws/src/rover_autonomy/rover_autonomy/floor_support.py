"""Small ground-evidence patch used by perception and the autonomy selector."""
import math

import numpy as np
from .terrain import TerrainConfig, swept_limit, wheel_swept_limit

UNKNOWN_SPEED = 0.12  # m/s, planar centre velocity during autonomous travel without measured support
FLOOR_MAX_AGE_S = 0.60


def first_floor_range(min_range):
    """Range where native support sampling starts after the optical blind zone."""
    return min_range + 0.05


def build_patch(floor, hazards, origin, cfg, *, ambiguous=None, below=None):
    # Work in a body-fixed Cartesian patch. Three native pixels per cell reject
    # isolated speckle. Resolution also bounds the smallest detectable floor gap.
    resolution = 0.10
    width = max(2, math.ceil(cfg.floor_check_length/resolution))
    half_rows = math.ceil((cfg.corridor_half_width + 0.45)/resolution)
    height = 2*half_rows
    x0, y0 = origin[0] + first_floor_range(cfg.min_range), -half_rows*resolution
    def indices(points):
        xs = np.floor((points[:, 0]-x0)/resolution).astype(int)
        ys = np.floor((points[:, 1]-y0)/resolution).astype(int)
        valid = (xs >= 0) & (xs < width) & (ys >= 0) & (ys < height)
        return ys[valid]*width + xs[valid]
    hits = np.bincount(indices(floor), minlength=width*height)
    grid = np.where(hits >= 3, 0, -1).astype(np.int8)
    if below is not None:
        # A lone reflected ray through measured floor cannot invalidate the
        # patch. A cluster of crossings with more votes than floor is unknown
        # until the lip detector can establish a crest or a physical drop.
        crossings = np.bincount(indices(below), minlength=width*height)
        grid[(crossings >= 3) & (crossings > hits)] = -1
    if ambiguous is not None:
        grid[indices(ambiguous)] = -1
    grid[indices(hazards)] = 100
    return grid.reshape(height, width), float(x0), float(y0), resolution


def forward_unknown_cells(patch, half_width):
    grid, _, y0, res = patch
    first = math.floor((-half_width - y0)/res)
    end = math.ceil((half_width - y0)/res)
    i0, i1 = np.clip([first, end], 0, len(grid))
    outside = (end - first - (i1 - i0))*grid.shape[1]
    return int(outside + np.count_nonzero(grid[i0:i1] != 0))


def _touches_cells(mask, x0, y0, res, dx, dy, c, s, half_length, half_width):
    """Intersect selected cell squares with oriented footprints along this arc."""
    rows, cols = np.nonzero(mask)
    # Neighbouring samples differ by at most 0.4 cells of corner travel.
    # Expand each footprint by half that distance to cover in-between poses.
    hl, hw = half_length + 0.2*res, half_width + 0.2*res
    c, s = c[:, None], s[:, None]
    cell_on_body_axis = 0.5*res*(abs(c) + abs(s))
    for i in range(0, len(rows), 256):
        x = x0 + res*(cols[i:i+256] + 0.5) - dx[:, None]
        y = y0 + res*(rows[i:i+256] + 0.5) - dy[:, None]
        # Separating-axis test on the two grid axes and the two body axes.
        hit = ((abs(x) <= hl*abs(c) + hw*abs(s) + 0.5*res) &
               (abs(y) <= hl*abs(s) + hw*abs(c) + 0.5*res) &
               (abs(c*x + s*y) <= hl + cell_on_body_axis) &
               (abs(-s*x + c*y) <= hw + cell_on_body_axis))
        if np.any(hit):
            return True
    return False


def swept_floor_state(patch, vx, vy, wz, half_length, half_width):
    """Classify the visible strip traversed by the projected constant body twist."""
    grid, x0, y0, res = patch
    rows, cols = grid.shape
    if np.all(grid == -1):
        return "unknown"
    far = x0 + cols*res
    if vx > 0 and vy == 0 and wz == 0:
        i0, i1 = np.clip([math.floor((-half_width-y0)/res), math.ceil((half_width-y0)/res)], 0, rows)
        if np.any(grid[i0:i1] == 100):
            return "hazard"
        if np.any(grid[i0:i1] == 50):
            return "crest"
        return "unknown" if forward_unknown_cells(patch, half_width) else "clear"
    speed = math.hypot(vx, vy)
    speed_bound = speed + abs(wz)*math.hypot(half_length, half_width)
    if speed_bound == 0:
        return "unknown"
    dt = res*0.4/speed_bound
    # Beyond the next quarter turn or two patch ranges the current view cannot
    # certify the intended route. The next camera frame evaluates a new sweep.
    horizon = min(255*dt, 2*far/speed if speed else math.inf,
                  math.pi/(2*abs(wz)) if wz else math.inf)
    ts = np.linspace(0, horizon, max(2, math.ceil(horizon/dt)+1))
    yaw = wz*ts
    c, s = np.cos(yaw), np.sin(yaw)
    # Integral of body velocity along a constant-curvature path, also valid at zero yaw.
    mid = yaw/2
    chord = ts*np.sinc(mid/math.pi)
    dx = chord*(vx*np.cos(mid) - vy*np.sin(mid))
    dy = chord*(vx*np.sin(mid) + vy*np.cos(mid))
    edge = np.linspace(-half_width, half_width, max(3, math.ceil(4*half_width/res)+1))
    xs = dx[:, None] + half_length*c[:, None] - edge*s[:, None]
    ys = dy[:, None] + half_length*s[:, None] + edge*c[:, None]
    # Follow the sweep until the rear edge has passed the visible evidence strip.
    rear_x_min = dx - half_length*abs(c) - half_width*abs(s)
    passed = np.flatnonzero(rear_x_min >= far)
    end = int(passed[0])+1 if len(passed) else len(ts)
    trajectory = (dx[:end], dy[:end], c[:end], s[:end], half_length, half_width)
    if _touches_cells(grid == 100, x0, y0, res, *trajectory):
        return "hazard"
    if _touches_cells(grid == 50, x0, y0, res, *trajectory):
        return "crest"
    if vx <= 0 or abs(vy) > vx or abs(wz)*half_width >= vx or not len(passed):
        return "unknown"
    xs, ys = xs[:end], ys[:end]
    within = (xs >= x0) & (xs < far)
    ix = np.floor((xs[within]-x0)/res).astype(int)
    iy = np.floor((ys[within]-y0)/res).astype(int)
    if not len(ix) or np.any((iy < 0) | (iy >= rows)):
        return "unknown"
    # With crab or yaw the leading side can cross a different row from the front
    # edge. Include an unknown row beyond each side of the measured patch.
    unsupported = np.pad(grid != 0, ((1, 1), (0, 0)), constant_values=True)
    return "unknown" if _touches_cells(unsupported, x0, y0-res, res, *trajectory) else "clear"


def swept_floor_observed(patch, vx, vy, wz, half_length, half_width):
    return swept_floor_state(patch, vx, vy, wz, half_length, half_width) == "clear"


def motion_policy(patch, vx, vy, wz, half_length, half_width, *, require_floor=False, unknown_speed=UNKNOWN_SPEED,
                  observation_age=0., braking=None, wheels=()):
    """Return the scale for the entire planar twist and the evidence that selected it."""
    if not math.isfinite(unknown_speed) or unknown_speed <= 0:
        raise ValueError("unknown_floor_speed must be finite and greater than zero")
    if not all(map(math.isfinite, (vx, vy, wz))):
        return 0.0, "invalid"
    if vx == vy == wz == 0:
        return 1.0, "stationary"
    state = "unknown" if patch is None else swept_floor_state(patch, vx, vy, wz, half_length, half_width)
    scale = 1.0
    if patch is not None and (state == "hazard" or wheels):
        # A real obstacle visible 0.9 m ahead should let the planner steer.
        # Bound speed at braking distance. This is also the fallback if only
        # the current patch arrived and its registered guard packet was lost.
        grid, x0, y0, res = patch
        iy, ix = np.nonzero(grid == 100)
        points = np.column_stack((x0+(ix+.5)*res, y0+(iy+.5)*res))
        cfg = braking or TerrainConfig()
        scale = wheel_swept_limit(points, vx, vy, wz, wheels, cfg, observation_age, cell_margin=res/2)
        if state == "hazard":
            scale = min(scale, swept_limit(points, vx, vy, wz, half_length+res/2, half_width+res/2,
                                           cfg, observation_age))
        if scale < 1.0:
            state = "hazard"
        if scale == 0:
            return 0.0, state
        if state == "hazard" and np.any(grid == 50):
            remaining = np.where(grid == 100, -1, grid)
            if swept_floor_state((remaining, x0, y0, res), vx, vy, wz, half_length, half_width) == "crest":
                state = "crest"
    speed = math.hypot(vx, vy)
    # Unknown pixels carry no judgement. A positively seen crest calls for a
    # crawl until its hidden side appears. The legacy floor-support option can
    # request the same crawl elsewhere without blocking wheel translation.
    if speed and (state == "crest" or (state == "unknown" and require_floor)):
        return min(scale, unknown_speed/speed), state
    return scale, state
