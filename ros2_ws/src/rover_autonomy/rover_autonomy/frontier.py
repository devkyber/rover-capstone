"""Frontier detection on an occupancy grid (numpy only, tested without ROS).

A frontier cell is known-free and touches unknown space (4-neighbourhood).
Cells closer than `clearance` to an obstacle are dropped, since the rover
could not stand there. The rest are grouped into 8-connected clusters; each
cluster becomes a candidate goal at the cluster cell nearest its centroid
(always a reachable free cell, unlike the centroid itself).

Grid convention (nav_msgs/OccupancyGrid): row-major data[y, x], -1 unknown,
0..100 occupancy probability, origin = world position of cell (0, 0) corner.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Frontier:
    x: float            # goal, map frame (m)
    y: float
    size: int           # cells
    length: float       # m, size * resolution
    distance: float     # m, straight line from the robot


def _dilate(mask, r):
    if r <= 0:
        return mask
    # Walk from the pole of the discrete disk toward its equator. The
    # horizontal reach never decreases. Reuse it between row offsets for
    # O(r) full-grid operations with exactly the original Euclidean cutoff.
    out = np.zeros_like(mask)
    band = mask
    width = 0
    h, w = mask.shape
    for dy in range(min(r, h - 1), -1, -1):
        reach = min(w - 1, math.isqrt(r*r - dy*dy))
        while width < reach:
            wider = band.copy()
            wider[:, 1:] |= band[:, :-1]
            wider[:, :-1] |= band[:, 1:]
            band = wider
            width += 1
        if dy:
            out[dy:] |= band[:-dy]
            out[:-dy] |= band[dy:]
        else:
            out |= band
    return out


def frontier_mask(grid, free_max=25, occupied_min=65, clearance_cells=0):
    unknown = grid < 0
    free = (grid >= 0) & (grid <= free_max)
    near_unknown = np.zeros_like(unknown)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]
    blocked = _dilate(grid >= occupied_min, clearance_cells)
    return free & near_unknown & ~blocked


def find_frontiers(grid, resolution, origin, robot_xy, min_length=0.4,
                   clearance=0.3, blacklist=(), blacklist_radius=0.6, *,
                   alternate_min_distance=None, failed_centres=(), stalled_at=None):
    """Keep the regular shortlist. During a stall also sample the same
    opening. Failed-centre fallback applies only to an empty shortlist.
    """
    grid = np.asarray(grid)
    mask = frontier_mask(grid, clearance_cells=int(math.ceil(clearance / resolution)))
    seen = np.zeros_like(mask)
    h, w = mask.shape
    ox, oy = origin
    out, alternatives = [], []
    for sy, sx in zip(*np.nonzero(mask)):
        if seen[sy, sx]:
            continue
        cells = []
        q = deque([(sy, sx)])
        seen[sy, sx] = True
        while q:
            cy, cx = q.popleft()
            cells.append((cy, cx))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    ny, nx = cy + dy, cx + dx
                    if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        q.append((ny, nx))
        length = len(cells) * resolution
        if length < min_length:
            continue
        arr = np.array(cells, float)
        cy, cx = arr.mean(axis=0)
        k = int(np.argmin((arr[:, 0] - cy) ** 2 + (arr[:, 1] - cx) ** 2))
        gy, gx = cells[k]
        x = ox + (gx + 0.5) * resolution
        y = oy + (gy + 0.5) * resolution
        # A wide opening can have just one centroid. Offer one distinct
        # free approach on the same boundary before abandoning that branch.
        if (stalled_at is not None and math.dist((x, y), stalled_at[:2]) < blacklist_radius
                and not any(math.dist((x, y), b) < blacklist_radius for b in blacklist)):
            xs = ox + (arr[:, 1] + .5) * resolution
            ys = oy + (arr[:, 0] + .5) * resolution
            distance = np.hypot(xs - robot_xy[0], ys - robot_xy[1])
            usable = np.hypot(xs-stalled_at[0], ys-stalled_at[1]) >= blacklist_radius
            for bx, by in blacklist:
                usable &= np.hypot(xs-bx, ys-by) >= blacklist_radius
            if usable.any():
                i = int(np.argmin(np.where(usable, distance, np.inf)))
                out.append(Frontier(float(xs[i]), float(ys[i]), len(cells), length, float(distance[i])))
        if any(math.hypot(x - bx, y - by) < blacklist_radius for bx, by in blacklist):
            if alternate_min_distance is not None and any(
                    math.hypot(x - bx, y - by) < blacklist_radius for bx, by in failed_centres):
                # Stay in the same opening. Prefer the shortest approach,
                # breaking ties in the original cluster traversal order.
                xs = ox + (arr[:, 1] + 0.5) * resolution
                ys = oy + (arr[:, 0] + 0.5) * resolution
                distance = np.hypot(xs - robot_xy[0], ys - robot_xy[1])
                usable = distance > alternate_min_distance
                for bx, by in blacklist:
                    usable &= np.hypot(xs - bx, ys - by) >= blacklist_radius
                if usable.any():
                    i = int(np.argmin(np.where(usable, distance, np.inf)))
                    alternatives.append(Frontier(float(xs[i]), float(ys[i]), len(cells),
                                                 length, float(distance[i])))
            continue
        out.append(Frontier(x, y, len(cells), length,
                            math.hypot(x - robot_xy[0], y - robot_xy[1])))
    return out or alternatives


@dataclass(frozen=True)
class Passage:
    leg: tuple
    handoff: float
    aligned: bool


def obstructed_leg(pose, goal, plan, samples, now, stamp, clearance):
    """Suggest a different first leg for persistent points on the live path.

    Never insert these sparse observations in a map. Even a retained point
    can veto motion downstream, so rank an alternate approach before contact.
    """
    if not plan or len(samples) < 3 or not .0 <= now-plan[0] <= .65:
        return None
    path = plan[1]
    if (len(path) < 2 or math.dist(path[0], pose[:2]) > .25
            or math.dist(path[-1], goal[:2]) > .10):
        return None
    a,b,c = samples[-3:]
    if not (-.05 <= stamp-c[0] < .35 and .04 <= c[0]-b[0] < .23
            and .04 <= b[0]-a[0] < .23 and stamp-a[0] < .62):
        return None
    origin = np.asarray(pose[:2])
    delta = np.asarray(path)-origin
    far = np.flatnonzero(np.linalg.norm(delta, axis=1) >= .45)
    if not len(far):
        return None
    u = delta[far[0]] / np.linalg.norm(delta[far[0]])
    if u @ np.array([math.cos(pose[2]), math.sin(pose[2])]) < .85:
        return None
    # Stay inside the intended line. A parallel wall is not a blockage.
    offset = c[1]-origin
    along, side = offset@u, offset@np.array([-u[1],u[0]])
    mask = ((along > clearance) & (along < min(.85, math.dist(goal[:2], origin)))
            & (abs(side) < .55*clearance))
    for point in c[1][mask]:
        if all(np.any(np.linalg.norm(prior-point, axis=1) < .075) for _,prior in (a,b)):
            return tuple(origin+.8*u)
    return None


def following_detour(plan, pose, goal, now):
    """A recent planned bend should get a chance before another preemption."""
    if plan is None:
        return False
    stamp, path = plan
    if (not 0. <= now-stamp < .75 or len(path) < 2
            or math.dist(pose[:2], path[0]) > .25 or math.dist(goal[:2], path[-1]) > .10):
        return False
    x, y = pose[:2]
    bearing = math.atan2(goal[1]-y, goal[0]-x)
    for px, py in path:
        if math.hypot(px-x, py-y) >= .50:
            return math.cos(math.atan2(py-y, px-x)-bearing) < .80
    return False


def approach_grid(base, samples, now):
    """Short-lived depth evidence for waypoint ranking only, in map coordinates."""
    grid, res, origin = base
    if len(samples) < 2 or not 0. < res <= .15:
        return base
    (t0, prior), (t1, current) = samples[-2:]
    if not (now-.55 <= t0 < t1 <= now+.05 and t1 >= now-.35 and .04 <= t1-t0 <= .25):
        return base

    def indices(points):
        cells = np.floor((points-origin)/res)
        ok = ((cells[:,0] >= 0) & (cells[:,0] < grid.shape[1])
              & (cells[:,1] >= 0) & (cells[:,1] < grid.shape[0]))
        return cells[ok].astype(int).T

    # Require support across exposures and a distinct neighbouring cell
    # in the latest one. Never grow marks or modify the underlying map.
    x, y = indices(current)
    a, b = indices(prior)
    if not len(a) or not len(x):
        return base
    def neighbours(cols, rows):
        support = np.zeros((grid.shape[0]+2, grid.shape[1]+2), np.uint8)
        support[rows+1, cols+1] = 1
        return sum(support[y+j, x+i] for j in range(3) for i in range(3))
    supported = (neighbours(a,b) >= 1) & (neighbours(x,y) >= 2)
    if not supported.any():
        return base
    copy = grid.copy()
    copy[y[supported], x[supported]] = 100
    return copy, res, origin


def repeated_approach(pose, point, failed):
    """Different-length waypoints down the same failed lane are one attempt."""
    x, y = pose[:2]
    direction = math.atan2(point[1]-y, point[0]-x)
    return any(math.dist(point[:2], old) < .30 or
               math.cos(direction-math.atan2(old[1]-y, old[0]-x)) > .90
               for old in failed)


def passage_leg(grid, res, origin, pose, target, clearance):
    plan = passage_plan(grid, res, origin, pose, target, clearance)
    return plan.leg if plan else None


def passage_plan(grid, res, origin, pose, target, clearance):
    """Aim beyond a pair of jambs, so the controller lines up before the gap."""
    p = np.asarray(pose[:2])
    goal = np.asarray(target[:2])
    distance = np.linalg.norm(goal-p)
    if distance < 1.2 or not 0 < res <= .15:
        return None
    height, width = grid.shape
    col, row = np.floor((p-origin)/res).astype(int)
    reach = math.ceil((2.5+clearance)/res)
    x0, y0 = max(0,col-reach), max(0,row-reach)
    walls = np.argwhere(grid[y0:row+reach+1,x0:col+reach+1] >= 65)[:,::-1]
    if len(walls)<2:
        return None
    walls = (walls+[x0+.5,y0+.5])*res+origin-p
    pad = clearance+res/math.sqrt(2)
    bearing = math.atan2(*(goal-p)[::-1])
    best = None
    # Include straight ahead, and keep both sides symmetric.
    for angle in bearing+np.radians(np.arange(-50,51,2)):
        u = np.array([math.cos(angle),math.sin(angle)])
        v = np.array([-u[1],u[0]])
        along, side = walls@u, walls@v
        near = (along>.08)&(along<1.50)
        left, right = np.flatnonzero(near & (side>0)), np.flatnonzero(near & (side<=0))
        if not len(left) or not len(right):
            continue
        i, j = left[np.argmin(side[left])], right[np.argmax(side[right])]
        gap = side[i]-side[j]
        offset = (side[i]+side[j])/2
        if not 2*pad <= gap <= 1.18 or abs(offset)>.32 or abs(along[i]-along[j])>.55:
            continue
        end = max(along[i],along[j])+.43
        start = max(.0,min(along[i],along[j])-.26)
        # Check the whole centred crossing, including any obstacle past
        # the doorway. Nav2 still plans the approach from the live pose.
        gaps = np.hypot(side-offset, along-np.clip(along,start,end))
        if gaps.min() < pad:
            continue
        line = p+offset*v + np.linspace(start,end,math.ceil((end-start)*2/res)+1)[:,None]*u
        x,y = np.floor((line-origin)/res).astype(int).T
        if (x.min()<0 or x.max()>=width or y.min()<0 or y.max()>=height
                or not ((grid[y,x]>=0)&(grid[y,x]<=25)).all()):
            continue
        endpoint = line[-1]
        gain = distance-np.linalg.norm(goal-endpoint)
        if gain < .45:
            continue
        score = 3*gaps.min() + .4*gain - abs(offset) - .28*abs(angle-bearing)
        if best is None or score>best[0]:
            best = score, angle, offset, end, u, v
    if best is None:
        return None
    _, angle, offset, end, u, v = best
    endpoint = p + offset*v + end*u

    def known_lane(a, b):
        vector = b-a
        length = np.linalg.norm(vector)
        if length < res:
            return False
        unit = vector/length
        relative = walls+p-a
        nearest = np.clip(relative@unit, 0., length)[:, None]*unit
        if np.min(np.linalg.norm(relative-nearest, axis=1)) < pad:
            return False
        line = np.linspace(a, b, math.ceil(2*length/res)+1)
        x,y = np.floor((line-origin)/res).astype(int).T
        return bool(x.min()>=0 and x.max()<width and y.min()>=0 and y.max()<height
                    and ((grid[y,x]>=0)&(grid[y,x]<=25)).all())

    # A moving rover already on the clear centre line needs no intermediate
    # goal. Keep checking for a stall; an aligned pose alone is not progress.
    straight = p + end*(goal-p)/distance
    aligned = (np.linalg.norm(endpoint-straight) <= .06
               and abs(math.remainder(pose[2]-bearing, math.tau)) < .20
               and known_lane(p, straight))

    # Place the speed controller's 35 cm approach zone beyond the opening.
    # Only extend into observed free space, without overshooting a close
    # destination or pushing a bend into the next obstacle.
    handoff = .17
    extended = endpoint + .40*u
    if (float((goal-extended)@u) >= .15 and known_lane(endpoint, extended)
            and known_lane(p, extended)):
        endpoint = extended
        # At handoff the centre has cleared the far obstacle by >= 43 cm.
        handoff = .40
    return Passage((float(endpoint[0]),float(endpoint[1]),float(angle)), handoff, aligned)


def side_approach(grid, resolution, origin, robot_xy, target, clearance, tried=(), avoid=(),
                  *, early=False, failed=()):
    """Sample short, known-free approaches on both sides of a blocked line.

    This selects a Nav2 goal only. Prefer progress, a clear centre line
    and an endpoint away from measured walls, even at the map boundary.
    """
    p, goal = np.array(robot_xy[:2]), np.array(target[:2])
    distance = np.linalg.norm(goal-p)
    if not np.isfinite(distance) or distance < .8 or not 0 < resolution <= .25:
        return None
    grid = np.asarray(grid)
    h, w = grid.shape
    ox, oy = origin
    facing = math.atan2(goal[1]-p[1], goal[0]-p[0])
    best = None
    # Score the bottleneck of the whole approach, not just its endpoint.
    # A narrow diagonal doorway can lie between two coarse steering rays.
    radius = math.ceil((.8+clearance+.25)/resolution)
    cx, cy = np.floor((p-origin)/resolution).astype(int)
    if not (0 <= cx < w and 0 <= cy < h):
        return None
    left, bottom = max(0, cx-radius), max(0, cy-radius)
    yy, xx = np.nonzero(grid[bottom:cy+radius+1, left:cx+radius+1] >= 65)
    walls = np.column_stack((ox+(xx+left+.5)*resolution, oy+(yy+bottom+.5)*resolution))
    initial = np.linalg.norm(walls-p, axis=1)
    required = np.minimum(initial, clearance)
    if early:
        # A nearby wall on the direct approach, not just a long-range
        # bearing change. Compare both sides at equal lookahead.
        if distance < 1.2 or not len(walls):
            return None
        forward = (goal-p)/distance
        along = (walls-p) @ forward
        front = np.linalg.norm(walls-p-np.clip(along, 0., .8)[:, None]*forward, axis=1)
        if not np.any((front < clearance+resolution) & (initial-front > .06)):
            return None
    for offset in range(10, 111, 2):
        for sign in (1, -1):
            if sign in tried:
                continue
            a = facing+math.radians(sign*offset)
            direction = np.array([math.cos(a), math.sin(a)])
            along = (walls-p) @ direction
            lateral = abs((walls-p) @ [-direction[1], direction[0]])
            for length in ((.8,) if early else (.8, .65, .5, .4)):
                q = p+length*direction
                if (any(math.dist(q, previous) < .3 for previous in avoid)
                        or (failed and repeated_approach(robot_xy, q, failed))):
                    continue
                gain = distance-np.linalg.norm(goal-q)
                if gain < -.30 or length*math.sin(math.radians(offset)) < .15:
                    continue
                if early and (gain < .15 or offset < 18):
                    continue
                gaps = np.hypot(lateral, along-np.clip(along, 0., length))
                # The minimum includes the start. An already-close cell
                # must not invalidate every candidate departing from it.
                if np.any(gaps < required-1.e-9):
                    continue
                if early and gaps.min() < front.min()+.07:
                    continue
                bottleneck = gaps.min(initial=clearance+.25)
                path = np.linspace(p, q, math.ceil(length*2/resolution)+1)
                x, y = np.floor((path-(ox, oy))/resolution).astype(int).T
                if x.min() < 0 or y.min() < 0 or x.max() >= w or y.max() >= h:
                    continue
                if not ((grid[y, x] >= 0) & (grid[y, x] <= 25)).all():
                    continue
                wall = np.hypot(lateral, along-length).min(initial=clearance+.25)
                if wall < clearance+resolution/math.sqrt(2):
                    continue
                turn = abs(math.remainder(a-robot_xy[2], math.tau))
                # When exits have similar clearance, carry forward motion
                # through the detour instead of stopping for a lateral step.
                score = gain + 3.*bottleneck + .35*wall - .12*turn
                if gain > .02:
                    score += .25*max(0., math.cos(turn))**3
                if gain < .02:
                    score -= 1.
                if best is None or score > best[0]:
                    best = score, (float(q[0]), float(q[1])), sign
    return best[1:] if best else None


def choose(frontiers, gain=1.0, previous=None, hysteresis=0.5):
    """Lowest cost = distance - gain * length; keeps the previous target unless a
    candidate is clearly better (avoids flip-flopping between two frontiers)."""
    if not frontiers:
        return None
    def cost(f):
        return f.distance - gain * min(f.length, 3.0)
    best = min(frontiers, key=cost)
    if previous is not None:
        same = [f for f in frontiers if math.hypot(f.x - previous[0], f.y - previous[1]) < 0.5]
        if same and cost(same[0]) - cost(best) < hysteresis:
            return same[0]
    return best


class ExploreProgress:
    """Track translation across Nav2 preemptions, including side waypoints."""
    def __init__(self):
        self.samples = deque(maxlen=48)
        self.dispatches = deque(maxlen=24)
        self.churning = False
        self.exits = []
        self.approach = None
        self.held = []
        self.last_change = -math.inf

    def dispatch(self, t, pose, goal):
        xy = tuple(goal[:2])
        self.dispatches.append((t, xy))
        self.approach = xy, math.dist(pose[:2], xy), t, t

    def committed(self, t, pose, goal, grid, resolution, origin):
        """A moving frontier often merges into another branch mid-approach."""
        if self.approach is None or tuple(goal) != self.approach[0]:
            return False
        xy, best, since, began = self.approach
        distance = math.dist(pose[:2], xy)
        if distance < best-.04:
            self.approach = xy, distance, t, began
            since = t
        if (distance > 3. and t-began > 3.) or t-since > 2.5 or t-began > 48.:
            return False
        x, y = np.floor((np.asarray(xy)-origin)/resolution).astype(int)
        if not (0 <= y < grid.shape[0] and 0 <= x < grid.shape[1] and 0 <= grid[y, x] <= 25):
            return False
        r = math.ceil(.25/resolution)
        return not (grid[max(0,y-r):y+r+1, max(0,x-r):x+r+1] >= 65).any()

    def observe(self, t, pose):
        xy = tuple(pose[:2])
        if self.samples:
            when, prev = self.samples[-1]
            if not 0 <= t-when <= 2. or math.dist(prev, xy) > .6:
                self.samples.clear()
                self.dispatches.clear()
                self.exits.clear()
                self.churning = False
                self.approach = None
                self.held.clear()
        self.samples.append((t, xy))
        self.held = [(end, point) for end, point in self.held if end > t]
        self.exits = [(end, point) for end, point in self.exits if end > t]
        if t-self.last_change < (12. if self.exits else 7.):
            return False
        # Count side trips and goal churn together. Progress on a physical
        # route survives preemption, while alternating short goals do not.
        window = [(s, p) for s, p in self.samples if t-s <= 16.]
        sends = [p for s, p in self.dispatches if t-s <= 16.]
        self.churning = (len(sends) >= 4 and t-window[0][0] >= 12.
                and math.dist(window[0][1], xy) < .42
                and max(math.dist(p, xy) for _, p in window) < .85)
        if self.churning:
            return True
        # A small excursion followed by a return is still a stall. Delay a
        # switch while actually translating instead of counting steering yaw.
        recent = [(s, p) for s, p in self.samples if t-s <= 9.]
        if not recent or t-recent[0][0] < 7.:
            return False
        short = [p for s,p in recent if t-s <= 1.5]
        return (math.dist(short[0], xy) < .10 and
                max(math.dist(p, xy) for _,p in recent) < .34)

    def defer(self, t, point):
        self.held.append((t+24., tuple(point[:2])))
        self.last_change = t


def open_exit(grid, res, origin, pose, toward, clearance, tried):
    """Look along known-free rays for a local exit, independent of centroid IDs."""
    p = np.array(pose[:2])
    angles = pose[2] + np.arange(40)*math.tau/40
    rays = np.stack((np.cos(angles), np.sin(angles)), axis=1)
    steps = np.arange(res/2, 1.31, res/2)
    xy = p + rays[:,None,:]*steps[None,:,None]
    x, y = np.floor((xy-origin)/res).astype(int).transpose(2, 0, 1)
    good = (x>=0)&(x<grid.shape[1])&(y>=0)&(y<grid.shape[0])
    x, y = x.clip(0,grid.shape[1]-1), y.clip(0,grid.shape[0]-1)
    good &= (grid[y,x]>=0)&(grid[y,x]<=25)
    wall = grid >= 65
    good &= ~_dilate(wall, math.ceil(clearance/res))[y,x]
    valid = np.logical_and.accumulate(good, axis=1)
    for _, previous in tried:
        valid &= np.linalg.norm(xy-previous, axis=2) > .65
    valid &= steps >= .72
    if not valid.any():
        return None
    wider = ~_dilate(wall, math.ceil((clearance+.15)/res))[y,x]
    target = np.asarray(toward[:2])-p
    alignment = (rays @ target)/max(.01, np.linalg.norm(target))
    score = steps + .5*wider + .4*alignment[:,None] + .25*np.cos(angles[:,None]-pose[2])
    i, j = np.unravel_index(np.argmax(np.where(valid,score,-np.inf)), score.shape)
    return tuple(map(float, xy[i,j]))


def unknown_gain(grid, resolution, origin, candidate):
    """Fraction of a local disk that can reveal unknown cells before a wall."""
    # Uniform angles, radial area weights. Map edges are unexplored.
    steps = np.arange(resolution, 1.25+resolution/2, resolution)
    if not len(steps):
        return 0.
    angles = np.arange(48)*(math.tau/48.)
    x = np.floor((candidate.x-origin[0]+np.outer(np.cos(angles), steps))/resolution).astype(int)
    y = np.floor((candidate.y-origin[1]+np.outer(np.sin(angles), steps))/resolution).astype(int)
    h,w = grid.shape
    valid = (x>=0)&(x<w)&(y>=0)&(y<h)
    values = np.full(x.shape, -1, dtype=np.int16)
    values[valid] = grid[y[valid], x[valid]]
    open_ray = np.logical_and.accumulate(values < 65, axis=1)
    return float((((values<0)&open_ray)*steps).sum()/(len(angles)*steps.sum()))


def connected_candidates(grid, resolution, origin, pose, pool, *, component=None):
    """Prefer connected branches with space, falling back to narrow routes.

    Run-length flood fill for scoring only. No writes to the map or Nav2.
    """
    x,y = np.floor((np.asarray(pose[:2])-origin)/resolution).astype(int)
    height,width = grid.shape
    if not (0<=x<width and 0<=y<height):
        return pool
    free = (grid>=0)&(grid<=25)
    for radius in (int(.25/resolution),0):
        open_cells = free & ~_dilate(grid>=65,radius)
        if not open_cells[y,x]:
            continue
        seen = np.zeros_like(free)
        queue = [(y,x)]
        while queue:
            row,col = queue.pop()
            if seen[row,col]:
                continue
            indices = np.flatnonzero(~open_cells[row])
            split = np.searchsorted(indices,col)
            lo = indices[split-1]+1 if split else 0
            hi = indices[split] if split<len(indices) else width
            seen[row,lo:hi] = True
            for adj in (row-1,row+1):
                if 0<=adj<height:
                    valid = open_cells[adj,lo:hi]&~seen[adj,lo:hi]
                    starts = valid.copy()
                    starts[1:] &= ~valid[:-1]
                    for i in np.flatnonzero(starts):
                        queue.append((adj,lo+i))
        reachable = []
        for f in pool:
            cx,cy = np.floor((np.array([f.x,f.y])-origin)/resolution).astype(int)
            if 0<=cx<width and 0<=cy<height and seen[cy,cx]:
                reachable.append(f)
        if reachable:
            if component is not None:
                component.append(seen)
            return reachable
    return pool


def choose_exploration(frontiers, grid, resolution, origin, pose, trail, gain=1.,
                       previous=None, held=(), reach=.5, *, home=None, clearance=.3,
                       stalled_at=None, grade_heading=None):
    """Prefer new branches along recent travel while retaining dead-end exits.

    These scores only select known-free frontier goals. Nav2 checks the route.
    The approach vector comes from the driven trail, never a spin in place.
    """
    if not frontiers:
        return None
    p = np.array(pose[:2],float)
    remaining = [f for f in frontiers if f.distance > reach]
    pool = remaining or frontiers
    # Check connectivity before excluding a recently attempted direction.
    # Otherwise an isolated centroid can win solely because it is different.
    component = []
    connected = connected_candidates(grid, resolution, origin, pose, pool, component=component)
    if home is not None and component:
        connected = approach_frontiers(grid, resolution, origin, pose, pool,
                                       connected, home, clearance, component[0])
    if stalled_at is not None:
        # Measure connectivity with the original opening still present. Removing
        # its whole neighbourhood first can silently select a much narrower
        # component (or even an island) behind the robot.
        if not component:
            return None
        connected = [f for f in connected
                     if math.dist((f.x, f.y), stalled_at[:2]) >= .6 and f.distance > reach]
        if not connected:
            return None
    fresh = [f for f in connected if all(math.dist((f.x, f.y), v) >= .9 for v in held)]
    if stalled_at is not None and not fresh:
        # No new approach. Leave the ordinary progress deadline in charge
        # instead of alternating the last two targets and resetting it.
        return None
    pool = fresh or connected
    path = np.asarray(trail, dtype=float).reshape(-1,2)
    if not len(path):
        if home is None:
            return choose(pool, gain, previous)
        path = p[None, :]
    delta = p-path
    lengths = np.linalg.norm(delta,axis=1)
    ids = np.flatnonzero((lengths>=.85)&(lengths<=2.5))
    course = delta[ids[-1]]/lengths[ids[-1]] if len(ids) else None

    def score(f):
        target = np.array([f.x,f.y])
        novelty = min(1.,float(np.min(np.linalg.norm(path-target,axis=1)))/1.5)
        ahead = 0. if course is None else float((target-p)@course)/max(.01,f.distance)
        width = min(f.length,2.5)
        unknown = unknown_gain(grid,resolution,origin,f)
        # Discount the total cost of long corridors without committing
        # indefinitely to a distant target behind the robot.
        cost = .8*f.distance - gain*(.65*width + 3.*unknown + novelty) - 2.1*ahead
        if home is not None:
            # Returning a short way around a wall is useful. Returning down
            # a covered corridor while another branch extends it is costly.
            radial = math.dist(target, home[:2]) - math.dist(p, home[:2])
            span = min(f.distance, 3.)
            samples = p + np.linspace(.2, 1., 7)[:, None]*(target-p)*span/max(.01, f.distance)
            overlap = (np.linalg.norm(samples[:, None]-path, axis=2).min(axis=1) < .45).mean()
            cost += 2.5*overlap - 1.25*max(-3., min(5., radial))
            if course is None:
                cost -= .75*math.cos(math.atan2(target[1]-p[1], target[0]-p[0])-pose[2])
        if grade_heading is not None and component and stalled_at is None:
            # Stay aligned through a measured grade. This cannot add
            # candidates or make unknown terrain traversable.
            bearing = math.atan2(target[1]-p[1], target[0]-p[0])
            cost += 5.*(1.-math.cos(bearing-grade_heading))
        if previous is not None and math.dist(previous[:2],target)<.5:
            cost -= .45
        return cost
    return min(pool,key=score)


def approach_frontiers(grid, resolution, origin, pose, pool, connected, home, clearance, seen):
    """Find a reachable observation point on our side of a drifting frontier.

    A single unknown gap can disconnect the centroid of a distant opening.
    Sample known-free points back toward the vehicle, never through a wall.
    The actual route and the swept vehicle remain checked downstream.
    """
    if connected is pool or len(connected) == len(pool):
        return connected
    p = np.asarray(pose[:2])
    blocked = _dilate(grid >= 65, math.ceil(clearance/resolution))
    height, width = grid.shape
    probes = []
    for f in pool:
        target = np.array([f.x, f.y])
        if (f in connected or f.distance < 1.5 or
                math.dist(target, home[:2]) <= math.dist(p, home[:2]) + .5):
            continue
        for d in np.arange(resolution, min(1., f.distance-.8), resolution):
            q = target + d*(p-target)/f.distance
            x, y = np.floor((q-origin)/resolution).astype(int)
            if not (0 <= x < width and 0 <= y < height) or grid[y, x] >= 65:
                break
            if seen[y, x] and not blocked[y, x]:
                probes.append(Frontier(float(q[0]), float(q[1]), f.size, f.length, f.distance-d))
                break
    return connected + probes
