"""One shortest-path tree for navigation, frontier selection and return."""
import numpy as np
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from . import native
from .front import TURN_RELEASE, TURN_START, pivot_radius
from .mapping import RES, cell, metric, rotate


LOOKAHEAD = .47
DROP_CLEARANCE = .43
SIDE_SWEEP_BUDGET = 6
FIRST_SWEEP_BUDGET = 8


def search(cost, start):
    valid = np.isfinite(cost)
    src, dst, weights = [], [], []
    ids = np.arange(cost.size).reshape(cost.shape)
    for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
        a = np.s_[:len(cost)-dx, max(0, -dy):cost.shape[1]-max(0, dy)]
        b = np.s_[dx:, max(0, dy):cost.shape[1]+min(0, dy)]
        good = valid[a] & valid[b]
        if dx and dy:
            good &= valid[a[0], b[1]] & valid[b[0], a[1]]
        src.append(ids[a][good])
        dst.append(ids[b][good])
        weights.append((cost[a][good]+cost[b][good]) * (.5*RES*np.hypot(dx, dy)))
    graph = csr_matrix((np.concatenate(weights), (np.concatenate(src), np.concatenate(dst))),
                       shape=(cost.size, cost.size))
    dist, parent = dijkstra(graph, directed=False, indices=ids[tuple(start)], return_predecessors=True)
    return dist.reshape(cost.shape), parent


def unvisited_space(seen, walls, offset, dist, visits, avoid, previous):
    """Pick an open viewpoint behind a constriction before chasing scan edges.

    Unknown cells bound the visible space. Shrinking that space separates
    rooms connected by narrow entrances. This is only a viewpoint search.
    The original guarded shortest-path tree determines reachability.
    """
    clearance = native.distance(walls | ~seen) * RES
    labels, count = ndi.label(clearance >= .50)
    if not count:
        return None
    # A glance through a door can clear every frontier in the room. Keep
    # going until the vehicle itself has room to turn clear of the jamb.
    peaks = ndi.maximum(clearance, labels, index=np.arange(count + 1))
    path = cell(visits) - offset
    path = path[((path >= 0) & (path < labels.shape)).all(axis=1)]
    traversed = labels[tuple(path.T)]
    inside = clearance[tuple(path.T)] >= np.minimum(.80, peaks[traversed] - RES)
    eligible = np.ones(count + 1, dtype=bool)
    eligible[0] = False
    eligible[traversed[inside]] = False
    if not eligible.any():
        return None
    maxima = ndi.maximum_filter(clearance, size=11)
    i, j = np.nonzero(eligible[labels] & np.isfinite(dist) & (clearance == maxima))
    if not len(i):
        return None
    points = metric(np.column_stack((i, j)) + offset)
    score = dist[i, j] - np.minimum(1., clearance[i, j])
    nearby = cKDTree(np.vstack([*visits, *avoid])).query(points)[0]
    score[nearby < .65] = np.inf
    if previous is not None:
        score[np.linalg.norm(points-previous, axis=1) < 1.] -= 2.
    best = np.argmin(score)
    if not np.isfinite(score[best]):
        return None
    return np.ravel_multi_index((i[best], j[best]), dist.shape)


class Viewpoint:
    """One bounded look through an opening with visible but disconnected floor."""

    def __init__(self):
        self.aim = self.position = self.started = self.aligned = None
        self.observed = []
        self.arrival = .18

    def select(self, data, walls, dist, clearance, offset, visits, avoid, gap, pose, minimum=.315):
        prior = self.position
        self.position = self.aim = None
        # Only the connected tree supplies destinations. A patch beyond a
        # pinch point is an optical target, never a shortcut in that tree.
        labels, n = ndi.label((data < 0) & ~np.isfinite(dist) & (clearance >= minimum))
        if not n:
            return None
        size = np.bincount(labels.ravel())
        near = (data < 0) & np.isfinite(dist) & (clearance >= .42)
        if gap is not None:
            near &= gap > .82
        ij = np.argwhere(near)
        if not len(ij):
            return None
        xy = metric(ij+offset)
        spacing = cKDTree(visits).query(xy)[0]
        fresh = spacing >= .45
        if prior is not None:
            fresh |= np.linalg.norm(xy-prior, axis=1) < .15
        # A short straight observation can reveal the other side of a
        # pinch. Prefer ordinary viewpoints. Only relax visit spacing,
        # never clearance, connectivity or the measured sightline.
        local = rotate(xy-pose[:2], -pose[2])
        short = ((spacing >= 2.5*RES) & (local[:, 0] > 0.) & (local[:, 0] < .45)
                 & (abs(local[:, 1]) <= RES/2)
                 & (dist[tuple(ij.T)] <= local[:, 0]+RES/2))
        eligible = fresh | short
        if len(avoid):
            eligible &= cKDTree(avoid).query(xy)[0] >= .65
        short_indices = np.flatnonzero(eligible & short)
        visible = (data < 0) & ~walls
        along = np.linspace(0., 1., 50)[None, :, None]
        best = (3, np.inf)
        for k in np.argsort(-size)[:12]:
            if not k or size[k] < 48:
                continue
            region = np.argwhere(labels == k)
            centre = region.mean(axis=0)
            delta = np.linalg.norm(region-centre, axis=1)
            focus = region[delta.argmin()]
            # The centroid can straddle an occlusion as a single grid
            # cell changes. Try its immediate neighbours in the SAME
            # component, only from the bounded short approach candidates.
            choices = [focus]
            if len(short_indices):
                neighbours = np.flatnonzero(np.max(abs(region-focus), axis=1) == 1)
                choices.extend(region[neighbours[np.argsort(delta[neighbours])]])
            for i, target in enumerate(choices):
                aim = metric(target+offset)
                if any(np.linalg.norm(aim-old) < .7 for old in self.observed):
                    continue
                r = np.linalg.norm(xy-aim, axis=1)
                candidates = short_indices if i else np.flatnonzero(eligible)
                sel = candidates[(r[candidates] > .55) & (r[candidates] < 1.65)]
                if not len(sel):
                    continue
                ray = np.rint(ij[sel, None, :] + along*(target-ij[sel, None, :])).astype(int)
                clear = visible[tuple(ray.T)]
                ok = sel[clear.all(axis=0)]
                if len(ok):
                    break
            else:
                continue
            at = tuple(ij[ok].T)
            # A rearward view would require turning the whole chassis. Prefer
            # openings already within reach of the forward depth camera.
            forward = np.array([np.cos(pose[2]), np.sin(pose[2])])
            alignment = ((aim-xy[ok]) @ forward)/r[ok]
            score = .3*dist[at] + r[ok] - .3*clearance[at] + .8*(1.-alignment)
            if prior is not None:
                score -= .6*(np.linalg.norm(xy[ok]-prior, axis=1) < .15)
            # Prefer a larger change of view when available. Positions
            # three to five cells away are useful in a confined entrance.
            tier = np.where(fresh[ok], 0, np.where(spacing[ok] >= .30-RES/2, 1, 2))
            i = np.lexsort((score, tier))[0]
            rank = (tier[i], score[i])
            if rank < best:
                best = rank
                self.position, self.aim = xy[ok[i]], aim
        if self.position is not None:
            # Keep a fixed arrival tolerance on replans. Otherwise a 15 cm
            # observation would be considered reached before moving at all.
            if prior is None or np.linalg.norm(self.position-prior) >= RES/2:
                self.arrival = min(.18, np.linalg.norm(self.position-pose[:2])/2)
            return np.ravel_multi_index(tuple(cell(self.position)-offset), data.shape)
        return None

    def turn(self, pose, now, turn_room=True):
        if self.position is None or np.linalg.norm(pose[:2]-self.position) > self.arrival:
            self.started = self.aligned = None
            return None
        if self.started is None:
            self.started = now
        dx, dy = self.aim - pose[:2]
        error = (np.arctan2(dy, dx) - pose[2] + np.pi) % (2*np.pi) - np.pi
        if abs(error) > .14:
            self.aligned = None
        elif self.aligned is None:
            self.aligned = now
        if ((not turn_room and abs(error) > .45) or now-self.started >= 5.
                or (self.aligned is not None and now-self.aligned >= .6)):
            self.observed.append(self.aim)
            self.started = self.aligned = self.aim = self.position = None
            return 0.
        return 0. if self.aligned is not None else float(np.clip(error, -.45, .45))


def social_cost(cost, pose, people, offset):
    """Price a crossing ahead more than trailing space, preserving every exclusion."""
    # Analytic cost layer, inspired by doi:10.1007/s12369-026-01384-0.
    for xy, v in people:
        speed = np.linalg.norm(v)
        if speed < .13:
            continue
        center = cell(pose[:2]+rotate(xy, pose[2]))-offset
        direction = rotate(v, pose[2])/speed
        length = min(1.65, 1.5*speed)
        radius = int(np.ceil((length+1.)/RES))
        lo = np.maximum(0, center-radius)
        hi = np.minimum(cost.shape, center+radius+1)
        if (lo >= hi).any():
            continue
        x, y = np.ogrid[lo[0]:hi[0], lo[1]:hi[1]]
        x, y = (x-center[0])*RES, (y-center[1])*RES
        ahead = x*direction[0] + y*direction[1]
        across = x*direction[1] - y*direction[0]
        gap = np.hypot(across, ahead - np.clip(ahead, 0., length))
        cost[lo[0]:hi[0], lo[1]:hi[1]] += 16.*np.maximum(0., 1.-gap)**2


def route_to(node, parent, shape, offset):
    chain = []
    while node >= 0:
        chain.append(node)
        node = parent[node]
    return metric(np.column_stack(np.unravel_index(chain[::-1], shape))+offset)


def pursuit_points(roots, pose, offset, shape, parent):
    # Trace the tree in parallel. Each candidate keeps its first pursuit
    # point from the start, which can be on the other side of a jamb.
    pursuit = roots.copy()
    nodes = roots.copy()
    active = np.arange(len(nodes))
    while len(active):
        here = nodes[active]
        delta = metric(np.column_stack(np.unravel_index(here, shape))+offset)-pose[:2]
        far = active[np.linalg.norm(delta, axis=1) >= LOOKAHEAD]
        pursuit[far] = nodes[far]
        nodes[active] = parent[here]
        active = active[nodes[active] >= 0]
    return metric(np.column_stack(np.unravel_index(pursuit, shape))+offset)


def other_departure(data, pose, offset, dist, parent, clearance, gap, visits, avoid, blocked, first_clear):
    """Find a fresh, measured viewpoint in reach of a different first turn."""
    start = cell(pose[:2])-offset
    span = int(np.ceil(1.5/RES))
    lo = np.maximum(0, start-span)
    box = tuple(slice(i, j+span+1) for i, j in zip(lo, start))
    ok = (data[box] < 0) & (clearance[box] > .38) & (dist[box] <= 2.)
    if gap is not None:
        ok &= gap[box] > .82
    rows = np.argwhere(ok)+lo
    pts = metric(rows+offset)
    radius = np.linalg.norm(pts-pose[:2], axis=1)
    fresh = (radius >= .65) & (radius <= 1.5)
    if len(visits) or len(avoid):
        fresh &= cKDTree(np.vstack([*visits, *avoid])).query(pts)[0] >= .65
    if not fresh.any():
        return None
    at = tuple(rows[fresh].T)
    roots = np.ravel_multi_index(at, data.shape)
    dx, dy = (pursuit_points(roots, pose, offset, data.shape, parent)-pose[:2]).T
    yaw = (np.arctan2(dy, dx)-pose[2]+np.pi) % (2*np.pi)-np.pi
    # In either hysteresis state a floor veto can reject straight travel
    # but allow a shallow pivot. Try the shortest sweep on both sides
    # of each threshold, not many destinations behind the same jamb.
    sector = np.sign(yaw)*np.searchsorted([TURN_RELEASE, TURN_START, np.pi/4], abs(yaw))
    order = np.lexsort((dist[at]+abs(radius[fresh]-1.), abs(yaw)))
    order = order[abs(yaw[order]-blocked) > 1.e-9]
    _, indices = np.unique(sector[order], return_index=True)
    for i in order[np.sort(indices)[:FIRST_SWEEP_BUDGET-1]]:
        if first_clear(yaw[i]):
            return route_to(roots[i], parent, data.shape, offset)
    return None


def side_view(data, pose, offset, dist, parent, clearance, avoid, previous, side, arc_clear=None):
    """Choose a short measured leg whose actual pursuit angle clears to this side."""
    start = cell(pose[:2])-offset
    span = int(np.ceil(1.25/RES))
    lo = np.maximum(0, start-span)
    box = tuple(slice(i, j+span+1) for i, j in zip(lo, start))
    rows = np.argwhere(np.isfinite(dist[box]) & (data[box] < 0) & (clearance[box] >= .43)) + lo
    pts = metric(rows+offset)
    ahead, across = rotate(pts-pose[:2], -pose[2]).T
    radius = np.hypot(ahead, across)
    ok = (ahead >= 0.) & (side*across >= .20) & (radius >= .50) & (radius <= 1.25)
    if len(avoid):
        ok &= cKDTree(avoid).query(pts)[0] >= .65
    at = tuple(rows.T)
    score = dist[at] + 1.5*abs(radius-.80) - .4*np.minimum(.8, clearance[at])
    if previous is not None:
        score -= .6*(np.linalg.norm(pts-previous, axis=1) < RES/2)
    candidates = np.flatnonzero(ok)
    roots = np.ravel_multi_index(rows[candidates].T, data.shape)
    points = pursuit_points(roots, pose, offset, data.shape, parent)
    x, y = rotate(points-pose[:2], -pose[2]).T
    angle = np.arctan2(y, x)
    choices = np.flatnonzero((x >= 0.) & (side*y > .25*x))
    choices = choices[np.argsort(score[candidates[choices]], kind="stable")]
    for attempt in range(SIDE_SWEEP_BUDGET):
        if not len(choices):
            break
        # A longer same-side arc contains the blocked shorter arc. Reserve
        # the final check for the shallowest connected option.
        i = choices[0] if attempt+1 < SIDE_SWEEP_BUDGET else choices[np.argmin(abs(angle[choices]))]
        if arc_clear is not None and not arc_clear(pose[2]+angle[i]):
            choices = choices[abs(angle[choices]) < abs(angle[i])-1e-9]
            continue
        return route_to(roots[i], parent, data.shape, offset)
    return np.empty((0, 2))


def measured_clearance(grid, region, offset, occupied, minimum, *, drops=False):
    """Resolve borderline cells using the depth voxel before map rounding.

    Quantizing again after rotating into the session map can move a voxel
    either way by half a cell diagonal. Keep unpaired cells and independent
    LiDAR evidence in the query.
    """
    distance = native.distance(occupied)*RES
    sources = [points for key, points in grid.depth_centres.items()
               if len(points) and (not drops or key == "drop_lips")]
    if not sources:
        return distance
    rows = np.argwhere(abs(distance-minimum) <= RES/np.sqrt(2.)+1.e-12)
    if not len(rows):
        return distance
    centres = np.vstack(sources)
    indices = cell(centres)-offset
    local = ((indices >= 0) & (indices < occupied.shape)).all(axis=1)
    remaining = occupied.copy()
    remaining[tuple(indices[local].T)] = False
    if not drops:
        remaining |= grid.evidence[region] >= 3
    if remaining.any():
        centres = np.vstack((centres, metric(np.argwhere(remaining)+offset)))
    distance[tuple(rows.T)] = cKDTree(centres).query(metric(rows+offset))[0]
    return distance


def straight_connection(grid, start, end, half_width):
    """Check a short metric segment when the grid cannot connect a diagonal.

    A diagonal grid edge requires both neighbouring orthogonal moves to
    fit. A straight corridor may admit neither. Require free observations
    across the whole strip, including its end caps. This is a route only:
    heading changes, live floor and swept motion still need their own checks.
    """
    delta = end-start
    length = np.linalg.norm(delta)
    if not RES < length <= 4. or not np.isfinite(half_width) or half_width <= 0.:
        return None
    # Depth can extend past the scan crop. Read a padded box from the
    # original grid and bound the extra work by the segment length.
    diagonal = RES/np.sqrt(2.)
    pad = int(np.ceil((max(half_width, DROP_CLEARANCE)+diagonal)/RES))+1
    ends = cell([start, end])
    lo, hi = ends.min(axis=0)-pad, ends.max(axis=0)+pad+1
    if (lo < 0).any() or (hi > grid.evidence.shape).any():
        return None
    box = tuple(map(slice, lo, hi))
    drops = grid.drops[box]
    cells = np.argwhere((grid.evidence[box] >= 0) | grid.low[box] | drops)
    if len(cells):
        # Closest point on the continuous segment, not a set of samples.
        # Enclose each square cell by its entire half diagonal.
        offset = metric(cells+lo)-start
        t = np.clip((offset @ delta)/(length*length), 0., 1.)
        gap = np.linalg.norm(offset-t[:, None]*delta, axis=1)
        required = np.maximum(half_width, DROP_CLEARANCE*drops[tuple(cells.T)])
        if (gap <= required+diagonal+1.e-12).any():
            return None
    return np.linspace(start, end, int(np.ceil(length/RES))+1)


def plan(grid, pose, goal, avoid=(), previous=None, paused=(), traffic=(),
         preferred=(), visits=(), view=None, people=(), returning=False, entry=False, half_width=None, escape_side=0,
         arc_clear=None, first_clear=None):
    alternate = goal is None and escape_side in (-1, 1)
    region = grid.crop()
    offset = np.array([s.start for s in region])
    data = grid.evidence[region]
    start = cell(pose[:2]) - offset
    walls = (data >= 3) | grid.low[region]
    # Close sampling gaps in open space, never through a measured obstacle.
    seen = ndi.binary_closing(data != 0, iterations=2)
    minimum = .315 if half_width is None else half_width + RES/2
    clearance = measured_clearance(grid, region, offset, walls, minimum)
    # Break equal-length grid ties away from a wall.
    cost = 1 + 1e-6 * np.maximum(0., .43 - clearance)
    if goal is not None and half_width is not None:
        # Pursuit rounds grid corners. If the direct leg pinches the turn
        # envelope, prefer one extra cell for tracking error on the detour.
        # A parallel wall outside that envelope should leave a straight
        # approach alone. This only ranks paths, never excludes a cell.
        room = pivot_radius()
        delta = np.asarray(goal[:2]) - pose[:2]
        steps = max(1, int(np.ceil(np.linalg.norm(delta)/RES)))
        count = min(steps, sum(data.shape))
        line = cell(pose[:2] + np.linspace(0., count/steps, count+1)[:, None]*delta) - offset
        line = line[((line >= 0) & (line < data.shape)).all(axis=1)]
        if np.any(clearance[tuple(line.T)] < room):
            room += RES
        cost += 4. * np.maximum(0., room - clearance)
    depth = grid.low[region].any()
    if depth and len(preferred):
        old = cell(preferred)-offset
        old = old[((old >= 0) & (old < data.shape)).all(axis=1)]
        corridor = np.zeros(data.shape, bool)
        corridor[tuple(old.T)] = True
        # Keep a side on ties, but release a stale detour as a lane opens.
        cost[ndi.binary_dilation(corridor, iterations=4)] *= .65 if len(traffic) else 1.-1e-6
    # Clearance here is to occupied cell centres. A straight vehicle
    # needs the half width up to the cell face, throughout the route.
    # A pivot still requires its own signed sweep and fresh sensing.
    cost[~seen | (clearance < minimum)] = np.inf
    xx, yy = np.ogrid[:data.shape[0], :data.shape[1]]
    # Price the observed corridor, so its preferred side stays stable on reversals.
    gap = None
    if len(traffic) and (alternate or not depth):
        lanes = np.zeros(data.shape, bool)
        samples = cell(traffic)-offset
        lanes[tuple(samples[((samples >= 0) & (samples < data.shape)).all(axis=1)].T)] = True
        if lanes.any():
            gap = native.distance(lanes)*RES
            cost += 3.2 * np.clip((1.10-gap)/.56, 0., 1.)
            cost += 90 * np.maximum(0., .53-clearance)**2 * (gap < 1.10)
            if len(preferred):
                # Reduce route reversals at occupied doorways. Static and
                # terrain exclusions still hold, even on the previous path.
                old = cell(preferred[:22])-offset
                old = old[((old >= 0) & (old < data.shape)).all(axis=1)]
                corridor = np.zeros(data.shape, bool)
                corridor[tuple(old.T)] = True
                cost[ndi.binary_dilation(corridor, iterations=3)] *= .55
    for person in paused:
        x, y = cell(person)-offset
        cost += 14 * np.maximum(0., 1.05 - ((xx-x)**2 + (yy-y)**2) * RES**2)
    # Permit retreat from a near-wall start without opening a tunnel through it.
    near = (xx-start[0])**2 + (yy-start[1])**2 <= 4**2
    if clearance[tuple(start)] < minimum:
        escape = near & seen & (clearance >= max(.22, clearance[tuple(start)] - .01))
        cost[escape] = np.minimum(cost[escape], 4.)
    if grid.drops[region].any():
        drop_clearance = measured_clearance(grid, region, offset, grid.drops[region], DROP_CLEARANCE, drops=True)
        cost[drop_clearance < DROP_CLEARANCE] = np.inf
    if alternate:
        # Keep the entire optional leg in the observed forward quadrant.
        # Half a cell accommodates quantization at the body axes.
        dx, dy = (xx-start[0])*RES, (yy-start[1])*RES
        c, s = np.cos(pose[2]), np.sin(pose[2])
        cost[(data >= 0) | (dx*c+dy*s < -RES/2) | (escape_side*(dy*c-dx*s) < -RES/2)] = np.inf
        if gap is not None:
            cost[gap <= .82] = np.inf
    social_cost(cost, pose, people, offset)
    cost[tuple(start)] = 1
    exact = cell(goal[:2])-offset if goal is not None else None
    if native.solver is None:
        dist, parent = search(cost, start)
    else:
        dist, parent = native.search(cost, start, exact)
    if alternate:
        return side_view(data, pose, offset, dist, parent, clearance, avoid, previous, escape_side, arc_clear), True
    target = None
    if (exact is not None and np.all(exact >= 0) and np.all(exact < dist.shape)
            and np.isfinite(dist[tuple(exact)])):
        # No frontier ranking or nearest-cell search needs a partial tree.
        target = np.ravel_multi_index(tuple(exact), dist.shape)
    elif goal is not None:
        gx, gy = exact
        error = np.hypot(xx-gx, yy-gy) * RES
        best = np.where(np.isfinite(dist), error, np.inf).argmin()
        if error.flat[best] < .085:
            target = best
    frontier = target is None
    if (frontier and goal is not None and half_width is not None and not escape_side
            and not any(len(items) for items in (avoid, people, paused, traffic))):
        direct = straight_connection(grid, pose[:2], np.asarray(goal[:2]), half_width)
        if direct is not None:
            return direct, False
    if frontier and returning and goal is not None:
        # Approach a blocked HOME along the same connected tree. Keep the
        # original goal and completion tolerance. A staging pose is never DONE.
        staging = np.isfinite(dist) & (data < 0) & (clearance >= .38)
        staging &= (error < .65) & (error < error[tuple(start)] - .15)
        if staging.any():
            target = np.where(staging, error + .025*dist, np.inf).argmin()
    if goal is None and len(visits):
        # Keep a viable destination across changes of candidate class. Always
        # re-run the tree, even while approaching a previously selected view.
        if previous is not None and np.linalg.norm(previous-pose[:2]) > .18:
            i, j = cell(previous)-offset
            if (0 <= i < data.shape[0] and 0 <= j < data.shape[1]
                    and np.isfinite(dist[i, j]) and data[i, j] < 0 and clearance[i, j] > .38
                    and (gap is None or gap[i, j] > .82)
                    and all(np.linalg.norm(a-previous) >= .65 for a in avoid)):
                target = np.ravel_multi_index((i, j), data.shape)
        if target is None and entry and previous is None and not avoid:
            # Prefer a short first leg within the current optical view when
            # reachable without detouring through another aisle.
            dx, dy = (xx-start[0])*RES, (yy-start[1])*RES
            c, s = np.cos(pose[2]), np.sin(pose[2])
            ahead, across = dx*c+dy*s, dy*c-dx*s
            ok = ((data < 0) & (ahead >= .5) & (ahead <= .85) & (abs(across) < .12)
                  & (clearance >= .43) & (dist <= 1.45*ahead))
            if not ok.any():
                # A close wall may shorten the approach to a side aisle.
                # Only stage where the entire turning area was observed
                # and the connected aisle continues beyond it.
                short = ((ahead >= .35) & (ahead < .5) & (abs(across) < .18*ahead)
                         & (clearance >= .50) & (dist <= 1.45*ahead) & (data < 0))
                if gap is not None:
                    short &= gap > .82
                if short.any():
                    blocked = (data >= 0) | walls | grid.drops[region]
                    room = native.distance(blocked)*RES >= .50
                    aisle, _ = ndi.label((ahead >= .20) & ~blocked & np.isfinite(dist))
                    exits = np.unique(aisle[(abs(across) >= .65) & (clearance > .38)])
                    ok = short & room & np.isin(aisle, exits[exits > 0])
            if ok.any():
                score = abs(across)*2 + abs(ahead-.70) + dist-ahead
                target = np.where(ok, score, np.inf).argmin()
        if target is None and view is not None:
            target = view.select(data, walls, dist, clearance, offset, visits, avoid, gap, pose, minimum)
        if target is None:
            target = unvisited_space(seen, walls, offset, dist, visits, avoid, previous)
    if target is None:
        # Viewpoints just inside open space. Require a patch of unseen area
        # beyond the boundary, not isolated holes in the scan.
        unknown = ~seen & ~walls
        gain = ndi.uniform_filter(unknown.astype(float), 21, mode="constant", cval=1.)
        edge = ndi.binary_dilation(unknown, iterations=3) & (gain > .21) & (dist > .45)
        ok = np.isfinite(dist) & (clearance > .38)
        if gap is not None:
            ok &= (gap > .82) | (dist > 4.)
        for p in avoid:
            x, y = cell(p) - offset
            ok &= (xx-x)**2 + (yy-y)**2 > 12**2
        if goal is not None and not returning:
            # An unrelated frontier behind the start can win on information
            # gain alone. GOTO only pursues views closer to its destination.
            progress = error[tuple(start)] - error
            ok &= (data < 0) & (progress > .15)
            benefit = 1.45*progress - dist
            if half_width is not None and depth:
                # A side frontier can be slightly closer to the goal yet
                # require a long retreat around a jamb. Prefer a new depth
                # view when neither that leg nor an interior stage pays for
                # the detour. Connected goal paths are already handled above.
                edge &= benefit > 0.
            if not np.any(ok & edge):
                # With no useful frontier, approach on the connected tree
                # only when the goal-distance gain justifies the weighted
                # path cost. Leave the goal and arrival tolerance intact.
                stage = ok & (benefit > 0.)
                if stage.any():
                    node = np.where(stage, benefit, -np.inf).argmax()
                    return route_to(node, parent, data.shape, offset), True
        ok &= edge
        if not np.any(ok):
            if goal is not None or not len(visits):
                return np.empty((0, 2)), True
            # A scan through a door can mark the far side seen before the
            # chassis has entered. Search the same connected tree for a
            # new viewing position, even in one contiguous room. Never
            # bridge a wall, a depth mark, an unknown gap or a drop.
            interior = np.isfinite(dist) & (data < 0)
            if gap is not None:
                interior &= (gap > .82) | (dist > 4.)
            prior = cKDTree(np.vstack([*visits, *avoid]))

            def fresh(mask):
                rows = np.argwhere(mask)
                spacing = prior.query(metric(rows+offset))[0]
                far = spacing >= .65
                return rows[far], spacing[far]

            rows, spacing = fresh(interior & (clearance > .38))
            if half_width is not None and not len(rows):
                # A visited turning bay must not hide a straight exit.
                # Follow the actual tree through cells intersected by the
                # centreline. Diagonals can require two axial steps where
                # the corner-cut check protects a wall.
                dx, dy = (xx-start[0])*RES, (yy-start[1])*RES
                c, s = np.cos(pose[2]), np.sin(pose[2])
                ahead, across = dx*c+dy*s, dy*c-dx*s
                strip = interior & (clearance >= minimum) & (ahead > 0.)
                strip &= abs(across) <= (abs(c)+abs(s))*RES/2 + 1.e-12
                nodes = np.flatnonzero(strip)
                direct = {np.ravel_multi_index(tuple(start), data.shape): 0.}
                for node in nodes[np.argsort(ahead.flat[nodes])]:
                    prev = parent[node]
                    if prev not in direct or ahead.flat[node] <= ahead.flat[prev]:
                        continue
                    step = RES if abs(node-prev) in (1, data.shape[1]) else RES*np.sqrt(2.)
                    length = direct[prev]+step
                    if dist.flat[node] <= length+RES/2:
                        direct[node] = length
                strip.fill(False)
                strip.flat[list(direct)] = True
                rows, spacing = fresh(strip & (ahead >= .65) & (abs(across) <= RES/2))
            if not len(rows):
                return np.empty((0, 2)), True
            new = tuple(rows.T)
            ok[new] = True
            gain[new] += .5 * np.minimum(spacing, 1.5)
        score = dist - 3 * gain - np.minimum(clearance, 1.)
        if goal is not None:
            score += 1.45 * error
        if previous is not None:
            a, b = cell(previous) - offset
            score -= (2. if goal is None else 1.4) * (((xx-a)**2 + (yy-b)**2) < 20**2)
        target = np.where(ok, score, np.inf).argmin()
    route = route_to(target, parent, data.shape, offset)
    if goal is None and first_clear is not None:
        delta = route-pose[:2]
        far = np.flatnonzero(np.linalg.norm(delta, axis=1) >= LOOKAHEAD)
        dx, dy = delta[far[0] if len(far) else -1]
        yaw = (np.arctan2(dy, dx)-pose[2]+np.pi) % (2*np.pi)-np.pi
        if not first_clear(yaw):
            other = other_departure(data, pose, offset, dist, parent, clearance, gap,
                                    visits, avoid, yaw, first_clear)
            if other is not None:
                if view is not None:
                    view.position = view.aim = view.started = view.aligned = None
                return other, True
            # Keep the original intent for Pilot's guarded turn approach
            # and side-leg recovery when no normal alternative works.
    if not frontier:
        route[-1] = goal[:2]
    return route, frontier
