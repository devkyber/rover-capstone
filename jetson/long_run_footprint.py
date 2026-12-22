"""Use the native monitor_polygon shape in the long-run vehicle adapter."""
import math
from functools import lru_cache

import numpy as np


def wheel_envelope(config):
    """Return steering pivots and an all-angle bound on each tyre corner."""
    return tuple((float(w["x"]), float(w["y"]),
                  math.hypot(max(config["wheel_radius"], config["tyre_outer_radius"]),
                             abs(w["offset"])+config["tyre_width"]/2))
                 for w in config["wheels"].values())


@lru_cache(maxsize=16)
def tangent_shape(active, swept, wheels):
    """Circumscribe the four complete steering sweeps and the live box.

    Each pivot has an ellipse reaching both configured axis limits. Both
    semi-axes must enclose the tyre at every angle. Intersect neighbouring
    support lines, never connect points sampled on the tyre itself.
    """
    if len(wheels) != 4:
        raise ValueError("four steering pivots required")
    angles = -np.arange(24)*math.pi/12
    normals = np.column_stack((np.cos(angles), np.sin(angles)))
    bounds = abs(normals) @ active
    for x, y, radius in wheels:
        axes = np.asarray(swept)-np.abs([x, y])
        if not (np.isfinite(axes).all() and min(axes) >= radius > 0.):
            raise ValueError("steering sweep exceeds collision envelope")
        bounds = np.maximum(bounds, normals @ [x, y] + np.linalg.norm(normals*axes, axis=1))
    vertices = []
    for i in range(len(normals)):
        pair = [i-1, i]
        vertex = np.linalg.solve(normals[pair], bounds[pair])
        if not vertices or math.dist(vertices[-1], vertex) > 1.e-9:
            vertices.append(tuple(vertex))
    if math.dist(vertices[0], vertices[-1]) <= 1.e-9:
        vertices.pop()
    return tuple(max(a,b) for a,b in zip(active,swept)), tuple(vertices)


@lru_cache(maxsize=16)
def edges(vertices):
    p = np.asarray(vertices)
    delta = np.roll(p,-1, axis=0)-p
    length = np.linalg.norm(delta, axis=1)
    unit = delta / length[:,None]
    outward = np.column_stack((-unit[:,1], unit[:,0]))
    return unit, outward, (unit*p).sum(axis=1), length, (outward*p).sum(axis=1)


def receding_constraints(points, heading, vertices, padding=0.):
    """Retain the rectangle test except on provably receding faces."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if not len(p) or not np.isfinite(p).all():
        return p
    unit, outward, start, length, bound = edges(vertices)
    delta = outward @ [math.cos(heading), math.sin(heading)]
    # Only bevels. Side walls continue through the original wall checks.
    mask = (delta < -1.e-9) & (np.min(abs(outward),axis=1) > 1.e-9)
    at = p @ unit[mask].T - start[mask]
    gap = p @ outward[mask].T - bound[mask]
    separating = (at >= 0.) & (at <= length[mask]) & (gap > padding+1.e-9)
    return p[~separating.any(axis=1)]


def slide_constraints(points, heading, vertices):
    """Keep observations which could approach the convex swept footprint.

    Outside the polygon, project onto the nearest boundary point, including
    vertices. Distance to a convex set is convex along a translation. An
    initially nonnegative derivative therefore proves that the entire slide
    maintains or increases this gap. Interior points stay in the guard.
    """
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if not len(p) or not np.isfinite(p).all():
        return p
    unit, outward, start, length, bound = edges(vertices)
    direction = np.array([math.cos(heading), math.sin(heading)])
    gap = p @ outward.T - bound
    outside = gap.max(axis=1) > 1.e-9
    if not outside.any():
        return p
    q = p[outside]
    along = q @ unit.T - start
    excess = along - np.clip(along, 0., length)
    cross = gap[outside]
    nearest = (cross**2 + excess**2).argmin(axis=1)
    rows = np.arange(len(q))
    derivative = -(cross[rows, nearest]*(outward @ direction)[nearest]
                   + excess[rows, nearest]*(unit @ direction)[nearest])
    keep = ~outside
    keep[outside] = derivative < -1.e-12
    return p[keep]


def mapped_slide_distance(points, heading, vertices, margin, limit, cell_radius=0.):
    """Clip travel against all padded map cells along the whole segment.

    For cells already in the margin the maximum signed face gap must
    never decrease. A parallel wall need not lose another cell at each
    tick. For new cells intersect the entry/exit intervals of every face.
    """
    p = np.asarray(points, float).reshape(-1, 2)
    if not len(p):
        return limit
    if not np.isfinite(p).all() or not math.isfinite(heading):
        return 0.
    _, normals, _, _, bounds = edges(vertices)
    direction = np.array([math.cos(heading), math.sin(heading)])
    closing = normals @ direction
    gap = p @ normals.T - bounds - margin
    if cell_radius > 0. and len(p) >= 3:
        # Map cells are unordered. A continuous side wall may share its
        # closest gap only if the entire row (including each cell's
        # radius) clears a plane parallel to travel by at least that gap.
        along = p @ direction
        support = np.zeros(len(p), dtype=bool)
        for face in np.flatnonzero(abs(closing) < 1.e-10):
            offset = gap[:, face]+margin
            ids = np.flatnonzero((offset > cell_radius) & (offset <= margin))
            ids = ids[np.argsort(along[ids])]
            if len(ids) < 3:
                continue
            step = np.diff(along[ids])
            breaks = ((step > 2*cell_radius+1.e-9) | (step <= 1.e-9)
                      | (abs(np.diff(offset[ids])) > .25*step))
            for run in np.split(ids, np.flatnonzero(breaks)+1):
                if len(run) >= 3 and gap[run, face].min() >= gap[run].max(axis=1).min()-1.e-9:
                    support[run] = True
        gap = gap[~support]
    initial = gap.max(axis=1)
    near = initial <= 1.e-10
    if near.any():
        active = gap[near] >= initial[near, None]-1.e-10
        if not np.all((active & (closing <= 1.e-10)).any(axis=1)):
            return 0.
    far = gap[~near]
    if not len(far):
        return limit
    parallel = abs(closing) <= 1.e-10
    valid = (far[:, parallel] < 0.).all(axis=1)
    approach, depart = closing > 1.e-10, closing < -1.e-10
    entry = (far[:, approach]/closing[approach]).max(axis=1)
    leave = (far[:, depart]/closing[depart]).min(axis=1)
    hits = valid & (leave > entry) & (leave > 0.)
    return max(0., float(entry[hits].min(initial=limit)))


def turn_preview(points, vertices, yaw, reach, margin):
    """Score clearance over a signed turn at possible slide endpoints.

    This is a preference only. Motion still goes through the complete
    scan, depth, map, floor and collision monitor checks. A supporting
    face gives a lower bound on external clearance. Reserve the distance
    a vertex can move between an arc sample and its nearest neighbour.
    """
    p = np.asarray(points, float).reshape(-1, 2)
    if not len(p) or not np.isfinite(p).all() or not math.isfinite(yaw) or not yaw:
        return None
    radius = np.linalg.norm(vertices, axis=1).max()
    p = p[np.linalg.norm(p, axis=1) <= radius + reach + 2*margin]
    if not len(p):
        return None
    _, normals, _, _, bounds = edges(vertices)
    count = max(1, math.ceil(abs(yaw)*radius/(margin/2)))
    angles = np.linspace(0., yaw, count+1)
    c, s = np.cos(angles), np.sin(angles)
    rotations = np.stack((c, -s, s, c), axis=1).reshape(-1, 2, 2)
    planes = rotations @ normals.T
    reserve = radius * abs(yaw)/(2*count)

    def gap(offset):
        return float(((p-offset) @ planes - bounds).max(axis=2).min()) - reserve

    before = gap(0.)
    if before >= margin:
        return None

    def score(heading, distance):
        after = gap(np.array([math.cos(heading), math.sin(heading)])*distance)
        # Require a genuinely roomier turn, including the interpolation
        # allowance. Do not oscillate for millimetric changes of clearance.
        return after if after > 0 and after-before >= margin/2 else None

    return score


def monitor_shape(active, swept, cut):
    x, y = max(active[0], swept[0]), max(active[1], swept[1])
    if not 0. < cut < min(swept):
        return (x, y), 0., ((x, y), (x, -y), (-x, -y), (-x, y))
    # Enclose every corner of the current physical footprint, including
    # an enlarged live footprint, just as the native publisher does.
    extra = .5 * max(0., cut - (x-active[0]) - (y-active[1]))
    x, y = x+extra, y+extra
    vertices = ((x, y-cut), (x, -y+cut), (x-cut, -y), (-x+cut, -y),
                (-x, -y+cut), (-x, y-cut), (-x+cut, y), (x-cut, y))
    return (x, y), cut, vertices
