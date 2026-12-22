"""2-D world for the simulator: static walls/boxes/posts, moving people, ray casts.

Pure numpy, no ROS, so it is unit-tested on its own.

World file (worlds/*.yaml)
  name, size [w, h] (m, informational)
  start: [x, y, yaw_deg]          rover start pose in the world
  walls:  [[x1, y1, x2, y2, ...]]  polylines (closed when first == last point)
  boxes:  [[cx, cy, w, h, yaw_deg]]
  posts:  [[cx, cy, r]]            round obstacles (pillars, bins)
  people: [{radius, speed, path: [[x, y], ...]}]   walk the path back and forth
  low:    [[cx, cy, w, h, yaw_deg, height]]  boxes lower than the LiDAR plane
          (cable trays, kerbs, toppled bins): only the depth camera sees them
  drops:  [[cx, cy, w, h, yaw_deg, depth]]  floor openings (stairwell, loading
          dock edge): nothing to hit at scan height, the floor just ends

Everything static becomes line segments; people are circles moved by
`step(dt, rover)`. A person waits while their next step would bring them
within `yield_gap` of the rover footprint, and after `patience` seconds of
waiting turns back along their path (people give way to a robot and then
go another way; they never walk through it and never wait forever). `cast(origin, angles)`
returns the first hit range per ray at LiDAR height; `cast3d` traces depth
camera rays against the floor, drops, low boxes, walls and people.
"""
import math

import numpy as np


def _polygon(points, closed):
    pts = list(points)
    if closed and pts[0] != pts[-1]:
        pts.append(pts[0])
    return [(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]) for i in range(len(pts) - 1)]


def box_corners(cx, cy, w, h, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for dx, dy in ((w / 2, h / 2), (-w / 2, h / 2), (-w / 2, -h / 2), (w / 2, -h / 2)):
        out.append((cx + c * dx - s * dy, cy + s * dx + c * dy))
    return out


class Person:
    def __init__(self, path, radius=0.22, speed=0.4):
        self.path = [tuple(map(float, p)) for p in path]
        self.radius = float(radius)
        self.speed = float(speed)
        self.pos = np.array(self.path[0])
        self._i = 1
        self._dir = 1
        self.waited = 0.0

    def step(self, dt, gap=None, yield_gap=0.25, patience=4.0):
        """gap(pos) -> free distance from a person at pos to the rover footprint."""
        if len(self.path) < 2 or self.speed <= 0:
            return
        saved = (self.pos.copy(), self._i, self._dir)
        self._walk(self.speed * dt)
        if gap is not None:
            g_new = gap(self.pos)
            if g_new < yield_gap and g_new < gap(saved[0]):
                self.pos, self._i, self._dir = saved      # wait: never close in on the rover
                self.waited += dt
                if self.waited > patience:                # give up and turn back
                    self.waited = 0.0
                    self._dir = -self._dir
                    self._i = max(0, min(len(self.path) - 1, self._i + self._dir))
                return
        self.waited = 0.0

    def _walk(self, left):
        while left > 1e-9:
            goal = np.array(self.path[self._i])
            d = goal - self.pos
            dist = float(np.hypot(*d))
            if dist <= left:
                self.pos = goal
                left -= dist
                nxt = self._i + self._dir
                if not 0 <= nxt < len(self.path):
                    self._dir = -self._dir
                    nxt = self._i + self._dir
                self._i = nxt
            else:
                self.pos = self.pos + d / dist * left
                left = 0.0


class World:
    def __init__(self, spec):
        self.name = spec.get("name", "world")
        self.size = spec.get("size", [10, 10])
        sx, sy, syaw = (spec.get("start") or [0.0, 0.0, 0.0])
        self.start = (float(sx), float(sy), math.radians(float(syaw)))
        segs = []
        for line in spec.get("walls", []):
            pts = [(line[i], line[i + 1]) for i in range(0, len(line), 2)]
            segs += _polygon(pts, closed=False)
        for b in spec.get("boxes", []):
            cx, cy, w, h = b[:4]
            yaw = math.radians(b[4]) if len(b) > 4 else 0.0
            segs += _polygon(box_corners(cx, cy, w, h, yaw), closed=True)
        self.posts = [tuple(map(float, p)) for p in spec.get("posts", [])]
        self._post_edges = []
        for cx, cy, r in self.posts:
            n = 16
            self._post_edges.append(slice(len(segs), len(segs) + n))
            segs += _polygon([(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n))
                              for k in range(n)], closed=True)
        self.segments = np.array(segs, dtype=float).reshape(-1, 4)
        self.low = [(float(b[0]), float(b[1]), float(b[2]), float(b[3]), math.radians(b[4]), float(b[5]))
                    for b in spec.get("low", [])]
        self.drops = [(float(b[0]), float(b[1]), float(b[2]), float(b[3]), math.radians(b[4]), float(b[5]))
                      for b in spec.get("drops", [])]
        low_segs, low_h = [], []
        for cx, cy, w, h, yaw, height in self.low:
            sg = _polygon(box_corners(cx, cy, w, h, yaw), closed=True)
            low_segs += sg
            low_h += [height] * len(sg)
        self.low_segments = np.array(low_segs, dtype=float).reshape(-1, 4)
        self.low_heights = np.array(low_h, dtype=float)
        drop_segs = []
        for cx, cy, w, h, yaw, _ in self.drops:
            drop_segs += _polygon(box_corners(cx, cy, w, h, yaw), closed=True)
        # Everything the rover must keep out of, for clearance and the coverage reference.
        self.keepout_segments = np.concatenate(
            [self.segments, self.low_segments, np.array(drop_segs, dtype=float).reshape(-1, 4)])
        self.people = [Person(p["path"], p.get("radius", 0.22), p.get("speed", 0.4))
                       for p in spec.get("people", [])]

    # ── motion of people ──────────────────────────────────────────────
    def step(self, dt, rover=None, yield_gap=0.25):
        """rover: (pose, half_length, half_width) or None."""
        for p in self.people:
            gap = None
            if rover is not None:
                (x, y, yaw), hl, hw = rover
                c, s = math.cos(yaw), math.sin(yaw)

                def gap(pos, p=p):
                    dx, dy = pos[0] - x, pos[1] - y
                    bx, by = c * dx + s * dy, -s * dx + c * dy
                    qx, qy = max(-hl, min(hl, bx)), max(-hw, min(hw, by))
                    return math.hypot(bx - qx, by - qy) - p.radius
            p.step(dt, gap, yield_gap)

    # ── sensing ───────────────────────────────────────────────────────
    def cast(self, origin, angles, max_range):
        """First-hit range for rays from origin (x, y) at world angles; inf when none."""
        ox, oy = origin
        dx, dy = np.cos(angles), np.sin(angles)                     # (M,)
        best = self._static_ranges(ox, oy, dx, dy)
        best = np.minimum(best, self._ray_people(ox, oy, dx, dy))
        best[best > max_range] = np.inf
        return best

    def _static_ranges(self, ox, oy, dx, dy):
        """Keep the exact polygon intersections. Skip lines missing a post's enclosing disk."""
        if not self.posts or len(dx) < 128:
            return _ray_segments(ox, oy, dx, dy, self.segments)[0]
        walls = self.segments[:self._post_edges[0].start]
        best, _ = _ray_segments(ox, oy, dx, dy, walls)
        # Horizontal ray directions are unit vectors (or zero for vertical
        # beams). Include tangents and both half-lines in this broad phase.
        for (cx, cy, radius), edges in zip(self.posts, self._post_edges):
            offset = dx * (cy - oy) - dy * (cx - ox)
            ids = np.flatnonzero(np.abs(offset) <= abs(radius) + 1e-9)
            if ids.size:
                hits, _ = _ray_segments(ox, oy, dx[ids], dy[ids], self.segments[edges])
                best[ids] = np.minimum(best[ids], hits)
        return best

    def _ray_people(self, ox, oy, dx, dy):
        """Horizontal distance to the nearest person along unit 2-D directions."""
        best = np.full(np.shape(dx), np.inf)
        for p in self.people:                                        # ray-circle
            cx, cy = p.pos[0] - ox, p.pos[1] - oy
            b = dx * cx + dy * cy
            c = cx * cx + cy * cy - p.radius ** 2
            disc = b * b - c
            with np.errstate(invalid="ignore"):
                t = b - np.sqrt(disc)
            t = np.where((disc >= 0) & (t > 1e-6), t, np.inf)
            best = np.minimum(best, t)
        return best

    def cast3d(self, origin, dirs, max_range, person_height=1.7):
        """Ranges along 3-D unit rays `dirs` (M, 3) from origin (x, y, z), z up, floor
        at z = 0. Walls and people are tall; low boxes have their height; inside a
        drop the floor is `depth` lower. Returns range per ray (inf: no return)."""
        ox, oy, oz = origin
        d = np.asarray(dirs, float)
        hxy = np.hypot(d[:, 0], d[:, 1])
        with np.errstate(divide="ignore", invalid="ignore"):
            ux, uy = d[:, 0] / hxy, d[:, 1] / hxy
            slope = d[:, 2] / hxy                                     # dz per metre horizontal
        ux, uy = np.nan_to_num(ux), np.nan_to_num(uy)
        best = np.full(len(d), np.inf)
        # Floor (or the bottom of a drop) when the ray goes down.
        down = d[:, 2] < -1e-6
        np.divide(-oz, d[:, 2], out=best, where=down)
        if self.drops:
            # Only descending rays have a finite floor intersection.
            floor = np.where(down, best, 0.)
            px, py = ox + d[:, 0] * floor, oy + d[:, 1] * floor
            for cx, cy, w, h, yaw, depth in self.drops:
                inside = down & _in_box(px, py, cx, cy, w, h, yaw)
                np.divide(-depth - oz, d[:, 2], out=best, where=inside)
        # Tall walls: the horizontal hit, valid while the ray is above the floor.
        th = self._static_ranges(ox, oy, ux, uy)
        tp = self._ray_people(ox, oy, ux, uy)
        for t_h, top in ((th, np.inf), (tp, person_height)):
            valid = np.isfinite(t_h) & (hxy > 1e-6)
            z = oz + np.multiply(slope, t_h, out=np.zeros_like(t_h), where=valid)
            ok = valid & (z >= -1e-3) & (z <= top)
            best = np.where(ok, np.minimum(best, t_h / np.where(hxy > 0, hxy, 1)), best)
        # Low boxes: side faces, then the top face for rays coming down onto it.
        if len(self.low_segments):
            tl, idx = _ray_segments(ox, oy, ux, uy, self.low_segments)
            hl = np.where(np.isfinite(tl), self.low_heights[np.minimum(idx, len(self.low_heights) - 1)], 0.0)
            valid = np.isfinite(tl) & (hxy > 1e-6)
            z = oz + np.multiply(slope, tl, out=np.zeros_like(tl), where=valid)
            ok = valid & (z >= -1e-3) & (z <= hl)
            best = np.where(ok, np.minimum(best, tl / np.where(hxy > 0, hxy, 1)), best)
            for cx, cy, w, h, yaw, height in self.low:
                if oz > height:
                    t_top = np.divide(height - oz, d[:, 2], out=np.zeros_like(best), where=down)
                    qx, qy = ox + d[:, 0] * t_top, oy + d[:, 1] * t_top
                    inside = down & _in_box(qx, qy, cx, cy, w, h, yaw)
                    best = np.where(inside, np.minimum(best, t_top), best)
        best[best > max_range] = np.inf
        return best

    # ── contact ───────────────────────────────────────────────────────
    def footprint_hits(self, pose, half_length, half_width):
        """'static' or 'person' if the rectangle footprint at pose (x, y, yaw) touches
        something, else None."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        if len(self.segments):
            # Segment endpoints in the body frame, then clip against the box.
            pts = self.segments.reshape(-1, 2) - (x, y)
            bx = c * pts[:, 0] + s * pts[:, 1]
            by = -s * pts[:, 0] + c * pts[:, 1]
            a = np.stack([bx[0::2], by[0::2]], 1)
            b = np.stack([bx[1::2], by[1::2]], 1)
            if _segments_hit_box(a, b, half_length, half_width).any():
                return "static"
        if len(self.low_segments):
            pts = self.low_segments.reshape(-1, 2) - (x, y)
            bx = c * pts[:, 0] + s * pts[:, 1]
            by = -s * pts[:, 0] + c * pts[:, 1]
            a = np.stack([bx[0::2], by[0::2]], 1)
            b = np.stack([bx[1::2], by[1::2]], 1)
            if _segments_hit_box(a, b, half_length, half_width).any():
                return "low"
        for cx, cy, w, h, yaw, _ in self.drops:      # a wheel over the edge is a fall
            for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                wx = x + c * sx * half_length - s * sy * half_width
                wy = y + s * sx * half_length + c * sy * half_width
                if _in_box(np.array([wx]), np.array([wy]), cx, cy, w, h, yaw)[0]:
                    return "drop"
        for p in self.people:
            px, py = p.pos[0] - x, p.pos[1] - y
            bx, by = c * px + s * py, -s * px + c * py
            qx = max(-half_length, min(half_length, bx))
            qy = max(-half_width, min(half_width, by))
            if math.hypot(bx - qx, by - qy) < p.radius:
                return "person"
        return None

    def clearance(self, pose):
        """Distance from the rover centre to the nearest static or moving obstacle
        (walls, low boxes, drop edges, people)."""
        x, y, _ = pose
        best = math.inf
        if len(self.keepout_segments):
            x1, y1, x2, y2 = self.keepout_segments.T
            ex, ey = x2 - x1, y2 - y1
            l2 = np.maximum(ex * ex + ey * ey, 1e-12)
            u = np.clip(((x - x1) * ex + (y - y1) * ey) / l2, 0.0, 1.0)
            best = float(np.hypot(x1 + u * ex - x, y1 + u * ey - y).min())
        for p in self.people:
            best = min(best, float(np.hypot(*(p.pos - (x, y)))) - p.radius)
        return best

    def free_area_mask(self, resolution, bounds, robot_radius=0.0):
        """Boolean grid of cells inside `bounds` = (xmin, ymin, xmax, ymax) that are
        reachable free space (flood fill from the start), for map coverage scoring."""
        xmin, ymin, xmax, ymax = bounds
        nx = int(math.ceil((xmax - xmin) / resolution))
        ny = int(math.ceil((ymax - ymin) / resolution))
        occ = np.zeros((ny, nx), bool)
        for x1, y1, x2, y2 in self.keepout_segments:
            n = int(max(abs(x2 - x1), abs(y2 - y1)) / (resolution / 2)) + 2
            xs = np.linspace(x1, x2, n)
            ys = np.linspace(y1, y2, n)
            ix = ((xs - xmin) / resolution).astype(int)
            iy = ((ys - ymin) / resolution).astype(int)
            ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            occ[iy[ok], ix[ok]] = True
        r = int(math.ceil(robot_radius / resolution))
        if r > 0:
            grown = occ.copy()
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if dx * dx + dy * dy <= r * r:
                        grown |= np.roll(np.roll(occ, dy, 0), dx, 1)
            occ = grown
        free = np.zeros_like(occ)
        sx = int((self.start[0] - xmin) / resolution)
        sy = int((self.start[1] - ymin) / resolution)
        stack = [(sy, sx)]
        while stack:
            cy, cx = stack.pop()
            if not (0 <= cy < ny and 0 <= cx < nx) or free[cy, cx] or occ[cy, cx]:
                continue
            free[cy, cx] = True
            stack += [(cy + 1, cx), (cy - 1, cx), (cy, cx + 1), (cy, cx - 1)]
        return free


def _ray_segments(ox, oy, dx, dy, segments):
    """First hit distance and segment index along unit 2-D rays; inf when none."""
    best = np.full(np.shape(dx), np.inf)
    idx = np.zeros(np.shape(dx), int)
    if not len(segments):
        return best, idx
    x1, y1, x2, y2 = segments.T                                  # (N,)
    ex, ey = x2 - x1, y2 - y1
    fx, fy = x1 - ox, y1 - oy
    den = dx[:, None] * ey[None, :] - dy[:, None] * ex[None, :]  # (M, N)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (fx[None, :] * ey[None, :] - fy[None, :] * ex[None, :]) / den   # along ray
        u = (fx[None, :] * dy[:, None] - fy[None, :] * dx[:, None]) / den   # along segment
    hit = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0.0) & (u <= 1.0)
    t = np.where(hit, t, np.inf)
    idx = t.argmin(axis=1)
    return t[np.arange(len(t)), idx], idx


def _in_box(px, py, cx, cy, w, h, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - cx, py - cy
    bx, by = c * dx + s * dy, -s * dx + c * dy
    with np.errstate(invalid="ignore"):
        return (np.abs(bx) <= w / 2) & (np.abs(by) <= h / 2)


def _segments_hit_box(a, b, hx, hy):
    """Vectorised Liang-Barsky: does segment a->b cross the box |x|<=hx, |y|<=hy?"""
    d = b - a
    t0 = np.zeros(len(a))
    t1 = np.ones(len(a))
    ok = np.ones(len(a), bool)
    for p, q in ((-d[:, 0], a[:, 0] + hx), (d[:, 0], hx - a[:, 0]),
                 (-d[:, 1], a[:, 1] + hy), (d[:, 1], hy - a[:, 1])):
        par = np.abs(p) < 1e-12
        ok &= ~(par & (q < 0))
        with np.errstate(divide="ignore", invalid="ignore"):
            r = q / p
        t0 = np.where(~par & (p < 0), np.maximum(t0, r), t0)
        t1 = np.where(~par & (p > 0), np.minimum(t1, r), t1)
    return ok & (t0 <= t1)
