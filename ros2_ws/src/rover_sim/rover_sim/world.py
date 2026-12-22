"""World geometry for the simulator: walls, people, terrain heights and ray casts.

Pure numpy, no ROS, so it is unit-tested on its own.

World file (worlds/*.yaml)
  name, size [w, h] (m, informational)
  start: [x, y, yaw_deg]          rover start pose in the world
  walls:  [[x1, y1, x2, y2, ...]]  polylines (closed when first == last point)
  boxes:  [[cx, cy, w, h, yaw_deg]]
  posts:  [[cx, cy, r]]            round obstacles (pillars, bins)
  people: [{radius, speed, path: [[x, y], ...]}]   walk the path back and forth.
          Optional leg_spacing and leg_radius model the two lower limbs.
  low:    [[cx, cy, w, h, yaw_deg, height]]  boxes lower than the LiDAR plane
          (cable trays, kerbs, toppled bins), with top height in world z
  drops:  [[cx, cy, w, h, yaw_deg, depth]]  floor openings (stairwell, loading
          dock edge): nothing to hit at scan height, the floor just ends
  ramps:  [[cx, cy, length, width, yaw_deg, base_z, rise]]  planar surfaces,
          base_z at the local -x end (rise can be negative), including
          raised flats when rise is zero. Join patches edge to edge.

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


class TerrainPatch:
    """A bounded plane in a heightfield, with its local axes cached."""

    def __init__(self, x, y, length, width, yaw, base, rise=0.0):
        self.x, self.y = x, y
        self.hx, self.hy = length / 2, width / 2
        self.c, self.s = math.cos(yaw), math.sin(yaw)
        self.grade = rise / length
        self.mid_z = base + rise / 2
        self.gx, self.gy = self.grade * self.c, self.grade * self.s

    def local(self, x, y):
        dx, dy = x - self.x, y - self.y
        return self.c * dx + self.s * dy, -self.s * dx + self.c * dy

    def height(self, x, y):
        along, across = self.local(x, y)
        if abs(along) <= self.hx + 1e-9 and abs(across) <= self.hy + 1e-9:
            return self.mid_z + self.grade * along
        return None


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
    def __init__(self, path, radius=0.22, speed=0.4, leg_spacing=0.0, leg_radius=0.045):
        self.path = [tuple(map(float, p)) for p in path]
        self.radius = float(radius)
        self.speed = float(speed)
        self.leg_spacing = float(leg_spacing)
        self.leg_radius = float(leg_radius)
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
        for cx, cy, r in self.posts:
            n = 16
            segs += _polygon([(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n))
                              for k in range(n)], closed=True)
        self.segments = np.array(segs, dtype=float).reshape(-1, 4)
        self.low = [(float(b[0]), float(b[1]), float(b[2]), float(b[3]), math.radians(b[4]), float(b[5]))
                    for b in spec.get("low", [])]
        self.drops = [(float(b[0]), float(b[1]), float(b[2]), float(b[3]), math.radians(b[4]), float(b[5]))
                      for b in spec.get("drops", [])]
        self.ramps = [(float(b[0]), float(b[1]), float(b[2]), float(b[3]), math.radians(b[4]),
                       float(b[5]), float(b[6])) for b in spec.get("ramps", [])]
        self.ramp_patches = [TerrainPatch(*p) for p in self.ramps]
        self.step_patches = [TerrainPatch(*p) for p in self.low]
        self.raised_patches = self.ramp_patches + self.step_patches
        self.drop_patches = [TerrainPatch(cx, cy, w, h, yaw, -depth)
                             for cx, cy, w, h, yaw, depth in self.drops]
        self.has_terrain = bool(self.raised_patches or self.drop_patches)
        low_segs = []
        self.low_parts = []
        for cx, cy, w, h, yaw, height in self.low:
            sg = _polygon(box_corners(cx, cy, w, h, yaw), closed=True)
            low_segs += sg
            self.low_parts.append((np.asarray(sg), cx, cy, w, h, yaw, height))
        self.low_segments = np.array(low_segs, dtype=float).reshape(-1, 4)
        drop_segs = []
        for cx, cy, w, h, yaw, _ in self.drops:
            sg = _polygon(box_corners(cx, cy, w, h, yaw), closed=True)
            drop_segs += sg
        # Everything the rover must keep out of, for clearance and the coverage reference.
        self.keepout_segments = np.concatenate(
            [self.segments, self.low_segments, np.array(drop_segs, dtype=float).reshape(-1, 4)])
        self.people = [Person(p["path"], p.get("radius", 0.22), p.get("speed", 0.4),
                              p.get("leg_spacing", 0.0), p.get("leg_radius", 0.045))
                       for p in spec.get("people", [])]

    def depth_truth(self, footprint_half):
        """Surveyed XY geometry in the same start frame as simulator odometry."""
        sx, sy, yaw = self.start
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])

        def start_xy(points):
            return (np.asarray(points).reshape(-1, 2) - (sx, sy)) @ rotation

        # A low object's top supports an XY mark anywhere in its plan view.
        # For a hole only the physical lip is an observable hazard location.
        holes = self.keepout_segments[len(self.segments)+len(self.low_segments):]
        tops = []
        for x, y, w, h, angle, _ in self.low:
            centre = start_xy([(x, y)])[0]
            tops.append([*centre.tolist(), w, h, angle-yaw])
        # _ray_people models vertical cylinders, or a pair of separate legs.
        # Store offsets relative to the time-varying centres in /sim/status.
        people = []
        for p in self.people:
            if p.leg_spacing > 0:
                people.append([[s*d, c*d, p.leg_radius] for d in (-p.leg_spacing/2, p.leg_spacing/2)])
            else:
                people.append([[0., 0., p.radius]])
        return {
            "name": self.name,
            "segments": start_xy(self.segments).reshape(-1, 4).round(3).tolist(),
            "depth_truth": {"frame": "sim_start", "low_tops": tops, "people": people,
                            "drop_edges": start_xy(holes).reshape(-1, 4).tolist(),
                            "footprint_half": list(footprint_half)},
        }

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
        best, _ = _ray_segments(ox, oy, dx, dy, self.segments)
        best = np.minimum(best, self._ray_people(ox, oy, dx, dy))
        best[best > max_range] = np.inf
        return best

    def _ray_people(self, ox, oy, dx, dy):
        """Horizontal distance to the nearest person along unit 2-D directions."""
        best = np.full(np.shape(dx), np.inf)
        for p in self.people:
            if p.leg_spacing > 0:
                for side in (-0.5, 0.5):
                    best = np.minimum(best, _ray_circle(dx, dy, p.pos[0] - ox,
                                      p.pos[1] + side * p.leg_spacing - oy, p.leg_radius))
            else:
                best = np.minimum(best, _ray_circle(dx, dy, p.pos[0] - ox, p.pos[1] - oy, p.radius))
        return best

    def cast3d(self, origin, dirs, max_range, person_height=1.7):
        """Ranges along 3-D unit rays `dirs` (M, 3) from origin (x, y, z), z up, floor
        at z = 0. Walls and people are tall; low boxes have their height; inside a
        drop the floor is `depth` lower. Returns range per ray (inf: no return)."""
        ox, oy, oz = origin
        d = np.asarray(dirs, float)
        hxy = np.hypot(d[:, 0], d[:, 1])
        # Vertical rays have no horizontal intersections; their floor/bottom
        # ranges are still evaluated below.
        safe_hxy = np.where(hxy > 1e-9, hxy, np.inf)
        ux, uy = d[:, 0]/safe_hxy, d[:, 1]/safe_hxy
        slope = d[:, 2]/safe_hxy
        best = np.full(len(d), np.inf)
        # Floors, bounded ramp surfaces, and the inside of a drop. A ray can hit
        # the lower floor only while it is still within the opening.
        down = d[:, 2] < -1e-6
        with np.errstate(divide="ignore", invalid="ignore"):
            t_floor = np.where(down & (oz >= 0), -oz / d[:, 2], np.inf)
        with np.errstate(invalid="ignore"):
            px, py = ox + d[:, 0] * t_floor, oy + d[:, 1] * t_floor
        for (cx, cy, w, h, yaw, depth), patch in zip(self.drops, self.drop_patches):
            if -depth <= oz < 0 and patch.height(ox, oy) is not None:
                # A landed rover can see the bottom and the inside of the pit.
                ax, ay = patch.local(ox, oy)
                dx, dy, dz = d.T
                along, across = patch.c*dx + patch.s*dy, -patch.s*dx + patch.c*dy
                with np.errstate(divide="ignore", invalid="ignore"):
                    tx = np.where(along != 0, (np.copysign(patch.hx, along) - ax) / along, np.inf)
                    ty = np.where(across != 0, (np.copysign(patch.hy, across) - ay) / across, np.inf)
                    bottom = np.where(down, (-depth - oz) / dz, np.inf)
                side = np.minimum(tx, ty)
                with np.errstate(invalid="ignore"):
                    side = np.where((side > 0) & (oz + side * dz <= 0), side, np.inf)
                best = np.minimum(best, np.minimum(side, bottom))
                continue
            inside = down & _in_box(px, py, cx, cy, w, h, yaw)
            if not np.any(inside):
                continue
            # After crossing the opening the first surface is either its
            # bottom or an inner side wall. A shallow ray frequently hits
            # the far wall before the bottom.
            c, s = math.cos(yaw), math.sin(yaw)
            ex, ey = px[inside] - cx, py[inside] - cy
            dx, dy, dz = d[inside].T
            extra = depth / -dz
            for entry, direction, half in ((c*ex + s*ey, c*dx + s*dy, w/2),
                                           (-s*ex + c*ey, -s*dx + c*dy, h/2)):
                distance = np.full(len(extra), np.inf)
                np.divide(np.copysign(half, direction) - entry, direction,
                          out=distance, where=np.abs(direction) > 1e-9)
                extra = np.minimum(extra, distance)
            t_floor[inside] += np.maximum(0, extra)
        for (cx, cy, length, width, yaw, _, _), patch in zip(self.ramps, self.ramp_patches):
            start_h = patch.mid_z + patch.gx * (ox - cx) + patch.gy * (oy - cy)
            with np.errstate(divide="ignore", invalid="ignore"):
                t = (start_h - oz) / (d[:, 2] - patch.gx*d[:, 0] - patch.gy*d[:, 1])
            q = np.where(np.isfinite(t) & (t > 0), t, 0)
            surface = (q > 0) & _in_box(ox + d[:, 0]*q, oy + d[:, 1]*q, cx, cy, length, width, yaw)
            best = np.minimum(best, np.where(surface, t, np.inf))
            t_floor[_in_box(px, py, cx, cy, length, width, yaw) & down] = np.inf
        best = np.minimum(best, t_floor)
        # Tall walls: the horizontal hit, valid while the ray is above the floor.
        th, _ = _ray_segments(ox, oy, ux, uy, self.segments)
        tp = self._ray_people(ox, oy, ux, uy)
        for t_h, top in ((th, np.inf), (tp, person_height)):
            z = oz + slope * np.where(np.isfinite(t_h), t_h, 0)
            ok = np.isfinite(t_h) & (z >= -1e-3) & (z <= top) & (hxy > 1e-6)
            best = np.where(ok, np.minimum(best, t_h / np.where(hxy > 0, hxy, 1)), best)
        # Low boxes: side faces, then the top face for rays coming down onto it.
        for segments, cx, cy, w, h, yaw, height in self.low_parts:
            tl, _ = _ray_segments(ox, oy, ux, uy, segments)
            z = oz + slope * np.where(np.isfinite(tl), tl, 0)
            ok = np.isfinite(tl) & (z >= -1e-3) & (z <= height) & (hxy > 1e-6)
            best = np.where(ok, np.minimum(best, tl / np.where(hxy > 0, hxy, 1)), best)
            with np.errstate(divide="ignore", invalid="ignore"):
                t_top = np.where(down & (oz > height), (height - oz) / d[:, 2], np.inf)
            q = np.where(np.isfinite(t_top), t_top, 0)
            top = (q > 0) & _in_box(ox + d[:, 0]*q, oy + d[:, 1]*q, cx, cy, w, h, yaw)
            best = np.minimum(best, np.where(top, t_top, np.inf))
        best[best > max_range] = np.inf
        return best

    # ── contact ───────────────────────────────────────────────────────
    def footprint_hits(self, pose, half_length, half_width, minimum_height=0.0, check_drops=True,
                       check_low=True):
        """Return the type of obstacle touched by the rectangle footprint, or None."""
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
        for segments, _, _, _, _, _, height in (self.low_parts if check_low else ()):
            if height < minimum_height:
                continue
            pts = segments.reshape(-1, 2) - (x, y)
            bx = c * pts[:, 0] + s * pts[:, 1]
            by = -s * pts[:, 0] + c * pts[:, 1]
            a = np.stack([bx[0::2], by[0::2]], 1)
            b = np.stack([bx[1::2], by[1::2]], 1)
            if _segments_hit_box(a, b, half_length, half_width).any():
                return "low"
        for cx, cy, w, h, yaw, _ in (self.drops if check_drops else ()):
            for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                wx = x + c * sx * half_length - s * sy * half_width
                wy = y + s * sx * half_length + c * sy * half_width
                if _in_box(np.array([wx]), np.array([wy]), cx, cy, w, h, yaw)[0]:
                    return "drop"
        return "person" if self._person_clearance(x, y, c, s, half_length, half_width) < 0.0 else None

    def _person_clearance(self, x, y, c, s, half_length, half_width):
        best = math.inf
        for p in self.people:
            px, py = p.pos[0] - x, p.pos[1] - y
            bx, by = c * px + s * py, -s * px + c * py
            qx = max(-half_length, min(half_length, bx))
            qy = max(-half_width, min(half_width, by))
            best = min(best, math.hypot(bx - qx, by - qy) - p.radius)
        return best

    def person_clearance(self, pose, half_length, half_width):
        """Closest gap from the footprint rectangle to a person's circle."""
        x, y, yaw = pose
        return self._person_clearance(x, y, math.cos(yaw), math.sin(yaw), half_length, half_width)

    def surface_at(self, x, y):
        """Return height and its patch at one XY point. The level floor has no patch."""
        height, patch = None, None
        for candidate in self.raised_patches:
            z = candidate.height(x, y)
            if z is not None and (height is None or z > height):
                height, patch = z, candidate
        if patch is not None:
            return height, patch
        for candidate in self.drop_patches:
            z = candidate.height(x, y)
            if z is not None:
                return z, candidate
        return 0.0, None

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


def _ray_circle(dx, dy, cx, cy, radius):
    along = dx * cx + dy * cy
    discriminant = along**2 - (cx**2 + cy**2 - radius**2)
    with np.errstate(invalid="ignore"):
        t = along - np.sqrt(discriminant)
    return np.where((discriminant >= 0) & (t > 1e-6), t, np.inf)


def _ray_segments(ox, oy, dx, dy, segments):
    """First hit distance and segment index along unit 2-D rays; inf when none."""
    best = np.full(np.shape(dx), np.inf)
    idx = np.zeros(np.shape(dx), int)
    if not len(segments):
        return best, idx
    if dx.size > 4096:
        # A depth frame has thousands of rays. Reuse contiguous vectors instead
        # of materializing several ray-by-segment matrices per exposure.
        return _ray_segments_depth(ox, oy, dx, dy, segments, best, idx)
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


def _ray_segments_depth(ox, oy, dx, dy, segments, best, indices):
    with np.errstate(divide="ignore", invalid="ignore"):
        for i, (x1, y1, x2, y2) in enumerate(segments):
            ex, ey = x2 - x1, y2 - y1
            fx, fy = x1 - ox, y1 - oy
            denominator = dx * ey - dy * ex
            along = (fx * ey - fy * ex) / denominator
            across = (fx * dy - fy * dx) / denominator
            closer = ((np.abs(denominator) > 1e-12) & (along > 1e-6) & (along < best)
                      & (across >= 0.) & (across <= 1.))
            np.copyto(best, along, where=closer)
            np.copyto(indices, i, where=closer)
    return best, indices


def _in_box(px, py, cx, cy, w, h, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - cx, py - cy
    with np.errstate(invalid="ignore"):
        bx, by = c * dx + s * dy, -s * dx + c * dy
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
