"""Fresh Nav2 obstacles affecting the travel or turn at a SLAM frontier."""
import math

import numpy as np

from .explore_budget import ReturnRoutes
from .frontier_tour import observed_footprints


class FrontierCostmap:
    """Consume aligned full global costmaps; never turn a costmap into a SLAM observation."""
    MAX_AGE_NS = 2_500_000_000    # global costmap publishes at 1 Hz

    def __init__(self):
        self.message = self.map = self.last_message = self.lethal = self.routes = None
        self.grid = self.geometry = self.inscribed = None
        self.interior = None
        self.stamp = 0

    def receive(self, msg, frame, now_ns):
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        i = msg.info
        age = now_ns-stamp
        if (msg.header.frame_id == frame and 0 < stamp and -50_000_000 <= age <= self.MAX_AGE_NS
                and (stamp > self.stamp or now_ns < self.stamp-50_000_000)
                and i.width > 0 and i.height > 0 and len(msg.data) == i.width*i.height):
            self.message, self.stamp = msg, stamp

    def _aligned_message(self, slam, grid, resolution, origin, now_ns):
        msg = self.message
        if msg is None or not -50_000_000 <= now_ns-self.stamp <= self.MAX_AGE_NS:
            return None
        i = msg.info
        q = i.origin.orientation
        sq = slam.info.origin.orientation
        if (msg.header.frame_id != slam.header.frame_id or grid.shape != (i.height, i.width)
                or not math.isclose(i.resolution, resolution, rel_tol=1e-6)
                or not all(abs(a-b) <= 1e-5 for a,b in zip(origin, (i.origin.position.x,i.origin.position.y)))
                or not all(abs(t.x)+abs(t.y)+abs(t.z)+abs(abs(t.w)-1.) <= 1e-6 for t in (q,sq))):
            return None
        return msg

    def update(self, slam, grid, resolution, origin, clearance, radius, now_ns, *, view_radius=None):
        msg = self._aligned_message(slam, grid, resolution, origin, now_ns)
        if msg is None:
            return None
        view_radius = radius if view_radius is None else view_radius
        geometry = resolution, origin, clearance, radius, view_radius
        if self.last_message is msg and self.map is slam and self.geometry == geometry:
            return self if self.routes is not None else None
        costs = np.asarray(msg.data, dtype=np.int8).reshape(grid.shape)
        # 100 is Nav2's LETHAL_OBSTACLE. Inscribed inflation (99) is already
        # padded. Smac rejects that cell as an exact goal, so apply it only
        # to standing cells and keep it out of the graph's physical obstacles.
        # A measured obstacle in a SLAM blind patch must also block a
        # stood-pose connector. It contributes occupancy, never observed floor.
        lethal = (costs == 100) & (grid < 65)
        inscribed = (costs == 99) & (grid >= 0) & (grid <= 25)
        self.last_message, self.map = msg, slam
        if not (lethal.any() or inscribed.any()):
            self.routes = self.geometry = None
            return None
        # SLAM can republish a stamp with identical geometry. Keep the graph
        # and its distance fields in that case, but validate every new pair.
        rebuild = (self.geometry != geometry or not np.array_equal(lethal, self.lethal)
                   or not np.array_equal(grid, self.grid))
        if rebuild:
            self.geometry, self.lethal, self.grid = geometry, lethal, grid.copy()
            blocked_grid = np.where(lethal, 100, grid)
            self.routes = ReturnRoutes(blocked_grid, resolution, origin, clearance, blind_radius=radius)
            self.standing = observed_footprints(blocked_grid, resolution, view_radius)
            self.radius = radius
        if rebuild or not np.array_equal(inscribed, self.inscribed):
            self.inscribed = inscribed
            self.interior = self.standing & ~inscribed
        return self

    def reobservation_ready(self, slam, grid, resolution, origin, now_ns):
        """Distinguish a fresh exhausted search from missing/stale geometry."""
        return self._aligned_message(slam, grid, resolution, origin, now_ns) is not None

    def reobservation_pose(self, slam, grid, resolution, origin, clearance, radius,
                           now_ns, pose, target, tried):
        """Find a short move on observed floor before retrying a failed point goal."""
        msg = self._aligned_message(slam, grid, resolution, origin, now_ns)
        if msg is None:
            return None
        # Include standing-footprint clearance beyond the largest reachable
        # step. Build the route graph only over this window.
        step_limit = 3 * radius
        col, row = (math.floor((p - o) / resolution) for p, o in zip(pose[:2], origin))
        pad = math.ceil((step_limit + max(radius, clearance)) / resolution) + 1
        x0, x1 = max(0, col - pad), min(grid.shape[1], col + pad + 1)
        y0, y1 = max(0, row - pad), min(grid.shape[0], row + pad + 1)
        if x1 <= x0 or y1 <= y0:
            return None
        costs = np.asarray(msg.data, dtype=np.int8).reshape(grid.shape)[y0:y1, x0:x1]
        grid = grid[y0:y1, x0:x1]
        origin = origin[0] + x0 * resolution, origin[1] + y0 * resolution
        occupied = (costs == 100) | (grid >= 65)
        observed = np.where(occupied, 100, np.where(costs < 0, -1, grid))
        centre_blocked = costs >= 99
        routes = ReturnRoutes(observed, resolution, origin, clearance, blind_radius=radius,
                              centre_blocked=centre_blocked)
        reachable = routes.reachable_viewpoints(pose, max_route_m=step_limit)
        if reachable is None:
            return None
        # Leave room for the heading change and for Nav2 to distinguish the
        # new viewpoint from its current position and the original endpoint.
        rows, cols = np.nonzero(reachable & observed_footprints(observed, resolution, radius))
        x = origin[0] + (cols + .5) * resolution
        y = origin[1] + (rows + .5) * resolution
        remaining = np.hypot(x - target[0], y - target[1])
        usable = (remaining >= radius) & (remaining <= math.dist(pose[:2], target[:2]) + radius)
        for previous in (pose, *tried):
            usable &= np.hypot(x - previous[0], y - previous[1]) >= radius
        if not usable.any():
            return None
        best = np.argmin(np.where(usable, remaining, np.inf))
        px, py = float(x[best]), float(y[best])
        return px, py, math.atan2(target[1] - py, target[0] - px)

    def _home_clear(self, home):
        r = self.routes.resolution
        reach = math.ceil(getattr(self, "radius", 0.) / r)
        col, row = (math.floor((p - o) / r) for p, o in zip(home[:2], self.routes.origin))
        rows, cols = self.lethal.shape
        for i in range(max(0, row - reach), min(rows, row + reach + 1)):
            for j in range(max(0, col - reach), min(cols, col + reach + 1)):
                if self.lethal[i, j] and math.hypot((j + .5) * r + self.routes.origin[0] - home[0],
                                                    (i + .5) * r + self.routes.origin[1] - home[1]) <= getattr(self, "radius", 0.) + r:
                    return False
        return True

    def eligible(self, pose, targets, home=None, budget=None, detour=1., base_routes=None, travelled=math.inf):
        """Respect current outward geometry, and current home geometry if a budget is known."""
        # Home keeps its wall allowance only while no newly observed obstacle
        # covers the footprint the rover needs to stand there again.
        stood = home if home is not None and self._home_clear(home) else None
        out = self.routes.distances(pose[:2], targets, "rover", rover=pose, home=stood)
        priced = home is not None and budget is not None
        back = self.routes.distances(home[:2], targets, "home", home=stood) if priced else []
        if priced and base_routes is not None and math.isfinite(travelled) and any(not math.isfinite(d) for d in back):
            # The existing battery policy can price a previously disconnected
            # static map using the driven trail. Keep that fallback unless a
            # newly observed obstacle actually removed a mapped route home.
            mapped = base_routes.distances(home[:2], targets, "home", home=home)
            back = [out[k]+travelled if not math.isfinite(d) and not math.isfinite(mapped[k]) else d
                    for k,d in enumerate(back)]
        result = []
        for k, (xy, distance) in enumerate(zip(targets, out)):
            col, row = (math.floor((p-o)/self.routes.resolution) for p,o in zip(xy, self.routes.origin))
            fits = (0 <= row < self.interior.shape[0] and 0 <= col < self.interior.shape[1]
                    and self.interior[row,col])
            result.append(bool(fits and math.isfinite(distance)
                               and (not priced or detour*(distance+back[k]) <= budget)))
        return result
