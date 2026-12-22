"""Bounds and connected intermediate targets for a live, axis-aligned Nav2 grid."""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GoalGrid:
    frame: str
    stamp_ns: int
    resolution: float
    width: int
    height: int
    origin: tuple
    costs: object

    MAX_AGE_NS = 2_500_000_000  # full global grid at 1 Hz

    @classmethod
    def from_message(cls, message, frame, now_ns):
        if message is None:
            return None
        i, header = message.info, message.header
        stamp = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
        q = i.origin.orientation
        origin = (i.origin.position.x, i.origin.position.y)
        if (header.frame_id != frame or not 0 < stamp
                or not -50_000_000 <= now_ns - stamp <= cls.MAX_AGE_NS
                or i.width <= 0 or i.height <= 0 or len(message.data) != i.width * i.height
                or not math.isfinite(i.resolution) or i.resolution <= 0
                or not all(map(math.isfinite, (*origin, q.x, q.y, q.z, q.w)))
                or abs(q.x) + abs(q.y) + abs(q.z) + abs(abs(q.w) - 1.) > 1e-6):
            return None
        return cls(frame, stamp, i.resolution, i.width, i.height, origin, message.data)

    @property
    def bounds(self):
        x, y = self.origin
        return x, y, x + self.width * self.resolution, y + self.height * self.resolution

    def cell(self, point):
        x, y = point[:2]
        if not math.isfinite(x) or not math.isfinite(y):
            return None
        # Match Costmap2D's half-open world bounds BEFORE computing any flat index.
        lo_x, lo_y, hi_x, hi_y = self.bounds
        if not (lo_x <= x < hi_x and lo_y <= y < hi_y):
            return None
        col, row = (math.floor((v - o) / self.resolution) for v, o in zip((x, y), self.origin))
        return (col, row) if 0 <= col < self.width and 0 <= row < self.height else None

    def intermediate(self, pose, target, margin):
        """Furthest progress toward the target in the start's free/unknown component.

        The ordinary Smac policy permits unknown cells. Occupied/inscribed cells
        and diagonal corner cutting remain excluded; Smac checks the full route.
        Keep the rover's standing radius inside the map so a resize boundary
        cannot become a nominal destination under the tyres.
        """
        start = self.cell(pose)
        if start is None or not all(map(math.isfinite, (*target[:2], margin))) or margin < 0:
            return None
        col, row = start
        if self.costs[row * self.width + col] >= 99:
            return None
        lo_x, lo_y, hi_x, hi_y = self.bounds
        margin = max(margin, self.resolution)
        distance = math.dist(pose[:2], target[:2])
        if distance <= margin:
            return None
        seen, queue, best = {start}, deque([start]), None
        best_remaining = distance - max(margin, 2 * self.resolution)
        while queue:
            col, row = queue.popleft()
            x = self.origin[0] + (col + .5) * self.resolution
            y = self.origin[1] + (row + .5) * self.resolution
            remaining = math.dist((x, y), target[:2])
            if (lo_x + margin <= x < hi_x - margin and lo_y + margin <= y < hi_y - margin
                    and remaining < best_remaining):
                best, best_remaining = (x, y), remaining
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                other = col + dx, row + dy
                a, b = other
                if (other not in seen and 0 <= a < self.width and 0 <= b < self.height
                        and self.costs[b * self.width + a] < 99):
                    seen.add(other)
                    queue.append(other)
        return best
