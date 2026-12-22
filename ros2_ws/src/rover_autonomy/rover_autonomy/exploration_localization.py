"""Mission policy for losing global localization during exploration."""
import math

from .localization_health import LEVELS, REPORT_TIMEOUT_S

CAUTIOUS_SPEED_PERCENT = 60.0
RETREAT_MIN_M = 0.30
RETREAT_MAX_M = 1.25
RETREAT_TIMEOUT_S = 30.0


def known_free_fraction(grid, resolution, origin, xy, radius):
    """Score a small neighborhood around a candidate, including off-map unknowns."""
    col, row = (math.floor((p - o) / resolution) for p, o in zip(xy, origin))
    if not (0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]):
        return 0.
    n = math.ceil(radius / resolution)
    cells = grid[max(0, row-n):row+n+1, max(0, col-n):col+n+1]
    return float(((cells >= 0) & (cells <= 25)).sum()) / (2*n + 1)**2


def prefer_mapped(frontiers, grid, resolution, origin, radius):
    if len(frontiers) < 2:
        return frontiers
    scores = [known_free_fraction(grid, resolution, origin, (f.x, f.y), radius) for f in frontiers]
    best = max(scores)
    return [frontier for frontier, score in zip(frontiers, scores) if score == best]


class ExplorationLocalization:
    def __init__(self):
        self.report = None
        self.anchor = self.candidate = None
        self.phase = "frontier"

    def observe(self, report, now):
        if not isinstance(report, dict):
            return
        stamp = report.get("stamp_s")
        state, observed = report.get("state"), report.get("observed_state")
        if (type(stamp) in (int, float) and math.isfinite(stamp) and 0 <= now-stamp <= REPORT_TIMEOUT_S
                and state in LEVELS and observed in LEVELS):
            if self.report is None or stamp > self.report[0] or now < self.report[0]:
                self.report = stamp, state, observed

    def status(self, now):
        if self.report is None or not 0 <= now-self.report[0] <= REPORT_TIMEOUT_S:
            return "lost", "lost"
        return self.report[1:]

    def remember(self, eligible_pose):
        # Wait for the next healthy decision before trusting a pose, since the
        # map TF correction and its health report arrive on different topics.
        if eligible_pose is not None and self.candidate is not None:
            self.anchor = self.candidate
        self.candidate = eligible_pose

    def step(self, state, ready, active_goal, terminal_result):
        """Drain the old action before the single retreat attempt in a loss episode."""
        if self.phase == "frontier":
            if state != "lost":
                return "explore"
            self.phase = "drain"
        if self.phase == "retreat":
            if active_goal and not terminal_result:
                return "returning" if ready else "cancel"
            self.phase = "wait"
        if terminal_result:
            return "consume"
        if self.phase == "drain":
            if active_goal:
                return "cancel"
            return "try_retreat" if ready else "hold"
        if state != "lost":
            self.phase = "frontier"
            return "explore"
        return "hold"

    def speed_limit(self, state):
        if state == "degraded" or self.phase in ("drain", "retreat"):
            return CAUTIOUS_SPEED_PERCENT
        return 0.0  # Nav2 SpeedLimit clear sentinel
