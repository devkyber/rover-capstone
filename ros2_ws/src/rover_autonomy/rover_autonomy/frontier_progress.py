"""Progress towards one frontier, allowing a detour supported by Nav2 and odometry."""
import math


class FrontierProgress:
    def __init__(self, goal_seq, now):
        self.goal_seq = goal_seq
        self.started = now
        self.since = now
        self.direct_best = math.inf
        self.route_best = math.inf
        self.plan_stamp = -math.inf
        self.odom = None
        self.credit_origin = None
        self.route_credit = 0.0

    def update(self, goal_seq, now, pose, goal, plan, odom, threshold):
        """Return the time since the last verified advance for this goal.

        Each fresh plan can earn at most the physical movement since the last
        valid plan and only for a new shortest remaining route. A stationary
        shortcut updates the route floor without banking credit for later.
        """
        if goal_seq != self.goal_seq:
            return now - self.since
        direct = math.dist(pose[:2], goal[:2])
        advanced = direct < self.direct_best - threshold and math.isfinite(self.direct_best)
        if advanced or self.direct_best == math.inf:
            self.direct_best = direct

        remaining = plan.distance(pose, goal, now) if plan is not None and plan.stamp >= self.started else math.inf
        if not math.isfinite(remaining):
            self.odom = None
            self.credit_origin = None
            self.route_credit = 0.
        elif plan.stamp > self.plan_stamp:
            if plan.stamp - self.plan_stamp > plan.FRESH_S:
                self.odom = self.credit_origin = None
                self.route_credit = 0.
            if self.odom is not None and odom is not None and math.isfinite(self.route_best):
                step = math.dist(self.odom, odom)
                self.route_credit += min(max(0., self.route_best - remaining), step)
            self.odom = odom
            if self.credit_origin is None or odom is None:
                self.credit_origin = odom
            self.route_best = min(self.route_best, remaining)
            self.plan_stamp = plan.stamp

        physically_advanced = (self.credit_origin is not None and self.odom is not None and
                               math.dist(self.credit_origin, self.odom) >= threshold)
        if advanced or (self.route_credit >= threshold and physically_advanced):
            self.since = now
            self.route_credit = 0.
            self.credit_origin = self.odom
        return now - self.since
