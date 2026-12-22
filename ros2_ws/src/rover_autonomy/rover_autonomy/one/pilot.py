"""Mission controller. All inputs are observations, in the starting frame."""
from itertools import chain
from math import atan2, cos, hypot, pi, sin
from pathlib import Path
from typing import NamedTuple

import numpy as np

from .crossing import Crossing, Look, look_angle
from .drive import Twist
from .front import TURN_RELEASE, TURN_START, review_ranges
from .home import Anchor
from .mapping import LOCAL_DEPTH_HALF, RES, Grid, cell, metric, outside_body, rotate, track_clusters
from .passage import Passage, learn
from .route import DROP_CLEARANCE, LOOKAHEAD, Viewpoint, plan, straight_connection
from .motion import (APPROACH_DISTANCE, LIDAR_MOTION_AGE, anticipate, approach_scale,
                     crossing_lines, crossing_risk, entry_risk, line_tracks)

RETREAT_SECONDS = 1.6
VIEW_TOLERANCE = .04
STRIP_VIEW_SECONDS = 4.
STRIP_BOUND = TURN_START - VIEW_TOLERANCE/8
REVIEW_TOLERANCE = .07
DOCK_TOLERANCE = .026
ARRIVAL_TOLERANCE = .065
GOAL_ROUTE_WAIT = 8.
LIP_VIEW_SECONDS = 4.


class LipSurvey(NamedTuple):
    """A fixed patch of the map. Only depth can retire its exact odometry IDs."""
    focus: frozenset
    pending: frozenset
    snapshot: frozenset
    centre: tuple
    radius: float

    @classmethod
    def start(cls, ids, world, eligible, group, radius):
        centre = world[group[0]]
        local = np.linalg.norm(world-centre, axis=1) <= radius
        # The camera aim covers a majority of the first group. Keep
        # adjacent cells of the same edge for subsequent range changes,
        # within a vehicle half-width of the nearest point.
        linked = np.zeros(len(ids), dtype=bool)
        linked[group] = True
        candidates = np.flatnonzero(eligible & local & ~linked)
        frontier = group
        while len(candidates) and len(frontier):
            delta = world[candidates, None, :]-world[frontier]
            adjacent = (np.linalg.norm(delta, axis=2) <= np.sqrt(2)*RES).any(axis=1)
            frontier = candidates[adjacent]
            linked[frontier] = True
            candidates = candidates[~adjacent]
        return cls(frozenset(ids[group]), frozenset(ids[linked]), frozenset(ids[local]),
                   tuple(centre), radius)

    def local_ids(self, lips):
        ids, world = lips
        return frozenset(ids[np.linalg.norm(world-self.centre, axis=1) <= self.radius])

    def update(self, lips):
        if lips is None:
            return None
        current = self.local_ids(lips)
        pending = current & self.pending
        # A new or reappearing local source invalidates the old review.
        # Changes elsewhere remain on the map and in the motion guard.
        if pending and current <= self.snapshot:
            return self._replace(pending=pending, snapshot=current)
        return None


class PausedReview(NamedTuple):
    heading: float
    error: float
    stopped: float
    point: np.ndarray


class FloorDeparture(NamedTuple):
    origin: np.ndarray
    target: np.ndarray
    heading: float
    until: float
    margin: float = 0.
    repeated: bool = False


def wrap(a):
    return (a + pi) % (2*pi) - pi


def limit(v, bound):
    return min(bound, max(-bound, v))


class Pilot:
    def __init__(self, max_speed, home=(0., 0., 0.)):
        self.max_speed = max_speed
        self.home = tuple(home)
        self.grid = Grid()
        self.anchor = None
        self.mode = "idle"
        self.look = self.approach_start = None
        self.surveyed = False
        self.return_reason = None
        self.goal = None
        self.tracks = []
        self.front = None
        self.initial_view = None
        self.floor_view = self.floor_origin = None
        self.lip_view = self.lip_retry = self.last_lip_area = None
        self.interrupted_lip = None
        self.yield_since, self.pending_yield, self.yielded = None, 0., 0.
        self.strip_origin = None
        self.strip_aim = self.departure = None
        self.strip_seen = None
        self.last_strip_exit = None
        self.floor_side = 0
        self.review_heading = None
        self.review_pending = False
        self.review_obstructed = False
        self.review_returns = {}
        self.paused_review = None
        self.review_limit = 3.5
        self.review_lips = self.review_budget = self.review_source = None
        self.depth_motion = ()
        self.walking_lines = ()
        self.people = ()
        self.next_social = 0.
        self.traffic = {}
        self.lanes = []
        self.passage = None
        self.dock = None
        self.last_scan = None
        self.ramp = .036
        self.last = Twist()
        self.route = np.empty((0, 2))
        self.avoid = []
        self.visits = []
        self.view = Viewpoint()
        self.abandoned = None
        self.detour = None
        self.recheck_target = None
        self.next_alternate = 0.
        self.side_stage = self.stage_origin = None
        self.frontier = False
        self.next_plan = self.next_map = 0.
        self.since = self.empty = self.progress = None
        self.finish_started = None
        self.reverse = False
        self.crossing = None
        self.delivery_ready = True
        self.pose = np.array(home, float)
        self.reason = "idle"
        self.blocked_since = None
        self.retreat_until = -1.

    def save(self, file):
        """Persist the map and its home together. Resume with a pose in this frame."""
        file = Path(file)
        tmp = file.with_suffix(".tmp")
        with tmp.open("wb") as stream:
            np.savez_compressed(stream, home=self.home, evidence=self.grid.evidence,
                                low=self.grid.low, bounds=self.grid.bounds,
                                anchor=self.anchor.points if self.anchor else np.empty((0, 2)))
        tmp.replace(file)

    @classmethod
    def restore(cls, file, max_speed):
        with np.load(file, allow_pickle=False) as state:
            pilot = cls(max_speed, state["home"])
            if len(state["anchor"]):
                pilot.anchor = Anchor(state["anchor"])
            for field in ("low", "bounds", "evidence"):
                setattr(pilot.grid, field, state[field])
            return pilot

    def command(self, mode, goal=None, *, reason="operator request"):
        if mode not in ("goto", "explore", "home", "idle"):
            raise ValueError(mode)
        if mode == "goto" and (goal is None or len(goal) not in (2, 3)
                               or not np.isfinite(goal).all()):
            raise ValueError("need x,y and optional yaw")
        if self.front is not None:
            self.front.reset()
            self.initial_view = None
        self.floor_view = self.floor_origin = None
        self.lip_view = self.lip_retry = self.last_lip_area = None
        self.interrupted_lip = None
        self.yield_since, self.pending_yield, self.yielded = None, 0., 0.
        self.strip_origin = None
        self.strip_aim = self.departure = None
        self.strip_seen = None
        self.last_strip_exit = None
        self.floor_side = 0
        self.review_heading = None
        self.review_pending = False
        self.review_obstructed = False
        self.review_returns.clear()
        self.walking_lines = ()
        self.paused_review = None
        self.review_lips = self.review_budget = self.review_source = None
        self.mode = mode
        self.look = None
        self.approach_start = self.pose[:2].copy() if mode == "goto" else None
        self.surveyed = False
        self.return_reason = reason if mode == "home" else None
        self.goal = self.home if mode == "home" else tuple(goal) if mode == "goto" else None
        self.next_plan = 0.
        self.new_area = 0
        self.passage = self.dock = None
        self.retry_at = 0.
        self.exhaustion = None
        self.last_gain = None
        self.crossing = None
        self.blocked_since = None
        self.retreat_until = -1.
        self.avoid.clear()
        self.visits.clear()
        self.view = Viewpoint()
        self.abandoned = None
        self.detour = None
        self.recheck_target = None
        self.next_alternate = 0.
        self.side_stage = self.stage_origin = None
        self.route = self.route[:0]
        self.since = self.empty = self.progress = None
        self.finish_started = None
        self.frontier = False

    @property
    def walking_line(self):
        return self.walking_lines[0] if self.walking_lines else None

    def output(self, v, reason):
        if v.x <= 0. or reason != "follow":
            self.departure = None
        if reason != "footprint":
            self.blocked_since = None
        self.last = v
        self.reason = reason
        return v

    def tick(self, now, predicted, scan, inverted=False, low=(), *, mounted=False, correct=True,
             depth=None, odom_marks=None):
        """Call once per fresh scan. No callbacks means Layer 0 expires autonomously."""
        elapsed = 0. if self.last_scan is None else now-self.last_scan
        if self.last_scan is not None:
            self.ramp = .036 * min(1., max(0., round(elapsed/.2, 6)))
        self.last_scan = now
        rays, valid = scan.hits(inverted)
        hits = rays[valid]
        tracking = hits
        if mounted:
            # In base_link, before either pivot history or live arc checks.
            # Match the mounted vehicle's inner exclusion (already removed
            # by scan_upright). The additional steering sweep is open space
            # where real objects can stand. Never mask depth or old world hits.
            if self.front is not None and self.front.self_half is not None:
                hits = hits[~(abs(hits) < self.front.self_half).all(axis=1)]
            tracking = hits[outside_body(hits)]
            outside = outside_body(rays, self.front)
            rays, valid = rays[outside], valid[outside]
        if valid.sum() < 10 or not np.isfinite(predicted).all():
            self.crossing = self.passage = self.dock = None
            self.floor_view = None
            self.lip_view = self.lip_retry = self.last_lip_area = None
            self.interrupted_lip = None
            self.yield_since, self.pending_yield = None, 0.
            self.strip_aim = None
            self.paused_review = None
            return self.output(Twist(), "sensor")
        external = rays[valid] if mounted else hits
        self.pose = np.asarray(predicted, float)
        self.tracks = track_clusters(now, self.pose, tracking, self.tracks)
        moving = [t for t in self.tracks if t.moving]
        self.lanes = [p for p in self.lanes if now-p.stamp < 90.]
        # Keep spatial samples only after a consistent displacement over time.
        for t in moving:
            if t.stamp != now or not t.history:
                continue
            for lane in self.lanes:
                lane.observe(t, now)
            stamp, start = t.history[0]
            delta = t.xy-start
            if now-stamp < 1.1 or np.linalg.norm(delta) < .38 or np.linalg.norm(
                    delta/(now-stamp)-t.velocity) > .13:
                continue
            learn(self.lanes, t, now, delta, now-stamp)
            for _, pt in (*t.history, (now, t.xy)):
                self.traffic[tuple(np.rint(pt*10))] = (pt, now)
        mapped = now >= self.next_map
        if mapped:
            home_range = np.linalg.norm(self.pose[:2] - self.home[:2])
            if self.anchor is None and home_range < .1 and len(external) >= 50:
                self.anchor = Anchor(rotate(external, self.pose[2])+self.pose[:2])
            if correct:
                if self.mode == "home" and self.anchor and home_range < .85:
                    self.pose = self.anchor.match(self.pose, external)
                else:
                    self.pose = self.grid.correct(self.pose, external)
            static = valid.copy()
            # A track at a turnaround can briefly have zero velocity.
            transient = [t for t in self.tracks if t.moving_until >= now or t.moving]
            if transient:
                world = rotate(rays, self.pose[2]) + self.pose[:2]
                for t in transient:
                    static &= np.sum((world-t.at(now))**2, axis=1) > .34**2
            self.grid.update(self.pose, rays, static, low)
            self.next_map = now + .28
        if depth is not None:
            had_lips = "drop_lips" in self.grid.depth_anchors
            low = self.grid.project_depth(self.pose, depth, odom_marks)
            if (had_lips and self.mode == "goto" and self.frontier and len(self.route)
                    and "drop_lips" in depth and not len(depth["drop_lips"])):
                # The staging waypoint may now be obsolete. Resolve the
                # route before choosing a view from its old tangent.
                self.next_plan = 0.
        if self.front is not None:
            preparing = (self.mode in ("goto", "home") and not len(self.route)
                         and self.review_budget is None and not self.passage and not self.crossing)
            self.front.track_turn_depth(now, self.pose, self.grid, depth, self.last,
                                        paused_review=self.paused_review is not None,
                                        prepare_review=preparing)
        if self.mode in ("idle", "done", "failed"):
            return self.output(Twist(), self.mode)
        if self.front is not None:
            # Heading evidence accumulates on fresh scans even when no
            # route exists yet and guard() has no request to evaluate.
            self.front.track_heading(now, self.pose[2])
            self.front.track_pivot(now, self.pose, hits)
        self.people = anticipate(self.pose, moving, self.depth_motion, now)
        if self.front is not None:
            before = self.walking_lines
            observed = line_tracks(self.pose, now, self.depth_motion, moving, scan, inverted)
            self.walking_lines = crossing_lines(before, self.pose, now, observed, scan, inverted, self.max_speed)
            if before and not self.walking_lines:
                self.next_plan = now
        if self.paused_review is not None and not self.same_review(now, depth):
            self.paused_review = None
        if self.people and now >= self.next_social:
            self.next_plan = 0.
            self.next_social = now + .45
        xy = self.pose[:2]
        target = self.dock if self.dock is not None else self.goal
        tolerance = DOCK_TOLERANCE if self.dock is not None else ARRIVAL_TOLERANCE
        arriving = target is not None and np.linalg.norm(xy - target[:2]) < tolerance
        if arriving and self.mode == "home" and len(self.goal) == 3:
            advance = self.home_pivot_approach(now, hits, low, moving)
            if advance is not None:
                return self.guard(advance, hits, moving, now, low)
        if arriving and not self.finish_approach(target, now, hits, low, moving):
            if len(self.goal) == 3:
                delta = wrap(self.goal[2] - self.pose[2])
                if abs(delta) > (.105 if self.mode == "home" else .075):
                    self.passage = self.crossing = None
                    return self.guard(Twist(w=limit(1.6*delta, .52)), hits, moving, now, low)
            self.mode = "done"
            return self.output(Twist(), "arrived")
        if self.since is None:
            self.since, self.progress = now, xy.copy()
        if np.linalg.norm(xy - self.progress) > .22:
            self.since, self.progress = now, xy.copy()
        if now - self.since > 14:
            if self.frontier and len(self.route):
                self.avoid.append(self.route[-1])
            self.since, self.next_plan = now, 0.
        resurveyed = False
        self.account_crossing_wait(now, elapsed, depth)
        if self.interrupted_lip is not None:
            lips = self.grid.depth_anchors.get("drop_lips")
            self.interrupted_lip = self.interrupted_lip.update(lips) if depth is not None else None
        if self.floor_view is not None:
            heading, direction, until = self.floor_view
            error = wrap(heading-self.pose[2])
            eligible = (self.can_review_floor(now, moving)
                        or (self.lip_view is not None and not len(self.route)
                            and self.lost_view_ready(now, depth)))
            tolerance = VIEW_TOLERANCE
            if self.lip_view is not None and not len(self.route):
                tolerance /= 4
            if self.strip_aim is not None:
                # A shallow reacquisition can finish on the same blind
                # strip if released at the wider inspection tolerance.
                eligible = eligible and not self.walking_lines
                tolerance /= 2
                if direction:
                    # Estimate how much of the glance already saw the
                    # full near track. This shapes the return curve only.
                    frames = self.front.frames
                    if (frames and -.05 <= now-frames[-1][0] < .15
                            and all((part == 0).any() for part in np.array_split(frames[-1][1][:, 0], 3))):
                        if self.strip_seen is None:
                            self.strip_seen = self.pose[2]
                    else:
                        self.strip_seen = None
                    # Only the original aim can be extended, within the
                    # same signed sweep and its original deadline.
                    if (eligible and now < until and heading == self.strip_aim
                            and abs(error) <= tolerance):
                        further = self.extend_strip_view(now, direction, hits, low)
                        if further is not None:
                            heading = further
                            self.floor_view = heading, direction, until
                            error = wrap(heading-self.pose[2])
            if self.lip_view is not None:
                lips = self.grid.depth_anchors.get("drop_lips")
                # Each source is withdrawn independently. A neighbour
                # appearing later cannot keep this inspection alive.
                self.lip_view = self.lip_view.update(lips) if depth is not None else None
                eligible = eligible and self.lip_view is not None and not self.walking_lines
                # Traffic cancelled a view before it could be sampled.
                # Remember the pending IDs, never the old turn or speed.
                # A fresh plan and live guards still decide what to do.
                if (self.lip_view is not None and not len(self.route) and self.mode == "goto"
                        and self.delivery_ready and self.empty is not None
                        and now < min(until, self.floor_search_deadline())
                        and np.linalg.norm(xy-self.floor_origin) < RES
                        and (self.walking_lines or self.review_traffic())):
                    self.interrupted_lip = self.lip_view
            if (eligible and now < until and direction*error > tolerance
                    and self.front.turn_clear(hits, low, rate=error/self.front.horizon)):
                return self.review_floor_turn(error, hits, moving, now, low)
            # Sample only from the new heading. Keep recent pivot returns
            # across this transition, including a hit that cancelled the view.
            if eligible and abs(error) <= tolerance and now < until:
                if direction:
                    # A lost route needs three new captures. Give delayed
                    # frames a forecast horizon to arrive, still within
                    # the original turn and search deadlines. Freshness
                    # of the window itself is checked independently.
                    lost = self.lip_view is not None and not len(self.route)
                    resample = self.front.horizon if lost else .55
                    self.floor_view = heading, 0, min(until, now+resample)
                    self.front.after = now
                    self.front.frames.clear()
                    self.front.sides.clear()
                    self.front.headings.clear()
                    self.front.headings.append((now, self.pose[2]))
                # A partial survey without a route needs a full window
                # for the next camera aim before its departure can begin.
                if (not self.front.clear(now) or
                        (self.lip_view is not None and not len(self.route) and len(self.front.frames) < 3)):
                    return self.output(Twist(), "resampling side floor")
                resurveyed = True
                if self.strip_aim is not None and not self.frontier:
                    margin = 0. if self.strip_seen is None else abs(wrap(self.pose[2]-self.strip_seen))
                    prior = self.last_strip_exit
                    repeated = (prior is not None and now < prior.until+STRIP_VIEW_SECONDS
                                and np.array_equal(prior.target, self.route[-1])
                                and np.linalg.norm(prior.origin-xy) <= LOOKAHEAD)
                    self.departure = FloorDeparture(xy.copy(), self.route[-1].copy(), self.pose[2],
                                                    now+3., margin, repeated)
                    self.last_strip_exit = self.departure
            self.lip_retry = None
            if resurveyed and self.lip_view is not None and depth is not None:
                if self.lip_view.focus - self.lip_view.pending:
                    self.lip_retry = self.lip_view, now+2., now+4.
            self.strip_aim = None
            self.floor_view = None
            self.lip_view = None
            self.next_plan = 0.
            if resurveyed:
                self.route = self.route[:0]
        if self.mode == "explore" and self.passage is None and self.crossing is None:
            room = (self.front.turn_clear(hits, low) if self.front is not None else
                    not any(len(q) and np.any(np.sum(np.square(q), axis=1) < .51**2)
                            for q in (hits, low)))
            if self.front is not None and not self.visits and now < self.next_plan:
                return self.output(Twist(), "resampling entry floor")
            if self.front is not None and not self.visits:
                # Evaluate the closest approach between observations as well.
                if entry_risk(self.people):
                    self.initial_view = None
                    if now-self.since >= 5.:
                        self.mode = "failed"
                    return self.output(Twist(), "yield at entry")
                # Turning room governs only the glance, never the decision
                # to follow a forward route. Check its own sweep in guard().
                if not room:
                    self.initial_view = None
                    if not self.front.clear(now) and now-self.since < .6:
                        return self.output(Twist(), "sampling entry floor")
                elif (self.initial_view is None and not self.next_plan and now-self.since < .6
                      and not self.front.clear(now)):
                    side = self.front.glance(now)
                    if side:
                        self.initial_view = self.entry_view(side, hits, low)
                        if self.initial_view is not None:
                            self.floor_origin = xy.copy()
                    else:
                        return self.output(Twist(), "sampling entry floor")
                if self.initial_view is not None:
                    error = wrap(self.initial_view-self.pose[2])
                    if abs(error) > .04 and now-self.since < 4.:
                        rate = limit(1.8*error, .38)
                        if not self.front.turn_clear(hits, low, rate=rate):
                            rate = limit(rate, abs(error)/self.front.horizon)
                        if self.front.turn_clear(hits, low, rate=rate):
                            return self.guard(Twist(w=rate), hits, moving, now, low)
                    self.initial_view = None
                    self.front.reset()
                    self.front.after = now
                    self.next_plan = now+.45
                    return self.output(Twist(), "resampling entry floor")
            if self.recheck_target is not None:
                if not mapped:
                    return self.output(Twist(), "rechecking forward route")
                self.next_plan = 0.
            turn = self.view.turn(self.pose, now, room)
            if turn is not None:
                self.next_plan = 0.
                return self.guard(Twist(w=turn), hits, moving, now, low)

        def arc_clear(heading):
            # The waypoint frame stays fixed as the rover turns. Check the
            # remaining sweep from the measured heading on every replan.
            angle = wrap(heading-self.pose[2])
            return self.front.turn_clear(hits, low, rate=angle/self.front.horizon)

        def first_clear(angle):
            # Evaluate the same lookahead and turn hysteresis as follow(),
            # without arming a turn while comparing candidates.
            if abs(angle) <= (TURN_RELEASE if self.front.turn_sign else TURN_START):
                # A just-completed turn invalidates the old floor. Wait for
                # samples from this heading before selecting another pivot.
                return (self.front.clear(now) or
                        (now-self.front.after < .55 and len(self.front.sides) < 3))
            if self.front.turn_sign and abs(angle) >= 2.8 and angle*self.front.turn_sign < 0:
                angle += self.front.turn_sign*2*pi
            return self.front.turn_clear(hits, low, rate=angle/self.front.horizon)

        half_width = self.front.half_width if self.front is not None else None
        if self.side_stage is not None:
            point, side, until = self.side_stage
            if (now >= until or self.people or not self.delivery_ready
                    or np.linalg.norm(xy-self.stage_origin[:2]) >= .25):
                self.side_stage = None
                self.route = self.route[:0]
                self.front.turn_sign = 0.
                self.next_plan = 0.
            elif mapped:
                self.next_plan = 0.
        # Traffic at the instant a goal route disappears can obscure the
        # only useful view. Try a fresh plan before spending that view.
        retry_view = self.review_pending and not self.review_traffic()
        if retry_view:
            self.review_pending = False
        if retry_view or now >= self.next_plan:
            old_route = self.route
            previous = self.recheck_target
            self.recheck_target = None
            if self.frontier and len(old_route):
                previous = old_route[-1]
            if self.mode == "explore":
                self.visits.append(xy.copy())
                area = np.count_nonzero(self.grid.evidence[self.grid.crop()] < 0)
                if self.last_gain is None or area > self.new_area + 200:
                    self.last_gain, self.new_area = now, area
                    self.exhaustion = now
                elif now - self.exhaustion > 85:
                    self.command("home", reason="no sustained coverage gain")
                elif now - self.last_gain > 15 and previous is not None:
                    self.avoid.append(previous)
                    self.last_gain = now
            nearby = [t.at(now) for t in self.tracks if t.moving_until >= now
                      and np.linalg.norm(t.velocity) < .16]
            self.traffic = {k: v for k, v in self.traffic.items() if now-v[1] < 90.}
            preferred = self.route if self.goal is not None and not self.frontier else ()
            traffic = [p for p, _ in self.traffic.values()]
            if self.side_stage is not None:
                # Recheck the same measured exit, relative to the original
                # body axes. A rotating camera must not move the waypoint.
                origin = self.pose.copy()
                origin[2] = self.stage_origin[2]
                leg, _ = plan(self.grid, origin, None, self.avoid, point, nearby, traffic,
                              escape_side=side, arc_clear=arc_clear, half_width=half_width)
                if len(leg) and np.array_equal(leg[-1], point):
                    self.route = leg
                    self.next_plan = now + 1.
                    return self.guard(self.follow(xy, hits, low), hits, moving, now, low)
                self.side_stage = None
                self.route = self.route[:0]
                self.front.turn_sign = 0.
                self.next_plan = 0.
                return self.output(Twist(), "side route unavailable")
            check_first = (self.front is not None and self.mode == "explore"
                           and self.passage is None and self.crossing is None
                           and self.delivery_ready and not self.people)
            self.route, self.frontier = plan(self.grid, self.pose, self.goal, self.avoid,
                                             previous, nearby, traffic, preferred, self.visits, self.view, self.people,
                                             self.mode == "home",
                                             (self.front is not None and self.mode == "explore"
                                              and (len(self.visits) == 1 or resurveyed)
                                              and self.front.clear(now)), half_width, 0, None,
                                             first_clear if check_first else None)
            if self.mode == "explore" and previous is not None and len(old_route) and len(self.route):
                # One transient return can replace a short forward leg with
                # a pivot. Keep only its target for one fresh map update.
                # A second rejection commits the newly planned alternative.
                if (self.front is not None and self.passage is None and self.crossing is None
                        and np.linalg.norm(previous-self.route[-1]) > .18
                        and self.abrupt_pivot(previous, xy)):
                    self.recheck_target = previous.copy()
                    self.route = self.route[:0]
                    self.view.position = self.view.aim = None
                    self.next_plan = self.next_map
                    return self.output(Twist(), "rechecking forward route")
                self.check_switch(now, previous, self.route[-1])
                self.check_detour(now, old_route, self.route)
            self.next_plan = now + 1.
            if not len(self.route):
                wait = 5. if self.mode == "explore" else GOAL_ROUTE_WAIT
                if self.empty is None:
                    self.empty = now
                    self.review_pending = (self.mode in ("goto", "home") and self.front is not None
                                           and (len(low) > 0 or bool(self.grid.depth_anchors))
                                           and self.review_traffic())
                    self.review_heading = self.retained_view(hits, low)
                elif (self.paused_review is not None and not self.review_traffic()
                      and scan.sees_past(rotate(self.paused_review.point-xy, -self.pose[2]), inverted)):
                    # Only a fresh unsuccessful plan can resume this aim.
                    self.resume_review(now)
                elif (now-self.empty < wait and retry_view or
                      now-self.empty <= wait and self.review_obstructed and not self.review_traffic()
                      and self.delivery_ready and (self.front.object_only or self.front.inspection_ready())):
                    # A rejected initial sweep never spent the view. Replan
                    # first, then test the live sweep again on this cadence.
                    # Keep the original no-route deadline while obstructed.
                    # A missing beam is not proof that a previously rejected
                    # arc opened. Reproject the blocker so a different clear
                    # arc remains available while its bearing is occluded.
                    inspection_hits = hits
                    for sign, point in list(self.review_returns.items()):
                        local = rotate(point-xy, -self.pose[2])
                        if scan.sees_past(local, inverted):
                            del self.review_returns[sign]
                        else:
                            inspection_hits = np.vstack((inspection_hits, local))
                    self.review_heading = self.retained_view(inspection_hits, low)
                # One transient doorway occlusion must not end a tour. Wait
                # stationary through several independent planning updates.
                if self.review_heading is not None:
                    wait = max(wait, self.review_limit+.55)
                if now - self.empty >= wait+self.yielded:
                    if self.mode == "explore":
                        self.command("home", reason="no reachable frontier")
                    else:
                        self.mode = "failed"
            else:
                self.empty = self.review_heading = None
                self.yield_since, self.pending_yield, self.yielded = None, 0., 0.
                self.interrupted_lip = None
                self.review_pending = False
                self.review_obstructed = False
                self.review_returns.clear()
                self.paused_review = None
        if not len(self.route):
            if self.review_heading is not None:
                error = wrap(self.review_heading-self.pose[2])
                if (abs(error) > REVIEW_TOLERANCE and now-self.empty < self.review_limit
                        and (not self.people or self.mode in ("goto", "home"))
                        and self.delivery_ready and self.review_depth_clear(depth)):
                    if not self.front.turn_clear(hits, low, rate=error/self.front.horizon):
                        if (self.review_source is not None and self.review_budget is not None
                                and self.front.blocker is not None and self.front.blocker[0] == "lidar"
                                and (self.paused_review is not None or self.last.w*error > 0)):
                            point = rotate(self.front.blocker[1], self.pose[2])+xy
                            self.paused_review = PausedReview(self.review_heading, error, now, point)
                            self.review_heading = None
                            return self.output(Twist(), "turn blocked")
                        self.review_heading = None
                        self.paused_review = None
                        self.next_plan = now
                        return self.output(Twist(), "no route")
                    self.paused_review = None
                    # Keep the same target and deadline through a brief
                    # crossing. Never start another sweep or turn into it.
                    if self.review_traffic():
                        return self.output(Twist(), "yield during depth review")
                    request = Twist(w=limit(1.8*error, .38))
                    if not self.front.turn_clear(hits, low, rate=request.w):
                        request = Twist(w=limit(error/self.front.horizon, .38))
                    return self.guard(request, hits, moving, now, low)
                self.review_heading = None
                self.next_plan = now
            # A low-value staging route may disappear just before the
            # edge enters stereo range. Look in place first. A short
            # approach needs its own measured path on every tick.
            if not self.lost_view_ready(now, depth):
                self.lip_retry = None
            else:
                departure = self.lip_departure(xy, now, moving, depth)
                spacing = RES if self.lip_retry else .60
                # With less than one forecast horizon left at one cell
                # per horizon, a full cell may be unreachable after a
                # dropout. Recompute the view from actual partial travel.
                if self.lip_retry and self.lip_retry[1]-now < self.front.horizon:
                    spacing = RES/4
                staged = (self.floor_origin is None
                          or (self.interrupted_lip is not None and not self.people
                              and not any(t.moving_until >= now for t in self.tracks))
                          or np.linalg.norm(xy-self.floor_origin) >= spacing)
                view = self.approach_view(now, hits, low) if staged else None
                # While the planner still has no route, only a measured
                # departure from the partial survey can move us closer.
                if self.lip_retry and (view is None or not view[0]):
                    if departure and self.survey_approach_clear(now, departure.x):
                        return self.guard(departure, hits, moving, now, low)
                    return self.output(Twist(), "no route")
                if view is not None:
                    angle, survey = view
                    if angle:
                        self.interrupted_lip = None
                        self.lip_retry = None
                        self.lip_view = self.last_lip_area = survey
                        self.floor_origin = xy.copy()
                        self.floor_side = 0
                        until = min(now+LIP_VIEW_SECONDS, self.floor_search_deadline())
                        self.floor_view = self.pose[2]+angle, np.sign(angle), until
                        return self.review_floor_turn(angle, hits, moving, now, low)
                    speed = min(self.max_speed, 2*RES/self.front.horizon, self.last.x+self.ramp)
                    if self.survey_approach_clear(now, speed):
                        return self.guard(Twist(x=speed), hits, moving, now, low)
            return self.output(Twist(), "no route")
        if self.side_stage is not None:
            return self.guard(self.follow(xy, hits, low), hits, moving, now, low)
        if self.mode == "goto" and not self.frontier and self.crossing is None:
            # Look before braking distance consumes the lateral staging margin.
            # Only make one observation turn, in a clear straight approach.
            if self.approach_start is not None and np.linalg.norm(xy-self.approach_start) >= .85:
                self.approach_start = None
                dx, dy = rotate(np.asarray(self.goal[:2])-xy, -self.pose[2])
                if dx > 2.5 and abs(dy) < .25 and self.passage is None and not len(low):
                    angle = look_angle(hits)
                    if angle:
                        self.look = Look(self.pose[2], angle, now)
            if self.look is not None:
                self.look.observe(self.pose, moving, now)
                turn = self.look.command(self.pose[2], now)
                if turn is not None:
                    return self.guard(turn, hits, moving, now, low)
                if self.front is None:
                    self.crossing = self.look.passage(self.pose, self.grid, now, self.max_speed)
                self.look = None
                self.surveyed = True
            if self.front is None and self.surveyed and self.crossing is None and self.passage is None and not len(low):
                self.crossing = Crossing.near_pass(self.pose, self.goal, moving, now, self.max_speed)
        if self.passage is not None:
            p = self.passage
            if now-p.start > 42 or p.lane.stamp < now-10:
                self.retry_at = now+8.
                self.passage = self.dock = None
            elif p.gap(xy) < (-1.04 if self.mode == "explore" else -.91):
                self.passage = self.dock = None
        # The fixed-yaw staging controllers need lateral or reverse floor.
        # With a forward camera keep the planned route and pace it against
        # the observed walking line instead of taking an unexecutable dock.
        if self.front is None and self.passage is None and self.crossing is None and now >= self.retry_at:
            self.passage = Passage.propose(self.lanes, xy, self.route, now, self.grid,
                                           self.goal, self.mode == "explore", self.max_speed)
            if self.passage:
                self.dock = self.passage.dock
        if self.dock is not None:
            self.route[-1] = self.dock
        if self.departure is not None and (self.walking_lines or not self.can_review_floor(now, moving)):
            self.departure = None
        request = self.lip_departure(xy, now, moving, depth)
        if request is None:
            request = self.follow(xy, hits, low)
        if (request.x > 0 and self.mode == "goto" and self.frontier
                and depth is not None and "drop_lips" in self.grid.depth_anchors
                and self.can_review_floor(now, moving) and not self.walking_lines
                and (self.floor_origin is None or np.linalg.norm(xy-self.floor_origin)
                     >= (RES if self.lip_retry else .60))):
            view = self.approach_view(now, hits, low)
            if view is not None:
                self.lip_retry = None
                angle, self.lip_view = view
                self.last_lip_area = self.lip_view
                self.floor_origin = xy.copy()
                self.floor_side = 0
                self.floor_view = self.pose[2]+angle, np.sign(angle), now+LIP_VIEW_SECONDS
                return self.review_floor_turn(angle, hits, moving, now, low)
        # Traffic can flip the lookahead across a jamb during a short
        # approach to turning room. Replan before changing the axle angle
        # in this gap. Do not extend the approach's original deadline.
        if (self.front is not None and request.w and not request.x and not request.y
                and self.passage is None and self.crossing is None and self.people
                and self.mode in ("home", "goto") and self.delivery_ready
                and self.front.staging(now, self.pose)):
            self.next_plan = now
            return self.output(Twist(), "yield during staged turn")
        if (self.front is not None and request.w and not request.x and not request.y
                and self.passage is None and self.crossing is None and not self.people
                and self.mode in ("explore", "home", "goto") and self.delivery_ready
                and (self.front.stage_start is not None
                     or not self.front.turn_clear(hits, low, rate=request.w))):
            # While the last side leg suppresses a repeated detour, GOTO
            # can still use the same measured forward exit as HOME. Keep
            # the goal and final orientation unchanged.
            retry_side = (self.stage_origin is None
                          or np.linalg.norm(xy-self.stage_origin[:2]) >= .60)
            approach = None
            if self.mode != "goto" or not retry_side:
                approach = self.front.turn_approach(self.grid, self.pose, hits, low, now,
                                                    min(self.max_speed, self.last.x+self.ramp))
            if approach is not None:
                request = approach
            elif (self.dock is None and now >= self.next_alternate
                  and retry_side
                  and not self.front.turn_clear(hits, low, rate=request.w)):
                # A turn away from a corner is useful only if it serves an
                # actual connected destination. Never reverse the command
                # blindly or exchange HOME for a different mission.
                self.next_alternate = now + 1.
                side = -1 if request.w > 0 else 1
                paused = [t.at(now) for t in self.tracks if t.moving_until >= now
                          and np.linalg.norm(t.velocity) < .16]
                # A shallow diagonal can clear a rear corner when a full
                # quarter turn would sweep the other axle into it.
                hint = xy + rotate([.55, side*.55], self.pose[2]) if self.goal is not None else None
                alternate, _ = plan(self.grid, self.pose, None, self.avoid, hint, paused=paused,
                                    traffic=[p for p, _ in self.traffic.values()], visits=self.visits,
                                    people=self.people, escape_side=side, arc_clear=arc_clear, half_width=half_width)
                if len(alternate):
                    if self.goal is not None:
                        self.stage_origin = self.pose.copy()
                        self.side_stage = alternate[-1].copy(), side, now+10.
                    self.route, self.frontier = alternate, True
                    self.view.position = self.view.aim = None
                    self.front.turn_sign = 0.
                    self.next_plan = now + 1.
                    request = self.follow(xy, hits, low)
        result = self.guard(request, hits, moving, now, low)
        if (request.x > 0 and self.reason == "waiting for D455 floor"
                and self.can_review_floor(now, moving)):
            if self.mode in ("goto", "home") and not self.walking_lines:
                angle = self.strip_view(now, hits, low, depth)
                if angle is not None:
                    self.strip_origin = xy.copy()
                    self.strip_seen = None
                    self.strip_aim = self.pose[2]+angle
                    self.floor_view = self.strip_aim, np.sign(angle), now+STRIP_VIEW_SECONDS
                    return self.review_floor_turn(angle, hits, moving, now, low)
            side = self.front.glance(now)
            if side and self.front.sides[0][0] > self.front.after:
                # A new obstruction on the opposite edge can enter the
                # camera strip during a single doorway approach. Require
                # net displacement before reconsidering it to avoid a
                # stationary left/right oscillation.
                opposite = self.mode in ("goto", "home") and side == -self.floor_side
                spacing = self.front.half_width if opposite else .60
                if self.floor_origin is not None and np.linalg.norm(xy-self.floor_origin) < spacing:
                    return result
                heading = self.entry_view(side, hits, low)
                if heading is not None:
                    self.floor_origin = xy.copy()
                    self.floor_side = side
                    self.floor_view = heading, side, now+4.
                    self.front.turn_sign = 0.
                    return self.review_floor_turn(wrap(heading-self.pose[2]), hits, moving, now, low)
        return result

    def strip_view(self, now, hits, low, depth=None):
        """One shallow view of missing ground, preserving a forward departure."""
        xy, f = self.pose[:2], self.front
        # Once a successful review led to measured progress, the next
        # unseen patch can start before a full vehicle half-width.
        spacing = f.half_width
        prior = self.last_strip_exit
        if (prior is not None and not self.frontier and now < prior.until
                and np.array_equal(prior.target, self.route[-1])
                and np.linalg.norm(xy-prior.origin) >= f.half_width/2):
            spacing /= 2
        # A staged lip inspection (side zero) cannot answer a later
        # missing-track question after depth withdraws the last lip.
        # Keep the original spacing for another lip or strip inspection.
        # Unrelated retained edges can survive this local withdrawal.
        # Require a complete source snapshot before using the local test.
        withdrawn = False
        if not self.frontier and not self.floor_side and depth is not None and "drop_lips" in depth:
            lips = self.grid.depth_anchors.get("drop_lips")
            count = len(depth["drop_lips"])
            withdrawn = (not count or (self.last_lip_area is not None and lips is not None
                                       and len(lips[0]) == count and not self.last_lip_area.local_ids(lips)))
        if ((self.strip_origin is not None and np.linalg.norm(xy-self.strip_origin) < spacing)
                or (not withdrawn and self.floor_origin is not None
                    and np.linalg.norm(xy-self.floor_origin) < f.half_width)):
            return None
        strip = f.missing_strip(now)
        if strip is None:
            return None
        dx, dy = self.lookahead(xy, np.linalg.norm(self.route-xy, axis=1))
        tangent = wrap(atan2(dy, dx)-self.pose[2])
        options = [a for a, _ in f.floor_angles(strip[None], VIEW_TOLERANCE)]
        # Every candidate covers the missing strip. Prefer a distinct
        # view that still leaves a tolerance before a turn back.
        options.sort(key=lambda a: abs(abs(a) - TURN_START + VIEW_TOLERANCE))
        if not self.frontier:
            aligned = f.observed_heading(tangent, VIEW_TOLERANCE)
            views = []
            goal = self.route[-1]-xy
            if np.linalg.norm(goal) > LOOKAHEAD:
                bearing = wrap(atan2(goal[1], goal[0])-self.pose[2])
                # When the grid tangent and goal straddle straight ahead,
                # both may be inside turn release despite their difference.
                aligned_corridor = (abs(bearing-tangent) <= TURN_RELEASE
                                    or max(abs(bearing), abs(tangent)) <= TURN_RELEASE)
                if (len(hits) and aligned_corridor and f.repeated_bins().any()
                        and straight_connection(self.grid, xy, self.route[-1], f.half_width) is not None):
                    views = self.corridor_views(np.asarray(hits), bearing, tangent)
                if abs(bearing-tangent) <= TURN_START:
                    aligned = f.observed_heading(bearing, VIEW_TOLERANCE) or aligned
            if aligned is not None:
                options.insert(0, aligned)
            options = views + options
        for angle in options:
            if abs(angle-tangent) < TURN_START and f.turn_clear(hits, low, rate=angle/f.horizon):
                return angle
        return None

    def extend_strip_view(self, now, direction, hits, low):
        """Finish a truncated glance along a confirmed straight leg."""
        f = self.front
        if (self.frontier or self.strip_origin is None or not f.frames or self.strip_seen is not None
                or np.linalg.norm(self.pose[:2]-self.strip_origin) >= RES):
            return None
        stamp, patch = f.frames[-1]
        if not (-.05 <= now-stamp < .15 and (patch == 0).any() and not (patch > 0).any()):
            return None
        xy = self.pose[:2]
        offset = self.route[-1]-xy
        if (np.linalg.norm(offset) <= LOOKAHEAD
                or straight_connection(self.grid, xy, self.route[-1], f.half_width) is None):
            return None
        bearing = atan2(offset[1], offset[0])
        heading = bearing + direction*(STRIP_BOUND)
        extra = direction*wrap(heading-self.strip_aim)
        remaining = wrap(heading-self.pose[2])
        if (0 < extra < TURN_START and direction*remaining > VIEW_TOLERANCE/2
                and f.turn_clear(hits, low, rate=remaining/f.horizon)):
            return heading
        return None

    def corridor_views(self, hits, bearing, tangent):
        """Prefer the side with more room to rejoin a confirmed straight route."""
        choices = []
        # Bearing can differ from the grid tangent by part of a cell.
        # Keep both sightlines inside the controller's forward range.
        for side in (-1, 1):
            aim = bearing + side*(TURN_START - VIEW_TOLERANCE/2)
            angle = tangent + limit(aim-tangent, STRIP_BOUND)
            if abs(angle) < 3*VIEW_TOLERANCE:
                continue
            axis = np.array([cos(angle), sin(angle)])
            along = np.clip(hits @ axis, 0., LOOKAHEAD)
            gap = np.linalg.norm(hits-along[:, None]*axis, axis=1).min()
            if gap >= self.front.half_width:
                choices.append((-gap, abs(angle), angle))
        # In open space there is no nearby wall to favour. Keep the
        # measured optical preference rather than resolving a scan tie.
        if len(choices) == 2 and min(-item[0] for item in choices) > LOOKAHEAD:
            return []
        return [angle for _, _, angle in sorted(choices)]

    def lip_departure(self, xy, now, moving, depth):
        """Keep the surveyed heading briefly instead of turning back into a blind strip."""
        if self.lip_retry is None:
            return None
        ready = self.can_review_floor(now, moving) if len(self.route) else self.lost_view_ready(now, depth)
        survey, advance_until, until = self.lip_retry
        survey = survey.update(self.grid.depth_anchors.get("drop_lips"))
        if (now >= until or self.mode != "goto" or not self.frontier or self.floor_side
                or self.walking_lines or not ready
                or depth is None or survey is None
                or np.linalg.norm(xy-self.floor_origin) >= 2*RES):
            self.lip_retry = None
            return None
        # With no route to fall back on, wait through a blank frame.
        # Require a fresh complete window before resuming, and never
        # renew the original time or distance budgets.
        frames = self.front.frames
        blank = (not len(self.route) and len(frames) == 3 and now-frames[0][0] <= .55
                 and -.05 <= now-frames[-1][0] < .30 and any((p < 0).all() for _, p in frames)
                 and not any((p > 0).any() for _, p in frames))
        # Resampling can first report a clear pair before the third
        # frame arrives. Wait for it without spending a second view.
        filling = (not len(self.route) and len(frames) == 2 and self.front.clear(now)
                   and now-frames[0][0] <= .55)
        if blank or filling:
            self.lip_retry = survey, advance_until, until
            return None
        if not self.front.clear(now) or (not len(self.route) and (len(frames) < 3 or now-frames[0][0] > .55)):
            advance_until = min(advance_until, now)
        self.lip_retry = survey, advance_until, until
        if now >= advance_until:
            return None
        # One cell changes the range to the remaining edge. Require a
        # measured connection towards the stage and keep the usual guard.
        width = self.front.half_width
        delta = (self.route[-1] if len(self.route) else np.asarray(self.goal[:2]))-xy
        ahead = rotate([width, 0.], self.pose[2])
        distance = np.linalg.norm(delta)
        if (distance > width and np.linalg.norm(delta-ahead) < distance-RES
                and straight_connection(self.grid, xy, xy+ahead, width) is not None):
            return Twist(x=min(self.max_speed, RES/self.front.horizon, self.last.x+self.ramp))
        return None

    def floor_search_deadline(self):
        return self.empty+GOAL_ROUTE_WAIT+self.yielded

    def account_crossing_wait(self, now, elapsed, depth):
        """Allow one extra inspection's worth of time spent yielding during a route search."""
        if (self.mode != "goto" or len(self.route) or self.front is None or self.empty is None
                or now >= self.floor_search_deadline() or self.yielded >= LIP_VIEW_SECONDS
                or not self.delivery_ready or not 0. < elapsed <= .2
                or depth is None or "drop_lips" not in self.grid.depth_anchors
                or self.review_heading is not None or self.review_budget is not None):
            self.yield_since, self.pending_yield = None, 0.
            return
        # A crossing may be over while the tracker is still coasting.
        # If motion resumes, save only the preceding stationary interval.
        # It cannot affect planning until all traffic checks have cleared.
        if self.last != Twist():
            if self.yield_since is not None and not self.walking_lines:
                self.pending_yield += max(0., now-elapsed-self.yield_since)
            self.yield_since = None
        elif self.yield_since is None:
            # An old projected line alone cannot start a new wait.
            for line in self.walking_lines:
                stamp = line.stamp if line.estimate is None else line.estimate.stamp
                if 0. <= now-stamp <= LIDAR_MOTION_AGE:
                    self.yield_since = now
                    break
        if ((self.pending_yield or self.yield_since is not None) and not self.walking_lines
                and not self.people and not any(t.moving_until >= now for t in self.tracks)):
            # Only a completed yield counts. Replan before any new
            # view. Existing turn, departure and sensor clocks never move.
            if self.yield_since is not None:
                self.pending_yield += now-self.yield_since
            self.yielded = min(LIP_VIEW_SECONDS, self.yielded+self.pending_yield)
            self.yield_since, self.pending_yield = None, 0.
            self.next_plan = now

    def lost_view_ready(self, now, depth):
        """Keep a floor inspection inside the bounded GOTO search window."""
        return (self.mode == "goto" and self.front is not None and self.delivery_ready
                and self.empty is not None and now < self.floor_search_deadline()
                and self.review_heading is None and self.paused_review is None and not self.review_obstructed
                and self.review_budget is None and not self.walking_lines and not self.review_traffic()
                and self.look is None and self.passage is None and self.crossing is None and self.dock is None
                and self.front.stage_start is None and self.side_stage is None and self.view.aim is None
                and depth is not None and "drop_lips" in self.grid.depth_anchors)

    def survey_approach_clear(self, now, speed):
        # Include coasting tracks even after the fresh observation window.
        # Check relative motion for the whole forecast, including behind.
        tracks = list(self.people)
        for t in self.tracks:
            if t.moving or t.moving_until >= now:
                tracks.append((rotate(t.at(now)-self.pose[:2], -self.pose[2]),
                               rotate(t.velocity, -self.pose[2])))
        for xy, velocity in tracks:
            relative = velocity - np.array([speed, 0.])
            t = np.clip(-xy @ relative/max(1.e-9, relative @ relative), 0., self.front.horizon)
            if not np.linalg.norm(xy+t*relative) > APPROACH_DISTANCE:
                return False
        return True

    def approach_view(self, now, hits, low):
        """Inspect a goal-blocking edge before the staged leg loses stereo range."""
        f = self.front
        if (len(f.frames) != 3 or now-f.frames[0][0] > .55 or f.patch_geometry[0] is None
                or (not f.clear(now) and f.missing_strip(now) is None)):
            return None
        ids, world = self.grid.depth_anchors["drop_lips"]
        delta = world-self.pose[:2]
        target = np.asarray(self.goal[:2])-self.pose[:2]
        length = np.linalg.norm(target)
        if length <= RES:
            return None
        axis = target/length
        along = delta @ axis
        lateral = np.linalg.norm(delta-along[:, None]*axis, axis=1)
        near, _ = review_ranges()
        distance = np.linalg.norm(delta, axis=1)
        lost = not len(self.route)
        relevant = (np.linalg.norm(self.grid.local_lips, axis=1) < near+f.half_width if lost
                    else np.linalg.norm(world-self.route[-1], axis=1) < near)
        eligible = ((along > 0.) & (along <= length) & (lateral <= DROP_CLEARANCE)
                    & (distance >= near) & relevant)
        if self.lip_retry:
            eligible &= np.array([k in self.lip_retry[0].pending for k in ids])
        elif lost and self.interrupted_lip is not None:
            eligible &= np.array([k in self.interrupted_lip.pending for k in ids])
        if not eligible.any():
            return None
        first = np.where(eligible, distance, np.inf).argmin()
        # The published lip is inset from the observed edge. Include the
        # next grid cell and room for the floor beyond it. Only depth
        # memory knows the original ray and can withdraw a lip.
        group = np.flatnonzero(eligible & (np.linalg.norm(world-world[first], axis=1) <= 3*RES))
        group = group[np.argsort(distance[group], kind="stable")]
        # Map correction can change after the edge was registered.
        # Use the map to select route blockers, then aim at their current
        # camera-relative positions in the same frame as the floor bins.
        local = self.grid.local_lips[group, None, :]
        preview = local + np.arange(4)[:, None]*RES*rotate(axis, -self.pose[2])
        survey = LipSurvey.start(ids, world, eligible, group, f.half_width)
        views = f.floor_angles(preview, VIEW_TOLERANCE)
        fallback = ()
        if lost and self.lip_retry is None and len(survey.pending) > len(group) and f.clear(now):
            # A connected edge extends beyond the first aim. Prefer
            # a view with half a cell of range to spare so the next
            # segment can enter the image on a short departure. Keep
            # the original pivot if no measured approach is available.
            fallback = views
            preview = np.concatenate((preview, preview+[RES/2, 0.]), axis=1)
            views = f.floor_angles(preview, VIEW_TOLERANCE)
        # At a blind strip we cannot move closer. Try a narrower
        # release interval, then a single complete edge if necessary.
        if lost and not views and not f.clear(now):
            views = f.floor_angles(preview, VIEW_TOLERANCE/4)
            if not views:
                for row in preview:
                    views = f.floor_angles(row[None], VIEW_TOLERANCE/4)
                    if views:
                        break
        # A short interruption can leave one source without earning any
        # extra search time. Refine that view inside the original budget.
        # A stationary arc may still be a paused walker.
        prior = self.interrupted_lip
        last_source = prior is not None and len(prior.pending) == 1
        after_crossing = (lost and (self.yielded > 0 or last_source) and not self.people
                          and not any(t.moving_until >= 0 for t in self.tracks)
                          and not any((patch > 0).any() for _, patch in f.frames))
        resume = after_crossing and prior is not None and bool(prior.focus - prior.pending)
        final = resume and last_source
        if (lost and self.lip_retry and not views) or final:
            # A bin boundary can look complete at the nominal bearing
            # while the depth source persists. Seek a view covering both
            # sides of the release tolerance before refining the aim.
            offsets = (-VIEW_TOLERANCE, 0., VIEW_TOLERANCE)
            nearby = np.concatenate([rotate(preview, e) for e in offsets], axis=1)
            views = (f.floor_angles(nearby, VIEW_TOLERANCE/4)
                     or views or f.floor_angles(preview, VIEW_TOLERANCE/4))
        if (self.lip_retry or resume) and views:
            # Prefer the interior of the remaining source's visible band
            # so early release does not leave its far sample out of view.
            first_angle, source = views[0]
            same = [v for v in views if v[0]*first_angle > 0 and v[1] == source]
            views = [same[len(same)//2], *views]
            # A majority view can repeatedly omit the far end of an
            # extended edge. On a retry, aim along that endpoint's ray
            # first. The half-cell preview ranks angles only. It never
            # supplies evidence for travel or removes a source.
            if lost and len(local) > 2:
                row = local[np.argmax(np.linalg.norm(local[:, 0], axis=1)), None]
                radius = np.linalg.norm(row)
                if radius > RES:
                    ray = row + np.arange(4)[:, None]*RES*row/radius
                    if after_crossing and f.clear(now):
                        # Wait for a measured departure when even a rotation
                        # cannot fit the outer source in the repeatable bins.
                        x, _, pitch, _ = f.patch_geometry
                        rows, cols = np.nonzero(f.repeated_bins())
                        reach = np.hypot(x+(cols+1)*pitch, abs(f.patch_y+(rows+.5)*pitch)+pitch/2)
                        if len(reach) and radius+3*RES > reach.max():
                            views = ()
                    far = (f.floor_angles(ray, VIEW_TOLERANCE/4)
                           or f.floor_angles(ray-[RES/2, 0.], VIEW_TOLERANCE/4))
                    if far and views:
                        outer = next(v for v in reversed(far) if v[0]*far[0][0] > 0)
                        views = [outer, *far, *views]
                        if after_crossing:
                            # Prefer one heading that covers every surviving source.
                            radii = np.linalg.norm(local, axis=2, keepdims=True)
                            rays = local+np.arange(4)[:, None]*RES*local/np.maximum(RES, radii)
                            complete = f.floor_angles(rays.reshape(1, -1, 2), VIEW_TOLERANCE/4)
                            if complete:
                                views.insert(0, complete[len(complete)//2])
        for angle, _ in views:
            if f.turn_clear(hits, low, rate=angle/f.horizon):
                return angle, survey
        if lost and not views and f.clear(now):
            # A goal beyond a bend can be off-axis even when its
            # blocking edge is directly in the current wheel track.
            ahead, across = local[0, 0]
            error = wrap(atan2(axis[1], axis[0])-self.pose[2])
            aligned = abs(error) < TURN_START or (ahead > near and abs(across) <= f.half_width)
            xy = self.pose[:2]
            end = xy+rotate([f.half_width, 0.], self.pose[2])
            if (aligned and np.linalg.norm(np.asarray(self.goal[:2])-end) < length-RES
                    and straight_connection(self.grid, xy, end, f.half_width) is not None):
                # A pivot can lose to the next straight cell. After a
                # pedestrian interrupted a partially successful sweep,
                # try that measured approach for its final pending edge.
                prior = self.interrupted_lip
                if (prior and len(prior.pending) == 1 and prior.focus - prior.pending
                        and self.floor_origin is not None and np.linalg.norm(xy-self.floor_origin) < RES
                        and f.enters_floor_view(preview)):
                    return 0., None
                for step in np.arange(RES, f.half_width, RES):
                    if f.floor_angles(preview-[step, 0.], VIEW_TOLERANCE):
                        # Zero denotes a straight approach only. Never
                        # carry a projected view into the actual pivot.
                        return 0., None
        for angle, _ in fallback:
            if f.turn_clear(hits, low, rate=angle/f.horizon):
                return angle, survey
        return None

    def can_review_floor(self, now, moving):
        """Review a blocked approach while preserving crossings and other manoeuvres."""
        pursuing = (self.mode == "explore" and self.frontier) or self.mode in ("goto", "home")
        return (pursuing and self.front is not None
                and len(self.route) and self.delivery_ready and not moving and not self.people
                and not any(t.moving_until >= now for t in self.tracks)
                and self.look is None and self.review_heading is None
                and self.passage is None and self.crossing is None and self.dock is None
                and self.view.aim is None and self.recheck_target is None
                and self.side_stage is None and self.front.stage_start is None)

    def review_floor_turn(self, error, hits, moving, now, low):
        # The first pivot clears the side observations. Track a fixed world
        # heading until aligned, never move the target with the camera.
        request = Twist(w=limit(1.8*error, .38))
        if not self.front.turn_clear(hits, low, rate=request.w):
            request = Twist(w=limit(error/self.front.horizon, .38))
        v = self.guard(request, hits, moving, now, low)
        if not v.w:
            self.floor_view = None
            self.lip_view = None
            self.strip_aim = None
            self.next_plan = 0.
        else:
            self.reason = "checking right floor" if error < 0 else "checking left floor"
        return v

    def review_traffic(self):
        """Only an in-place GOTO/HOME view can coexist with distant traffic."""
        if not self.people:
            return False
        if self.mode not in ("goto", "home") or self.passage or self.crossing:
            return True
        # The centre stays fixed. Protect the full approach distance even
        # for departing tracks, then check the continuous closest approach.
        # The signed sweep and live crossing checks still run on every tick.
        for xy, velocity in self.people:
            if not np.isfinite((xy, velocity)).all() or np.linalg.norm(xy) <= APPROACH_DISTANCE:
                return True
        return entry_risk(self.people)

    def same_review(self, now, depth):
        heading, error, _, _ = self.paused_review
        origin = self.review_budget[0]
        remaining = wrap(heading-self.pose[2])
        return (now-self.empty < GOAL_ROUTE_WAIT and self.delivery_ready and self.front is not None
                and not self.passage and not self.crossing and self.mode in ("goto", "home")
                and REVIEW_TOLERANCE < abs(remaining) <= abs(error)+REVIEW_TOLERANCE and remaining*error > 0
                and np.linalg.norm(self.pose[:2]-origin) < RES and self.review_depth_clear(depth))

    def resume_review(self, now):
        heading, error, stopped, _ = self.paused_review
        origin, aim, end = self.review_budget
        # Preserve the unused motion time, never add to the original
        # no-route window. Each subsequent hold consumes that same window.
        end = max(end, min(end+now-stopped, self.empty+GOAL_ROUTE_WAIT))
        self.review_limit = end-self.empty
        self.review_budget = origin, aim, end
        self.review_heading = heading
        self.front.resume_review(error)

    def review_depth_clear(self, depth):
        if self.review_source is not None:
            key, source = self.review_source
            anchors = self.grid.depth_anchors.get(key)
            if anchors is None or source not in anchors[0]:
                return False
        if self.front.object_only:
            return True
        # The rectangular local crop rotates with the rover. A known lip
        # can enter its corner without approaching the turn. Continue only
        # for the same odom IDs, still distant in both frames. Keep the
        # full circular depth veto in turn_clear and the live guard.
        if (self.review_lips is None or depth is None or "drop_lips" not in depth
                or not depth.keys() <= {"objects", "drop_lips"}):
            return False
        anchors = self.grid.depth_anchors.get("drop_lips")
        if anchors is None or not np.array_equal(self.review_lips, anchors[0]):
            return False
        return all(np.all(np.linalg.norm(points, axis=1) > LOCAL_DEPTH_HALF + RES)
                   for points in (depth["drop_lips"], anchors[1]-self.pose[:2]))

    @staticmethod
    def paired_review(index, angle, distance, eligible, sources, near):
        """Frame a route-blocking lip and an object in the same inspection.

        Limit the span to 45 degrees. This only nominates
        a view. A bearing cannot establish visibility or clear a mark.
        """
        yaw = angle[index]
        sign = np.sign(yaw)
        # Anchors follow the local points. Never pair an anonymous return
        # or a lip unrelated to the blocked route.
        start = len(angle)-len(sources)
        bearing = sign*angle[start:]
        lips = np.array([key == "drop_lips" for key, _ in sources])
        candidates = lips & eligible[start:] & (abs(bearing-abs(yaw)) <= pi/4)
        if not candidates.any():
            return None
        lip = np.where(candidates, bearing, -np.inf).argmax()
        edge = bearing[lip]
        span = edge-bearing
        # For small separations the original aim already covers both.
        # Check optical range at the earliest possible release as well.
        objects = np.array([key == "objects" for key, _ in sources])
        pairs = (objects & (span >= pi/6) & (span <= pi/4)
                 & (distance[start:]*np.cos(span/2+REVIEW_TOLERANCE) >= near))
        if not pairs.any():
            return None
        half = span[pairs].max()/2
        aim = edge-half
        if (aim < pi/6 or abs(aim-abs(yaw)) > half+1.e-12
                or distance[start+lip]*np.cos(half+REVIEW_TOLERANCE) < near
                or distance[index]*np.cos(abs(aim-abs(yaw))+REVIEW_TOLERANCE) < near):
            return None
        return sign*aim, sources[lip]

    def retained_view(self, hits, low):
        """One in-place observation per loss of route. Depth owns clearing."""
        self.review_obstructed = False
        self.review_lips = self.review_source = None
        if (self.front is None
                or self.review_traffic() or not self.delivery_ready or self.passage or self.crossing):
            return None
        goal_view = self.mode in ("goto", "home")
        diagonal = not self.front.object_only
        if diagonal and (not goal_view or self.review_budget is not None
                         or self.front.pivot_snapshot is None):
            return None
        pending = diagonal and not self.front.inspection_ready()
        near, far = review_ranges()
        points = np.asarray(low).reshape(-1, 2)
        # The collision crop is shorter than the camera's clearing range.
        # Prefer the existing local aim, then try a retained map position.
        sources = []
        if goal_view:
            for key, (ids, world) in self.grid.depth_anchors.items():
                delta = world-self.pose[:2]
                within = np.sum(delta*delta, axis=1) <= far*far
                sources.extend((key, item) for item in ids[within])
                points = np.vstack((points, rotate(delta[within], -self.pose[2])))
        if not len(points):
            return None
        angle = np.arctan2(points[:, 1], points[:, 0])
        distance = np.linalg.norm(points, axis=1)
        eligible = (distance >= near) & (abs(angle) >= pi/6)
        if self.goal is not None:
            target = rotate(np.asarray(self.goal[:2])-self.pose[:2], -self.pose[2])
            along = np.clip(points @ target/max(target @ target, 1.e-9), 0., 1.)
            eligible &= np.linalg.norm(points-along[:, None]*target, axis=1) <= self.front.half_width+RES
        # A local target can require a longer arc than a mapped one on
        # the same side. Skip only arcs containing a rejected sweep.
        choices = np.flatnonzero(eligible)
        # For a diagonal start require an actual retained source. Only
        # the selected signed arc can then use its paired object returns.
        if diagonal:
            choices = choices[choices >= len(low)]

        def clear(yaw):
            rate = yaw/self.front.horizon
            if pending:
                # Record a LiDAR veto even on the baseline sample, before
                # the beam can go blind. Never approve a turn on this sample.
                self.front.turn_clear(hits, rate=rate)
                return False
            if diagonal:
                return self.front.turn_clear(hits, points, rate=rate, inspection=True)
            return self.front.turn_clear(hits, points, rate=rate)

        blocked = {}
        for i in choices[np.lexsort((abs(angle[choices]), choices >= len(low)))]:
            yaw = angle[i]
            sign = np.sign(yaw)
            if abs(yaw) >= blocked.get(sign, np.inf):
                continue
            if not clear(yaw):
                blocked[sign] = abs(yaw)
                obstacle = self.front.blocker
                if goal_view and obstacle is not None and obstacle[0] == "lidar":
                    self.review_returns.setdefault(sign, rotate(obstacle[1], self.pose[2])+self.pose[:2])
                continue
            source = sources[i-len(low)] if i >= len(low) else None
            if goal_view and sources:
                pair = self.paired_review(i, angle, distance, eligible, sources, near)
                if pair is not None and clear(pair[0]):
                    # The lip is the reason for this combined inspection.
                    # A moving door may withdraw before the floor is visible.
                    yaw, source = pair
            # A shorter combined aim must not expire the original inspection
            # early while steering catches up. Reaching the aim still ends it.
            self.review_limit = max(3.5, max(abs(angle[i]), abs(yaw))/.38+1.5)
            heading = self.pose[2] + yaw
            if goal_view and self.empty is not None:
                # A flickering approach must not restart the same pivot.
                origin, aim, end = self.review_budget or (None, None, None)
                if (origin is not None and np.linalg.norm(self.pose[:2]-origin) < RES
                        and abs(wrap(heading-aim)) <= REVIEW_TOLERANCE):
                    if self.last_scan >= end:
                        return None
                    self.review_limit = end-self.empty
                else:
                    # Start the one turn budget when a usable view first
                    # exists. Repeated vetoes cannot renew an existing aim.
                    self.review_limit += self.last_scan-self.empty
                    self.review_budget = self.pose[:2].copy(), heading, self.empty+self.review_limit
                lips = self.grid.depth_anchors.get("drop_lips")
                if lips is not None:
                    self.review_lips = lips[0].copy()
                self.review_source = source
                if diagonal:
                    self.front.resume_review(yaw)
            return heading
        self.review_obstructed = goal_view and bool(blocked)
        return None

    def entry_view(self, side, hits, low):
        """Prefer the smallest useful sightline into observed open floor.

        A scan can nominate a view only. The D455 must confirm the new
        corridor before translation. Never switch sides during the glance.
        """
        reach = np.arange(.4, .86, .05)
        strip = np.array([(x, y) for x in reach for y in (-.25, 0., .25)])
        fallback = None
        # On a goal approach a large initial correction can bring the
        # opposite doorpost into the near strip. Try the shallow view
        # first if it has the same measured corridor as the wider views.
        goal = self.mode in ("goto", "home")
        # If the opposite jamb rules out all regular views, a smaller
        # correction can still shift the far strip by one camera cell.
        shallow = 3*VIEW_TOLERANCE
        if goal and self.goal is not None:
            # Centre the release interval on the goal bearing when it
            # lies just off axis. A fixed increment can clip either jamb.
            dx, dy = np.asarray(self.goal[:2])-self.pose[:2]
            error = side*wrap(atan2(dy, dx)-self.pose[2])
            if 1.5*VIEW_TOLERANCE <= error <= 4*VIEW_TOLERANCE:
                shallow = error+VIEW_TOLERANCE/2
        angles = (.19, .25, pi/9, pi/6, pi/4, shallow) if goal else (pi/9, pi/6, pi/4, .19)
        for angle in angles:
            # A map-only fallback must not outrank a measured shallow view.
            if angle == shallow and not len(hits):
                break
            yaw = side*angle
            if not self.front.turn_clear(hits, low, rate=yaw/self.front.horizon):
                continue
            heading = self.pose[2] + yaw
            if angle == .19 and not goal:
                fallback = heading
                continue
            ij = cell(rotate(strip, heading)+self.pose[:2])
            if (ij < 0).any() or (ij >= self.grid.evidence.shape).any():
                continue
            at = tuple(ij.T)
            if ((self.grid.evidence[at] < 0).all() and not self.grid.low[at].any()
                    and not self.grid.drops[at].any()):
                if goal and len(hits):
                    # The turn can finish short of its nominal angle. Prefer
                    # a view where the measured jamb leaves the camera strip
                    # at either heading. A new floor capture still decides.
                    if fallback is None and angle != shallow:
                        fallback = heading
                    for turn in (yaw, yaw-side*VIEW_TOLERANCE):
                        x, y = rotate(hits, -turn).T
                        if ((x >= reach[0]) & (x <= reach[-1])
                                & (abs(y) < self.front.half_width+RES)).any():
                            break
                    else:
                        return heading
                    continue
                return heading
        return fallback

    def abrupt_pivot(self, previous, xy):
        x, y = rotate(previous-xy, -self.pose[2])
        if not (.18 < x <= .85 and abs(y) <= .24*x):
            return False
        dx, dy = self.lookahead(xy, np.linalg.norm(self.route-xy, axis=1))
        return abs(wrap(atan2(dy, dx)-self.pose[2])) > .55

    def check_switch(self, now, previous, selected):
        """Break rapid A-B-A switches without penalizing a single change of plan."""
        a, b = previous-self.pose[:2], selected-self.pose[:2]
        if a @ b >= -cos(pi/6)*np.linalg.norm(a)*np.linalg.norm(b):
            return
        if self.abandoned is not None:
            stamp, point = self.abandoned
            if now-stamp <= 5. and np.linalg.norm(selected-point) < 1.:
                # A brief A-B-A switch is not evidence that both exits are
                # impassable. Let the normal stall timer retire a stuck goal.
                self.avoid.append(previous.copy())
        self.abandoned = now, previous.copy()

    def check_detour(self, now, old, new):
        """Two frontiers on the same side can require opposite turns around a wall."""
        xy = self.pose[:2]
        a, b = old[-1], new[-1]
        if (a-xy) @ (b-xy) <= 0 or np.linalg.norm(a-b) <= 1.:
            return

        def departure(path):
            # The start of the previous plan may already be behind us.
            i = np.argmin(np.linalg.norm(path-xy, axis=1))
            return path[min(i+9, len(path)-1)]-xy

        u, v = departure(old), departure(new)
        if u @ v >= -.8*np.linalg.norm(u)*np.linalg.norm(v):
            return
        count = 1
        if self.detour is not None:
            stamp, left, prior = self.detour
            if now-stamp <= 5. and np.linalg.norm(b-left) < 1.:
                count += prior
                if count >= 3:
                    # Leave the longer route available to exit this area.
                    nearer = a if np.linalg.norm(a-xy) <= np.linalg.norm(b-xy) else b
                    self.avoid.append(nearer.copy())
        self.detour = now, a.copy(), count

    def lookahead(self, xy, d):
        idx = np.flatnonzero(d >= LOOKAHEAD)
        return self.route[idx[0] if len(idx) else -1] - xy

    def departure_point(self, xy, point):
        """Blend a short measured exit into the normal pursuit point."""
        leg = self.departure
        self.departure = None
        travel = np.linalg.norm(xy-leg.origin)
        width = self.front.half_width
        if (self.frontier or self.last_scan >= leg.until or travel >= LOOKAHEAD
                or not np.array_equal(leg.target, self.route[-1])
                or np.linalg.norm(leg.target-xy) <= LOOKAHEAD
                or abs(wrap(atan2(point[1], point[0])-leg.heading)) > 2*TURN_START):
            return point
        # An earlier sighting leaves room for a longer, gentler return.
        # The new heading's fresh floor and guard still decide motion.
        early = np.clip(leg.margin/VIEW_TOLERANCE-1.5, 0., 1.)
        blend = LOOKAHEAD/2 + 3*RES*early
        # Two nearby glances can leave the wheels pointed across the
        # corridor. Ease back earlier only if the second view had room
        # to spare before reaching its final alignment tolerance.
        if leg.repeated and leg.margin > VIEW_TOLERANCE/2:
            blend = LOOKAHEAD-RES/2
        weight = min(1., (LOOKAHEAD-travel)/blend)
        ahead = rotate([LOOKAHEAD, 0.], leg.heading)
        # A jamb may allow a shallower arc back to the route. Check
        # every candidate independently, including the swept end caps.
        for scale in (1., .75, .5, .25):
            aim = point + scale*weight*(ahead-point)
            if straight_connection(self.grid, xy, xy+aim, width) is not None:
                self.departure = leg
                return aim
        return point

    def follow(self, xy, hits=(), low=()):
        d = np.linalg.norm(self.route - xy, axis=1)
        # Inside the final clear cell group, correct one body axis at a
        # time instead of orbiting HOME to chase a centimetre-scale error.
        # The normal swept guard and heading tolerance remain in force.
        if (self.front is None and self.mode == "home" and not self.frontier and self.passage is None
                and self.crossing is None and np.max(d) < .18):
            x, y = rotate(self.route[-1]-xy, -self.pose[2])
            speed = min(self.max_speed, .08)
            if abs(y) > abs(x):
                return Twist(y=limit(.8*y, speed))
            return Twist(x=limit(.8*x, speed))
        dx, dy = self.lookahead(xy, d)
        # Grid-centre pursuit can leave the last lateral correction
        # until the leading corner is already beside a wall. Start on
        # the metric line only when its entire width is observed.
        if (self.mode == "goto" and self.front is not None and not self.frontier
                and not self.people and not self.walking_lines and not self.traffic
                and self.departure is None and self.passage is None and self.crossing is None
                and self.dock is None and self.goal is not None and d[-1] <= 4*LOOKAHEAD
                and not any(t.moving or t.moving_until >= self.last_scan for t in self.tracks)):
            goal = np.asarray(self.goal[:2])
            # Keep the planner's lateral correction if the direct line
            # fits the body width but crowds a corner during alignment.
            if (np.linalg.norm(self.route[-1]-goal) <= RES
                    and straight_connection(self.grid, xy, goal, max(self.front.turn_half)) is not None):
                dx, dy = goal-xy
        if self.departure is not None:
            dx, dy = self.departure_point(xy, np.array([dx, dy]))
        delta = wrap(atan2(dy, dx) - self.pose[2])
        if self.front is not None:
            # Finish aligning before passing a paused mover. A diagonal
            # approach exposes the leading corner if the track restarts.
            # Use lateral distance to the planned leg for this optional
            # pivot only. The motion guard still considers every track.
            if (TURN_RELEASE < abs(delta) <= TURN_START and self.departure is None
                    and any(t.stamp == self.last_scan and 0 <= t.moving_until < self.last_scan
                            and (t.xy-xy) @ [dx, dy] > 0 and np.linalg.norm(t.xy-xy) < .9
                            and abs((t.xy-xy) @ [-dy, dx]) < APPROACH_DISTANCE*hypot(dx, dy)
                            for t in self.tracks)
                    and self.front.turn_clear(hits, low, rate=delta/self.front.horizon)):
                return Twist(w=delta/self.front.horizon)
            turning = self.front.face(delta)
            if turning is not None:
                # If the nominal speed would sweep beyond the desired
                # heading, first try a rate whose complete horizon ends
                # there. Both planning and guard check that actual sweep.
                if (turning.w*delta > 0 and abs(turning.w)*self.front.horizon > abs(delta)
                        and not self.front.turn_clear(hits, low, rate=turning.w)):
                    return Twist(w=delta/self.front.horizon)
                return turning
            self.reverse = False
        elif abs(delta) > 1.78:
            self.reverse = True
        elif abs(delta) < 1.36:
            self.reverse = False
        if self.reverse:
            delta = wrap(delta + pi)
        if (self.mode == "explore" and abs(delta) > 1.14 and abs(self.last.w) < .27
                and (abs(self.last.x) < .10 or self.last.y) and d[-1] > 1.):
            local = rotate([dx, dy], -self.pose[2])
            return Twist(y=limit(1.2*local[1], self.max_speed))
        # Frontier reversals often aim across a narrow aisle. Align before
        # the leading corner sweeps a chair, then resume the curved path.
        turning = abs(self.last.w) > .27
        turn_at = (.16 if turning else .45) if self.mode == "explore" else (.45 if turning else 1.03)
        if abs(delta) > turn_at:
            return Twist(w=limit(delta * 1.45, .54))
        k = limit(2 * sin(delta) / max(.22, hypot(dx, dy)), 1.48)
        speed = min(self.max_speed / (1 + .24 * abs(k)), .8 * d[-1])
        if self.frontier and d[-1] < .27:
            self.next_plan = 0.
        signed = -speed if self.reverse else speed
        u = self.last.x + limit(signed - self.last.x, self.ramp)
        if (self.mode == "home" and not self.frontier and self.passage is None
                and u and d[-1] <= 2.):
            k = self.arrival_curve(xy, u, k)
            u = limit(u, self.max_speed / (1 + .24 * abs(k)))
        return Twist(u, 0., k * abs(u))

    def can_finish_approach(self, now, moving):
        return (self.mode in ("goto", "home") and self.front is not None and self.dock is None
                and not self.frontier and len(self.route) and self.last.x > 0 and self.delivery_ready
                and not self.passage and not self.crossing and not moving and not self.people
                and self.front.clear(now)
                and (self.finish_started is None or now-self.finish_started < 1.5))

    def home_pivot_approach(self, now, hits, low, moving):
        """Select a pivot inside the HOME tolerance while still rolling straight.

        If the centre of the arrival circle crowds a rear corner, another half
        cell along the same line may clear it. Never restart a stopped rover.
        """
        if (not self.can_finish_approach(now, moving) or not self.front.object_only
                or self.side_stage is not None or self.front.stage_start is not None
                or any(t.moving_until >= now for t in self.tracks)
                or abs(wrap(self.goal[2]-self.pose[2])) <= .24):
            return None
        xy, yaw = self.pose[:2], self.pose[2]
        delta = rotate(np.asarray(self.goal[:2])-xy, -yaw)
        ahead, lateral = delta
        step = ahead+RES/2
        if (step <= 0 or (ahead <= 0 and self.finish_started is None)
                or abs(lateral) > .10*max(RES/2, ahead)):
            return None
        mapped = rotate(self.grid.nearby_low(xy, exact_objects=True), -yaw)
        samples = [p for p in (hits, low, self.front.pivot_hits, mapped) if len(p)]
        if not samples:
            return None
        points = np.vstack(samples)
        room = self.front.pivot_radius+RES/4
        near = points[np.linalg.norm(points, axis=1) <= room]
        if (not len(near) or (near[:, 0] >= 0).any()
                or np.min(np.linalg.norm(points-delta, axis=1)) > room):
            return None
        # Keep the complete monitor horizon inside the arrival circle,
        # including lateral error. Check the full forward swath and lips.
        horizon = self.front.horizon
        speed = min(self.max_speed, self.last.x+self.ramp, .08,
                    (ahead+ARRIVAL_TOLERANCE-abs(lateral)-RES/8)/horizon)
        reserve = max(step, speed*horizon)
        length, width = self.front.turn_half
        end = xy+rotate([reserve+length, 0.], yaw)
        if speed <= 0 or straight_connection(self.grid, xy, end, width) is None:
            return None
        radius = int(np.ceil((reserve+room)/RES))+1
        centre = cell(xy)
        if (centre < radius).any() or (centre+radius >= self.grid.low.shape).any():
            return None
        box = tuple(slice(i-radius, i+radius+1) for i in centre)
        occupied = np.argwhere(self.grid.evidence[box] >= 3)+centre-radius
        x, y = np.vstack((points, rotate(metric(occupied)-xy, -yaw))).T
        if ((x-np.clip(x, step, reserve))**2+y**2 <= room**2).any():
            return None
        if self.finish_started is None:
            self.finish_started = now
        return Twist(x=speed)

    def finish_approach(self, target, now, hits, low, moving):
        """Finish an ongoing straight approach if an early stop would crowd a pivot."""
        if not self.can_finish_approach(now, moving):
            return False
        delta = rotate(np.asarray(target[:2])-self.pose[:2], -self.pose[2])
        # A sampled rail can end partway through the last voxel. On an
        # exact straight leg, use the remaining approach budget to leave
        # room for the following turn. Never chase a rounded grid endpoint.
        exact = self.mode == "goto" and np.linalg.norm(self.route[-1]-target[:2]) < 1.e-6
        threshold = RES/4 if exact else DOCK_TOLERANCE
        if delta[0] <= threshold or abs(delta[1]) > .10*delta[0]:
            return False
        mapped = rotate(self.grid.nearby_low(self.pose[:2]), -self.pose[2])
        samples = [pts for pts in (hits, low, self.front.pivot_hits, mapped) if len(pts)]
        if not samples:
            return False
        points = np.vstack(samples)
        room = self.front.pivot_radius
        near = points[np.linalg.norm(points, axis=1) <= room+RES/2]
        if not len(near) or (near[:, 0] >= 0).any() or (np.linalg.norm(points-delta, axis=1) <= room).any():
            return False
        if self.finish_started is None:
            self.finish_started = now
        return True

    def arrival_curve(self, xy, speed, nominal):
        """Blend in the requested heading on the final open approach."""
        offset = self.route[-1]-xy
        direction = atan2(offset[1], offset[0]) + (pi if speed < 0 else 0.)
        alpha = wrap(direction-self.pose[2])
        beta = wrap(self.home[2]-direction)
        if abs(beta) > 1.18 or abs(alpha) > .85:
            return nominal
        # Keep following the planned path around corners or low obstacles.
        # Include a 40 cm margin around the approach rectangle.
        ends = cell([xy, self.route[-1]])
        lo, hi = ends.min(axis=0)-8, ends.max(axis=0)+9
        if np.any(lo < 0) or np.any(hi > self.grid.low.shape):
            return nominal
        box = tuple(map(slice, lo, hi))
        if self.grid.low[box].any() or (self.grid.evidence[box] >= 3).any():
            return nominal
        # Initial curvature of a cubic with the two endpoint slopes,
        # using the angles as small-angle approximations to the slopes.
        return limit((4*alpha-2*beta)/max(.16, np.linalg.norm(offset)), 1.48)

    def side_approach(self, v, now):
        """Limit forward travel beside a previously moving, still tracked arc."""
        if self.front is None or v.x <= 0 or v.y:
            return v
        for t in self.tracks:
            # The moving classification decays during a pause. A new track
            # on a stationary wall has no history of confirmed movement.
            if not t.history or t.moving_until < 0:
                continue
            x, y = rotate(t.xy-self.pose[:2], -self.pose[2])
            if not (0 < x < .80 and abs(y) < .85):
                continue
            # Do not accelerate through a missing sector while the arc is
            # still associated. A new scan may confirm it has moved back.
            if t.stamp != now:
                if t.moving_until < now and not t.moving:
                    return Twist()
                continue
            # Check the latest displacement before the velocity smoother
            # catches up. Require both inward and net closing motion.
            stamp, previous = t.history[-1]
            dt = now-stamp
            dx, dy = rotate(t.xy-previous, -self.pose[2])
            if (0 < dt <= LIDAR_MOTION_AGE and dy*y < 0 and abs(dy) > max(.014, .15*dt)
                    and x*dx+y*dy < -.005):
                return Twist()
            if abs(y) > .24 and .15 < x < .60 and v.x > .06:
                v = Twist(.06, 0., v.w*.06/v.x)
        return v

    def guard(self, v, hits, moving, now, low):
        # Test the swept body at short intervals, including the corners on turns.
        # The passage already schedules the transverse track. Keep checking
        # other movers and retain all returns for the swept footprint.
        others = moving
        if self.passage is not None:
            p = self.passage
            v = p.command(self.pose, moving, now, v)
            others = [t for t in moving if abs(t.xy[1-p.lane.axis]-p.lane.line) > .15]
        if self.passage is None and self.mode == "explore" and v.x:
            velocity = rotate([v.x, v.y], self.pose[2])
            if any(lane.approaching_end(self.pose, velocity, moving) for lane in self.lanes):
                v = Twist()
        if others and v.x:
            v = self.pass_speed(v, others, now)
        if self.front is None and self.passage is None and self.crossing is None and not self.frontier:
            self.crossing = Crossing.propose(self.grid, self.pose, self.goal, moving, now, self.max_speed)
        if self.crossing is not None:
            candidate = self.crossing.command(self.pose, self.goal, moving, now, self.last,
                                                self.delivery_ready, self.grid)
            if self.crossing.aborted:
                self.mode = "failed"
                self.route = self.route[:0]
                return self.output(Twist(), "crossing could not be cleared")
            if candidate is None:
                self.crossing = None
                self.next_plan = 0.
            else:
                v = candidate
        approach = self.side_approach(v, now)
        if v.x and approach == Twist():
            return self.output(Twist(), "yield to returning track")
        v = approach
        if v.x or v.y:
            for t in self.tracks:
                if t.moving_until < now or np.linalg.norm(t.velocity) >= .16:
                    continue
                x, y = rotate(t.at(now)-self.pose[:2], -self.pose[2])
                if x*v.x+y*v.y > 0 and hypot(x-.9*v.x, y-.9*v.y) < .75:
                    v = Twist()
                    break
        nearby = hits[(abs(hits) < .9).all(axis=1)]
        drift = np.zeros_like(nearby)
        for t in moving:
            dp = t.at(now) - self.pose[:2]
            if t.observations >= 5 and now == t.stamp and dp @ t.velocity > 0:
                # For a receding cluster project measured returns for a short
                # horizon. Keep stationary clutter and depth marks fixed.
                local = rotate(dp, -self.pose[2])
                mask = np.linalg.norm(nearby - local, axis=1) < .27
                drift[mask] = rotate(t.velocity, -self.pose[2])
        if len(low):
            nearby = np.vstack((nearby, low))
        classified_turn = (self.front is not None and (self.front.object_only or self.front.continuing_turn(v.w))
                           and v.w != 0 and not v.x and not v.y and len(low) > 0)
        remembered = self.grid.nearby_low(self.pose[:2], exact_objects=classified_turn)
        if len(remembered):
            nearby = np.vstack((nearby, rotate(remembered, -self.pose[2])))
        # When a corner prevents a turn, recover space on the straight
        # steering line. The same swept check applies to every retreat tick.
        # On a known route home, don't spend two seconds retrying a turn
        # against the same corner. Keep the longer wait during crossings
        # and while seeking a frontier. A yielding rover must stay put.
        returning = (self.mode == "home" and not self.frontier and self.passage is None
                     and self.crossing is None)
        wait = .5 if returning else 2.
        blocked = self.blocked_since is not None and now-self.blocked_since >= wait
        if blocked or now < self.retreat_until:
            recent = (t for t in self.tracks if t.moving_until >= now)
            # A returning walker can still be outside the metre buffer at
            # the instant a retreat starts. Recheck the forecast each scan.
            if v == Twist() or any(np.linalg.norm(t.at(now+dt)-self.pose[:2]) < 1.
                                   for t in chain(moving, recent)
                                   for dt in (0., RETREAT_SECONDS/2, RETREAT_SECONDS)):
                self.retreat_until = -1.
                blocked = False
        if self.front is None and blocked and len(nearby):
            point = nearby[np.argmin(np.linalg.norm(nearby, axis=1))]
            if abs(point[0]) > .18:
                self.retreat_until = now+RETREAT_SECONDS
                self.retreat = Twist(-.10 if point[0] > 0 else .10)
                self.crossing = None
        recovering = now < self.retreat_until
        if recovering:
            v = self.retreat
        crossing = self.crossing is not None and self.crossing.released
        if self.front is not None:
            if v.w and any(line.pivot_exposed for line in self.walking_lines):
                return self.output(Twist(), "yield at crossing")
            if self.walking_line is not None and v.x > 0 and not v.y:
                pace = self.walking_line.pace(self.pose[:2], now)
                if not pace:
                    return self.output(Twist(), "yield at crossing")
                if v.x > pace:
                    v = Twist(pace, 0., v.w*pace/v.x)
            # Project the actual speed and curvature after floor limiting.
            # A classified Session snapshot supplies every local object at
            # its original coordinate. The freshly projected map cells are
            # not extra measurements. Retain both for translation and use
            # the complete set for unknown marks or nearby drops.
            optical = nearby[len(drift):]
            v, hold = self.front.filter(v, now, self.pose[2], nearby[:len(drift)], optical)
            if hold:
                return self.output(Twist(), hold)
        for dt in (.15, .4, .72):
            a = v.w * dt
            projected = nearby.copy()
            projected[:len(drift)] += drift * min(dt, .65 if crossing else .4)
            shifted = projected - rotate((v.x, v.y), a/2) * dt
            p = abs(rotate(shifted, -a))
            if ((p[:, 0] < .275) & (p[:, 1] < .28)).any():
                self.next_plan = 0.
                if self.blocked_since is None:
                    self.blocked_since = now
                return self.output(Twist(), "footprint")
        if crossing_risk(v, self.depth_motion):
            self.retreat_until = -1.
            return self.output(Twist(), "yield to depth crossing")
        if self.people and (v.x or v.y):
            factor = approach_scale(v, self.people)
            if factor < 1.:
                return self.output(Twist(v.x*factor, v.y*factor, v.w*factor), "yield to approach")
        if recovering:
            return self.output(v, "retreat")
        return self.output(v, "yield" if v == Twist() else "follow")

    def pass_speed(self, v, moving, now):
        # Predict a family of reachable arcs. Cost rises sharply inside the
        # body + person envelope. Favor progress behind a crossing track.
        times = np.arange(.2, 3.3, .2)
        speeds = np.array([1., .7, .4, 0., 1., 1.]) * v.x
        rates = np.array([v.w, .7*v.w, .4*v.w, 0., -1.45*abs(v.x), 1.45*abs(v.x)])
        half = rates[:, None] * times * .5
        distance = speeds[:, None] * times * np.sinc(half / pi)
        path = distance[:, :, None] * np.stack((np.cos(half), np.sin(half)), axis=2)
        cost = np.array([0., .12, .25, .56, .19, .19])
        fresh_risk = False
        for t in moving:
            offset = t.at(now) - self.pose[:2]
            if offset @ offset > 9:
                continue
            person = rotate(offset + times[:, None] * t.velocity, -self.pose[2])
            # A walker behind the direction of travel is best cleared by
            # continuing straight. Steering away wastes speed while aligning.
            along = (offset[0]*cos(self.pose[2]) + offset[1]*sin(self.pose[2]))
            if along*v.x < 0 and np.linalg.norm(offset) < 1.65:
                cost[1:] += 2.
                continue
            gap = np.linalg.norm(path - person, axis=2)
            if offset @ t.velocity < 0 and np.linalg.norm(offset) < 2.25:
                risk = (65 * np.maximum(0., 1.03 - gap)**2 / (1 + .3*times)).max(axis=1)
                cost += risk
                if now-t.stamp <= LIDAR_MOTION_AGE and risk.any():
                    fresh_risk = True
        # Keep the full forecast for slowing or stopping. A coasting
        # track alone must not initiate a hard left/right passing arc.
        best = (cost if fresh_risk else cost[:4]).argmin()
        return Twist(float(speeds[best]), 0., float(rates[best]))
