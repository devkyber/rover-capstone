"""Explore route-loss properties under exhaustive and seeded callback schedules.

The transport and synchronous BT interpreter are shared with the S3 probes;
mission leaves, costmap receipts, route geometry and action ownership are real.
Each matrix cell runs every ordering of five events (120 schedules).
"""
from itertools import permutations, product
import random

import pytest

from test_s3g_probes import timeline, message, np


EVENTS = ("costmap", "result", "tick", "viewpoints", "duration")
DURATIONS = (.5, 1., 1.5, 2., 2.5, 3.)
STATES = ("active", "startup", "resume", "cancel")
RESULTS = (4, 5, 6)


class Passage:
    def __init__(self, inverted, width=1.2):
        half = round(width / .2)
        rows = max(26, 2 * half + 4)
        centre = rows // 2 - 1
        self.node, self.clock = timeline("EXPLORE", start=(.75, (centre + .5) * .1, 0.))
        self.inverted = inverted
        self.grid = np.zeros((rows, 45), np.int8)
        self.grid[:, 35:] = -1
        self.lo, self.hi = centre - half, centre + half + 1
        self.grid[:self.lo] = self.grid[self.hi:] = self.grid[:, 0] = 100
        self.base = 20.

    def feed(self, t):
        self.clock.feed(t, have_map=False)
        if self.inverted:
            self.node.inverted_since = 5.
            self.node.inverted_health = (self.node.get_clock().now().nanoseconds * 1e-9,
                                         {"state": "ok", "landing_stamp_ns": 5.})

    def packet(self, t, blocked=False, exhausted=False):
        grid = self.grid.copy()
        if exhausted:
            grid[grid < 0] = 100
        if blocked:
            grid[self.lo:self.hi, 14] = 100
        msg = message(stamp=t, origin=(0., 0.), resolution=.1, width=45, height=len(grid))
        msg.data = grid.ravel().tolist()
        return msg

    def drain(self):
        for old in tuple(self.node.pending_actions):
            if old != self.node.goal_seq:
                self.node._action_terminal(old, 5)

    def run(self, state, status, duration, order, tried=3, phase=.001):
        node, clock = self.node, self.clock
        self.base += 10.
        start = self.base
        self.feed(start - 1.)
        node._run_tree("command", {"action": "cancel"})
        self.drain()
        node._on_map(self.packet(start - 1.))
        node._on_costmap(self.packet(start - 1.))
        node._run_tree("command", {"action": "explore"})
        # Own an action before pause/cancel. Startup has no current owner;
        # its result is a late callback from the previous mission.
        if state != "startup":
            node._tick()
        seq = node.goal_seq
        if state == "resume":
            node._run_tree("command", {"action": "pause"})
            node._run_tree("command", {"action": "resume"})
        elif state == "cancel":
            node._cancel_goal()
        self.feed(start)
        # Establish observed route loss before permuting its refresh with
        # callbacks. A result cannot know a not-yet-received first obstacle.
        # Astra 21 separately covers the first receipt before the first tick.
        node._on_costmap(self.packet(start, True))
        trace, idle_since, max_idle = [], None, 0.
        received = True

        def check(event):
            nonlocal idle_since, max_idle
            trace.append((clock.seconds, event, node.state, node.goal, tuple(node.pending_actions)))
            assert node.state == "EXPLORE", (state, status, duration, order, trace, node.detail)
            active = node.goal is not None and node.goal_seq in node.pending_actions
            if active:
                if idle_since is not None:
                    max_idle = max(max_idle, clock.seconds - idle_since)
                idle_since = None
            elif idle_since is None:
                idle_since = clock.seconds
            if idle_since is not None:
                assert clock.seconds - idle_since <= 1., (order, trace)

        for event in order:
            self.feed(clock.seconds + phase)
            if event == "costmap":
                node._on_costmap(self.packet(clock.seconds, True))
            elif event == "result":
                node._action_terminal(seq, status)
            elif event == "tick":
                node._tick()
            elif event == "viewpoints":
                node.mission["frontier_reobservation"] = {
                    "active": False, "tried": [(-float(i + 1), 0.) for i in range(tried)]}
            else:
                # Deliver the other callbacks on either side of half the
                # blockage lifetime, with normal ticks/publications in between.
                # This makes duration placement a real scheduling difference.
                while clock.seconds < start + duration / 2:
                    self.feed(min(start + duration / 2, clock.seconds + .25))
                    node._on_costmap(self.packet(clock.seconds, received))
                    node._tick()
                    self.drain()
                    check("elapsed")
            check(event)
        assert received
        self.drain()
        node._tick()
        check("selection")
        # Repeated fresh blocked publications must not reset the grace or
        # count observations/results as permanent frontier failures.
        for t in np.arange(clock.seconds + .25, start + duration, .25):
            self.feed(float(t))
            node._on_costmap(self.packet(clock.seconds, True))
            node._tick()
            self.drain()
            check("blocked")
        self.feed(start + duration)
        node._on_costmap(self.packet(clock.seconds))
        node._tick()
        self.drain()
        check("vacancy")
        assert node.goal is not None and node.goal_seq in node.pending_actions, trace
        assert max_idle <= 1. and not clock.commands
        return len(trace)


@pytest.mark.parametrize("inverted,state,status", list(product((False, True), STATES, RESULTS)))
def test_exhaustive_frontier_interleavings(inverted, state, status, record_property):
    world = Passage(inverted)
    count = 0
    for duration, order in product(DURATIONS, permutations(EVENTS)):
        world.run(state, status, duration, order)
        count += 1
    record_property("schedules", count)
    assert count == 720  # 24 cells: 17,280 exhaustive schedules


@pytest.mark.parametrize("inverted", (False, True))
def test_seeded_random_frontier_interleavings(inverted, record_property):
    seed = 32021 + int(inverted)
    rng = random.Random(seed)
    worlds = [Passage(inverted, width) for width in (1.2, 2.)]
    for _ in range(500):
        order = rng.sample(EVENTS, len(EVENTS))
        rng.choice(worlds).run(rng.choice(STATES), rng.choice(RESULTS), rng.uniform(.5, 3.),
                               order, rng.randrange(4), rng.uniform(.0001, .025))
    record_property("seed", seed)
    record_property("schedules", 500)


@pytest.mark.parametrize("inverted", (False, True))
@pytest.mark.parametrize("exhaustion", ("permanent blockage", "mapped completion"))
def test_true_exhaustion_ends_explore(inverted, exhaustion):
    world = Passage(inverted)
    world.run("startup", 6, .5, EVENTS)
    node, clock = world.node, world.clock
    node._cancel_goal()
    world.drain()
    node.mission["frontier_reobservation"] = {"active": False, "tried": [(0., 0.)] * 3}
    started = clock.seconds + .1
    for elapsed in np.arange(0., 3.75, .25):
        world.feed(started + elapsed)
        if exhaustion == "mapped completion":
            node._on_map(world.packet(clock.seconds, exhausted=True))
        node._on_costmap(world.packet(clock.seconds, blocked=exhaustion == "permanent blockage",
                                     exhausted=exhaustion == "mapped completion"))
        if exhaustion == "mapped completion" and node.goal is not None and node.goal_seq in node.pending_actions:
            # Mapping the last patch does not preempt a still-valid leg.
            # Complete that leg, as Nav2 does, before asking for exhaustion.
            node.pose = clock.odom = node.goal
            node._action_terminal(node.goal_seq, 4)
        node._tick()
        world.drain()
        if exhaustion == "permanent blockage" and elapsed < node.FRONTIER_BLOCKAGE_GRACE_S:
            assert node.state == "EXPLORE"
        if node.state != "EXPLORE":
            break
    assert node.state == "RETURN" and node.mission["points"] == [list(node.home)]
    if exhaustion == "permanent blockage":
        assert clock.seconds - started >= node.FRONTIER_BLOCKAGE_GRACE_S


def test_blockage_evidence_belongs_to_each_route_and_survives_stale_costmaps():
    world = Passage(False, 4.)
    node, clock = world.node, world.clock
    world.run("startup", 6, .5, EVENTS)
    grid, resolution, origin = node._grid()
    targets = [(f.x, f.y) for f in node.frontier_static_tour.frontiers]
    assert len(targets) >= 2

    class Routes:
        def eligible(self, pose, candidates, *budget):
            return [tuple(xy) not in blocked for xy in candidates]

    blocked = {targets[0]}
    live = Routes()
    for elapsed in (0., 3.5):
        world.feed(40. + elapsed)
        node.navigation_obstacles.stamp = node.get_clock().now().nanoseconds
        node._observe_frontier_blockage(grid, resolution, origin, live)
    assert not node._frontier_blockage_transient()
    blocked.add(targets[1])
    node._observe_frontier_blockage(grid, resolution, origin, live)
    assert node._frontier_blockage_transient()
    assert node.mission["frontier_blockage"]["goal"][:2] == targets[1]
    blocked.remove(targets[0])
    node._observe_frontier_blockage(grid, resolution, origin, live)
    assert len(node.mission["frontier_blockage"]["routes"]) == 1
    # Monotonic time alone cannot establish a persistent live obstruction.
    world.feed(50.)
    assert node._frontier_blockage_transient()


@pytest.mark.parametrize("inverted", (False, True))
@pytest.mark.parametrize("state", STATES)
def test_transient_loss_of_only_the_budgeted_return_route(inverted, state):
    world = Passage(inverted)
    node, clock = world.node, world.clock
    node.battery, node.battery_until = {"soc": .8}, float("inf")
    node.pose = clock.odom = (2.05, 1.25, 0.)
    world.run(state, 6, 2.5, EVENTS)
    assert node.goals_failed == 0 and not node.blacklist
    world.feed(clock.seconds + .1)
    node._on_costmap(world.packet(clock.seconds, True))
    grid, resolution, origin = node._grid()
    live = node.navigation_obstacles.update(
        node.map, grid, resolution, origin, node.frontier_clearance,
        node.frontier_footprint_radius, node.get_clock().now().nanoseconds,
        view_radius=node.frontier_view_radius)
    target = node.goal[:2]
    assert live.eligible(node.pose, [target]) == [True]  # outward leg stayed open
    assert node._live_frontier_eligibility(live, [target], node._routes_for(grid, resolution, origin)) == [False]
