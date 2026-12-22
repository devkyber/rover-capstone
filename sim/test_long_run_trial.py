"""Score replay without a ROS graph, actuation or a running world."""
import math
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
from long_run_trial import ARRIVE_DEG, run


class Replay:
    def __init__(self, heading, timeout):
        self.heading = heading
        self.timeout = timeout
        self.truth = (0., 0., 0.)
        self.sim = {"contacts": 0}
        self.mission = {}
        self.phase = "IDLE"
        self.evidence = SimpleNamespace(begin=lambda: None, gaps=set(), saw_contact=False,
                                        ready=lambda t: True)

    def wait_ready(self):
        return True

    def count_publishers(self, topic):
        return 1

    def get_subscriptions_info_by_topic(self, topic):
        return [SimpleNamespace(node_name=name) for name in ("escape", "mission")]

    def create_subscription(self, kind, topic, callback, depth):
        if topic == "/plan":
            callback(SimpleNamespace(poses=[1, 2]))

    def state(self):
        return self.phase

    def command(self, action):
        self.phase = {"explore": "EXPLORE", "home": "RETURN"}[action]

    def spin_for(self, duration, until=None):
        if duration == 60:
            self.truth = (2., 0., 0.)
        if duration == 90 and self.timeout:
            return False
        if duration in (90, 1):
            self.phase = "DONE"
            self.mission["detail"] = "home reached"
            self.truth = (0., .02, math.radians(self.heading))
        return until() if until else False

    def note(self, msg):
        pass

    def arrival(self, *target):
        return .02, self.heading

    def metrics(self):
        return {}


@pytest.mark.parametrize("heading,timeout,expected", [
    (ARRIVE_DEG, False, True), (ARRIVE_DEG + .01, False, False),
    (0., True, False), (58., False, False),
])
def test_score_requires_timely_return_and_heading(heading, timeout, expected):
    args = SimpleNamespace(outbound=60, inbound=90, distance=2., tolerance=.15, trace=None)
    assert run(Replay(heading, timeout), args) is expected
