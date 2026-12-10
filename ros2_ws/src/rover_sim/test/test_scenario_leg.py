"""The scenario runner must associate a terminal status with the leg that requested it."""
import pytest

pytest.importorskip("rclpy")
from rover_sim.scenario import Runner


class StatusStream:
    def __init__(self, statuses):
        self.mission = {"state": "DONE", "detail": "home reached", "reached": 2}
        self.statuses = statuses
        self.sent = []

    def command(self, **message):
        self.sent.append(message)

    def state(self):
        return self.mission["state"]

    def spin_for(self, duration, until):
        for state, detail, reached in self.statuses:
            self.mission = {"state": state, "detail": detail, "reached": reached}
            if until():
                return True
        return False


@pytest.mark.parametrize(("statuses", "accepted"), [
    ([("DONE", "home reached", 2)] * 3, False),
    ([("DONE", "goal reached", 3)], False),
    ([("RETURN", "return", 2), ("DONE", "home reached", 3)], True),
    ([("DONE", "home reached", 3)], True),
    ([("RETURN", "return", 2), ("PAUSED", "drive unavailable", 2)], False),
])
def test_home_acknowledgement(statuses, accepted):
    stream = StatusStream(statuses)
    assert Runner._wait_leg(stream, {"action": "home"}, "RETURN", "home reached", 8) is accepted
    assert stream.sent == [{"action": "home"}]
