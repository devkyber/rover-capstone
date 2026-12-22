"""The scenario runner must associate a terminal status with the leg that requested it."""
import pytest
from types import SimpleNamespace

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
        for state, detail, reached, *cause in self.statuses:
            self.mission = {"state": state, "detail": detail, "reached": reached}
            if cause:
                self.mission["pause_cause"] = cause[0]
            if until():
                return True
        return False


@pytest.mark.parametrize(("statuses", "accepted"), [
    ([("DONE", "home reached", 2)] * 3, False),
    ([("DONE", "goal reached", 3)], False),
    ([("RETURN", "return", 2), ("DONE", "home reached", 3)], True),
    ([("DONE", "home reached", 3)], True),
    ([("RETURN", "return", 2), ("PAUSED", "drive unavailable", 2)], False),
    ([("RETURN", "return", 2), ("PAUSED", "drive unavailable", 2, "drive"),
      ("RETURN", "return", 2), ("DONE", "home reached", 3)], True),
    ([("RETURN", "return", 2), ("PAUSED", "drive unavailable", 2, "drive_manual"),
      ("DONE", "home reached", 3)], False),
])
def test_home_acknowledgement(statuses, accepted):
    stream = StatusStream(statuses)
    assert Runner._wait_leg(stream, {"action": "home"}, "RETURN", "home reached", 8) is accepted
    assert stream.sent == [{"action": "home"}]


def test_exploration_rejects_operator_home_and_requires_a_map_from_the_trial():
    node = SimpleNamespace(args=SimpleNamespace(scenario="explore"), explore_command_stamp=1000,
                           explore_return_reason=None, operator_return=False,
                           checks={"explore_completed": True}, map_updates=6, explore_start_map=5)
    node.map = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=1001)))
    gaps = []
    node.evidence = SimpleNamespace(arrival=lambda *a: (.10, 0.), no_contact=lambda now: True,
                                    note_gap=gaps.append)
    metrics = {"coverage_observed_cells": 960, "coverage_reachable_cells": 1000}
    msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=999)),
                          decider="mission_node/return", action="go", reason="return home: exploration complete")
    Runner._on_decision(node, msg)
    assert not Runner.grade_exploration(node, metrics, 1.) and gaps
    msg.header.stamp.nanosec = 1001
    Runner._on_decision(node, msg)
    assert Runner.grade_exploration(node, metrics, 1.)
    node.map.header.stamp.nanosec = 999
    assert not Runner.grade_exploration(node, metrics, 1.)
    node.map.header.stamp.nanosec = 1001
    node.explore_start_map = node.map_updates
    assert not Runner.grade_exploration(node, metrics, 1.) and node.checks["coverage_at_least_95_pct"] is None
    node.map_updates += 1
    msg.reason = "return home: operator request"
    Runner._on_decision(node, msg)
    assert not Runner.grade_exploration(node, metrics, 1.) and node.checks["automatic_return"] is False


def test_exploration_does_not_accept_old_done_or_an_unrelated_terminal_mission():
    stream = StatusStream([("DONE", "home reached", 2), ("EXPLORE", "mapping", 2),
                           ("DONE", "goal reached", 3)])
    stream.map_updates = 2
    stream.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100))
    stream.note = lambda text: None
    stream.checks = {}
    assert Runner.run_explore(stream, 8) is False
    assert stream.sent == [{"action": "explore"}]


def test_exploration_waits_for_the_missions_own_drive_recovery():
    stream = StatusStream([("EXPLORE", "mapping", 0), ("PAUSED", "drive unavailable", 0, "drive"),
                           ("EXPLORE", "mapping", 0), ("RETURN", "return", 0), ("DONE", "home reached", 1)])
    stream.map_updates = 1
    stream.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100))
    stream.note = lambda text: None
    stream.checks = {}
    assert Runner.run_explore(stream, 8) and stream.sent == [{"action":"explore"}]


@pytest.mark.parametrize("terminal", ["DONE", "FAILED"])
def test_battery_terminal_without_trigger_ends_the_wait(terminal):
    status = {"state": "EXPLORE"}
    waits = []

    def spin_for(seconds, until=None):
        waits.append(seconds)
        if until is not None:
            assert not until()
            status.update(state=terminal, detail="home reached" if terminal == "DONE" else "failed")
            return until()

    runner = SimpleNamespace(mission=status, state=lambda: status["state"], checks={},
                             command=lambda **cmd: None, spin_for=spin_for, note=lambda text: None,
                             evidence=SimpleNamespace(no_contact=lambda now: True))
    assert not Runner.run_battery(runner, 100)
    assert waits == [5, 100]
    assert runner.checks["battery_return_triggered"] is False


def test_battery_trigger_still_waits_for_home():
    status = {"state": "IDLE"}
    updates = iter([{"state": "EXPLORE"}, {"state": "RETURN", "battery_rtb": True},
                    {"state": "DONE", "detail": "home reached on low battery"}])

    def spin_for(seconds, until=None):
        status.update(next(updates))
        return until is None or until()

    runner = SimpleNamespace(mission=status, state=lambda: status["state"], checks={},
                             command=lambda **cmd: None, spin_for=spin_for, note=lambda text: None,
                             evidence=SimpleNamespace(no_contact=lambda now: True))
    assert Runner.run_battery(runner, 100)
    assert runner.checks["battery_return_triggered"] and runner.checks["battery_home_reached"]
