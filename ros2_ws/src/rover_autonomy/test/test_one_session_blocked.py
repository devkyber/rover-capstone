"""Bound stationary One goals without interrupting a safe recovery."""
import numpy as np
import pytest

from rover_autonomy.one.drive import Twist
from rover_autonomy.one.front import FrontView
from rover_autonomy.one.mapping import Scan
from rover_autonomy.one.session import BLOCKED_TIMEOUT, Session


def goal_session(mode="goto", yaw=False):
    s = Session(.16, .4)
    scan = Scan(np.linspace(-np.pi, np.pi, 360, endpoint=False), np.full(360, 3.))
    s.step(1., 1., (0., 0., 0.), scan)
    s.pilot.front = FrontView(.27)
    s.pilot.home = (0., 0., 1.) if yaw else (1., 0., 0.)
    assert s.request(dict(action=mode, x=s.pilot.home[0], y=0., yaw=s.pilot.home[2]), True, 1.)
    return s, scan


def test_report_separates_measured_floor_cell_from_turn_and_stale_floor():
    s, scan = goal_session(yaw=True)
    f = s.pilot.front
    f.filter(Twist(), 1.90, 0., [])
    patch = np.zeros((16, 3))
    patch[7, 2] = 100
    f.observe(1.95, patch, -.8, .1, x=.66)
    scan.ranges[240] = .329
    s.step(2.02, 2., (0., 0., 0.), scan)
    assert "lidar front left" in s.detail and "329 mm" in s.detail
    assert "D455 marked cell [x +91, y -5 cm]" in s.detail
    s.step(2.42, 2.4, (0., 0., 0.), scan)
    assert "turn blocked" in s.detail and "D455" not in s.detail
    f.observe(2.5, patch, -.8, .1, x=.66)
    assert f.recent_floor_mark(2.55) is not None
    f.observe(2.57, np.zeros_like(patch), -.8, .1, x=.66)
    assert f.recent_floor_mark(2.58) is None


@pytest.mark.parametrize("value", [100, 50, -1])
def test_measured_support_limits_travel_before_the_blind_zone(value):
    f = FrontView(.27, half_length=.255)
    f.filter(Twist(), 1., 0., [])
    grid = np.zeros((16, 3))
    grid[5:11, 2] = value
    for t in (1.05, 1.15, 1.25):
        f.observe(t, grid, -.8, .1, x=.66)
    assert f.filter(Twist(.06), 1.26, 0., [])[0] == Twist(.06)
    fast = f.filter(Twist(.18), 1.26, 0., [])[0]
    assert 0 < fast.x <= .20/f.horizon
    curve = f.filter(Twist(.18, 0., .18), 1.26, 0., [])[0]
    assert 0 < curve.x < fast.x and curve.x == curve.w
    assert f.filter(Twist(.18), 1.54, 0., [])[0].x < fast.x
    assert f.filter(Twist(.06), 1.56, 0., [])[0] == Twist()
    grid[5:11, 1] = value
    for t in (1.57, 1.65, 1.75):
        f.observe(t, grid, -.8, .1, x=.66)
    assert 0 < f.filter(Twist(.18), 1.76, 0., [])[0].x <= .10/f.horizon
    grid[5:11, 0] = value
    f.observe(1.79, grid, -.8, .1, x=.66)
    assert f.filter(Twist(.06), 1.80, 0., [])[0] == Twist()


@pytest.mark.parametrize("inverted", [False, True])
def test_mounted_interior_cannot_reenter_pivot_history(inverted):
    s, scan = goal_session(yaw=True)
    p = s.pilot
    f = p.front = FrontView(.27, half_length=.255)
    scan.ranges[180] = .12
    assert p.tick(2., np.zeros(3), scan, inverted, mounted=True, correct=False).w
    assert not len(f.pivot_hits)
    # The measured side return is in the steering sweep, beyond the self mask.
    scan.ranges[240] = .329
    assert p.tick(2.1, np.zeros(3), scan, inverted, mounted=True, correct=False) == Twist()
    assert f.blocker[0] == "lidar" and len(f.pivot_hits)
    assert not f.turn_clear([], [[.12, 0.]], rate=.3)
    assert f.blocker[0] == "depth"


@pytest.mark.parametrize("mode", ["home", "goto"])
@pytest.mark.parametrize("reason", ["turn blocked", "waiting for D455 floor", "footprint"])
def test_guarded_goal_fails_once_with_precise_blocker(mode, reason):
    s, scan = goal_session(mode, reason == "turn blocked")
    p = s.pilot
    if reason == "turn blocked":
        scan.ranges[45] = .32
    if reason == "footprint":
        p.front = None
        scan.ranges[180] = .23
    for t in (2., 2. + BLOCKED_TIMEOUT - .1, 2. + BLOCKED_TIMEOUT):
        # Supply a connected route even when the guard asks for a replan.
        p.route = np.array([[0., 0.], [1., 0.]])
        p.next_plan = t + 1.
        assert s.step(t, t, (0., 0., 0.), scan) == Twist()
        if t < 2. + BLOCKED_TIMEOUT:
            assert p.mode == mode and p.reason == reason
    assert p.last == Twist() and not len(p.route)
    status = s.status(t, True, False)
    assert status["state"] == "FAILED" and status["failed"] == 1 and status["reached"] == 0
    assert mode.upper() in s.detail and reason in s.detail and "no motion" in s.detail
    if reason == "turn blocked":
        assert "lidar rear right" in s.detail and "320 mm" in s.detail
    assert s.step(t+.1, t+.1, (0., 0., 0.), scan) == Twist()
    assert s.failed == 1 and s.detail == status["detail"]


@pytest.mark.parametrize("motion", [(-.07, 0., 0.), (0., 0., .1)])
def test_recovery_has_priority_and_measured_progress_restarts_budget(monkeypatch, motion):
    s, scan = goal_session()
    p = s.pilot
    commands = iter([(Twist(), "footprint"), (Twist(), "turn blocked"),
                     (Twist(w=.25), "follow"), (Twist(), "waiting for D455 floor")])
    monkeypatch.setattr(p, "tick", lambda *a, **kw: p.output(*next(commands)))
    end = 2. + BLOCKED_TIMEOUT
    for t in (2., end-.1):
        s.step(t, t, (0., 0., 0.), scan)
    assert s.step(end, end, (0., 0., 0.), scan).w > 0
    s.step(end+1., end+1., motion, scan)
    assert p.mode == "goto" and not s.failed


@pytest.mark.parametrize("reset", ["pause", "goto", "battery", "rejected", "none"])
def test_hold_survives_retries_but_not_a_new_command(monkeypatch, reset):
    s, scan = goal_session()
    p = s.pilot
    commands = iter([(Twist(), "footprint"), (Twist(w=.2), "follow"), (Twist(), "turn blocked")])
    monkeypatch.setattr(p, "tick", lambda *a, **kw: p.output(*next(commands)))
    s.step(2., 2., (0., 0., 0.), scan)
    if reset == "pause":
        assert s.command({"action": "pause"}, False)
        assert s.command({"action": "resume"}, True)
    elif reset == "goto":
        assert s.command(dict(action="goto", x=2., y=0.), True)
    elif reset == "battery":
        p.command("home", reason="low battery")
        s.battery_rtb = True
    elif reset == "rejected":
        assert not s.command(dict(action="goto", x=2., y=0.), False)
    end = 2. + BLOCKED_TIMEOUT
    assert s.step(end-.1, end-.1, (0., 0., 0.), scan).w > 0
    assert s.step(end, end, (.001, 0., .001), scan) == Twist()
    assert bool(s.failed) == (reset in ("none", "rejected"))
