"""Fresh scan headings during a route hold qualify the next floor observations."""
import numpy as np
import pytest

from rover_autonomy.one import pilot
from rover_autonomy.one.drive import Twist
from rover_autonomy.one.front import FrontView
from rover_autonomy.one.mapping import Scan


@pytest.mark.parametrize("case", ["stationary", "yaw", "gap", "stale", "one frame", "hazard"])
def test_first_forward_request_after_route_hold(monkeypatch, case):
    p = pilot.Pilot(.175)
    f = p.front = FrontView(.27, half_length=.255)
    p.command("goto", (2., 0.))
    scan = Scan(np.linspace(-np.pi, np.pi, 180, endpoint=False), np.full(180, 3.))
    pose = np.zeros(3)
    path = np.empty((0, 2))
    monkeypatch.setattr(pilot, "plan", lambda *args: (path, True))
    assert p.tick(1., pose, scan, mounted=True, correct=False) == Twist()
    for i, t in enumerate((1.1, 1.2, 1.3)):
        patch = np.zeros((6, 3), dtype=np.int8)
        if case == "hazard" and i == 2:
            patch[2, 0] = 100
        if case != "one frame" or i == 2:
            f.observe(t-.01, patch, -.30, .10, x=.66)
        assert p.tick(t, pose, scan, mounted=True, correct=False) == Twist()
        assert p.reason == "no route"

    now = 1.4
    if case == "yaw":
        pose[2] = .12
    elif case == "gap":
        now = 2.
        # Even a fresh patch series cannot establish heading across a scan gap.
        for stamp in (1.77, 1.87, 1.97):
            f.observe(stamp, patch, -.30, .10, x=.66)
    elif case == "stale":
        now = 1.65
    p.next_plan = 0.
    path = np.array([[0., 0.], [.5, 0.], [.65, 0.]])
    v = p.tick(now, pose, scan, mounted=True, correct=False)
    if case == "stationary":
        assert v.x > 0 and v.w == v.y == 0
        assert sum(t == now for t, _ in f.headings) == 1
    else:
        assert v == Twist() and p.reason == "waiting for D455 floor"
