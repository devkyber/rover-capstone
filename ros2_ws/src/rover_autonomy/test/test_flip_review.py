"""Stationary arrival -> physical flip -> deliberate HOME command."""
import json
from types import SimpleNamespace as NS

import pytest
pytest.importorskip("rclpy")
from rover_autonomy.mission_node import MissionNode


def done():
    node = NS(state="DONE", goto_arrival="id", pose_invalid=False, review_pending=False,
              home=(1., 2., .4), pose=(3., 1., .3), event=lambda *a:None,
              detail="goal reached", drive_until=float("inf"), estop=True,
              _cancel_goal=lambda:None, mission=None, battery_rtb=False,
              decide=lambda *a, **kw:None)
    node._can_start = lambda: MissionNode._can_start(node)
    node._go_home = lambda reason: MissionNode._go_home(node, reason)
    node._pause_motion = lambda reason: MissionNode._pause_motion(node, reason)
    return node


def review(n, phase, arrival="id"):
    MissionNode._flip_review(n, NS(data=json.dumps(dict(arrival=arrival,phase=phase))))


def test_release_does_not_drive_and_manual_home_uses_saved_coordinates():
    n = done()
    review(n, "pending")
    review(n, "verified")
    assert not n.review_pending and n.home == (1.,2.,.4)
    assert n._go_home("operator") is False
    MissionNode._on_estop(n,NS(data=False))
    assert n.state == "DONE" and n.mission is None
    MissionNode._on_command(n,NS(data='{"action":"home"}'))
    assert n.state == "RETURN" and n.mission["points"] == [[1.,2.,.4]]
    assert n.goto_arrival is None


def test_stale_verification_cannot_authorize_a_different_arrival():
    n = done()
    review(n,"pending")
    review(n,"verified","old")
    MissionNode._on_estop(n,NS(data=False))
    assert not n._go_home("operator") and n.state == "DONE"
    assert n.home == (1.,2.,.4)
    review(n,"verified")
    assert n._can_start()


def test_relocation_wins():
    n = done()
    review(n,"pending")
    MissionNode._invalidate(n, NS(data=True))
    review(n,"verified")
    assert n.pose_invalid and n.state == "FAILED" and n.home is None
