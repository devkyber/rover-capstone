"""Astra 21. Exercise frontier exhaustion across tick, grid and result order.

Run alongside test_s3g_probes.py on S3i or with the Astra 17 shared fixtures
against the test-day base. From a21review, check.py runs both exports.
Times are seconds. Poses model a 0.1 m/s approach followed by a fixed pose
near a temporary blockage. Only action dispatch and policy outcomes are scored.
"""
import json
from itertools import product

import pytest
from test_s3g_probes import timeline, message, np

CASES = ["abort-before", "abort-after", "cancel-before", "clear", "startup",
         "resume", "repeat", "two", "persistent", "view-abort"]
PHASES = [.02, .2, .48]  # grid publication leads the next 2 Hz policy tick
FACES = [False, True]


def trial(kind, inv, width=1.2, delay=.05, block=1.35):
    initial = kind == "startup"
    node, clock = timeline("EXPLORE", start=(.75 if initial else .65, 2., 0.))
    node.goal_grid_message = None
    if inv:
        node.inverted_since = 5.
    res = float(np.float32(.05))
    slam = np.zeros((80, 130), np.int8)
    slam[:, 70:] = -1
    lo, hi = 40 - round(width*10), 40 + round(width*10)
    slam[:lo] = slam[hi:] = slam[:, 0] = 100
    trace = []

    def packet(t, closed=False):
        msg = message(stamp=t, origin=(0., 0.), resolution=res, width=130, height=80)
        grid = slam.copy()
        if closed:
            grid[lo:hi, round(block*20)] = 100
        msg.data = grid.ravel().tolist()
        return msg

    def observe(t, event):
        trace.append((round(t, 3), event, node.state, node.goal_seq,
                      sorted(node.pending_actions), node.detail))

    def feed(t):
        x = .75 if initial else .65 + min(1., max(0., t-11.)) * .1
        clock.feed(t, (x, 2., 0.), have_map=False)
        if inv:
            node.inverted_health = (t, {"state": "ok", "landing_stamp_ns": 5.})

    def terminal(t, seq, status):
        feed(t)
        node._action_terminal(seq, status)
        observe(t, "terminal" + str(status))

    def drain(t):
        for old in tuple(node.pending_actions):
            if old != node.goal_seq:
                terminal(t, old, 5)

    def tick(t):
        feed(t)
        node._tick()
        observe(t, "tick")
        drain(t + .015)

    blocked = {"startup": {0}, "two": {1, 2}, "persistent": set(range(1, 7)),
               "repeat": {1, 3}}.get(kind, {1})
    for step in range(6):
        t = 11. + step
        feed(t - delay)
        if step % 3 == 0:
            node._on_map(packet(t - delay))
        node._on_costmap(packet(t - delay, step in blocked))
        if step == 1 and kind in ("abort-before", "cancel-before"):
            assert node.goal is not None and node.goal_seq in node.pending_actions, trace
            terminal(t - delay/2, node.goal_seq, 6 if kind == "abort-before" else 5)
        if step == 1 and kind == "resume":
            feed(t - delay/2)
            node._run_tree("command", {"action": "pause"})
            drain(t - delay/3)
            feed(t - delay/4)
            node._run_tree("command", {"action": "resume"})
        tick(t)
        if step == 1 and kind == "abort-after" and node.goal is not None:
            terminal(t + .025, node.goal_seq, 6)
        if kind == "view-abort" and step == 1:
            for j in range(3):
                if node.goal is None or clock.legs[-1][1] != "view":
                    break
                terminal(t + .15*(j+1), node.goal_seq, 6)
        tick(t + .5)

    legs = [(round(t, 3), k, [round(float(v), 3) for v in g]) for t, k, g in clock.legs]
    return dict(kind=kind, inv=inv, width=width, delay=delay, block=block, state=node.state,
                active=node.goal is not None and node.goal_seq in node.pending_actions, trace=trace,
                legs=legs, credit=node.goals_reached, failed=node.goals_failed)


@pytest.mark.parametrize("inverted", FACES)
@pytest.mark.parametrize("phase", PHASES)
@pytest.mark.parametrize("kind", CASES)
def test_recoverable_frontier(kind, inverted, phase):
    report = trial(kind, inverted, width=2.0 if kind == "view-abort" else 1.2, delay=phase)
    expected = "RETURN" if kind == "persistent" else "EXPLORE"
    assert report["state"] == expected and report["active"], report
    if expected == "EXPLORE":
        assert not report["credit"] and not report["failed"]
        assert all(event[2] != "RETURN" for event in report["trace"])


if __name__ == "__main__":
    for k, face, delay in product(CASES, FACES, PHASES):
        print(json.dumps(trial(k, face, width=2.0 if k == "view-abort" else 1.2, delay=delay)), flush=True)
    for k, face, w in product(["clear", "abort-before", "startup", "view-abort"],
                              FACES, [1.1, 1.3, 1.4, 1.6, 2.]):
        print(json.dumps(trial(k, face, width=w)), flush=True)
