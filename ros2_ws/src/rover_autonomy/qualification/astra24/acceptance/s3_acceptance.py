"""Astra 24, S3. Run python path/to/s3_acceptance.py from the S3 worktree.

Runs the candidate's S3j host fixtures plus independent boundary and ownership
checks. The test-day base fails the 39-plan alias and lacks these contracts.
The separate Humble gate must exercise goal_integrity_humble, test_goal_dispatch
and both navigation trees. Host motion scores are commands, not vehicle motion.
"""
from collections import Counter
from itertools import product
import json
from math import dist, floor, isfinite
import os
from pathlib import Path
import sys

import pytest

ROOT = Path.cwd()
SRC = ROOT / 'ros2_ws/src'
AUTO = SRC / 'rover_autonomy'
TEST = AUTO / 'test'
os.environ['ROVER_PROBE_SOURCE'] = str(AUTO / 'rover_autonomy')
sys.path[:0] = [str(TEST), *(str(p) for p in SRC.glob('rover_*'))]

# Use actual XML, class bodies, goal and result callbacks from the build under test.
from test_s3g_probes import timeline, message
from test_astra21 import trial
from rover_autonomy.goal_integrity import GoalGrid

# Explicitly require the earlier tests even on hosts without ROS. Do not silently
# accept a reduced collection, skipped scenario, or short interleaving campaign.
REQUIRED = {
    'test_goal_integrity': 6,      # bounds, frames, resizing, BT replan guards
    'test_s3_regressions': 34,     # false DONE, heading, fresh sensors, UUIDs
    'test_rule29_probes': 47,      # stalls, arrival, exhaustion, handover, jerk
    'test_s3g_probes': 20,         # <100 ms, frozen FollowPath, restart and trail
    'test_astra17': 28,            # passage, aborted route, restart away from tip
    'test_astra21': 60,            # grid/result/tick races, startup, pause, cancel
    'test_frontier_interleavings': 39,  # 17,280 exhaustive + 1,000 seeded schedules
}


def test_r_alias_and_live_dispatch():
    """Replay the geometry of R. Occupancy here is a free-grid control."""
    r = json.loads(Path(__file__).resolve().parents[1].joinpath('s3_evidence.json').read_text())
    g = r['grid']
    origin, res = g['origin'][:2], g['resolution']
    target = r['goal']
    col, row = [floor((p-o)/res) for p, o in zip(target, origin)]
    j, i = divmod(col + row*g['width'], g['width'])
    alias = [origin[0]+(i+.5)*res, origin[1]+(j+.5)*res]
    assert r['plan_count'] == 39 and col >= g['width'] and (i, j) == (24, 42)
    assert dist(alias, r['predicted_endpoint']) < 1e-8 and r['max_prediction_error'] < .00223
    m = message(origin=origin, resolution=res, width=g['width'], height=g['height'])
    grid = GoalGrid.from_message(m, 'map', 10_000_000_000)
    assert grid.cell(target) is None
    n, c = timeline('GOTO', (*target, 0.), start=tuple(r['pose_at_first_goal_status']))
    c.feed(10., have_map=False)
    n._on_map(m)
    n._on_costmap(m)
    n._tick()
    assert len(c.legs) == 1 and n.nav_intermediate
    p = c.legs[0][2][:2]
    assert grid.cell(p) is not None and dist(p, target) < dist(n.pose[:2], target)
    assert dist(p, alias) > .15 and n.goals_reached == 0


@pytest.mark.parametrize('mode', ['GOTO', 'RETURN'])
@pytest.mark.parametrize('x,y', [(5.5,.4),(-5.5,.4),(.4,5.5),(.4,-5.5)])
@pytest.mark.parametrize('result', [4, 5, 6])
def test_cancel_at_any_edge_cannot_steal_replacement(mode, x, y, result):
    n, c = timeline(mode, (x,y,0.))
    c.feed(10.)
    n._tick()
    assert len(c.legs) == 1 and n.nav_intermediate
    leg = n.goal[:2]
    assert all(isfinite(v) and -2 <= v < 2 for v in leg)
    assert dist(leg,(x,y)) < dist((0,0),(x,y))
    old = n.goal_seq
    n._run_tree('command', {'action':'cancel'})
    c.feed(10.02)
    n._action_terminal(old, result)
    assert n.state == 'IDLE' and not n.pending_actions and not n.goals_reached
    n._run_tree('command', {'action':'goto','x':1.,'y':0.,'yaw':0.})
    n._tick()
    owner = n.goal_seq
    assert owner != old and owner in n.pending_actions and n.goal[:2] == (1.,0.)
    c.feed(10.04)
    n._action_terminal(old, 4)
    assert n.state == 'GOTO' and not n.goals_reached and n.pending_actions == {owner}
    assert len(c.legs) == 2 and not c.commands


@pytest.mark.parametrize('face,width,kind', list(product(
    [False,True], [1.1,1.4,2.0], ['startup','resume','abort-before','cancel-before','two','repeat'])))
def test_transient_loss_does_not_consume_the_last_frontier(face, width, kind):
    # Observe at the opposite ends of the half-second policy period.
    for phase in (.001,.499):
        r = trial(kind, face, width=width, delay=phase)
        assert r['state'] == 'EXPLORE' and r['active'], r
        assert not r['credit'] and not r['failed'], r
        assert all(e[2] != 'RETURN' for e in r['trace']), r


class Coverage:
    def __init__(self):
        self.passed = Counter()
        self.schedules = 0
        self.suites = {}

    def pytest_collection_finish(self, session):
        # An external test file may have a node ID beginning with "::".
        self.suites = {item.nodeid: Path(str(item.fspath)).stem for item in session.items}

    def pytest_runtest_logreport(self, report):
        if report.when == 'call' and report.passed and report.nodeid in self.suites:
            self.passed[self.suites.pop(report.nodeid)] += 1
            self.schedules += sum(int(v) for k,v in report.user_properties if k == 'schedules')


if __name__ == '__main__':
    if not __debug__:
        raise SystemExit('Run with assertions enabled')
    coverage = Coverage()
    tests = [str(Path(__file__).resolve()), *[str(TEST / (k+'.py')) for k in REQUIRED]]
    status = pytest.main(['-q','--tb=short','-p','no:cacheprovider',
                          '--rootdir='+str(TEST), '--confcutdir='+str(TEST), *tests], plugins=[coverage])
    print('Passed by suite', dict(coverage.passed), 'schedules', coverage.schedules)
    missing = Counter({**REQUIRED, 's3_acceptance':61}) - coverage.passed
    if missing or coverage.schedules < 18280:
        raise SystemExit(f'Incomplete S3 acceptance {missing}, schedules {coverage.schedules}')
    raise SystemExit(status)
