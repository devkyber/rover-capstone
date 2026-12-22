"""HOME survives old checkpoints without inventing a driven odometry trail."""
import pytest

from test_s3g_probes import timeline, snapshot, NS


@pytest.mark.parametrize('paused', [False, True])
@pytest.mark.parametrize('missing', ['route', 'trail', 'both'])
def test_legacy_retrace_resumes_original_home_after_uuid_reconciliation(paused, missing):
    node, clock = timeline('RETURN', target=(0., 0., 0.), start=(1., 0., 0.))
    clock.feed(10.)
    node._tick()
    old = node.goal_seq
    record = snapshot('S3k', 'PAUSED' if paused else 'RETURN', 'RETURN' if paused else None,
                      'operator' if paused else None, None, node.home, False, 0, 0, [], 1., clock.seconds)
    record.update(breadcrumb_return=True, pending_actions=[
        {'seq': old, 'uuid': list(node.pending_goal_ids[old][1].uuid), 'kind': 'nav'}])
    if missing == 'route':
        node.breadcrumbs.record(1, (0., 0., 0.), (0., 0., 0.))
        record['breadcrumbs'] = node.breadcrumbs.snapshot()
    if missing == 'trail':
        record['retrace'] = {'resume': 'EXPLORE', 'cursor': 0, 'failures': 0, 'alternatives': {}}
    other, following = timeline()
    following.feed(10., (1., 0., 0.))
    other._restore(record)
    assert other.state == 'PAUSED' and other.paused_from == 'RETURN'
    assert other.home == (0., 0., 0.) and other.retrace is None
    assert other.mission == {'points': [[0., 0., 0.]], 'loop': False, 'index': 0}
    assert other.auto_resume.cause == ('operator' if paused else 'drive')
    other.state = 'RETURN'
    other._tick()
    assert not following.legs and old in other.pending_actions
    other.action_queries[old]['future'].set_result(NS(status=0))
    following.feed(10.02, (1., 0., 0.))
    other._tick()
    assert following.legs[-1][0] == 10.02 and other.goal == other.home
    assert not other.goals_reached and not following.commands


def test_retrace_checkpoint_without_home_or_trail_cannot_invent_a_route():
    node, _ = timeline()
    node._restore({'state': 'RETURN', 'breadcrumb_return': True})
    assert node.state == 'FAILED' and node.retrace is None
