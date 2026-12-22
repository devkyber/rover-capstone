import numpy as np

from rover_autonomy.frontier import (ExploreProgress, Frontier, choose_exploration,
                                     connected_candidates, unknown_gain)


def test_pose_history_rejects_spins_and_resets_on_discontinuity():
    w = ExploreProgress()
    for i in range(30):
        assert not w.observe(.5*i, (.05*i, 0., 0.))
    for i in range(30, 51):
        stalled = w.observe(.5*i, (1.5, .01*(-1)**i, i*.2))
    assert stalled
    w.defer(25., (2., 3.))
    assert not w.observe(25.5, (1.5, 0.))
    assert not w.observe(26., (5., 5.))
    assert not w.held


def test_prefer_unvisited_branch_and_allow_return_if_only_choice():
    g = np.zeros((60, 80), dtype=np.int8)
    g[:, :10] = g[:, 70:] = -1
    home = Frontier(1.05, 3., 25, 2.5, 3.)
    ahead = Frontier(6.95, 3., 10, 1., 3.)
    args = (g, .1, (0., 0.), (4., 3., 3.1), [(1., 3.), (2., 3.), (3., 3.)])
    assert choose_exploration([home, ahead], *args) == ahead
    assert choose_exploration([home], *args) == home
    g[:, 50] = 100
    assert choose_exploration([home, ahead], *args) == home


def test_passage_stays_available_and_walls_hide_unknown():
    g = np.zeros((40, 50), dtype=np.int8)
    g[:, 20] = 100
    g[20, 20] = 0
    g[:, 31:] = -1
    target = Frontier(3.05, 2.05, 10, 1., 2.)
    island = Frontier(4.45, 2.05, 10, 1., 3.)
    before = g.copy()
    assert connected_candidates(g, .1, (0., 0.), (1., 2.), [island, target]) == [target]
    assert np.array_equal(g, before)
    assert unknown_gain(g, .1, (0., 0.), target) > .2
    g[:, 31] = 100
    assert unknown_gain(g, .1, (0., 0.), target) == 0.


def test_remote_centroid_lost_during_slide_uses_our_side_of_gap():
    g = np.zeros((60, 140), np.int8)
    g[:, 124:128] = -1
    g[:, 130:] = -1
    ahead = Frontier(12.95, 3., 15, 1.5, 4.45)
    back = Frontier(3.95, 3., 35, 3.5, 4.55)
    args = (g, .1, (0., 0.), (8.5, 3., 0.), [(4., 3.), (6., 3.), (8., 3.)])
    result = choose_exploration([back, ahead], *args, home=(0., 3.))
    assert 12.0 < result.x < 12.4
    assert g[int(result.y/.1), int(result.x/.1)] == 0
    g[:, 124:128] = 100
    assert choose_exploration([back, ahead], *args, home=(0., 3.)) == back


def test_only_backward_exit_is_not_suppressed_by_exploration_bias():
    g = np.zeros((60, 140), np.int8)
    back = Frontier(3.95, 3., 35, 3.5, 4.55)
    args = (g, .1, (0., 0.), (8.5, 3., 0.), [(4., 3.), (6., 3.), (8., 3.)])
    assert choose_exploration([back], *args, home=(0., 3.)) == back


def test_avoid_backtracking_after_a_brief_reversal():
    g = np.zeros((60, 150), np.int8)
    ahead = Frontier(12.55, 3., 15, 1.5, 6.)
    back = Frontier(3.65, 3., 35, 3.5, 2.9)
    trail = [(x, 3.) for x in np.arange(1., 8.6, .3)] + [(8., 3.), (7., 3.)]
    assert choose_exploration([back, ahead], g, .1, (0., 0.), (6.55, 3., 3.1),
                              trail, home=(0., 3.)) == ahead


def test_early_approach_mirrors_and_never_uses_unknown_or_a_closed_lane():
    from rover_autonomy.frontier import side_approach
    grid = np.zeros((80, 100), np.int8)
    grid[42:55, 47:53] = 100
    args = (.05, (0., 0.), (2., 2., 0.), (4., 2.), .30)
    for g, sign in ((grid, -1), (grid[::-1], 1)):
        point, side = side_approach(g, *args, early=True)
        assert sign == side and sign*(point[1]-2.) > .2 and point[0] > 2.2
    assert side_approach(np.zeros_like(grid), *args, early=True) is None
    for value in (-1, 100):
        grid[:40, :] = value
        assert side_approach(grid, *args, early=True) is None


def test_stall_does_not_promote_a_disconnected_or_recently_failed_branch():
    g = np.zeros((60, 100), np.int8)
    g[:, 29] = 100
    back = Frontier(1., 3., 50, 5., 3.)
    ahead = Frontier(6., 3., 12, 1.2, 2.)
    other = Frontier(6.75, 3., 10, 1., 2.75)
    args = (g, .1, (0., 0.), (4., 3., 0.), [(3., 3.)])
    kw = dict(home=(0., 3.), stalled_at=(6., 3.))
    assert choose_exploration([back, ahead], *args, **kw) is None
    assert choose_exploration([back, ahead, other], *args, **kw) == other
    assert choose_exploration([back, ahead, other], *args, held=[(6.75, 3.)], **kw) is None


def test_stall_keeps_an_alternative_on_a_wide_opening_despite_a_return_route():
    from rover_autonomy.frontier import find_frontiers
    g = np.zeros((60, 100), np.int8)
    g[:, :10] = g[:, 90:] = -1
    args = (g, .1, (0., 0.), (6., 3.))
    goal = (8.95, 3.)
    fs = find_frontiers(*args, stalled_at=goal)
    best = choose_exploration(fs, *args[:3], (*args[3], 0.), [(4., 3.)],
                              home=(1., 3.), stalled_at=goal)
    assert best.x > 8. and abs(best.y-3.) > .6
    assert g[int(best.y/.1), int(best.x/.1)] == 0
