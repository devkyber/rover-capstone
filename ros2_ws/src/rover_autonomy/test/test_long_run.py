import numpy as np
from rover_autonomy.frontier import _dilate, find_frontiers
from rover_autonomy.return_trail import ReturnTrail


def test_clearance_is_exactly_a_disk_even_on_tiny_maps():
    rng = np.random.default_rng(42)
    for shape in ((1, 1), (1, 7), (4, 2), (29, 32)):
        y, x = np.indices(shape)
        for r in (0, 1, 2, 5, 6, 9):
            mask = rng.random(shape) < .025
            mask[0, -1] = True
            expected = np.zeros_like(mask)
            for py, px in zip(*np.nonzero(mask)):
                expected |= (x - px)**2 + (y - py)**2 <= r*r
            assert np.array_equal(_dilate(mask, r), expected)


def test_original_shortlist_on_random_maps():
    rng = np.random.default_rng(151147)
    checked = 0
    for _ in range(100):
        g = rng.choice([-1, 0, 100], size=(25, 32), p=[.1, .88, .02])
        args = (g, .1, (-1., -1.), (0., 0.), .4, .1, [(0., 0.)])
        regular = find_frontiers(*args)
        if regular:
            checked += 1
            assert find_frontiers(*args, alternate_min_distance=.5,
                                  failed_centres=[(0., 0.)]) == regular
    assert checked > 90


def test_alternate_respects_radius_and_requires_failure():
    g = np.zeros((40, 30), np.int8)
    g[:, 25:] = -1
    args = (g, .1, (0., 0.), (2.45, .05))
    original, = find_frontiers(*args)
    failed = [(original.x, original.y)]
    assert not find_frontiers(*args, blacklist=failed, alternate_min_distance=.5)
    alt, = find_frontiers(*args, blacklist=failed, alternate_min_distance=.5,
                          failed_centres=failed)
    assert alt.x == original.x and abs(alt.y - original.y) >= .6
    assert alt.distance > .5 and g[int(alt.y/.1), int(alt.x/.1)] == 0
    assert not find_frontiers(*args, blacklist=failed, alternate_min_distance=5.,
                              failed_centres=failed)


def test_history_and_map_discontinuity():
    trail = ReturnTrail()
    for i in range(9):
        trail.observe((.5*i, 0., 0.), .5*i)
    grid = np.zeros((4, 20), np.int8)
    args = ((4., 0., 0.), (0., 0., 0.), grid, .25, (0., 0.))
    assert trail.intermediate(*args) == (3., 0.)
    grid[0, 12] = 100
    assert trail.intermediate(*args) == (2.5, 0.)
    grid[:] = -1
    assert trail.intermediate(*args) is None
    grid[:] = 0
    trail.observe((4., 0.), 10.)
    assert trail.intermediate(*args) is None
    trail.observe((2., 0.), 10.5)
    assert len(trail.points) == 1
    trail.observe((float("nan"), 0.), 11.)
    assert not trail.points
