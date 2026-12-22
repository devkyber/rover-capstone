import numpy as np

from rover_autonomy.frontier import choose, connected_free, find_frontiers, frontier_mask, interior_viewpoints


def room_grid():
    """10 x 10 m at 0.1 m: known free left half, unknown right half, walls around."""
    g = np.full((100, 100), -1, dtype=np.int8)
    g[:, :50] = 0
    g[0, :50] = g[-1, :50] = 100
    g[:, 0] = 100
    return g


def test_frontier_is_the_free_unknown_border():
    m = frontier_mask(room_grid())
    ys, xs = np.nonzero(m)
    assert set(xs) == {49}
    assert ys.min() >= 1 and ys.max() <= 98


def test_one_cluster_goal_on_the_border_and_clear_of_walls():
    fs = find_frontiers(room_grid(), 0.1, (0.0, 0.0), (1.0, 5.0), clearance=0.3)
    assert len(fs) == 1
    f = fs[0]
    assert abs(f.x - 4.95) < 1e-6
    assert 4.0 < f.y < 6.0
    assert f.length > 8.0


def test_exploration_stages_inside_known_free_floor():
    grid = room_grid()
    pose = (1.0, 5.0)
    connected = connected_free(grid, .1, (0, 0), pose)
    viewpoints = interior_viewpoints(grid, .1, .36)
    frontiers = find_frontiers(grid, .1, (0, 0), pose, reachable=connected, viewpoints=viewpoints)
    assert len(frontiers) == 1 and 4.4 < frontiers[0].x < 4.6
    assert 4.0 < frontiers[0].y < 6.0


def test_blacklist_and_minimum_length():
    g = room_grid()
    assert find_frontiers(g, 0.1, (0, 0), (1, 5), blacklist=[(4.95, 5.0)], blacklist_radius=1.0) == []
    assert find_frontiers(g, 0.1, (0, 0), (1, 5), min_length=20.0) == []


def test_choose_prefers_near_large_and_keeps_previous():
    g = np.full((60, 60), 0, dtype=np.int8)
    g[:, 59] = -1                 # long frontier far right
    g[0, 10:14] = -1              # short frontier near the robot
    fs = find_frontiers(g, 0.1, (0, 0), (1.2, 0.5), min_length=0.3, clearance=0.0)
    assert len(fs) == 2
    near = min(fs, key=lambda f: f.distance)
    assert choose(fs, gain=0.0) == near
    far = max(fs, key=lambda f: f.distance)
    assert choose(fs, gain=0.0, previous=(far.x, far.y), hysteresis=10.0) == far


def test_exploration_ignores_unknown_separated_islands():
    g = np.full((24, 46), -1, dtype=np.int8)
    g[3:21, 2:15] = 0
    g[3:21, 27:44] = 0
    connected = connected_free(g, .1, (0, 0), (.8, .8))
    assert connected.sum() == 18 * 13
    frontiers = find_frontiers(g, .1, (0, 0), (.8, .8), reachable=connected)
    assert frontiers and all(f.x < 1.5 for f in frontiers)
    # Open a known passage and the second island becomes a valid direction.
    g[10, 14:28] = 0
    connected = connected_free(g, .1, (0, 0), (.8, .8))
    assert connected[8, 32]
