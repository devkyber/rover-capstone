import math

import numpy as np

from rover_sim.world import World, _ray_segments


def test_post_culling_preserves_all_ranges_including_grazing_and_vertical_rays():
    rng = np.random.default_rng(15)
    for walls in ([], [[0, 0, 12, 0, 12, 5, 0, 5, 0, 0]]):
        world = World({"walls": walls, "posts": [[3., 2., .25], [4., 2., .25], [8., 1., .1]]})
        for x, y in [(0., 2.25), (3., 2.), (3., 2.25), (3.249, 2.), (9., 2.)]:
            angles = np.r_[0., math.pi, rng.uniform(-math.pi, math.pi, 1800)]
            dx, dy = np.r_[0., np.cos(angles)], np.r_[0., np.sin(angles)]
            expected = _ray_segments(x, y, dx, dy, world.segments)[0]
            np.testing.assert_array_equal(world._static_ranges(x, y, dx, dy), expected)


def test_no_hit_and_vertical_rays_keep_drop_bottom_and_box_top():
    world = World({"drops": [[1., 1., .4, .4, 0., .3]],
                   "low": [[2., 1., .4, .4, 0., .2]]})
    rays = np.array([[0., 0., -1.], [0., 0., 1.], [1., 0., 0.]])
    with np.errstate(all="raise"):
        np.testing.assert_allclose(world.cast3d((1., 1., .5), rays, 5.), [.8, np.inf, np.inf])
        np.testing.assert_allclose(world.cast3d((2., 1., .5), rays, 5.), [.3, np.inf, np.inf])

ROOM = {"start": [1.0, 1.0, 0], "walls": [[0, 0, 4, 0, 4, 3, 0, 3, 0, 0]],
        "posts": [[3.0, 1.0, 0.2]]}


def test_cast_hits_walls_and_posts():
    w = World(ROOM)
    r = w.cast((1.0, 1.0), np.array([0.0, math.pi / 2, math.pi, -math.pi / 2]), 10.0)
    assert abs(r[0] - 1.8) < 1e-6          # post at x 3.0 - 0.2
    assert abs(r[1] - 2.0) < 1e-6
    assert abs(r[2] - 1.0) < 1e-6
    assert abs(r[3] - 1.0) < 1e-6


def test_range_limit_and_people():
    spec = dict(ROOM, people=[{"path": [[2.0, 2.0], [2.0, 2.0]], "radius": 0.25}])
    w = World(spec)
    r = w.cast((1.0, 2.0), np.array([0.0]), 10.0)
    assert abs(r[0] - 0.75) < 1e-6
    assert math.isinf(w.cast((1.0, 1.0), np.array([math.pi / 2]), 1.5)[0])


def test_footprint_contact_and_clearance():
    w = World(ROOM)
    assert w.footprint_hits((1.0, 1.0, 0.0), 0.21, 0.26) is None
    assert w.footprint_hits((0.15, 1.0, 0.0), 0.21, 0.26) == "static"   # through the west wall
    assert w.footprint_hits((2.65, 1.0, 0.0), 0.21, 0.26) == "static"   # touching the post
    assert abs(w.clearance((1.0, 1.0, 0.0)) - 1.0) < 1e-6


def test_person_walks_back_and_forth():
    w = World(dict(ROOM, people=[{"path": [[0, 0], [1, 0]], "speed": 1.0}]))
    p = w.people[0]
    w.step(0.5)
    assert abs(p.pos[0] - 0.5) < 1e-9
    w.step(1.0)
    assert abs(p.pos[0] - 0.5) < 1e-9      # reached 1.0 and came back


def test_person_waits_for_the_rover():
    w = World(dict(ROOM, people=[{"path": [[0.5, 2.0], [3.5, 2.0]], "speed": 1.0}]))
    rover = ((2.0, 2.0, 0.0), 0.21, 0.26)
    for _ in range(40):
        w.step(0.05, rover)
    p = w.people[0]
    assert p.pos[0] < 2.0 - 0.21 - 0.22 - 0.2           # stopped short of the rover
    assert w.footprint_hits(rover[0], 0.21, 0.26) is None
    for _ in range(30):
        w.step(0.05)                                     # rover gone: walks on
    assert p.pos[0] > 2.0


def test_person_turns_back_after_waiting():
    w = World(dict(ROOM, people=[{"path": [[0.5, 2.0], [3.5, 2.0]], "speed": 1.0}]))
    rover = ((2.0, 2.0, 0.0), 0.21, 0.26)
    for _ in range(108):                                 # 0.8 s walk, 4 s wait, 0.6 s back
        w.step(0.05, rover)
    assert w.people[0].pos[0] < 1.0


def test_free_area_flood_fill():
    w = World(ROOM)
    free = w.free_area_mask(0.1, (0, 0, 4, 3))
    area = free.sum() * 0.01
    assert 10.0 < area < 12.0


LOWROOM = dict(ROOM, posts=[], low=[[2.5, 1.0, 0.2, 1.0, 0, 0.05]], drops=[[1.0, 2.5, 1.0, 0.6, 0, 0.5]])


def test_lidar_ignores_low_box_but_depth_sees_it():
    w = World(LOWROOM)
    assert abs(w.cast((1.0, 1.0), np.array([0.0]), 10.0)[0] - 3.0) < 1e-6   # wall, not the box
    cam = (1.0, 1.0, 0.10)
    level = np.array([[1.0, 0.0, 0.0]])
    assert abs(w.cast3d(cam, level, 10.0)[0] - 3.0) < 1e-6                     # above the box
    down = np.array([[math.cos(-0.05), 0.0, math.sin(-0.05)]])                 # z 0.10 -> 0.025 at 1.4 m
    r = w.cast3d(cam, down, 10.0)[0]
    assert abs(r * math.cos(-0.05) - 1.4) < 1e-3                               # front face x 2.4
    steep = np.array([[math.cos(-0.08), 0.0, math.sin(-0.08)]])                # floor at 1.25 m: before the box
    r = w.cast3d(cam, steep, 10.0)[0]
    assert abs(r * math.sin(0.08) - 0.10) < 1e-6


def test_drop_returns_below_floor_and_counts_as_contact():
    w = World(LOWROOM)
    cam = (1.0, 1.0, 0.10)
    d = np.array([[0.0, math.cos(-0.08), math.sin(-0.08)]])                     # floor would be at y 2.25..
    r = w.cast3d(cam, d, 10.0)[0]
    z = 0.10 + r * math.sin(-0.08)
    assert abs(z + 0.5) < 1e-6                                                  # floor y 2.25 is inside the drop
    assert w.footprint_hits((1.0, 2.0, 0.0), 0.21, 0.26) == "drop"
    assert w.footprint_hits((2.4, 1.0, 0.0), 0.21, 0.26) == "low"
    assert w.clearance((1.0, 1.0, 0.0)) < 1.3                                  # drop edge at y 2.2
