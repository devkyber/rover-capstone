"""A scan match can move odom without moving the furniture."""
import numpy as np
import pytest

from rover_autonomy.one.mapping import Grid, cell, rotate
from rover_autonomy.one.route import plan
from rover_autonomy.one.session import occupancy


@pytest.mark.parametrize("direction", [-1, 1])
def test_continuous_room_is_not_a_moving_arc(direction):
    from rover_autonomy.one.mapping import scan_centers, track_clusters

    # The seam chord is 8 cm, but the contour runs all around the rover.
    angles = direction*np.arange(80)*2*np.pi/80
    points = np.column_stack((np.cos(angles), np.sin(angles)))
    pose = np.array([.4, -.3, .2])
    assert not list(scan_centers(points, pose))
    assert not track_clusters(1., pose, points, [])


@pytest.mark.parametrize("direction", [-1, 1])
def test_long_contour_does_not_hide_a_separate_walker_across_seam(direction):
    from rover_autonomy.one.mapping import scan_centers, track_clusters

    line = np.arange(15)*.11
    folded = np.column_stack((1.+np.r_[line, line[-2:0:-1]], np.zeros(28)))
    previous = []
    for i in range(6):
        arc = np.array([[-1., y+.05*i] for y in (-.07, 0., .07)])
        hits = np.vstack([arc[1:], folded, arc[:1]])[::direction]
        centres = list(scan_centers(hits, np.zeros(3)))
        assert len(centres) == 1 and centres[0][0] < -1.
        previous = track_clusters(1.+.1*i, np.zeros(3), hits, previous)
    assert len(previous) == 1 and previous[0].moving
    assert previous[0].velocity[1] > 0


def test_lip_projection_pairs_live_rows_to_fixed_ids_across_reordering():
    g = Grid()
    odom = np.array([[1.1, .21], [.84, -.11], [1.1, -.15]])
    g.project_depth(np.zeros(3), {"drop_lips": odom}, {"drop_lips": odom})
    original = g.depth_anchors["drop_lips"][1].copy()
    for order in ([1, 0, 2], [2, 1, 0]):
        local = rotate(odom[order] - [.19, .1], -.11)
        g.project_depth(np.array([.15, .04, .02]), {"drop_lips": local},
                        {"drop_lips": odom[order]})
        np.testing.assert_array_equal(g.depth_anchors["drop_lips"][1], original)
        np.testing.assert_allclose(g.local_lips, rotate(original - [.19, .1], -.11))
    g.project_depth(np.zeros(3), {"drop_lips": odom[:0]}, {"drop_lips": odom[:0]})
    assert g.local_lips is None and "drop_lips" not in g.depth_anchors


def test_turn_preserves_multiple_measurements_and_unpaired_or_mixed_cells():
    g = Grid()
    pts = np.array([[.35, .324], [.35, .323]])
    source = {"objects": pts, "drop_lips": pts[:0]}
    g.project_depth(np.zeros(3), source, source)
    g.low[tuple(cell([.2, .2]))] = True
    xy = np.zeros(2)
    np.testing.assert_allclose(g.nearby_low(xy), [[.2, .2], [.35, .3]])
    np.testing.assert_allclose(g.nearby_low(xy, exact_objects=True),
                               np.vstack(([.2, .2], pts)))
    g.drops[tuple(cell(pts[0]))] = True
    np.testing.assert_allclose(g.nearby_low(xy, exact_objects=True),
                               np.vstack((g.nearby_low(xy), pts)))


@pytest.mark.parametrize("angle", [-1.2, .67, np.pi])
def test_historical_marks_stay_put_but_guard_uses_current_odom(angle):
    g = Grid()
    g.bounds = cell([[-4., -4.], [4., 4.]])
    raw = np.array([[.36, -.14], [1.6, .85]], dtype=np.float32)
    source = {"objects": raw, "drop_lips": raw[:1]}
    g.project_depth(np.zeros(3), source, source)
    pose = np.array([.4, -.6, angle])
    # Same keys in a different order and one newly observed point.
    other = np.array([[.6, .45]], dtype=np.float32)
    updated = {"objects": np.vstack([raw[::-1], other]), "drop_lips": raw[:1]}
    local = g.project_depth(pose, updated, updated)
    np.testing.assert_allclose(local, np.vstack((raw[:1], other, raw[:1])))
    np.testing.assert_allclose(g.depth_centres["objects"][:2], raw[::-1])
    np.testing.assert_allclose(g.depth_centres["drop_lips"], raw[:1])
    np.testing.assert_allclose(g.depth_centres["objects"][2:], rotate(other, angle)+pose[:2])
    assert g.drops[tuple(cell(raw[0]))]
    # Source withdrawal removes its anchor. Reacquisition uses the new frame.
    empty = {"objects": raw[:0]}
    g.project_depth(pose, empty, empty)
    assert not g.depth_anchors and not g.low.any() and not g.drops.any()
    g.project_depth(pose, source, source)
    np.testing.assert_allclose(g.depth_centres["objects"], rotate(raw, angle)+pose[:2])


@pytest.mark.parametrize("rotation", [0., np.pi/2, np.pi, -np.pi/2])
def test_moved_door_requires_both_layers_to_clear_then_replans(rotation):
    g = Grid()
    origin = np.array([.6, -.8])
    def world(xy):
        return rotate(xy, rotation)+origin

    g.bounds = cell([origin-3., origin+3.])
    lanes = np.arange(-10, 11)*.05
    hall = np.array([(x*.05, y) for x in range(-9, 52) for y in lanes])
    g.evidence[tuple(cell(world(hall)).T)] = -6
    closed = world(np.column_stack((np.ones_like(lanes), lanes)))
    opened = world(np.column_stack((1.5+lanes, np.full_like(lanes, .5))))
    at = tuple(cell(closed).T)
    g.evidence[at] = 12
    start, goal = np.r_[origin, rotation], world([2., 0.])
    def reached():
        path, stage = plan(g, start, goal, half_width=.27)
        return not stage and len(path) and np.allclose(path[-1], goal)

    def observe(points):
        marks = {"objects": points}
        g.project_depth(np.zeros(3), marks, marks)

    observe(closed)
    assert not reached()
    observe(opened)
    assert not reached()  # D455 withdrew the old panel but LiDAR still sees it.
    observe(closed)
    far = cell(world(np.column_stack((np.full_like(lanes, 2.4), lanes*2.4))))
    for _ in range(4):
        g.clear_rays(cell(origin), far)
    assert (g.evidence[at] < 0).all()
    assert not reached()  # Crossing beams alone cannot erase low marks.
    observe(opened)
    assert reached()
    corner, image = occupancy(g)
    ij = np.rint((np.vstack((closed, opened))-corner)/.05-.5).astype(int)
    # The final closed cell is the hinge, shared by both orientations.
    assert (image[tuple(ij[:len(closed)-1, ::-1].T)] == 0).all()
    assert (image[tuple(ij[len(closed):, ::-1].T)] == 100).all()
