"""Approach live traffic on the floor covered by a front-facing camera."""
import numpy as np
import pytest

from rover_autonomy.one.drive import Twist
from rover_autonomy.one.front import FrontView
from rover_autonomy.one.mapping import Scan, Track, rotate
from rover_autonomy.one.motion import closing_track, crossing_lines, line_tracks, walking_line
from rover_autonomy.one.pilot import Pilot


def view(distance=3.):
    return Scan(np.linspace(-np.pi, np.pi, 720, endpoint=False), np.full(720, distance))


@pytest.mark.parametrize("side", (-1, 1))
@pytest.mark.parametrize("yaw", (.7, -1.5))
def test_yield_before_horizon_survives_lost_sample_and_heading_change(side, yaw):
    pose = np.array([1., -.3, yaw])
    person = np.array([.51, -side*1.768])
    velocity = np.array([0., side*.52])
    line = walking_line(None, pose, 1., [(person, velocity)], view(), False, .17)
    assert line.pace(pose[:2], 1.) == 0 and line.pivot_exposed
    pose[2] += .2
    blind = view(np.nan)
    for t in (1.1, 2., 4.4, 6.):
        assert walking_line(line, pose, t, [], blind, False, .17) is line
        assert not line.pace(pose[:2], t) and line.pivot_exposed
    assert walking_line(line, pose, 6.1, [], view(), False, .17) is None


@pytest.mark.parametrize("side", (-1, 1))
def test_pace_ahead_of_traffic_and_replan_on_measured_departure(side):
    p = Pilot(.17)
    p.front = FrontView(.27)
    p.command("goto", (3., 0.))
    v = np.array([0., side*.5])
    p.depth_motion = ((np.array([.96, -side*1.5]), v),)
    p.tick(1., np.zeros(3), view(), mounted=True, correct=False)
    assert 0 < p.walking_line.pace(p.pose[:2], 1.) < p.max_speed
    assert p.crossing is None and p.passage is None
    p.depth_motion = ((np.array([.96, side*.2]), v),)
    p.tick(4.4, np.zeros(3), view(), mounted=True, correct=False)
    assert p.walking_line is None


@pytest.mark.parametrize("side", (-1, 1))
def test_no_crab_or_reverse_dock_with_forward_camera(monkeypatch, side):
    from rover_autonomy.one import pilot

    p = Pilot(.17)
    p.front = FrontView(.27)
    p.command("goto", (3., 0.))
    p.grid.evidence.fill(-5)
    walker = Track(np.array([.83, -side*1.2]), np.array([0., side*.5]), 1., 6)
    assert pilot.Crossing.propose(p.grid, p.pose, p.goal, [walker], 1., .17) is not None
    monkeypatch.setattr(pilot, "track_clusters", lambda *args: [walker])
    p.depth_motion = ((walker.xy, walker.velocity),)
    cmd = p.tick(1., np.zeros(3), view(), mounted=True, correct=False)
    assert not cmd.y and cmd.x >= 0 and p.walking_line is not None
    assert p.crossing is None and p.passage is None and p.dock is None
    assert p.reason != "direction outside camera"
    p.command("idle")
    assert p.walking_line is None


def test_motion_of_a_wall_slice_does_not_reserve_a_crossing():
    pose = np.zeros(3)
    t = Track(np.array([1., .8]), np.array([0., -.4]), 1., 6,
              history=((.4, np.array([1., 1.04])),))
    assert not list(line_tracks(pose, 1., [], [t], view(1.), False))
    assert not list(line_tracks(pose, 1.1, [], [t], view(), False))
    assert len(list(line_tracks(pose, 1., [], [t], view(), False))) == 1


@pytest.mark.parametrize("point,velocity", [([-.1, -1.], [.1, .5]), ([.8, 1.], [0., .5]),
                                            ([.7, 1.5], [0., -.25]), ([2., -.9], [0., .5])])
def test_only_imminent_forward_intersections_reserve_a_line(point, velocity):
    tracks = [(np.array(point), np.array(velocity))]
    assert walking_line(None, np.zeros(3), 1., tracks, view(), False, .17) is None


@pytest.mark.parametrize("order", [(.69, .44), (.44, .69)])
def test_closer_pivot_risk_wins_equal_speed_and_prediction_ends_at_exit(order):
    tracks = [(np.array([x, -.9]), np.array([0., .5])) for x in order]
    scan = view(2.)
    pose = np.zeros(3)
    line = walking_line(None, pose, 0., tracks, scan, False, .17)
    assert line.pivot_exposed
    scan.ranges[abs(scan.angles-np.arctan2(-.9, .44)) < .02] = 1.
    for t in (4., 20.):
        assert walking_line(line, pose, t, [], scan, False, .17) is line
        assert not line.pivot_exposed and line.pace(pose[:2], t) == 0.


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("reverse_order", [True, False])
def test_departure_cannot_release_occluded_second_walker(side, reverse_order):
    pose = np.zeros(3)
    lines = ()
    for i in range(14):
        t = i*.1
        tracks = [(np.array([.53+.22*t, side*(-.25+.53*t)]), np.array([.22, side*.53]))]
        scan = view()
        if i < 10:
            tracks.append((np.array([.51, side*(1.95-.5*t)]), np.array([0., -side*.5])))
        else:
            scan.ranges[(side*scan.angles > 1.) & (side*scan.angles < 1.55)] = np.nan
        if reverse_order:
            tracks.reverse()
        lines = crossing_lines(lines, pose, t, tracks, scan, False, .17)
        assert len(lines) == (2 if i < 10 else 1)
        assert lines[0].pivot_exposed and not lines[0].pace(pose[:2], t)


@pytest.mark.parametrize("side", [-1, 1])
def test_reversal_follows_nearby_depth_despite_laser_velocity_lag(side):
    pose = np.zeros(3)
    lines = ()
    scan = view()
    for i in range(32):
        t = .1*i
        point = np.array([.55, side*(-.25-abs(t-2.5)*.5)])
        v = np.array([0., side*.5])
        laser = Track(point.copy(), v, t, 6, history=((t-.5, point-.5*v),))
        depth = [(point, v if i < 25 else -v)]
        tracks = list(line_tracks(pose, t, depth, [laser], scan, False))
        assert len(tracks) == 1
        lines = crossing_lines(lines, pose, t, tracks, scan, False, .17)
        if i <= 30:
            assert len(lines) == 1 and lines[0].pivot_exposed
    assert not lines


@pytest.mark.parametrize("defect", [None, "edge", "missing", "incoherent", "old"])
def test_early_approach_requires_coherent_ranges_and_motion(defect):
    scan = view(1.5)
    history = [(i*.1, np.array([.6, 1.74-.08*i])) for i in range(3)]
    t = Track(np.array([.6, 1.5]), np.array([0., -.26]), .3, 4, history=tuple(history))
    if defect == "edge":
        scan.ranges[np.argmin(abs(scan.angles-np.arctan2(1.5, .6)))] = .7
    if defect == "missing":
        scan.ranges[:] = np.nan
    if defect == "incoherent":
        history[1][1][0] += .12
    if defect == "old":
        t.stamp += 1.
    result = closing_track(t, np.zeros(3), scan, False)
    if defect:
        assert result is None
    else:
        np.testing.assert_allclose(result, [0., -.8])


@pytest.mark.parametrize("dt,travel,yaw,active", [(1., .3, 0., True), (8.1, .3, 0., False),
                                                  (2., .60, 0., False), (2., .3, .2, False)])
def test_turn_staging_cannot_extend_its_original_budget(dt, travel, yaw, active):
    f = FrontView(.27)
    f.stage_start = (1., np.zeros(3))
    assert bool(f.staging(1.+dt, np.array([travel, 0., yaw]))) == active


@pytest.mark.parametrize("side", [-1, 1])
def test_recent_sightings_correct_biased_first_velocity(side):
    pose = np.zeros(3)
    lines = ()
    for i in range(24):
        pt = np.array([.49, side*(-1.50+.05*i)])
        velocity = np.array([0., side*(.59 if i == 0 else .5)])
        lines = crossing_lines(lines, pose, i*.1, [(pt, velocity)], view(), False, .17)
        assert len(lines) == 1
    projected = lines[0].projection(pose, 2.8)[0]
    np.testing.assert_allclose(projected, [.49, -.10*side], atol=.02)
    assert lines[0].pace(pose[:2], 2.8) == 0.


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("inverted", [False, True])
def test_occluded_walker_can_stop_short_of_predicted_point(side, inverted):
    pose = np.zeros(3)
    lines = ()
    for i in range(4):
        tracks = [(np.array([.48, side*(-.55+.05*i)]), np.array([0., side*.5]))]
        lines = crossing_lines(lines, pose, i*.1, tracks, view(), inverted, .17)
    # The centre ray is free but part of the approach remains unseen.
    scan = view()
    bearing = np.arctan2(-.22*side, .48)*(-1 if inverted else 1)
    scan.ranges[abs(scan.angles-bearing) < .08] = np.nan
    assert scan.sees_past(lines[0].projection(pose, 1.1)[0], inverted)
    for t in (1.1, 3.):
        lines = crossing_lines(lines, pose, t, [], scan, inverted, .17)
        assert len(lines) == 1 and lines[0].pivot_exposed
    assert not crossing_lines(lines, pose, 3.1, [], view(), inverted, .17)


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("distance", [.62, .79])
def test_opposite_departure_after_dropout_cannot_take_over_hidden_line(side, distance):
    pose = np.zeros(3)
    lines = ()
    for i in range(3):
        tracks = [(np.array([.57, side*(-.55+i*.05)]), np.array([0., side*.5]))]
        lines = crossing_lines(lines, pose, i*.1, tracks, view(), False, .17)
    second = [(np.array([distance, -.09*side]), np.array([0., -.55*side]))]
    lines = crossing_lines(lines, pose, 1., second, view(np.nan), False, .17)
    assert len(lines) == 1 and lines[0].pivot_exposed
    assert lines[0].velocity[1]*side > 0 and lines[0].estimate.stamp == .2


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("yaw", [0., 1.2])
def test_opposite_walker_beside_prediction_cannot_release_hidden_line(side, yaw):
    pose = np.array([.2, -.3, yaw])
    lines = ()
    for i in range(3):
        track = (np.array([.49, side*(-.36+.05*i)]), np.array([0., side*.5]))
        lines = crossing_lines(lines, pose, i*.1, [track], view(), False, .17)
    # The second walker is 23 cm beside the expected point, then exits.
    for t, x, y in ((.5, .72, -.11), (.6, .76, -.17)):
        second = (np.array([x, side*y]), np.array([0., -side*.6]))
        lines = crossing_lines(lines, pose, t, [second], view(np.nan), False, .17)
        assert len(lines) == 1 and lines[0].pivot_exposed
        assert lines[0].estimate.stamp == .2


@pytest.mark.parametrize("side", [-1, 1])
def test_turning_back_can_lag_prediction_on_the_same_path(side):
    pose = np.array([.2, -.3, 1.2])
    lines = ()
    v = np.array([0., side*.4])
    for i in range(3):
        track = (np.array([.55, side*(-.32+.04*i)]), v)
        lines = crossing_lines(lines, pose, i*.1, [track], view(), False, .17)
    # A turn during a 300 ms interval leaves the walker 12 cm behind.
    for i in range(9):
        track = (np.array([.55, side*(-.24-.04*i)]), -v)
        lines = crossing_lines(lines, pose, .5+.1*i, [track], view(np.nan), False, .17)
        if i < 8:
            assert len(lines) == 1 and lines[0].pivot_exposed
            assert lines[0].estimate.stamp == pytest.approx(.5+.1*i)
    assert not lines
