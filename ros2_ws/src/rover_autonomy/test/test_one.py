"""Vehicle-free tests of the production mission boundary and crossing planner."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from rover_autonomy.one.drive import Twist
from rover_autonomy.one.mapping import Scan, cell
from rover_autonomy.one.session import Session, UprightScan, occupancy
from rover_drive.controller import VEL_TO_RADS


def setup():
    cfg = Path(__file__).resolve().parents[2] / "rover_drive/config/rover.yaml"
    drive = yaml.safe_load(cfg.read_text(encoding="utf8"))["drive"]["ros__parameters"]
    assert drive["max_drive_raw"] == 70
    s = Session(drive["max_drive_raw"]*drive["wheel_radius"]*VEL_TO_RADS, drive["nav_timeout_s"])
    angles = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    scan = Scan(angles, np.full(len(angles), 4.))
    s.step(1., 1., (0., 0., 0.), scan)
    return s, scan


@pytest.mark.parametrize("inverted", [False, True])
def test_inside_octagon_never_maps_or_clears_but_remains_live(inverted):
    from rover_autonomy.one.front import FrontView
    from rover_autonomy.one.mapping import outside_body
    s, _ = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.command("explore")
    p.next_plan = 10.
    p.visits.append(np.zeros(2))
    p.route = np.array([[0., 0.], [0., .9]])
    p.frontier = True
    # The last point is in the clipped corner outside the octagon.
    points = np.array([[-.297, -.175], [.164, .286], [.31, -.22], [.308, .285]])
    np.testing.assert_array_equal(outside_body(points, p.front), [False, False, False, True])
    p.grid.evidence.fill(0)
    for i, point in enumerate(points[:-1]):
        a = np.arctan2(point[1], point[0])
        scan = Scan(np.r_[np.linspace(-.08, .08, 20), a],
                    np.r_[np.full(20, 3.), np.linalg.norm(point)])
        actual = point * (1, -1 if inverted else 1)
        along = tuple(cell(.65*actual))
        p.grid.evidence[along] = 7
        v = p.tick(2.+i, np.zeros(3), scan, inverted, mounted=True, correct=False)
        assert p.grid.evidence[tuple(cell(actual))] == 0
        assert p.grid.evidence[along] == 7
        assert v == Twist() and p.reason == "turn blocked"
        np.testing.assert_allclose(p.front.blocker[1], actual)
    assert p.grid.evidence[tuple(cell((3., 0.)))] > 0


def test_arc_minimum_rejects_intermediate_contact_without_sampling_padding():
    from rover_autonomy.one.front import FrontView, pivot_arc_clear
    f = FrontView(.27)
    for sign in (-1., 1.):
        p = np.array([[.324, sign*.226]])
        assert f.turn_clear(p, rate=sign*.38)
        assert not f.turn_clear(p, rate=-sign*.38)
        # Ends outside, corner intersects in between, even across the pi seam.
        p = np.array([[-.395, 0.]])
        assert not pivot_arc_clear(p, sign*math.pi/2, f.turn_half, f.turn_cut)
        assert not pivot_arc_clear(p, sign*math.pi*2, f.turn_half, f.turn_cut)
        assert pivot_arc_clear(p, sign*.05, f.turn_half, f.turn_cut)
        # Exact corner tangency during the arc still counts as contact.
        tangent = np.array([[math.hypot(.32, .24), 0.]])
        assert not pivot_arc_clear(tangent, sign*math.pi/2, f.turn_half, f.turn_cut)


@pytest.mark.parametrize("sign", [-1., 1.])
def test_bevel_preserves_axes_and_checks_both_partial_arcs(sign):
    from rover_autonomy.one.front import FrontView, pivot_arc_clear
    f = FrontView(.27)
    np.testing.assert_allclose(f.turn_half, [.32, .30])
    assert f.turn_cut == pytest.approx(.06)

    def clear(x, y, yaw):
        return pivot_arc_clear(np.array([[x, sign*y]]), sign*yaw, f.turn_half, f.turn_cut)

    # Axis ends and the middle of the diagonal are closed boundaries.
    for x, y in ((.32, 0.), (0., .30), (.28, .28), (.27, .29), (.279, .279)):
        assert not clear(x, y, .05)
    # A 398 mm radius can reach the longer vertex but not the shorter one.
    # Only the first direction crosses a vertex, and both endpoints are free.
    a = .398/math.sqrt(2)
    assert clear(a, a, .05)
    assert not clear(a, a, .20)
    assert clear(a, a, -.20)
    for radius in (.401, .41, .42):
        a = radius/math.sqrt(2)
        assert clear(a, a, 2*math.pi)


def test_classified_turn_uses_measured_location_not_duplicate_grid_centre():
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    empty = np.empty((0, 2))
    s.correction = (.04, 0., 0.)
    mark = np.array([[.324, .226]])
    s.marks = {"objects": mark, "drop_lips": empty}
    s.step(1.1, 1.1, (0., 0., 0.), scan)
    # World (.364,.226) snaps onto the bevel at (.31,.25) in body coordinates.
    assert p.grid.low[tuple(cell((.35, .25)))]
    away = Twist(w=.38)
    assert p.guard(away, empty, [], 1.1, mark) == away
    unpaired = tuple(cell((.3, .25)))
    p.grid.low[unpaired] = True
    assert p.guard(away, empty, [], 1.1, mark) == Twist()
    p.grid.low[unpaired] = False
    assert p.guard(Twist(w=-.38), empty, [], 1.1, mark) == Twist()
    s.marks["drop_lips"] = mark
    s.step(1.2, 1.2, (0., 0., 0.), scan)
    assert p.guard(away, empty, [], 1.2, mark) == Twist()


def test_turn_approach_checks_drop_through_candidate_and_stop_horizon():
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    g = s.pilot.grid
    g.evidence.fill(-1)
    for x, allow in ((.55, False), (.65, False), (.95, True)):
        f = FrontView(.27)
        for t in (1.1, 1.2, 1.3):
            f.observe(t, np.zeros((6, 3)), -.3, .1)
        g.drops.fill(False)
        g.drops[tuple(cell((x, 0.)))] = True
        v = f.turn_approach(g, np.zeros(3), np.array([[-.334, .208]]), (), 1.31, .15)
        assert (v == Twist(.10)) if allow else (v is None)


def test_project_depth_once_at_corrected_pose(monkeypatch):
    s, scan = setup()
    g = s.pilot.grid
    s.marks = {"objects": np.array([[.35, .27]]), "drop_lips": np.array([[.4, -.1]])}
    monkeypatch.setattr(g, "correct", lambda pose, hits: np.array([.2, 0., 0.]))
    s.step(2., 2., (.1, 0., 0.), scan)
    assert g.low.sum() == 2 and g.drops.sum() == 1
    assert g.low[tuple(cell((.45, .27)))] and g.drops[tuple(cell((.5, -.1)))]
    s.marks = {}
    s.step(2.1, 2.1, (.1, 0., 0.), scan)
    assert not g.low.any() and not g.drops.any()


@pytest.mark.parametrize("xy", [(-.23, -.38), (.36886, .27376)])
def test_measured_points_beyond_monitor_corner_keep_unclassified_and_drop_guard(xy):
    from rover_autonomy.one.front import FrontView, TURN_RADIUS
    s, scan = setup()
    p = s.pilot
    f = p.front = FrontView(.27)
    point = np.array([xy])
    assert np.linalg.norm(f.turn_half) < np.linalg.norm(point) < TURN_RADIUS
    empty = np.empty((0, 2))
    for rate in (-.38, .38):
        assert f.turn_clear(point, rate=rate)
    s.marks["objects"] = point
    for i, lips in enumerate((None, empty, point, empty)):
        if lips is not None:
            s.marks["drop_lips"] = lips
        t = 1.1 + i*.1
        s.step(t, t, (0., 0., 0.), scan)
        for rate in (-.38, .38):
            request = Twist(w=rate)
            assert p.guard(request, empty, [], t, point) == (request if lips is empty else Twist())
            if lips is not empty:
                assert f.blocker[0] == "depth"


def test_single_nearby_return_blocks_both_directions_for_lidar_and_depth():
    from rover_autonomy.one.front import FrontView
    f = FrontView(.27)
    f.object_only = True
    point = np.array([[-.23, -.234]])  # 32.8 cm from the centre
    for rate in (-.38, .38):
        assert not f.turn_clear(point, rate=rate)
        assert f.blocker[0] == "lidar"
        assert not f.turn_clear((), point, rate=rate)
        assert f.blocker[0] == "depth"


def test_front_left_cell_inside_sweep_keeps_only_away_turn_open():
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    s.correction = (.878, .073, 0.)
    point = np.array([[.341, .20]])
    s.marks["objects"] = point
    away, toward = Twist(w=.38), Twist(w=-.38)
    empty = np.empty((0, 2))
    for i, lips in enumerate((None, empty, point, empty)):
        if lips is not None:
            s.marks["drop_lips"] = lips
        t = 1.1 + i*.1
        s.step(t, t, (0., 0., 0.), scan)
        assert p.guard(toward, empty, [], t, point) == Twist()
        assert p.front.blocker[0] == "depth"
        allowed = away if lips is empty else Twist()
        assert p.guard(away, empty, [], t, point) == allowed
        assert p.guard(away, empty, [], t, [[.28, .24]]) == Twist()
        assert p.guard(away, np.array([[-.337, .207]]), [], t, point) == Twist()
    assert p.front.blocker[0] == "lidar"


def test_mount_already_upright():
    msg = SimpleNamespace(angle_min=0., angle_increment=math.pi/2, range_min=.05,
                          range_max=12., ranges=[1., 2., np.nan, np.inf, 0., 9.])
    scan = UprightScan(msg, (.1, -.2, math.pi/2))
    points, valid = scan.hits(False)
    np.testing.assert_allclose(points[:2], [[.1, .8], [-1.9, -.2]])
    assert valid.tolist() == [True, True, False]


def test_goto_arrival_without_handover_and_stale_inputs():
    s, scan = setup()
    assert not s.command({"action":"goto","x":1,"y":0}, False)
    assert s.command({"action":"goto","x":1,"y":0}, True)
    assert s.step(1.1, 1.1, (0., 0., 0.), scan).x > 0
    assert s.step(1.2, 1.1, (1., 0., 0.), scan) == Twist()
    assert s.step(2., 1.3, (1., 0., 0.), scan) == Twist()
    assert not s.fresh(2.)
    assert s.pilot.mode == "goto"
    assert s.step(2., 2., (1., 0., 0.), scan) == Twist()
    s.step(2.1, 2.1, (1., 0., 0.), scan)
    assert s.reached == 1 and s.detail == "goal reached"
    assert s.status(2.1, True, False)["state"] == "DONE"


def test_session_frame_and_depth_withdrawal():
    s, scan = setup()
    s.correction = None
    s.marks["objects"] = np.array([[4., 6.]])
    s.step(1.1, 1.1, (4., 5., math.pi/2), scan)
    assert s.pilot.grid.low[tuple(cell([1., 0.]))]
    # At the new pose the same circular wall is centred 10 cm behind us.
    a = scan.angles
    shifted = Scan(a, np.sqrt(16. - .01*np.sin(a)**2) - .1*np.cos(a))
    s.step(1.2, 1.2, (4., 5.1, math.pi/2), shifted)
    np.testing.assert_allclose(s.pilot.pose, [.1, 0., 0.], atol=1e-8)
    origin, values = occupancy(s.pilot.grid)
    i, j = np.round((np.array([1., 0.])-origin)/.05-.5).astype(int)
    assert values[j, i] == 100
    s.marks["objects"] = np.empty((0, 2))
    s.step(1.3, 1.3, (4., 5.1, math.pi/2), shifted)
    assert not s.pilot.grid.low.any()


def test_adjacent_stationary_scans_distinguish_an_odom_jump_from_travel():
    s, scan = setup()
    assert s.scan_supports_prior(1.1, (.1, 0., 0.), scan)
    assert not s.scan_supports_prior(1.1, (.01, 0., 0.), scan)
    assert not s.scan_supports_prior(2., (.1, 0., 0.), scan)
    assert not s.scan_supports_prior(1.1, (.1, 0., 0.), Scan(scan.angles[:15], scan.ranges[:15]))
    s.step(1.1, 1.1, (.1, 0., 0.), scan)
    np.testing.assert_allclose(s.pilot.pose, [0., 0., 0.], atol=1e-8)
    s.step(1.2, 1.2, (.11, 0., 0.), scan)
    assert s.pilot.pose[0] == pytest.approx(.01)


def test_scan_reference_recovers_heading_in_a_corridor():
    from rover_autonomy.one.mapping import Grid, rotate
    grid = Grid()
    x = np.linspace(-4., 4., 720)
    walls = np.vstack([np.column_stack((x, np.full_like(x, side))) for side in [-1., 1.]])
    grid.correct(np.zeros(3), walls)
    observed = rotate(walls - [.1, .02], -.09)
    corrected = grid.correct(np.array([.1, .03, .12]), observed)
    assert corrected[0] == pytest.approx(.1, abs=.002)
    assert corrected[1] == pytest.approx(.02, abs=.004)
    assert corrected[2] == pytest.approx(.09, abs=.002)


def test_explore_pause_resume_cancel():
    s, scan = setup()
    assert s.command({"action":"explore"}, True)
    s.step(1.1, 1.1, (0., 0., 0.), scan)
    assert s.command({"action":"pause"}, False)
    assert s.status(1.2, True, False)["state"] == "PAUSED"
    assert s.command({"action":"resume"}, True)
    assert s.pilot.mode == "explore"
    assert s.command({"action":"cancel"}, False)
    assert not s.command({"action":"resume"}, True)
    assert not s.command({"action":"goto","x":1e80,"y":0}, True)
    assert s.step(1.3, 1.3, (0., 0., 0.), scan) == Twist()


def test_repeated_stationary_scans_do_not_integrate_match_bias(monkeypatch):
    s, scan = setup()
    def biased(pose, hits):
        return pose + np.array([-.01, 0., 0.])
    monkeypatch.setattr(s.pilot.grid, "correct", biased)
    for t in range(2, 42):
        s.step(t, t, (.0002, 0., 0.), scan)
    assert s.pilot.pose[0] == pytest.approx(.0002)
    s.step(42., 42., (.04, 0., 0.), scan)
    assert s.pilot.pose[0] == pytest.approx(.03)


def test_straight_depth_corridor_does_not_relax_drop_exclusion():
    from rover_autonomy.one.route import plan
    s, _ = setup()
    grid = s.pilot.grid
    grid.evidence.fill(0)
    x, y = cell((0., 0.))
    grid.evidence[x-10:x+51, y-7:y+8] = -6
    grid.low[x-10:x+51, [y-7, y+7]] = True
    pose = np.zeros(3)
    route, frontier = plan(grid, pose, (2., 0.), [])
    assert not frontier and len(route) and np.max(abs(route[:, 1])) < .05
    grid.drops[:] = grid.low
    route, _ = plan(grid, pose, (2., 0.), [])
    assert not len(route)


def test_long_hallway_and_local_depth_window():
    s, scan = setup()
    for i in range(1, 31):
        s.step(i+1., i+1., (i, 0., 0.), scan)
    assert s.detail != "outside session map"
    assert s.stamp == 31.
    grid = s.pilot.grid
    for xy in ([30., 0.], [-31.9, .1], [0., 31.9]):
        grid.low.fill(False)
        grid.low[tuple(cell(xy))] = True
        grid.low[tuple(cell([0., 0.]))] = True
        np.testing.assert_allclose(grid.nearby_low(xy), [[0., 0.]], atol=1e-8)


def test_explore_enters_visible_room_without_routing_through_wall():
    from rover_autonomy.one.route import plan
    s, _ = setup()
    grid = s.pilot.grid
    grid.evidence.fill(0)
    x, y = cell((0., 0.))
    grid.bounds[:] = [[x-25, y-30], [x+85, y+30]]
    grid.evidence[x-25:x+86, y-30:y+31] = -6
    grid.evidence[x+20, y-30:y+31] = 12
    pose = np.zeros(3)
    visits = [pose[:2]]
    route, _ = plan(grid, pose, None, visits=visits)
    assert not len(route) or route[-1, 0] < 1.
    grid.evidence[x+20, y-7:y+8] = -6
    route, exploring = plan(grid, pose, None, visits=visits)
    assert exploring and route[-1, 0] > 1.8
    assert abs(route[np.argmin(abs(route[:, 0]-1.)), 1]) < .1
    grid.drops[x+20, y-7:y+8] = True
    route, _ = plan(grid, pose, None, visits=visits)
    assert not len(route) or route[-1, 0] < 1.


def test_explore_unvisited_right_branch_inside_fully_observed_room():
    from rover_autonomy.one.route import plan
    s, _ = setup()
    grid = s.pilot.grid
    x, y = cell((0., 0.))
    grid.evidence.fill(0)
    grid.bounds[:] = [[x-12, y-46], [x+12, y+12]]
    grid.evidence[x-12:x+13, y-46:y+13] = 12
    grid.evidence[x-11:x+12, y-45:y+12] = -6
    pose = np.zeros(3)
    visits = [pose[:2]]
    route, exploring = plan(grid, pose, None, visits=visits)
    assert exploring and route[-1, 1] <= -.65
    grid.low[x-12:x+13, y-11] = True
    assert not len(plan(grid, pose, None, visits=visits)[0])
    grid.low.fill(False)
    visits.extend([[0., -.8], [0., -1.6]])
    assert not len(plan(grid, pose, None, visits=visits)[0])


@pytest.mark.parametrize("side", [-1., 1.])
def test_depth_crossing_uses_recent_coherent_motion_only(side):
    from rover_autonomy.one.motion import Motion, crossing_risk
    motion = Motion()
    leg = np.array([[-.025, 0], [.025, 0], [0, .05]])
    for i in range(3):
        motion.update(.1*i, np.vstack((leg + [.7, side*(.9-.1*i)], leg + [1.5, 0.])))
    tracks = tuple(motion.local(.2, (0., 0., 0.)))
    assert len(tracks) == 1
    assert crossing_risk(Twist(.17, 0., 0.), tracks)
    assert not crossing_risk(Twist(-.17, 0., 0.), tracks)
    motion.update(.1, leg)
    assert motion.stamp == .2
    assert not tuple(motion.local(.5, (0., 0., 0.)))
    motion.update(.6, leg)
    assert not motion.tracks


@pytest.mark.parametrize("side", [-1, 0, 1])
def test_crossing_with_decimated_depth_and_expired_observations(side):
    from rover_autonomy.one.motion import Motion, crossing_risk
    leg = np.array([[.71, -.025], [.71, .025], [.74, 0.]])
    for dt in (.22, .26):
        motion = Motion()
        for i in range(3):
            motion.update(i*dt, leg + [0., side*(.46-.5*i*dt)])
        tracks = tuple(motion.local(2*dt, (0., 0., 0.)))
        expected = side != 0 and dt == .22
        assert bool(tracks) == expected
        assert bool(crossing_risk(Twist(.175), tracks)) == expected
        assert not tuple(motion.local(2*dt+.26, (0., 0., 0.)))


def test_explore_looks_across_pinch_but_only_enters_after_it_opens():
    from rover_autonomy.one.route import plan, Viewpoint
    s, _ = setup()
    grid = s.pilot.grid
    x, y = cell((0., 0.))
    grid.bounds[:] = [[x-14, y-14], [x+54, y+14]]
    grid.evidence.fill(0)
    grid.evidence[x-14:x+55, y-14:y+15] = 12
    grid.evidence[x-13:x+54, y-13:y+14] = -6
    grid.low[x+20, y-14:y+15] = True
    grid.low[x+20, y-4:y+5] = False
    pose = np.zeros(3)
    visits = [pose[:2]]
    view = Viewpoint()
    route, _ = plan(grid, pose, None, visits=visits, view=view)
    assert .4 < route[-1, 0] < 1. < view.aim[0]
    assert view.turn(pose, 0.) is None
    at = np.r_[route[-1], .8]
    assert view.turn(at, 1.) < 0.
    at[2] = 0.
    assert view.turn(at, 2.) == 0.
    assert view.turn(at, 2.7) == 0.
    assert view.position is None
    route, _ = plan(grid, pose, None, visits=visits, view=view)
    assert view.aim is None and (not len(route) or np.max(route[:, 0]) < 1.)
    grid.low[x+20, y-4:y+5] = True
    view = Viewpoint()
    plan(grid, pose, None, visits=visits, view=view)
    assert view.aim is None
    grid.low[x+20, y-7:y+8] = False
    route, _ = plan(grid, pose, None, visits=visits, view=view)
    assert route[-1, 0] > 1. and view.aim is None


def test_explore_keeps_valid_target_but_rechecks_new_wall():
    from rover_autonomy.one.route import plan, Viewpoint
    s, _ = setup()
    g = s.pilot.grid
    g.evidence.fill(0)
    x, y = cell((0., 0.))
    g.bounds[:] = [[x-40, y-24], [x+40, y+24]]
    g.evidence[x-40:x+41, y-24:y+25] = -6
    goal = np.array([1., 0.])
    pose = np.zeros(3)
    options = dict(previous=goal, visits=[pose[:2]], view=Viewpoint())
    route, _ = plan(g, pose, None, **options)
    np.testing.assert_allclose(route[-1], goal)
    g.low[x+10, y-24:y+25] = True
    route, _ = plan(g, pose, None, **options)
    assert not len(route) or route[:, 0].max() < .5


def test_home_last_centimetres_do_not_chase_heading_around_goal():
    s, _ = setup()
    p = s.pilot
    p.command("home")
    p.pose = np.array([.01, .12, 0.])
    p.route = np.array([[0., .1], [0., 0.]])
    v = p.follow(p.pose[:2])
    assert v.x == v.w == 0. and v.y < 0.


def test_predictive_cost_bends_route_behind_crossing_and_expires():
    from rover_autonomy.one.route import plan
    from rover_autonomy.one.motion import approach_scale
    s, _ = setup()
    g = s.pilot.grid
    x, y = cell((0., 0.))
    g.bounds[:] = [[x-35, y-45], [x+105, y+45]]
    g.evidence.fill(-6)
    pose = np.zeros(3)
    for side in [-1, 1]:
        walker = [(np.array([1.4, -.25*side]), np.array([0., .65*side]))]
        path, _ = plan(g, pose, (3., 0.), people=walker)
        assert path[np.argmin(abs(path[:, 0]-1.4)), 1]*side < -.4
    path, _ = plan(g, pose, (3., 0.))
    assert np.max(abs(path[:, 1])) < .05
    v = Twist(.17)
    assert 0. < approach_scale(v, [(np.array([1.4, 0.]), np.array([-.4, 0.]))]) < 1.
    assert approach_scale(v, [(np.array([1.4, 0.]), np.array([.4, 0.]))]) == 1.


def test_blocked_home_can_stage_but_cannot_claim_arrival():
    from rover_autonomy.one.route import plan, Viewpoint
    s, _ = setup()
    g = s.pilot.grid
    x, y = cell((0., 0.))
    g.bounds[:] = [[x-35, y-35], [x+45, y+35]]
    g.evidence.fill(-6)
    g.low[x-2:x+3, y-2:y+3] = True
    path, frontier = plan(g, np.array([1.5, 0., 0.]), (0., 0.), returning=True)
    assert frontier and .38 < np.linalg.norm(path[-1]) < .65
    view = Viewpoint()
    view.position, view.aim = np.zeros(2), np.array([-1., 0.])
    assert view.turn(np.zeros(3), 1., turn_room=False) == 0.
    assert view.position is None


def test_rear_target_requires_yaw_and_new_camera_observations():
    from rover_autonomy.one.front import FrontView
    s, _ = setup()
    pilot = s.pilot
    front = pilot.front = FrontView(.27)
    pilot.command("explore")
    pilot.route = np.array([[0., 0.], [-.9, 0.]])
    pilot.pose = np.zeros(3)
    turn = pilot.follow(np.zeros(2))
    assert not turn.x and not turn.y and turn.w
    assert front.filter(turn, 1., 0., [[.32, .12]], [])[0] == Twist()
    assert front.filter(turn, 1., 0., [[.65, .12]], [])[0] == turn
    for t in [1.1, 1.2, 1.3]:
        front.observe(t, np.zeros((6, 3)), -.3, .1)
    pilot.pose[2] = math.pi
    v = pilot.follow(np.zeros(2))
    assert v.x > 0.
    assert front.filter(v, 3., math.pi, [], [])[0] == Twist()
    for t in [3.1, 3.2, 3.3]:
        front.observe(t, np.zeros((6, 3)), -.3, .1)
    assert front.filter(v, 3.32, math.pi, [], [])[0] == v
    assert front.filter(Twist(-.1), 3.32, math.pi, [], [])[0] == Twist()
    assert front.filter(Twist(y=.1), 3.32, math.pi, [], [])[0] == Twist()
    assert front.filter(v, 3.7, math.pi, [], [])[0] == Twist()
    front.observe(3.8, np.full((6, 3), 100), -.3, .1)
    assert not front.frames


@pytest.mark.parametrize("side", [-1, 1])
def test_entry_turns_away_from_caster_then_waits_for_new_floor(side):
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    f = s.pilot.front = FrontView(.27)
    assert s.command({"action":"explore"}, True)
    a = np.zeros((6, 3))
    a[0 if side == 1 else -1, 0] = 100
    for i in range(1, 4):
        t = 1.+.1*i
        f.observe(t-.01, a, -.3, .1)
        v = s.step(t, t, (0., 0., 0.), scan)
        assert v.x == v.y == 0
    assert side*v.w > 0
    assert abs(s.pilot.initial_view) > .19
    pose = (0., 0., s.pilot.initial_view)
    assert s.step(1.4, 1.4, pose, scan) == Twist()
    for i in range(5, 14):
        t = 1.+.1*i
        f.observe(t-.01, np.zeros_like(a), -.3, .1)
        v = s.step(t, t, pose, scan)
        if i < 9:
            assert v == Twist()
    assert v.x > 0 and not v.y
    assert s.pilot.route[-1][0] > .45


def cruising_with_side_mark(side):
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.command("explore")
    for t in (1.1, 1.2, 1.3, 1.4):
        p.front.observe(t-.01, np.zeros((6, 3)), -.3, .1)
        v = p.tick(t, np.zeros(3), scan, correct=False)
    assert v.x > 0 and p.frontier and len(p.visits)
    patch = np.zeros((6, 3))
    patch[0 if side == 1 else -1, [0, 2]] = 100
    for t in (1.5, 1.6):
        p.front.observe(t-.01, patch, -.3, .1)
        assert p.tick(t, np.zeros(3), scan, correct=False) == Twist()
    p.front.observe(1.69, patch, -.3, .1)
    return p, scan, patch


@pytest.mark.parametrize("side", [-1, 1])
def test_explore_rechecks_one_sided_floor_during_pursuit(side):
    p, scan, patch = cruising_with_side_mark(side)
    v = p.tick(1.7, np.zeros(3), scan, correct=False)
    assert v.w*side > 0 and not v.x and not v.y
    heading = p.floor_view[0]
    assert not p.front.sides
    assert p.tick(1.8, (0., 0., heading/2), scan, correct=False).w*side > 0
    pose = (0., 0., heading)
    assert p.tick(1.9, pose, scan, correct=False) == Twist()
    assert p.reason == "resampling side floor"
    for t in (2., 2.1, 2.2):
        p.front.observe(t-.01, np.zeros_like(patch), -.3, .1)
        v = p.tick(t, pose, scan, correct=False)
        if t < 2.2:
            assert v == Twist()
    assert v.x > 0 and not v.y and p.floor_view is None
    for t in (2.3, 2.4, 2.5):
        p.front.observe(t-.01, patch[::-1], -.3, .1)
        assert p.tick(t, pose, scan, correct=False) == Twist()
    assert p.floor_view is None
    p.command("idle")
    assert p.floor_origin is None


@pytest.mark.parametrize("when", ["before", "during", "moving", "late"])
def test_side_glance_keeps_live_obstacles_and_delivery_guards(when):
    p, scan, _ = cruising_with_side_mark(-1)
    if when == "during":
        assert p.tick(1.7, np.zeros(3), scan, correct=False).w < 0
    if when == "moving":
        p.depth_motion = [(np.array([.9, 0.]), np.array([-.5, 0.]))]
    elif when == "late":
        p.delivery_ready = False
    else:
        p.front.track_pivot(1.69, p.pose, np.array([[-.297, -.175]]))
    v = p.tick(1.8 if when == "during" else 1.7, np.zeros(3), scan, correct=False)
    assert v == Twist() and p.floor_view is None


def test_entry_checks_nearby_tracks_and_retained_marks():
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.command("explore")
    p.depth_motion = [(np.array([1.2, 0.]), np.array([-.6, 0.]))]
    assert p.tick(1.1, np.zeros(3), scan) == Twist()
    assert p.reason == "yield at entry"
    assert p.tick(6.2, np.zeros(3), scan) == Twist()
    assert p.mode == "failed"
    p.command("explore")
    p.depth_motion = [(np.array([2., 1.]), np.array([.2, 0.]))]
    grid = np.zeros((6, 3))
    grid[-1, 0] = 100
    for t in (7., 7.1, 7.2):
        p.front.observe(t-.01, grid, -.3, .1)
        v = p.tick(t, np.zeros(3), scan)
    assert v.w < 0 and not v.x and not v.y
    p.grid.low[tuple(cell((.45, 0.)))] = True
    assert p.guard(v, np.empty((0, 2)), [], 7.3, ()) == Twist()
    assert p.reason == "turn blocked"


def test_short_entry_needs_observed_turn_room_and_side_exit():
    from rover_autonomy.one.mapping import Grid
    from rover_autonomy.one.route import plan
    g = Grid()
    pose = np.zeros(3)
    x, y = cell(pose[:2])
    g.bounds[:] = [[x-30, y-42], [x+30, y+42]]
    g.evidence[x-30:x+31, y-42:y+43] = -6
    g.low[x+18, y-42:y+43] = True
    g.low[x-7, y-5] = True

    def path(entry):
        return plan(g, pose, None, visits=[pose[:2]], entry=entry)[0]

    np.testing.assert_allclose(path(True)[-1], [.4, 0.])
    assert abs(path(False)[-1, 1]) > .65
    g.drops[x+8, y] = True
    np.testing.assert_allclose(path(True), path(False))
    g.drops[x+8, y] = False
    g.evidence[x+8, y+8] = 0
    np.testing.assert_allclose(path(True), path(False))
    g.evidence[x+8, y+8] = -6
    g.low[x+3:x+19, [y-11, y+11]] = True
    np.testing.assert_allclose(path(True), path(False))


def test_early_crawl_requires_two_distinct_complete_views():
    from rover_autonomy.one.front import FrontView
    from rover_autonomy.floor_support import UNKNOWN_SPEED
    f = FrontView(.27)
    full = np.zeros((6, 3))
    f.observe(1., full, -.3, .1)
    f.observe(1., full, -.3, .1)
    assert not f.clear(1.01)
    f.observe(1.1, full, -.3, .1)
    assert not f.clear(1.) and not f.clear(1.41)
    assert f.floor_limit(1.11) == UNKNOWN_SPEED/2
    f.observe(1.2, full, -.3, .1)
    assert np.isinf(f.floor_limit(1.21))
    f.reset()
    missing = full.copy()
    missing[:2, 1] = -1
    f.observe(2., missing, -.3, .1)
    f.observe(2.1, full, -.3, .1)
    assert not f.clear(2.11)
    f.observe(2.8, full, -.3, .1)
    assert not f.clear(2.81)


def test_sparse_crawl_matches_only_adjacent_rows_in_same_track_and_range():
    from rover_autonomy.one.front import FrontView
    from rover_autonomy.floor_support import UNKNOWN_SPEED
    for shift in (1, 2):
        f = FrontView(.27)
        a = np.full((12, 3), -1)
        b = a.copy()
        a[[0, 4, 8], [0, 1, 2]] = 0
        b[[shift, 4+shift, 8+shift], [0, 1, 2]] = 0
        for i, grid in enumerate((np.full_like(a, -1), a, b)):
            f.observe(1.+i*.1, grid, -.276, .046)
        assert f.floor_limit(1.21) == (UNKNOWN_SPEED/2 if shift == 1 else 0.)
        b[:, 2] = -1
        f.observe(1.3, b, -.276, .046)
        assert not f.clear(1.31)


@pytest.mark.parametrize("side", [-1, 1])
def test_glance_away_from_stably_unseen_outer_third(side):
    from rover_autonomy.one.front import FrontView
    f = FrontView(.27)
    grid = np.zeros((6, 3))
    grid[:2] = -1
    if side == -1:
        grid = grid[::-1]
    f.observe(1., grid, -.3, .1)
    f.observe(1.1, grid, -.3, .1)
    assert not f.glance(1.11)
    f.observe(1.2, grid, -.3, .1)
    assert f.glance(1.21) == side and not f.clear(1.21)
    assert not f.glance(1.51)
    for patch in (grid[::-1], np.zeros_like(grid), np.full_like(grid, -1)):
        f.observe(f.last_seen+.1, patch, -.3, .1)
        assert not f.glance(f.last_seen)
    grid[2:4] = -1
    for t in (2., 2.1, 2.2):
        f.observe(t, grid, -.3, .1)
    assert not f.glance(2.21)


def test_sparse_floor_limits_speed_and_preserves_curvature():
    from rover_autonomy.one.front import FrontView
    from rover_autonomy.floor_support import UNKNOWN_SPEED
    f = FrontView(.27)
    f.filter(Twist(), 1., 0., [])
    grid = np.full((6, 3), -1)
    grid[1, 2] = grid[3, 0] = grid[4:, :2] = 0
    for t in (1.1, 1.2, 1.3):
        f.observe(t, grid, -.3, .1)
    forward = Twist(.16, 0., .08)
    v, hold = f.filter(forward, 1.31, 0., [[-.334, -.208]])
    assert not hold and v.x == UNKNOWN_SPEED/2 and v.w == pytest.approx(v.x/2)
    assert f.filter(Twist(w=-.2), 1.32, 0., [[-.334, -.208]])[0] == Twist()
    grid[1, 2] = -1
    f.observe(1.4, grid, -.3, .1)
    assert not f.clear(1.41)
    assert f.filter(forward, 1.42, 0., [])[0] == Twist()


@pytest.mark.parametrize("mark", [50, 100])
def test_floor_hazard_and_out_of_order_frames(mark):
    from rover_autonomy.one.front import FrontView
    f = FrontView(.27)
    grid = np.zeros((6, 3))
    for k in range(12):
        t = 1. + .1*k
        f.observe(t-.01, grid, -.3, .1)
        v, _ = f.filter(Twist(.1), t, k*.012, [])
        if k >= 3:
            assert v.x == .1
    blocked = grid.copy()
    blocked[0, 0] = mark
    f.observe(2.2, blocked, -.3, .1)
    for t in (2.12, 2.15, 2.18, 2.3, 2.4):
        f.observe(t, grid, -.3, .1)
    assert not f.clear(2.41)
    f.observe(2.5, grid, -.3, .1)
    assert f.clear(2.51)
    assert f.filter(Twist(.1), 2.52, .5, [])[0] == Twist()


@pytest.mark.parametrize("side", [-1, 1])
def test_blocked_pivot_requires_measured_way_to_turning_room(side):
    from rover_autonomy.one.front import FrontView
    s, _ = setup()
    p = s.pilot
    f = p.front = FrontView(.27)
    hit = np.array([[0., side*.4]])
    def move():
        return f.turn_approach(p.grid, p.pose, hit, (), 1.31, .15)
    assert move() is None
    for t in (1.1, 1.2, 1.3):
        f.observe(t, np.zeros((6, 3)), -.3, .1)
    p.grid.evidence.fill(0)
    assert move() is None
    p.grid.evidence.fill(-1)
    drop = tuple(cell((.45, 0.)))
    p.grid.drops[drop] = True
    assert move() is None
    p.grid.drops[drop] = False
    p.grid.low[drop] = True
    assert move() is None
    p.grid.low[drop] = False
    assert move() == Twist(.10)
    p.pose[0] = .61
    assert move() is None
    p.pose[0] = 1.
    assert move() == Twist(.10)


def test_intermittent_rear_hit_does_not_alternate_turn_and_stop():
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    f = p.front = FrontView(.27)
    p.command("explore")
    p.next_plan = 10.
    p.visits.append(np.zeros(2))
    p.frontier = True
    # The requested clockwise turn swings the right rear corner into the hit.
    p.route = np.array([[0., 0.], [0., -.5], [0., -1.]])
    p.grid.evidence.fill(-1)
    # Simulate a camera which already sees the straight escape strip.
    f.filter(Twist(), 1., 0., [])
    for t in (1.02, 1.05):
        f.observe(t, np.zeros((6, 3)), -.3, .1)
    for i in range(10):
        t = 1.1+i*.1
        scan.ranges[65] = .398 if i%2 == 0 else 4.
        f.observe(t-.01, np.zeros((6, 3)), -.3, .1)
        v = p.tick(t, np.zeros(3), scan, mounted=True, correct=False)
        assert not v.w and not v.y
    assert v.x > 0.
    f.track_pivot(t+.4, p.pose, np.empty((0, 2)))
    assert f.turn_clear()


def test_blocked_right_pivot_selects_connected_left_aisle():
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.command("explore")
    p.visits.append(np.zeros(2))
    p.next_plan = 10.
    p.route = np.array([[0., 0.], [0., -.5], [0., -1.]])
    p.frontier = True
    p.grid.evidence.fill(-1)
    scan.ranges[65] = .398
    v = p.tick(1.1, np.zeros(3), scan, mounted=True, correct=False)
    assert v.w > 0 and not v.x and not v.y and p.route[-1, 1] > 0
    assert p.mode == "explore"
    old = p.route.copy()
    scan.ranges[65] = 4.
    v = p.tick(1.2, np.zeros(3), scan, mounted=True, correct=False)
    assert v.w > 0
    np.testing.assert_array_equal(p.route, old)


@pytest.mark.parametrize("persistent", [False, True])
def test_recheck_abrupt_pivot_on_next_map(monkeypatch, persistent):
    from rover_autonomy.one.front import FrontView
    from rover_autonomy.one import pilot
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.command("explore")
    p.visits.append(np.zeros(2))
    forward = np.array([[0., 0.], [.55, .05]])
    pivot = np.array([[0., 0.], [0., .5], [1.2, .25]])
    p.route, p.frontier = forward, True
    calls = []

    def choose(*args):
        np.testing.assert_allclose(args[4], forward[-1])
        calls.append(True)
        return (pivot if persistent or len(calls) == 1 else forward), True

    monkeypatch.setattr(pilot, "plan", choose)
    for t in (1.1, 1.2):
        assert p.tick(t, np.zeros(3), scan, correct=False) == Twist()
        assert not len(p.route) and len(calls) == 1
    p.tick(1.31, np.zeros(3), scan, correct=False)
    np.testing.assert_allclose(p.route, pivot if persistent else forward)
    assert p.recheck_target is None and len(calls) == 2

@pytest.mark.parametrize("side", [-1, 1])
def test_only_pivot_sweeping_into_corner_is_blocked(side):
    from rover_autonomy.one.front import FrontView
    f = FrontView(.27)
    p = [[-.337, .207*side]]
    toward, away = Twist(w=.38*side), Twist(w=-.38*side)
    assert f.filter(toward, 1., 0., p)[0] == Twist()
    assert f.blocker[0] == "lidar"
    np.testing.assert_allclose(f.blocker[1], p[0])
    assert f.filter(away, 1., 0., p)[0] == away
    for v in (toward, away):
        assert f.filter(v, 1., 0., [[-.266, .215*side]])[0] == Twist()
        assert f.filter(v, 1., 0., [], p)[0] == Twist()


def test_no_glance_on_stale_central_or_two_sided_hazards():
    from rover_autonomy.one.front import FrontView
    for rows in ([0, 5], [2], [3]):
        f = FrontView(.27)
        a = np.zeros((6, 3))
        a[rows, 0] = 100
        for t in (1., 1.1, 1.2):
            f.observe(t, a, -.3, .1)
        assert not f.clear(1.2) and not f.glance(1.2)
    a = np.zeros((6, 3))
    a[-1, 0] = 100
    for t in (2., 2.1, 2.2):
        f.observe(t, a, -.3, .1)
    assert f.glance(2.2) == -1 and not f.glance(2.6)


@pytest.mark.parametrize("side", [-1, 1])
def test_escape_view_follows_requested_side_and_rejects_drops(side):
    from rover_autonomy.one.mapping import Grid, rotate
    from rover_autonomy.one.route import LOOKAHEAD, plan
    g = Grid()
    pose = np.array([0., 0., math.pi/2])
    start = cell(pose[:2])
    g.bounds[:] = [start-32, start+32]
    g.evidence[g.crop()] = -6
    path, frontier = plan(g, pose, None, escape_side=side)
    assert frontier and len(path)
    local = rotate(path, -pose[2])
    x, y = local[np.flatnonzero(np.linalg.norm(local, axis=1) >= LOOKAHEAD)[0]]
    assert x >= 0 and side*y > 0 and side*local[-1, 1] > 0
    g.drops[start[0]-side*9, :] = True
    assert not len(plan(g, pose, None, escape_side=side)[0])

def test_duplicate_explore_preserves_mission_and_pending_deadline():
    s, scan = setup()
    msg = {"action": "explore"}
    assert s.request(msg, True, 2.)
    assert s.pending_until == 4.
    assert s.request(msg, True, 3.)
    assert s.pending_until == 4.
    s.step(3.1, 3.1, (0., 0., 0.), scan)
    before = s.pilot.route.copy()
    assert len(before) and s.pilot.visits
    assert s.request(msg, True, 3.2)
    np.testing.assert_equal(s.pilot.route, before)
    assert s.pilot.visits and s.pending_until is None
    assert s.request({"action": "cancel"}, False, 3.3)
    assert s.pilot.mode == "idle"


def test_command_in_sensor_gap_requires_fresh_pair_before_expiry():
    s, scan = setup()
    go = {"action": "goto", "x": 1., "y": 0.}
    assert not s.request(go, False, 2.5)
    assert s.request(go, True, 2.5)
    assert s.pending_until and not s.fresh(2.5)
    assert s.step(2.7, 1.5, (0., 0., 0.), scan) == Twist()
    assert s.step(3.5, 3.4, (0., 0., 0.), scan).x > 0.
    assert s.pending_until is None
    assert s.request(go, True, 5.)
    assert s.step(7., 7., (0., 0., 0.), scan) == Twist()
    assert s.pilot.mode == "failed" and s.failed == 1
    assert s.request(go, True, 9.)
    assert s.request({"action": "cancel"}, False, 9.1)
    assert s.step(9.5, 9.4, (0., 0., 0.), scan) == Twist()
    assert s.pending_until is None and s.pilot.mode == "idle"


def test_exploration_aligns_before_cutting_a_corner():
    s, _ = setup()
    p = s.pilot
    p.command("explore")
    p.route = np.array([[0., 0.], [.5, .3]])
    v = p.follow(np.zeros(2))
    assert v.x == v.y == 0. and v.w > 0.
    p.last = v
    p.pose[2] = .50
    v = p.follow(np.zeros(2))
    assert v.x > 0. and abs(v.w) < .05


def test_return_decision_tracks_cause(monkeypatch):
    from rover_autonomy.one import pilot
    s, scan = setup()
    assert s.command({"action":"home"}, True)
    assert s.pilot.return_reason == "operator request"
    assert s.command({"action":"explore"}, True)
    assert s.pilot.return_reason is None
    monkeypatch.setattr(pilot, "plan", lambda *args: (np.empty((0, 2)), False))
    for t in (2., 3.1):
        s.step(t, t, (0., 0., 0.), scan)
    assert s.pilot.mode == "explore"
    for t in (4.2, 5.3, 6.4, 7.5):
        assert s.step(t, t, (0., 0., 0.), scan) == Twist()
    assert s.pilot.mode == "home"
    assert s.pilot.return_reason == "no reachable frontier"
    s.step(7.6, 7.6, (0., 0., 0.), scan)
    assert s.detail == "home reached"


def test_short_goals_and_visible_or_tight_approaches_need_no_look():
    from rover_autonomy.one.crossing import Look, look_angle
    angles = np.linspace(-np.pi, np.pi, 1800, endpoint=False)
    clear = np.column_stack((np.cos(angles), np.sin(angles))) * 3.
    assert not look_angle(clear)
    hidden = (abs(angles) > .76) & (abs(angles) < 1.32)
    turn = look_angle(clear[~hidden])
    assert .35 < turn <= .60
    assert not look_angle(clear[~hidden] / 3)
    look = Look(0., turn, 0.)
    assert look.command(0., .1).w > 0.
    look.command(turn, 1.)
    assert look.command(turn, 1.1).w < 0.
    assert look.command(0., 2.) is None
    assert Look(0., turn, 0.).command(0., 6.) is None
    s, _ = setup()
    assert s.command({"action": "goto", "x": 2., "y": 0.}, True)
    s.step(2., 2., (1.1, 0., 0.), Scan(angles[~hidden], np.full((~hidden).sum(), 3.)))
    assert s.pilot.look is None


@pytest.mark.parametrize("side", [-1, 1])
def test_crossing_follows_measured_return_and_requires_a_clear_exit(side):
    from rover_autonomy.one.crossing import Look
    from rover_autonomy.one.mapping import Grid, Track
    grid, pose = Grid(), np.zeros(3)
    grid.evidence.fill(-6)
    look = Look(0., .4, 0.)
    goal = (4., 0.)
    person = Track(np.array([.96, -1.45*side]), np.array([0., .4*side]), 1., 6)
    look.observe(pose, [person], 1.)
    assert look.passage(pose, grid, 5., .17) is None
    crossing = look.passage(pose, grid, 2., .17)
    assert crossing.command(pose, goal, [], 2., Twist(), grid=grid).y*side > 0
    pose[1] = 1.8*side
    person.xy[1], person.stamp = 1.2*side, 13.
    crossing.command(pose, goal, [person], 13., Twist(), grid=grid)
    assert not crossing.released
    person.velocity[1] *= -1
    grid.low[tuple(cell([.7, pose[1]]))] = True
    crossing.command(pose, goal, [person], 13., Twist(), grid=grid)
    assert not crossing.released
    grid.low.fill(False)
    crossing.command(pose, goal, [person], 13., Twist(), False, grid)
    assert not crossing.released
    assert crossing.command(pose, goal, [person], 13., Twist(), True, grid).x > 0
    assert crossing.released


def test_late_crossing_only_backs_onto_observed_free_space():
    from rover_autonomy.one.crossing import Crossing
    from rover_autonomy.one.mapping import Grid, Track
    grid, pose, goal = Grid(), np.zeros(3), (3., 0.)
    person = Track(np.array([.54, -1.4]), np.array([0., .4]), 1., 6)
    assert Crossing.propose(grid, pose, goal, [person], 1., .17) is None
    grid.evidence.fill(-6)
    c = Crossing.propose(grid, pose, goal, [person], 1., .17)
    assert c.command(pose, goal, [person], 1., Twist(), grid=grid).x < 0.
    grid.drops[tuple(cell([-.65, 0.]))] = True
    assert c.command(pose, goal, [person], 1., Twist(), grid=grid) == Twist()


@pytest.mark.parametrize("side", [-1, 1])
def test_shadow_emergence_requires_verified_retreat(side):
    from rover_autonomy.one.crossing import Crossing
    from rover_autonomy.one.mapping import Grid, Track
    grid, pose, goal = Grid(), np.zeros(3), (3., 0.)
    grid.evidence.fill(-6)
    track = Track(np.array([.22, 1.1*side]), np.array([0., -.18*side]), 1., 4)
    assert Crossing.propose(grid, pose, goal, [track], 1.1, .17) is None
    c = Crossing.propose(grid, pose, goal, [track], 1., .17)
    assert c.command(pose, goal, [track], 1., Twist(), grid=grid).x < 0.
    grid.low[tuple(cell([-.8, 0.]))] = True
    assert c.command(pose, goal, [track], 1., Twist(), grid=grid) == Twist()
    assert not c.released


def test_near_crossing_requires_measured_motion_and_receding_release():
    from rover_autonomy.one.crossing import Crossing
    from rover_autonomy.one.mapping import Track
    pose, goal = np.zeros(3), (3., 0., 0.)
    person = Track(np.array([1., -.4]), np.array([0., .4]), 1., 6)
    assert not Crossing.near_pass(pose, goal, [person], 1.1, .17)
    crossing = Crossing.near_pass(pose, goal, [person], 1., .17)
    assert crossing is not None and crossing.aligned
    assert crossing.command(pose, goal, [person], 1., Twist()) == Twist()
    person.xy[1], person.stamp = .17, 2.5
    assert crossing.command(pose, goal, [person], 2.5, Twist(), False) == Twist()
    assert crossing.command(pose, goal, [person], 2.5, Twist()).x > 0.


@pytest.mark.parametrize("side", [-1, 1])
def test_crossing_uses_only_recent_observed_extent(side):
    from rover_autonomy.one.crossing import Look
    from rover_autonomy.one.mapping import Track
    s, _ = setup()
    look = Look(0., .4, 0.)
    history = ((.3, np.array([1.65, -2.5*side])),
               (.5, np.array([1., -1.7*side])), (.8, np.array([1., -1.58*side])))
    person = Track(np.array([1., -1.5*side]), np.array([0., .4*side]), 1., 6,
                   history=history)
    s.pilot.grid.evidence.fill(-6)
    look.observe(np.zeros(3), [person], 1.)
    crossing = look.passage(np.zeros(3), s.pilot.grid, 2., .17)
    assert crossing.observed_end == pytest.approx(-1.7*side)


@pytest.mark.parametrize("elapsed,yaw", [(46., 0.), (2., .22)])
def test_lost_crossing_does_not_resume_through_traffic(elapsed, yaw):
    from rover_autonomy.one.crossing import Crossing
    s, _ = setup()
    p = s.pilot
    p.command("goto", (4., 0.))
    p.pose[2] = yaw
    p.crossing = Crossing(np.zeros(3), .97, 2.4, 1., p.max_speed, observed_end=-1.35)
    assert p.guard(Twist(.16), np.empty((0, 2)), [], 1.+elapsed, ()) == Twist()
    assert p.mode == "failed"
    assert "crossing" in p.reason


def test_completed_crossing_can_rejoin_beyond_the_lane():
    from rover_autonomy.one.crossing import Crossing
    c = Crossing(np.zeros(3), 1., 2., 0., .17, released=True, released_at=1.)
    assert c.command(np.array([2.2, 0., 0.]), (3., 0.), [], 34., Twist()) is None
    assert not c.aborted
    assert c.command(np.array([1.7, 0., 0.]), (3., 0.), [], 34., Twist()) == Twist()
    assert c.aborted


@pytest.mark.parametrize("side", [-1, 1])
def test_crossing_corrects_crab_drift_before_heading_loss(side):
    from rover_autonomy.one.crossing import Crossing
    from rover_autonomy.one.mapping import Grid
    grid = Grid()
    grid.evidence.fill(-6)
    c = Crossing(np.array([0., 0., math.pi]), 1., 2.4*side, 1., .17, observed_end=-1.6*side)
    yaw = math.pi - .075*side
    for i in range(120):
        pose = np.array([0., -i*.012*side, (yaw+math.pi) % (2*math.pi)-math.pi])
        v = c.command(pose, (-3., 0.), [], 1.+.1*i, Twist(), grid=grid)
        assert v.y*side > 0 and 0 < v.w*side <= .48*abs(v.y)
        yaw += .1*(.6*v.w - .02*side)
    assert abs(yaw-math.pi) < .03
    assert c.slide(yaw, 0.) == Twist()


def test_production_launch(tmp_path, monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    import tempfile
    from rover_autonomy.bringup import autonomy_nodes
    import launch
    from launch.substitutions import TextSubstitution
    from launch.utilities import perform_substitutions
    from rclpy.context import Context
    from rclpy.node import Node
    monkeypatch.setattr(tempfile, "tempdir", str(tmp_path))
    cfg = Path(__file__).resolve().parents[2] / "rover_drive/config/rover.yaml"
    drive = yaml.safe_load(cfg.read_text(encoding="utf8"))["drive"]["ros__parameters"]
    ctx = launch.LaunchContext()
    nodes = autonomy_nodes(ctx, drive, physical_camera=True, scan_topic="/scan_external")
    assert {n.node_executable for n in nodes} == {
        "one_pilot", "escape", "depth_obstacles", "velocity_smoother", "collision_monitor", "lifecycle_manager"}
    # Humble's rcl parser rejects aliases even in unrelated sections of
    # nav2.yaml. Exercise the files passed to each process, including rcl.
    ros = Context()
    rclpy.init(args=[], context=ros)
    try:
        for exe, key, value in (
                ("velocity_smoother", "velocity_timeout", drive["nav_timeout_s"]),
                ("collision_monitor", "observation_sources", ["scan", "depth"])):
            action = next(n for n in nodes if n.node_executable == exe)
            action._perform_substitutions(ctx)
            args = ["--ros-args"]
            for i, part in enumerate(action.cmd):
                if len(part) == 1 and isinstance(part[0], TextSubstitution) and part[0].text == "--params-file":
                    args.extend(["--params-file", perform_substitutions(ctx, action.cmd[i+1])])
            child = Node(exe, cli_args=args, context=ros, enable_rosout=False,
                         start_parameter_services=False, automatically_declare_parameters_from_overrides=True)
            try:
                assert child.get_parameter(key).value == value
            finally:
                child.destroy_node()
    finally:
        rclpy.shutdown(context=ros)


@pytest.mark.parametrize("mode", ["home", "goto"])
def test_goal_detour_keeps_target_and_expires_without_restarting(mode):
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.home = (0., -1., 0.)
    p.command(mode, p.home)
    p.grid.evidence.fill(-1)
    p.route = np.array([[0., 0.], [0., -.5], [0., -1.]])
    p.next_plan = p.next_map = 20.
    scan.ranges[65] = .398
    v = p.tick(1.1, np.zeros(3), scan, mounted=True, correct=False)
    assert v.w > 0 and not v.x and not v.y
    point = p.route[-1].copy()
    assert point[1] > 0 and p.goal == p.home and p.mode == mode
    v = p.tick(2.2, np.array([0., 0., .2]), scan, mounted=True, correct=False)
    np.testing.assert_array_equal(p.route[-1], point)
    assert v.w > 0 and p.frontier
    p.tick(11.2, np.zeros(3), scan, mounted=True, correct=False)
    assert p.side_stage is None and p.mode == mode and p.goal == p.home
    np.testing.assert_allclose(p.route[-1], p.home[:2])
    p.command("idle")
    assert p.stage_origin is None


def test_detour_rechecks_measured_waypoint_before_following():
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.command("goto", (0., -1.))
    p.grid.evidence.fill(-1)
    p.route = np.array([[0., 0.], [0., -.5], [0., -1.]])
    p.next_plan = 10.
    scan.ranges[65] = .398
    assert p.tick(1.1, np.zeros(3), scan, mounted=True, correct=False).w > 0
    p.grid.drops[tuple(cell(p.route[-1]))] = True
    assert p.tick(1.4, np.zeros(3), scan, mounted=True, correct=False) == Twist()
    assert p.side_stage is None and not len(p.route)
    assert p.goal == (0., -1.) and p.mode == "goto"


@pytest.mark.parametrize("mode", ["explore", "home", "goto"])
def test_detour_skips_diagonal_when_only_a_shallower_turn_clears(mode):
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    f = p.front = FrontView(.27)
    p.home = (0., -1., 0.)
    p.command(mode, p.home)
    p.visits.append(np.zeros(2))
    p.grid.evidence.fill(-1)
    p.route = np.array([[0., 0.], [0., -.5], [0., -1.]])
    p.next_plan = p.next_map = 20.
    scan.ranges[[65, 520]] = .398
    hits, _ = scan.hits(False)
    # Clockwise is blocked. A short counterclockwise arc is clear but
    # the preferred diagonal would swing another corner into the second hit.
    assert not f.turn_clear(hits, rate=-.38)
    assert f.turn_clear(hits, rate=.38)
    assert not f.turn_clear(hits, rate=(math.pi/4)/f.horizon)
    v = p.tick(1.1, np.zeros(3), scan, mounted=True, correct=False)
    assert v.w > 0 and not v.x and not v.y
    x, y = p.lookahead(np.zeros(2), np.linalg.norm(p.route, axis=1))
    heading = math.atan2(y, x)
    assert 0. < heading < math.pi/4
    assert f.turn_clear(hits, rate=heading/f.horizon)
    assert p.mode == mode
    if mode != "explore":
        assert p.goal == p.home and p.side_stage is not None


def test_shallow_exit_works_even_if_both_nominal_turns_are_blocked():
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    f = p.front = FrontView(.27)
    p.home = (0., -1., 0.)
    p.command("home")
    p.grid.evidence.fill(-1)
    p.route = np.array([[0., 0.], [0., -.5], [0., -1.]])
    p.next_plan = p.next_map = 20.
    scan.ranges[[65, 484]] = .398
    hits, _ = scan.hits(False)
    assert not f.turn_clear(hits)
    v = p.tick(1.1, np.zeros(3), scan, mounted=True, correct=False)
    assert not v.x and not v.y and 0 < v.w < .38
    assert f.turn_clear(hits, rate=v.w)
    assert p.side_stage is not None and p.goal == p.home
    scan.ranges[484] = .35
    assert p.tick(1.2, np.zeros(3), scan, mounted=True, correct=False) == Twist()


@pytest.mark.parametrize("obstacle", [False, True])
def test_goto_after_side_leg_can_use_measured_turning_room(obstacle):
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    f = p.front = FrontView(.27)
    goal = (0., -1., .2)
    p.command("goto", goal)
    p.grid.evidence.fill(-1)
    p.route = np.array([[0., 0.], [0., -.5], [0., -1.]])
    p.next_plan = p.next_map = 20.
    p.stage_origin = np.array([-.27, 0., 0.])
    scan.ranges[65] = .398
    if obstacle:
        p.grid.low[tuple(cell((.4, 0.)))] = True
    f.filter(Twist(), 1., 0., [])
    for t in (1.02, 1.05, 1.09):
        f.observe(t, np.zeros((6, 3)), -.3, .1)
    v = p.tick(1.1, np.zeros(3), scan, mounted=True, correct=False)
    assert p.goal == goal and p.mode == "goto" and p.side_stage is None
    assert not v.w and not v.y
    assert (v == Twist()) if obstacle else (0. < v.x <= .10)


def test_blocked_alternatives_have_bounded_sweep_checks():
    from rover_autonomy.one.route import SIDE_SWEEP_BUDGET, plan
    s, _ = setup()
    g = s.pilot.grid
    g.evidence.fill(-1)
    checks = []

    def blocked(heading):
        checks.append(heading)
        return False

    path, _ = plan(g, np.zeros(3), None, escape_side=-1, arc_clear=blocked)
    assert not len(path)
    assert 1 < len(checks) <= SIDE_SWEEP_BUDGET
    assert all(a < b < 0 for a, b in zip(checks, checks[1:]))

def test_entry_tracks_clear_departure_and_predict_between_scans():
    from rover_autonomy.one.motion import entry_risk
    def risk(point, velocity):
        return entry_risk([(np.asarray(point), np.asarray(velocity))])
    assert not risk((0., -.70), (0., -.45))
    assert risk((0., -.60), (0., -.45))
    assert risk((0., -.70), (0., 0.))
    assert risk((.75, -.44), (0., 2.2))
    assert risk((1.2, 0.), (-.6, 0.))
    assert not risk((1.2, 0.), (.6, 0.))


def test_glance_opens_up_without_bypassing_pivot_or_authorizing_translation():
    from rover_autonomy.one.front import FrontView
    s, _ = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.grid.evidence.fill(-6)
    p.pose = np.zeros(3)
    assert p.entry_view(1, (), ()) == pytest.approx(math.pi/9)
    p.grid.low[tuple(cell((.65, .25)))] = True
    assert p.entry_view(1, (), ()) == pytest.approx(math.pi/6)
    p.grid.drops[tuple(cell((.6, .35)))] = True
    assert p.entry_view(1, (), ()) == pytest.approx(math.pi/4)
    assert p.entry_view(1, [[.24, .20]], ()) is None
    assert not p.front.clear(1.)


@pytest.mark.parametrize("width", [5, 6])
def test_body_width_is_checked_along_whole_corridor(width):
    from rover_autonomy.one.mapping import Grid
    from rover_autonomy.one.route import plan
    grid = Grid()
    x, y = cell((0., 0.))
    grid.bounds[:] = [[x-15, y-15], [x+71, y+15]]
    grid.evidence[grid.crop()] = 7
    grid.evidence[x-10:x+65, y-width+1:y+width] = -6
    pose = np.zeros(3)
    for goal in ((2., 0.), None):
        route, _ = plan(grid, pose, goal, visits=[pose[:2]], half_width=.27)
        if width == 6:
            assert len(route) and route[-1, 0] >= .65
            assert np.allclose(route[:, 1], 0.)
        else:
            assert not len(route)
    grid.drops[x+20, y] = True
    route, _ = plan(grid, pose, (2., 0.), half_width=.27)
    assert not len(route) or route[-1, 0] < 1.


@pytest.mark.parametrize("side", [-1., 1.])
def test_review_behind_turns_camera_before_any_motion(monkeypatch, side):
    from rover_autonomy.one import pilot
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.command("home")
    p.goal = (-1., side*.25)
    monkeypatch.setattr(pilot, "plan", lambda *args: (np.empty((0, 2)), False))
    mark = np.array([[-.85, side*.2]])
    depth = {"objects": mark, "drop_lips": np.empty((0, 2))}
    cmd = p.tick(1.1, np.zeros(3), scan, depth=depth, correct=False)
    assert cmd.w*side > 0 and cmd.x == cmd.y == 0
    assert p.grid.low[tuple(cell(mark[0]))]
    assert p.tick(1.2, np.zeros(3), scan, depth={**depth, "drop_lips": mark}, correct=False) == Twist()


def test_reobserve_reachable_depth_on_no_route_without_erasing_marks(monkeypatch):
    from rover_autonomy.one import pilot
    from rover_autonomy.one.front import FrontView
    s, scan = setup()
    p = s.pilot
    p.front = FrontView(.27)
    p.command("goto", (1., 1.))
    monkeypatch.setattr(pilot, "plan", lambda *args: (np.empty((0, 2)), False))
    mark = np.array([[.55, .55]])
    depth = {"objects": mark, "drop_lips": np.empty((0, 2))}
    cmd = p.tick(1.1, np.zeros(3), scan, depth=depth, correct=False)
    assert cmd.w > 0 and not cmd.x and not cmd.y
    assert p.grid.low[tuple(cell(mark[0]))]
    assert p.retained_view([], np.array([[.33, .33]])) is None
    assert p.retained_view([[.20, .20]], mark) is None
    depth["drop_lips"] = mark
    assert p.tick(1.2, np.zeros(3), scan, depth=depth, correct=False) == Twist()
    assert p.review_heading is None and p.grid.low[tuple(cell(mark[0]))]
    assert p.tick(10., np.zeros(3), scan, depth=depth, correct=False) == Twist()
    assert p.mode == "failed"
