import math

import numpy as np

from long_run_footprint import edges, monitor_shape, receding_constraints, tangent_shape
from long_run_footprint import mapped_slide_distance, slide_constraints as live_constraints, turn_preview
from long_run_envelope import diagonal_command, outline, rounded_room, steering_envelope


def slide_constraints(points, heading, half, cut, padding=0.):
    polygon = monitor_shape((.255, .27), half, cut)[2]
    return receding_constraints(points, heading, polygon, padding)


def test_all_pivots_and_live_body_are_enclosed():
    wheels = tuple((sx*.13975, sy*.121, math.hypot(.104,.12))
                   for sx in (-1,1) for sy in (-1,1))
    for active in ((.255, .27), (.32, .31), (.40, .35)):
        half, vertices = tangent_shape(active, (.32,.30), wheels)
        _, normal, _, _, bound = edges(vertices)
        assert np.all(np.abs(normal) @ active <= bound+1.e-9)
        np.testing.assert_allclose(np.abs(vertices).max(axis=0), half)
        for x,y,r in wheels:
            assert np.all(normal @ [x,y] + r <= bound+1.e-9)
        assert np.all(np.array(vertices) @ normal.T <= bound+1.e-9)


def test_approaching_obstacle_kept_at_every_face():
    wheels = tuple((sx*.13975, sy*.121, .159) for sx in (-1,1) for sy in (-1,1))
    _, vertices = tangent_shape((.255,.27), (.32,.30), wheels)
    _, normals, _, _, _ = edges(vertices)
    for i, n in enumerate(normals):
        midpoint = .5*(np.array(vertices[i])+vertices[(i+1)%len(vertices)])
        heading = math.atan2(n[1],n[0])
        assert len(receding_constraints([midpoint+.01*n], heading, vertices))
        assert len(receding_constraints([midpoint-.01*n], heading+math.pi, vertices))
        assert len(receding_constraints([midpoint+.01*n], heading+math.pi, vertices, .03))
        if min(abs(n)) > .001:
            assert not len(receding_constraints([midpoint+.01*n], heading+math.pi, vertices))


def test_shape_and_live_extension():
    for active in ((.255, .27), (.32, .31), (.40, .35)):
        (x, y), cut, vertices = monitor_shape(active, (.32, .30), .06)
        assert len(vertices) == 8 and x >= active[0] and y >= active[1]
        assert x+y-cut >= sum(active)-1e-12
        assert all(math.isclose(abs(a)+abs(b), x+y-cut) for a, b in vertices)
    assert len(monitor_shape((.255, .27), (.32, .30), 0.)[2]) == 4


def test_only_separating_bevel_excluded():
    half = (.32, .30)
    points = np.array([[.315, -.278], [.287, -.24], [.30, -.26], [.1, -.31], [-.31, -.29]])
    np.testing.assert_array_equal(slide_constraints(points, math.pi, half, .06), points[1:])
    np.testing.assert_array_equal(slide_constraints(points, 0., half, .06), points[:-1])
    np.testing.assert_array_equal(slide_constraints(points, math.pi, half, .06, .04), points)
    np.testing.assert_array_equal(slide_constraints(points, math.pi, half, 0.), points)
    assert not len(slide_constraints([], math.pi, half, .06))


def test_release_does_not_approach_corner_or_body():
    half, cut, _ = monitor_shape((.255, .27), (.32, .30), .06)
    pts = np.array([[sx*.317, sy*.29] for sx in (-1, 1) for sy in (-1, 1)])
    for h in np.arange(24)*math.pi/12:
        for p in pts:
            if len(slide_constraints([p], h, half, cut)):
                continue
            q = p - np.linspace(0., .20, 41)[:, None]*[math.cos(h), math.sin(h)]
            assert np.all(np.abs(q).sum(axis=1) >= np.abs(p).sum()-1e-10)


def vehicle():
    wheels = tuple((sx*.13975, sy*.121, .159) for sx in (-1, 1) for sy in (-1, 1))
    return tangent_shape((.255, .27), (.32, .30), wheels)[1]


def test_diagonal_tracks_pursuit_without_speed_increase_or_turn_reversal():
    for sign in (-1, 1):
        last = 0.
        for b in np.radians(np.arange(1, 35)*sign):
            yaw = .4*math.sin(b)
            vx, vy, w = diagonal_command(.2, yaw, math.cos(b), math.sin(b))
            assert math.isclose(math.hypot(vx, vy), .2)
            assert 0 < w/yaw < 1. and vy*sign > 0.
            assert abs(vy-last) < .006
            last = vy
            a = math.atan2(vy, vx)
            assert math.isclose(w, .4*math.sin(b-a))
    for values in ((0., .4, .3, .1), (-.2, .1, .3, .1), (.2, -.1, .3, .1),
                   (.2, .2, -.1, .1), (.2, .2, .1, .2), (.2, .2, .1, np.nan)):
        assert diagonal_command(*values) is None


def test_close_returns_all_edges_and_vertices():
    vertices = vehicle()
    _, n, _, _, _ = edges(vertices)
    for i, normal in enumerate(n):
        mid = .5*(np.asarray(vertices[i])+vertices[(i+1) % len(vertices)])
        for center, direction in [(mid, normal), (vertices[i], normal+n[i-1])]:
            yaw = math.atan2(direction[1], direction[0])
            p = center+.005*direction
            assert len(live_constraints([p], yaw, vertices))
            assert not len(live_constraints([p], yaw+math.pi, vertices))
            assert len(live_constraints([center-.001*direction], yaw+math.pi, vertices))


def test_parallel_wall_does_not_need_to_lose_cells_each_tick():
    vertices = vehicle()
    for heading in np.arange(4)*math.pi/2:
        axis = np.array([math.cos(heading), math.sin(heading)])
        side = np.array([-axis[1], axis[0]])
        for sign in (-1, 1):
            lateral = np.max(np.asarray(vertices) @ side)+.04
            wall = (sign*lateral*side + np.arange(-.4, .5, .05)[:, None]*axis)
            assert mapped_slide_distance(np.vstack([wall, .34*axis]), heading, vertices,
                                         .075, .2, .035) == 0.
            for progress in np.arange(0., .2, .005):
                remaining = .2-progress
                assert mapped_slide_distance(wall-axis*progress, heading, vertices,
                                             .075, remaining, .035) == remaining


def test_no_new_map_contact_or_worsening_overlap():
    vertices = vehicle()
    for heading in np.arange(72)*math.pi/36:
        axis = np.array([math.cos(heading), math.sin(heading)])
        _, n, _, _, bounds = edges(vertices)
        def radial(margin):
            return min(b/d for b,d in zip(bounds+margin, n@axis) if d > 0.)
        for margin in (.04, .075, .10):
            r = radial(margin)
            for space in (-.02, 0., .01, .11, .25):
                p = [(r+space)*axis]
                found = mapped_slide_distance(p, heading, vertices, margin, .2)
                assert math.isclose(found, max(0., min(.2, space)), abs_tol=1.e-9)
                assert mapped_slide_distance(p, heading+math.pi, vertices, margin, .2) == .2
    assert mapped_slide_distance([[math.nan, 0]], 0., vertices, .04, .2) == 0.
    assert mapped_slide_distance([], 0., vertices, .04, .2) == .2


def test_turn_suggestions_require_clearer_endpoints():
    vertices = vehicle()
    for sign in (-1, 1):
        for heading in np.arange(24)*math.pi/12:
            axis = np.array([math.cos(heading), math.sin(heading)])
            preview = turn_preview([.34*axis], vertices, sign*.70, .2, .04)
            assert preview is not None
            assert preview(heading, .15) is None
            assert preview(heading+math.pi, .15) > .05
            assert preview(heading+math.pi, .001) is None
        assert turn_preview([[1., 0.]], vertices, sign*.70, .2, .04) is None
        assert turn_preview([[np.nan, 0.]], vertices, sign*.70, .2, .04) is None


def test_compound_boundary_contains_full_wheel_sweeps_and_active_box():
    wheels = [(sx*.13975, sy*.121, math.hypot(.104, .12))
              for sx in (-1, 1) for sy in (-1, 1)]
    cfg = dict(wheel_radius=.104, tyre_outer_radius=.1031, footprint_half=(.255, .27))
    envelope = steering_envelope(cfg, wheels)
    theta = np.linspace(0., math.tau, 1441)
    unit = np.column_stack((np.cos(theta), np.sin(theta)))
    for body in ((.255, .27), (.32, .29), (.42, .36)):
        polygon = np.array(outline(body, envelope), dtype=np.float32)
        def inside(p):
            x, y = p.T
            hits = np.zeros(len(x), bool)
            for (a, b), (c, d) in zip(polygon, np.roll(polygon, -1, axis=0)):
                if b != d:
                    hits ^= ((b > y) != (d > y)) & (x < a+(y-b)*(c-a)/(d-b))
            return hits
        for x, y, r in wheels:
            assert inside((x, y)+unit*(r+.011)).all()
        assert inside(np.clip(unit, -.5, .5)*2*(np.array(body)-1.e-6)).all()
        assert not inside(unit*.65).any()


def test_cardinal_motion_preserves_steering_clearance():
    envelope = (.14, .12, .17)
    for i in range(4):
        angle = i*math.pi/2
        axis = np.array([math.cos(angle), math.sin(angle)])
        side = np.array([-axis[1], axis[0]])
        front = envelope[i % 2]+envelope[2]
        assert rounded_room([axis*(front-.01)], angle, envelope, .04, .2) == 0.
        assert rounded_room([-axis*(front+.001)], angle, envelope, .04, .2) == .2
        assert rounded_room([.36*side], angle, envelope, .04, .2) == .2
        assert rounded_room([], angle, envelope, .04, .2) == 0.
        for z in np.linspace(.01, .19, 10):
            p = axis*(front+.04+z)
            assert abs(rounded_room([p], angle, envelope, .04, .2)-z) < 1.e-9
        assert rounded_room([-axis*(front-.01)], angle, envelope, .035, .2, cells=True) == .2


def test_extra_steering_allowance_only_releases_strictly_receding_returns():
    for i in range(4):
        h = i*math.pi/2
        direction = np.array([math.cos(h), math.sin(h)])
        normal = np.array([-direction[1], direction[0]])
        def room(*points):
            return rounded_room(points, h, (.14, .14, .17), .04, .20, wheel_radius=.16)
        assert room(-.305*direction) == .2
        assert room(.305*direction) == 0.
        assert room(.305*normal) == 0.
        assert room(-.299*direction) == 0.
        assert room(-.305*direction, .305*direction) == 0.


def test_shallow_crab_carries_pursuit_and_recovery_follows_local_bend():
    from long_run_envelope import path_bearing, prefer_progress
    for sign in (-1, 1):
        a = sign*math.radians(8.)
        x, y = math.cos(a), math.sin(a)
        vx, vy, w = diagonal_command(.2, sign*.1, x, y)
        assert abs(math.atan2(vy, vx)) > .7*abs(a)
        assert 0 < w*sign < .1
        carrot = (2., x, y)
        assert path_bearing(0., carrot, 1.) == a
        assert path_bearing(0., carrot, 2.) == 0.
        assert path_bearing(math.pi, carrot, 1.) == math.pi
        side = sign*math.pi/2
        assert prefer_progress((side, .2), (a, .16), a, .2)
        assert not prefer_progress((side, .2), (a, .03), a, .2)
        assert not prefer_progress((0., .2), (a, .12), a, .2)
        assert not prefer_progress((side, .2), None, a, .2)


def test_crab_enter_continue_cancel():
    from long_run_envelope import CrabBlend
    c = CrabBlend()
    assert not c.accept(0., .035)
    assert c.accept(.1, .023)
    assert c.accept(.2, .0105)
    assert not c.accept(.3, -.03)
    assert not c.accept(.65, -.03)
    assert c.accept(.75, -.03)
    assert not c.accept(.8, 0.)
    assert not c.accept(.9, float("nan"))
    assert not c.accept(1., -.03)


def test_unproductive_side_is_remembered_after_goal_change_but_expires():
    from long_run_envelope import other_exits
    options = (0., math.pi/2, -math.pi/2)
    attempts = [(2., (0., 0.), math.pi/2)]
    assert other_exits(options, attempts, 3., (.02, .02, 0.)) == (0., -math.pi/2)
    assert other_exits(options, attempts, 3., (0., 0., math.pi/2)) == options[1:]
    assert other_exits(options, attempts, 8., (0., 0., 0.)) == options
    assert other_exits(options, attempts, 3., (.15, 0., 0.)) == options


def test_failed_exit_cannot_reenter_on_fallback_or_projected_diagonal():
    from long_run_envelope import other_exits
    attempts = [(2., (0., 0.), math.pi)]
    options = (math.pi, -math.pi + .08, 0., math.pi/2)
    def fallback(t, pose=(.01, 0., .1)):
        return other_exits(options, attempts, t, pose, fallback=True)
    assert fallback(3.1) == options[2:]
    assert fallback(3.1, (.01, 0., math.pi/2)) == options[:3]
    assert fallback(3.1, (.13, 0., .1)) == options
    assert fallback(5.) == options
    assert other_exits(options, attempts, 5., (0., 0., 0.)) == options[2:]
    assert other_exits((math.pi,), attempts, 3., (0., 0., 0.), fallback=True) == ()


def test_retry_is_local_and_bounded():
    from long_run_envelope import retry_after_abort
    attempts = [(2., (0., 0.), .1)]
    assert retry_after_abort(attempts, 3., (.01, .01, .2))
    assert not retry_after_abort(attempts, 6., (.01, .01, .2))
    assert not retry_after_abort(attempts, 3., (.2, .01, .2))
    attempts.append((3., (0., 0.), 1.5))
    assert not retry_after_abort(attempts, 4., (.01, .01, .2))
    assert not retry_after_abort([], 1., None)


def test_progress_is_limited_to_the_actual_stroke_and_requires_a_checked_exit():
    from long_run_envelope import toward_route
    side = (math.pi/2, .4)
    options = (0., math.pi/2, math.pi)
    for result in (None, (0., .03), (0., .08)):
        assert toward_route(side, options, .04, .2, lambda _: result) == side
    assert toward_route(side, options, .04, .2, lambda _: (0., .16)) == (0., .16)
    assert toward_route(side, options[1:], .04, .2, lambda _: (0., .16)) == side


def test_clear_corner_takes_short_checked_exit_not_full_reverse():
    from long_run_envelope import side_opening
    for s in (1., -1.):
        side = -s*math.pi/2
        def find(cloud, room=.2, options=(side, -side)):
            return side_opening(cloud, (.32,.30), .04, options, lambda h: (h[0],room), .2, 0.)
        points = [(.36, s*.28), (.40, s*.31)]
        h, d = find(points)
        assert h == side and .06 <= d <= .08
        assert find(points, .05) is None
        assert find(points, options=(-side,)) is None
        assert find(points + [(.33,-s*.33)]) is None
        assert find([(.6,s*.24)]) is None
        assert find([(.4,0.)]) is None
        assert find([]) is None
