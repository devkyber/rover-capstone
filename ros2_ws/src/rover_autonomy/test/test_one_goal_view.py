"""One-sided D455 floor reviews during GOTO and HOME."""
import numpy as np
import pytest

from rover_autonomy.one.drive import Twist
from rover_autonomy.one.front import FrontView, review_ranges
from rover_autonomy.one.mapping import Scan, Track, cell, rotate
from rover_autonomy.one.motion import APPROACH_DISTANCE
from rover_autonomy.one.pilot import Pilot


@pytest.mark.parametrize("side", [-1, 1])
def test_goto_direct_shortcut_preserves_corner_clearance(side):
    p = Pilot(.175)
    p.front = FrontView(.27, half_length=.255)
    p.command("goto", (1.5, 0.))
    p.pose = np.zeros(3)
    p.route = np.array([[.55, side*.09], [1.5, 0.]])
    p.last_scan = 1.
    p.grid.evidence.fill(-6)
    p.grid.evidence[tuple(cell([.7, -side*.35]))] = 6
    assert p.follow(p.pose[:2]).w*side > 0
    p.grid.evidence.fill(-6)
    assert p.follow(p.pose[:2]).w == 0


@pytest.mark.parametrize("side", [-1, 1])
def test_paused_track_alignment_uses_planned_leg(monkeypatch, side):
    p = Pilot(.175)
    p.front = FrontView(.27, half_length=.255)
    direction = side*.18
    target = rotate([3., 0.], direction)
    p.command("goto", tuple(target))
    p.pose = np.zeros(3)
    p.route = np.array([target])
    p.last_scan = 6.
    monkeypatch.setattr(p.front, "turn_clear", lambda *a, **kw: True)

    def follow(offset):
        center = rotate([.25, -side*offset], direction)
        p.tracks = [Track(center, np.zeros(2), p.last_scan, 50, 4.)]
        return p.follow(p.pose[:2])

    near = follow(APPROACH_DISTANCE-.05)
    assert not near.x and near.w*side > 0
    assert follow(APPROACH_DISTANCE+.05).x > 0
    monkeypatch.setattr(p.front, "turn_clear", lambda *a, **kw: False)
    assert follow(APPROACH_DISTANCE-.05).x > 0


@pytest.mark.parametrize("side", [-1, 1])
def test_side_track_restarts_before_smoothed_velocity(side):
    p = Pilot(.175)
    p.front = FrontView(.27, half_length=.255)
    p.pose = np.array([1., 2., .65])
    v = Twist(.15, 0., .09)

    def arc(y, prior=4.):
        xy = p.pose[:2]+rotate([.51, side*y], p.pose[2])
        old = p.pose[:2]+rotate([.51, side*.58], p.pose[2])
        return Track(xy, np.zeros(2), 6., 50, prior, ((5.9, old),))

    p.tracks = [arc(.58, -1.)]
    assert p.side_approach(v, 6.) == v
    p.tracks = [arc(.575)]
    slow = p.side_approach(v, 6.)
    assert 0 < slow.x < v.x and slow.w/slow.x == pytest.approx(v.w/v.x)
    p.tracks.append(arc(.55))
    assert not p.tracks[-1].moving
    assert p.side_approach(v, 6.) == Twist()
    assert p.side_approach(v, 6.2) == Twist()
    p.tracks = [arc(.48)]
    p.tracks[0].history = ((5.7, p.tracks[0].history[-1][1]),)
    assert p.side_approach(v, 6.) == Twist()
    assert p.side_approach(Twist(-.1), 6.) == Twist(-.1)


@pytest.mark.parametrize("side", [-1, 1])
def test_passing_arc_requires_fresh_risk_but_stale_tracks_can_stop(side):
    p = Pilot(.175)
    v = Twist(.15)
    velocity = np.array([0., -.2*side])
    position = np.array([.6, 1.35*side])
    current = Track(position, velocity, 1., 5)
    assert p.pass_speed(v, [current], 1.).w*side < 0
    coasting = Track(position-.5*velocity, velocity, .5, 5)
    irrelevant = Track(np.array([2.5, 0.]), velocity, 1., 5)
    slower = p.pass_speed(v, [coasting, irrelevant], 1.)
    assert slower.w == 0 and slower.x < v.x
    crossing = Track(np.array([.98, .5*side])-.5*velocity, velocity, .5, 5)
    assert p.pass_speed(v, [crossing], 1.) == Twist()


def blocked_review(monkeypatch, mode, side, distance=1.1):
    from rover_autonomy.one import pilot

    goal = (2., 0., 0.)
    p = Pilot(.175, home=goal)
    p.front = FrontView(.27, half_length=.255)
    p.command(mode, goal)
    scan = Scan(np.linspace(-np.pi, np.pi, 720, endpoint=False), np.full(720, 3.))
    marks = {"objects": np.array([[distance, 0.]]), "drop_lips": np.empty((0, 2))}
    route = []
    monkeypatch.setattr(pilot, "plan", lambda *args: (np.array(route).reshape(-1, 2), True))

    def step(t, angle=np.pi/2, rear=False, blind=False):
        q = np.array([0., 0., side*angle])
        i = np.argmin(abs(scan.angles-side*np.arctan2(.21, -.27)))
        scan.ranges[i] = np.nan if blind else (.342 if rear else 3.)
        depth = {k: rotate(v, -q[2]) for k, v in marks.items()}
        return p.tick(t, q, scan, mounted=True, depth=depth, odom_marks=marks, correct=False)

    return p, marks, route, step


@pytest.mark.parametrize("mode", ["goto", "home"])
@pytest.mark.parametrize("side", [-1, 1])
def test_interrupted_inspection_resumes_same_anchor_within_budget(monkeypatch, mode, side):
    p, _, _, step = blocked_review(monkeypatch, mode, side)
    assert step(1.).w*side < 0
    aim, source = p.review_heading, p.review_source
    deadline = p.empty+p.review_limit
    assert step(1.2, 1.5, rear=True) == Twist()
    assert p.paused_review is not None and p.review_heading is None
    assert step(1.7, 1.5) == Twist()
    assert step(2., 1.5).w*side < 0
    assert p.review_heading == aim and p.review_source == source and p.paused_review is None
    assert p.empty+p.review_limit == pytest.approx(deadline+.8)
    assert step(2.2, 1.45, rear=True) == Twist()
    for i in range(3, 8):
        assert step(float(i), 1.45, rear=True) == Twist()
    assert step(8., 1.45).w*side < 0
    assert p.empty+p.review_limit == pytest.approx(9.)
    assert step(9.1, 1.4) == Twist() and p.review_heading is None


@pytest.mark.parametrize("change", ["lost", "new", "traffic", "delivery", "route", "late",
                                    "opposite", "drift", "cancel", "lip"])
def test_interrupted_inspection_rechecks_evidence(monkeypatch, change):
    p, marks, route, step = blocked_review(monkeypatch, "goto", 1)
    assert step(1.).w < 0
    assert step(1.2, 1.5, rear=True) == Twist() and p.paused_review is not None
    if change == "lost":
        marks["objects"] = np.empty((0, 2))
    elif change == "new":
        marks["objects"][0, 0] += .001
    elif change == "traffic":
        p.depth_motion = ((np.array([.6, .1]), np.array([0., -.3])),)
    elif change == "delivery":
        p.delivery_ready = False
    elif change == "route":
        route.append([0., .6])
        step(2., 1.5)
        assert len(p.route) and p.paused_review is None
        return
    elif change == "late":
        assert step(9.2, 1.5) == Twist() and p.mode == "failed"
        return
    elif change == "opposite":
        assert step(2., -.12) == Twist() and p.paused_review is None
        return
    elif change == "drift":
        p.review_budget[0][0] += .06
    elif change == "cancel":
        p.command("idle")
    else:
        marks["drop_lips"] = np.array([[.42, .02]])
    assert step(2., 1.5) == Twist() and p.review_heading is None
    if change != "traffic":
        assert p.paused_review is None


@pytest.mark.parametrize("missing", [np.nan, np.inf, .35, 0.])
def test_inspection_requires_finite_rays_past_previous_return(missing):
    from types import SimpleNamespace
    from rover_autonomy.one.session import UprightScan

    angles = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    ranges = np.full(len(angles), 2.)
    point = np.array([0., .34])
    scan = Scan(angles, ranges)
    assert scan.sees_past(point)
    ranges[540] = missing
    assert not scan.sees_past(point)
    assert scan.sees_past(point, inverted=True)
    msg = SimpleNamespace(ranges=ranges, angle_min=-np.pi, angle_increment=np.pi/360,
                          range_min=.05, range_max=8.)
    upright = UprightScan(msg, (.1, -.1, np.pi/2))
    assert not upright.sees_past([-.24, -.1], inverted=True)
    assert upright.sees_past([.1, .24])
    assert not Scan(angles[100:500], ranges[100:500]).sees_past(point)


@pytest.mark.parametrize("mode", ["goto", "home"])
@pytest.mark.parametrize("side", [-1, 1])
def test_first_inspection_survives_a_blocked_sweep(monkeypatch, mode, side):
    p, _, _, step = blocked_review(monkeypatch, mode, side)
    for stamp in (1., 2., 3., 4., 5., 6., 7., 8., 8.5):
        assert step(stamp, rear=True) == Twist()
        assert p.review_heading is None and p.review_budget is None
    assert step(8.8) == Twist()  # Recent pivot history still protects the point.
    assert step(8.9) == Twist()  # No extra replan on a single quiet scan.
    assert step(9.).w*side < 0
    assert p.empty == 1. and p.review_budget[2] > 9.+np.pi/2/.38
    assert step(9.2, 1.4).w*side < 0
    assert step(9.3, 1.35, rear=True) == Twist()
    # The view was already attempted. Do not start a second sweep.
    assert step(9.8, 1.35) == Twist() and p.review_heading is None


@pytest.mark.parametrize("side", [-1, 1])
def test_first_inspection_requires_visibility_after_veto(monkeypatch, side):
    p, _, _, step = blocked_review(monkeypatch, "goto", side)
    assert step(1., rear=True) == Twist() and p.review_returns
    assert step(2., blind=True) == Twist() and p.review_budget is None
    assert step(3., blind=True) == Twist() and p.review_returns
    assert step(4.).w*side < 0 and not p.review_returns


def test_diagonal_baseline_keeps_lidar_veto_through_dropout(monkeypatch):
    p, marks, _, step = blocked_review(monkeypatch, "goto", 1)
    marks["drop_lips"] = np.array([[1.055, 0.]])
    assert step(1., .74, rear=True) == Twist() and p.review_returns
    for t in (1.2, 1.4, 1.6, 1.8, 2., 2.2, 2.4, 2.6, 2.8):
        assert step(t, .74, blind=True) == Twist()
    assert p.review_budget is None and p.review_returns
    assert step(3., .74).w < 0 and not p.review_returns


@pytest.mark.parametrize("mode", ["goto", "home"])
@pytest.mark.parametrize("side", [-1, 1])
def test_diagonal_goal_inspection_requires_two_paired_samples(monkeypatch, mode, side):
    p, marks, _, step = blocked_review(monkeypatch, mode, side)
    marks["drop_lips"] = np.array([[1.055, 0.]])
    marks["objects"] = np.array([[.275, side*.355], [1.055, 0.]])
    assert step(1., .74) == Twist() and p.review_obstructed
    assert not p.front.object_only and not p.front.inspection_ready()
    for t in (1.2, 1.4, 1.6, 1.8):
        assert step(t, .74) == Twist() and p.front.inspection_ready()
        assert not p.front.continuing_turn(-side*.38)
    v = step(2., .74)
    assert v.w*side < 0 and not v.x and not v.y and p.review_source is not None
    assert p.front.continuing_turn(v.w) and not p.front.continuing_turn(-v.w)
    assert p.grid.drops.any() and step(2.1, .7).w*side < 0
    marks["drop_lips"] *= .8
    assert step(2.2, .65) == Twist()


@pytest.mark.parametrize("change", ["lip", "added", "colliding", "stale", "near", "unknown",
                                    "missing", "lidar", "traffic", "delivery"])
def test_diagonal_inspection_retains_vetoes(monkeypatch, change):
    p, marks, _, step = blocked_review(monkeypatch, "goto", 1)
    marks["drop_lips"] = np.array([[1.055, 0.]])
    if change == "colliding":
        marks["objects"] = np.array([[.25, .21], [1.055, 0.]])
    for t in (1., 1.2, 1.4, 1.6, 1.8):
        assert step(t, .74) == Twist()
    if change == "lip":
        marks["drop_lips"] += .005
    elif change == "added":
        marks["objects"] = np.vstack((marks["objects"], [.275, .355]))
    elif change == "near":
        marks["drop_lips"] *= .85
    elif change == "unknown":
        marks["unknown"] = np.array([[1., .1]])
    elif change == "missing":
        del marks["drop_lips"]
    elif change == "traffic":
        p.depth_motion = ((np.array([.6, .1]), np.array([0., -.3])),)
    elif change == "delivery":
        p.delivery_ready = False
    assert step(2.3 if change == "stale" else 2., .74, rear=change == "lidar") == Twist()
    assert p.review_heading is None and p.review_budget is None


@pytest.mark.parametrize("change", ["persistent", "late", "route", "withdrawn", "traffic", "reset"])
def test_first_inspection_rechecks_route_and_keeps_guards(monkeypatch, change):
    p, marks, route, step = blocked_review(monkeypatch, "goto", 1)
    assert step(1., rear=True) == Twist()
    if change in ("persistent", "late"):
        assert step(9.1, rear=change == "persistent") == Twist()
        assert p.mode == "failed" and p.review_budget is None
    elif change == "route":
        route.append([0., .6])
        step(2.)
        assert len(p.route) and not p.review_obstructed and p.review_heading is None
    elif change == "withdrawn":
        marks["objects"] = np.empty((0, 2))
        assert step(2.) == Twist() and p.review_heading is None
    elif change == "traffic":
        p.depth_motion = ((np.array([.6, .1]), np.array([0., -.3])),)
        assert step(2.) == Twist() and p.review_heading is None
        p.depth_motion = ()
        assert step(3.).w < 0
    else:
        p.command("idle")
        assert not p.review_pending and not p.review_obstructed


@pytest.mark.parametrize("mode", ["home", "goto"])
@pytest.mark.parametrize("side", [-1, 1])
def test_review_looks_beyond_collision_crop_until_withdrawal(monkeypatch, mode, side):
    p, marks, _, step = blocked_review(monkeypatch, mode, side)
    p.depth_motion = ((np.array([.6, .1]), np.array([0., -.3])),)
    assert step(1.) == Twist() and p.review_pending
    p.depth_motion = ()
    v = step(1.1)
    assert v.w*side < 0 and not v.x and not v.y and p.review_source is not None
    assert step(1.2, 1.4).w*side < 0
    marks["objects"] = np.empty((0, 2))
    assert step(1.3, 1.35) == Twist() and p.review_heading is None
    assert p.mode == mode and p.goal == p.home


@pytest.mark.parametrize("change", ["same", "new", "near", "lost"])
def test_rotating_crop_preserves_only_known_distant_lips(monkeypatch, change):
    p, marks, _, step = blocked_review(monkeypatch, "goto", 1)
    marks["drop_lips"] = np.array([[1.04, 0.]])
    assert step(1.).w < 0
    if change == "new":
        marks["drop_lips"] += .01
    if change == "near":
        marks["drop_lips"] *= .75
    if change == "lost":
        del marks["drop_lips"]
    cmd = step(1.1, np.pi/4)
    assert not p.front.object_only
    if change == "same":
        assert cmd.w < 0 and not cmd.x and not cmd.y and p.grid.drops.any()
        marks["objects"] = np.vstack((marks["objects"], [.22, .25]))
        assert step(1.2, .76) == Twist()
    else:
        assert cmd == Twist() and p.review_heading is None


def test_review_does_not_extend_deadline_on_transient_approach(monkeypatch):
    p, _, route, step = blocked_review(monkeypatch, "goto", 1)
    assert step(1.).w < 0
    end = p.empty+p.review_limit
    route.append([.5, 0.])
    step(2.)
    assert p.review_heading is None
    route.clear()
    assert step(3.).w < 0
    assert p.empty+p.review_limit == pytest.approx(end)
    assert step(end+.01) == Twist()
    assert p.review_heading is None


def test_review_rejects_marks_beyond_floor_clearance(monkeypatch):
    _, far = review_ranges()
    p, _, _, step = blocked_review(monkeypatch, "goto", 1, far+.02)
    assert step(1.) == Twist() and p.review_heading is None


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("mode", ["goto", "home"])
def test_review_frames_lip_and_object_without_clearing_either(monkeypatch, side, mode):
    p, marks, _, step = blocked_review(monkeypatch, mode, side)
    marks["drop_lips"] = np.array([[1.04, 0.]])
    marks["objects"] = rotate([[1., 0.]], side*.68)
    assert step(1.).w*side < 0
    assert p.review_heading == pytest.approx(side*.34)
    # The shorter angle must not time out earlier than the single lip.
    assert p.review_limit >= np.pi/2/.38+1.5
    assert p.grid.drops.any()
    assert step(1.2, .38) == Twist()
    assert p.review_heading is None and p.grid.drops.any()
    assert len(p.grid.depth_centres["objects"]) == 1


@pytest.mark.parametrize("separation, distance, aim", [
    (.3, 1., .3), (.92, 1., 0.), (.68, .68, 0.), (.68, 1.5, 0.),
])
def test_review_keeps_single_aim_for_bad_pair(monkeypatch, separation, distance, aim):
    p, marks, _, step = blocked_review(monkeypatch, "goto", 1)
    marks["drop_lips"] = np.array([[1.04, 0.]])
    marks["objects"] = rotate([[distance, 0.]], separation)
    assert step(1.).w < 0
    assert p.review_heading == pytest.approx(aim)


def test_review_rechecks_longer_joint_sweep(monkeypatch):
    p, marks, _, step = blocked_review(monkeypatch, "goto", 1)
    p.goal = tuple(rotate([2., 0.], .30))
    marks["drop_lips"] = np.array([[1., 0.]])
    marks["objects"] = rotate([[1., 0.]], .60)
    seen = []

    def clear(hits, low, *, rate):
        seen.append(abs(rate)*p.front.horizon)
        return seen[-1] < 1.1

    monkeypatch.setattr(p.front, "turn_clear", clear)
    assert step(1.).w < 0
    assert max(seen) > 1.2
    assert p.review_heading == pytest.approx(.60)


def test_paired_review_keeps_lip_when_door_withdraws(monkeypatch):
    p, marks, _, step = blocked_review(monkeypatch, "goto", 1)
    marks["objects"] = np.array([[1.2, .25], [1., .73]])
    marks["drop_lips"] = np.array([[1.055, 0.]])
    assert step(1.).w < 0
    assert p.review_source[0] == "drop_lips"
    aim = p.review_heading
    marks["objects"] = marks["objects"][1:]
    assert step(1.1, 1.4).w < 0 and p.review_heading == aim
    marks["drop_lips"] = np.empty((0, 2))
    assert step(1.2, 1.3) == Twist() and p.review_heading is None


def rotating_crop(side, change=None):
    p = Pilot(.175)
    f = p.front = FrontView(.27, half_length=.255)
    p.command("goto", (2., 0.))
    marks = {"drop_lips": np.array([[1.055, 0.]]),
             "objects": np.array([[.295, side*.35], [1.2, .25]])}

    def observe(t, yaw, last, anchored=True):
        p.pose[2] = yaw
        depth = {k: rotate(v-p.pose[:2], -yaw) for k, v in marks.items()}
        low = p.grid.project_depth(p.pose, depth, marks if anchored else None)
        f.track_turn_depth(t, p.pose, p.grid, depth, last)
        return low

    observe(1., side*1.05, Twist())
    assert f.object_only
    last = Twist(w=-side*.38)
    if change == "lip":
        marks["drop_lips"] += .01
    elif change == "close":
        marks["drop_lips"] *= .42
    elif change == "missing":
        del marks["drop_lips"]
    elif change == "unknown":
        marks["unknown"] = np.array([[1.4, 0.]])
    elif change == "new":
        marks["objects"][0, 0] += .001
    elif change == "withdraw":
        marks["objects"] = marks["objects"][:1]
    elif change == "reacquire":
        saved = marks["objects"]
        marks["objects"] = saved[1:]
        observe(1.1, side*.99, last)
        marks["objects"] = saved
    elif change == "moving":
        last = Twist(.01, 0., last.w)
    elif change == "stopped":
        last = Twist()
    elif change == "drift":
        p.pose[0] = .051
    elif change == "reset":
        f.reset()
    elif change == "anchor":
        p.grid.depth_anchors["drop_lips"][1][0] = [.42, 0.]
    low = observe(1.5 if change == "late" else 1.2, side*.96, last, change != "unpaired")
    assert not f.object_only
    return p, low


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("change", [None, "withdraw"])
def test_rotating_crop_keeps_same_turn_only_for_known_objects(side, change):
    p, low = rotating_crop(side, change)
    f = p.front
    rate = -side*.38
    assert f.turn_clear((), low, rate=rate)
    assert not f.turn_clear((), low, rate=-rate)
    assert not f.turn_clear((), low)
    assert not f.turn_clear((), np.vstack((low, [.44, 0.])), rate=rate)
    assert not f.turn_clear([[.22, .22]], low, rate=rate)
    request = Twist(w=rate)
    assert p.guard(request, np.empty((0, 2)), [], 1.2, low) == request
    p.grid.low[tuple(cell([.45, 0.]))] = True
    assert p.guard(request, np.empty((0, 2)), [], 1.3, low) == Twist()


@pytest.mark.parametrize("change", ["lip", "close", "missing", "unknown", "unpaired", "new",
                                    "reacquire", "late", "drift", "moving", "stopped", "reset", "anchor"])
def test_rotating_crop_invalidates_classification(change):
    p, low = rotating_crop(1, change)
    assert not p.front.turn_clear((), low, rate=-.38)
    assert p.front.blocker[0] == "depth"


@pytest.mark.parametrize("change", ["same", "new", "gap", "lip", "missing"])
def test_paused_view_preserves_only_continuously_paired_depth(change):
    p, _ = rotating_crop(1)
    f = p.front
    marks = {"drop_lips": np.array([[1.055, 0.]]),
             "objects": np.array([[.295, .35], [1.2, .25]])}
    if change == "new":
        marks["objects"][0, 0] += .001
    elif change == "lip":
        marks["drop_lips"][0, 0] -= .01
    elif change == "missing":
        del marks["drop_lips"]
    times = (1.6, 1.7) if change == "gap" else (1.3, 1.4)
    for t in times:
        depth = {k: rotate(v, -p.pose[2]) for k, v in marks.items()}
        low = p.grid.project_depth(p.pose, depth, marks)
        f.track_turn_depth(t, p.pose, p.grid, depth, Twist(), paused_review=True)
        assert not f.turn_clear([], low, rate=-.38)
    f.resume_review(-.38)
    assert bool(f.turn_clear([], low, rate=-.38)) == (change == "same")
    assert not f.turn_clear([], low, rate=.38)
    assert not f.turn_clear([[-.27, .21]], low, rate=-.38)


@pytest.mark.parametrize("mode", ["goto", "home"])
def test_retained_view_tracks_closest_approach_during_pivot(mode, monkeypatch):
    from rover_autonomy.one import pilot

    p = Pilot(.175, home=(1., 1., 0.))
    p.front = FrontView(.27, half_length=.255)
    p.command(mode, (1., 1.))
    scan = Scan(np.linspace(-np.pi, np.pi, 720, endpoint=False), np.full(720, 3.))
    mark = np.array([[.55, .55]])
    depth = {"objects": mark, "drop_lips": np.empty((0, 2))}
    monkeypatch.setattr(pilot, "plan", lambda *args: (np.empty((0, 2)), True))
    distant = (np.array([1.4, .5]), np.array([0., -.7]))

    def step(t, *others):
        p.depth_motion = (distant, *others)
        return p.tick(t, np.zeros(3), scan, depth=depth, correct=False)

    v = step(1.)
    assert v.w > 0 and not v.x and not v.y and not p.review_pending
    heading = p.review_heading
    # The endpoints are far away, but the crossing cuts through turn space.
    assert step(1.1, (np.array([.3, 1.2]), np.array([0., -2.]))) == Twist()
    assert p.reason == "yield during depth review"
    assert step(1.2, (np.array([APPROACH_DISTANCE, 0.]), np.array([.4, 0.]))) == Twist()
    assert step(1.3).w > 0 and p.review_heading == heading
    depth["drop_lips"] = mark
    assert step(1.4) == Twist() and p.review_heading is None


def test_review_traffic_keeps_exploration_and_uncertain_tracks_on_hold():
    p = Pilot(.175)
    p.command("explore")
    p.people = [(np.array([1.5, 0.]), np.array([0., .4]))]
    assert p.review_traffic()
    p.command("goto", (1., 0.))
    for xy, velocity in [([np.inf, 0.], [0., .5]), ([1., 0.], [np.nan, 0.])]:
        p.people = [(np.array(xy), np.array(velocity))]
        assert p.review_traffic()


@pytest.mark.parametrize("mode", ["goto", "home"])
@pytest.mark.parametrize("change", ["crossing", "drop", "reopened", "late"])
def test_goal_rechecks_retained_view_after_traffic(monkeypatch, mode, change):
    from rover_autonomy.one import pilot

    goal = (1., 1.)
    p = Pilot(.175, home=(*goal, 0.))
    p.front = FrontView(.27, half_length=.255)
    p.command(mode, goal)
    scan = Scan(np.linspace(-np.pi, np.pi, 720, endpoint=False), np.full(720, 3.))
    mark = np.array([[.55, .55]])
    depth = {"objects": mark, "drop_lips": np.empty((0, 2))}
    path = np.empty((0, 2))
    people = [(np.array([.6, -.4]), np.array([0., .5]))]
    monkeypatch.setattr(pilot, "anticipate", lambda *args: tuple(people))
    monkeypatch.setattr(pilot, "plan", lambda *args: (path, False))

    def step(t):
        return p.tick(t, np.zeros(3), scan, depth=depth, correct=False)

    assert step(1.) == Twist() and p.review_pending
    people.clear()
    if change == "late":
        assert step(9.1) == Twist() and p.mode == "failed"
    elif change == "drop":
        depth["drop_lips"] = mark
        assert step(1.2) == Twist() and p.review_heading is None
    elif change == "reopened":
        path = np.array([[0., 0.], [.6, 0.], goal])
        step(1.2)
        assert len(p.route) and p.review_heading is None
    else:
        assert step(1.2).w > 0
        heading = p.review_heading
        people.append((np.array([.6, .1]), np.array([0., .5])))
        assert step(1.3) == Twist() and p.review_heading == heading
        people.clear()
        assert step(1.4).w > 0 and p.review_heading == heading
        assert step(1.+p.review_limit+.1) == Twist() and p.review_heading is None
        assert step(9.1) == Twist() and p.mode == "failed"
    assert not p.review_pending


def approach(mode, side):
    goal = (1.65, 0., .2)
    p = Pilot(.175, home=goal)
    p.front = FrontView(.27, half_length=.255)
    p.command(mode, goal)
    scan = Scan(np.linspace(-np.pi, np.pi, 720, endpoint=False), np.full(720, 3.))
    patch = np.zeros((16, 3), np.int8)
    for t in (1., 1.1, 1.2, 1.3):
        p.front.observe(t-.02, patch.copy(), -.8, .1, x=.66)
        v = p.tick(t, np.zeros(3), scan, mounted=True, correct=False)
    assert v.x > 0 and not p.frontier
    # A jamb in the outermost row of the nearest camera strip.
    patch[5 if side == 1 else 10, 0] = 100
    for t in (1.4, 1.5):
        p.front.observe(t-.02, patch, -.8, .1, x=.66)
        assert p.tick(t, np.zeros(3), scan, mounted=True, correct=False) == Twist()
    p.front.observe(1.58, patch, -.8, .1, x=.66)
    return p, scan


@pytest.mark.parametrize("mode", ["goto", "home"])
@pytest.mark.parametrize("side", [-1, 1])
def test_goal_glance_waits_for_new_floor_and_preserves_goal(mode, side):
    p, scan = approach(mode, side)
    v = p.tick(1.6, np.zeros(3), scan, mounted=True, correct=False)
    assert side*v.w > 0 and not v.x and not v.y
    heading = p.floor_view[0]
    at_view = np.array([0., 0., heading])
    assert p.tick(1.7, at_view, scan, mounted=True, correct=False) == Twist()
    assert p.reason == "resampling side floor"
    for t in (1.8, 1.9, 2.):
        p.front.observe(t-.02, np.zeros((16, 3)), -.8, .1, x=.66)
        v = p.tick(t, at_view, scan, mounted=True, correct=False)
        if t < 2.:
            assert v == Twist()
    assert p.floor_view is None and p.mode == mode and p.goal == p.home
    np.testing.assert_allclose(p.route[-1], p.goal[:2])
    assert (v.x > 0 or v.w*side < 0) and not v.y


@pytest.mark.parametrize("mode", ["goto", "home"])
def test_goal_review_preserves_other_manoeuvres_and_live_guards(mode):
    p, scan = approach(mode, -1)
    for obj, field in ((p, "passage"), (p, "crossing"), (p, "look"), (p, "dock"),
                       (p, "side_stage"), (p.front, "stage_start"), (p, "review_heading")):
        setattr(obj, field, object())
        assert not p.can_review_floor(1.6, [])
        setattr(obj, field, None)
    assert not p.can_review_floor(1.6, [object()])
    p.delivery_ready = False
    assert not p.can_review_floor(1.6, [])
    p.delivery_ready = True
    assert p.tick(1.6, np.zeros(3), scan, mounted=True, correct=False).w < 0
    p.front.track_pivot(1.69, p.pose, np.array([[-.297, -.175]]))
    assert p.tick(1.7, np.zeros(3), scan, mounted=True, correct=False) == Twist()
    assert p.floor_view is None and p.goal == p.home


@pytest.mark.parametrize("mode", ["goto", "home"])
@pytest.mark.parametrize("previous,travel,review", [
    (1, 0., False), (1, .26, False), (1, .31, True),
    (-1, .31, False), (-1, .61, True),
])
def test_changed_jamb_requires_progress_and_a_fresh_side(mode, previous, travel, review):
    p, scan = approach(mode, -1)
    p.floor_side = previous
    p.floor_origin = np.array([-travel, 0.])
    v = p.tick(1.6, np.zeros(3), scan, mounted=True, correct=False)
    if review:
        assert v.w < 0 and not v.x and p.floor_side == -1
        assert p.floor_view[0] == pytest.approx(-.19)
    else:
        assert v == Twist() and p.floor_view is None
    p.command(mode, p.home)
    assert p.floor_origin is None and p.floor_side == 0


@pytest.mark.parametrize("mode", ["goto", "home"])
def test_shallow_goal_review_requires_observed_corridor(mode):
    p, _ = approach(mode, 1)
    p.grid.evidence.fill(0)
    assert p.entry_view(1, (), ()) is None
    p.grid.evidence.fill(-6)
    assert p.entry_view(1, (), ()) == pytest.approx(.19)
    assert p.entry_view(1, [[.24, .20]], ()) is None


@pytest.mark.parametrize("mode", ["goto", "home"])
@pytest.mark.parametrize("side", [-1, 1])
def test_goal_review_accounts_for_early_turn_release(mode, side):
    p, _ = approach(mode, side)
    p.grid.evidence.fill(-6)
    # This tip would leave the strip at the nominal .19 rad view, but
    # would still obscure the edge when the turn finishes .04 rad early.
    tip = np.array([[.70, -side*.20]])
    assert p.entry_view(side, tip, ()) == pytest.approx(side*.25)
    # A more distant edge leaves the smallest view usable.
    assert p.entry_view(side, [[.70, -side*.26]], ()) == pytest.approx(side*.19)
    assert not p.front.clear(1.6)
    assert p.entry_view(side, tip, [[.24, .20]]) is None


@pytest.mark.parametrize("side", [-1, 1])
def test_narrow_view_requires_measured_strip_even_at_early_release(side):
    p = Pilot(.175)
    p.front = FrontView(.27, half_length=.255)
    p.command("goto", (2., 0.))
    p.grid.evidence.fill(-6)
    for angle in (.19, .25, np.pi/9, np.pi/6, np.pi/4):
        at = cell(rotate([.85, side*.25], side*angle))
        p.grid.low[tuple(at)] = True
    assert p.entry_view(side, [[2., 0.]], ()) == pytest.approx(side*.12)
    assert p.entry_view(side, (), ()) is None
    tip = rotate([[.77, -side*.315]], side*.08)
    assert p.entry_view(side, tip, ()) is None
    assert not p.front.clear(1.)
    # At .07 rad the regular .12 correction would bring the opposite
    # rail inside the strip. Aim either side of the true bearing.
    p.command("goto", tuple(rotate([2., 0.], side*.07)))
    rails = rotate([[.77, -.35], [.77, .35]], side*.07)
    assert p.entry_view(side, rails, ()) == pytest.approx(side*.09)
    # A map opening at a wider angle cannot outweigh actual rail hits.
    p.grid.low[tuple(cell(rotate([.85, side*.25], side*np.pi/9)))] = False
    assert p.entry_view(side, rails, ()) == pytest.approx(side*.09)
    assert p.entry_view(side, (), ()) == pytest.approx(side*np.pi/9)


@pytest.mark.parametrize("mode", ["goto", "home"])
def test_finish_approach_only_continues_clear_ongoing_motion(monkeypatch, mode):
    p = Pilot(.175, home=(.06, 0., 0.))
    p.pose[:] = 0.
    p.front = FrontView(.27, half_length=.255)
    p.command(mode, (.06, 0.))
    p.route = np.array([[.06, 0.]])
    monkeypatch.setattr(p.front, "clear", lambda now: True)
    rear = [[-.14, .375]]
    assert not p.finish_approach(p.goal, 1., rear, (), ())
    p.last = Twist(x=.05)
    assert not p.finish_approach(p.goal, 1., [[-.1, .35]], (), ())
    assert not p.finish_approach(p.goal, 1., rear, [[.4, 0.]], ())
    assert not p.finish_approach(p.goal, 1., rear, (), (object(),))
    assert p.finish_approach(p.goal, 1., rear, (), ())
    assert not p.finish_approach(p.goal, 2.5, rear, (), ())
    p.command(mode, (.06, 0.))
    assert p.finish_started is None


def staged_lip(monkeypatch, side=1):
    from rover_autonomy.one import pilot

    p = Pilot(.175)
    p.front = FrontView(.27, half_length=.255)
    p.command("goto", (2., side*.52))
    scan = Scan(np.linspace(-np.pi, np.pi, 720, endpoint=False), np.full(720, 3.))
    patch = np.full((16, 3), -1)
    patch[5:11, 0] = 0
    patch[7:9, 1] = 0
    patch[5:7] = 0
    if side < 0:
        patch = patch[::-1]
    marks = {"objects": np.empty((0, 2)), "drop_lips": np.array([[.75, side*.20]])}
    route = np.array([[0., 0.], [.35, 0.]])
    monkeypatch.setattr(pilot, "plan", lambda *args: (route.copy(), True))
    for t in (.70, .80, .90):
        p.front.observe(t, patch, -.8, .1, x=.66)
    p.front.headings.append((.68, 0.))

    def step(t, yaw=0.):
        depth = {k: rotate(v, -yaw) for k, v in marks.items()}
        return p.tick(t, np.array([0., 0., yaw]), scan, depth=depth,
                      mounted=True, odom_marks=marks, correct=False)

    return p, marks, patch, step


@pytest.mark.parametrize("side", [-1, 1])
def test_inspect_before_losing_range_without_authorising_floor(monkeypatch, side):
    p, marks, patch, step = staged_lip(monkeypatch, side)
    v = step(1.)
    assert v.w*side > 0 and not v.x
    aim = p.floor_view[0]
    for yaw in (aim, aim-side*.04):
        target = np.array(p.goal)
        points = marks["drop_lips"] + np.arange(4)[:, None]*.05*target/np.linalg.norm(target)
        x, y = rotate(points, -yaw).T
        assert ((x >= .66) & (x < .96) & (-side*y >= .10) & (-side*y < .30)).all()
    assert not p.front.frames
    assert step(1.2, aim) == Twist()
    assert p.reason == "resampling side floor"
    assert p.grid.drops.any()
    for t in (1.25, 1.35, 1.45):
        p.front.observe(t, patch, -.8, .1, x=.66)
    assert step(1.5, aim).w*side < 0
    assert p.floor_view is None and p.grid.drops.any()


@pytest.mark.parametrize("side", [-1, 1])
def test_lip_view_tracks_current_camera_after_map_correction(monkeypatch, side):
    p, marks, _, step = staged_lip(monkeypatch, side)
    # Register the edge before a lateral pose correction. Its map
    # position stays fixed, but floor pixels follow the odom source.
    earlier = np.array([0., -.12*side, 0.])
    p.grid.project_depth(earlier, marks, marks)
    initial = p.grid.depth_anchors["drop_lips"][1].copy()
    v = step(1.)
    assert v.w*side > 0 and not v.x
    np.testing.assert_array_equal(initial, p.grid.depth_anchors["drop_lips"][1])
    axis = np.array(p.goal)/np.linalg.norm(p.goal)
    samples = marks["drop_lips"] + np.arange(4)[:, None]*.05*axis
    for yaw in (p.floor_view[0], p.floor_view[0]-side*.04):
        x, y = rotate(samples, -yaw).T
        assert ((x >= .66) & (x < .96) & (-side*y >= .10) & (-side*y < .30)).all()
    assert p.grid.drops.any()


def test_map_lip_inside_camera_cannot_substitute_for_blind_source(monkeypatch):
    p, marks, _, step = staged_lip(monkeypatch)
    marks["drop_lips"][0, 0] = .60
    p.grid.project_depth(np.array([.15, 0., 0.]), marks, marks)
    assert step(1.).w == 0
    assert p.floor_view is None and p.grid.drops.any()


@pytest.mark.parametrize("case", ["straight", "stale", "too_far", "off_path", "sweep", "gone"])
def test_skip_unhelpful_or_unavailable_lip_view(monkeypatch, case):
    p, marks, patch, step = staged_lip(monkeypatch)
    if case == "straight":
        for t in (.92, .94, .96):
            p.front.observe(t, np.zeros_like(patch), -.8, .1, x=.66)
    elif case == "too_far":
        marks["drop_lips"][0, 0] += .3
    elif case == "off_path":
        p.goal = (2., -1.2)
    elif case == "sweep":
        marks["objects"] = np.array([[.25, .20]])
    elif case == "gone":
        assert step(1.).w > 0
        marks["drop_lips"] = np.empty((0, 2))
    assert step(1.4 if case == "stale" else 1.1).w == 0
    assert p.floor_view is None


@pytest.mark.parametrize("case", ["withdrawn", "kept", "absent", "staging", "side", "repeat"])
def test_only_confirmed_lip_withdrawal_allows_a_distinct_strip_review(monkeypatch, case):
    p, marks, patch, step = staged_lip(monkeypatch)
    assert step(1.).w > 0 and p.lip_view is not None
    p.frontier = case == "staging"
    p.route = np.array([[0., 0.], p.goal])
    if case != "kept":
        marks["drop_lips"] = np.empty((0, 2))
    if case == "absent":
        del marks["drop_lips"]
    if case == "side":
        p.floor_side = 1
    if case == "repeat":
        p.strip_origin = p.pose[:2].copy()
    patch[7:9] = -1
    for t in (1.1, 1.2, 1.3):
        p.front.observe(t, patch, -.8, .1, x=.66)
    assert (p.strip_view(1.31, np.empty((0, 2)), (), marks) is not None) == (case == "withdrawn")
    assert p.grid.drops.any() and p.floor_origin is not None


@pytest.mark.parametrize("side", [-1, 1])
def test_group_inspection_keeps_original_sources_and_deadline(monkeypatch, side):
    p, marks, _, step = staged_lip(monkeypatch, side)
    points = np.array([[.74, .18], [.75, .20], [.76, .22]]) * [1., side]
    marks["drop_lips"] = points
    assert step(1.).w*side > 0
    view = p.floor_view
    assert len(p.lip_view.focus) == len(p.lip_view.pending) == 3
    marks["drop_lips"] = points[2:0:-1]
    assert step(1.1, .1*side).w*side > 0
    assert len(p.lip_view.pending) == 2
    assert p.floor_view == view and p.grid.drops.any()
    marks["drop_lips"] = points + [.001, 0.]
    step(1.2, .2*side)
    assert p.floor_view is None and p.lip_retry is None and p.grid.drops.any()


@pytest.mark.parametrize("side", [-1, 1])
def test_lost_stage_inspects_visible_edge_in_place(monkeypatch, side):
    from rover_autonomy.one import pilot

    p, marks, _, step = staged_lip(monkeypatch, side)
    monkeypatch.setattr(pilot, "plan", lambda *a: (np.empty((0, 2)), True))
    v = step(1.)
    assert v.w*side > 0 and not v.x and not len(p.route)
    deadline = p.floor_view[2]
    assert step(1.1, side*.1).w*side > 0 and p.floor_view[2] == deadline
    marks["drop_lips"] += [.01, 0.]
    assert step(1.2, side*.2) == Twist()
    assert p.lip_view is None and p.floor_view is None and p.grid.drops.any()


@pytest.mark.parametrize("case", ["cleared", "old", "gap", "motion", "expired", "no_depth", "coasting"])
def test_only_completed_crossing_wait_counts_for_goal_search(monkeypatch, case):
    from rover_autonomy.one.motion import WalkingLine
    from rover_autonomy.one.pilot import GOAL_ROUTE_WAIT

    p, marks, _, _ = staged_lip(monkeypatch)
    p.grid.project_depth(p.pose, marks, marks)
    p.empty = 1.
    p.next_plan = 4.
    p.walking_lines = [WalkingLine(np.array([.55, .1]), np.array([0., -.35]),
                                   1. if case == "old" else 2.)]
    p.account_crossing_wait(2., .1, marks)
    assert p.yielded == 0.
    p.walking_lines = []
    if case == "motion":
        p.last = Twist(w=.1)
    if case == "coasting":
        p.people = [(np.array([.55, .1]), np.array([0., -.35]))]
    now = p.empty+GOAL_ROUTE_WAIT if case == "expired" else 2.1
    p.account_crossing_wait(now, .3 if case == "gap" else .1, None if case == "no_depth" else marks)
    assert p.empty == 1.
    assert p.yielded == pytest.approx(.1 if case == "cleared" else 0.)
    assert (p.next_plan == now) == (case == "cleared")


@pytest.mark.parametrize("case", ["turn", "forward", "gap", "new_goal", "still_crossing"])
def test_traffic_coast_preserves_only_time_already_stopped(monkeypatch, case):
    from rover_autonomy.one.motion import WalkingLine

    p, marks, _, _ = staged_lip(monkeypatch)
    p.grid.project_depth(p.pose, marks, marks)
    p.empty = 1.
    p.walking_lines = [WalkingLine(np.array([.55, .1]), np.array([0., -.35]), 1.2)]
    for i in range(6):
        p.account_crossing_wait(1.2+.1*i, .1, marks)
    if case != "still_crossing":
        p.walking_lines = []
    p.people = [(np.array([.55, -.4]), np.array([0., -.35]))]
    p.last = Twist(w=.1) if case == "turn" else Twist(x=.018)
    for i in range(3):
        p.account_crossing_wait(1.8+.1*i, .1, marks)
        assert p.yielded == 0.
    p.people, p.walking_lines = (), ()
    if case == "new_goal":
        p.command("goto", (2., -.52))
        assert p.pending_yield == 0.
    p.account_crossing_wait(2.1, .3 if case == "gap" else .1, marks)
    assert p.yielded == pytest.approx(.5 if case in ("turn", "forward") else 0.)
    assert p.pending_yield == 0.
    p.account_crossing_wait(2.2, .1, marks)
    assert p.yielded == pytest.approx(.5 if case in ("turn", "forward") else 0.)


@pytest.mark.parametrize("case", ["gain", "already", "beyond", "side", "missing", "hazard"])
def test_next_cell_requires_new_full_row_in_repeatable_bins(monkeypatch, case):
    p, _, patch, _ = staged_lip(monkeypatch, -1)
    edge = np.array([[[.84, .15], [.89, .15], [.94, .15], [.99, .15]]])
    if case == "already":
        edge[:, :, 0] -= .05
    if case == "beyond":
        edge[:, :, 0] += .05
    if case == "side":
        edge[0, 0, 1] = .31
    if case == "missing":
        patch[9, 2] = -1
    if case == "hazard":
        patch[8, 0] = 100
    p.front.observe(1., patch, -.8, .1, x=.66)
    assert p.front.enters_floor_view(edge) == (case == "gain")


def test_crossing_wait_is_capped_across_interruptions_and_reset_on_new_goal(monkeypatch):
    from rover_autonomy.one.motion import WalkingLine
    from rover_autonomy.one.pilot import GOAL_ROUTE_WAIT, LIP_VIEW_SECONDS

    p, marks, _, _ = staged_lip(monkeypatch)
    p.grid.project_depth(p.pose, marks, marks)
    p.empty = 1.
    for start in (1.1, 4.2):
        p.walking_lines = [WalkingLine(np.array([.55, .1]), np.array([0., -.35]), start)]
        for i in range(30):
            p.account_crossing_wait(start+i*.1, .1, marks)
        p.walking_lines = []
        p.account_crossing_wait(start+3., .1, marks)
    assert p.floor_search_deadline() == p.empty+GOAL_ROUTE_WAIT+LIP_VIEW_SECONDS
    p.command("goto", (2., -.52))
    assert p.yield_since is None and p.yielded == 0.


@pytest.mark.parametrize("case", ["clear", "new", "turn_blocked", "expired", "traffic", "reset"])
def test_crossing_interrupts_survey_without_consuming_view(monkeypatch, case):
    from rover_autonomy.one import pilot

    p, marks, patch, step = staged_lip(monkeypatch)
    monkeypatch.setattr(pilot, "plan", lambda *a: (np.empty((0, 2)), True))
    assert step(1.).w > 0
    started = p.empty
    monkeypatch.setattr(pilot, "anticipate",
                        lambda *a: [(np.array([.55, .1]), np.array([0., -.35]))])
    assert step(1.1) == Twist()
    assert p.floor_view is None and p.interrupted_lip is not None
    if case == "reset":
        p.command("goto", (2., -.52))
        assert p.interrupted_lip is None
        return
    if case != "traffic":
        monkeypatch.setattr(pilot, "anticipate", lambda *a: [])
    if case == "new":
        marks["drop_lips"] += [.01, 0.]
    if case == "turn_blocked":
        monkeypatch.setattr(p.front, "turn_clear", lambda *a, **kw: False)
    t = started+pilot.GOAL_ROUTE_WAIT if case == "expired" else 1.6
    for dt in (.25, .15, .05):
        p.front.observe(t-dt, patch, -.8, .1, x=.66)
    v = step(t)
    assert p.empty == started
    if case == "clear":
        assert v.w > 0 and not v.x and p.interrupted_lip is None
        assert p.floor_view[2] <= started+pilot.GOAL_ROUTE_WAIT
    else:
        assert v == Twist()
    if case == "new":
        assert p.interrupted_lip is None


@pytest.mark.parametrize("case", ["advance", "unknown", "traffic", "expired", "stale", "blank", "blocked", "far"])
def test_lost_stage_needs_measured_step_to_a_useful_view(monkeypatch, case):
    from rover_autonomy.one import pilot

    p, marks, patch, step = staged_lip(monkeypatch)
    monkeypatch.setattr(pilot, "plan", lambda *a: (np.empty((0, 2)), True))
    p.grid.evidence.fill(-6)
    p.next_map = 2.
    p.goal = (2., .40)
    marks["drop_lips"] = np.array([[.91 if case == "far" else .86, .20]])
    if case == "unknown":
        p.grid.evidence[tuple(cell([.4, 0.]))] = 0
    if case == "blocked":
        marks["objects"] = np.array([[.46, .06]])
    if case == "traffic":
        p.tracks = [Track(np.array([.8, .3]), np.array([-.2, 0.]), .55, 6)]
        monkeypatch.setattr(pilot, "track_clusters", lambda *a: p.tracks)
    if case == "expired":
        p.empty = 1.-pilot.GOAL_ROUTE_WAIT
    if case == "blank":
        for t in (.91, .94, .97):
            p.front.observe(t, np.full_like(patch, -1), -.8, .1, x=.66)
    v = step(1.5 if case == "stale" else 1.)
    assert not len(p.route) and p.grid.drops.any()
    if case == "advance":
        assert 0 < v.x <= 2*pilot.RES/p.front.horizon and not v.w
    else:
        assert v == Twist()


@pytest.mark.parametrize("case", ["clear", "blank", "hazard", "traffic", "unchanged", "expired", "new"])
def test_partial_survey_recovery_without_a_route(monkeypatch, case):
    from rover_autonomy.one import pilot

    p, marks, patch, step = staged_lip(monkeypatch)
    monkeypatch.setattr(pilot, "plan", lambda *a: (np.empty((0, 2)), True))
    p.grid.evidence.fill(-6)
    p.next_map = 4.
    marks["drop_lips"] = np.array([[.74, .18], [.75, .20], [.76, .22]])
    assert step(1.).w > 0
    heading = p.floor_view[0]
    if case != "unchanged":
        marks["drop_lips"] = marks["drop_lips"][-1:]
    assert step(1.2, heading) == Twist()
    for t in (1.22, 1.26):
        p.front.observe(t, patch, -.8, .1, x=.66)
        assert step(t+.01, heading) == Twist()
    p.front.observe(1.35, patch, -.8, .1, x=.66)
    assert (step(1.36, heading).x > 0) == (case != "unchanged")
    if case == "unchanged":
        assert p.lip_retry is None
    else:
        deadline = p.lip_retry[1:]
    image = patch.copy()
    if case == "blank":
        image.fill(-1)
    if case == "hazard":
        image[7, 0] = 100
    if case == "traffic":
        p.tracks = [Track(np.array([.6, .1]), np.array([-.25, 0.]), 1.4, 8)]
        monkeypatch.setattr(pilot, "track_clusters", lambda *a: p.tracks)
    if case == "new":
        marks["drop_lips"] = np.array([[.76, .22], [.75, .20]])
    if case == "expired":
        p.empty = 1.46-pilot.GOAL_ROUTE_WAIT
    p.front.observe(1.45, image, -.8, .1, x=.66)
    v = step(1.46, heading)
    if case == "clear":
        assert 0 < v.x <= pilot.RES/p.front.horizon
    else:
        assert v == Twist()
    if case == "blank":
        for t in (1.55, 1.65, 1.75):
            p.front.observe(t, patch, -.8, .1, x=.66)
            assert (step(t+.01, heading).x > 0) == (t == 1.75)
            assert p.lip_retry[1:] == deadline
    assert not len(p.route) and p.grid.drops.any()


@pytest.mark.parametrize("case", ["clear", "traffic", "unknown", "stage"])
def test_metric_last_leg_requires_a_clear_direct_strip(monkeypatch, case):
    p, _, _, _ = staged_lip(monkeypatch)
    p.goal = (1.4, .18)
    p.route = np.array([[0., 0.], [.5, 0.], [1.4, .2]])
    p.frontier = case == "stage"
    p.grid.evidence.fill(-6)
    if case == "unknown":
        p.grid.evidence[tuple(cell([.9, .15]))] = 0
    if case == "traffic":
        p.traffic[(0, 0)] = np.zeros(2), 1.
    v = p.follow(np.zeros(2))
    assert v.x > 0
    assert (v.w > 0) == (case == "clear")


@pytest.mark.parametrize("elapsed,progress,retry", [(.4, .02, False), (1., .005, False), (1., .02, True)])
def test_partial_progress_reaims_near_end_of_departure(monkeypatch, elapsed, progress, retry):
    from rover_autonomy.one import pilot

    p, marks, patch, step = staged_lip(monkeypatch)
    monkeypatch.setattr(pilot, "plan", lambda *a: (np.empty((0, 2)), True))
    marks["drop_lips"] = np.array([[.74, .18], [.75, .20], [.76, .22], [.77, .24]])
    assert step(1.).w > 0
    t = 1.4
    p.lip_retry = p.lip_view, t+2.-elapsed, t+4.-elapsed
    p.floor_view = p.lip_view = None
    p.floor_origin = np.array([-progress, 0.])
    marks["drop_lips"] = marks["drop_lips"][1:]
    for dt in (.25, .15, .05):
        p.front.observe(t-dt, patch, -.8, .1, x=.66)
    monkeypatch.setattr(p.front, "floor_angles",
                        lambda rows, tol: [(.31, 0), (.39, 0)] if len(rows) == 1 else [(.21, 0)])
    v = step(t)
    assert (v.w > 0) == retry
    if retry:
        assert p.floor_view[0] == pytest.approx(.39)
        assert p.lip_retry is None and not v.x


@pytest.mark.parametrize("case", ["resume", "paused", "no_progress", "brief", "uninterrupted", "positive"])
def test_completed_crossing_rechecks_last_lip_across_release_band(monkeypatch, case):
    from rover_autonomy.one import pilot

    p, marks, patch, step = staged_lip(monkeypatch)
    monkeypatch.setattr(pilot, "plan", lambda *a: (np.empty((0, 2)), True))
    assert step(1.).w > 0
    ids, _ = p.grid.depth_anchors["drop_lips"]
    pending = frozenset(ids)
    focus = pending if case == "no_progress" else pending | {complex(.73, .18)}
    p.interrupted_lip = pilot.LipSurvey(focus, pending, pending, tuple(marks["drop_lips"][0]), .27)
    p.yielded = 0. if case in ("brief", "uninterrupted") else .3
    if case == "uninterrupted":
        p.interrupted_lip = None
    if case == "paused":
        p.tracks = [Track(np.array([.6, .5]), np.zeros(2), 1.5, 42, 1.)]
    if case == "positive":
        patch[10, 2] = 100
    for t in (1.2, 1.3, 1.4):
        p.front.observe(t, patch, -.8, .1, x=.66)
    monkeypatch.setattr(p.front, "floor_angles",
                        lambda a, tol: [(.38, 0)] if a.shape[1] == 12 else [(.24, 0)])
    monkeypatch.setattr(p.front, "turn_clear", lambda *a, **kw: True)
    deadline = p.floor_search_deadline()
    angle, _ = p.approach_view(1.5, (), ())
    assert angle == (.38 if case in ("resume", "brief") else .24)
    assert p.floor_search_deadline() == deadline
    assert p.grid.drops.any()


@pytest.mark.parametrize("linked", [True, False])
def test_lost_survey_keeps_original_view_if_approach_unknown(monkeypatch, linked):
    from rover_autonomy.one import pilot

    p, marks, _, step = staged_lip(monkeypatch)
    monkeypatch.setattr(pilot, "plan", lambda *a: (np.empty((0, 2)), True))
    monkeypatch.setattr(pilot, "straight_connection", lambda *a: None)
    marks["drop_lips"] = np.array([[.74, .09+i*.05] for i in range(5 if linked else 1)])
    sizes = []

    def angles(points, tolerance):
        sizes.append(points.shape[1])
        return [(.3, 0)] if points.shape[1] == 4 else []

    monkeypatch.setattr(p.front, "floor_angles", angles)
    v = step(1.)
    assert v.w > 0 and not v.x
    assert (8 in sizes) == linked


@pytest.mark.parametrize("case", ["delayed", "timeout", "unrelated"])
def test_lost_survey_waits_for_fresh_frames_inside_original_budget(monkeypatch, case):
    from rover_autonomy.one import pilot

    p, marks, patch, step = staged_lip(monkeypatch)
    monkeypatch.setattr(pilot, "plan", lambda *a: (np.empty((0, 2)), True))
    p.grid.evidence.fill(-6)
    p.next_map = 4.
    marks["drop_lips"] = np.array([[.74, .18], [.75, .20], [.76, .22]])
    assert step(1.).w > 0
    heading, _, end = p.floor_view
    marks["drop_lips"] = marks["drop_lips"][-1:]
    assert step(1.2, heading) == Twist()
    assert p.floor_view[2] <= end
    for t in (1.4, 1.6, 1.8):
        p.front.observe(t, np.full_like(patch, -1), -.8, .1, x=.66)
        assert step(t+.01, heading) == Twist()
    assert p.floor_view is not None
    if case == "unrelated":
        marks["drop_lips"] = np.array([[.78, .19]])
    start = 2.5 if case == "timeout" else 1.9
    for i in range(3):
        t = start+.1*i
        p.front.observe(t, patch, -.8, .1, x=.66)
        assert (step(t+.01, heading).x > 0) == (case == "delayed" and i == 2)


def test_lip_survey_keeps_only_connected_cells_and_never_readmits_ids():
    from rover_autonomy.one.pilot import LipSurvey

    world = np.array([[.75, d] for d in (0., .06, .12, .18, .24, -.18, .30)])
    ids = world[:, 0] + 1j*world[:, 1]
    eligible = np.ones(len(ids), dtype=bool)
    group = np.arange(3)
    view = LipSurvey.start(ids, world, eligible, group, .27)
    assert view.focus == frozenset(ids[:3])
    assert view.pending == frozenset(ids[:5])
    remaining = view.update((ids[3:], world[3:]))
    assert remaining.pending == frozenset(ids[3:5])
    assert remaining.update((ids[2:], world[2:])) is None
    assert remaining.update((ids[5:], world[5:])) is None
    eligible[3] = False
    assert LipSurvey.start(ids, world, eligible, group, .27).pending == view.focus


@pytest.mark.parametrize("case", ["rear", "near", "returned"])
def test_lip_survey_separates_new_local_and_unrelated_sources(monkeypatch, case):
    p, marks, patch, step = staged_lip(monkeypatch)
    marks["drop_lips"] = np.array([[.74, .18], [.75, .20], [.76, .22]])
    assert step(1.).w > 0
    heading = p.floor_view[0]
    marks["drop_lips"] = np.array([[.76, .22], [-.93, .30], [.75, .20]])
    assert step(1.2, heading) == Twist()
    for t in (1.25, 1.35, 1.45):
        p.front.observe(t, patch, -.8, .1, x=.66)
    step(1.5, heading)
    survey, advance, until = p.lip_retry
    assert survey.pending == frozenset([.75+.20j, .76+.22j])
    marks["drop_lips"] = marks["drop_lips"][:2]
    if case != "rear":
        extra = [.74, .18] if case == "returned" else [.74, .181]
        marks["drop_lips"] = np.vstack((marks["drop_lips"], extra))
    p.grid.project_depth(p.pose, {k: rotate(v, -heading) for k, v in marks.items()}, marks)
    p.lip_departure(p.pose[:2], 1.51, False, marks)
    if case == "rear":
        updated, new_advance, new_until = p.lip_retry
        assert updated.pending == frozenset([.76+.22j])
        assert (new_advance, new_until) == (advance, until)
    else:
        assert p.lip_retry is None
    assert len(p.grid.depth_anchors["drop_lips"][0]) == len(marks["drop_lips"])


@pytest.mark.parametrize("case", ["partial", "unchanged", "traffic", "expired", "changed",
                                  "blocked", "no_depth", "lost_floor", "command"])
def test_partial_lip_departure_requires_progress_and_measured_exit(monkeypatch, case):
    from rover_autonomy.one import pilot

    p, marks, patch, step = staged_lip(monkeypatch)
    marks["drop_lips"] = np.array([[.74, .18], [.75, .20], [.76, .22]])
    assert step(1.).w > 0
    aim = p.floor_view[0]
    if case != "unchanged":
        marks["drop_lips"] = marks["drop_lips"][-1:]
    assert step(1.2, aim) == Twist() and p.lip_retry is None
    for t in (1.25, 1.35, 1.45):
        p.front.observe(t, patch, -.8, .1, x=.66)
    monkeypatch.setattr(pilot, "straight_connection", lambda *args: None if case == "blocked" else .27)
    v = step(1.5, aim)
    assert p.grid.drops.any()
    if case in ("unchanged", "blocked"):
        assert not v.x
        if case == "unchanged":
            assert p.lip_retry is None
        return
    assert 0 < v.x <= pilot.RES/p.front.horizon and not v.w
    xy = p.pose[:2]
    if case == "lost_floor":
        p.front.frames.clear()
    if case == "command":
        p.command("home")
    if case == "changed":
        marks["drop_lips"] += [.001, 0.]
        p.grid.project_depth(p.pose, {k: rotate(v, -aim) for k, v in marks.items()}, marks)
    request = p.lip_departure(xy, 5.6 if case == "expired" else 1.51,
                              case == "traffic", None if case == "no_depth" else marks)
    assert (request is not None) == (case == "partial")
    assert (p.lip_retry is not None) == (case in ("partial", "lost_floor"))
    if case == "lost_floor":
        for t in (1.6, 1.7, 1.8):
            p.front.observe(t, patch, -.8, .1, x=.66)
        assert p.front.clear(1.81)
        assert p.lip_departure(xy, 1.81, False, marks) is None


def test_floor_view_tracks_a_covered_source_and_avoids_partial_glances(monkeypatch):
    p, marks, _, _ = staged_lip(monkeypatch)
    direction = np.array(p.goal)/np.linalg.norm(p.goal)
    span = np.arange(4)[:, None]*.05*direction
    visible = marks["drop_lips"] + span
    blind = visible - [.18, 0.]
    options = p.front.floor_angles(np.stack([blind, visible, visible]), .04)
    assert options and all(index == 1 for _, index in options)
    assert not p.front.floor_angles(np.stack([blind, blind, visible]), .04)
    # A small advance through the current route puts the far sample
    # in view without a separate pivot.
    ahead = np.array([[.83, -.16]]) + np.arange(4)[:, None]*[.05, 0.]
    assert not p.front.floor_angles(ahead[None], .04)


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("flicker", [False, True])
def test_missing_centre_nominates_one_view_and_requires_new_ground(monkeypatch, side, flicker):
    p, marks, _, step = staged_lip(monkeypatch)
    marks["drop_lips"] = np.empty((0, 2))
    patch = np.full((16, 3), -1)
    patch[5:7] = 0
    patch[9, 0] = 0
    if side < 0:
        patch = patch[::-1]
    for i, t in enumerate((1., 1.1, 1.2)):
        image = patch.copy()
        if flicker and i:
            image[7, i-1] = 0
        p.front.observe(t, image, -.8, .1, x=.66)
    v = step(1.21)
    assert not v.x and side*v.w > 0
    heading = p.floor_view[0]
    assert step(1.4, heading) == Twist() and not p.front.frames
    for t in (1.5, 1.6, 1.7, 2., 2.1, 2.2):
        p.front.observe(t, patch, -.8, .1, x=.66)
        assert step(t+.01, heading) == Twist()
    assert p.floor_view is None
    for t in (2.3, 2.4, 2.5):
        p.front.observe(t, np.zeros_like(patch), -.8, .1, x=.66)
    assert step(2.51, heading).x > 0
    p.command("home")
    assert p.strip_origin is None


@pytest.mark.parametrize("reason", ["blank", "caution", "stale", "transient", "blocked", "delivery"])
def test_no_strip_inspection_without_a_fresh_useful_view(monkeypatch, reason):
    p, marks, _, step = staged_lip(monkeypatch)
    marks["drop_lips"] = np.empty((0, 2))
    patch = np.full((16, 3), -1)
    if reason != "blank":
        patch[5:7] = 0
    if reason == "caution":
        patch[9, 1] = 50
    if reason == "blocked":
        marks["objects"] = np.array([[.25, .20]])
    if reason == "delivery":
        p.delivery_ready = False
    for i, t in enumerate((1., 1.1, 1.2)):
        image = np.zeros_like(patch) if reason == "transient" and i == 0 else patch
        p.front.observe(t, image, -.8, .1, x=.66)
    assert step(1.6 if reason == "stale" else 1.21) == Twist()
    assert p.floor_view is None and p.strip_origin is None


@pytest.mark.parametrize("side", [-1, 1])
def test_missing_floor_still_allows_inspecting_a_retained_lip(monkeypatch, side):
    p, _, patch, step = staged_lip(monkeypatch, side)
    patch[7:9] = -1
    for t in (1., 1.1, 1.2):
        p.front.observe(t, patch, -.8, .1, x=.66)
    assert not p.front.clear(1.21)
    v = step(1.21)
    assert not v.x and side*v.w > 0 and p.lip_view is not None
    assert p.grid.drops.any()


@pytest.mark.parametrize("side", [-1, 1])
def test_withdrawal_replans_before_looking_along_new_route(monkeypatch, side):
    from rover_autonomy.one import pilot

    p, marks, _, step = staged_lip(monkeypatch)
    patch = np.full((16, 3), -1)
    patch[5:7] = 0
    if side > 0:
        patch = patch[::-1]
    p.front.observe(1., patch, -.8, .1, x=.66)
    step(1.01)
    assert p.frontier and p.next_plan > 1.3
    marks["drop_lips"] = np.empty((0, 2))
    path = np.array([[0., 0.], [.5, .06*side], p.goal])
    monkeypatch.setattr(pilot, "plan", lambda *args: (path, False))
    for t in (1.1, 1.2):
        p.front.observe(t, patch, -.8, .1, x=.66)
        v = step(t+.01)
    assert not p.frontier and p.strip_origin is not None
    assert not v.x and side*v.w > 0


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("change", ["partial", "stale", "clear", "blank", "lip", "blocked",
                                    "traffic", "drift", "frontier", "unknown"])
def test_partial_floor_may_extend_once_without_restarting_turn(monkeypatch, side, change):
    p, marks, patch, step = staged_lip(monkeypatch, side)
    marks["drop_lips"] = np.empty((0, 2))
    p.grid.evidence.fill(-6)
    p.goal = (2., 0.)
    p.route = np.array([[0., 0.], p.goal])
    p.strip_origin = np.zeros(2)
    p.strip_aim = side*.14
    p.floor_view = p.strip_aim, side, 2.
    patch[7:9] = -1
    if change == "clear":
        patch[:] = 0
    elif change == "blank":
        patch[:] = -1
    elif change == "lip":
        patch[6, 1] = 100
    elif change == "blocked":
        marks["objects"] = np.array([[.26, side*.19]])
    elif change == "traffic":
        p.depth_motion = ((np.array([.6, .1]), np.array([0., -.3])),)
    elif change == "drift":
        p.strip_origin[0] = -.1
    elif change == "frontier":
        p.frontier = True
    elif change == "unknown":
        p.next_map = 1.6
        p.grid.evidence[tuple(cell([.65, .1]))] = 0
    p.front.headings.clear()
    p.front.headings.append((1., p.strip_aim))
    p.front.observe(1.01 if change == "stale" else 1.2, patch, -.8, .1, x=.66)
    v = step(1.21, p.strip_aim)
    if change != "partial":
        assert not v.x and not v.w
        assert p.floor_view is None or not p.floor_view[1]
        return
    assert not v.x and v.w*side > 0
    heading, direction, end = p.floor_view
    assert side*heading > side*p.strip_aim and direction == side and end == 2.
    p.front.observe(1.5, patch, -.8, .1, x=.66)
    assert step(1.51, heading) == Twist()
    assert p.floor_view == (heading, 0, end) and not p.front.frames
    assert step(1.7, heading) == Twist() and p.departure is None


@pytest.mark.parametrize("change", ["same", "late", "frontier", "target", "stationary", "failed"])
def test_second_glance_needs_a_recent_success_and_progress(monkeypatch, change):
    from rover_autonomy.one.pilot import FloorDeparture

    p, marks, _, _ = staged_lip(monkeypatch)
    marks["drop_lips"] = np.empty((0, 2))
    p.grid.evidence.fill(-6)
    p.route = np.array([[0., 0.], [2., 0.]])
    p.frontier = change == "frontier"
    p.strip_origin = np.array([-.04 if change == "stationary" else -.18, 0.])
    if change != "failed":
        target = np.array([1., 0.]) if change == "target" else p.route[-1]
        p.last_strip_exit = FloorDeparture(p.strip_origin, target, .2, 1.1 if change == "late" else 2.)
    patch = np.full((16, 3), -1)
    patch[5:7] = 0
    for t in (1., 1.1, 1.2):
        p.front.observe(t, patch, -.8, .1, x=.66)
    view = p.strip_view(1.21, np.array([[.5, -.5], [.5, .5]]), ())
    assert (view is not None) == (change == "same")


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("case", ["aligned", "tangent", "blocked", "bearing"])
def test_opposed_small_headings_still_consider_a_measured_corridor(monkeypatch, side, case):
    from rover_autonomy.one import pilot

    p, _, _, _ = staged_lip(monkeypatch)
    p.frontier = False
    tangent = side*(.13 if case == "tangent" else .098)
    bearing = -side*(.13 if case == "bearing" else .098)
    p.route = np.array([[0., 0.], rotate([2., 0.], bearing)])
    patch = np.full((16, 3), -1)
    patch[5:7] = 0
    for t in (1., 1.1, 1.2):
        p.front.observe(t, patch, -.8, .1, x=.66)
    monkeypatch.setattr(p, "lookahead", lambda *args: rotate([.5, 0.], tangent))
    monkeypatch.setattr(pilot, "straight_connection", lambda *args: None if case == "blocked" else 2.)
    calls = []
    monkeypatch.setattr(p, "corridor_views", lambda *args: calls.append(args) or [])
    p.strip_view(1.21, np.array([[.5, -.5], [.5, .5]]), ())
    assert bool(calls) == (case == "aligned")


def recovered_strip(monkeypatch, previous=None):
    from rover_autonomy.one import pilot

    p, marks, _, step = staged_lip(monkeypatch)
    marks["drop_lips"] = np.empty((0, 2))
    p.goal = (2., 0.)
    path = np.array([[0., 0.], [.5, 0.], p.goal])
    monkeypatch.setattr(pilot, "plan", lambda *args: (path, False))
    p.grid.evidence.fill(-6)
    patch = np.full((16, 3), -1)
    patch[5:7] = 0
    patch[9, 0] = 0
    for t in (1., 1.1, 1.2):
        p.front.observe(t, patch, -.8, .1, x=.66)
    assert step(1.21).w > 0
    aim = p.floor_view[0]
    assert step(1.4, aim) == Twist()
    assert p.departure is None
    p.last_strip_exit = previous
    for t in (1.5, 1.6, 1.7):
        p.front.observe(t, np.zeros_like(patch), -.8, .1, x=.66)
    v = step(1.71, aim)
    assert v.x > 0 and abs(v.w) < 1.e-8
    assert p.departure is not None
    return p, step, aim


def test_recovered_floor_blends_back_into_pursuit(monkeypatch):
    from rover_autonomy.one.route import LOOKAHEAD

    p, _, yaw = recovered_strip(monkeypatch)
    ahead = rotate([LOOKAHEAD, 0.], yaw)
    point = np.array([LOOKAHEAD, 0.])
    middle = p.departure_point(.75*ahead, point)
    np.testing.assert_allclose(middle, (ahead+point)/2)
    np.testing.assert_array_equal(p.departure_point(1.01*ahead, point), point)
    assert p.departure is None


@pytest.mark.parametrize("reason", ["deadline", "goal", "detour", "wall", "unknown",
                                    "delivery", "command", "gap", "frontier"])
def test_recovered_exit_loses_its_authority_on_change(monkeypatch, reason):
    p, step, yaw = recovered_strip(monkeypatch)
    point = np.array([.47, 0.])
    if reason == "deadline":
        p.last_scan = p.departure.until
    elif reason == "goal":
        p.route[-1] += [0., .5]
    elif reason == "detour":
        point = np.array([0., .47])
    elif reason == "wall":
        p.grid.low[tuple(cell([.42, .10]))] = True
    elif reason == "unknown":
        p.grid.evidence[tuple(cell([.42, .10]))] = 0
    elif reason == "frontier":
        p.frontier = True
    elif reason == "command":
        p.command("home")
    elif reason == "delivery":
        p.delivery_ready = False
        step(1.81, yaw)
    elif reason == "gap":
        assert step(2.1, yaw) == Twist()
    if reason not in ("command", "gap", "delivery"):
        np.testing.assert_array_equal(p.departure_point(p.pose[:2], point), point)
    assert p.departure is None


@pytest.mark.parametrize("side", [-1, 1])
def test_corridor_view_prefers_room_to_rejoin(side):
    p = Pilot(.175)
    p.front = FrontView(.27, half_length=.255)
    hits = np.array([[.46, .40*side], [.46, -.48*side]])
    views = p.corridor_views(hits, 0., 0.)
    assert views and views[0]*side < 0
    assert not p.corridor_views(4*hits, 0., 0.)


def test_early_floor_recovery_allows_softer_return(monkeypatch):
    from rover_autonomy.one.route import LOOKAHEAD

    p, _, yaw = recovered_strip(monkeypatch)
    p.departure = p.departure._replace(margin=.12)
    ahead = rotate([LOOKAHEAD, 0.], yaw)
    mid = p.departure_point(.5*ahead, np.array([LOOKAHEAD, 0.]))
    assert 0 < mid[1] < ahead[1]


@pytest.mark.parametrize("change", ["same", "late", "far", "target", "narrow"])
def test_early_rejoin_uses_only_a_nearby_recent_exit(monkeypatch, change):
    from rover_autonomy.one.pilot import FloorDeparture, VIEW_TOLERANCE
    from rover_autonomy.one.route import LOOKAHEAD

    prior = FloorDeparture(np.array([-.35, 0.]), np.array([2., 0.]), -.2, .5)
    if change == "late":
        prior = prior._replace(until=-5.)
    if change == "far":
        prior = prior._replace(origin=np.array([-.8, 0.]))
    if change == "target":
        prior = prior._replace(target=np.array([1., 0.]))
    p, _, yaw = recovered_strip(monkeypatch, prior)
    assert bool(p.departure.repeated) == (change in ("same", "narrow"))
    margin = VIEW_TOLERANCE * (.25 if change == "narrow" else 1.)
    p.departure = p.departure._replace(margin=margin)
    ahead = rotate([LOOKAHEAD, 0.], yaw)
    aim = p.departure_point(.25*ahead, np.array([LOOKAHEAD, 0.]))
    if change == "same":
        assert 0 < aim[1] < ahead[1]
    else:
        np.testing.assert_allclose(aim, ahead)
    p.command("home")
    assert p.last_strip_exit is None


def test_tight_finish_requires_an_exact_goal_and_still_expires(monkeypatch):
    p = Pilot(.175)
    p.command("goto", (.021, 0.))
    p.front = FrontView(.27, half_length=.255)
    monkeypatch.setattr(p.front, "clear", lambda now: True)
    p.last = Twist(x=.02)
    rear = [[-.20, .36]]
    p.route = np.array([[0., 0.]])
    assert not p.finish_approach(p.goal, 1., rear, (), ())
    p.route = np.array([p.goal])
    assert p.finish_approach(p.goal, 1., rear, (), ())
    assert not p.finish_approach(p.goal, 2.5, rear, (), ())


def home_near_corner(monkeypatch):
    p = Pilot(.175, home=(.04, 0., 1.35))
    p.pose[:] = 0.
    p.front = FrontView(.27, half_length=.255)
    p.front.object_only = True
    p.command("home")
    p.grid.evidence.fill(-6)
    p.route = np.array([[.04, 0.]])
    p.last = Twist(x=.04)
    monkeypatch.setattr(p.front, "clear", lambda now: True)
    return p


def test_home_pivot_stays_inside_arrival_circle_and_rechecks(monkeypatch):
    p = home_near_corner(monkeypatch)
    for i, x in enumerate([0., .03, .05]):
        p.pose[0] = x
        rear = [[-.16-x, .35]]
        v = p.home_pivot_approach(1.+.2*i, rear, (), ())
        assert v is not None and v.x > 0 and v.y == v.w == 0.
        assert abs(x+v.x*p.front.horizon-p.goal[0]) < .065
    assert p.finish_started == 1.
    assert p.home_pivot_approach(1.5, rear, [[.42, .1]], ()) is None
    assert p.home_pivot_approach(2.5, rear, (), ()) is None
    p.pose[0] = .066
    assert p.home_pivot_approach(1.6, [[-.226, .35]], (), ()) is None


@pytest.mark.parametrize("block", ["stopped", "passed", "side", "unknown", "lip", "person",
                                   "aligned", "unclassified", "insufficient", "clear", "stale"])
def test_home_adjustment_needs_observed_room_and_active_leg(monkeypatch, block):
    p = home_near_corner(monkeypatch)
    rear = [[-.16, .35]]
    if block == "stopped":
        p.last = Twist()
    elif block == "passed":
        p.pose[0] = .045
        rear = [[-.205, .35]]
    elif block == "side":
        p.pose[1] = .02
    elif block == "unknown":
        p.grid.evidence[tuple(cell([.35, .15]))] = 0
    elif block == "lip":
        p.grid.drops[tuple(cell([.1, .4]))] = True
    elif block == "person":
        p.people = [object()]
    elif block == "aligned":
        p.goal = (.04, 0., .01)
    elif block == "unclassified":
        p.front.object_only = False
    elif block == "insufficient":
        rear = [[-.09, .35]]
    elif block == "clear":
        rear = [[-.16, .38]]
    elif block == "stale":
        monkeypatch.setattr(p.front, "clear", lambda now: False)
    assert p.home_pivot_approach(1., rear, (), ()) is None
    assert p.finish_started is None
