import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from rover_core.swerve import Wheel
from rover_sim.terrain import ContactEpisodes, STEP_M, TerrainModel, Tumble
from rover_sim.world import World


PACKAGE = Path(__file__).resolve().parents[1]
GEOMETRY = dict(
    FL=(0.15, 0.12, 0.10), FR=(0.15, -0.12, -0.10),
    RL=(-0.15, 0.12, 0.10), RR=(-0.15, -0.12, -0.10),
)
WHEELS = [Wheel(name, *xyz) for name, xyz in GEOMETRY.items()]


def test_contact_rearms_after_actual_departure_from_the_patch():
    contacts = ContactEpisodes((.3, .28))
    tray = object()
    assert contacts.observe("low", tray, (3.0217, 2.4048, .0592))
    assert not contacts.observe(None, None, (3.0218, 2.4040, .0592))
    assert not contacts.observe("low", tray, (3.0218, 2.4040, .0592))
    assert not contacts.observe(None, None, (2.9705, 2.4005, .0610))
    assert contacts.observe("low", tray, (2.9705, 2.4005, .0610))
    assert contacts.steps == 3


def model(spec, axis="roll", wheels=WHEELS):
    return TerrainModel(World(spec), wheels, axis, (.30, .28), (.15, .13))


def advance(m, current, next_pose, inverted=False, clearance=.057):
    before = m.support(current, {}, inverted)
    return m.advance(before, next_pose, {}, inverted, clearance)


@pytest.mark.parametrize("axis,signs", [("roll", (1, -1)), ("pitch", (-1, 1))])
def test_contacts_follow_steering_and_inversion_before_world_rotation(axis, signs):
    m = model({"ramps": [[2., 3., 4., 4., 90., 0., .4]]}, axis)
    points = m.support((2., 3., math.pi/2), {"FL": math.pi/3}, True).contacts
    bx = signs[0] * (.15 - .10*math.sin(math.pi/3))
    by = signs[1] * (.12 + .10*math.cos(math.pi/3))
    np.testing.assert_allclose(points[0][:6], (bx, by, 2.-by, 3.+bx,
        math.pi/2 + math.atan2(signs[1]*math.sin(math.pi/3), signs[0]*math.cos(math.pi/3)), .20+.1*bx))
    assert len(points) == 4


def test_pitch_roll_and_sensor_surface_agree_on_the_same_rotated_ramp():
    m = model({"ramps": [[1., 1., 2., 2., 0., 0., .2]]})
    for yaw, expected in ((0., (0., -math.atan(.1))), (math.pi/2, (-math.atan(.1), 0.))):
        x, y = 1., 1.
        attitude = m.support((x, y, yaw), {}, False).attitude
        assert attitude.z == pytest.approx(.10)
        assert attitude[1:] == pytest.approx(expected)
        assert m.support((x, y, yaw), {}, True).attitude == pytest.approx(attitude)
        assert m.world.cast3d((x, y, .4), [[0., 0., -1.]], 2.)[0] == pytest.approx(.4 - attitude.z)


def test_single_raised_contact_twists_the_fit_without_penetration():
    m = model({"low": [[.15, .22, .10, .10, 0., .018]]})
    contacts, (z, roll, pitch) = m.support((0., 0., 0.), {}, False)
    assert [p.z for p in contacts] == [.018, 0, 0, 0]
    assert roll > 0 and pitch < 0
    for p in contacts:
        supported = z - math.tan(pitch)*p.bx + math.tan(roll)/math.cos(pitch)*p.by
        assert supported >= p.z - 1e-12


@pytest.mark.parametrize("height,expected", [(STEP_M, None), (STEP_M + .001, "low")])
def test_wheel_crosses_small_sill_but_hangs_on_large_step(height, expected):
    m = model({"low": [[.5, 0., 1., 2., 0., height]]})
    step = advance(m, (-.151, 0., 0.), (-.149, 0., 0.))
    assert step.hit == expected
    assert step.fall is None
    assert advance(m, (-.151, 0., 0.), (-.155, 0., 0.)).hit is None
    if expected is None:
        assert step.support.attitude.pitch == pytest.approx(-math.atan(height/.30))


def test_belly_hangs_on_a_block_between_the_wheels():
    m = model({"low": [[0., 0., .10, .10, 0., .07]]})
    step = advance(m, (-.06, 0., 0.), (-.049, 0., 0.))
    assert all(p.z == 0 for p in step.support.contacts)
    assert step.hit == "low" and step.fall is None
    assert step.hit_patch is m.world.raised_patches[0]


@pytest.mark.parametrize("yaw,grade,expected", [
    (0., 18., None), (0., 19., "grade"), (math.pi/2, 25., None), (math.pi/2, 26., "grade"),
])
def test_isaac_envelope_limits_steep_uphill_contacts(yaw, grade, expected):
    m = model({"ramps": [[1., 0., 2., 2., 0., 0., 2*math.tan(math.radians(grade))]]})
    assert advance(m, (.40, 0., yaw), (.402, 0., yaw)).hit == expected


def test_drop_height_threshold_and_lower_floor_ray_cast():
    for depth, cause in ((.29, None), (.30, "drop_edge")):
        m = model({"drops": [[1., 0., 2., 2., 0., depth]]})
        step = advance(m, (-.001, 0., 0.), (.001, 0., 0.))
        assert (step.fall.cause if step.fall else None) == cause
        if not step.fall:
            assert step.support.attitude.pitch > 0
            continue
        landing = step.fall.landing
        height = m.support(landing, {}, True).attitude.z
        assert height == pytest.approx(-depth)
        ranges = m.world.cast3d((landing[0], landing[1], height + .10), [[0., 0., -1.], [1., 0., 0.]], 4.)
        assert ranges == pytest.approx((.10, 2. - landing[0]))
        assert advance(m, landing, (landing[0] + .01, 0., 0.), True).fall is None


def test_one_unsupported_wheel_does_not_flip_or_block_retreat():
    m = model({"drops": [[1., 0., 2., 2., 0., .32]]})
    yaw = math.pi/4
    first_wheel = advance(m, (-.27, 0., yaw), (-.25, 0., yaw))
    assert sum(p.z < 0 for p in first_wheel.support.contacts) == 1
    assert first_wheel.fall is None and first_wheel.hit is None
    assert first_wheel.support.attitude == (0., 0., 0.)
    retreat = advance(m, (-.25, 0., yaw), (-.27, 0., yaw))
    assert retreat.hit is None and retreat.fall is None


@pytest.mark.parametrize(("yaw", "edge"), [(0., [1., 0., 2., 2., 0., .32]),
                                          (math.pi/2, [0., 1., 2., 2., 90., .32])])
def test_rotated_drop_releases_inverted_rover_back_to_upright(yaw, edge):
    m = model({"drops": [edge]})
    facing = math.cos(yaw), math.sin(yaw)
    start = (-.01*facing[0], -.01*facing[1], yaw)
    next_pose = (.01*facing[0], .01*facing[1], yaw)
    step = advance(m, start, next_pose, True)
    assert step.fall.cause == "drop_edge"
    before = m.support(start, {}, True).attitude
    after = m.support(step.fall.landing, {}, False).attitude
    fall = Tumble(0., 2., next_pose, step.fall.landing, before, after, math.pi)
    mid_pose, mid_attitude, angle, landed = fall.at(1.)
    assert mid_pose[:2] == pytest.approx(tuple((a+b)/2 for a, b in zip(next_pose, step.fall.landing))[:2])
    assert mid_attitude.z == pytest.approx(-.16)
    assert abs(math.cos(angle)) < 1e-9 and not landed
    assert fall.at(2.) == (step.fall.landing, after, 2*math.pi, True)


def test_static_pitch_tip_threshold_for_a_shallow_drop_with_short_wheelbase():
    wheels = [Wheel(w.name, math.copysign(.04, w.x), w.y, w.offset) for w in WHEELS]
    m = model({"drops": [[1., 0., 2., 2., 0., .24]]}, wheels=wheels)
    step = advance(m, (-.041, 0., 0.), (-.039, 0., 0.))
    assert math.degrees(step.support.attitude.pitch) > 68
    assert step.fall.cause == "tip_angle"


def test_scored_drop_world_lands_once_and_leaves_room_to_continue_inverted():
    spec = yaml.safe_load((PACKAGE / "worlds/drop_edge.yaml").read_text())
    m = model(spec)
    start = m.world.start
    pose = start
    support = m.support(pose, {}, False)
    falls = []
    inverted = False
    while pose[0] < m.world.size[0] - .40:
        pose = (pose[0] + .003, pose[1], pose[2])
        step = m.advance(support, pose, {}, inverted, .057)
        if step.fall:
            falls.append(step.fall)
            assert step.hit == "drop"
            inverted = not inverted
            pose = step.fall.landing
            support = m.support(pose, {}, inverted)
        else:
            assert step.hit is None
            support = step.support
    assert inverted and len(falls) == 1
    assert falls[0].depth == pytest.approx(.32)
    assert pose[0] - falls[0].landing[0] >= .30
    assert support.attitude == (-.32, 0., 0.)


def test_scored_ramp_world_allows_full_rough_crossing_on_either_face():
    spec = yaml.safe_load((PACKAGE / "worlds/rough_ramp.yaml").read_text())
    m = model(spec)
    for inverted in (False, True):
        x, y, yaw = m.world.start
        support = m.support((x, y, yaw), {}, inverted)
        peak_roll = peak_pitch = peak_z = 0.
        for next_x in np.arange(x + .003, 6.61, .003):
            step = m.advance(support, (next_x, y, yaw), {}, inverted, .057)
            assert step.hit is None and step.fall is None
            support = step.support
            z, roll, pitch = support.attitude
            peak_z = max(peak_z, z)
            peak_roll = max(peak_roll, abs(roll))
            peak_pitch = max(peak_pitch, abs(pitch))
        assert peak_z > .175 and peak_roll > .01
        assert peak_pitch == pytest.approx(math.atan(.14))
        assert support.attitude == (0., 0., 0.)
