"""Motion/vacancy evidence in odometry, with per-pixel occlusion and missing depth."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from rover_autonomy.retained_objects import OdometryYaw, RetainedObjects
from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.depth_pipeline import DepthPipeline, NearFieldMemory, ReobservationLease
from rover_autonomy.escape import free_distance
from rover_autonomy.reobservation import CameraView, memory_blockers, plan_view

INTR = (50., 50., 31., 30.)
I = np.eye(3)
ZERO = np.zeros(3)
OPT = np.array([[0.,0.,1.], [-1.,0.,0.], [0.,-1.,0.]])
CFG = SimpleNamespace(min_range=.4, max_range=3., noise_k=3., noise_coeff=.001, base_height=.1,
                      floor_band=.004, plane_height_tolerance=.006, grade_limit_deg=10.)
EMPTY_XY = np.empty((0, 2))
EMPTY_XYZ = np.empty((0, 3))


def step(memory, t, points=EMPTY_XYZ, z=0., base=ZERO, drops=EMPTY_XY,
         floor=EMPTY_XYZ, veto=EMPTY_XY, rotation=I, plane=(0., 0., -.1), lip_z=-.1,
         cfg=CFG, eye=ZERO):
    raw = np.broadcast_to(z, (61,63))
    extra = {"obstacle_points_base": points, "floor_points_base": floor, "support_veto": veto,
             "floor_plane": plane, "drop_candidates_base": np.column_stack((drops, np.full(len(drops), lip_z)))}
    memory.update(t, extra, points[:,:2], drops, raw, 1., INTR, cfg, rotation, base,
                  rotation @ OPT, base + rotation @ eye)


def yaw_rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def test_occluded_witness_stays_until_whole_volume_vacant_two_times():
    # Isolate optical vacancy from the uncertainty withdrawal tested below.
    mem = RetainedObjects(.05, config=DepthConfig(registration_error_m=10.))
    point = np.array([[1.02,.02,.0], [1.02,.02,.16]])
    step(mem, 0., point)
    key = next(iter(mem.cells))
    step(mem, .1, z=.7)
    step(mem, .2, z=np.nan)
    step(mem, .3, z=2., base=np.array([2.,0.,0.]))
    step(mem, 4., z=0.)
    assert len(mem.cells) == 1
    depth = np.full((61,63), 2.)
    depth[30,30] = 0.   # lower stored witness uncertain
    step(mem, 4.1, z=depth)
    step(mem, 4.2, z=depth)
    assert len(mem.cells) == 1
    step(mem, 4.3, z=2.)
    step(mem, 5., z=2.)  # gap too long for two consecutive captures
    assert len(mem.cells) == 1
    assert not mem.transient_keys(5.)
    step(mem, 5.1, z=2.)
    assert len(mem.snapshot()) == 0
    step(mem, 5.2, point)
    assert len(mem.snapshot()) == 1 and mem.transient_keys(5.2) == {key}
    deadline = 5.1 + mem.moving_timeout
    assert not mem.transient_keys(deadline)
    assert mem.expire(deadline) == 0 and not mem.recently_vacated


def test_drop_needs_contiguous_floor_across_the_recessed_side_in_two_captures():
    mem = RetainedObjects(.05, config=DepthConfig(registration_error_m=10.))
    drop = np.array([[.82,.12]])
    # On a raised landing, the original native upper height differs from the
    # nominal floor. A different pose later views this retained edge from behind.
    lip_z = -.075
    direction = drop[0]/np.linalg.norm(drop)
    side = np.array([-direction[1], direction[0]])
    samples = np.array([[*(drop[0]+along*direction+across*side), lip_z]
                        for along in (0., .05, .10) for across in (-.012, 0., .012)])
    step(mem, 0., drops=drop, lip_z=lip_z)
    for i in range(1,40):
        step(mem, i*.1, z=2.)
    assert len(mem.snapshot()) == 1
    for i, incomplete in enumerate((samples[:3], samples[:6], samples[[0,1,2,6,7,8]],
                                     samples - [0.,0.,.08],
                                     np.concatenate((samples, samples[7:8]-[0.,0.,.04])))):
        for dt in (0., .08):
            step(mem, 4.+i*.2+dt, floor=incomplete)
        assert len(mem.snapshot()) == 1
    # Current far-side return conflicts with a reflected or obstructed view.
    for t in (5., 5.1):
        step(mem, t, floor=samples, veto=samples[-1:, :2])
    assert len(mem.snapshot()) == 1 and not mem.withdrawn
    opposite = np.diag([-1., -1., 1.])
    base = np.array([1.50,.2,0.])
    local = (samples-base) @ opposite
    step(mem, 5.2, floor=local, base=base, rotation=opposite)
    step(mem, 5.2, floor=local, base=base, rotation=opposite)  # duplicate capture
    step(mem, 6., floor=local, base=base, rotation=opposite)  # initial vote expired
    assert len(mem.snapshot()) == 1
    mem.dirty = False
    step(mem, 6.1, floor=local, base=base, rotation=opposite)
    assert not len(mem.snapshot()) and mem.withdrawn and mem.dirty


def test_coherent_mirror_below_ground_cannot_withdraw_a_static_low_object():
    mem = RetainedObjects(.05)
    point = np.array([[1.02,.02,-.06]])
    step(mem, 0., point)
    for i in range(1,30):
        step(mem, i/10., z=2.8, plane=None if i%2 else (0.,0.,-.1))
    assert len(mem.cells) == 1
    # The actual plane gives an independent metric depth per pixel.
    rows,_ = np.mgrid[0:61,0:63]
    floor = np.where(rows > INTR[3], .10*INTR[1]/np.maximum(1,rows-INTR[3]), 0)
    step(mem, 3., z=floor)
    step(mem, 3.1, z=floor)
    assert not mem.cells


def test_ego_turn_and_translation_do_not_classify_a_static_obstacle_as_moving():
    mem = RetainedObjects(.05)
    world = np.array([[1.02,-.02,.1],[1.02,.02,.15]])
    for i in range(25):
        yaw = .02*i
        c,s = np.cos(yaw), np.sin(yaw)
        rot = np.array([[c,-s,0],[s,c,0],[0,0,1]])
        base = np.array([.015*i, .006*i, 0])
        step(mem, i*.1, (world-base)@rot, base=base, rotation=rot)
    assert len(mem.cells) == 2
    assert not mem.expiring and mem.expire(100.) == 0


def test_witnessed_displacement_flags_current_and_vacated_cells():
    mem = RetainedObjects(.05)
    step(mem, 0., z=1.5)
    for stamp, y in ((.1, .02), (.2, .12), (.3, .22)):
        point = np.array([[1.02, y, -.05]])
        optical = point[0] @ OPT
        u, v = np.rint(optical[:2] / optical[2] * INTR[:2] + INTR[2:]).astype(int)
        depth = np.full((61, 63), 1.5)
        depth[v-1:v+2, u-1:u+2] = optical[2]
        step(mem, stamp, point, z=depth)

    current = (20, 4)
    vacated = (20, 0)
    assert current in mem.cells and current in mem.expiring
    assert vacated not in mem.cells and vacated in mem.recently_vacated
    assert {current, vacated} <= mem.transient_keys(.3)
    assert not mem.transient_keys(.3 + mem.moving_timeout)


def test_provisional_far_object_and_drop_both_survive_a_complete_blackout():
    mem = RetainedObjects(.05)
    far = np.array([[2.25, .02, -.06]])
    lip = np.array([[2.25, .13]])
    for i in range(20):
        step(mem, i/10., far, drops=lip)
    step(mem, 3.6)
    assert len(mem.cells) == 1 and len(mem.drops) == 1 and not mem.withdrawn


def test_far_single_view_needs_two_positive_centres_and_no_contradicting_neighbour():
    mem = RetainedObjects(.05)
    fixed = np.array([[2.25, .02, .04], [2.25,.02,.16]])
    step(mem, 0., fixed)
    optical = fixed @ OPT
    uv = np.rint(optical[:,:2]/optical[:,2,None]*INTR[:2]+INTR[2:]).astype(int)
    raw = np.zeros((61,63))
    for u,v in uv:
        raw[v-1:v+2,u] = 2.85
        raw[v,u-1:u+2] = 2.85
    u,v = uv[0]
    for i, value in enumerate((0.,.80)):
        conflict = raw.copy()
        if value:
            conflict[v+1,u+1] = value    # conflicting neighbour
        else:
            conflict[v,u] = value        # no positive centre ray
        step(mem, .1+i*.2, z=conflict)
        step(mem, .2+i*.2, z=conflict)
        assert len(mem.cells) == 1
    step(mem,.5,z=raw)
    step(mem,.6,z=raw)
    assert not mem.cells and mem.withdrawn


def test_repeat_views_of_same_world_surface_persist_after_leaving_near_field():
    mem = RetainedObjects(.05)
    fixed = np.array([[2.25, .02, -.06]])
    step(mem, 0., fixed)
    base = np.array([0.,.32,0.])
    step(mem, 1., fixed-base, base=base)
    step(mem, 20.)
    assert len(mem.cells) == 1 and not mem.single_view


TRAY = np.array([[.42, .02, -.05]])
BEFORE_APPROACH = np.array([-.31, 0., 0.])
CAMERA_EYE = np.array([.21, 0., .005])
QUARTER_TURN = yaw_rotation(math.pi/2)


def approach_tray(memory, tray=TRAY, *, other_marks=EMPTY_XYZ):
    step(memory, 0., np.vstack((tray, other_marks))-BEFORE_APPROACH,
         base=BEFORE_APPROACH, cfg=memory.config, eye=CAMERA_EYE)
    step(memory, .1, cfg=memory.config, eye=CAMERA_EYE)


@pytest.mark.parametrize("turn_deg", [60, 90])
@pytest.mark.parametrize("distance, footprint_half", [(.35, (.21, .26)), (.42, (.26, .27))])
def test_near_tray_survives_turn_but_far_obstacle_is_withdrawn(distance, footprint_half, turn_deg):
    mem = NearFieldMemory(.05, footprint_half=footprint_half)
    tray = np.array([[distance, .02, -.05]])
    approach_tray(mem, tray, other_marks=[[.62, .02, -.05], [2.42, .02, -.05]])
    tray_key = min(mem.cells)
    assert tray_key in mem.cells and (48, 0) in mem.cells and not mem.turn_holds
    guard_before, keys_before = mem.guard(EMPTY_XY, I, ZERO, return_keys=True)

    for degrees in range(5, turn_deg + 1, 5):
        rotation = yaw_rotation(math.radians(degrees))
        mem.advance_without_camera(.1 + degrees/60., rotation, ZERO)
    assert tray_key in mem.turn_holds and (48, 0) not in mem.cells
    assert mem.withdrawn and len(mem.snapshot()) == 2
    (guard, guard_keys), (collision, collision_keys) = mem.clouds(EMPTY_XY, rotation, ZERO)
    np.testing.assert_array_equal(guard_keys, collision_keys)
    j = np.flatnonzero((collision_keys == tray_key).all(axis=1))[0]
    old = guard_before[(keys_before == tray_key).all(axis=1)][0]
    np.testing.assert_allclose(collision[j], (tray[:, :2] @ rotation[:2, :2])[0])
    assert np.isclose(np.linalg.norm(old) - np.linalg.norm(guard[j]), mem.voxel/4)
    if turn_deg == 90:
        # At a quarter turn the separating slide is sideways.
        assert free_distance(guard, math.pi/2, .32, .30, .04, .4, physical_half=(.302, .283)) == .4


def test_turn_cannot_hold_stale_marks_inside_footprint_but_keeps_fresh_depth():
    mem = NearFieldMemory(.05, footprint_half=(.21, .26))
    marks = np.array([[.02, -.08, -.05], [.02, .02, -.05], [.02, .12, -.05]])
    step(mem, 0., marks)
    assert len(mem.snapshot()) == len(marks)

    # One native return is confirmed again at the turn pose.
    fresh = marks[:1] @ QUARTER_TURN
    step(mem, .2, fresh, rotation=QUARTER_TURN)
    assert not mem.turn_holds and mem.withdrawn
    assert len(mem.snapshot()) == 1
    (guard, _), (collision, _) = mem.clouds(fresh[:, :2], QUARTER_TURN, ZERO)
    assert len(guard) == 1
    np.testing.assert_allclose(collision, fresh[:, :2])


def test_repeatable_floor_artefact_marks_while_fresh_but_cannot_enter_turn_hold():
    mem = NearFieldMemory(.05, footprint_half=(.21, .26))
    # A narrow band of returns 3–4 cm above nominal wheel height, seen
    # repeatedly from one viewpoint with no measured floor or upright face.
    points = np.array([[.42, .02, -.068], [.421, .02, -.060]]) - BEFORE_APPROACH
    for i in range(4):
        step(mem, i/10, points, base=BEFORE_APPROACH, cfg=mem.config, eye=CAMERA_EYE, plane=None)
    key = (8, 0)
    assert key in mem.current_keys
    assert all(len(cloud) == 1 for cloud, _ in mem.clouds(points[:, :2], I, BEFORE_APPROACH))

    step(mem, .4, cfg=mem.config, eye=CAMERA_EYE, plane=None)
    assert key in mem.cells and not mem.turn_holds
    mem.advance_without_camera(.5, QUARTER_TURN, ZERO)
    assert key not in mem.cells and not mem.turn_holds
    assert all(not len(cloud) for cloud, _ in mem.clouds(EMPTY_XY, QUARTER_TURN, ZERO))


def test_native_tray_face_can_enter_turn_hold_without_a_floor_fit():
    pipeline = DepthPipeline(DepthConfig(), footprint_half=(.21, .26))
    intr = (400., 400., 64., 48.)
    v, u = np.mgrid[:161, :129]
    distance = TRAY[0, 0] - BEFORE_APPROACH[0] - CAMERA_EYE[0]
    y = -(u-intr[2]) * distance/intr[0]
    z = CAMERA_EYE[2] - (v-intr[3]) * distance/intr[1]
    face = (y >= 0.) & (y <= .06) & (z >= -.10) & (z <= -.05)
    depth = np.where(face, round(distance*1000), 0).astype(np.uint16)
    for i in range(3):
        result = pipeline.update(i/10, depth, .001, intr, OPT, CAMERA_EYE, I, BEFORE_APPROACH)
    assert result.extra["floor_plane"] is None and len(result.obstacles)

    mem = pipeline.memory
    mem.advance_without_camera(.3, I, ZERO)
    mem.advance_without_camera(.4, QUARTER_TURN, ZERO)
    assert mem.turn_holds
    for cloud, keys in mem.clouds(EMPTY_XY, QUARTER_TURN, ZERO):
        assert len(cloud) and any(tuple(key) in mem.turn_holds for key in keys)


def test_corroborated_tray_top_can_enter_turn_hold_without_a_floor_fit():
    mem = NearFieldMemory(.05, footprint_half=(.21, .26))
    second_pose = BEFORE_APPROACH + np.array([0., .30, 0.])
    step(mem, 0., TRAY-BEFORE_APPROACH, base=BEFORE_APPROACH, cfg=mem.config,
         eye=CAMERA_EYE, plane=None)
    step(mem, 1., TRAY-second_pose, base=second_pose, cfg=mem.config, eye=CAMERA_EYE, plane=None)
    mem.advance_without_camera(1.1, I, ZERO)
    mem.advance_without_camera(1.2, QUARTER_TURN, ZERO)
    assert set(mem.turn_holds) == {(8, 0)}


@pytest.mark.parametrize("overlap_before_hold", [True, False])
def test_footprint_overlap_prevents_or_retires_hold_through_camera_gap(overlap_before_hold):
    mem = NearFieldMemory(.05, footprint_half=(.21, .26))
    marks = np.array([[.34, .02, -.05]])
    step(mem, 0., marks)
    covering = np.array([.18, 0., 0.])
    if overlap_before_hold:
        mem.advance_without_camera(.1, I, covering)
        assert len(mem.cells) == 1 and not mem.turn_holds
        mem.advance_without_camera(.2, QUARTER_TURN, ZERO)
    else:
        mem.advance_without_camera(.1, QUARTER_TURN, ZERO)
        assert len(mem.turn_holds) == 1
        mem.advance_without_camera(.2, QUARTER_TURN, covering)
    assert mem.withdrawn and not mem.turn_holds and not len(mem.snapshot())
    assert all(not len(points) for points, _ in mem.clouds(EMPTY_XY, QUARTER_TURN, covering))


def test_turn_held_tray_withdraws_after_leaving_protection_disk():
    mem = NearFieldMemory(.05)
    approach_tray(mem)
    step(mem, .2, rotation=QUARTER_TURN, cfg=mem.config, eye=CAMERA_EYE)
    assert len(mem.turn_holds) == 1
    away = np.array([0., mem.vacancy_radius + .05, 0.])
    assert np.linalg.norm(TRAY[0, :2]-away[:2]) < mem.collision_horizon_m
    mem.advance_without_camera(.3, QUARTER_TURN, away)
    assert not mem.turn_holds and not len(mem.snapshot()) and mem.withdrawn


def test_grazing_a_retained_shoe_does_not_count_as_driving_over_it():
    mem = NearFieldMemory(.05, footprint_half=(.21, .26))
    step(mem, 0., np.array([[.34, .02, -.05]]))
    key = (6, 0)
    mem.advance_without_camera(.1, I, np.array([.14, 0., 0.]))
    assert not mem.cells[key].passed_under_footprint
    mem.advance_without_camera(.2, QUARTER_TURN, ZERO)
    assert key in mem.turn_holds


def test_turn_held_tray_waits_for_two_vacancy_captures():
    mem = NearFieldMemory(.05)
    approach_tray(mem)
    step(mem, .2, rotation=QUARTER_TURN, cfg=mem.config, eye=CAMERA_EYE)
    step(mem, .3, z=.65, base=BEFORE_APPROACH, cfg=mem.config, eye=CAMERA_EYE)
    assert len(mem.turn_holds) == 1 and mem.cells[(8, 0)].vacancy_votes == 1
    step(mem, .4, z=.65, base=BEFORE_APPROACH, cfg=mem.config, eye=CAMERA_EYE)
    assert not mem.turn_holds and not len(mem.snapshot()) and mem.withdrawn


def test_turn_hold_deadline_does_not_renew_during_oscillation_or_blackout():
    mem = NearFieldMemory(.05)
    approach_tray(mem)
    step(mem, .2, rotation=QUARTER_TURN, cfg=mem.config, eye=CAMERA_EYE)
    deadline = .2 + mem.turn_hold_s
    for stamp, rotation in ((.3, I), (.4, QUARTER_TURN), (deadline-.1, I)):
        step(mem, stamp, rotation=rotation, cfg=mem.config, eye=CAMERA_EYE)
        assert mem.turn_holds == {(8, 0): deadline}
    assert mem.expire(deadline) == 1
    assert not mem.turn_holds and not len(mem.snapshot()) and mem.withdrawn
    assert not len(mem.guard(EMPTY_XY, I, ZERO, collision=True))


def test_turn_held_tray_can_be_excluded_for_an_inspection_slide():
    mem = NearFieldMemory(.05)
    tray = np.array([[.332, .02, -.05]])
    approach_tray(mem, tray)
    step(mem, .2, rotation=QUARTER_TURN, cfg=mem.config, eye=CAMERA_EYE)
    guard, keys = mem.guard(EMPTY_XY, QUARTER_TURN, ZERO, return_keys=True)
    collision = mem.guard(EMPTY_XY, QUARTER_TURN, ZERO, collision=True)
    candidates = mem.reobserve_candidates(keys, .2)
    assert candidates == {(6, 0)} and len(guard) == 1
    # A rotation hold can begin while the controller has no translation demand.
    centres = mem.snapshot()
    targets = memory_blockers(collision @ QUARTER_TURN[:2, :2].T, centres,
                              (0., 0., math.pi/2), np.array([[2., 0.]]),
                              np.array([.32, .30]), .04, mem.voxel)
    np.testing.assert_array_equal(targets, centres)
    local_targets = targets @ QUARTER_TURN[:2, :2]
    plan = plan_view(local_targets, np.vstack((collision, local_targets)),
                     CameraView((.21, 0.), 0., .45, .55), (.32, .30), .04,
                     (0., math.pi/2, math.pi, -math.pi/2))
    assert plan is not None and plan.distance > 0.
    lease = ReobservationLease()
    lease.request(.2, candidates)
    assert not lease.exclusions(.21, mem, candidates)
    mem.clear_scan(.22, np.array([2., 2., 2.]), -.01, .01, .05, 4., I, ZERO)
    assert lease.exclusions(.23, mem, candidates) == candidates
    assert len(mem.snapshot()) == 1
    step(mem, .25, tray-BEFORE_APPROACH, base=BEFORE_APPROACH, cfg=mem.config, eye=CAMERA_EYE)
    assert not mem.turn_holds and not mem.reobserve_candidates(keys, .25)


def test_round_trip_spends_registration_budget_and_refreshes_only_current_cells():
    mem = NearFieldMemory(.05)
    fixed = np.array([[.92,.02,.01], [.92,-.12,.02]])
    step(mem, 0., fixed, drops=np.array([[.93,.2]]))
    # End at the original pose after translating in both directions.
    away = np.array([.50,0.,0.])
    step(mem, 1., fixed[:1]-away, base=away)
    step(mem, 2., fixed[:1])
    assert list(mem.cells) == [(18,0)]
    assert not mem.drops and mem.withdrawn
    assert len(mem.guard(fixed[:1,:2], I, ZERO, collision=True)) == 1


def test_yaw_uncertainty_increases_with_range_and_integrates_wrapped_angles():
    yaw = np.pi-.03
    mem = RetainedObjects(.05)
    step(mem, 0., np.array([[.87,.02,0.],[2.42,.02,0.]]), rotation=yaw_rotation(yaw), cfg=mem.config)
    mem.advance_without_camera(1., yaw_rotation(yaw+.06), ZERO)
    assert len(mem.cells)==2 and np.isclose(mem.turn, .06)
    mem.advance_without_camera(2., yaw_rotation(yaw+.30), ZERO)
    assert len(mem.cells)==1
    assert np.linalg.norm(mem.snapshot()[0]) < 1
    mem.advance_without_camera(3., yaw_rotation(yaw), ZERO)
    mem.advance_without_camera(4., yaw_rotation(yaw-.1), ZERO)
    assert not mem.cells


def test_twist_yaw_uses_base_axes_on_either_face_and_observed_intervals_only():
    for roll in (.25, np.pi-.25):
        pitch = .31
        cr,sr,cp,sp = np.cos(roll/2),np.sin(roll/2),np.cos(pitch/2),np.sin(pitch/2)
        q = (cr*cp,sr*cp,cr*sp,-sr*sp)
        assert np.isclose(OdometryYaw.rate(q, .5*np.sin(roll)*np.cos(pitch),
                                          .5*np.cos(roll)*np.cos(pitch)), .5)
    assert OdometryYaw.rate((.707107,0.,.707107,0.),0.,1.) is None
    assert OdometryYaw.rate((1.,0.,0.,0.),0.,np.nan) is None
    trace = OdometryYaw()
    trace.add(1.,0.)
    trace.add(1.08,.8)
    trace.add(1.06,20.)  # delayed duplicate cannot alter the integral
    assert np.isclose(trace.at(1.04)[1], .008)
    assert np.isclose(trace.at(1.08)[1], .032)
    assert trace.at(.99) is None and trace.at(1.09) is None
    trace.add(1.25,.8)
    assert trace.at(1.18) is None and trace.at(1.25)[0] != trace.at(1.08)[0]
    trace.add(1.28,None)
    trace.add(1.3,.2)
    assert all(trace.at(t) is None for t in (1.27,1.28,1.29))


def test_twist_disagreement_expires_memory_but_preserves_current_returns():
    mem = RetainedObjects(.05)
    marks = np.array([[.72,.02,.01],[2.52,.02,.01],[2.52,.22,.01]])
    for t in np.arange(6)*.044:
        mem.twist_yaw.add(t,.40)
    step(mem,0.,marks)
    step(mem,.20,marks[2:])
    assert set(mem.cells) == {(14,0),(50,4)}


def test_unbracketed_twist_uses_range_fallback_with_same_near_field_budget():
    def kept(continuous):
        mem = RetainedObjects(.05)
        for t in ((0.,.05,.10,.15,.20) if continuous else (0.,.20)):
            mem.twist_yaw.add(t,0.)
        step(mem,0.,np.array([[1.52,.02,.01],[4.02,.02,.01]]))
        step(mem,.20,base=np.array([.24,0.,0.]))
        return set(mem.cells)
    assert kept(True) == {(30,0),(80,0)}
    assert kept(False) == {(30,0)}


def test_reobservation_lease_requires_fresh_laser_and_never_hides_live_or_drop_cells():
    mem = NearFieldMemory(.05)
    marks = np.array([[.92,.02,.01], [.92,.12,.01], [.92,.22,.01]])
    step(mem, 0., marks, drops=marks[2:,:2])
    keys = set(mem.cells)
    assert not mem.reobserve_candidates(keys, 0.)
    step(mem, .1)
    assert mem.reobserve_candidates(keys,.1) == {(18,0),(18,2)}
    request = ReobservationLease()
    request.request(.1,keys)
    def allowed(t):
        return request.exclusions(t,mem,mem.reobserve_candidates(keys,t))
    assert not allowed(.11)  # no fresh LiDAR
    angle = np.arctan2(.02,.92)
    mem.clear_scan(.12, np.array([np.inf,np.hypot(.92,.02),np.inf]), angle-.01,.01,.05,4.,I,ZERO)
    assert allowed(.13) == {(18,2)}
    step(mem, .15, marks[1:2])
    assert not allowed(.15)
    step(mem, .2)
    request.request(.25,keys)
    assert not allowed(.26)  # renewing cannot hide a re-confirmation
    request.request(.27, set())
    assert not allowed(.28)
    request.request(.4,keys)
    assert not allowed(.71)  # stale request and stale scan
    assert keys == set(mem.cells) and len(mem.snapshot())==3


def test_late_rgb_can_add_only_the_same_capture_native_cell():
    mem = RetainedObjects(.05)
    points = np.array([[1.02,.02,.12]])
    step(mem, 1.)
    mem.add_late(.8, points, points[:,:2], I, ZERO)
    mem.add_late(1., points, np.array([[2.01,.32]]), I, ZERO)
    assert not mem.cells
    mem.add_late(1., points, points[:,:2], I, ZERO)
    assert len(mem.cells) == 1

def test_tilted_floor_and_mirror_use_plane_height_at_the_offset_camera():
    mem = RetainedObjects(.05)
    a,b,c = .07,-.09,-.1
    eye = np.array([.24, -.13, .015])
    pitch = .025
    cp,sp = np.cos(pitch),np.sin(pitch)
    camera_R = np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]]) @ OPT
    rows,cols = np.mgrid[:61,:63]
    rays = np.stack(((cols-INTR[2])/INTR[0],(rows-INTR[3])/INTR[1],np.ones_like(cols)),axis=-1)
    normal_ray = rays @ camera_R.T @ np.array([-a,-b,1.])
    def image(surface_shift):
        with np.errstate(divide="ignore"):
            return np.where(normal_ray < 0, (c+surface_shift-eye[2])/normal_ray, 0.)
    p = (eye+.85*camera_R[:,2]).reshape(1,3)
    def capture(t, z, points=EMPTY_XYZ):
        evidence = {"obstacle_points_base":points,"floor_points_base":EMPTY_XYZ,"support_veto":EMPTY_XY,
                    "floor_plane":(a,b,c)}
        mem.update(t,evidence,points[:,:2],EMPTY_XY,z,1.,INTR,CFG,I,ZERO,camera_R,eye)
    capture(0.,np.zeros((61,63)),p)
    capture(.1,image(-.018))
    capture(.2,image(-.018))
    assert len(mem.cells) == 1
    capture(.3,image(0.))
    capture(.4,image(0.))
    assert not mem.cells

def test_prior_native_pose_distinguishes_arrival_from_revealed_background():
    points = np.array([[1.02,.02,.07], [1.02,.02,.14]])
    cell = (20, 0)
    for previous, expected in [(.65,-1), (2.7,1), (0.,0)]:
        mem = RetainedObjects(.05)
        step(mem, 0., z=previous)
        step(mem, .1, points=points)
        assert mem.cells[cell].prior_view == expected
        for i in range(2,14):
            step(mem, i/10., z=0.)
        assert len(mem.history) == 4


def test_near_drop_edge_is_held_through_a_turn_and_expires_at_the_deadline():
    mem = NearFieldMemory(.05)
    lip = np.array([[.45, .05]])
    step(mem, 0., drops=lip)
    assert len(mem.drops) == 1
    # A quarter turn in place spends the turn budget; the edge stays held.
    mem.advance_without_camera(.1, QUARTER_TURN, ZERO)
    assert len(mem.drops) == 1 and len(mem.drop_holds) == 1
    deadline = next(iter(mem.drop_holds.values()))
    mem.advance_without_camera(deadline - .05, I, ZERO)
    assert len(mem.drops) == 1
    mem.advance_without_camera(deadline + .05, QUARTER_TURN, ZERO)
    assert not mem.drops and not mem.drop_holds and mem.withdrawn


def test_corner_lip_survives_leaving_the_near_disk_and_returning():
    mem = NearFieldMemory(.05)
    step(mem, 0., drops=np.array([[.45, .05]]))
    snapshot = mem.drop_snapshot()
    mem.advance_without_camera(1., QUARTER_TURN, ZERO)
    deadline = next(iter(mem.drop_holds.values()))

    # Drive away around the blind side of the corner, then return to the lip.
    away = np.array([2.5, 0., 0.])
    mem.advance_without_camera(20., QUARTER_TURN, away)
    mem.advance_without_camera(50., I, ZERO)
    np.testing.assert_array_equal(mem.drop_snapshot(), snapshot)
    assert list(mem.drop_holds.values()) == [deadline]

    # A second leg spends the remaining travel allowance before the deadline.
    mem.advance_without_camera(51., I, away)
    assert not len(mem.drop_snapshot()) and not mem.drop_holds and mem.withdrawn


def test_new_view_of_a_held_drop_edge_re_anchors_it():
    mem = NearFieldMemory(.05)
    lip = np.array([[.45, .05]])
    step(mem, 0., drops=lip)
    mem.advance_without_camera(.1, QUARTER_TURN, ZERO)
    assert mem.drop_holds
    step(mem, .2, drops=lip)
    assert len(mem.drops) == 1 and not mem.drop_holds
