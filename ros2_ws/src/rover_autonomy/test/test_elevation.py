"""Independent wheel-reference, smooth grade and rolling measurement checks."""
import math

import numpy as np
import pytest

from rover_autonomy.depth_filter import DepthConfig, _classify, process, wheel_reference
from rover_autonomy.elevation import RollingElevation
from rover_autonomy.depth_pipeline import DepthPipeline


def pitch(degrees):
    c,s = np.cos(np.deg2rad(degrees)),np.sin(np.deg2rad(degrees))
    return np.array([[c,0.,s],[0.,1.,0.],[-s,0.,c]])


OPT = np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
EYE = np.array([.21,0.,.005])
CFG = DepthConfig(decimation=1)


@pytest.mark.parametrize("height,mark", [(.025,False),(.04,True),(.065,True),(.18,True)])
def test_no_floor_required_on_native_front_face(height,mark):
    width,height_px,f = 320,240,195.
    cx,cy = (width-1)/2,(height_px-1)/2
    v,u = np.mgrid[:height_px,:width]
    z = np.zeros((height_px,width),np.float32)
    distance = .78
    height_at_face = CFG.base_height+EYE[2]+distance*(cy-v)/f
    face = ((abs(distance*(u-cx)/f) <= .015) & (height_at_face>=0) & (height_at_face<=height))
    z[face] = distance
    extra = {}
    o,_,_,stats = process(z,(f,f,cx,cy),OPT,EYE,CFG,extra,
                          odom_pose=(np.eye(3),np.array([.1,-.3,.1])),elevation=RollingElevation(),stamp_s=1.)
    assert not stats["floor_model"]
    assert (len(o)>0) == mark


def test_wheel_plane_includes_camera_lever_arm_and_capture_attitude():
    R = pitch(-4.)
    n = R[2]
    p = wheel_reference(EYE,CFG,R)
    xy = np.array([[.1,-.13],[.8,.4]])
    z = (xy-EYE[:2])@p[:2]+p[2]
    np.testing.assert_allclose(np.column_stack((xy,z))@n, -CFG.base_height)


def test_coincident_floor_and_virtual_floor_cannot_supply_a_vertical_riser():
    samples = np.array([[.875+dx,.14,-CFG.base_height+h]
                        for dx in (0.,.0005,.001) for h in (-.10,0.)])
    prior = wheel_reference(EYE, CFG, pitch(-4.))
    unobserved = np.zeros(len(samples), bool)
    confirmed, raw, *_ = _classify(samples, EYE, CFG, prior, False, unobserved, unobserved)
    assert not len(raw) and not len(confirmed)


def test_four_centimetre_object_guarded_through_blind_approach_while_pose_is_reliable():
    pipeline = DepthPipeline(CFG)
    h, w, f = 120, 160, 98.
    v, u = np.mgrid[:h, :w]
    cx, cy = (w-1)/2, (h-1)/2
    camera_z = .68
    face_h = CFG.base_height + EYE[2] + camera_z*(cy-v)/f
    mask = (abs(camera_z*(u-cx)/f)<.035) & (face_h>=0.) & (face_h<=.04)
    raw = np.where(mask, camera_z, 0.).astype(np.float32)
    intr = (f,f,cx,cy)
    t = np.array([0.,0.,CFG.base_height])
    for i in range(4):
        d = pipeline.update(i*.1, raw, 1., intr, OPT, EYE, np.eye(3), t)
    assert len(d.obstacles) and pipeline.memory.single_view
    raw.fill(0.)
    t[0] = .57
    d = pipeline.update(1., raw, 1., intr, OPT, EYE, np.eye(3), t)
    assert len(d.guard) and len(d.collision) and len(pipeline.memory.snapshot())
    # Remaining stationary, or turning a small amount with no observations,
    # cannot withdraw the last metrically reliable witness.
    c, s = np.cos(.03), np.sin(.03)
    slight = np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
    d = pipeline.update(10., raw, 1., intr, OPT, EYE, slight, t)
    assert len(d.guard) and len(d.collision) and len(pipeline.memory.snapshot())
    # Half a revolution with blank depth exhausts the registration budget,
    # but the near object stays in both clouds and in the costmap snapshot.
    r = np.diag([-1.,-1.,1.])
    d = pipeline.update(12., raw, 1., intr, OPT, EYE, r, t)
    assert len(d.guard) and len(d.collision) and len(pipeline.memory.snapshot())
    assert d.stats["forward_floor_observed"] is False
    # Withdrawing the old XY at its deadline clears no floor cells.
    d = pipeline.update(12. + pipeline.memory.turn_hold_s, raw, 1., intr, OPT, EYE, r, t)
    assert not len(d.guard) and not len(d.collision) and not len(pipeline.memory.snapshot())
    assert not len(d.obstacles) and np.all(d.patch[0] == -1)


def test_only_consecutive_exposures_can_supply_historical_terrain():
    grid = RollingElevation(confirm_frames=3)
    center = np.array([0., 0., .1])
    patch = np.array([[.5, .2, .002], [.502, .201, .003]])
    for stamp, points in [(1., patch), (1.1, patch[:0]), (1.2, patch), (1.3, patch)]:
        grid.observe(points, center, stamp, CFG)
    grid.observe(patch[:0], center, 1.4, CFG)
    assert not grid.query(patch, CFG)[0].any()
    for stamp in (1.5, 1.6, 1.7):
        grid.observe(patch, center, stamp, CFG)
    grid.observe(patch[:0], center, 1.8, CFG)
    assert grid.query(patch, CFG)[0].all()


def test_cell_height_rolls_with_odometry_and_rejects_one_high_outlier():
    grid = RollingElevation()
    center = np.array([0.,0.,.10])
    x,y = .63,.12
    points = np.array([[x+.001*i,y,.020] for i in range(5)]+[[x,y,.90]])
    grid.observe(points,center,1.,CFG)
    key = tuple(grid._indices(np.array([[x,y]]))[0][0])
    assert grid.count[key] == 6 and grid.height[key] == pytest.approx(.02)
    old_height = grid.height.copy()
    grid.observe(points+.4,center,.9,CFG)
    np.testing.assert_equal(old_height,grid.height)
    center[0] = .25
    grid.observe(np.empty((0,3)),center,2.,CFG)
    shifted = tuple(grid._indices(np.array([[x,y]]))[0][0])
    assert shifted[0] == key[0]-5 and grid.height[shifted] == pytest.approx(.02)
    center[0] += 5.
    grid.observe(np.empty((0,3)),center,3.,CFG)
    assert not grid.count.any() and np.isnan(grid.height).all()


@pytest.mark.parametrize("degrees", [-8.,8.,15.])
def test_grade_and_roughness_use_measured_locations_in_each_grazing_row(degrees):
    grid = RollingElevation()
    xy = np.array([[x+dx,y,0.] for x in np.arange(.30,1.50,.053)
                   for y in np.arange(-.55,.56,.05) for dx in (.001,.002,.003)])
    xyz = xy.copy()
    xyz[:,2] = np.tan(np.deg2rad(degrees))*xy[:,0]
    grid.observe(xyz,np.array([0.,0.,.1]),1.,CFG)
    interior = (xyz[:,0]>.6)&(xyz[:,0]<1.1)&(abs(xyz[:,1])<.25)
    ij,_ = grid._indices(xyz[interior,:2])
    i,j = ij.T
    assert np.median(np.rad2deg(grid.grade[i,j])) == pytest.approx(abs(degrees),abs=.1)
    assert np.max(grid.roughness[i,j]) < 1e-3
    ground, steep = grid.query(xyz[interior],CFG)
    assert (ground.all(),steep.all()) == (abs(degrees) <= CFG.grade_limit_deg, abs(degrees)>CFG.grade_limit_deg)


def _surface(height):
    xy = np.array([[x+dx,y,0.] for x in np.arange(.30,1.50,.053)
                   for y in np.arange(-.55,.56,.05) for dx in (.001,.002,.003)])
    xy[:,2] = height(xy[:,0], xy[:,1])
    return xy


@pytest.mark.parametrize("degrees,caution", [(0.,False),(4.,False),(8.,True),(15.,False)])
def test_moderate_grades_cost_more_but_steep_ones_are_left_to_the_obstacle_path(degrees,caution):
    grid = RollingElevation()
    grid.observe(_surface(lambda x,y: np.tan(np.deg2rad(degrees))*x),np.array([0.,0.,.1]),1.,CFG)
    cells = grid.caution(CFG)
    assert (len(cells) > 20) == caution
    if degrees > CFG.grade_limit_deg:
        assert not len(cells) and grid.steep.any()


@pytest.mark.parametrize("riser,caution", [(.006,False),(.018,True)])
def test_a_low_board_edge_costs_more_without_blocking(riser,caution):
    grid = RollingElevation()
    grid.observe(_surface(lambda x,y: np.where(x>.9, riser, 0.)),np.array([0.,0.,.1]),1.,CFG)
    cells = grid.caution(CFG)
    near_edge = len(cells) and np.any(abs(cells[:,0]-.9) < .1)
    assert bool(near_edge) == caution
    if caution:
        assert np.all(abs(cells[:,0]-.9) < .35)     # the board edge band, not the whole floor


def test_caution_thresholds_reject_negative_values_and_an_empty_grid_has_none():
    with pytest.raises(ValueError):
        DepthConfig(caution_step_height=-.01)
    assert not len(RollingElevation().caution(CFG))
