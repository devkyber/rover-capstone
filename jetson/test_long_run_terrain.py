"""CPU regression cases. Underlay terrain integration runs in the field environment."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest
from long_run_terrain import LiftEvidence, TerrainHistory, speed_scale


def test_pickup_needs_overlapping_still_wheels_and_sustained_transverse_rotation():
    lift = LiftEvidence()
    for i in range(180):
        t = i/50
        lift.wheels(t, [.2 if i < 50 else 0.]*4)
        seen = lift.update(t, .7 if i < 50 or i >= 120 else .01, .02)
        if i < 135:
            assert not seen
    assert seen
    assert not lift.update(5., 1., .5)


def test_persistent_marks_require_matching_odom_and_drop_confirmation():
    history = TerrainHistory()
    cfg = NS(terrain_half_width=.28)
    def step(t, d, confirmed=True):
        hazard = NS(kind="drop", hazard_x=d, edge_y=(-.1, .1), floor_observed=False)
        return history.update(t, hazard, (2., 3., math.pi/2), cfg, measured_drop=confirmed)
    assert not step(.1, .7)[1] and not step(.2, .7, False)[1]
    assert not step(.3, 1.)[1] and step(.4, 1.)[1]
    assert step(.4, 1.) is None
    assert not step(1., .6)[1]
    assert all(abs(y-4.) < .001 for x, y in history.edges.values())


@pytest.mark.parametrize('degrees,kind', [(5,'ramp'),(-5,'ramp'),(8,'ramp'),(-8,'ramp'),
                                          (14,'steep_grade'), (-14,'drop'), (99,'riser'),
                                          (-99,'drop'), (0,'clear')])
def test_measured_grade_and_steps(degrees, kind):
    terrain = pytest.importorskip('rover_autonomy.terrain')
    cfg = terrain.TerrainConfig()
    x,y = np.meshgrid(np.arange(.205,1.795,.01),np.arange(-.27,.28,.02))
    start = np.maximum(x-.60,0)
    z = (np.tan(math.radians(degrees))*start if abs(degrees)<90
         else np.sign(degrees)*.12*np.floor(start/.26))
    points = np.stack([x,y,z-.1],axis=2).reshape(-1,3)
    obs = terrain.TerrainObserver(cfg)
    history = TerrainHistory()
    for i in range(3):
        state,_,_ = obs.update(points,np.array([.1,0,.19]),.1,(np.eye(3),np.zeros(3)))
        assert state.kind == kind
        report,_ = history.update(i*.1, state, (0.,0.,0.), cfg, measured_drop=True)
        assert report['confirmed'] == (kind=='ramp' and i==2)
    assert bool(history.edges) == (kind in ('drop','steep_grade'))
    assert bool(history.risers) == (kind == 'riser')
    if kind == 'ramp':
        assert report['grade']*degrees > 0
        assert report['ramp']
        release = terrain.TerrainRelease()
        args = (.2, .06, .1), cfg, None, release
        scale = speed_scale(report, .25, *args)
        assert 0 < scale < 1 and scale*math.hypot(.2,.06) <= cfg.terrain_ramp_speed
        assert speed_scale(report, .7, *args) == 0
        assert speed_scale(dict(report, support=False), .3, *args) == 0
        for j in range(4):
            r,_ = history.update(.3+j*.1,terrain.Terrain("clear",True),(0.,0.,0.),cfg,measured_drop=False)
            assert r['ramp'] == (j < 3)
        assert 0 < speed_scale(r, .6, *args) < 1


def test_sparse_descent_rejects_missing_track_recess_step_and_excess_grade():
    from long_run_terrain import sparse_descent
    cfg = NS(terrain_half_width=.28,terrain_range=1.85,terrain_max_ramp_deg=10.)
    x,y = np.meshgrid(np.linspace(.61,1.5,10), np.linspace(-.27,.27,18))
    z = -.1-(x-.6)*.11
    points = np.stack((x,y,z),axis=2).reshape(-1,3)
    assert sparse_descent(points,.1,cfg)
    assert not sparse_descent(points[points[:,1]<.15],.1,cfg)
    assert not sparse_descent(points[[*range(3),*range(8,10)]],.1,cfg)
    assert not sparse_descent(points+np.c_[np.zeros((len(points),2)), -.1*(points[:,0]-.6)],.1,cfg)
    points[37,2] -= .04
    assert not sparse_descent(points,.1,cfg)


def test_blind_lip_expires_without_erasing_physical_riser():
    cfg = NS(terrain_half_width=.28)
    h = TerrainHistory()
    for i,kind in enumerate(["riser","riser","unobserved_edge","unobserved_edge"]):
        state = NS(kind=kind, hazard_x=.8, edge_y=(), floor_observed=False)
        h.update(i*.1, state, (0.,0.,0.), cfg, measured_drop=False)
    assert h.risers and h.uncertain and h.snapshot()["edges"]
    _,changed = h.update(6.,NS(kind="clear",floor_observed=True,hazard_x=None), (0.,0.,0.), cfg, measured_drop=False)
    assert changed and not h.uncertain and h.risers and not h.snapshot()["edges"]
