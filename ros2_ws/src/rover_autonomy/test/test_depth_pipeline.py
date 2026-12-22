from unittest.mock import Mock

import numpy as np

from rover_autonomy import depth_pipeline
from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.depth_pipeline import ConsecutiveSurfaces, DepthPipeline, NearFieldMemory
from rover_autonomy.drop_tracker import LIP_RANGE_BIN
from rover_autonomy.retained_objects import _Cell
from rover_autonomy.terrain import TerrainConfig, braking_limit, swept_limit


def test_swept_guard_detects_corner_entry_with_unchanged_side_gap():
    points = np.array([[.321, .29975]])
    cfg = TerrainConfig()
    assert swept_limit(points, .05, 0., 0., .32, .30, cfg, 0.) == 0.
    assert swept_limit(points, -.05, 0., 0., .32, .30, cfg, 0.) == 1.


def test_only_consecutive_world_registered_surfaces_confirm():
    tracker = ConsecutiveSurfaces(3, .05)
    r, t = np.eye(3), np.zeros(3)
    fixed = np.array([[1., .21, .065]])
    for frame in range(3):
        t[0] = .11 * frame
        native = np.vstack((fixed-t, [.8, -.3, .08]))
        accepted = tracker.update(.10*frame+.1, native, r, t)
        assert len(accepted) == (1 if frame == 2 else 0)
    np.testing.assert_allclose(accepted+t, fixed)
    tracker.update(.4, fixed[:0], r, t)
    assert not len(tracker.update(.5, native, r, t))
    assert not len(tracker.update(.6, native, None, None))
    assert not len(tracker.update(1.1, native, r, t))


def test_consecutive_lookup_preserves_duplicate_witnesses_in_input_order():
    tracker = ConsecutiveSurfaces(3, .05)
    rotation, translation = np.eye(3), np.zeros(3)
    prior = np.array([[.5, -.1, .07], [1., .1, .05]])
    assert not len(tracker.update(1.0, prior, rotation, translation))
    assert not len(tracker.update(1.1, prior, rotation, translation))
    current = np.array([[-.7, .1, .1], [1., .1, .05], [1.9, .1, .05],
                        [.5, -.1, .07], [1., .1, .05]])
    np.testing.assert_array_equal(tracker.update(1.2, current, rotation, translation), current[[1, 3, 4]])


def test_consecutive_lookup_never_aliases_a_voxel_outside_the_packed_range():
    tracker = ConsecutiveSurfaces(2, .0625)
    rotation, translation = np.eye(3), np.zeros(3)
    shift = 2**21 * tracker.voxel
    prior = np.array([[.75, -.25, .125], [-shift, .25, .125]])
    tracker.update(1., prior, rotation, translation)
    current = np.vstack((prior + [shift, 0, 0], prior))
    np.testing.assert_array_equal(tracker.update(1.1, current, rotation, translation), prior)


def test_global_low_marks_keep_only_confirmed_below_scan_static_cells_and_lips(monkeypatch):
    pipeline = DepthPipeline(DepthConfig())
    obstacle_points = np.array([[.62, .017, -.05], [.82, -.09, -.05], [.97, -.19, -.05],
                               [1.17, .02, -.05], [1.37, .019, .06], [1.57, .02, .13]])
    lip = np.array([[.71, .41, -.10]])
    empty = np.empty((0, 3))

    def process(_depth, _intr, _rotation, _origin, _cfg, extra, **_kwargs):
        # The vertical face straddles an XY voxel boundary at scan height.
        extra.update(obstacle_points_base=obstacle_points, drop_candidates_base=lip,
                     points_base=np.vstack((obstacle_points, [1.21, .02, .10])),
                     floor_plane=None, floor_points_base=empty, support_veto=empty[:, :2])
        return obstacle_points[:, :2], empty[:, :2], empty[:, :2], {}

    monkeypatch.setattr(depth_pipeline, "process", process)
    base_R = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    base_t = np.array([.13, .47, .10])
    transient = np.floor((obstacle_points[1:3] @ base_R.T + base_t)[:, :2] / pipeline.cfg.voxel).astype(int)
    monkeypatch.setattr(pipeline.memory, "transient_keys", lambda _stamp: set(map(tuple, transient)))
    plane = np.eye(3), np.array([0., 0., .0772])

    def capture(stamp, laser_pose):
        return pipeline.update(stamp, np.zeros((12, 12)), 1., (10., 10., 6., 6.),
                               np.eye(3), np.zeros(3), base_R, base_t, laser_pose=laser_pose)

    laser_tf = Mock(return_value=plane)
    assert not len(capture(1., laser_tf).low_marks)
    assert not len(capture(1.1, laser_tf).low_marks)
    laser_tf.assert_not_called()
    result = capture(1.2, laser_tf)
    laser_tf.assert_called_once_with()
    assert len(result.obstacles) == len(obstacle_points)
    assert len(pipeline.memory.cells) == len(obstacle_points)
    np.testing.assert_allclose(result.low_marks, np.vstack(([.625, .025], lip[:, :2])))
    np.testing.assert_allclose(capture(1.3, None).low_marks, lip[:, :2])
    inverted = np.diag([1., -1., -1.]), -plane[1]
    np.testing.assert_allclose(capture(1.4, inverted).low_marks, lip[:, :2])


def test_lidar_releases_only_the_depth_surface_in_its_plane():
    memory = NearFieldMemory(.05)
    rotation, origin = np.eye(3), np.array([0., 0., .18])
    for x, z in [(1.0, .18), (1.35, .065)]:
        k = (int(x/.05), 0)
        points = np.array([[x, 0., z-.004], [x, 0., z+.004]])
        memory.cells[k] = _Cell(points, (0, 0), 0., 0.)
        memory.tiles.setdefault(memory._tile(k), set()).add(k)
    memory.clear_scan(.1, np.zeros(121), -.6, .01, .1, 4., rotation, origin)
    past = np.full(121, 2.)
    memory.clear_scan(.2, past, -.6, .01, .1, 4., rotation, origin)
    assert len(memory.cells) == 2
    memory.clear_scan(.3, past, -.6, .01, .1, 4., rotation, origin)
    assert len(memory.cells) == 1
    near = memory.guard(np.empty((0, 2)), rotation, np.array([1., 0., .1]))
    assert len(near) == 1 and 0 < near[0, 0] < .45


def test_confirmed_lip_guard_uses_native_location_and_inward_margin_only_for_braking():
    memory = NearFieldMemory(.05)
    yaw = .39
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
    base = np.array([1.2,-.42,.1])
    native = rotation @ np.array([.255,.08,-.1]) + base
    key = tuple(np.floor(native[:2]/memory.voxel).astype(int))
    memory.drops[key] = native, np.array([c,s])
    mapped = memory.snapshot().copy()
    guard = memory.guard(np.array([[.255,.08]]), rotation, base)
    np.testing.assert_allclose(guard, [[.255-LIP_RANGE_BIN/2, .08]])
    measured, ids = memory.guard(np.array([[.255,.08]]), rotation, base,
                                 collision=True, return_keys=True)
    np.testing.assert_allclose(measured, [[.255,.08]])
    np.testing.assert_array_equal(ids, [key])
    np.testing.assert_array_equal(memory.snapshot(), mapped)
    cfg = TerrainConfig()
    assert swept_limit(measured, .25, 0., 0., .20, .16, cfg, 0.) > 0
    assert swept_limit(guard, .25, 0., 0., .20, .16, cfg, 0.) == 0
    assert swept_limit(guard, -.25, 0., 0., .20, .16, cfg, 0.) == 1


def test_depth_standoff_only_applies_along_the_commanded_braking_path():
    def scale(point, vx=0., vy=0., wz=0.):
        return swept_limit(np.array([point]), vx, vy, wz, .20, .16, TerrainConfig(), 0.)

    # A confirmed low surface in the reserve must stop even a crab at 5 mm/s.
    assert scale([0., .203], vy=.005) == 0.
    assert scale([0., .203], vy=-.005) == 1.
    assert scale([.20, .20], wz=.5) == 0.     # leading corner sweeps left
    assert scale([.20, .20], wz=-.5) == 1.
    assert scale([.28, .20], vx=.25) == 1.   # close side surface outside the path
    assert scale([.8, 0.], vx=.25) == 1.     # room for a full-speed stop


def test_update_interval_lowers_approach_speed_and_preserves_terminal_crawl():
    cfg, age = TerrainConfig(), .1
    lag = cfg.terrain_latency_s + age
    speed = braking_limit(.10, cfg, age)
    travel = speed * (lag + cfg.terrain_command_period_s) + speed**2/(2*cfg.terrain_brake_mps2)
    np.testing.assert_allclose(travel, .10 - .018)
    stop_at = .018 + .018*lag + .018**2/(2*cfg.terrain_brake_mps2)
    assert braking_limit(stop_at - .0001, cfg, age) == 0.
    assert 0. < braking_limit(stop_at + .0001, cfg, age) < .018


def test_obstacle_guard_uses_one_subvoxel_representative_without_changing_the_map():
    memory = NearFieldMemory(.05)
    native = np.array([[.289,0.,.01],[.293,.005,.07]])
    key = (5,0)
    memory.cells[key] = _Cell(native,(0,1),0.,0.)
    memory.tiles[memory._tile(key)] = {key}
    base = np.array([.014,0.,.10])
    mapped = memory.snapshot().copy()
    guard = memory.guard(np.array([[.275,.025]]),np.eye(3),base)
    np.testing.assert_allclose(guard, [[.236,0.]])
    measured = memory.guard(np.empty((0,2)),np.eye(3),base,collision=True)
    np.testing.assert_allclose(measured, [[.275,0.]])
    np.testing.assert_array_equal(memory.snapshot(),mapped)
    # A lip and obstacle in one measured cell cannot supply two votes.
    memory.drops[key] = (native[0],np.array([1.,0.]))
    assert len(memory.guard(np.array([[.275,.025]]),np.eye(3),base)) == 1
    # A side passage and a reversing motion are still outside the sweep.
    assert swept_limit(guard, -.25,0.,0.,.2,.16,TerrainConfig(),0.) == 1
    side = memory.guard(np.empty((0,2)),np.eye(3),np.array([.014,-.48,.10]))
    assert swept_limit(side, .25,0.,0.,.2,.16,TerrainConfig(),0.) == 1


def test_far_current_monitor_vote_uses_measured_witness_then_leaves_capture():
    memory = NearFieldMemory(.05)
    key = (45,9)
    point = np.array([[2.277,.474,.04],[2.279,.478,.10]])
    memory.cells[key] = _Cell(point,(0,2),1.,1.)
    memory.tiles[memory._tile(key)] = {key}
    memory.last_stamp, memory.current_keys = 1., {key}
    nominal = np.array([[2.275,.475]])
    cloud, ids = memory.guard(nominal,np.eye(3),np.zeros(3),collision=True,return_keys=True)
    np.testing.assert_allclose(cloud,point[:1,:2])
    np.testing.assert_array_equal(ids,[key])
    memory.last_stamp, memory.current_keys = 1.1, set()
    assert not len(memory.guard(nominal[:0],np.eye(3),np.zeros(3),collision=True))
