import math
from pathlib import Path

import numpy as np
import yaml

from rover_sim.world import World, _ray_segments

ROOM = {"start": [1.0, 1.0, 0], "walls": [[0, 0, 4, 0, 4, 3, 0, 3, 0, 0]],
        "posts": [[3.0, 1.0, 0.2]]}


def test_recorded_depth_survey_rotates_low_tops_holes_and_separate_legs_into_start_frame():
    world = World(dict(ROOM, start=[1.,2.,90.], low=[[2.,3.,.8,.4,30,.1]],
                       drops=[[0.,1.,.4,.8,0,.5]], people=[{
                           "path":[[0.,0.]], "leg_spacing":.24, "leg_radius":.04}]))
    survey = world.depth_truth([.302,.283])
    np.testing.assert_allclose(survey["segments"][0], [-2.,1.,-2.,-3.], atol=.001)
    truth = survey["depth_truth"]
    np.testing.assert_allclose(truth["low_tops"][0], [1.,-1.,.8,.4,-math.pi/3])
    np.testing.assert_allclose(truth["people"][0], [[-.12,0,.04],[.12,0,.04]], atol=1e-12)
    assert len(truth["drop_edges"]) == 4
    assert truth["footprint_half"] == [.302,.283]


def test_cast_hits_walls_and_posts():
    w = World(ROOM)
    r = w.cast((1.0, 1.0), np.array([0.0, math.pi / 2, math.pi, -math.pi / 2]), 10.0)
    assert abs(r[0] - 1.8) < 1e-6          # post at x 3.0 - 0.2
    assert abs(r[1] - 2.0) < 1e-6
    assert abs(r[2] - 1.0) < 1e-6
    assert abs(r[3] - 1.0) < 1e-6


def test_large_ray_batch_matches_small_batches_including_ties_and_misses():
    segments = np.array([[1., -1., 1., 1.], [1., -1., 1., 1.], [-2., -1., -2., 1.]])
    angles = np.arange(6000) * math.tau / 6000
    x, y = np.cos(angles), np.sin(angles)
    ranges, indices = _ray_segments(0., 0., x, y, segments)
    halves = [_ray_segments(0., 0., a, b, segments) for a, b in zip(np.split(x, 2), np.split(y, 2))]
    np.testing.assert_array_equal(ranges, np.concatenate([r for r, _ in halves]))
    np.testing.assert_array_equal(indices, np.concatenate([i for _, i in halves]))


def test_range_limit_and_people():
    spec = dict(ROOM, people=[{"path": [[2.0, 2.0], [2.0, 2.0]], "radius": 0.25}])
    w = World(spec)
    r = w.cast((1.0, 2.0), np.array([0.0]), 10.0)
    assert abs(r[0] - 0.75) < 1e-6
    assert math.isinf(w.cast((1.0, 1.0), np.array([math.pi / 2]), 1.5)[0])


def test_footprint_contact_and_clearance():
    w = World(ROOM)
    assert w.footprint_hits((1.0, 1.0, 0.0), 0.21, 0.26) is None
    assert w.footprint_hits((0.15, 1.0, 0.0), 0.21, 0.26) == "static"   # through the west wall
    assert w.footprint_hits((2.65, 1.0, 0.0), 0.21, 0.26) == "static"   # touching the post
    assert abs(w.clearance((1.0, 1.0, 0.0)) - 1.0) < 1e-6


def test_person_walks_back_and_forth():
    w = World(dict(ROOM, people=[{"path": [[0, 0], [1, 0]], "speed": 1.0}]))
    p = w.people[0]
    w.step(0.5)
    assert abs(p.pos[0] - 0.5) < 1e-9
    w.step(1.0)
    assert abs(p.pos[0] - 0.5) < 1e-9      # reached 1.0 and came back


def test_person_waits_for_the_rover():
    w = World(dict(ROOM, people=[{"path": [[0.5, 2.0], [3.5, 2.0]], "speed": 1.0}]))
    rover = ((2.0, 2.0, 0.0), 0.21, 0.26)
    for _ in range(40):
        w.step(0.05, rover)
    p = w.people[0]
    assert p.pos[0] < 2.0 - 0.21 - 0.22 - 0.2           # stopped short of the rover
    assert w.footprint_hits(rover[0], 0.21, 0.26) is None
    for _ in range(30):
        w.step(0.05)                                     # rover gone: walks on
    assert p.pos[0] > 2.0


def test_person_turns_back_after_waiting():
    w = World(dict(ROOM, people=[{"path": [[0.5, 2.0], [3.5, 2.0]], "speed": 1.0}]))
    rover = ((2.0, 2.0, 0.0), 0.21, 0.26)
    for _ in range(108):                                 # 0.8 s walk, 4 s wait, 0.6 s back
        w.step(0.05, rover)
    assert w.people[0].pos[0] < 1.0


def test_free_area_flood_fill():
    w = World(ROOM)
    free = w.free_area_mask(0.1, (0, 0, 4, 3))
    area = free.sum() * 0.01
    assert 10.0 < area < 12.0


LOWROOM = dict(ROOM, posts=[], low=[[2.5, 1.0, 0.2, 1.0, 0, 0.05]], drops=[[1.0, 2.5, 1.0, 0.6, 0, 0.5]])


def test_hazards_tray_confirms_then_stays_in_memory_through_blind_approach_and_turn():
    from rover_autonomy.depth_filter import DepthConfig
    from rover_autonomy.depth_pipeline import DepthPipeline
    from rover_autonomy.terrain import TerrainConfig, swept_limit
    from rover_estimation.eskf import quat_from_rpy, quat_to_rot

    sim = Path(__file__).resolve().parents[1]
    spec = yaml.safe_load((sim / "worlds/hazards.yaml").read_text())
    camera = yaml.safe_load((sim.parent / "rover_autonomy/config/depth.yaml").read_text())
    camera = camera["depth_obstacles"]["ros__parameters"]
    laser = yaml.safe_load((sim.parent / "rover_lidar/config/lidar.yaml").read_text())["lidar"]["ros__parameters"]
    laser_pose = (quat_to_rot(quat_from_rpy(*np.radians(laser["mount_rpy_deg"]))), np.array(laser["mount_xyz"]))
    intr = yaml.safe_load((sim / "config/sim.yaml").read_text())["sim_world"]["ros__parameters"]
    cfg = DepthConfig(**{k: camera[k] for k in DepthConfig().__dict__ if k in camera and k != "decimation"},
                      decimation=1)
    frames = camera["obstacle_confirm_frames"]
    rover = yaml.safe_load((sim.parent / "rover_drive/config/rover.yaml").read_text())
    footprint_half = rover["drive"]["ros__parameters"]["footprint_half"]
    pipeline = DepthPipeline(cfg, obstacle_frames=frames, footprint_half=footprint_half)
    world = World(spec)
    eye = np.array(camera["mount_xyz"])
    optical = quat_to_rot(quat_from_rpy(*np.radians(camera["mount_rpy_deg"]))) @ np.array(
        [[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    w, h = intr["depth_size"]
    f, cx, cy = intr["depth_focal_px"], (w-1)/2, (h-1)/2
    v, u = np.indices((h, w))
    rays = np.column_stack(((u.ravel()-cx)/f, (v.ravel()-cy)/f, np.ones(w*h)))
    norm = np.linalg.norm(rays, axis=1)
    directions = (rays / norm[:, None]) @ optical.T
    tray_x, tray_y, width, _, _, _ = spec["low"][0]
    face_x = tray_x - width/2
    pose = np.array([face_x-eye[0]-cfg.min_range-.06, tray_y, cfg.base_height])

    def capture(stamp, rotation=np.eye(3)):
        ranges = world.cast3d(pose+rotation @ eye, directions @ rotation.T, cfg.max_range)
        depth = ranges / norm
        depth[(depth < cfg.min_range) | ~np.isfinite(depth)] = 0.
        return pipeline.update(stamp, depth.reshape(h, w), 1., (f, f, cx, cy), optical, eye, rotation, pose,
                               laser_pose=laser_pose)

    def at_tray(points):
        return (abs(points[:, 0]-face_x) < cfg.voxel) & (abs(points[:, 1]-tray_y) < .30)

    for i in range(frames):
        result = capture(1.+i*.1)
        assert at_tray(result.extra["obstacle_points_base"][:, :2]+pose[:2]).any()
        assert at_tray(pipeline.memory.snapshot()).any() == (i+1 == frames)
        assert at_tray(result.low_marks+pose[:2]).any() == (i+1 == frames)

    pose[0] = face_x - .325
    assert face_x - (pose[0]+eye[0]) < cfg.min_range
    result = capture(2.)
    assert not at_tray(result.obstacles+pose[:2]).any()
    assert not at_tray(result.low_marks+pose[:2]).any()
    assert at_tray(pipeline.memory.snapshot()).any()
    assert swept_limit(result.guard, .2, 0., 0., .32, .30, TerrainConfig(), .08) == 0.

    # Back out to allow corner clearance, then turn beside the tray.
    pose[0] = face_x - .43
    capture(2.1)
    for degrees in range(5, 91, 5):
        stamp = 2.1 + degrees/60.
        rotation = quat_to_rot(quat_from_rpy(0., 0., math.radians(degrees)))
        if degrees not in (60, 90):
            pipeline.memory.advance_without_camera(stamp, rotation, pose)
            continue
        result = capture(stamp, rotation)
        held = pipeline.memory.turn_holds
        tray = at_tray(result.collision @ rotation[:2, :2].T + pose[:2])
        collision_keys = result.extra["collision_odom_keys"]
        held_tray = {tuple(key) for key in collision_keys[tray] if tuple(key) in held}
        guard_keys = set(map(tuple, result.extra["guard_odom_keys"]))
        assert held_tray & guard_keys


def test_hazards_scan_detects_wheel_slip_at_cable_tray_despite_range_noise():
    from rover_autonomy.escape import scan_change
    from rover_sim.tyre_scan import noisy_ranges

    sim = Path(__file__).resolve().parents[1]
    world = World(yaml.safe_load((sim / "worlds/hazards.yaml").read_text()))
    noise = yaml.safe_load((sim / "config/sim.yaml").read_text())["sim_world"]["ros__parameters"]["lidar_sigma"]
    lidar = yaml.safe_load((sim.parent / "rover_lidar/config/lidar.yaml").read_text())["lidar"]["ros__parameters"]
    rover = yaml.safe_load((sim.parent / "rover_drive/config/rover.yaml").read_text())["drive"]["ros__parameters"]
    # The chk1 return hit the tray at (4.27, 3.46). The launch log does
    # not record the heading. Exercise six headings and both travel axes.
    pose = np.array([4.27, 3.46, rover["wheel_radius"] + lidar["mount_xyz"][2]])
    bearings = np.radians(np.arange(0., 360., lidar["angle_resolution_deg"]))
    rng = np.random.default_rng(53)
    for yaw in np.arange(6) * math.tau / 6:
        rays = np.column_stack((np.cos(bearings + yaw), np.sin(bearings + yaw), np.zeros_like(bearings)))
        stationary = world.cast3d(pose, rays, lidar["range_max"])
        moved = [world.cast3d(pose + delta, rays, lidar["range_max"])
                 for delta in ((.05, 0., 0.), (0., .05, 0.))]
        for _ in range(20):
            old = noisy_ranges(stationary, None, rng, noise, 0.)
            same = noisy_ranges(stationary, None, rng, noise, 0.)
            assert scan_change(old, same) < .01
            for translated in moved:
                assert scan_change(old, noisy_ranges(translated, None, rng, noise, 0.)) > .01


def test_slam_loop_search_excludes_warehouse_shelf_row_alias():
    sim = Path(__file__).resolve().parents[1]
    world = yaml.safe_load((sim / "worlds/warehouse.yaml").read_text())
    slam = yaml.safe_load((sim.parent / "rover_autonomy/config/slam.yaml").read_text())
    cfg = slam["slam_toolbox"]["ros__parameters"]
    rows = [y for y in {box[1] for box in world["boxes"]}
            if sum(box[1] == y for box in world["boxes"]) > 1]
    spacing = min(np.diff(sorted(rows)))
    assert cfg["do_loop_closing"]
    assert cfg["loop_search_maximum_distance"] < spacing
    # Karto searches half the full coarse window on each side, then
    # refines around the winning pose using half a sequential search window.
    axis_bound = .5*(cfg["loop_search_space_dimension"] + cfg["correlation_search_space_dimension"])
    assert math.sqrt(2)*axis_bound < spacing


def test_lidar_ignores_low_box_but_depth_sees_it():
    w = World(LOWROOM)
    assert abs(w.cast((1.0, 1.0), np.array([0.0]), 10.0)[0] - 3.0) < 1e-6   # wall, not the box
    cam = (1.0, 1.0, 0.10)
    level = np.array([[1.0, 0.0, 0.0]])
    assert abs(w.cast3d(cam, level, 10.0)[0] - 3.0) < 1e-6                     # above the box
    down = np.array([[math.cos(-0.05), 0.0, math.sin(-0.05)]])                 # z 0.10 -> 0.025 at 1.4 m
    r = w.cast3d(cam, down, 10.0)[0]
    assert abs(r * math.cos(-0.05) - 1.4) < 1e-3                               # front face x 2.4
    steep = np.array([[math.cos(-0.08), 0.0, math.sin(-0.08)]])                # floor at 1.25 m: before the box
    r = w.cast3d(cam, steep, 10.0)[0]
    assert abs(r * math.sin(0.08) - 0.10) < 1e-6


def test_drop_returns_below_floor_and_counts_as_contact():
    w = World(LOWROOM)
    cam = (1.0, 1.0, 0.10)
    d = np.array([[0.0, math.cos(-0.08), math.sin(-0.08)]])                     # floor would be at y 2.25..
    r = w.cast3d(cam, d, 10.0)[0]
    z = 0.10 + r * math.sin(-0.08)
    assert -.5 < z < 0 and abs(cam[1] + r * d[0, 1] - 2.8) < 1e-6            # far wall of the opening
    vertical = np.array([[0., 0., -1.]])
    assert abs(w.cast3d((1., 2.5, .1), vertical, 10.)[0] - .6) < 1e-6       # actual bottom
    assert w.footprint_hits((1.0, 2.0, 0.0), 0.21, 0.26) == "drop"
    assert w.footprint_hits((2.4, 1.0, 0.0), 0.21, 0.26) == "low"
    assert w.clearance((1.0, 1.0, 0.0)) < 1.3                                  # drop edge at y 2.2


def test_near_sill_does_not_hide_farther_taller_obstacle():
    w = World({"low": [[.5, 0, .1, .3, 0, .02], [1., 0, .1, .3, 0, .16]]})
    np.testing.assert_allclose(w.cast3d((0, 0, .105), [[1, 0, 0]], 4.), [.95])
