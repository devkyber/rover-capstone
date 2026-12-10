import math

import numpy as np

from rover_autonomy.depth_filter import DepthConfig, Persistence, classify, process, view_clear


def test_d200_camera_sees_low_block_and_clears_empty_floor():
    width, height, focal = 640, 480, 400.0
    cx, cy = (width - 1) / 2, (height - 1) / 2
    u, v = np.meshgrid((np.arange(width) - cx) / focal, (np.arange(height) - cy) / focal)
    altitude = 0.105
    floor_depth = np.where(v > 0.0, altitude / np.maximum(v, 1e-9), 0.0)
    floor_depth[(floor_depth < 0.4) | (floor_depth > 4.0)] = 0.0
    cfg = DepthConfig(base_height=0.10, expect_floor_range=0.0, no_return_clear=False)
    origin = np.array([0.21, 0.0, 0.005])
    intrinsics = (focal, focal, cx, cy)
    obstacles, drops, floor, _ = process(floor_depth, intrinsics, R_OPT, origin, cfg)
    assert len(obstacles) == len(drops) == 0 and len(floor) > 10

    distance, block_height = 0.65, 0.08
    h = altitude - distance * v
    front = (np.abs(distance * u) < 0.10) & (h >= 0.0) & (h <= block_height)
    depth = np.where(front, distance, floor_depth)
    obstacles, drops, _, _ = process(depth, intrinsics, R_OPT, origin, cfg)
    assert len(obstacles) >= 3 and len(drops) == 0
    assert np.all(np.abs(obstacles[:, 0] - (origin[0] + distance)) < cfg.voxel)
    assert np.all(np.abs(obstacles[:, 1]) <= 0.10 + cfg.voxel)

CFG = DepthConfig(base_height=0.10, voxel=0.01)
# optical (x right, y down, z forward) -> base (x forward, y left, z up), camera at base origin
R_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


def test_classify_obstacle_floor_and_drop_edge():
    pts = np.array([[1.4, 0.0, -0.07],    # h 0.03: obstacle
                    [1.0, 0.0, -0.10],    # h 0.00: floor
                    [3.0, 0.0, -0.60]])   # h -0.50: below the floor
    obs, drops, floor = classify(pts, [0.0, 0.0, 0.0], CFG)
    assert len(obs) == 1 and abs(obs[0][0] - 1.405) < 0.01
    assert len(floor) == 1
    assert len(drops) == 1 and abs(drops[0][0] - 0.5) < 0.01     # where the ray crossed the floor


def test_process_flat_floor_has_no_obstacles():
    h, w, f = 120, 160, 100.0
    v, u = np.mgrid[0:h, 0:w]
    ray_y = (v - h / 2 + 0.5) / f                     # down component per unit z
    depth = np.where(ray_y > 0, 0.10 / np.maximum(ray_y, 1e-9), 0.0)  # floor 0.10 m below
    depth[depth > 10] = 0.0
    obs, drops, floor, st = process(depth, (f, f, w / 2 - 0.5, h / 2 - 0.5), R_OPT, np.zeros(3),
                                    DepthConfig(base_height=0.10, decimation=2, max_range=4.0))
    assert len(obs) == 0 and len(drops) == 0 and len(floor) > 20
    assert 0.0 < st["valid_fraction"] <= 1.0


def test_deep_hole_with_no_return_is_a_drop():
    h, w, f = 120, 160, 100.0
    v, u = np.mgrid[0:h, 0:w]
    ray_y = (v - h / 2 + 0.5) / f
    depth = np.where(ray_y > 0, 0.10 / np.maximum(ray_y, 1e-9), 0.0)
    fwd = 0.10 / np.maximum(ray_y, 1e-9)              # forward distance of each floor pixel
    depth[(fwd > 0.7) & (fwd < 1.1)] = 0.0            # floor 0.7-1.1 m ahead returns nothing
    depth[depth > 10] = 0.0
    cfg = DepthConfig(base_height=0.10, decimation=1, voxel=0.05)
    obs, drops, floor, st = process(depth, (f, f, w / 2 - 0.5, h / 2 - 0.5), R_OPT, np.zeros(3), cfg)
    assert len(drops) > 0 and drops[:, 0].min() > 0.6 and drops[:, 0].max() < 1.2
    assert len(obs) == 0


def test_isolated_dropouts_are_not_drops():
    h, w, f = 120, 160, 100.0
    v, u = np.mgrid[0:h, 0:w]
    ray_y = (v - h / 2 + 0.5) / f
    depth = np.where(ray_y > 0, 0.10 / np.maximum(ray_y, 1e-9), 0.0)
    depth[depth > 10] = 0.0
    depth[::7, ::11] = 0.0                            # scattered holes
    cfg = DepthConfig(base_height=0.10, decimation=1, voxel=0.05)
    _, drops, _, _ = process(depth, (f, f, w / 2 - 0.5, h / 2 - 0.5), R_OPT, np.zeros(3), cfg)
    assert len(drops) == 0


def test_no_false_drops_near_the_min_depth_edge():
    """Off-axis floor pixels with range above but optical depth below min-Z
    return nothing on the camera; that must not look like missing floor."""
    h, w, f = 96, 128, 78.0
    v, u = np.mgrid[0:h, 0:w]
    ray_y = (v - (h - 1) / 2) / f
    depth = np.where(ray_y > 0, 0.08 / np.maximum(ray_y, 1e-9), 0.0)
    depth[(depth < 0.4) | (depth > 10)] = 0.0         # camera min-Z on optical depth
    cfg = DepthConfig(base_height=0.08, decimation=1, voxel=0.05)
    _, drops, _, _ = process(depth, (f, f, (w - 1) / 2, (h - 1) / 2), R_OPT, np.zeros(3), cfg)
    assert len(drops) == 0


def test_no_return_above_horizon_clears_below_does_not():
    import numpy as np
    from rover_autonomy.depth_filter import DepthConfig, process
    cfg = DepthConfig(expect_floor_range=0.0)
    R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)     # level camera, optical -> base
    t = np.array([0.2, 0.0, 0.0])
    depth = np.zeros((48, 64))                                      # nothing returned anywhere
    obs, drops, floor, st = process(depth, (40.0, 40.0, 32.0, 24.0), R, t, cfg)
    assert len(obs) == 0 and len(drops) == 0
    assert st["free_rays"] > 0
    # every clearing point comes from the upper half of the image (rays above the horizon)
    assert np.allclose(np.hypot(floor[:, 0] - 0.2, floor[:, 1]), cfg.floor_clear_range, atol=cfg.voxel)
    cfg2 = DepthConfig(expect_floor_range=0.0, no_return_clear=False)
    assert process(depth, (40.0, 40.0, 32.0, 24.0), R, t, cfg2)[3]["free_rays"] == 0


def test_view_clear_stops_short_of_obstacles_and_uses_mirror_floor_crossings():
    cfg = DepthConfig(base_height=0.10, voxel=0.05, clear_bin_deg=2.0, clear_max_range=3.0)
    o = np.zeros(3)
    pts = np.array([[2.0, 0.0, 0.0],        # h 0.10 at 2 m straight ahead
                    [3.0, 1.0, -0.60]])     # mirror image: ray crosses the floor at 1/6 of its length
    obstacle = np.array([[1.0, 0.0]])
    ends = view_clear(pts, o, obstacle, cfg)
    ahead = ends[np.abs(np.arctan2(ends[:, 1], ends[:, 0])) < math.radians(2)]
    assert len(ahead) == 1 and abs(np.hypot(*ahead[0]) - 0.95) < 1e-6     # one voxel short of the obstacle
    side = ends[np.arctan2(ends[:, 1], ends[:, 0]) > math.radians(10)]
    assert len(side) == 1 and abs(np.hypot(*side[0]) - np.hypot(3.0, 1.0) / 6.0) < 1e-6
    tall = np.array([[1.5, -1.0, 0.5]])                                     # h 0.6: above obstacle_max
    assert len(view_clear(tall, o, np.zeros((0, 2)), cfg)) == 0


def test_persistence_needs_two_of_three_frames():
    p = Persistence(frames=3, need=2, voxel=0.05)
    assert len(p.update([[1.0, 0.0]])) == 0              # first sighting is held back
    assert len(p.update([[1.02, 0.01], [2.0, 2.0]])) == 1   # seen again within a voxel: kept
    assert len(p.update([[3.0, 3.0]])) == 0              # speckle elsewhere never passes alone


def test_mark_drops_false_keeps_reflections_out_of_the_marks():
    h, w, f = 120, 160, 100.0
    v, u = np.mgrid[0:h, 0:w]
    ray_y = (v - h / 2 + 0.5) / f
    depth = np.where(ray_y > 0, 0.60 / np.maximum(ray_y, 1e-9), 0.0)    # "floor" 0.5 m too low: a mirror
    depth[depth > 3.5] = 0.0
    intr = (f, f, w / 2 - 0.5, h / 2 - 0.5)
    on = process(depth, intr, R_OPT, np.zeros(3), DepthConfig(base_height=0.10, decimation=2))
    off = process(depth, intr, R_OPT, np.zeros(3), DepthConfig(base_height=0.10, decimation=2, mark_drops=False))
    assert len(on[1]) > 0 and len(off[1]) == 0
