"""A native rectified depth camera with known floor and obstacle geometry."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from rover_autonomy import depth_filter
from rover_autonomy.depth_filter import DepthBackend, DepthConfig, Persistence, decision_patch, fit_floor, forward_patch_stats, process, qualified_protrusions
from rover_autonomy.depth_pipeline import DepthPipeline
from rover_autonomy.floor_support import swept_floor_observed
from rover_autonomy.native_depth import native_depth
from rover_autonomy.drop_tracker import DropTracker


R_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
ORIGIN = np.array([0.21, 0.0, 0.005])
CFG = DepthConfig(base_height=0.10)


def image(slope=0.0, cross=0.0, block_height=0.0, hole=None, mirror=False, pitch=0.0,
          camera_height=CFG.base_height+ORIGIN[2]):
    width, height, focal = 640, 480, 400.0
    cx, cy = (width-1)/2, (height-1)/2
    v, u = np.mgrid[:height, :width]
    delta = np.stack((np.ones_like(u), (cx-u)/focal, (cy-v)/focal), axis=-1)
    c, s = math.cos(pitch), math.sin(pitch)
    ry = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    delta = delta @ ry.T
    down = slope*delta[..., 0] + cross*delta[..., 1] - delta[..., 2]
    z = np.zeros_like(down)
    np.divide(camera_height if not mirror else 0.60, down, out=z, where=down>0)
    if hole:
        x = z*delta[..., 0]
        z[(hole[0] <= x) & (x < hole[1])] = 0.0
    if block_height:
        # An 8 cm wide object at 65 cm, independent of category or material.
        face_z = 0.65/delta[..., 0]
        face_y = face_z*delta[..., 1]
        face_h = camera_height + face_z*delta[..., 2] - slope*0.65 - cross*face_y
        block = (abs(face_y) < 0.04) & (face_h >= 0) & (face_h <= block_height)
        z[block] = face_z[block]
    z[(z < 0.4) | (z > 4)] = 0.0
    return z, (focal, focal, cx, cy), ry @ R_OPT


def frame(cfg=CFG, **scene):
    depth, intr, rotation = image(**scene)
    extra = {}
    return *process(depth, intr, rotation, ORIGIN, cfg, extra), extra


@pytest.mark.parametrize("mode", ["numpy", "auto", "cupy"])
def test_backend_does_not_require_cupy(monkeypatch, mode):
    imports, notices = [], []

    def unavailable(name):
        imports.append(name)
        raise ImportError("no CuPy wheel")

    monkeypatch.setattr(depth_filter, "import_module", unavailable)
    assert DepthBackend(mode, on_fallback=notices.append).name == "numpy"
    assert bool(imports) == bool(notices) == (mode != "numpy")
    with pytest.raises(ValueError, match="depth_backend"):
        DepthBackend("gpu")


class _ProjectionCuPy:
    """Exercise the array boundary on hosts without CUDA."""
    cuda = SimpleNamespace(runtime=SimpleNamespace(getDeviceCount=lambda: 1),
                           Device=lambda: SimpleNamespace(use=lambda: None),
                           compiler=SimpleNamespace(CompileException=RuntimeError))
    float32 = np.float32
    empty = staticmethod(np.empty)

    def __init__(self):
        self.uploads = []
        self.downloads = []
        self.fail_download = False

    def asarray(self, value):
        self.uploads.append(value.shape)
        return value

    def asnumpy(self, value):
        self.downloads.append(value.shape)
        if self.fail_download:
            raise RuntimeError("device failed")
        return value

    @staticmethod
    def ElementwiseKernel(*args, **kwargs):
        def project(depth, rays, scale, min_z, max_z, max_range_sq, *params):
            rotation = np.asarray(params[:9]).reshape(3, 3)
            origin = np.asarray(params[9:12])
            out = params[-1]
            z = depth * scale
            valid = (z >= min_z) & (z <= max_z) & (z*z*rays[:, 3] <= max_range_sq)
            out[:, :3] = (rays[:, :3]*z[:, None]) @ rotation.T + origin
            out[:, 3] = valid
        return project


def test_cuda_keeps_rays_resident_and_crosses_the_array_boundary_once(monkeypatch):
    cp = _ProjectionCuPy()
    monkeypatch.setattr(depth_filter, "import_module", lambda _: cp)
    gpu = DepthBackend("auto")
    cp.uploads.clear()
    cp.downloads.clear()
    depth, intr, rotation = image(block_height=.06)
    changed_intr = (*intr[:2], intr[2]+1, intr[3])
    for profile in (intr, intr, changed_intr):
        expected = process(depth, profile, rotation, ORIGIN, CFG)
        result = process(depth, profile, rotation, ORIGIN, CFG, backend=gpu)
        for actual, wanted in zip(result[:3], expected[:3]):
            np.testing.assert_array_equal(actual, wanted)
    samples = depth[::CFG.decimation, ::CFG.decimation].size
    assert cp.uploads == [(samples, 4), (samples,), (samples,), (samples, 4), (samples,)]
    assert cp.downloads == [(samples, 4)] * 3


def test_cuda_error_retries_the_projection_without_replaying_state(monkeypatch):
    cp = _ProjectionCuPy()
    monkeypatch.setattr(depth_filter, "import_module", lambda _: cp)
    backend = DepthBackend("auto")
    cp.fail_download = True
    pipeline = DepthPipeline(CFG)
    pipeline.backend = backend
    observe = pipeline.elevation.observe
    stamps = []

    def observe_once(points, center, stamp, cfg, *, floor=None):
        stamps.append(stamp)
        return observe(points, center, stamp, cfg, floor=floor)

    monkeypatch.setattr(pipeline.elevation, "observe", observe_once)
    depth, intr, rotation = image(block_height=.06)
    args = 1., depth, 1., intr, rotation, ORIGIN, np.eye(3), np.zeros(3)
    cpu = DepthPipeline(CFG).update(*args)
    retried = pipeline.update(*args)
    assert backend.name == "numpy"
    assert stamps == [1.] and len(cp.downloads) == 2  # warm-up and the failed frame
    assert retried.stats == cpu.stats
    np.testing.assert_array_equal(retried.patch[0], cpu.patch[0])


def test_cuda_matches_numpy_with_native_counts_and_an_empty_capture():
    backend = DepthBackend("cupy")
    if backend.name != "cupy":
        pytest.skip("usable CuPy/CUDA is required")
    depth, intr, rotation = image(block_height=.06)
    for mm in (np.rint(depth*1000).astype(np.uint16), np.zeros(depth.shape, np.uint16)):
        extra_cpu, extra_cuda = {}, {}
        cpu = process(mm, intr, rotation, ORIGIN, CFG, extra_cpu, depth_scale=.001)
        gpu = process(mm, intr, rotation, ORIGIN, CFG, extra_cuda, depth_scale=.001, backend=backend)
        assert backend.name == "cupy"
        assert gpu[3] == cpu[3]
        for expected, actual in zip(cpu[:3], gpu[:3]):
            np.testing.assert_array_equal(actual, expected)
        np.testing.assert_array_equal(extra_cuda["floor_patch"][0], extra_cpu["floor_patch"][0])
        for key in ("points_base", "obstacle_points_base", "floor_points_base", "clear"):
            np.testing.assert_allclose(extra_cuda[key], extra_cpu[key], rtol=0, atol=2e-6)


@pytest.mark.parametrize("slope,cross,pitch", [(0.0, 0.0, 0.0), (0.06, -0.04, 0.0),
                                             (0.05, 0.03, math.radians(12))])
def test_measured_floor_supports_grades_outside_the_reference_refinement(slope, cross, pitch):
    obs, drops, floor, stats, extra = frame(slope=slope, cross=cross, pitch=pitch)
    assert stats["floor_model"] == (math.degrees(math.atan(math.hypot(slope,cross))) <= CFG.plane_max_tilt_deg)
    assert stats["forward_floor_observed"]
    assert len(floor) > 20 and not len(obs) and not len(drops)
    assert len(extra["clear"]) > 3


@pytest.mark.parametrize("height", [0.04, 0.065])
def test_excess_step_marks_visible_native_face(height):
    obs, drops, _, stats, extra = frame(block_height=height)
    assert len(obs) > 0 and not len(drops)
    assert np.all(np.abs(obs[:, 0] - (0.65 + ORIGIN[0])) <= CFG.voxel)
    assert not stats["forward_floor_observed"]
    ends = extra["clear"] - ORIGIN[:2]
    central = ends[np.abs(np.arctan2(ends[:, 1], ends[:, 0])) < math.radians(4)]
    assert len(central) and np.all(np.linalg.norm(central, axis=1) < 0.65)


def test_measured_climb_limit_controls_marking():
    trained = DepthConfig(base_height=0.10, climbable_height=0.03)
    assert not len(frame(trained, block_height=0.025)[0])
    assert len(frame(trained, block_height=0.065)[0]) > 0


def test_discontinuous_floor_is_unknown_even_with_far_ground():
    obs, drops, floor, stats, extra = frame(hole=(0.52, 0.78))
    assert len(floor) and not len(obs) and not len(drops)
    assert stats["floor_model"] and not stats["forward_floor_observed"]
    assert stats["unknown_floor_cells"] > 0
    central = extra["clear"] - ORIGIN[:2]
    central = central[np.abs(np.arctan2(central[:, 1], central[:, 0])) < math.radians(15)]
    assert not len(central) or max(np.linalg.norm(central, axis=1)) < 0.55


def test_sparse_measured_floor_with_biased_gravity_covers_only_seen_cells():
    depth, intr, rotation = image()
    # At stride four, retain only a short floor strip with native image gaps.
    # It has too little longitudinal extent to estimate tilt from this frame.
    visible = (depth >= .46) & (depth < .62)
    visible[:, ::3] = False
    depth = np.where(visible, depth, 0.)
    # A grazing reflection projects below the actual floor. Other rays in
    # its patch still support the plane and must keep that observed cell free.
    iy, ix = np.nonzero(depth[::4, ::4])
    depth[4*iy[len(iy)//2], 4*ix[len(ix)//2]] *= 2
    pitch = math.radians(-6)
    c, s = math.cos(pitch), math.sin(pitch)
    body = np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])
    extra = {}
    obstacles, _, floor, stats = process(depth, intr, rotation, ORIGIN, CFG, extra,
                                          odom_pose=(body, np.zeros(3)))
    grid, _, _, _ = extra["floor_patch"]
    assert not stats["floor_model"] and stats["below_plane_samples"] > 0
    assert len(floor) and not len(obstacles)
    assert (grid[:, :2] == 0).any() and (grid[:, -1] == -1).all()
    assert not stats["forward_floor_observed"]


@pytest.mark.parametrize("shoe_height", [0., .04, .065])
@pytest.mark.parametrize("inverted", [False, True])
def test_axle_fit_corrects_biased_elevation_and_preserves_shoe_marks(shoe_height, inverted):
    face = np.diag([1., -1., -1.]) if inverted else np.eye(3)
    origin = face @ ORIGIN
    depth, intr, rotation = image(block_height=shoe_height, camera_height=CFG.base_height+origin[2])
    if inverted:
        depth = depth[::-1, ::-1]
    rotation = face @ rotation
    pitch = math.radians(-6)
    c, s = math.cos(pitch), math.sin(pitch)
    body = np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])
    pipeline = DepthPipeline(CFG)
    for stamp in (1., 1.1, 1.2):
        view = pipeline.update(stamp, depth, 1., intr, rotation, origin, body, np.zeros(3))
    assert view.stats["floor_reference"] == "axle_fit"
    np.testing.assert_allclose(view.extra["reference_plane"], [0., 0., -.10], atol=1e-4)
    assert np.nanmedian(pipeline.elevation.grade) < math.radians(.1)
    assert bool(len(view.guard)) == bool(len(view.collision)) == bool(shoe_height)


def test_native_floor_retires_low_mark_but_keeps_unseen_tall_witness():
    depth, intr, rotation = image()
    body, position = np.eye(3), np.zeros(3)
    pipeline = DepthPipeline(CFG)
    blackout = np.zeros_like(depth)
    pipeline.update(1., blackout, 1., intr, rotation, ORIGIN, body, position)
    phantom = np.array([[.72, .023, -.067], [.722, .024, -.063]])
    tall = np.array([[.72, -.123, -.067], [.722, -.124, .04]])
    points = np.concatenate((phantom, tall))
    pipeline.memory.add_late(1., points, points[:, :2], body, position)
    assert len(pipeline.memory.snapshot()) == 2
    first = pipeline.update(1.1, depth, 1., intr, rotation, ORIGIN, body, position)
    assert len(first.guard) == 2
    # A gap resets the positive-vacancy sequence.
    pipeline.update(1.2, blackout, 1., intr, rotation, ORIGIN, body, position)
    pipeline.update(1.3, depth, 1., intr, rotation, ORIGIN, body, position)
    assert len(pipeline.memory.snapshot()) == 2
    done = pipeline.update(1.4, depth, 1., intr, rotation, ORIGIN, body, position)
    assert len(done.guard) == len(done.collision) == len(pipeline.memory.snapshot()) == 1
    assert pipeline.memory.snapshot()[0, 1] < 0
    assert pipeline.memory.withdrawn


def test_invalid_native_pixels_stay_unknown():
    depth = np.full((20, 30), np.nan)
    depth[::2] = np.inf
    depth[1::3] = 0
    extra = {}
    obs, drops, floor, st = process(depth, (20, 20, 15, 10), R_OPT, ORIGIN, CFG, extra)
    assert not (len(obs) or len(drops) or len(floor) or len(extra["clear"]))
    assert not st["floor_model"] and not st["forward_floor_observed"]


def test_mirror_below_mount_never_establishes_floor():
    for mark in (False, True):
        _, drops, floor, stats, extra = frame(DepthConfig(mark_drops=mark), mirror=True)
        assert not len(drops) and not np.any(extra["floor_patch"][0] == 100)
        assert not (len(floor) or len(extra["clear"]) or stats["forward_floor_observed"])


def test_broad_platform_above_climb_height_cannot_become_ground_reference():
    depth, intr, rotation = image()
    # Whole image sees the elevated plane. Its surface alone cannot establish
    # safe crossing of an unseen leading edge at the present load.
    depth *= (0.105 - 0.040)/0.105
    extra = {}
    obs, _, floor, stats = process(depth, intr, rotation, ORIGIN, CFG, extra)
    assert len(extra["raw_elevated_points_base"]) and not len(floor) and not len(extra["clear"])
    assert not stats["floor_model"] and not stats["forward_floor_observed"]

def test_narrow_row_of_points_cannot_set_ground_plane():
    points = np.column_stack((np.linspace(0.4, 1.5), np.zeros(50), np.full(50, -0.10)))
    assert fit_floor(points, ORIGIN, CFG) is None


def test_swept_corridor_changes_with_lateral_or_turn_commands():
    grid = np.zeros((24, 3), np.int8)
    patch = (grid, 0.65, -1.20, 0.10)
    assert swept_floor_observed(patch, 0.20, 0, 0, 0.21, 0.25)
    assert swept_floor_observed(patch, 0.20, 0.06, 0.04, 0.21, 0.25)
    grid[15:, :] = -1                    # left side unknown, straight still supported
    assert swept_floor_observed(patch, 0.20, 0, 0, 0.21, 0.25)
    assert not swept_floor_observed(patch, 0.20, 0.06, 0.04, 0.21, 0.25)
    assert not swept_floor_observed(patch, -0.20, 0, 0, 0.21, 0.25)
    assert not swept_floor_observed(patch, 0, 0.20, 0, 0.21, 0.25)


def test_persistence_needs_two_of_three_frames():
    p = Persistence(frames=3, need=2, voxel=0.05)
    assert len(p.update([[1.0, 0.0]])) == 0
    assert len(p.update([[1.02, 0.01], [2.0, 2.0]])) == 1
    assert len(p.update([[3.0, 3.0]])) == 0


@pytest.mark.parametrize("encoding,dtype,unit", [("16UC1", ">u2", 0.001), ("32FC1", ">f4", 1.0)])
def test_stereo_input_preserves_native_layout(encoding, dtype, unit):
    raw = np.array([[11, 12, 990], [21, 22, 990]], dtype=dtype)
    view, scale = native_depth(raw.tobytes(), 2, 2, raw.strides[0], encoding, True, 0.001)
    assert view.tolist() == [[11, 12], [21, 22]] and scale == unit
    with pytest.raises(ValueError):
        native_depth(bytes(2), 640, 480, 100, encoding, True, 0.001)


def test_both_costmaps_consume_only_the_replaceable_depth_snapshot():
    root = Path(__file__).resolve().parents[1]/"config"
    params = yaml.safe_load((root/"nav2.yaml").read_text(encoding="utf-8"))
    for scope in ("local_costmap", "global_costmap"):
        subtree = params[scope][scope]["ros__parameters"]
        assert "depth_layer" not in subtree and "depth_layer" not in subtree["plugins"]
        assert subtree["plugins"].index("depth_objects") < subtree["plugins"].index("inflation_layer")
        assert subtree["depth_objects"] == {
            "plugin": "rover_depth_layer::RetainedObstacleLayer", "topic": "/depth/objects",
            "durable": True, "snapshot_ttl": 0.0}
        assert subtree["obstacle_layer"]["observation_sources"] == "scan"
        assert subtree["obstacle_layer"]["scan"]["clearing"] is True
        assert subtree["obstacle_layer"]["scan"]["marking"] is True
        assert "ess_objects" not in subtree["plugins"]

@pytest.mark.parametrize("side", [-1, 1])
def test_native_recessed_face_confirms_only_one_wheel_track(side):
    # Actual ray/plane intersections. Each ray first encounters either upper
    # floor, the horizontal lower plane, the far wall or a side wall.
    z, intr, rot = image()
    v, u = np.mgrid[:z.shape[0], :z.shape[1]]
    down = (v-intr[3])/intr[1]
    lateral = side*(intr[2]-u)/intr[0]
    positive = np.maximum(down, 1e-6)
    floor_range = 0.105/positive
    lower = (0.105+0.12)/positive
    sidewall = 0.30/np.maximum(lateral, 1e-6)
    tracker = DropTracker()
    for capture, delta_x in enumerate((0., .018, .038)):
        img = z.copy()
        in_hole = ((lateral*floor_range >= 0.08) & (lateral*floor_range < 0.30)
                   & (floor_range+delta_x >= 0.64) & (floor_range+delta_x < 2.2))
        img[in_hole] = np.minimum(np.minimum(lower, sidewall), 2.2-delta_x)[in_hole]
        extra = {}
        _, direct, _, st = process(img, intr, rot, ORIGIN, CFG, extra)
        assert not len(direct) and st["confirmed_hazard_cells"] == 0
        assert len(extra["drop_candidates_base"])
        lip = tracker.update(.1*capture, extra["drop_candidates_base"], np.eye(3), [delta_x, 0., 0.])
        assert bool(len(lip)) == (capture == 2)
    assert np.all(abs(lip[:, 0]+delta_x-(ORIGIN[0]+0.64)) < 0.10)
    assert np.all((side*lip[:, 1] > 0.06) & (side*lip[:, 1] < 0.32))
    # Replace the measured vertical transition with a seamless virtual plane.
    # It has upper floor in front, real upper floor beyond, and strong far returns.
    img[in_hole] = lower[in_hole]
    _, lip, _, st = process(img, intr, rot, ORIGIN, CFG, extra)
    assert st["floor_model"] and st["below_plane_samples"] > 0
    assert not len(lip) and st["unknown_floor_cells"] > 0
    assert not len(extra["drop_candidates_base"]) and not len(extra["crest_caution_base"])
    assert not np.any(extra["floor_patch"][0] == 100)


def test_patch_uses_exact_marks_accepted_for_the_costmap():
    raw, drops, _, _, extra = frame(block_height=0.065)
    assert len(raw) and not len(drops)
    pending = decision_patch(extra, [], [], ORIGIN, CFG)
    assert not np.any(pending[0] == 100)
    assert forward_patch_stats(pending, CFG.corridor_half_width)["unknown_floor_cells"] > 0
    committed = decision_patch(extra, raw, drops, ORIGIN, CFG)
    assert np.any(committed[0] == 100)
    assert forward_patch_stats(committed, CFG.corridor_half_width)["confirmed_hazard_cells"] > 0
    assert not np.any(pending[0] == 100)  # late RGB promotion preserves the original frame

def test_local_relief_rejects_smooth_floor_bias_and_retains_one_centimetre_edge():
    # Five native samples in each ground cell. A smooth 2.3 degree residual
    # grade could come from a small pose error on one side of a floor fit.
    p = np.array([[0.45+ix*0.05+dx, iy*0.05+dy, 0.]
                  for ix in range(5) for iy in range(-3, 4)
                  for dx, dy in ((.008, .013), (.012, .017), (.014, .018),
                                 (.021, .022), (.025, .026))])
    h = 0.005 + 0.04*(p[:, 0]-0.45)
    p[:, 2] = h-CFG.base_height
    cfg = DepthConfig(climbable_height=0.0)
    assert not len(qualified_protrusions(p, h, h > cfg.floor_band, ORIGIN, cfg))
    h = np.where(p[:, 0] >= 0.60, 0.010, 0.0)
    p[:, 2] = h-CFG.base_height
    marked = qualified_protrusions(p, h, h > cfg.floor_band, ORIGIN, cfg)
    assert len(marked) and np.all(marked[:, 0] >= 0.60)
