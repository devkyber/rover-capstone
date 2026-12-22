"""Measured stereo returns -> obstacles, ground support and bounded clearing rays.

All xy outputs use base_link. Unfilled optical depth is in metres, zero means
unknown. The frame's ground plane is z = a*(x-ox) + b*(y-oy) + c. Its slope
absorbs small mounting/attitude errors and its height is anchored by the mount.
Sparse native returns can witness floor against the calibrated axle reference.
"""
from dataclasses import dataclass
from functools import lru_cache
from importlib import import_module
import math

import numpy as np

from .drop_tracker import drop_geometry
from .floor_support import build_patch, first_floor_range, forward_unknown_cells
from .elevation import RollingElevation


@dataclass
class DepthConfig:
    decimation: int = 4
    min_range: float = 0.4        # optical min-Z, metres
    max_range: float = 4.0        # Euclidean range, metres
    base_height: float = 0.10
    climbable_height: float = 0.025  # simulation limit in metres, verify under actual load
    grade_limit_deg: float = 14.0   # Isaac tolerance sweep, docs/06
    # Graded terrain cost (/depth/terrain_caution): measured ground the rover
    # can cross (below climbable_height and grade_limit_deg) but should
    # prefer to avoid. Zero disables a criterion.
    caution_step_height: float = 0.012
    caution_grade_deg: float = 6.0
    caution_roughness: float = 0.008
    obstacle_max: float = 0.25
    drop_min: float = 0.06
    drop_confirm_frames: int = 3  # recent native capture-time odometry matches
    floor_band: float = 0.004     # nominal near-field fit/measurement tolerance
    floor_clear_range: float = 1.2
    noise_coeff: float = 0.0027   # depth sigma in m = coeff * optical depth^2
    noise_k: float = 3.0
    voxel: float = 0.05
    mark_height: float = 0.10
    low_mark_margin: float = 0.02  # minimum clearance below the LiDAR plane, metres
    mark_drops: bool = True       # only a supported lip with a measured recessed face
    clear_bin_deg: float = 4.0
    corridor_half_width: float = 0.28   # overridden from launch footprint
    floor_check_length: float = 0.30    # inspected strip past stereo blind zone
    plane_max_tilt_deg: float = 2.0    # allowed refinement from the IMU/wheel reference
    plane_height_tolerance: float = 0.006   # m at the optical origin's xy
    registration_error_m: float = 0.10     # relative XY error budget for a retained blocking cell
    odom_position_drift: float = 0.07      # m per metre travelled
    odom_heading_drift: float = 0.035      # radians per metre travelled
    odom_turn_position_drift: float = 0.10 # m per radian turned
    odom_turn_heading_drift: float = 0.15  # radians per radian turned

    @property
    def floor_support_band(self):
        return self.floor_band + self.plane_height_tolerance

    def __post_init__(self):
        if not (self.decimation >= 1 and 0 < self.min_range < self.max_range
                and 0 <= self.climbable_height < self.obstacle_max
                and 0 < self.floor_band < self.drop_min and self.voxel > 0
                and math.isfinite(self.low_mark_margin) and self.low_mark_margin > 0
                and isinstance(self.drop_confirm_frames, int) and self.drop_confirm_frames >= 2
                and self.corridor_half_width > 0 and self.floor_check_length > 0
                and self.clear_bin_deg > 0 and self.floor_clear_range > self.min_range
                and 0 < self.plane_max_tilt_deg < 45 and self.plane_height_tolerance > 0
                and 0 < self.grade_limit_deg < 45
                and min(self.caution_step_height, self.caution_grade_deg, self.caution_roughness) >= 0):
            raise ValueError("invalid depth geometry or limits")
        if not all(math.isfinite(x) and x > 0 for x in (
                self.registration_error_m, self.odom_position_drift, self.odom_heading_drift,
                self.odom_turn_position_drift, self.odom_turn_heading_drift)):
            raise ValueError("retained-cell odometry error parameters must be finite and positive")


@lru_cache(maxsize=4)
def _rays(height, width, fx, fy, cx, cy, step):
    v, u = np.mgrid[0:height:step, 0:width:step]
    return np.column_stack(((u.ravel() - cx) / fx, (v.ravel() - cy) / fy,
                            np.ones(u.size))).astype(np.float32)


def deproject(depth_m, fx, fy, cx, cy, step):
    """Optical rays with unit forward component, and sampled optical depth."""
    return (_rays(*depth_m.shape, fx, fy, cx, cy, step),
            np.asarray(depth_m[::step, ::step], np.float32).ravel())


@lru_cache(maxsize=16)
def _triplets(n):
    return np.random.default_rng(1925).integers(n, size=(48, 3))


def wheel_reference(origin, cfg, base_rotation=None):
    """z=a*(x-ox)+b*(y-oy)+c in upright base, tangent to horizontal under the axle."""
    n = np.array([0.,0.,1.]) if base_rotation is None else np.asarray(base_rotation)[2]
    if not np.all(np.isfinite(n)) or n[2] <= .25:
        return np.array([0.,0.,-cfg.base_height])
    a, b = -n[0]/n[2], -n[1]/n[2]
    return np.array([a,b,a*origin[0]+b*origin[1]-cfg.base_height/n[2]])


def floor_residual(points, origin, plane):
    x, y = points[:, 0]-origin[0], points[:, 1]-origin[1]
    return points[:, 2] - (x*plane[0] + y*plane[1] + plane[2])


def _floor_reference(points, origin, cfg, base_rotation):
    axle = wheel_reference(origin, cfg)
    gravity = wheel_reference(origin, cfg, base_rotation)
    tilt_limit = math.tan(math.radians(cfg.plane_max_tilt_deg))
    gravity_fit = axle_fit = None
    # When the references disagree, give a measured plane at calibrated
    # axle height first claim. A tilted IMU can put the floor tens of
    # millimetres below the actual lane while the chassis stands still.
    disagreement = math.hypot(*gravity[:2]) > tilt_limit
    if disagreement:
        axle_fit = fit_floor(points, origin, cfg, axle)
    if axle_fit is None:
        gravity_fit = fit_floor(points, origin, cfg, gravity)
        if gravity_fit is None and not disagreement and np.any(gravity[:2]):
            axle_fit = fit_floor(points, origin, cfg, axle)
    fitted = gravity_fit if axle_fit is None else axle_fit
    if fitted is not None:
        return fitted, fitted, gravity_fit, True

    # Sparse wheel tracks cannot solve pitch and roll. A few near-axle
    # returns can witness their own ground cells with the nominal plane.
    delta = points[:, :2] - origin[:2]
    contact = ((np.abs(floor_residual(points, origin, axle)) <= cfg.floor_support_band)
               & (np.einsum("ij,ij->i", delta, delta) <= cfg.floor_clear_range**2))
    if np.count_nonzero(contact) >= 3:
        return axle, None, None, True
    return gravity, None, None, False


def fit_floor(points, origin, cfg, prior=None, *, slope_deg=None, intercept_limit=None):
    """Small correction to the capture's calibrated wheel/gravity reference."""
    prior = wheel_reference(origin,cfg) if prior is None else prior
    x, y = points[:, 0] - origin[0], points[:, 1] - origin[1]
    rel_z = points[:, 2] - (prior[0]*x + prior[1]*y + prior[2])
    radius = np.hypot(x, y)
    max_slope = math.tan(math.radians(cfg.plane_max_tilt_deg if slope_deg is None else slope_deg))
    intercept_limit = cfg.plane_height_tolerance if intercept_limit is None else intercept_limit
    candidates = np.flatnonzero((radius <= 1.6) &
                                (np.abs(rel_z) <= intercept_limit + max_slope * radius))
    if len(candidates) < 24:
        return None
    sample = candidates[np.linspace(0, len(candidates) - 1, min(384, len(candidates)), dtype=int)]
    xyz = np.column_stack((x[sample], y[sample], rel_z[sample]))
    triples = xyz[_triplets(len(xyz))]
    normals = np.cross(triples[:, 1] - triples[:, 0], triples[:, 2] - triples[:, 0])
    usable = np.abs(normals[:, 2]) > 0.006  # reject nearly collinear triplets
    normals, first = normals[usable], triples[usable, 0]
    ab = -normals[:, :2] / normals[:, 2:3]
    c = first[:, 2] - np.sum(ab * first[:, :2], axis=1)
    good = (np.hypot(ab[:, 0], ab[:, 1]) <= max_slope) & (np.abs(c) <= intercept_limit)
    if not good.any():
        return None
    ab, c = ab[good], c[good]
    residual = np.abs(xyz[:, :1] * ab[:, 0] + xyz[:, 1:2] * ab[:, 1] + c - xyz[:, 2:3])
    inliers = residual <= cfg.floor_band
    counts = inliers.sum(axis=0)
    best = int(counts.argmax())
    ground = xyz[inliers[:, best]]
    # A line along one wheel track or a small horizontal object cannot set pitch.
    if len(ground) < max(18, 0.20 * len(xyz)):
        return None
    if np.ptp(ground[:, 0]) < 0.23 or np.ptp(ground[:, 1]) < 0.23:
        return None
    design = np.column_stack((ground[:, :2], np.ones(len(ground))))
    plane, _, rank, _ = np.linalg.lstsq(design, ground[:, 2], rcond=None)
    if rank < 3 or np.hypot(*plane[:2]) > max_slope or abs(plane[2]) > intercept_limit:
        return None
    return plane + prior


def _thin(xy, voxel):
    if not len(xy):
        return np.empty((0, 2))
    keys = np.floor(xy / voxel).astype(np.int32)
    # Sort scalar packed keys. NumPy's row-wise unique performs a structured sort.
    packed = (keys[:, 0].astype(np.int64) << 32) | keys[:, 1].astype(np.uint32)
    _, idx = np.unique(packed, return_index=True)
    return (keys[idx] + 0.5) * voxel


def _height_interval(keys, height, shape):
    """Outward-rounded quartiles. Two rays bound an interval; one cannot."""
    low = np.full(np.prod(shape), np.nan)
    high = low.copy()
    if len(keys):
        order = np.lexsort((height, keys))
        cell, first, count = np.unique(keys[order], return_index=True, return_counts=True)
        supported = count >= 2
        first, span, cell = first[supported], count[supported] - 1, cell[supported]
        low[cell] = height[order[first + span//4]]
        high[cell] = height[order[first + (3*span+3)//4]]
    return low.reshape(shape), high.reshape(shape)


def _riser_columns(xy, height, coarse_keys, shape, cfg):
    """Count separate native columns that measure a vertical face in a ground voxel."""
    fine = np.floor(xy / cfg.floor_band).astype(np.int32)
    key = (fine[:, 0].astype(np.int64) << 32) | fine[:, 1].astype(np.uint32)
    sequence = np.lexsort((height, key))
    _, first, count = np.unique(key[sequence], return_index=True, return_counts=True)
    low = height[sequence[first]]
    high = height[sequence[first+count-1]]
    # The upper and lower samples occupy almost identical XY (4 mm cells by
    # default). Require the interval on three different columns of this voxel.
    threshold = cfg.climbable_height + math.sqrt(2)*cfg.floor_band
    upright = (low <= cfg.floor_band) & (high > threshold) & (high-low > threshold)
    return np.bincount(coarse_keys[sequence[first[upright]]], minlength=np.prod(shape))

def qualified_protrusions(points, residual, obstacle, origin, cfg):
    """Withhold near-floor marks that can be explained by local surface bias.

    A real small sill has a rise relative to the nearby measured surface. On
    polished stone, repeated isolated 5-10 mm residuals can clear the plane
    inlier band even though they move smoothly with the surrounding surface.
    Only test local shape inside the ground-support range; at longer ranges a
    fixed ground voxel is increasingly undersampled and normal persistence applies.
    """
    elevated = points[obstacle]
    height = residual[obstacle]
    # Mount intercept, plane inlier, target and reference height tolerances (m).
    # Within two such envelopes require local evidence. This does not change
    # the measured climb-height limit, and unqualified returns still veto clearing.
    margin = cfg.plane_height_tolerance + 3*cfg.floor_band
    upper = cfg.climbable_height + 2*margin
    near = np.linalg.norm(elevated[:, :2]-origin[:2], axis=1) <= cfg.floor_clear_range
    marginal = near & (height <= upper)
    if not marginal.any():
        return elevated

    cells = np.floor(elevated[marginal, :2]/cfg.voxel).astype(int)
    offset = cells.min(axis=0) - 2
    cells -= offset
    shape = tuple(cells.max(axis=0) + 3)
    keys = cells[:, 0]*shape[1] + cells[:, 1]
    target_ids, inverse, counts = np.unique(keys, return_inverse=True, return_counts=True)
    x, y = np.unravel_index(target_ids, shape)

    # Include all plausible near-ground measurements, including mixed cells
    # straddling an edge. Comparing medians can mistake two overlapping
    # distributions on the same reflective floor for different surfaces.
    near_level = (residual >= -2*cfg.floor_band) & (residual <= upper)
    ref_cells = np.floor(points[near_level, :2]/cfg.voxel).astype(int) - offset
    inside = np.all((ref_cells >= 0) & (ref_cells < shape), axis=1)
    ref = ref_cells[inside]
    ref_keys = ref[:, 0]*shape[1] + ref[:, 1]
    local_height = residual[near_level][inside]
    low, high = _height_interval(ref_keys, local_height, shape)
    risers = _riser_columns(points[near_level, :2][inside], local_height, ref_keys, shape, cfg)
    # A narrow sill can occupy less than half a ground cell. Accept its upper
    # surface separately only when the elevation spread fits stereo noise.
    # Common plane-intercept error cancels between nearby samples. Optical-Z
    # sigma grows as range squared and its vertical projection as height/range.
    raised_low, raised_high = _height_interval(keys, height[marginal], shape)
    plateau = raised_low[x, y]
    centres = (np.column_stack((x, y)) + offset + 0.5) * cfg.voxel
    radius = np.linalg.norm(centres - origin[:2], axis=1)
    ray_height = np.abs(cfg.base_height + origin[2] - plateau)
    spread = math.sqrt(2) * cfg.noise_k * cfg.noise_coeff * radius * ray_height
    compact = raised_high[x, y] - plateau <= np.minimum(cfg.floor_band, spread)
    target = np.where(compact, plateau, low[x, y])
    # A cell boundary can split the top of a thin object. Two return heights
    # at its edge are independently supported if an adjacent cell contains
    # three agreeing upper-surface observations at the same elevation.
    corroborating_top = np.full(shape, np.nan)
    populated = compact & (counts >= 3)
    corroborating_top[x[populated], y[populated]] = plateau[populated]
    supported = counts >= 3
    relief = np.zeros(len(x), bool)
    tolerance = cfg.climbable_height + math.sqrt(2)*cfg.floor_band
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (-1, -1), (1, 1), (-1, 1), (1, -1)):
        nearby_top = corroborating_top[x+dx, y+dy]
        supported |= compact & (np.abs(plateau-nearby_top) <= np.minimum(cfg.floor_band, spread))
        lower = high[x+dx, y+dy]
        farther = low[x+2*dx, y+2*dy]
        # A continuous linear grade has zero excess over this extrapolation.
        predicted = np.maximum(lower, 2*lower-farther)
        relief |= target - predicted > tolerance
        # At a sharp edge the second supporting cell may be on the upper side.
        upper_neighbor = high[x-dx, y-dy]
        upper_grade = np.maximum(0.0, upper_neighbor-target)
        relief |= ((target-lower-upper_grade > tolerance)
                   & (np.abs(upper_neighbor-target) <= cfg.floor_band))
    corroborated = supported & (relief | (risers[target_ids] >= 3))
    keep = ~marginal
    keep[marginal] = corroborated[inverse]
    return elevated[keep]

def _native_faces(points, cfg):
    """Height span along a wheel-side material column, requiring three native rays."""
    # A mirror image beneath a real floor can share an XY column with the
    # floor. Its negative height cannot supply the bottom of a rising face
    # when using that face as independent evidence against an attitude bias.
    physical = np.flatnonzero(points[:, 2] + cfg.base_height >= -cfg.floor_band)
    faces = np.zeros(len(points), bool)
    points = points[physical]
    if not len(points):
        return faces
    cell = np.floor(points[:,:2]/(2*cfg.floor_band)).astype(np.int32)
    code = (cell[:,0].astype(np.int64)<<32) | cell[:,1].astype(np.uint32)
    order = code.argsort()
    code = code[order]
    first = np.r_[0, np.flatnonzero(code[1:] != code[:-1])+1]
    count = np.diff(first, append=len(code))
    heights = points[order, 2]
    # Near-vertical surfaces retain height span within an 8 mm XY patch.
    # A 10-degree grade rises less than 2 mm over that patch's diagonal.
    span = np.maximum.reduceat(heights, first) - np.minimum.reduceat(heights, first)
    strong = (count >= 3) & (span > cfg.climbable_height + cfg.floor_band)
    faces[physical[order]] = np.repeat(strong, count)
    return faces


def _classify(points, origin, cfg, plane, supported, terrain, steep):
    delta = points - origin
    x, y, z = delta.T
    h = origin[2] - plane[2]
    ax, by = x*plane[0], y*plane[1]
    residual = points[:, 2] - (ax + by + plane[2])
    # Project optical-Z error onto the fitted normal. At grazing incidence most
    # range error lies along the ground, not in the height being thresholded.
    ray_height = np.abs(z - ax - by)
    distance = np.sqrt(x*x + y*y + z*z)
    tolerance = np.maximum(cfg.floor_band, cfg.noise_k*cfg.noise_coeff * distance * ray_height)
    # The axle/IMU reference exists even when the camera sees only an object
    # face. Native terrain evidence can explain a grade but must never create
    # a traversable cell where the camera measured no physical surface.
    raised = residual > cfg.climbable_height + tolerance
    wheel_height = points[:,2]+cfg.base_height
    wheel_raised = wheel_height > cfg.climbable_height + tolerance
    face = _native_faces(points, cfg) if (raised | wheel_raised).any() else np.zeros(len(points), bool)
    # The body can follow a grade or carry static IMU/mount bias. When
    # gravity and wheel tangency disagree, require directly measured relief
    # to promote that disagreement to an obstacle. No floor sample is needed.
    raised = (raised & wheel_raised) | (face & (raised | wheel_raised))
    obstacle = ((raised & (~terrain | face)) | (steep & wheel_raised & (residual>tolerance)))
    obstacle &= (np.minimum(residual,wheel_height) <= cfg.obstacle_max)
    # A fixed mount and axle height have an independent calibration error.
    # Include it when crediting a measured floor ray. Obstacle relief still
    # uses the tighter projected stereo tolerance and the climb limit.
    floor_tolerance = np.maximum(cfg.floor_support_band, tolerance)
    below = np.flatnonzero((residual < -np.maximum(2 * cfg.floor_band, floor_tolerance)) & ~terrain)
    floor = np.flatnonzero(((supported & (np.abs(residual) <= floor_tolerance)) | terrain)
                           & ~steep & ~obstacle)
    floor = floor[np.hypot(x[floor], y[floor]) <= cfg.floor_clear_range]
    lowering = residual[below]
    edge = origin[:2] + delta[below, :2] * (h / (h - lowering))[:, None]
    # At a configured zero step limit, near-noise deviations still require a
    # measured local rise; the nominal 25-mm profile lies outside that band.
    elevated = points[obstacle]
    confirmed = (qualified_protrusions(points,residual,obstacle,origin,cfg)
                 if cfg.climbable_height == 0 else elevated)
    return (confirmed, elevated, edge, points[below, :2], -lowering, points[floor],
            points[obstacle & face])


def _project(rays, ray_norm_sq, z, rotation, origin, cfg, scale):
    if scale != 1.0:
        z = z * np.float32(scale)
    valid = (z >= cfg.min_range) & (z <= cfg.max_range)
    # Mask optical depths before gathering triples and transforming them.
    valid = np.flatnonzero(valid & (np.square(np.where(valid, z, 0.)) * ray_norm_sq <= cfg.max_range**2))
    pts = rays[valid] * z[valid, None]
    return pts @ rotation.T + origin


def _cuda_projection(cp):
    # Each output row holds XYZ and a validity flag. Packing the fixed-size
    # result on device avoids the synchronizations from CUDA boolean indexing.
    return cp.ElementwiseKernel(
        "float32 depth, raw float32 rays, float32 scale, float32 min_z, "
        "float32 max_z, float32 max_range_sq, "
        "float32 r00, float32 r01, float32 r02, float32 r10, float32 r11, "
        "float32 r12, float32 r20, float32 r21, float32 r22, "
        "float32 ox, float32 oy, float32 oz",
        "raw float32 projected",
        """
        float z = depth * scale;
        bool keep = z >= min_z && z <= max_z && (z*z)*rays[4*i+3] <= max_range_sq;
        float x = keep ? rays[4*i]*z : 0.0f;
        float y = keep ? rays[4*i+1]*z : 0.0f;
        z = keep ? rays[4*i+2]*z : 0.0f;
        projected[4*i] = x*r00 + y*r01 + z*r02 + ox;
        projected[4*i+1] = x*r10 + y*r11 + z*r12 + oy;
        projected[4*i+2] = x*r20 + y*r21 + z*r22 + oz;
        projected[4*i+3] = keep ? 1.0f : 0.0f;
        """,
        "d455_project", options=("--fmad=false",),
    )


class DepthBackend:
    """Use CUDA for projection when available, then keep evidence on the host."""

    def __init__(self, mode="numpy", *, on_fallback=None):
        if mode not in ("auto", "numpy", "cupy"):
            raise ValueError("depth_backend must be auto, numpy or cupy")
        self._cupy = None
        self._device_rays = None
        self._device_project = None
        self._host_profile = None
        self._on_fallback = on_fallback
        self._cuda_errors = (RuntimeError, OSError, ImportError, MemoryError)
        if mode != "numpy":
            try:
                cp = import_module("cupy")
                self._cuda_errors += (cp.cuda.compiler.CompileException,)
                if not cp.cuda.runtime.getDeviceCount():
                    raise RuntimeError("no CUDA device")
                cp.cuda.Device().use()
                self._cupy = cp
                self._device_project = _cuda_projection(cp)
                # Compile and check the actual kernel before subscribing.
                warm_rays = cp.asarray(np.array([[0., 0., 1., 1.]], dtype=np.float32))
                self._project_cuda(warm_rays, np.ones(1, np.float32), np.eye(3, dtype=np.float32),
                                   np.zeros(3, np.float32), DepthConfig(), 1.)
            except self._cuda_errors as exc:
                self._fallback(exc)

    @property
    def name(self):
        return "cupy" if self._cupy is not None else "numpy"

    def _fallback(self, exc):
        self._cupy = self._device_rays = self._device_project = None
        if self._on_fallback is not None:
            self._on_fallback(f"D455 CUDA unavailable ({exc}). Using NumPy.")

    def _project_cuda(self, rays, z, rotation, origin, cfg, scale):
        cp = self._cupy
        device = cp.empty((len(z), 4), dtype=cp.float32)
        self._device_project(cp.asarray(z), rays, np.float32(scale), np.float32(cfg.min_range),
                             np.float32(cfg.max_range), np.float32(cfg.max_range**2),
                             *rotation.ravel(), *origin, device)
        host = cp.asnumpy(device)
        return host[np.flatnonzero(host[:, 3]), :3]

    def project(self, rays, z, rotation, origin, cfg, scale):
        cp = self._cupy
        profile = self._host_profile
        if profile is None or rays is not profile[0]:
            profile = (rays, np.einsum("ij,ij->i", rays, rays))
            self._host_profile = profile
            self._device_rays = None
        if cp is not None and len(z):
            try:
                if self._device_rays is None:
                    self._device_rays = cp.asarray(np.column_stack((rays, profile[1])))
                return self._project_cuda(self._device_rays, z, rotation, origin, cfg, scale)
            except self._cuda_errors as exc:
                self._fallback(exc)
        return _project(rays, profile[1], z, rotation, origin, cfg, scale)

    def classify(self, points, origin, cfg, plane, supported, terrain, steep):
        evidence = _classify(points, origin, cfg, plane, supported, terrain, steep)
        obs, floor = (_thin(evidence[i][:, :2], cfg.voxel) for i in (0, 5))
        return evidence, obs, floor


_NUMPY_BACKEND = DepthBackend()


def mark_patch(patch, marks_xy):
    """Promote qualified mark cells, preserving all other native evidence."""
    marks = np.asarray(marks_xy).reshape(-1, 2)
    if not len(marks):
        return patch
    grid, x0, y0, res = patch
    rows, cols = grid.shape
    ix = np.floor((marks[:, 0]-x0)/res).astype(int)
    iy = np.floor((marks[:, 1]-y0)/res).astype(int)
    inside = (ix >= 0) & (ix < cols) & (iy >= 0) & (iy < rows)
    if not inside.any():
        return patch
    updated = grid.copy()
    updated[iy[inside], ix[inside]] = 100
    return updated, x0, y0, res


def decision_patch(extra, marks_xy, confirmed_drops_xy, origin, cfg):
    """Build the published grid using costmap-qualified hazards only.

    An unconfirmed raw protrusion or below-plane crossing withholds support.
    Replay calls this with the same persistence/RGB outputs as the live node.
    """
    if "base_floor_patch" not in extra:
        raw = extra.get("raw_elevated_points_base")
        extra["base_floor_patch"] = build_patch(extra["floor_points_base"], np.empty((0, 2)),
                                                origin, cfg,
                                                ambiguous=extra["support_veto"] if raw is None else raw,
                                                below=extra.get("ambiguous_crossings") if raw is not None else None)
    hazards = np.concatenate((np.asarray(marks_xy).reshape(-1, 2),
                              np.asarray(confirmed_drops_xy).reshape(-1, 2)))
    return mark_patch(extra["base_floor_patch"], hazards)

def forward_patch_stats(patch, half_width):
    """Report unobserved and confirmed hazards separately across the front strip."""
    grid, _, y0, resolution = patch
    first = max(0, math.floor((-half_width-y0)/resolution))
    end = min(len(grid), math.ceil((half_width-y0)/resolution))
    confirmed = int(np.count_nonzero(grid[first:end] == 100))
    unsupported = forward_unknown_cells(patch, half_width)
    return {"unknown_floor_cells": unsupported-confirmed,
            "confirmed_hazard_cells": confirmed, "forward_floor_observed": unsupported == 0}

def clearing_rays(floor, hazards, origin, cfg):
    """Free only through contiguous observed radial cells; truncate at raw hazards."""
    if not len(floor):
        return np.empty((0, 2))
    bins = math.ceil(360 / cfg.clear_bin_deg)
    width = 2*math.pi / bins
    start, dr = first_floor_range(cfg.min_range), 0.10
    nr = math.floor((cfg.floor_clear_range - start) / dr)
    if nr < 1:
        return np.empty((0, 2))
    def polar(xy):
        delta = xy - origin[:2]
        az = np.floor((np.arctan2(delta[:, 1], delta[:, 0]) + math.pi) / width).astype(int) % bins
        return az, np.hypot(delta[:, 0], delta[:, 1])
    azi, ranges = polar(floor)
    ridx = np.floor((ranges - start) / dr).astype(int)
    valid = (ridx >= 0) & (ridx < nr)
    counts = np.bincount(azi[valid]*nr + ridx[valid], minlength=bins*nr).reshape(bins, nr)
    supported = np.logical_and.accumulate(counts >= 2, axis=1).sum(axis=1)
    # End at the near edge of the final supported cell (never extrapolate).
    reach = start + (supported - 1)*dr
    if len(hazards):
        az, r = polar(hazards)
        stops = np.full(bins, np.inf)
        np.minimum.at(stops, az, r - cfg.voxel)
        # A return in one bearing also limits clearing the two adjacent rays.
        np.minimum(reach, stops, out=reach)
        np.minimum(reach, np.roll(stops, 1), out=reach)
        np.minimum(reach, np.roll(stops, -1), out=reach)
    ok = (supported > 0) & (reach >= start)
    angles = (np.flatnonzero(ok) + 0.5)*width - math.pi
    return origin[:2] + np.column_stack((np.cos(angles), np.sin(angles))) * reach[ok, None]


class Persistence:
    """Mark cells present in the requested number of recent frames, within one voxel."""
    def __init__(self, frames=3, need=2, voxel=0.05):
        if frames < 1 or not 1 <= need <= frames or voxel <= 0:
            raise ValueError("invalid occupancy persistence")
        self.frames, self.need, self.voxel = frames, need, voxel
        self.history = []

    def update(self, xy):
        xy = np.asarray(xy, float).reshape(-1, 2)
        keys = np.floor(xy / self.voxel).astype(np.int32)
        near = np.array([(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)], np.int32)
        # Frame size is bounded by max_range; packed coordinates also allow negatives.
        def pack(k):
            return (k[..., 0].astype(np.int64) << 32) | k[..., 1].astype(np.uint32)
        current = pack(keys)
        counts = np.ones(len(current), int)
        for past in self.history:
            counts += np.isin(current, past)
        if self.frames > 1:
            dilated = np.unique(pack(keys[:, None, :] + near).ravel())
            self.history = (self.history + [dilated])[-(self.frames - 1):]
        return xy[counts >= self.need]


def process(depth_m, intrinsics, rotation, translation, cfg, extra=None, *, depth_scale=1.0,
            odom_pose=None, elevation=None, stamp_s=None, backend=_NUMPY_BACKEND):
    """Native stereo image -> obstacle xy, drop marks xy, observed floor xy, stats.

    extra['clear'] contains the only endpoints authorized to clear the costmap.
    No surface type or object label is used to grant clearance.
    """
    rays, z = deproject(depth_m, *intrinsics, cfg.decimation)
    origin = np.asarray(translation, np.float32)
    points = backend.project(rays, z, np.asarray(rotation, np.float32), origin, cfg, depth_scale)
    base_R, base_t = (np.eye(3), np.zeros(3)) if odom_pose is None else odom_pose
    plane, fitted, gravity_fit, observed_reference = _floor_reference(points, origin, cfg, base_R)
    # Match all integration and attitude to this capture. With no timestamped
    # pose, only the current frame's surface can contribute to classification.
    accumulated = elevation is not None and odom_pose is not None and stamp_s is not None
    surface = elevation if accumulated else RollingElevation()
    base_R, base_t = np.asarray(base_R), np.asarray(base_t)
    world = points @ base_R.T + base_t
    # Keep registered XYZ in odometry, but anchor elevation to the same measured
    # floor as classification. Keep the absolute grade limit as a second check:
    # a chassis aligned to an actual slope can also see a plane at axle height.
    eye_world = base_R @ origin + base_t
    reference = np.array([0., 0., float(base_t[2])-cfg.base_height])
    if observed_reference:
        normal = base_R @ np.array([-plane[0], -plane[1], 1.])
        if normal[2] >= math.cos(math.radians(cfg.grade_limit_deg)):
            reference[:2] = -normal[:2]/normal[2]
            reference[2] = eye_world[2] + (plane[2]-origin[2])/normal[2]
    axle_floor = reference[2] + reference[:2] @ (base_t[:2]-eye_world[:2])
    sampled = surface.observe(world, base_t, float(stamp_s) if accumulated else 0., cfg,
                              floor=(reference[:2], axle_floor))
    terrain, steep = surface.query(world, cfg, sampled=sampled)
    # Grazing depth samples lie along sparse image rows. A broadly measured
    # ramp can continue beyond the rolling window; credit only actual native
    # samples on that grade. Its fitted height must intersect the wheel-plane
    # band at the camera's horizontal lever arm, which a raised island lacks.
    grade = fit_floor(world,eye_world,cfg,reference,slope_deg=cfg.grade_limit_deg,
                      intercept_limit=cfg.floor_clear_range*math.tan(math.radians(cfg.grade_limit_deg)))
    if grade is not None:
        x, y = world[:, 0]-eye_world[0], world[:, 1]-eye_world[1]
        dh = world[:, 2] - (x*grade[0] + y*grade[1]) - grade[2]
        on_grade = abs(dh) <= cfg.floor_band
        ground_band = cfg.climbable_height+cfg.floor_band
        # A ramp can begin ahead of the rover. Require measurements on that
        # same grade near wheel height, unless its near end already agrees
        # with the calibrated contact plane. A floating flat top lacks both.
        if math.hypot(*grade[:2]) <= math.tan(math.radians(cfg.grade_limit_deg)):
            anchored = abs(grade[2]-reference[2]) <= ground_band
            if not anchored:
                toe = on_grade & (abs(floor_residual(world, eye_world, reference)) <= ground_band)
                anchored = np.count_nonzero(toe) >= 12
            if anchored:
                terrain |= on_grade
                steep &= ~on_grade
    evidence, obs, floor = backend.classify(points, origin, cfg, plane, observed_reference, terrain, steep)
    obstacle_points, raw_elevated, crossings, lower_xy, depression, floor_points, face_points = evidence
    # A single frame can propose a lip; only time-aligned native evidence in
    # odom may promote it. Monocular/ESS and stateless consumers cannot mark drops.
    drops = np.empty((0, 2))
    lips, crests = (drop_geometry(floor_points, crossings, lower_xy, depression, origin, cfg,
                                 row_angle=cfg.decimation/intrinsics[1], camera_height=origin[2]-plane[2],
                                 fitted_floor=fitted)
                    if extra is not None else (np.empty((0, 3)), drops))
    support_veto = np.concatenate((raw_elevated[:, :2], crossings))
    evidence = {"obstacle_points_base": obstacle_points, "obstacle_face_points_base": face_points,
                "raw_elevated_points_base": raw_elevated,
                "floor_points_base": floor_points, "drop_candidates_base": lips, "crest_caution_base": crests,
                "ambiguous_crossings": crossings, "support_veto": support_veto,
                "observed_floor_plane": plane if observed_reference else None}
    patch = decision_patch(evidence, np.empty((0, 2)), drops, origin, cfg)
    if extra is not None:
        extra.update(evidence, points_base=points, floor_patch=patch, floor_plane=fitted,
                     gravity_floor_plane=gravity_fit, reference_plane=plane,
                     clear=clearing_rays(floor_points[:, :2], support_veto, origin, cfg))
    return obs, drops, floor, {
        "valid_fraction": round(len(points)/max(1, len(z)), 3),
        "obstacles": len(obs), "drops": len(drops), "drop_candidates": len(lips),
        "crest_caution_cells": len(crests), "floor": len(floor),
        "below_plane_samples": len(crossings), "raw_elevated_samples": len(raw_elevated),
        "qualified_protrusion_samples": len(obstacle_points),
        "floor_model": fitted is not None,
        "floor_reference": ("gravity_fit" if gravity_fit is not None else "axle_fit" if fitted is not None
                            else "axle_samples" if observed_reference else "gravity_prior"),
        **forward_patch_stats(patch, cfg.corridor_half_width)}
