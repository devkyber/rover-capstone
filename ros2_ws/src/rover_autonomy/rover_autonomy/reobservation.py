"""Find a short, clearance-preserving view of an odom-registered memory cell."""
from dataclasses import dataclass
import math

import numpy as np

from .escape import free_distance


def axes(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class CameraView:
    origin: tuple
    yaw: float
    near: float
    half_tangent: float

    def constraints(self, points, yaw):
        """Nonnegative margins for near plane and both sides of the horizontal FOV."""
        relative = (points @ axes(yaw) - self.origin) @ axes(self.yaw)
        forward, side = relative.T
        return np.stack((forward-self.near, forward*self.half_tangent-side,
                          forward*self.half_tangent+side), axis=-1)


def cell_keys(points, voxel):
    ij = np.floor(points/voxel).astype(np.int64)
    return (ij[:, 0] << 32) | (ij[:, 1] & 0xffffffff)


def memory_blockers(cloud_odom, candidates, pose, laser, half, margin, voxel, demand=(0., 0.)):
    """Select each retained blocker independently; other returns constrain routing."""
    distance = float(np.linalg.norm(demand))*.30
    heading = math.atan2(demand[1], demand[0])
    def blocking(points):
        if distance < 1.e-6:
            return np.all(np.abs(points) <= half+margin, axis=1)
        return np.array([free_distance(p[None,:], heading, *half, margin, distance)
                         < distance-1.e-6 for p in points], dtype=bool)
    if not len(candidates) or not len(cloud_odom):
        return candidates[:0]
    local = (cloud_odom-pose[:2]) @ axes(pose[2])
    keys = cell_keys(cloud_odom[blocking(local)], voxel)
    possible = cell_keys(candidates, voxel)
    return candidates[np.isin(possible, keys)]


def projected_blockers(arc, curvature, start, grid, origin, resolution, half, swept_half,
                       cloud, candidates, laser, voxel):
    """Attribute an RPP projected footprint to memory at the local costmap's own resolution.

    Return None when no terminal collision is evidenced. An empty array means
    a real or unattributed obstruction vetoes inspection along this arc.
    Coordinates are in odometry. Humble's translating RPP advances by signed
    arc length and constant curvature, but publishes positions without yaw.
    """
    delta = np.diff(np.vstack((start[:2], arc)), axis=0)
    lengths = np.linalg.norm(delta, axis=1)
    if (len(lengths) == 0 or len(lengths) > 32 or not np.isfinite(lengths).all()
            or np.any(lengths < .005) or np.any(lengths > .15) or lengths.sum() > 1.):
        return None
    signed = 1. if (delta[0] @ axes(start[2]))[0] >= 0. else -1.
    yaw = start[2] + signed * curvature * np.cumsum(lengths)
    headings = np.r_[start[2], yaw[:-1]]
    expected = signed * lengths[:, None] * np.column_stack((np.cos(headings), np.sin(headings)))
    if np.any(np.linalg.norm(delta-expected, axis=1) > .005):
        return None
    half = np.asarray(half)
    corner = np.array([[1,1], [-1,1], [-1,-1], [1,-1]])*half
    edge = []
    for a,b in zip(corner, np.roll(corner,-1,axis=0)):
        edge.extend(np.linspace(a,b,math.ceil(4*np.linalg.norm(b-a)/resolution)+1))
    boundary = np.floor((np.asarray(edge) @ axes(yaw[-1]).T + arc[-1]-origin)/resolution).astype(int)
    # The disk encloses every corner at every orientation between samples.
    # Include cell extent and sample spacing so a source between poses vetoes.
    centres = np.vstack((start[:2], arc))
    radius = np.linalg.norm(swept_half) + resolution/math.sqrt(2.) + .5*max(lengths)
    low = np.floor((centres.min(axis=0)-radius-origin)/resolution).astype(int)
    high = np.floor((centres.max(axis=0)+radius-origin)/resolution).astype(int)
    if np.any(low < 0) or np.any(high >= np.array(grid.shape[::-1])):
        return None
    lethal_boundary = boundary[grid[boundary[:,1],boundary[:,0]] == 100]
    if not len(lethal_boundary):
        return None

    def in_sweep(points):
        return np.any(np.linalg.norm(points[:,None]-centres[None,:],axis=2) <= radius,axis=1)
    if in_sweep(laser).any():
        return candidates[:0]
    near = cloud[in_sweep(cloud)]
    keys = cell_keys(near,voxel)
    possible = cell_keys(candidates,voxel)
    if not len(keys) or not np.isin(keys, possible).all():
        return candidates[:0]
    # Every lethal cell must contain a candidate witness in this master
    # grid. No nearest-neighbour dilation into an adjacent static/laser cell.
    rows, cols = np.nonzero(grid[low[1]:high[1]+1,low[0]:high[0]+1] == 100)
    ij = np.column_stack((cols,rows)) + low
    ij = ij[in_sweep(origin+(ij+.5)*resolution)]
    occupied = np.floor((near-origin)/resolution).astype(int)
    width = grid.shape[1]
    if not np.isin(ij[:,1]*width+ij[:,0], occupied[:,1]*width+occupied[:,0]).all():
        return candidates[:0]
    hits = np.isin(occupied[:,1]*width+occupied[:,0], lethal_boundary[:,1]*width+lethal_boundary[:,0])
    return candidates[np.isin(possible,keys[hits])]


def turn_clear(points, yaw, half, margin):
    """Enclose the continuous rectangle sweep between adjacent yaw samples."""
    if abs(yaw) < 1.e-6:
        return True
    radius = np.linalg.norm(half)
    near = points[np.linalg.norm(points, axis=1) <= radius+margin]
    if not len(near):
        return True
    count = max(1, math.ceil(abs(yaw)/math.radians(3.)))
    # During each interval any point on the rectangle moves by at most this
    # distance from the middle pose. Include the end poses explicitly.
    half_interval = abs(yaw)/(2*count)
    pad = 2*radius*math.sin(half_interval/2)
    angles = np.r_[0., yaw, (np.arange(count)+.5)*yaw/count]
    c, s = np.cos(angles)[:,None], np.sin(angles)[:,None]
    x = near[:,0]*c + near[:,1]*s
    y = near[:,1]*c - near[:,0]*s
    gap = np.hypot(np.maximum(0., abs(x)-half[0]), np.maximum(0., abs(y)-half[1]))
    return bool(np.all(gap[:2] >= margin) and np.all(gap[2:] >= margin+pad))


@dataclass(frozen=True)
class ViewPlan:
    heading: float
    distance: float
    yaw: float


def plan_view(targets, points, camera, half, margin, headings, *, max_slide=.75, allow_stationary=True):
    """Minimum translation plus swept-corner arc among reachable slide/turn views.

    Inspect the nearest group first when a single view cannot capture every
    blocker. Honor every observed point, including the targets, on both legs.
    """
    if not len(targets) or not len(points):
        return None
    half = np.asarray(half)
    if allow_stationary and np.all(camera.constraints(targets, 0.) >= 0.):
        return ViewPlan(0., 0., 0.)
    nearest = targets[np.linalg.norm(targets, axis=1).argmin()]
    group = targets[np.linalg.norm(targets-nearest, axis=1) <= .15]
    yaws = np.deg2rad(np.arange(-180, 181, 10))
    radius = np.linalg.norm(half)
    headings = np.asarray(headings)
    movements = np.column_stack((np.cos(headings),np.sin(headings)))
    slide_limit = {}
    previous_count = -1
    for wanted in (targets, group, nearest[None,:]):
        if len(wanted) == previous_count:
            continue
        previous_count = len(wanted)
        plans = []
        for yaw in yaws:
            initial = camera.constraints(wanted, yaw)
            if np.all(initial >= 0.) and abs(yaw) >= 1.e-6 and (allow_stationary or
                    np.linalg.norm(np.asarray(camera.origin) @ (axes(yaw).T-np.eye(2))) >= .05):
                plans.append((radius*abs(yaw), 0., 0., yaw))
                continue
            slope = camera.constraints(wanted[0]-movements, yaw) - initial[0]
            minimum = initial.min(axis=0)
            # The constraints in each slide distance are affine. Intersect
            # all three half-lines per heading, including parallel boundaries.
            ratio = -minimum / np.where(abs(slope)>1.e-9, slope, 1.)
            lower = np.maximum(0., np.max(np.where(slope>1.e-9, ratio, -np.inf), axis=1))
            upper = np.minimum(max_slide,np.min(np.where(slope < -1.e-9, ratio, np.inf), axis=1))
            step = np.maximum(lower+.015, .06 if abs(yaw) < 1.e-6 else 0.)
            ok = (step <= upper) & ~np.any((minimum < 0) & (slope <= 1.e-9), axis=1)
            plans.extend((d+radius*abs(yaw), h, d, yaw) for h,d in zip(headings[ok],step[ok]))
        for _, h, step, yaw in sorted(plans):
            if step:
                if h not in slide_limit:
                    slide_limit[h] = free_distance(points, h, *half, margin, max_slide)
                if slide_limit[h] < step-1.e-6:
                    continue
            delta = step*np.array([math.cos(h), math.sin(h)])
            if turn_clear(points-delta, yaw, half, margin):
                return ViewPlan(h, step, yaw)
    return None
