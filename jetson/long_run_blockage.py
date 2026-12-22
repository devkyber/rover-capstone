"""Recognize controller refusal at the start of a path, independently of wheel demand."""
import math

import numpy as np


def local_cells(grid, resolution, origin, pose, radius):
    """Return nearby lethal cell centres in the current base frame."""
    if (not 0 < resolution <= .2 or not np.isfinite((*origin, *pose, radius)).all()
            or grid.ndim != 2 or radius <= 0):
        return None
    x, y, yaw = pose
    ix, iy = np.floor((np.array([x,y])-origin)/resolution).astype(int)
    n = math.ceil(radius/resolution)+1
    if ix < n or iy < n or ix+n >= grid.shape[1] or iy+n >= grid.shape[0]:
        return None
    rows, cols = np.nonzero(grid[iy-n:iy+n+1, ix-n:ix+n+1] == 100)
    xy = (np.column_stack((cols,rows)) + (ix-n,iy-n) + .5)*resolution + origin - (x,y)
    c, s = math.cos(yaw), math.sin(yaw)
    return xy @ np.array([[c,-s],[s,c]])


def at_boundary(points, half, resolution):
    if points is None or not len(points):
        return False
    gap = np.max(np.abs(points)-half,axis=1)
    return bool((np.abs(gap) <= resolution/math.sqrt(2)).any())


class Refusal:
    """Require repeated fresh pursuit requests, no controller motion and a fixed origin."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.first = self.last = self.motion = -math.inf
        self.origin = None
        self.count = 0

    def request(self, now, pose):
        if pose is None:
            self.reset()
            return
        if (self.origin is None or now-self.last > .65 or now < self.last
                or math.dist(self.origin[:2], pose[:2]) > .025
                or abs(math.remainder(self.origin[2]-pose[2], math.tau)) > .08):
            self.first, self.origin, self.count = now, tuple(pose), 0
        self.count += 1
        self.last = now

    def ready(self, now):
        return (self.count >= 5 and 0 <= now-self.last < .32
                and now-max(self.first,self.motion) >= .85)


def straight_bound(config, max_angle_deg=4.):
    """Conservatively enclose every tyre for all angles in the tracking band."""
    angle = math.sin(math.radians(max_angle_deg))
    radius = max(config["wheel_radius"], config["tyre_outer_radius"])
    hx,hy = config["footprint_half"]
    names = set(config["wheels"])
    if len(names) != 4:
        return frozenset()
    for wheel in config["wheels"].values():
        side = abs(wheel["offset"])+config["tyre_width"]/2
        if (abs(wheel["x"])+radius+side*angle > hx
                or abs(wheel["y"])+side+radius*angle > hy):
            return frozenset()
    return frozenset(names)


def tracking_straight(status, wheels):
    if (len(wheels)!=4 or not isinstance(status,dict) or status.get("ready") is not True
            or status.get("estop") is not False or status.get("steering_aligning") is not False
            or status.get("steering_blocked") or status.get("error")
            or status.get("bus_failures") != 0):
        return False
    for key in ("steer_deg","steer_command_deg"):
        angles = status.get(key)
        if (not isinstance(angles,dict) or set(angles)!=wheels
                or not all(type(v) in (float,int) and abs(v)<=3. for v in angles.values())):
            return False
    return True


def rear_approach(carrot, target, pose):
    """A short straight retreat must advance both the live path and active goal."""
    if target is None or pose is None or len(target)<2 or len(pose)<3:
        return False
    x,y = carrot
    dx,dy = target[0]-pose[0],target[1]-pose[1]
    distance = math.hypot(dx,dy)
    if not all(map(math.isfinite,(x,y,dx,dy,pose[2]))) or distance < .65:
        return False
    return (x <= -.25 and abs(y) <= -.5*x and
            dx*math.cos(pose[2])+dy*math.sin(pose[2]) < -.65*distance)
