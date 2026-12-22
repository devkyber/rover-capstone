"""Quasi-static terrain contact and bounded rollover for the ROS simulator."""
from dataclasses import dataclass
import math
from typing import NamedTuple

from .world import TerrainPatch


# Low-speed step and low-grip grade envelope: docs/06_autonomy.md.
# Drop and static tip limits: historical MuJoCo study in docs/09_simulation.md.
STEP_M = 0.025
CLIMB_PITCH = math.radians(18)
CLIMB_ROLL = math.radians(25)
FLIP_DROP_M = 0.30
TIP_PITCH = math.radians(68)
TIP_ROLL = math.radians(76)
FALLBACK_BELLY_M = 0.02
CONTACT_RELEASE_M = 0.01  # Require actual footprint motion to rearm an episode.


class ContactEpisodes:
    """Count rejected steps and distinct contacts despite wheel/servo jitter."""

    def __init__(self, footprint):
        self.radius = math.hypot(*footprint)
        self.steps = 0
        self.pose = self.key = None

    def observe(self, hit, patch, pose):
        if hit:
            self.steps += 1
            key = hit, patch
            started = key != self.key
            self.pose, self.key = pose, key
            return started
        if self.pose is not None:
            angle = math.remainder(pose[2] - self.pose[2], math.tau)
            travel = math.dist(pose[:2], self.pose[:2]) + self.radius * abs(angle)
            if travel >= CONTACT_RELEASE_M:
                self.pose = self.key = None
        return False


class Contact(NamedTuple):
    bx: float
    by: float
    x: float
    y: float
    yaw: float
    z: float
    patch: TerrainPatch | None


class Attitude(NamedTuple):
    z: float = 0.0              # support plane height at the chassis centre
    roll: float = 0.0
    pitch: float = 0.0


class Support(NamedTuple):
    contacts: tuple[Contact, ...]
    attitude: Attitude


class Fall(NamedTuple):
    cause: str
    landing: tuple[float, float, float]
    depth: float


class TerrainAdvance(NamedTuple):
    support: Support
    hit: str | None = None
    fall: Fall | None = None
    hit_patch: TerrainPatch | None = None


_FLAT_ADVANCE = TerrainAdvance(Support((), Attitude()))


def wheel_contacts(world, wheels, angles, pose, inverted, axis, sample=True):
    """Tyre centres projected into the level heading frame and then the world."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    fx = -1 if inverted and axis == "pitch" else 1
    fy = -1 if inverted and axis == "roll" else 1
    for wheel in wheels:
        a = angles.get(wheel.name, 0.0)
        ca, sa = math.cos(a), math.sin(a)
        bx, by = fx * (wheel.x - wheel.offset * sa), fy * (wheel.y + wheel.offset * ca)
        wx, wy = x + c * bx - s * by, y + s * bx + c * by
        z, patch = world.surface_at(wx, wy) if sample else (0.0, None)
        yield Contact(bx, by, wx, wy, yaw + math.atan2(fy * sa, fx * ca), z, patch)


def _attitude(points):
    """Fit a plane in the heading frame and lift it clear of the highest contact."""
    n = len(points)
    if not n:
        return Attitude()
    if all(p.z == points[0].z for p in points):
        return Attitude(points[0].z)
    mx = sum(p.bx for p in points) / n
    my = sum(p.by for p in points) / n
    mz = sum(p.z for p in points) / n
    xx = xy = yy = xz = yz = 0.0
    for p in points:
        x, y, z = p.bx - mx, p.by - my, p.z - mz
        xx += x*x
        xy += x*y
        yy += y*y
        xz += x*z
        yz += y*z
    det = xx*yy - xy*xy
    if det <= 1e-12:
        return Attitude(max(p.z for p in points))
    gx, gy = (yy*xz - xy*yz) / det, (xx*yz - xy*xz) / det
    z = max(p.z - gx*p.bx - gy*p.by for p in points)
    return Attitude(z, math.atan2(gy, math.hypot(1.0, gx)), -math.atan(gx))


class TerrainModel:
    def __init__(self, world, wheels, axis, footprint, body_half=(0.0, 0.0)):
        self.world, self.wheels, self.axis = world, wheels, axis
        self.footprint = footprint
        hx, hy = body_half
        self.belly_points = ((0.0, 0.0),) + (tuple((x, y) for x in (-hx, hx) for y in (-hy, hy))
                                             if hx > 0 and hy > 0 else ())

    def support(self, pose, angles, inverted):
        if not self.world.has_terrain:
            return _FLAT_ADVANCE.support
        points = tuple(wheel_contacts(self.world, self.wheels, angles, pose, inverted, self.axis))
        # Before the centre passes a deep rim, the missing wheels do not
        # instantly jump to the bottom. Keep the upper support across the gap.
        deep = [p.patch for p in points if p.patch in self.world.drop_patches and p.z <= -FLIP_DROP_M]
        if deep and len(deep) < len(points):
            upper = min(p.z for p in points if p.patch not in deep)
            attitude = _attitude(tuple(p._replace(z=upper) if p.patch in deep else p for p in points))
        else:
            attitude = _attitude(points)
        return Support(points, attitude)

    def advance(self, before, pose, angles, inverted, belly_clearance):
        if not self.world.has_terrain:
            return _FLAT_ADVANCE
        after = self.support(pose, angles, inverted)
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        centre_z, patch = self.world.surface_at(x, y)
        if (patch in self.world.drop_patches and centre_z <= -FLIP_DROP_M
                and sum(p.patch is patch for p in after.contacts) >= 2
                and any(p.patch is not patch for p in before.contacts)):
            # Put the footprint clear of the rim on the lower floor so the
            # same ledge cannot cause a second flip on the next physics tick.
            ax, ay = patch.local(x, y)
            ca, sa = abs(c*patch.c + s*patch.s), abs(s*patch.c - c*patch.s)
            hx, hy = self.footprint
            room_x = patch.hx - (ca*hx + sa*hy)
            room_y = patch.hy - (sa*hx + ca*hy)
            if min(room_x, room_y) <= 0:
                return TerrainAdvance(before, "drop", hit_patch=patch)
            ax = max(-room_x, min(room_x, ax))
            ay = max(-room_y, min(room_y, ay))
            landing = (patch.x + patch.c*ax - patch.s*ay, patch.y + patch.s*ax + patch.c*ay, yaw)
            return TerrainAdvance(after, "drop", Fall("drop_edge", landing, -centre_z), patch)

        for old, new in zip(before.contacts, after.contacts):
            if new.z <= old.z:
                continue
            if (old.patch in self.world.drop_patches and old.z <= -FLIP_DROP_M
                    and any(p.patch is not old.patch for p in before.contacts)):
                continue   # this wheel was hanging above the deep floor and can retreat onto the rim
            dx, dy = new.x - old.x, new.y - old.y
            grade_rise = max((p.gx*dx + p.gy*dy for p in (old.patch, new.patch) if p is not None), default=0.0)
            grade_rise = max(0.0, grade_rise)
            if new.z - old.z - grade_rise > STEP_M + 1e-9:
                if old.patch in self.world.drop_patches:
                    return TerrainAdvance(before, "drop", hit_patch=old.patch)
                return TerrainAdvance(before, "low", hit_patch=new.patch)
            if new.patch is not None:
                gx, gy = new.patch.gx, new.patch.gy
                along, side = c*gx + s*gy, -s*gx + c*gy
                if abs(math.atan(along)) > CLIMB_PITCH + 1e-9 or abs(math.atan(side)) > CLIMB_ROLL + 1e-9:
                    return TerrainAdvance(before, "grade", hit_patch=new.patch)

        z, roll, pitch = after.attitude
        if ((abs(pitch) >= TIP_PITCH or abs(roll) >= TIP_ROLL)
                and abs(before.attitude.pitch) < TIP_PITCH and abs(before.attitude.roll) < TIP_ROLL
                and any(new.z < old.z for old, new in zip(before.contacts, after.contacts))):
            return TerrainAdvance(after, "drop", Fall("tip_angle", pose, max(0.0, before.attitude.z - z)))

        if self.world.raised_patches:
            gx, gy = -math.tan(pitch), math.tan(roll) / math.cos(pitch)
            for bx, by in self.belly_points:
                ground, patch = self.world.surface_at(x + c*bx - s*by, y + s*bx + c*by)
                if ground > z + gx*bx + gy*by + belly_clearance + 1e-9:
                    return TerrainAdvance(before, "low", hit_patch=patch)
        return TerrainAdvance(after)


@dataclass(frozen=True)
class Tumble:
    start_time: float
    duration: float
    start_pose: tuple[float, float, float]
    end_pose: tuple[float, float, float]
    start_attitude: Attitude
    end_attitude: Attitude
    start_angle: float

    def at(self, now):
        f = min(1.0, max(0.0, (now - self.start_time) / self.duration))
        if f >= 1.0:
            return self.end_pose, self.end_attitude, self.start_angle + math.pi, True
        blend = f*f*(3 - 2*f)
        pose = tuple(a + blend*(b-a) for a, b in zip(self.start_pose, self.end_pose))
        attitude = Attitude(*(a + blend*(b-a) for a, b in zip(self.start_attitude, self.end_attitude)))
        return pose, attitude, self.start_angle + math.pi*f, False
