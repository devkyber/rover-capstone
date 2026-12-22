"""Map-pose feedback in the upright base frame, independent of ROS."""
from dataclasses import dataclass
import math

from rover_core.swerve import Twist2D, reachable


@dataclass(frozen=True)
class ApproachConfig:
    radius_m: float = 0.30
    timeout_s: float = 12.0
    xy_tolerance_m: float = 0.15
    home_xy_tolerance_m: float = 0.10
    yaw_tolerance_deg: float = 3.0
    settle_s: float = 0.30
    position_gain: float = 1.5
    yaw_gain: float = 2.5
    translation_fraction: float = 0.6


def pose_error(pose, goal):
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy, math.remainder(goal[2] - pose[2], math.tau)


class PoseController:
    def __init__(self, config, minimum, maximum, deadband, wheels=(), steer_hold_speed=0.0,
                 independent_axes=False):
        self.config = config
        self.yaw_tolerance = math.radians(config.yaw_tolerance_deg)
        self.wheels = tuple(wheels)
        self.independent_axes = independent_axes or bool(self.wheels)
        self.maximum = (maximum[0] * config.translation_fraction, maximum[1] * config.translation_fraction, maximum[2])
        self.reverse = (-minimum[0] * config.translation_fraction, -minimum[1] * config.translation_fraction, -minimum[2])
        # A tiny command in a new direction needs enough wheel speed to
        # release the drive's steer hold. For spin the pivot speed is r*wz.
        spin_hold = (steer_hold_speed / min(math.hypot(w.x, w.y) for w in wheels)
                     if wheels else 0.0)
        self.floor = tuple(max(math.nextafter(d, math.inf), hold)
                           for d, hold in zip(deadband, (steer_hold_speed, steer_hold_speed, spin_hold)))
        self.reset()

    def reset(self):
        self.axis = None
        self.settled_since = None

    def _speed(self, effort, axis):
        if effort == 0.0:
            return 0.0
        cap = self.maximum[axis] if effort > 0 else self.reverse[axis]
        return math.copysign(min(cap, max(abs(effort), self.floor[axis])), effort)

    def within_tolerance(self, pose, goal):
        x, y, yaw = pose_error(pose, goal)
        return self._position_ok(x, y) and abs(yaw) <= self.yaw_tolerance

    def _position_ok(self, x, y):
        return math.hypot(x, y) <= self.config.xy_tolerance_m

    def step(self, pose, goal, pose_time):
        """Return (base twist, settled) with simultaneous XY/yaw acceptance."""
        if pose is None or not all(map(math.isfinite, pose)):
            self.reset()
            return Twist2D(), False
        x, y, yaw = pose_error(pose, goal)
        cfg = self.config
        xy_ok = self._position_ok(x, y)
        yaw_ok = abs(yaw) <= self.yaw_tolerance
        if xy_ok and yaw_ok:
            if self.settled_since is None:
                self.settled_since = pose_time
            return Twist2D(), pose_time - self.settled_since >= cfg.settle_s
        self.settled_since = None
        effort = (0.0 if xy_ok else x * cfg.position_gain,
                  0.0 if xy_ok else y * cfg.position_gain,
                  0.0 if yaw_ok else yaw * cfg.yaw_gain)
        if not self.independent_axes:
            # Keep the requested travel direction during saturation. Avoid
            # amplifying a tiny transverse component through the deadband.
            caps = [self.maximum[i] if v > 0 else self.reverse[i] for i, v in enumerate(effort[:2])]
            ratio = max(1.0, *(abs(v) / cap for v, cap in zip(effort[:2], caps)))
            return Twist2D(effort[0] / ratio, effort[1] / ratio, self._speed(effort[2], 2)), False

        # A diagonal or a tight arc may be mechanically impossible. Finish
        # one body-axis correction at a time, holding the axis across ticks
        # until it is small enough to switch without chattering.
        order = [0, 1] if abs(x) >= abs(y) else [1, 0]
        if self.axis in order and abs((x, y)[self.axis]) > cfg.xy_tolerance_m / 2:
            order.remove(self.axis)
            order.insert(0, self.axis)
        for axis in (*order, 2):
            if effort[axis]:
                values = [0.0, 0.0, 0.0]
                values[axis] = self._speed(effort[axis], axis)
                twist = Twist2D(*values)
                if reachable(twist, self.wheels):
                    self.axis = axis
                    return twist, False
        return Twist2D(), False
