"""Layer 0 drive logic, hardware-free: twist + flip + measured steering -> raw goals.

Raw units are DYNAMIXEL X-series Protocol 2.0:
  position  4096 counts per turn          (Goal/Present Position)
  velocity  0.229 rev/min per count       (Goal/Present Velocity)
  current   2.69 mA per count on XM430, 1.34 mA on XH430 (set per model)

Steering runs in Extended Position Mode, so a goal may be outside 0..4095.
At startup the configured straight-ahead zero is moved by whole turns to the
copy nearest the present position (`effective_zero`), which keeps the wheel
from spinning a full turn to reach "zero" after a power cycle.
"""
from dataclasses import dataclass
import math
import time

from rover_core.swerve import (DEFAULT_STEERING_SEAM, Twist2D, UnreachableSteering,
                              Wheel, contact_sign, limit_twist, wheel_commands)

POS_TO_RAD = 2 * math.pi / 4096
VEL_TO_RADS = 0.229 * 2 * math.pi / 60
D200_NOMINAL_RADIUS_M = 0.100


class SteeringFeedbackError(ValueError):
    """A measured steering angle is outside the configured travel range."""


def steering_limits_required(radius, configured=False):
    return configured or radius >= D200_NOMINAL_RADIUS_M


def configured_steering_limits(vehicle):
    """Steering limits in the same units and encoder steps used by the drive."""
    drive = SwerveDrive(
        [WheelConfig(name=name, **wheel) for name, wheel in vehicle["wheels"].items()],
        vehicle["wheel_radius"], vehicle.get("max_drive_raw", 70),
        steer_asymmetric_limits=vehicle.get("steer_asymmetric_limits", False),
        steer_outward_only=vehicle.get("steer_outward_only", False))
    return [[w.name, w.x, w.y, w.offset, w.steer_min, w.steer_max] for w in drive.geometry]


@dataclass
class WheelConfig:
    name: str
    drive_id: int
    steer_id: int
    x: float
    y: float
    drive_sign: int = 1        # +1 if positive Goal Velocity pushes the chassis forward at steer 0
    steer_sign: int = 1        # +1 if positive Goal Position turns the wheel counter-clockwise seen from above
    steer_zero: int = 2048     # Present Position when the wheel points straight ahead
    steer_limit_deg: float = 90.0  # symmetric travel or the outward bound for asymmetric steering
    offset: float = 0.0        # m, tyre contact beside the steering axis along the axle, +left
    steer_inward_limit_deg: float = 0.0


def effective_zero(zero, present):
    """Copy of `zero` (mod 4096) nearest to `present`."""
    k = round((present - zero) / 4096)
    return zero + 4096 * k


class SwerveDrive:
    """The last command stays in force until a new one or an E-STOP arrives.

    This class has no command timeout; drive_node clears a silent source.
    """

    def __init__(self, wheels, radius, max_drive_raw, steer_hold_speed=0.0, steer_deadband_deg=0.0,
                 steer_outward_only=False, *, steer_asymmetric_limits=False):
        self.steer_hold_speed = steer_hold_speed
        self.steer_deadband = math.radians(steer_deadband_deg)
        self.wheels = wheels
        self.radius = radius
        self.max_drive_raw = max_drive_raw
        self.steer_asymmetric_limits = steering_limits_required(radius, steer_asymmetric_limits or steer_outward_only)
        self.steering_blocked = ""
        self.estop = False
        self.geometry = [self._wheel_geometry(w) for w in wheels]
        self._geometry_by_name = {w.name: w for w in self.geometry}
        self.steer_outward_only = self.steer_asymmetric_limits and all(
            w.steer_min == 0.0 or w.steer_max == 0.0 for w in self.geometry)
        self.steer_limits_deg = {w.name: (math.degrees(w.steer_min), math.degrees(w.steer_max))
                                 for w in self.geometry}
        self.zero = {w.name: w.steer_zero for w in wheels}
        self._twist = Twist2D()
        self._stamp = None
        self._holding = False
        self._last_steer = {w.name: 0.0 for w in wheels}

    def _wheel_geometry(self, w):
        limit = math.radians(w.steer_limit_deg)
        if not self.steer_asymmetric_limits:
            return Wheel(w.name, w.x, w.y, w.offset, -limit, limit)
        if (not all(map(math.isfinite, (w.x, w.offset))) or not w.x or not w.offset
                or not 0.0 < w.steer_limit_deg <= 180.0 or not 0.0 <= w.steer_inward_limit_deg <= 180.0
                or w.steer_sign not in (-1, 1)):
            raise ValueError(f"{w.name}: asymmetric steering needs a pivot, signed offset and valid servo limits")
        # The tyre's x shift is -offset*sin(steer). The outward direction
        # increases abs(pivot_x). Quantize both bounds toward straight ahead.
        outward = math.floor(w.steer_limit_deg * 4096 / 360) * POS_TO_RAD
        inward = math.floor(w.steer_inward_limit_deg * 4096 / 360) * POS_TO_RAD
        low, high = (-outward, inward) if (w.x > 0) == (w.offset > 0) else (-inward, outward)
        return Wheel(w.name, w.x, w.y, w.offset, low, high)

    def _check_steering_limits(self, angles):
        if not self.steer_asymmetric_limits:
            return
        for w in self.geometry:
            angle = angles[w.name]
            if not w.steer_min <= angle <= w.steer_max:
                raise SteeringFeedbackError(
                    f"{w.name} steering {math.degrees(angle):.2f} deg outside "
                    f"[{math.degrees(w.steer_min):.2f}, {math.degrees(w.steer_max):.2f}]")

    # ── inputs ────────────────────────────────────────────────────────
    def set_startup_positions(self, present_steer_raw, *, align=False):
        """present_steer_raw: {name: Present Position} read before torque on."""
        self._holding = False
        for w in self.wheels:
            self.zero[w.name] = effective_zero(w.steer_zero, present_steer_raw[w.name])
            self._last_steer[w.name] = self.steer_angle(w, present_steer_raw[w.name])
        if not align:
            self._check_steering_limits(self._last_steer)

    def command(self, twist, now=None):
        if self.estop:
            return
        self._twist = twist
        self._stamp = time.monotonic() if now is None else now

    def clear_command(self):
        self._twist = Twist2D()
        self._stamp = None
        self.steering_blocked = ""

    def command_age(self, now=None):
        if self._stamp is None:
            return math.inf
        return (time.monotonic() if now is None else now) - self._stamp

    # ── conversions ───────────────────────────────────────────────────
    def steer_angle(self, w, present_raw):
        return w.steer_sign * (present_raw - self.zero[w.name]) * POS_TO_RAD

    def steer_goal_raw(self, w, angle):
        if self.steer_asymmetric_limits:
            geometry = self._geometry_by_name[w.name]
            angle = min(max(angle, geometry.steer_min), geometry.steer_max)
        return int(round(self.zero[w.name] + w.steer_sign * angle / POS_TO_RAD))

    # ── one control cycle ─────────────────────────────────────────────
    def set_estop(self, on):
        self.estop = bool(on)
        if on:
            self.clear_command()

    def _hold_steering(self, measured):
        if not self._holding:
            self._last_steer = measured
            self._holding = True
        return ({w.name: self.steer_goal_raw(w, self._last_steer[w.name]) for w in self.wheels},
                {w.name: 0 for w in self.wheels})

    def step(self, present_steer_raw, inverted, axis="roll", steer_rate=None):
        """Returns ({name: steer goal raw}, {name: drive goal raw}).

        steer_rate: {name: rad/s} measured steering rates; with an offset
        wheel the tyre must roll while the wheel steers.
        """
        twist = self._twist
        measured = {w.name: self.steer_angle(w, present_steer_raw[w.name]) for w in self.wheels}
        if self.estop:
            self._check_steering_limits(measured)
        self.steering_blocked = ""
        if twist.vx == twist.vy == twist.wz == 0.0:
            return self._hold_steering(measured)
        steer_rate = steer_rate or {}
        if self.steer_asymmetric_limits:
            # Every source (operator, autonomy, escape) gets the nearest reachable
            # twist: an arc eased wider or a diagonal moved to the nearest crab
            # direction, instead of all wheels held (rover_core/swerve.py limit_twist).
            twist = limit_twist(twist, self.geometry)
            if twist.vx == twist.vy == twist.wz == 0.0:
                return self._hold_steering(measured)
        try:
            cmds = wheel_commands(twist, self.geometry, self.radius,
                                  previous=self._last_steer, inverted=inverted, axis=axis,
                                  steer_rate=steer_rate, hold_speed=self.steer_hold_speed,
                                  deadband=self.steer_deadband,
                                  seam=0.0 if self.steer_asymmetric_limits else DEFAULT_STEERING_SEAM)
        except UnreachableSteering as exc:
            if not self.steer_asymmetric_limits:
                raise
            # Not expected after limit_twist; hold rather than guess a motion.
            self.steering_blocked = str(exc)
            return self._hold_steering(measured)
        self._holding = False
        steer_goal, drive_rad = {}, {}
        for w, c in zip(self.wheels, cmds):
            self._last_steer[w.name] = c.steer
            steer_goal[w.name] = self.steer_goal_raw(w, c.steer)
            # Do not push a wheel sideways while it is still turning to its heading.
            align = max(0.0, math.cos(c.steer - measured[w.name]))
            # The swing of an offset tyre around its steering axis is not
            # held back: rolling with it is what keeps the turn scrub-free.
            swing = contact_sign(inverted) * -w.offset * steer_rate.get(w.name, 0.0) / self.radius
            drive_rad[w.name] = (c.rate - swing) * align + swing
        # Scale all wheels together so the twist keeps its direction at the limit.
        raw = {w.name: w.drive_sign * drive_rad[w.name] / VEL_TO_RADS for w in self.wheels}
        peak = max((abs(v) for v in raw.values()), default=0.0)
        scale = min(1.0, self.max_drive_raw / peak) if peak > 0 else 1.0
        drive_goal = {k: int(round(v * scale)) for k, v in raw.items()}
        return steer_goal, drive_goal

    def max_speed_mps(self):
        return self.max_drive_raw * VEL_TO_RADS * self.radius
