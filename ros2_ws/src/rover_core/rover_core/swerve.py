"""Four-wheel independent-steering (swerve) kinematics, flip-aware.

Pure Python + math only, so it runs and is tested without ROS or hardware.

Frames
------
chassis_link  fixed to the body. Wheel positions and steering angles are
              always expressed here, whichever face is down.
base_link     the upright frame used by planners and operators. When the
              chassis is inverted, base_link <- chassis_link is a 180 deg
              rotation about the flip axis (see rover_core.flip).

Command path:  base twist -> chassis twist -> per-wheel (steer, wheel rate).
Odometry path: per-wheel (steer, steer rate, wheel rate) -> chassis twist
               (weighted least squares; the residual is a slip indicator)
               -> base twist.

Wheel model (docs/04_kinematics_and_flip.md):
    p_i = s_i + R(delta_i) d_i                  contact point, d_i = (0, e_i)
    u_i = v + wz * J p_i + delta_dot_i * J R(delta_i) d_i
    t(delta_i) . u_i = c * omega_i * r          rolling
    n(delta_i) . u_i = 0                        no side slip
where J = [[0, -1], [1, 0]], t = (cos, sin), n = (-sin, cos), and the contact
sign c is +1 upright and -1 inverted (the ground touches the other side of
the tyre, so the same chassis-frame ground speed needs the opposite spin).

The contact sits e_i beside the steering axis along the wheel axle (an
offset, side-mounted wheel). Because J R d = -e t, the offset never changes
the steering angle (n . J R d = 0); it only adds -e (wz + delta_dot) to the
rolling speed: the tyre swings around the axis when the body yaws or the
wheel steers.
"""
from dataclasses import dataclass
import math

DEFAULT_STEERING_SEAM = math.radians(12.0)


@dataclass(frozen=True)
class Wheel:
    name: str
    x: float                 # steering pivot in chassis_link, m
    y: float
    offset: float = 0.0      # contact e beside the steering axis along the axle, +left at steer 0, m
    steer_min: float = -math.pi / 2
    steer_max: float = math.pi / 2


@dataclass(frozen=True)
class Twist2D:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


@dataclass(frozen=True)
class WheelCommand:
    name: str
    steer: float             # rad, chassis frame
    rate: float              # wheel spin, rad/s (sign already includes contact)


class UnreachableSteering(ValueError):
    """Neither rolling direction fits a wheel's steering interval."""


@dataclass(frozen=True)
class WheelMeasurement:
    name: str
    steer: float             # rad (Present Position)
    steer_rate: float        # rad/s (Present Velocity of the steering servo)
    rate: float              # wheel spin rad/s (Present Velocity of the drive servo)
    weight: float = 1.0      # 0 removes the wheel (lost contact, fault)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ── flip mapping between base_link and chassis_link ───────────────────────

def base_to_chassis(twist, inverted, axis="roll"):
    """Rotate a planar twist by 180 deg about the flip axis when inverted."""
    if not inverted:
        return twist
    if axis == "roll":       # about x: y and yaw change sign
        return Twist2D(twist.vx, -twist.vy, -twist.wz)
    if axis == "pitch":      # about y: x and yaw change sign
        return Twist2D(-twist.vx, twist.vy, -twist.wz)
    raise ValueError(f"unknown flip axis {axis!r}")


def chassis_to_base(twist, inverted, axis="roll"):
    return base_to_chassis(twist, inverted, axis)   # 180 deg is its own inverse


def contact_sign(inverted):
    return -1.0 if inverted else 1.0


# ── command path ──────────────────────────────────────────────────────────

def _outward(w, steer):
    """How far the tyre contact sits outside the steering pivot along x.

    At steer delta the contact is at x + (-offset * sin delta). Sideways (+-90 deg)
    both headings are reachable; the one that swings the tyre away from the
    chassis centre (front wheels ahead, rear wheels behind their pivots) keeps
    the wheelbase long and the tyres clear of the body.
    """
    return math.copysign(1.0, w.x) * (-w.offset * math.sin(steer)) if w.x else 0.0


def wheel_commands(twist, wheels, radius, previous=None, inverted=False,
                   axis="roll", stop_eps=1e-4, steer_rate=None,
                   hold_speed=0.0, deadband=0.0, seam=DEFAULT_STEERING_SEAM):
    """Base-frame twist -> per-wheel steering angle and wheel rate.

    previous: {name: steer} last commanded angles. Each wheel picks the
    equivalent heading (delta or delta+pi with reversed spin) that stays inside
    its steering limits and is closest to the previous angle; on a tie (pure
    sideways from straight ahead) the tyre goes outside its pivot. At zero speed
    the previous angle is held so wheels do not snap back to zero.
    steer_rate: {name: rad/s} measured steering rates, for the offset term.
    hold_speed (m/s), deadband (rad): keep the previous angle while the wheel's
    contact speed is below hold_speed or the new heading is within deadband
    of it, and drive the component of the wanted velocity along that angle.
    seam (rad): hysteresis at the steering limits. A heading up to `seam`
    beyond a limit is driven at the limit (projection, loses at most
    1 - cos(seam), 2 % at 12 deg) instead of flipping the wheel 180 deg to
    the other side. Without it a heading wobbling across +-90 deg (sideways
    driving, 36 % of the rover's 2026-12-09 run) swung the wheel end to end
    every time; a limited-range module's "discontinuity plane"
    (arXiv 2510.19054).
    A planner's command wanders a little every cycle; at low speed a small
    sideways wobble is a large heading change (0.02 m/s across 0.05 m/s is
    22 deg), and the servos chased it (1,800 deg of steering per metre on
    the rover, 2026-12-09). The projection loses at most 1 - cos(deadband).
    """
    previous = previous or {}
    steer_rate = steer_rate or {}
    c = base_to_chassis(twist, inverted, axis)
    sign = contact_sign(inverted)
    out = []
    for w in wheels:
        ux = c.vx - c.wz * w.y
        uy = c.vy + c.wz * w.x
        speed = math.hypot(ux, uy)
        last = previous.get(w.name, 0.0)
        swing = -w.offset * (c.wz + steer_rate.get(w.name, 0.0))
        if speed < stop_eps:
            out.append(WheelCommand(w.name, last, sign * swing / radius))
            continue
        heading = math.atan2(uy, ux)
        best = None
        for steer, s in ((heading, speed), (_wrap(heading + math.pi), -speed)):
            if not (w.steer_min - 1e-9 <= steer <= w.steer_max + 1e-9):
                if w.name not in previous:
                    continue
                lim = min(max(steer, w.steer_min), w.steer_max)
                if abs(_wrap(steer - lim)) > seam or abs(_wrap(lim - last)) > seam:
                    continue
                s = s * math.cos(_wrap(steer - lim))     # drive the projection at the limit
                steer = lim
            cost = abs(_wrap(steer - last))
            if best is None or cost < best[0] - 1e-6:
                best = (cost, steer, s)
            elif abs(cost - best[0]) <= 1e-6 and _outward(w, steer) > _outward(w, best[1]):
                best = (cost, steer, s)   # a tie (pure sideways from straight): tyre outside its pivot
        if best is None:
            raise UnreachableSteering(f"{w.name}: heading {heading:.3f} rad outside steering limits")
        _, steer, s = best
        if w.name in previous and (speed < hold_speed or abs(_wrap(steer - last)) < deadband):
            steer, s = last, ux * math.cos(last) + uy * math.sin(last)
        out.append(WheelCommand(w.name, steer, sign * (s + swing) / radius))
    return out


# ── reachable twists ──────────────────────────────────────────────────────

def _heading_fits(w, heading, margin):
    # The margin never takes straight ahead away from a wheel that has it
    # (outward-only steering has a limit at exactly 0).
    lo = min(w.steer_min + margin, max(w.steer_min, 0.0))
    hi = max(w.steer_max - margin, min(w.steer_max, 0.0))
    return any(lo - 1e-9 <= h <= hi + 1e-9 for h in (heading, _wrap(heading + math.pi)))   # as wheel_commands


def reachable(twist, wheels, margin=0.0, stop_eps=1e-4):
    """True when every moving wheel can point along its velocity (either rolling
    direction) inside its steering interval shrunk by `margin` rad."""
    for w in wheels:
        ux = twist.vx - twist.wz * w.y
        uy = twist.vy + twist.wz * w.x
        if math.hypot(ux, uy) >= stop_eps and not _heading_fits(w, math.atan2(uy, ux), margin):
            return False
    return True


def limit_twist(twist, wheels, margin=0.0, steps=24):
    """The reachable twist nearest to `twist` that never turns harder or moves faster.

    Limited steering (Ø200: 96 deg outward, 15 deg inward) leaves three kinds of
    motion: straight or crab within 15 deg of the body axis or of sideways, arcs
    no tighter than about 0.65 m radius, and turns about a point inside the body
    (in place). A twist outside them is mended here instead of being refused:

    1. a travel direction in a gap (a 45 deg crab) moves to the nearest
       reachable direction, at the speed's projection on it; past 75 deg the
       translation is dropped;
    2. a turn too tight for the speed is eased to the largest reachable
       fraction of the asked yaw rate: the arc widens, it never tightens.

    The base frame is used as given: the Ø200 limit set is mirror-symmetric
    left/right and front/back, so a flip (vy, wz or vx, wz sign change) maps
    reachable twists to reachable ones.
    """
    if reachable(twist, wheels, margin):
        return twist
    speed = math.hypot(twist.vx, twist.vy)
    spin = Twist2D(0.0, 0.0, twist.wz)
    if speed < 1e-4:
        return spin if reachable(spin, wheels, margin) else Twist2D()
    heading = math.atan2(twist.vy, twist.vx)
    # Pure translation points every wheel the same way, so the reachable travel
    # directions are intervals whose ends are steering limits (either rolling
    # direction): the nearest one to `heading` is one of those ends.
    ends = [heading] + [e + k for w in wheels for e in (w.steer_min, w.steer_max) for k in (0.0, math.pi)]
    best = None
    for a in ends:
        off = abs(_wrap(a - heading))
        if off <= math.radians(75.0) and reachable(Twist2D(math.cos(a), math.sin(a), 0.0), wheels, margin) \
                and (best is None or off < best[0]):
            best = (off, a)
    if best is None:
        return spin if reachable(spin, wheels, margin) else Twist2D()
    v = speed * math.cos(best[0])
    vx, vy = v * math.cos(best[1]), v * math.sin(best[1])

    def fits(s):
        return reachable(Twist2D(vx, vy, s * twist.wz), wheels, margin)

    if fits(1.0):
        return Twist2D(vx, vy, twist.wz)
    lo, hi = 0.0, 1.0
    for i in range(steps - 1, -1, -1):
        if fits(i / steps):
            lo = i / steps
            break
        hi = i / steps
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if fits(mid) else (lo, mid)
    return Twist2D(vx, vy, lo * twist.wz)


# ── odometry path ─────────────────────────────────────────────────────────

@dataclass(frozen=True)
class OdometryResult:
    twist: Twist2D           # base frame
    residual_rms: float      # m/s; large -> slip or a wheel off the ground
    used_wheels: int


def _solve3(A, b):
    """Solve a 3x3 linear system (Cramer); returns None if singular."""
    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(A)
    if abs(d) < 1e-12:
        return None
    out = []
    for k in range(3):
        m = [row[:] for row in A]
        for i in range(3):
            m[i][k] = b[i]
        out.append(det(m) / d)
    return out


def body_twist(measurements, wheels, radius, inverted=False, axis="roll"):
    """Per-wheel encoder readings -> base-frame twist by weighted least squares.

    Each wheel gives two equations (rolling, no side slip); four wheels give
    eight equations for three unknowns. Returns None when fewer than two
    wheels carry weight.
    """
    geom = {w.name: w for w in wheels}
    sign = contact_sign(inverted)
    rows = []                          # (a, rhs, weight)
    for m in measurements:
        if m.weight <= 0:
            continue
        w = geom[m.name]
        cs, sn = math.cos(m.steer), math.sin(m.steer)
        t = (cs, sn)
        n = (-sn, cs)
        rd = (-w.offset * sn, w.offset * cs)         # R(delta) d, d = (0, e) along the axle
        px, py = w.x + rd[0], w.y + rd[1]
        jp = (-py, px)                               # J p
        jrd = (-rd[1], rd[0])                        # J R d
        for vec, target in ((t, sign * m.rate * radius), (n, 0.0)):
            a = (vec[0], vec[1], vec[0] * jp[0] + vec[1] * jp[1])
            rhs = target - m.steer_rate * (vec[0] * jrd[0] + vec[1] * jrd[1])
            rows.append((a, rhs, m.weight))
    if len(rows) < 4:
        return None
    A = [[0.0] * 3 for _ in range(3)]
    b = [0.0] * 3
    for a, rhs, wt in rows:
        for i in range(3):
            b[i] += wt * a[i] * rhs
            for j in range(3):
                A[i][j] += wt * a[i] * a[j]
    x = _solve3(A, b)
    if x is None:
        return None
    sq = sum(wt * (a[0] * x[0] + a[1] * x[1] + a[2] * x[2] - rhs) ** 2
             for a, rhs, wt in rows)
    total = sum(wt for _, _, wt in rows)
    chassis = Twist2D(*x)
    return OdometryResult(chassis_to_base(chassis, inverted, axis),
                          math.sqrt(sq / total), len(rows) // 2)
