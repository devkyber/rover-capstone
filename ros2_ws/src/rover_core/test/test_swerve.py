import math
import unittest

from rover_core.swerve import (Twist2D, Wheel, WheelMeasurement, body_twist,
                               wheel_commands)

R = 0.055
WHEELS = [Wheel("FL", 0.15, 0.12), Wheel("FR", 0.15, -0.12),
          Wheel("RL", -0.15, 0.12), Wheel("RR", -0.15, -0.12)]


def roundtrip(twist, inverted=False, axis="roll", offset=0.0):
    wheels = [Wheel(w.name, w.x, w.y, offset) for w in WHEELS]
    cmds = wheel_commands(twist, wheels, R, inverted=inverted, axis=axis)
    meas = [WheelMeasurement(c.name, c.steer, 0.0, c.rate) for c in cmds]
    return cmds, body_twist(meas, wheels, R, inverted=inverted, axis=axis)


class SwerveTest(unittest.TestCase):
    def assertTwist(self, got, want):
        for a, b in ((got.vx, want.vx), (got.vy, want.vy), (got.wz, want.wz)):
            self.assertAlmostEqual(a, b, places=9)

    def test_roundtrip_upright_and_inverted(self):
        for twist in (Twist2D(0.3, 0, 0), Twist2D(0, 0.2, 0), Twist2D(0, 0, 1.0),
                      Twist2D(0.2, -0.1, 0.5)):
            for inverted in (False, True):
                for axis in ("roll", "pitch"):
                    _, odo = roundtrip(twist, inverted, axis)
                    self.assertTwist(odo.twist, twist)
                    self.assertLess(odo.residual_rms, 1e-9)

    def test_inverted_reverses_spin_for_straight_drive(self):
        up, _ = roundtrip(Twist2D(0.3, 0, 0))
        inv, _ = roundtrip(Twist2D(0.3, 0, 0), inverted=True, axis="roll")
        for a, b in zip(up, inv):
            self.assertAlmostEqual(a.steer, b.steer)
            self.assertAlmostEqual(a.rate, -b.rate)

    def test_steering_stays_in_limits_and_holds_at_stop(self):
        cmds = wheel_commands(Twist2D(-0.3, 0, 0), WHEELS, R)
        for c in cmds:
            self.assertLessEqual(abs(c.steer), math.pi / 2 + 1e-9)
            self.assertLess(c.rate, 0)
        prev = {c.name: 0.7 for c in cmds}
        for c in wheel_commands(Twist2D(), WHEELS, R, previous=prev):
            self.assertEqual((c.steer, c.rate), (0.7, 0.0))

    def test_slipping_wheel_shows_in_residual_and_can_be_removed(self):
        twist = Twist2D(0.3, 0, 0.2)
        cmds = wheel_commands(twist, WHEELS, R)
        meas = [WheelMeasurement(c.name, c.steer, 0.0,
                                 c.rate * (3.0 if c.name == "FL" else 1.0))
                for c in cmds]
        self.assertGreater(body_twist(meas, WHEELS, R).residual_rms, 0.01)
        meas[0] = WheelMeasurement("FL", meas[0].steer, 0.0, meas[0].rate, 0.0)
        odo = body_twist(meas, WHEELS, R)
        self.assertEqual(odo.used_wheels, 3)
        self.assertTwist(odo.twist, twist)

    def test_offset_roundtrip_and_steer_rate_term(self):
        e = 0.107
        wheels = [Wheel(w.name, w.x, w.y, e if w.y > 0 else -e) for w in WHEELS]
        for twist in (Twist2D(0.3, 0, 0), Twist2D(0, 0, 1.0), Twist2D(0.2, -0.1, 0.5)):
            plain = wheel_commands(twist, WHEELS, R)
            cmds = wheel_commands(twist, wheels, R)
            for a, b in zip(plain, cmds):
                self.assertAlmostEqual(a.steer, b.steer)      # offset never changes heading
            meas = [WheelMeasurement(c.name, c.steer, 0.0, c.rate) for c in cmds]
            self.assertTwist(body_twist(meas, wheels, R).twist, twist)
        # Spinning on the spot with outboard tyres: they sit further out, so roll faster.
        for a, b in zip(wheel_commands(Twist2D(0, 0, 1.0), WHEELS, R),
                        wheel_commands(Twist2D(0, 0, 1.0), wheels, R)):
            self.assertGreater(abs(b.rate), abs(a.rate))
        # Steering in place: the tyre swings around the axis and must roll -e*delta_dot.
        sdot = 0.8
        rates = {w.name: sdot for w in wheels}
        prev = {w.name: 0.3 for w in wheels}
        for w, c in zip(wheels, wheel_commands(Twist2D(), wheels, R, previous=prev, steer_rate=rates)):
            self.assertAlmostEqual(c.rate, -w.offset * sdot / R)
        meas = [WheelMeasurement(w.name, 0.3, sdot, -w.offset * sdot / R) for w in wheels]
        odo = body_twist(meas, wheels, R)
        self.assertTwist(odo.twist, Twist2D())
        self.assertLess(odo.residual_rms, 1e-9)


if __name__ == "__main__":
    unittest.main()


def test_sideways_swings_tyres_outward():
    # Capstone geometry: pivots at +-0.13975, +-0.121; tyres 0.107 outboard.
    import math
    from rover_core.swerve import Twist2D, Wheel, wheel_commands
    wheels = [Wheel("FL", 0.13975, 0.121, 0.107), Wheel("FR", 0.13975, -0.121, -0.107),
              Wheel("RL", -0.13975, 0.121, 0.107), Wheel("RR", -0.13975, -0.121, -0.107)]
    for vy in (0.1, -0.1):
        cmds = wheel_commands(Twist2D(vy=vy), wheels, 0.05)
        for w, c in zip(wheels, cmds):
            tyre_x = w.x - w.offset * math.sin(c.steer)
            assert abs(abs(c.steer) - math.pi / 2) < 1e-9
            assert abs(tyre_x) > abs(w.x), (w.name, vy, c.steer)    # outside the pivot
            # and the chassis still moves the commanded way: contact velocity = vy
            assert abs(math.sin(c.steer) * c.rate * 0.05 - vy) < 1e-9


def test_heading_deadband_and_low_speed_hold():
    import math
    from rover_core.swerve import Twist2D, Wheel, wheel_commands
    w = [Wheel("FL", 0.14, 0.12)]
    prev = {"FL": 0.0}
    # 5 deg wobble at 0.05 m/s: steering holds, wheel drives the forward projection
    vx, vy = 0.05 * math.cos(math.radians(5)), 0.05 * math.sin(math.radians(5))
    c = wheel_commands(Twist2D(vx=vx, vy=vy), w, 0.05, previous=prev, deadband=math.radians(6))[0]
    assert c.steer == 0.0 and abs(c.rate * 0.05 - vx) < 1e-12
    # a real turn (30 deg) still steers
    c = wheel_commands(Twist2D(vx=0.05, vy=0.029), w, 0.05, previous=prev, deadband=math.radians(6))[0]
    assert abs(c.steer - math.atan2(0.029, 0.05)) < 1e-9
    # below hold_speed nothing steers, even 90 deg away
    c = wheel_commands(Twist2D(vy=0.01), w, 0.05, previous=prev, hold_speed=0.02)[0]
    assert c.steer == 0.0 and abs(c.rate) < 1e-12
    # defaults keep the old behaviour
    c = wheel_commands(Twist2D(vx=vx, vy=vy), w, 0.05, previous=prev)[0]
    assert abs(c.steer - math.radians(5)) < 1e-9


def test_seam_hysteresis_at_steering_limit():
    # driving sideways with the heading wobbling across +-90 deg must not flip the wheels
    import math as _m
    from rover_core.swerve import Twist2D
    wheels = WHEELS
    prev = {w.name: _m.radians(88) for w in wheels}
    for ang in (88, 92, 95, 89, 93, 87):
        v = 0.1
        cmds = wheel_commands(Twist2D(v * _m.cos(_m.radians(ang)), v * _m.sin(_m.radians(ang)), 0.0),
                              wheels, 0.05, previous=prev)
        for c in cmds:
            assert abs(c.steer - prev[c.name]) < _m.radians(10), (ang, c)
        prev = {c.name: c.steer for c in cmds}
    # far past the seam the wheel does flip
    cmds = wheel_commands(Twist2D(v * _m.cos(_m.radians(120)), v * _m.sin(_m.radians(120)), 0.0),
                          wheels, 0.05, previous=prev)
    assert all(abs(c.steer - _m.radians(-60)) < 1e-6 for c in cmds)
