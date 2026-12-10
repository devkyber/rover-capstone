import math
import unittest

from rover_core.swerve import Twist2D
from rover_drive.controller import (POS_TO_RAD, SteeringFeedbackError, SwerveDrive, WheelConfig,
                                    effective_zero)


def make():
    wheels = [WheelConfig("FL", 1, 7, 0.15, 0.12, 1, 1, 2048),
              WheelConfig("FR", 2, 8, 0.15, -0.12, -1, 1, 2048),
              WheelConfig("RL", 3, 6, -0.15, 0.12, 1, 1, 2048),
              WheelConfig("RR", 4, 5, -0.15, -0.12, -1, 1, 2048)]
    return SwerveDrive(wheels, 0.055, 135)


def offset_drive(radius=0.100, **kwargs):
    wheels = make().wheels
    for w in wheels:
        w.offset = math.copysign(0.107, w.y)
    return SwerveDrive(wheels, radius, 135, **kwargs)


class ControllerTest(unittest.TestCase):
    def test_effective_zero_picks_nearest_turn(self):
        self.assertEqual(effective_zero(2048, 2100), 2048)
        self.assertEqual(effective_zero(2048, 6000), 6144)
        self.assertEqual(effective_zero(100, 4000), 4196)

    def test_command_holds_until_estop(self):
        d = make()
        d.set_startup_positions({n: 2048 for n in ("FL", "FR", "RL", "RR")})
        d.command(Twist2D(0.1, 0, 0))
        _, drive = d.step({n: 2048 for n in ("FL", "FR", "RL", "RR")}, False)
        self.assertGreater(drive["FL"], 0)
        self.assertLess(drive["FR"], 0)          # mirrored right side
        _, again = d.step({n: 2048 for n in ("FL", "FR", "RL", "RR")}, False)
        self.assertEqual(drive, again)           # no timeout
        d.set_estop(True)
        d.command(Twist2D(0.1, 0, 0))            # ignored while stopped
        steer, drive = d.step({n: 2048 for n in ("FL", "FR", "RL", "RR")}, False)
        self.assertEqual(set(drive.values()), {0})
        self.assertEqual(set(steer.values()), {2048})

    def test_stop_mid_slew_captures_encoder_once_and_zeros_drive(self):
        d = make()
        for wheel in d.wheels:
            wheel.offset = 0.107
        initial = {w.name: 2048 for w in d.wheels}
        measured = {w.name: 2180 for w in d.wheels}
        rates = {w.name: 1.8 for w in d.wheels}
        d.set_startup_positions(initial)
        d.command(Twist2D(0, 0.1, 0))
        d.step(initial, False, steer_rate=rates)
        d.clear_command()
        self.assertTrue(math.isinf(d.command_age()))
        steer, drive = d.step(measured, False, steer_rate=rates)
        self.assertEqual(steer, measured)
        self.assertEqual(set(drive.values()), {0})
        self.assertEqual(d.step(initial, False, steer_rate=rates), (steer, drive))

    def test_limit_scales_all_wheels_together(self):
        d = make()
        d.set_startup_positions({n: 2048 for n in ("FL", "FR", "RL", "RR")})
        d.command(Twist2D(5.0, 0, 0))
        _, drive = d.step({n: 2048 for n in ("FL", "FR", "RL", "RR")}, False)
        self.assertEqual(max(abs(v) for v in drive.values()), 135)

    def test_misaligned_wheel_does_not_drive(self):
        d = make()
        d.set_startup_positions({n: 2048 for n in ("FL", "FR", "RL", "RR")})
        d.command(Twist2D(0, 0.1, 0))      # sideways: wheels must turn 90 deg first
        steer, drive = d.step({n: 2048 for n in ("FL", "FR", "RL", "RR")}, False)
        self.assertEqual(set(drive.values()), {0})
        self.assertAlmostEqual(abs(steer["FL"] - 2048) * POS_TO_RAD, math.pi / 2, places=2)

    def test_inverted_reverses_drive(self):
        d = make()
        d.set_startup_positions({n: 2048 for n in ("FL", "FR", "RL", "RR")})
        d.command(Twist2D(0.1, 0, 0))
        _, up = d.step({n: 2048 for n in ("FL", "FR", "RL", "RR")}, False)
        _, inv = d.step({n: 2048 for n in ("FL", "FR", "RL", "RR")}, True)
        for n in up:
            self.assertEqual(up[n], -inv[n])

    def test_offset_tyre_rolls_while_steering_but_not_in_estop(self):
        wheels = [WheelConfig("FL", 1, 7, 0.15, 0.12, 1, 1, 2048, offset=0.107),
                  WheelConfig("FR", 2, 8, 0.15, -0.12, -1, 1, 2048, offset=-0.107),
                  WheelConfig("RL", 3, 6, -0.15, 0.12, 1, 1, 2048, offset=0.107),
                  WheelConfig("RR", 4, 5, -0.15, -0.12, -1, 1, 2048, offset=-0.107)]
        d = SwerveDrive(wheels, 0.055, 135)
        names = ("FL", "FR", "RL", "RR")
        d.set_startup_positions({n: 2048 for n in names})
        # Command a sideways move; wheels still at 0 deg and turning at 1 rad/s.
        d.command(Twist2D(0, 0.1, 0))
        _, drive = d.step({n: 2048 for n in names}, False, steer_rate={n: 1.0 for n in names})
        # Translation is held back (90 deg off heading), the swing is not.
        self.assertNotEqual(drive["FL"], 0)
        self.assertEqual(drive["FL"], drive["FR"])   # -e flips with side, drive_sign mirrors
        d.set_estop(True)
        _, drive = d.step({n: 2048 for n in names}, False, steer_rate={n: 1.0 for n in names})
        self.assertEqual(set(drive.values()), {0})

    def test_d200_inward_diagonal_moves_to_reachable_crab_and_lateral_stays_outward(self):
        for inverted, axis in ((False, "roll"), (True, "roll"), (True, "pitch")):
            d = offset_drive()
            neutral = {w.name: w.steer_zero for w in d.wheels}
            d.set_startup_positions(neutral)
            for side in (-1, 1):
                d.command(Twist2D(0.05, side * 0.087, 0))     # 60 deg: in the inward gap
                steer, spin = d.step(neutral, inverted, axis)
                self.assertNotEqual(steer, neutral)           # moved to the nearest crab, not held
                self.assertFalse(d.steering_blocked)
                d.step(steer, inverted, axis)
                d.command(Twist2D(0, side * 0.1, 0))
                steer, spin = d.step(neutral, inverted, axis)
                self.assertEqual(steer, {"FL": 1024, "FR": 3072, "RL": 3072, "RR": 1024})
                self.assertFalse(d.steering_blocked)
                _, spin = d.step(steer, inverted, axis)
                for w in d.wheels:
                    self.assertGreater(abs(spin[w.name]), 0)

    def test_calibrated_d200_radius_and_feedback_limit(self):
        d = offset_drive(0.097, steer_outward_only=True)
        neutral = {w.name: w.steer_zero for w in d.wheels}
        inward = {**neutral, "FL": neutral["FL"] + 1}
        with self.assertRaisesRegex(SteeringFeedbackError, "FL"):
            d.set_startup_positions(inward)
        d.set_startup_positions(neutral)
        d.set_estop(True)
        with self.assertRaisesRegex(SteeringFeedbackError, "FL"):
            d.step(inward, False)
        # Legacy radius retains bidirectional travel when the new policy is off.
        legacy = offset_drive(0.050)
        legacy.set_startup_positions(neutral)
        legacy.command(Twist2D(0.05, 0.087, 0))
        steer, _ = legacy.step(neutral, False)
        self.assertGreater(steer["FL"], neutral["FL"])


if __name__ == "__main__":
    unittest.main()
