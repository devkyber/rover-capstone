"""Simulated drives through the estimator: no ROS, no hardware.

The simulator moves base_link with a constant planar twist, builds the
chassis attitude (flipped when inverted), and produces the IMU readings and
the wheel encoder readings that motion would give (wheel readings come from
the command path, so they include the contact sign).
"""
import math
import unittest

import numpy as np

from rover_core.swerve import Twist2D, Wheel, WheelMeasurement, wheel_commands
from rover_estimation.eskf import GRAVITY, quat_from_rpy, quat_to_rot, wrap
from rover_estimation.estimator import Estimator, EstimatorConfig

WHEELS = [Wheel("FL", 0.15, 0.12), Wheel("FR", 0.15, -0.12),
          Wheel("RL", -0.15, 0.12), Wheel("RR", -0.15, -0.12)]
RADIUS = 0.055
RX180 = np.diag([1.0, -1.0, -1.0])
HZ = 200


class Sim:
    def __init__(self, inverted=False, gyro_bias=(0.0, 0.0, 0.0), noise=0.0, seed=1):
        self.inverted = inverted
        self.bias = np.array(gyro_bias)
        self.noise = noise
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self.p = np.zeros(2)
        self.yaw = 0.0
        self.prev = {}
        self.twist = Twist2D()

    def R_chassis(self):
        Rb = quat_to_rot(quat_from_rpy(0, 0, self.yaw))
        return Rb @ RX180 if self.inverted else Rb

    def step(self, est, twist, wheels_every=4, k=0, dtwist=(0.0, 0.0)):
        dt = 1.0 / HZ
        vx, vy, wz = twist.vx, twist.vy, twist.wz
        Rb = quat_to_rot(quat_from_rpy(0, 0, self.yaw))
        a_w = Rb @ np.array([dtwist[0] - wz * vy, dtwist[1] + wz * vx, 0.0])
        Rc = self.R_chassis()
        accel = Rc.T @ (a_w + np.array([0, 0, GRAVITY]))
        gyro = Rc.T @ np.array([0, 0, wz]) + self.bias
        if self.noise:
            accel = accel + self.rng.normal(0, self.noise * 0.05, 3)
            gyro = gyro + self.rng.normal(0, self.noise * 0.005, 3)
        # advance truth (midpoint)
        ym = self.yaw + 0.5 * wz * dt
        c, s = math.cos(ym), math.sin(ym)
        self.p += dt * np.array([c * vx - s * vy, s * vx + c * vy])
        self.yaw += wz * dt
        self.t += dt
        est.add_imu(self.t, gyro, accel)
        if k % wheels_every == 0:
            cmds = wheel_commands(twist, WHEELS, RADIUS, self.prev, inverted=self.inverted)
            self.prev = {c.name: c.steer for c in cmds}
            est.add_wheels(self.t, [WheelMeasurement(c.name, c.steer, 0.0, c.rate) for c in cmds])

    def run(self, est, twist, seconds, ramp_s=0.5):
        """Hold twist for `seconds`, reaching it with a linear ramp (like the servos' profile)."""
        start = self.twist
        n_ramp = int(ramp_s * HZ) if start != twist else 0
        for k in range(int(seconds * HZ)):
            if k < n_ramp:
                f = (k + 0.5) / n_ramp
                tw = Twist2D(*(a + f * (b - a) for a, b in zip(
                    (start.vx, start.vy, start.wz), (twist.vx, twist.vy, twist.wz))))
                d = ((twist.vx - start.vx) / ramp_s, (twist.vy - start.vy) / ramp_s)
            else:
                tw, d = twist, (0.0, 0.0)
            self.step(est, tw, k=k, dtwist=d)
        self.twist = twist


def make(**kw):
    return Estimator(EstimatorConfig(**kw), WHEELS, RADIUS)


class TestEstimator(unittest.TestCase):
    def test_settled_face_selects_one_transform_for_pose_and_chassis(self):
        yaw = 0.73
        base = quat_to_rot(quat_from_rpy(0., 0., yaw))
        for axis, angles, flip in (
                ("roll", (math.pi, 0.), np.diag([1., -1., -1.])),
                ("pitch", (0., math.pi), np.diag([-1., 1., -1.]))):
            with self.subTest(axis=axis):
                est = Estimator(EstimatorConfig(), WHEELS, RADIUS, axis=axis)
                est.kf.q = quat_from_rpy(0., 0., yaw)
                est._flip_update(est.kf.up_in_chassis(), 0., 0.)
                np.testing.assert_array_equal(quat_to_rot(est.chassis_quat_in_base()), np.eye(3))

                est.kf.q = quat_from_rpy(*angles, yaw)
                est._flip_update(est.kf.up_in_chassis(), 0., 2.)
                self.assertEqual(est.flip_status.state, "TRANSITION")
                np.testing.assert_array_equal(quat_to_rot(est.chassis_quat_in_base()), np.eye(3))

                est._flip_update(est.kf.up_in_chassis(), 0., 3.)
                self.assertEqual(est.flip_status.state, "INVERTED")
                chassis_in_base = quat_to_rot(est.chassis_quat_in_base())
                np.testing.assert_array_equal(chassis_in_base, flip)
                np.testing.assert_allclose(quat_to_rot(est.base_quat()), base, atol=1e-12)
                np.testing.assert_allclose(base @ chassis_in_base, est.kf.R, atol=1e-12)

    def test_quiet_window_with_nonintegral_sample_count(self):
        est = make()
        frequency = 197.3  # Neither 1 s nor 0.4 s ends exactly on a sample.
        aligned_at = None
        for k in range(500):
            t = k / frequency
            est.add_imu(t, (0.0, 0.0, 0.0), (0.0, 0.0, GRAVITY))
            if est.aligned and aligned_at is None:
                aligned_at = t
        self.assertIsNotNone(aligned_at)
        self.assertGreaterEqual(aligned_at, est.cfg.align_s)
        self.assertLess(aligned_at, est.cfg.align_s + 0.1)
        self.assertGreaterEqual(est.counts['zupt'], 25)

    def test_aligns_at_rest_and_learns_gyro_bias(self):
        # bias like the real MPU-9250 at rest (about 1.5-3 deg/s per axis)
        est, sim = make(), Sim(gyro_bias=(0.025, -0.04, 0.03), noise=1.0)
        sim.run(est, Twist2D(), 1.5)
        self.assertTrue(est.aligned)
        sim.run(est, Twist2D(), 5.0)
        np.testing.assert_allclose(est.kf.bg, sim.bias, atol=5e-4)
        roll, pitch, yaw = est.base_rpy()
        self.assertLess(max(abs(roll), abs(pitch), abs(yaw)), math.radians(0.5))
        self.assertLess(np.linalg.norm(est.base_position()), 0.01)

    def test_no_alignment_while_moving(self):
        est, sim = make(), Sim()
        sim.run(est, Twist2D(0.3, 0.0, 0.6), 3.0)
        self.assertFalse(est.aligned)

    def test_aligns_upside_down(self):
        est, sim = make(), Sim(inverted=True)
        sim.run(est, Twist2D(), 1.5)
        self.assertTrue(est.aligned)
        self.assertTrue(est.inverted)
        self.assertLess(est.kf.up_in_chassis()[2], -0.99)
        roll, pitch, _ = est.base_rpy()
        self.assertLess(max(abs(roll), abs(pitch)), math.radians(0.5))

    def test_straight_and_sideways(self):
        for twist in (Twist2D(0.5, 0, 0), Twist2D(0, 0.4, 0)):
            est, sim = make(), Sim(gyro_bias=(0.0, 0.0, 0.01), noise=1.0)
            sim.run(est, Twist2D(), 2.0)
            sim.run(est, twist, 10.0)
            sim.run(est, Twist2D(), 1.0)
            err = np.linalg.norm(est.base_position()[:2] - sim.p)
            self.assertLess(err, 0.1, f"{twist}: {est.base_position()} vs {sim.p}")

    def test_full_circle_returns_home(self):
        est, sim = make(), Sim(noise=1.0)
        sim.run(est, Twist2D(), 2.0)
        sim.run(est, Twist2D(0.4, 0.0, 0.4), 2 * math.pi / 0.4)
        sim.run(est, Twist2D(), 1.0)
        self.assertLess(np.linalg.norm(est.base_position()[:2] - sim.p), 0.1)
        self.assertLess(abs(wrap(est.base_rpy()[2] - sim.yaw)), math.radians(2))

    def test_inverted_drive_goes_forward_in_base_frame(self):
        est, sim = make(), Sim(inverted=True, noise=1.0)
        sim.run(est, Twist2D(), 2.0)
        sim.run(est, Twist2D(0.5, 0.1, 0.2), 8.0)
        self.assertTrue(est.inverted)
        self.assertLess(np.linalg.norm(est.base_position()[:2] - sim.p), 0.1)
        self.assertLess(abs(wrap(est.base_rpy()[2] - sim.yaw)), math.radians(2))
        v, w = est.base_twist()
        self.assertAlmostEqual(v[0], 0.5, delta=0.05)
        self.assertAlmostEqual(w[2], 0.2, delta=0.02)

    def test_flip_over_switches_mapping_and_skips_wheels(self):
        est, sim = make(), Sim()
        sim.run(est, Twist2D(), 2.0)
        # roll 180 deg about chassis x in 1 s, wheels spinning freely in the air
        dt, rate = 1.0 / HZ, math.pi
        R = np.eye(3)
        skipped_before = est.counts["wheel_skipped"]
        for k in range(HZ):
            gyro = np.array([rate, 0, 0])
            ang = rate * dt
            R = R @ np.array([[1, 0, 0], [0, math.cos(ang), -math.sin(ang)],
                              [0, math.sin(ang), math.cos(ang)]])
            sim.t += dt
            est.add_imu(sim.t, gyro, R.T @ np.array([0, 0, GRAVITY]))
            if k % 4 == 0:
                est.add_wheels(sim.t, [WheelMeasurement(w.name, 0.0, 0.0, 5.0) for w in WHEELS])
        self.assertGreater(est.counts["wheel_skipped"], skipped_before)
        sim.inverted = True
        sim.run(est, Twist2D(), 1.0)
        self.assertEqual(est.flip_status.state, "INVERTED")
        self.assertTrue(est.inverted)
        roll, pitch, _ = est.base_rpy()
        self.assertLess(max(abs(roll), abs(pitch)), math.radians(3))

    def test_flip_while_driving_does_not_carry_speed(self):
        # The chassis tips over mid-drive: the wheels leave the floor and the
        # body turns in place, so the pre-flip speed must not keep integrating.
        est, sim = make(), Sim()
        sim.run(est, Twist2D(), 2.0)
        sim.run(est, Twist2D(0.15, 0.0, 0.0), 3.0)
        p0 = np.array(est.base_position()[:2])
        dt, rate = 1.0 / HZ, math.pi / 2.0
        R = np.eye(3)
        for k in range(2 * HZ):
            ang = rate * dt
            R = R @ np.array([[1, 0, 0], [0, math.cos(ang), -math.sin(ang)],
                              [0, math.sin(ang), math.cos(ang)]])
            sim.t += dt
            est.add_imu(sim.t, np.array([rate, 0, 0]), R.T @ np.array([0, 0, GRAVITY]))
            if k % 4 == 0:
                est.add_wheels(sim.t, [WheelMeasurement(w.name, 0.0, 0.0, 5.0) for w in WHEELS])
        sim.inverted, sim.twist = True, Twist2D()
        sim.run(est, Twist2D(), 1.0)
        moved = float(np.linalg.norm(np.array(est.base_position()[:2]) - p0))
        self.assertLess(moved, 0.06)

    def test_reset_realigns(self):
        est, sim = make(), Sim()
        sim.run(est, Twist2D(), 1.5)
        sim.run(est, Twist2D(0.5, 0, 0), 2.0)
        est.reset()
        self.assertFalse(est.aligned)
        sim.run(est, Twist2D(), 2.5)          # 0.5 s ramp down, then 1 s at rest
        self.assertTrue(est.aligned)
        self.assertLess(np.linalg.norm(est.base_position()), 1e-6)


class TestStartupVibration(unittest.TestCase):
    # Rounded stationary raw MPU gyro mean from the 16 December startup capture.
    bias = np.array([.02830, -.01456, .00815])
    amplitude = np.array([.278, .176, .040])

    def feed(self, est, frequency=10., wheel_rate=0., shocks=()):
        wheels = [WheelMeasurement(w.name, 0., 0., wheel_rate) for w in WHEELS]
        aligned_at = None
        for k in range(2 * HZ):
            t = k / HZ
            if k % 4 == 0:
                est.add_wheels(t, wheels)
            accel = self.amplitude * math.sin(2 * math.pi * frequency * t)
            accel[2] += GRAVITY
            if k in shocks:
                accel[0] += 2.75
            est.add_imu(t, self.bias, accel)
            if est.aligned and aligned_at is None:
                aligned_at = t
                np.testing.assert_allclose(est.kf.bg, self.bias, atol=1e-6)
        return aligned_at

    def test_startup_tone_aligns_only_after_one_second_and_never_triggers_zupt(self):
        est = make()
        aligned_at = self.feed(est)
        self.assertIsNotNone(aligned_at)
        self.assertGreaterEqual(aligned_at, 1.)
        self.assertLess(aligned_at, 1.5)
        self.assertEqual(est.counts["zupt"], 0)
        self.assertFalse(est.still)

    def test_moving_wheels_prevent_initial_alignment(self):
        for frequency in (0., 10.):
            with self.subTest(frequency=frequency):
                self.assertIsNone(self.feed(make(), frequency=frequency, wheel_rate=1.))

    def test_low_frequency_motion_prevents_initial_alignment(self):
        self.assertIsNone(self.feed(make(), frequency=2.))

    def test_irregular_shocks_over_tone_prevent_initial_alignment(self):
        self.assertIsNone(self.feed(make(), shocks=(17, 59, 127, 174, 233, 311, 367)))


class NoWheelTest(unittest.TestCase):
    def test_imu_only_holds_position_and_keeps_attitude(self):
        """No drive data: shaking the IMU (vibration, handling) must not walk the position."""
        est = make()
        rng = np.random.default_rng(3)
        t = 0.0
        for k in range(HZ * 60):
            t += 1.0 / HZ
            shaking = 10 * HZ < k < 50 * HZ
            accel = np.array([0.0, 0.0, GRAVITY])
            accel = accel + rng.normal(0, 0.6 if shaking else 0.02, 3)
            gyro = rng.normal(0, math.radians(3.0) if shaking else math.radians(0.1), 3)
            est.add_imu(t, gyro, accel)
        self.assertTrue(est.aligned)
        self.assertFalse(est.status()["position_valid"])
        self.assertLess(np.linalg.norm(est.base_position()[:2]), 0.05)
        roll, pitch, _ = est.base_rpy()
        self.assertLess(abs(math.degrees(roll)), 2.0)
        self.assertLess(abs(math.degrees(pitch)), 2.0)

if __name__ == "__main__":
    unittest.main()
