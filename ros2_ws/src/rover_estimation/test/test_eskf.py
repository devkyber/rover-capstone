import math
import unittest

import numpy as np

from rover_estimation.eskf import BG, TH, Eskf, GRAVITY, quat_from_up, quat_to_rot


class TestEskf(unittest.TestCase):
    def test_quat_from_up(self):
        for up in ([0, 0, 1], [0, 0, -1], [0.3, -0.2, 0.9], [0, 1, 0.01]):
            u = np.array(up, float) / np.linalg.norm(up)
            R = quat_to_rot(quat_from_up(u))
            np.testing.assert_allclose(R.T @ [0, 0, 1], u, atol=1e-9)

    def test_rest_prediction_stays_put(self):
        kf = Eskf(1e-3, 1e-2, 1e-5, 1e-4)
        kf.align([0, 0, GRAVITY], [0, 0, 0])
        for _ in range(1000):
            kf.predict([0, 0, 0], [0, 0, GRAVITY], 0.005)
        self.assertLess(np.linalg.norm(kf.p), 1e-9)

    def test_blended_gyro_scales_bias_coupling_in_covariance(self):
        kf = Eskf(1e-3, 1e-2, 1e-5, 1e-4)
        dt, mpu_weight = .005, .6
        bias_covariance = kf.P[BG, BG].copy()
        kf.predict([0, 0, 0], [0, 0, GRAVITY], dt, gyro_bias_scale=mpu_weight)
        np.testing.assert_allclose(kf.P[TH, BG], -dt * mpu_weight * bias_covariance)

    def test_heading_update_pulls_yaw(self):
        kf = Eskf(1e-3, 1e-2, 1e-5, 1e-4)
        kf.align([0, 0, GRAVITY], [0, 0, 0], sigma_yaw=math.radians(30))
        m = np.array([20.0, 0.0, -40.0])            # field seen with true yaw 0
        for _ in range(50):
            kf.update_heading(m, math.radians(10), math.radians(2))
        # field heading in odom now 10 deg -> yaw moved +10 deg
        self.assertAlmostEqual(kf.field_heading(m)[0], math.radians(10), delta=math.radians(0.5))


if __name__ == "__main__":
    unittest.main()
