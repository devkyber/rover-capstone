import math
import unittest

from rover_autonomy.localization_health import HealthLimits, LocalizationHealth, match_sigma


def covariance(xx, yy, yaw, xy=0.):
    result = [0.] * 36
    result[0], result[1], result[6], result[7], result[35] = xx, xy, xy, yy, yaw
    return result


class HealthTest(unittest.TestCase):
    def setUp(self):
        self.health = LocalizationHealth()

    def sample(self, t, x=0., yaw=0., scan=True, tf=True):
        stamp = round(t * 1e9)
        if scan:
            self.health.scan(t, stamp)
        if tf:
            self.health.tf(t, stamp, (x, 0., yaw))
        return self.health.update(t)

    def warm(self, start=1., **kwargs):
        for i in range(22):
            report = self.sample(start + i/10, **kwargs)
        self.assertEqual(report["state"], "ok")

    def test_startup_reports_missing_inputs_then_lost(self):
        self.assertEqual(self.health.update(0.)["state"], "degraded")
        self.assertEqual(self.health.update(2.)["state"], "lost")
        self.warm(3.)

    def test_frozen_tf_republication_does_not_refresh_its_age(self):
        self.warm()
        for i in range(1, 25):
            t = 3.1 + i/10
            self.health.tf(t, 3_100_000_000, (0., 0., 0.))
            report = self.sample(t, tf=False)
        self.assertEqual(report["state"], "lost")
        self.assertIn("map_odom_stale", report["reasons"])
        self.assertNotIn("scan_stale", report["reasons"])

    def test_delayed_scans_and_out_of_order_tf(self):
        self.warm()
        self.health.scan(3.2, 3_200_000_000, delay_s=.9)
        self.health.tf(3.2, 3_000_000_000, (9., 0., 0.))
        report = self.sample(3.2, scan=False, tf=False)
        self.assertEqual(report["state"], "degraded")
        self.assertIn("scan_stale", report["reasons"])
        self.assertAlmostEqual(report["scan_age_s"], .9)
        self.assertEqual(report["jump_m"], 0.)

    def test_low_scan_rate_degrades_even_with_fresh_stamps(self):
        self.warm()
        for i in range(1, 12):
            report = self.sample(3.1 + i/3)
        self.assertEqual(report["state"], "degraded")
        self.assertIn("scan_rate", report["reasons"])
        self.assertLess(report["scan_age_s"], HealthLimits().degraded_age_s)

    def test_yaw_wrap_jump_and_recovery_hold(self):
        self.warm(yaw=math.radians(179))
        report = self.sample(3.2, yaw=math.radians(-179))
        self.assertEqual(report["state"], "ok")
        self.assertAlmostEqual(report["jump_deg"], 2.)
        report = self.sample(3.3, x=.8, yaw=math.radians(-179))
        self.assertEqual(report["state"], "lost")
        report = self.sample(3.4, x=.81, yaw=math.radians(-179))
        self.assertAlmostEqual(report["trigger_jump_m"], .8)
        for i in range(1, 26):
            report = self.sample(3.4 + i/10, x=.81, yaw=math.radians(-179))
        self.assertEqual(report["state"], "lost")
        self.assertEqual(report["observed_state"], "ok")
        for i in range(26, 34):
            report = self.sample(3.4 + i/10, x=.81, yaw=math.radians(-179))
        self.assertEqual(report["state"], "ok")

    def test_covariance_ellipse_is_optional_and_expires(self):
        self.warm()
        self.assertIsNone(match_sigma(covariance(.1, .1, .01, .2)))
        cov = covariance(.06, .06, .001, .04)
        sigma, _ = match_sigma(cov)
        self.assertAlmostEqual(sigma, math.sqrt(.10))
        self.health.covariance(3.2, 3_200_000_000, cov)
        report = self.sample(3.2)
        self.assertEqual(report["state"], "degraded")
        self.assertIn("scan_match_covariance", report["reasons"])
        for i in range(1, 74):
            report = self.sample(3.2 + i/10)
        self.assertFalse(report["covariance_fresh"])
        self.assertEqual(report["state"], "ok")

    def test_clock_rewind_starts_fresh(self):
        self.warm(start=30.)
        self.assertEqual(self.sample(2.)["state"], "degraded")
        self.assertEqual(self.health.tf_stamp, 2_000_000_000)


if __name__ == "__main__":
    unittest.main()
