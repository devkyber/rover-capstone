from types import SimpleNamespace
import unittest

import numpy as np

from rover_autonomy.exploration_localization import (CAUTIOUS_SPEED_PERCENT, ExplorationLocalization,
                                                   known_free_fraction, prefer_mapped)


class ExplorationHealthTest(unittest.TestCase):
    def test_invalid_or_expired_health_suspends_frontiers(self):
        policy = ExplorationLocalization()
        policy.observe({"state": "ok"}, 1.)
        self.assertEqual(policy.status(1.), ("lost", "lost"))
        policy.observe({"stamp_s": 2., "state": "lost", "observed_state": "ok"}, 2.)
        policy.observe({"stamp_s": 1.9, "state": "ok", "observed_state": "ok"}, 2.)
        self.assertEqual(policy.status(2.), ("lost", "ok"))
        self.assertEqual(policy.status(3.1), ("lost", "lost"))

    def test_lost_drains_old_goal_then_allows_one_retreat(self):
        policy = ExplorationLocalization()
        self.assertEqual(policy.speed_limit("degraded"), CAUTIOUS_SPEED_PERCENT)
        self.assertEqual(policy.step("lost", False, True, False), "cancel")
        self.assertEqual(policy.step("lost", True, True, False), "cancel")
        self.assertEqual(policy.step("lost", True, True, True), "consume")
        self.assertEqual(policy.step("lost", False, False, False), "hold")
        self.assertEqual(policy.step("lost", True, False, False), "try_retreat")
        policy.phase = "retreat"
        self.assertEqual(policy.speed_limit("ok"), CAUTIOUS_SPEED_PERCENT)
        self.assertEqual(policy.step("ok", True, True, False), "returning")
        self.assertEqual(policy.step("lost", False, True, False), "cancel")
        self.assertEqual(policy.step("lost", True, True, True), "consume")
        self.assertEqual(policy.step("lost", True, False, False), "hold")
        self.assertEqual(policy.step("ok", True, False, False), "explore")
        self.assertEqual(policy.speed_limit("ok"), 0.)

    def test_last_good_pose_requires_two_healthy_decisions(self):
        policy = ExplorationLocalization()
        policy.remember((0., 0., 0.))
        self.assertIsNone(policy.anchor)
        policy.remember((.1, 0., 0.))
        self.assertEqual(policy.anchor, (0., 0., 0.))
        policy.remember(None)
        policy.remember((1., 0., 0.))
        self.assertEqual(policy.anchor, (0., 0., 0.))

    def test_degraded_prefers_more_observed_free_space_with_stable_ties(self):
        grid = np.zeros((10, 10), dtype=np.int8)
        grid[:2] = -1
        sparse = SimpleNamespace(x=2.5, y=2.5)
        mapped = SimpleNamespace(x=3.5, y=7.5)
        also_mapped = SimpleNamespace(x=5.5, y=7.5)
        self.assertEqual(prefer_mapped([sparse, mapped, also_mapped], grid, 1., (0., 0.), 2.),
                         [mapped, also_mapped])
        self.assertAlmostEqual(known_free_fraction(grid, 1., (0., 0.), (.5, 9.5), 1.), 4/9)


if __name__ == "__main__":
    unittest.main()
