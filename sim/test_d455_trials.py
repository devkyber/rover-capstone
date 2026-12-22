"""Independent geometry checks for the CPU depth-trial renderer."""
import unittest

import numpy as np

from d455_trials import advance_commands, advance_speed, grade_range, near_target, shoe_range


class SceneGeometryTest(unittest.TestCase):
    def test_delayed_bounded_braking_integration(self):
        coast,speed = advance_speed(.25,.25,.25,.35)
        braking,end = advance_speed(speed,0.,2.,.35)
        self.assertAlmostEqual(end,0.)
        self.assertAlmostEqual(coast+braking,.25*.25+.25**2/(2*.35))

    def test_selector_ticks_do_not_activate_queued_setpoints_early(self):
        pending = [(.25, 0.), (.55, .20)]
        before, speed, target = advance_commands(0., .20, .25, .25, pending, .35)
        self.assertAlmostEqual(before, .05)
        self.assertEqual((speed, target), (.25, .25))
        after, speed, target = advance_commands(.20, .35, speed, target, pending, .35)
        self.assertAlmostEqual(speed, .25 - .35*.10)
        self.assertAlmostEqual(after, .25*.05 + (.25+speed)/2*.10)
        self.assertEqual((target, pending), (0., [(.55,.20)]))

    def test_ascending_grade_occludes_level_floor_and_descent_exposes_lower_ground(self):
        eye = np.array([0.,0.,.10])
        direction = np.array([[1.,0.,-.08]])
        direction /= np.linalg.norm(direction,axis=1)[:,None]
        distances = [grade_range(eye,direction,.5,g,5.)[0] for g in (.10,0.,-.05)]
        self.assertLess(distances[0],distances[1])
        self.assertLess(distances[1],distances[2])
        for distance,gradient in zip(distances,(.10,0.,-.05)):
            x,_,z = eye+distance*direction[0]
            self.assertAlmostEqual(z, gradient*(x-.5))

    def test_shoe_apex_height_and_distinct_small_boards(self):
        ray = np.array([[0.,0.,-1.]])
        target = np.array([1.,.14])
        actual = shoe_range(np.array([1.,.14,.2]),ray,target,.3,.065)
        self.assertAlmostEqual(.2-actual[0],.065)
        obs = np.array([[1.,.14]])
        self.assertTrue(near_target(obs,target,(.08,.095),.3,0.))
        self.assertFalse(near_target(obs,np.array([1.,-.14]),(.08,.095),.3,0.))


if __name__ == "__main__":
    unittest.main()
