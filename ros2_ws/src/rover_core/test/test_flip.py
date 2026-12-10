import math
import unittest

from rover_core.flip import (INVERTED, ON_SIDE, TRANSITION, UPRIGHT,
                             FlipClassifier)


def up_at(angle_deg):
    a = math.radians(angle_deg)          # roll from upright (0) to inverted (180)
    return (0.0, math.sin(a), math.cos(a))


class FlipTest(unittest.TestCase):
    def test_settles_inverted_after_roll(self):
        f = FlipClassifier()
        self.assertEqual(f.update(up_at(0), 0, 0.0).state, UPRIGHT)
        self.assertEqual(f.update(up_at(90), 0, 0.1).state, ON_SIDE)
        s = f.update(up_at(180), 0, 0.2)
        self.assertEqual((s.state, s.inverted), (TRANSITION, False))
        s = f.update(up_at(180), 0, 0.6)
        self.assertEqual((s.state, s.inverted), (INVERTED, True))

    def test_tumbling_keeps_last_mapping(self):
        f = FlipClassifier()
        f.update(up_at(0), 0, 0.0)
        s = f.update(up_at(170), math.radians(300), 0.1)
        self.assertEqual((s.state, s.inverted), (TRANSITION, False))

    def test_on_side_never_changes_mapping(self):
        f = FlipClassifier(inverted=True)
        for t in range(20):
            s = f.update(up_at(95), 0, t * 0.1)
            self.assertEqual((s.state, s.inverted), (ON_SIDE, True))

    def test_slope_within_face_band_stays_upright(self):
        f = FlipClassifier()
        self.assertEqual(f.update(up_at(35), 0, 0.0).state, UPRIGHT)


if __name__ == "__main__":
    unittest.main()
