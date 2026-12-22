"""Floor projection, occlusion and cold-start controls for the offline experiment."""
import unittest
from collections import Counter
from types import SimpleNamespace

import numpy as np

from replay_floor_appearance import (FloorAppearance, View, contacts, features, learn_tracks,
                                     project, visible_tracks)


class FloorAppearanceTest(unittest.TestCase):
    def setUp(self):
        self.info = SimpleNamespace(k=[50., 0, 16., 0, 50., 12., 0, 0, 1.],
                                    p=[50., 0, 16., 0, 0, 50., 12., 0, 0, 0, 1., 0],
                                    d=[0.]*5, distortion_model="plumb_bob", width=32, height=24)
        self.camera = np.eye(4)
        self.camera[:3, 3] = (2, -1, 0)
        self.world = np.array([[2., -1., 1.]])

    def test_project_in_camera_coordinates_and_reject_behind_camera(self):
        xyz = np.vstack([self.world, [2., -1., -1.]])
        idx, u, v, z = project(xyz, self.camera, self.info)
        np.testing.assert_equal([idx, u, v, z], [[0], [16], [12], [1.]])

    def test_native_foreground_wins_and_mirror_is_not_a_label(self):
        depth = np.zeros((24, 32), np.uint16)
        def counts():
            strong, weak, nearer = visible_tracks(self.world, self.camera, self.info, depth)
            return len(strong), len(weak), nearer
        self.assertEqual(counts(), (0, 1, 0))
        depth[12, 16] = 1500
        self.assertEqual(counts(), (0, 0, 0))
        depth[12, 16] = 1000
        self.assertEqual(counts(), (1, 0, 0))
        depth[11, 17] = 750
        self.assertEqual(counts(), (0, 0, 1))

    def test_measured_steer_offset_moves_the_contact_patch(self):
        vehicle = dict(wheel_radius=.1, wheels={"FL": dict(x=.14, y=.12, offset=.1025)})
        np.testing.assert_allclose(contacts(np.eye(4), {"FL": np.pi/2}, vehicle),
                                   [[.0375, .12, -.1]])

    def test_glossy_labels_need_two_separated_precontact_exposures(self):
        rgb = np.full((24, 32, 3), 130, np.uint8)
        mm = np.zeros((24, 32), np.uint16)
        def view(t, dx=0, image=rgb):
            pose = self.camera.copy()
            pose[0, 3] += dx
            return View(t, pose, pose, image, mm)
        def learn(views):
            counts = Counter()
            changed = learn_tracks(FloorAppearance(), self.world, views, 1_000_000_000,
                                   self.info, self.info, counts)
            return changed, counts["weak_samples"]
        old = view(100_000_000)
        self.assertEqual(learn([old]), (False, 0))
        self.assertEqual(learn([old, view(500_000_000)]), (False, 0))
        self.assertEqual(learn([old, view(1_100_000_000, .05)]), (False, 0))
        self.assertEqual(learn([old, view(500_000_000, .05, rgb//2)]), (False, 0))
        self.assertEqual(learn([old, view(500_000_000, .05)]), (True, 1))

    def test_untrained_model_abstains_and_different_texture_or_colour_can_break_continuity(self):
        model = FloorAppearance()
        image = np.full((12, 12, 3), 140, np.uint8)
        u, v = np.array([5]), np.array([6])
        samples = features(image, u, v)
        self.assertIsNone(model.matches(samples))
        model.learn(np.repeat(samples, 12, axis=0))
        self.assertTrue(model.matches(samples)[0])
        image[6, 5] = [180, 30, 30]
        self.assertFalse(model.matches(features(image, u, v))[0])
        image[6, 5] = 140
        image[4, 5] = 20
        self.assertFalse(model.matches(features(image, u, v))[0])
