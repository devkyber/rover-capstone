"""Pin ESDF semantics and comparison denominators without ROS or CUDA."""
from types import SimpleNamespace
import unittest

import numpy as np

from compare_nvblox import region_cells, slice_states, tally


class NvbloxComparisonTest(unittest.TestCase):
    def test_slice_unknown_free_and_lethal_follow_humble_plugin(self):
        msg = SimpleNamespace(width=2, height=2, resolution=.05, unknown_value=-1000.,
                              origin=SimpleNamespace(x=-.10, y=.20), data=[-.01, .01, -1000., 0.])
        xy = [[-.10, .20], [-.05, .20], [-.10, .25], [-.05, .25], [0., .25]]
        known, lethal = slice_states(msg, xy)
        np.testing.assert_array_equal(known, [True, True, False, True, False])
        np.testing.assert_array_equal(lethal, [True, False, False, True, False])

    def test_missing_slices_do_not_count_as_gpu_misses(self):
        totals = {}
        targets = region_cells([0., 0., .10, .05], .05)
        self.assertEqual(targets, {(0, 0), (1, 0)})
        tally(totals, "floor", targets, {(0, 0)}, .05)
        self.assertNotIn("paired_cell_samples", totals["floor"])
        msg = SimpleNamespace(width=2, height=1, resolution=.05, unknown_value=-1000.,
                              origin=SimpleNamespace(x=.025, y=.025), data=[-1000., 0.])
        tally(totals, "floor", targets, {(1, 0)}, .05, msg)
        self.assertEqual(dict(totals["floor"]),
                         dict(frames=2, cell_samples=4, cpu_marks=2, paired_frames=1,
                              paired_cell_samples=2, paired_cpu_marks=1, gpu_marks=1, gpu_unknown=1))
