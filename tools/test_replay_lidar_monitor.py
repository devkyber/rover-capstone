from types import SimpleNamespace
import unittest

import numpy as np

from replay_d455 import command_guard_config
from replay_lidar_monitor import BeamAudit, audit_beams, clip_commands


class LidarMonitorReplayTest(unittest.TestCase):
    def test_audit_checks_physical_envelope_on_either_face(self):
        wheels = {"FL": {"x": 0., "y": .22, "offset": 0.}}
        states = np.array([[1., 0.], [1.05, 0.]])
        mount = np.eye(4)
        mount[2, 3] = .0772
        for inverted in (False, True):
            with self.subTest(inverted=inverted):
                # Same chassis endpoints from a right-side-up or upside-down
                # scanner, expressed in the relay's respective index order.
                mount[:3, :3] = np.diag([1., -1., -1.]) if inverted else np.eye(3)
                native = np.array([1., .22, 1., .22])
                scan = SimpleNamespace(ranges=native, angle_min=0., angle_increment=np.pi/2,
                                       scan_time=.05, range_min=.05, range_max=25.)
                raw = (1., native[::-1] if inverted else native, -3*np.pi/2 if inverted else 0.)
                # Deliberately mark the return on the opposite side too. The
                # audit must flag that deletion even with the correct wheel hit.
                masked = (1., np.array([1., np.nan, 1., np.nan])[::-1] if inverted
                          else np.array([1., np.nan, 1., np.nan]), raw[2])
                audit = audit_beams(raw, masked, (1_000_000_000, 1_050_000_000, scan), mount,
                                    states, [1_000_000_000, 1_050_000_000], wheels, .124, .048, 0.)
                np.testing.assert_array_equal(np.flatnonzero(audit.in_envelope), [0] if inverted else [1])
                np.testing.assert_array_equal(np.flatnonzero(audit.removed & ~audit.in_envelope),
                                              [2] if inverted else [3])

    def test_outside_beams_can_stop_independently_of_removed_wheel_returns(self):
        time = 1_000_000_000
        stamp = [time]
        metadata = (0., .1, .05, 25., np.eye(3), np.zeros(3))
        raw = (stamp, [(1., np.array([.2, .2, .2, .2]), *metadata)])
        masked = (stamp, [(1., np.array([np.nan, .2, .2, .2]), *metadata)])
        audit = BeamAudit(np.array([True, False, False, False]), np.ones(4, dtype=bool),
                          np.array([0., .1, .1, .1]))
        trajectory = (stamp, [(np.zeros(3), np.array([0., 0., 0., 1.]))])
        commands = (stamp, [(.1, 0., 0.)], {})
        result = clip_commands((stamp, stamp), commands, trajectory, raw, masked, {0: audit},
                               command_guard_config()[2])
        self.assertEqual(result["raw_stops"], 1)
        self.assertEqual(result["masked_static_stops"], 1)
        self.assertEqual(result["outside_envelope_stops"], 1)
        self.assertEqual(result["masked_interventions_matched_outside_envelope"], 1)
        self.assertEqual(result["masked_stop_beams_in_envelope"], 0)
        self.assertEqual(result["masked_stop_beams"], 3)
