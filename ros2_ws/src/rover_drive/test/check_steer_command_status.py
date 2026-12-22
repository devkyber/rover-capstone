"""Native status contract, using only the core, a fake clock and a traced bus."""
from copy import deepcopy
import sys
import unittest

import yaml

from check_drive_equivalence import NAMES, PACKAGE, command, native_trace, start


class SteeringCommandStatus(unittest.TestCase):
    def setUp(self):
        self.params = yaml.safe_load((PACKAGE / "config" / "rover.yaml").read_text(encoding="utf-8"))[
            "drive"]["ros__parameters"]

    def trace(self, events, params=None, sim=False):
        return native_trace(EXECUTABLE, params or self.params, events, sim=sim)

    def commanded(self, snapshot):
        angles = snapshot[0]["steer_command_deg"]
        self.assertEqual(set(angles), set(NAMES))
        return angles

    def configured_offsets(self, align=False):
        params = deepcopy(self.params)
        params["align_steering_on_startup"] = align
        events, expected = [], {}
        # Mixed servo signs, calibrated zeros and extended-position turns catch
        # both servo-ID/order mistakes and conversion in the wrong frame.
        for i, (name, delta, turns, sign) in enumerate(zip(
                NAMES, (-120, 100, 80, -90), (1, -1, 2, -2), (1, -1, -1, 1))):
            wheel = params["wheels"][name]
            wheel.update(steer_zero=1900 + 37 * i, steer_sign=sign)
            raw = wheel["steer_zero"] + turns * 4096 + sign * delta
            events.append((1.0, "feedback", wheel["steer_id"], 0, 0, raw))
            expected[name] = round(delta * 360 / 4096, 1)
        return params, events, expected

    def test_drive_encoder_read_is_signed_physical_and_bound_to_a_successful_cycle(self):
        params = deepcopy(self.params)
        params["align_steering_on_startup"] = False
        events = [(1., "cycle")]
        expected = {}
        for name, raw in zip(NAMES, (-2147483648, 2049, -4097, 2147483647)):
            wheel = params["wheels"][name]
            events.append((1.01, "feedback", wheel["drive_id"], 0, 0, raw))
            expected[name] = dict(id=wheel["drive_id"], sign=wheel["drive_sign"], raw=raw)
        events += [(1.02, "flip", True, 1), (1.03, "cycle"), (1.04, "status"),
                   (1.05, "estop", True), (1.06, "status"), (1.07, "cycle")]
        startup, good, held, closed, stopped = [row[0] for row in self.trace(events, params)]
        self.assertNotIn("drive_encoders", startup)
        sample = good["drive_encoders"]
        self.assertEqual(sample["wheels"], expected)
        self.assertTrue(0 < sample["start_ns"] <= sample["end_ns"] <= good["wheel_write"]["stamp_ns"])
        self.assertEqual(held["drive_encoders"], sample)
        self.assertNotIn("drive_encoders", closed)
        self.assertGreater(stopped["drive_encoders"]["input_generation"], sample["input_generation"])

    def test_drive_encoder_read_is_dropped_even_on_a_transient_failure(self):
        for fault in ("read", "steer", "drive"):
            with self.subTest(fault=fault):
                events = start() + [command(1.1), (1.11, "fault", fault), (1.12, "cycle"),
                                    (1.13, "fault", "none"), (1.14, "cycle")]
                good, failed, recovered = [row[0] for row in self.trace(events)[-3:]]
                self.assertIn("drive_encoders", good)
                self.assertNotIn("drive_encoders", failed)
                self.assertGreater(recovered["drive_encoders"]["start_ns"], good["drive_encoders"]["end_ns"])

    def test_absent_until_first_successful_write(self):
        for fault in ("read", "steer"):
            with self.subTest(fault=fault):
                events = [(1.0, "status"), (1.0, "fault", fault), (1.0, "cycle"),
                          (3.1, "fault", "none"), (3.1, "cycle")]
                before, failed, written = self.trace(events)
                self.assertNotIn("steer_command_deg", before[0])
                self.assertNotIn("steer_command_deg", failed[0])
                self.assertEqual(self.commanded(written), dict.fromkeys(NAMES, 0.0))

    def test_first_hold_write_reports_per_wheel_degrees(self):
        params, events, expected = self.configured_offsets()
        snapshot, = self.trace(events + [(1.0, "cycle")], params)
        self.assertTrue(snapshot[0]["ready"])
        self.assertNotIn("steer_deg", snapshot[0])  # No cyclic feedback yet.
        self.assertEqual(self.commanded(snapshot), expected)

    def test_alignment_reports_each_successful_neutral_write(self):
        for fail_at in (None, 2):
            with self.subTest(fail_at=fail_at):
                params, events, expected = self.configured_offsets(align=True)
                if fail_at is not None:
                    motor = params["wheels"][NAMES[fail_at]]["steer_id"]
                    events.append((1.0, "fault", f"write4:{motor}"))
                snapshot, = self.trace(events + [(1.0, "cycle")], params)
                for name in NAMES[:fail_at]:
                    expected[name] = 0.0
                self.assertEqual(self.commanded(snapshot), expected)
                self.assertEqual(snapshot[0]["steering_aligning"], fail_at is None)

    def test_cyclic_goals_on_both_faces_and_flip_axes(self):
        for axis in ("roll", "pitch"):
            for inverted in (False, True):
                with self.subTest(axis=axis, inverted=inverted):
                    params = deepcopy(self.params)
                    params.update(flip_axis=axis, align_steering_on_startup=False)
                    # Stay inside the base config's asymmetric limits, with
                    # headings above its deadband on every wheel. A sideways
                    # request can be limited to equal headings on all wheels.
                    events = start() + [(1.1, "flip", inverted, int(inverted)),
                                        command(1.1, 0.1, 0.0, 0.12), (1.11, "cycle")]
                    snapshot = self.trace(events, params, sim=True)[-1]
                    self.assertEqual(snapshot[0]["inverted"], inverted)
                    goals, = [entry.split()[2:] for entry in snapshot[2] if entry.startswith("sync 116 ")]
                    raw_by_id = dict(zip(map(int, goals[::2]), map(int, goals[1::2])))
                    expected = {
                        name: round(w["steer_sign"] * (raw_by_id[w["steer_id"]] - w["steer_zero"])
                                    * 360 / 4096, 1)
                        for name, w in params["wheels"].items()
                    }
                    self.assertEqual(self.commanded(snapshot), expected)
                    self.assertGreater(len(set(expected.values())), 1)
                    self.assertNotEqual(expected, snapshot[0]["steer_deg"])

    def test_failed_steering_write_keeps_prior_targets(self):
        events = start() + [command(1.1, 0.1, 0.04, 0.3), (1.11, "cycle"),
                            (1.12, "fault", "steer"), command(1.12, 0.1, -0.04, -0.3),
                            (1.13, "cycle"), (1.14, "cycle"), (1.15, "cycle")]
        snapshots = self.trace(events)
        expected = self.commanded(snapshots[-4])
        for snapshot in snapshots[-3:]:
            self.assertEqual(self.commanded(snapshot), expected)
        self.assertFalse(snapshots[-1][0]["ready"])  # Last successful goals survive release.

    def test_successful_steering_write_survives_failed_drive_write(self):
        events = start() + [(1.1, "fault", "drive"), command(1.1, 0.1, 0.04, 0.3), (1.11, "cycle")]
        snapshots = self.trace(events)
        self.assertNotEqual(self.commanded(snapshots[-1]), self.commanded(snapshots[-2]))
        self.assertEqual(snapshots[-1][0]["last_bus_error"], "wheel velocity write failed")
        self.assertEqual(snapshots[-1][0]["wheel_write"], snapshots[-2][0]["wheel_write"])


if __name__ == "__main__":
    EXECUTABLE = sys.argv.pop(1)
    unittest.main()
