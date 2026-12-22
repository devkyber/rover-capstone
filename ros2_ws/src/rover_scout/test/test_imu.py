"""Synthetic full-rate sample streams. No hardware, networking or real-time sleeps."""
import copy
import math
import struct
import unittest

from v22_scout.attitude import Attitude
from v22_scout.imu import ImuFilter
from v22_scout.jumper import unpack_samples


U32 = 0xffffffff
LEVEL = (0., 1., 0.)
REST = (0., 0., 0.)


def rows(start, count, accel=LEVEL, gyro=REST, *, idle=True, step=2500):
    return [((start+i*step) & U32, idle, *accel, *gyro) for i in range(count)]


def read(attitude, result, ms):
    return attitude.update(dict(result, imu_ok=True, imu_ms=ms, ms=ms,
                                wheel_on=False, load_on=False, servo_deg=0))


class ImuTests(unittest.TestCase):
    def setUp(self):
        self.imu = ImuFilter()

    def aligned(self, start=0, accel=LEVEL, gyro=REST):
        result = self.imu.update(rows(start, 801, accel, gyro))
        self.assertEqual(result["att_state"], "STEADY")
        self.assertBasis(result)
        return result

    def assertBasis(self, result):
        up, ref = result["att_up"], result["att_ref"]
        self.assertAlmostEqual(math.hypot(*up), 1., places=12)
        self.assertAlmostEqual(math.hypot(*ref), 1., places=12)
        self.assertAlmostEqual(sum(a*b for a, b in zip(up, ref)), 0., places=12)

    def test_snapshot_empty_and_reset(self):
        initial = self.imu.update([])
        self.assertEqual(initial, dict(att_state="CALIBRATING", att_epoch=1,
                                       att_up=[0., 0., 1.], att_ref=[1., 0., 0.]))
        known = self.aligned()
        self.assertEqual(self.imu.update(()), known)
        known["att_up"][1] = 20
        self.assertEqual(self.imu.update([])["att_up"], list(LEVEL))
        self.imu.reset()
        self.assertEqual(self.imu.update([]), dict(initial, att_epoch=2))
        self.assertEqual(self.aligned()["att_epoch"], 2)

    def test_alignment_requires_time_and_distinct_samples_across_wrap(self):
        first = U32-1_000_000
        # The maximum permitted sample interval gives only 101 samples in 2 s.
        sparse = rows(first, 200, step=20_000)
        a = self.imu.update(sparse[:101])
        self.assertEqual(a["att_state"], "CALIBRATING")
        self.assertEqual(self.imu.update(sparse[101:-1])["att_state"], "CALIBRATING")
        self.assertEqual(self.imu.update(sparse[-1:])["att_state"], "STEADY")
        self.imu.reset()
        self.assertEqual(self.imu.update(rows(first, 800))["att_state"], "CALIBRATING")
        self.assertEqual(self.imu.update(rows(first+2_000_000, 1))["att_state"], "STEADY")

    def test_bad_alignment_conditions_restart_the_window(self):
        for change in (dict(idle=False), dict(accel=REST), dict(accel=(0, .94, 0)),
                       dict(accel=(0, 1.06, 0)), dict(accel=(0, 0, 1)),
                       dict(gyro=(0, 0, 3.1)), dict(gyro=(0, 1.5, 0))):
            with self.subTest(change=change):
                self.imu.reset()
                self.imu.update(rows(0, 800))
                self.imu.update(rows(2_000_000, 1, **change))
                partial = self.imu.update(rows(2_002_500, 800))
                self.assertEqual(partial["att_state"], "CALIBRATING")
                self.assertEqual(self.imu.update(rows(4_002_500, 1))["att_state"], "STEADY")

    def test_reference_is_horizontal_even_at_seed_pole(self):
        result = self.aligned(accel=(-1., 0., 0.))
        self.assertEqual(result["att_ref"], [0., 1., 0.])
        self.imu.reset()
        self.aligned(accel=(.36, -.48, .8))

    def test_full_rate_yaw_counts_between_packet_boundaries(self):
        # Pulse in the middle of a batch, with identical zero rates at both ends.
        # Integrating just its final sample would lose the whole 4.5-degree turn.
        pose = Attitude()
        result = self.aligned(start=U32-2_005_000)
        read(pose, result, 100)
        self.assertTrue(pose.set_forward())
        raw = rows(U32-2500, 1, gyro=(0, -900, 0), idle=False)
        raw += rows(U32+5000, 1, idle=False)
        raw += rows(U32+7500, 1, idle=False)
        separate = copy.deepcopy(self.imu)
        for row in raw:
            split = separate.update([row])
        result = self.imu.update(raw)
        self.assertEqual(result, split)
        self.assertEqual(result["att_state"], "TRACKING")
        self.assertAlmostEqual(read(pose, result, 150)["heading_deg"], 4.5, places=6)
        self.assertBasis(result)

    def test_416_hz_packed_samples_and_counter_wrap_during_turn(self):
        # Exercise the real wire decoder, including bias and signed raw data.
        pose = Attitude()

        def packet(start, count, turning):
            stream = bytearray()
            for i in range(start, start+count):
                us = (U32-2_200_000+round(i*1_000_000/416)) & U32
                stream.extend(struct.pack("<IB6h", us, not turning, 2,
                                          -4-700*turning, 10, 0, 1025, 0))
            return self.imu.update(unpack_samples(stream.hex()))

        for i in range(0, 833, 21):
            result = packet(i, min(833-i, 21), False)
        self.assertEqual(result["att_state"], "STEADY")
        read(pose, result, 2000)
        self.assertTrue(pose.set_forward())
        for i in range(833, 1249, 21):
            count = min(1249-i, 21)
            result = packet(i, count, True)
            self.assertEqual(result["att_state"], "TRACKING")
            self.assertBasis(result)
            read(pose, result, round((i+count-1)*1000/416))
        final = read(pose, packet(1249, 1, False), 3002)
        self.assertAlmostEqual(final["heading_deg"], 49., places=5)
        self.assertAlmostEqual(final["elevation_deg"], 0.)

    def test_bias_freefall_landing_and_pitch_jump(self):
        pose = Attitude()
        bias = (.14, -.22, .73)
        first = self.aligned(gyro=bias)
        read(pose, first, 2000)
        self.assertTrue(pose.set_forward())
        us = 2_000_000

        def run(n, accel, rate=REST):
            nonlocal us
            gyro = tuple(g+b for g, b in zip(rate, bias))
            result = self.imu.update(rows(us+2500, n, accel, gyro))
            us += n*2500
            self.assertEqual(result["att_epoch"], first["att_epoch"])
            self.assertBasis(result)
            return result

        # 0.5 s at 100 degrees/s over takeoff, free fall and impact.
        for accel, count in [((0, 3, 0), 20), (REST, 160), ((0, 0, 32), 20)]:
            for _ in range(count//20):
                result = run(20, accel, (0, -100, 0))
                self.assertEqual(result["att_state"], "TRACKING")
                read(pose, result, us//1000)
        # A misleading 1 g direction lasts less than the 550 ms quiet interval.
        for accel in ((0, 0, -1), LEVEL):
            for _ in range(10):
                result = run(20, accel)
                self.assertEqual(result["att_state"], "TRACKING")
                reading = read(pose, result, us//1000)
                self.assertAlmostEqual(reading["heading_deg"], 50., places=5)
                self.assertAlmostEqual(reading["elevation_deg"], 0.)
        self.assertEqual(run(20, LEVEL)["att_state"], "TRACKING")
        self.assertEqual(run(1, LEVEL)["att_state"], "STEADY")
        for _ in range(10):
            read(pose, run(20, REST, (-40, 0, 0)), us//1000)
        result = run(20, (4, 0, 0))
        reading = read(pose, result, us//1000)
        self.assertAlmostEqual(reading["heading_deg"], 50., places=5)
        self.assertAlmostEqual(reading["elevation_deg"], 20., places=5)
        # Twenty more seconds of slow yaw, without a heading expiry.
        up = result["att_up"]
        for _ in range(400):
            result = run(20, up, tuple(-2*a for a in up))
            read(pose, result, us//1000)
        reading = read(pose, run(20, up), us//1000)
        self.assertAlmostEqual(reading["heading_deg"], 90., places=4)
        self.assertAlmostEqual(reading["elevation_deg"], 20., places=5)

    def test_gravity_mismatch_waits_for_contiguous_quiet_samples(self):
        self.aligned()
        wrong = (0, -1, 0)
        result = self.imu.update(rows(2_002_500, 220, wrong))
        self.assertEqual(result["att_state"], "TRACKING")
        self.assertEqual(result["att_up"], list(LEVEL))
        result = self.imu.update(rows(2_552_500, 1, wrong))
        self.assertEqual(result["att_state"], "DISTURBED")
        self.assertEqual(result["att_epoch"], 2)

    def test_tilt_correction_after_settling_preserves_yaw(self):
        self.aligned()
        angle = math.radians(6)
        observed = (math.sin(angle), math.cos(angle), 0.)
        raw = rows(2_002_500, 1400, observed)
        partial = self.imu.update(raw[:220])
        self.assertEqual(partial["att_state"], "TRACKING")
        self.assertEqual(partial["att_up"], list(LEVEL))
        valid = self.imu.update(raw[220:])
        self.assertEqual(valid["att_state"], "STEADY")
        self.assertBasis(valid)
        for a, b in zip(valid["att_up"], observed):
            self.assertAlmostEqual(a, b, places=7)
        expected = (math.cos(angle), -math.sin(angle), 0.)
        for a, b in zip(valid["att_ref"], expected):
            self.assertAlmostEqual(a, b, places=7)

    def test_explicit_overflow_requires_new_reference_even_within_one_batch(self):
        pose = Attitude()
        read(pose, self.aligned(), 3000)
        self.assertTrue(pose.set_forward())
        self.assertEqual(self.imu.update([], gap=True)["att_state"], "DISTURBED")
        self.assertEqual(self.imu.update([], gap=True)["att_epoch"], 2)
        result = self.imu.update(rows(2_002_500, 801), gap=True)
        self.assertEqual(result["att_state"], "STEADY")
        self.assertEqual(result["att_epoch"], 2)
        self.assertIsNone(read(pose, result, 3050)["heading_deg"])
        recovered = self.imu.update(rows(4_005_000, 801), gap=True)
        self.assertEqual(recovered["att_state"], "STEADY")
        self.assertEqual(recovered["att_epoch"], 3)

    def test_invalid_samples_and_large_or_backward_interval(self):
        self.aligned()
        failures = [rows(t, 1)[0] for t in (2_020_001, 2_000_000, 1_999_999)]
        failures += [None, (1, True),
                    (0, 1, *LEVEL, *REST), (-1, True, *LEVEL, *REST),
                    (U32+1, True, *LEVEL, *REST), (2_002_500, True, 1e20, 0, 0, *REST)]
        for axis in range(6):
            for value in (math.nan, math.inf, "1", True):
                sample = list(rows(2_002_500, 1)[0])
                sample[axis+2] = value
                failures.append(sample)
        for axis in range(3):
            for sign in (-1, 1):
                sample = list(rows(2_002_500, 1)[0])
                sample[axis+5] = sign*1900
                failures.append(sample)
        for sample in failures:
            with self.subTest(sample=sample):
                other = copy.deepcopy(self.imu)
                result = other.update([sample])
                self.assertEqual(result["att_state"], "DISTURBED")
                self.assertEqual(result["att_epoch"], 2)
                self.assertBasis(result)
        limit = self.imu.update(rows(2_020_000, 1, gyro=(0, 1899, 0)))
        self.assertEqual(limit["att_state"], "TRACKING")


if __name__ == "__main__":
    unittest.main()
