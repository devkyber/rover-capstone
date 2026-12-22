"""End-to-end tests from raw V22 replies to Jetson pose and flight predictions."""
import math
import struct
import unittest
from unittest.mock import patch

from v22_scout import ScoutModel, predict_jump
from v22_scout.jumper import LEGACY_API, check_reply


COUNTS = -263747  # About 350 mm, with negative encoder polarity.
REST = (0, 725, 725)  # Equal Y and Z components give 45 degrees of elevation.
BIAS = (2, -4, 10)


class ModelTests(unittest.TestCase):
    def setUp(self):
        timer = patch("v22_scout.attitude.time.monotonic", return_value=100.)
        self.clock = timer.start()
        self.addCleanup(timer.stop)
        self.model = ScoutModel()
        self.ms = 0
        self.board = dict(api=LEGACY_API, ok=True, ready=True, reason="IDLE", driver_ok=True,
                          enc_ok=True, imu_ok=True, battery_mv=7400, servo_deg=0,
                          wheel_on=False, wheel_counts=0, wheel_raw=0, wheel_left_ms=0,
                          load_on=False, load_counts=0, load_raw=0, load_left_ms=0,
                          load_seen=False, load_total=None, jump_id=0, jump_ms=0,
                          jump_counts=None)

    def feed(self, frames=1, *, accel=REST, gyro=BIAS, gap=False, skip=0, delay=0, **fields):
        """Pack 416 Hz register values into 50 ms replies. No socket or sleeps."""
        self.board.update(fields)
        idle = not any(self.board[k] for k in ("wheel_on", "load_on", "servo_deg"))
        for _ in range(frames):
            first = self.ms*416//1000 + 1 + skip
            self.ms += 50
            last = self.ms*416//1000
            rows = b"".join(struct.pack("<IB6h", round(i*1e6/416), idle, *gyro, *accel)
                            for i in range(first, last+1))
            seq = self.ms//50
            reply = dict(self.board, seq=seq, ms=self.ms, imu_ms=round(last*1e6/416)//1000,
                         samples=rows.hex(), imu_gap=gap, accel_g=[x*.000976 for x in accel],
                         gyro_dps=[x*.070 for x in gyro])
            self.clock.return_value = 100. + self.ms/1000 + delay
            result = self.model.update(check_reply(reply, seq), received=self.clock.return_value)
        return result

    def calibrated(self, **fields):
        aligned = self.feed(45, **fields)
        self.assertEqual(aligned["pose"]["state"], "SET ZERO")
        self.assertTrue(self.model.calibrate())
        self.assertEqual(self.feed(60)["pose"]["state"], "CALIBRATING")
        pose = self.feed()["pose"]
        self.assertEqual(pose["state"], "STEADY")
        self.assertAlmostEqual(pose["heading_deg"], 0.)
        self.assertAlmostEqual(pose["elevation_deg"], 45.)

    def load(self):
        self.feed(load_on=True, load_seen=True, load_raw=COUNTS, load_total=COUNTS)
        return self.feed(load_on=False)

    def release(self, event=1, **kwargs):
        # The live encoder has already moved by the time this reply arrives.
        return self.feed(servo_deg=110, load_seen=False, load_total=-100, load_raw=-100,
                         jump_counts=COUNTS, jump_id=event, jump_ms=self.ms+1, **kwargs)

    def test_calibration_does_not_create_encoder_reference(self):
        self.assertFalse(self.model.calibrate())
        self.calibrated()
        waiting = self.feed()
        self.assertEqual(waiting["state"]["phase"], "AWAITING_LOCK")
        self.assertIsNone(waiting["compression_mm"])
        self.assertIsNone(waiting["flight"])
        locking = self.feed(16, servo_deg=80)
        self.assertEqual(locking["state"]["phase"], "LOCKING")
        self.assertIsNone(locking["compression_mm"])
        self.assertIsNone(self.feed(servo_deg=0)["compression_mm"])
        ready = self.feed(load_total=0)
        self.assertEqual(ready["state"]["phase"], "REFERENCED")
        self.assertEqual(ready["compression_mm"], 0)
        self.assertEqual(ready["stored_j"], 0)
        self.assertAlmostEqual(ready["pose"]["heading_deg"], 0)

    def test_release_freezes_pre_release_pose_and_signed_counts_once(self):
        self.calibrated(load_total=0)
        preview = self.load()
        self.assertEqual(preview["flight"]["mode"], "preview")
        self.assertEqual(preview["mass_g"], 243.2)
        self.assertEqual(preview["efficiency"], .631)
        self.assertAlmostEqual(preview["compression_mm"], 350.00052277380735)
        self.assertAlmostEqual(preview["stored_j"], 11.226434728120408)
        release = self.release(gyro=(1502, -4, 10))
        self.assertEqual(release["state"]["phase"], "RELEASE_COMMAND")
        self.assertGreater(abs(release["pose"]["elevation_deg"]-45), 3)
        self.assertLess(release["compression_mm"], 1)
        frozen = release["flight"]
        self.assertEqual(frozen, dict(preview["flight"], mode="jump", jump_id=1))
        self.assertAlmostEqual(frozen["range_m"], 5.940417439485191)
        airborne = self.feed(2, accel=(0, 0, 0))
        self.assertEqual(airborne["state"]["phase"], "AIRBORNE")
        self.assertEqual(airborne["flight"], frozen)
        settled = self.feed(20, servo_deg=0)
        self.assertEqual(settled["state"]["phase"], "SETTLED")
        self.assertEqual(settled["flight"], frozen)
        self.assertGreater(settled["compression_mm"], 0)
        self.assertEqual(self.model.station_packet(settled)["flight"]["id"], 1)

    def test_lock_keeps_landing_and_recalibration_keeps_encoder(self):
        self.calibrated(load_total=0)
        self.load()
        first = self.release()["flight"]
        self.feed(16, servo_deg=80)
        locked = self.feed(servo_deg=0, load_total=0, load_raw=0)
        self.assertEqual(locked["flight"], first)
        self.assertEqual(locked["compression_mm"], 0)
        self.assertEqual(self.load()["flight"]["start_xy_m"], first["landing_xy_m"])
        second = self.release(2)["flight"]
        self.assertEqual(second["start_xy_m"], first["landing_xy_m"])
        self.assertAlmostEqual(second["from_origin_m"], 2*first["range_m"])
        self.feed(16, servo_deg=80)
        self.feed(servo_deg=0, load_total=0, load_raw=0)
        loaded = self.load()
        self.feed(15)
        self.assertTrue(self.model.calibrate())
        reset = self.feed(65)
        self.assertEqual(reset["compression_mm"], loaded["compression_mm"])
        self.assertEqual(reset["flight"]["start_xy_m"], [0, 0])

    def test_gap_discards_preview_and_requires_new_calibration(self):
        for loss in (dict(gap=True), dict(skip=10)):
            with self.subTest(loss=loss):
                self.model = ScoutModel()
                self.calibrated(load_total=0)
                self.assertIsNotNone(self.load()["flight"])
                disrupted = self.feed(**loss)
                self.assertEqual(disrupted["state"]["phase"], "UNKNOWN")
                self.assertEqual(disrupted["pose"]["state"], "DISTURBED")
                self.assertIsNone(disrupted["flight"])
                self.assertIsNone(self.release()["flight"])
                recovered = self.feed(45, servo_deg=0)
                self.assertEqual(recovered["pose"]["state"], "SET ZERO")
                self.assertIsNone(recovered["flight"])

    def test_historical_and_missed_ids_do_not_create_a_jump(self):
        self.calibrated(load_total=0, jump_id=7, jump_ms=1, jump_counts=COUNTS)
        self.assertIsNone(self.feed()["flight"])
        self.assertEqual(self.load()["flight"]["start_xy_m"], [0, 0])
        self.assertIsNone(self.release(9)["flight"])
        self.feed(servo_deg=0)
        self.assertIsNone(self.load()["flight"])

    def check_unobserved_release(self, **loss):
        self.calibrated(load_total=0)
        self.assertIsNotNone(self.load()["flight"])
        snapshot = self.release(**loss)
        self.assertIsNone(snapshot["flight"])
        self.assertIsNone(self.model.station_packet(snapshot)["flight"])
        self.assertIn("Recalibrate", snapshot["prediction_status"])

    def test_gap_on_release_is_rejected(self):
        self.check_unobserved_release(gap=True)

    def test_stale_pre_release_pose_is_rejected(self):
        self.check_unobserved_release(delay=.1)  # 50 ms frame period + 100 ms delay > 125 ms.


class PredictionTests(unittest.TestCase):
    def test_rightward_arc_from_offset_origin(self):
        prediction = predict_jump(350., 90., 45., origin_xy_m=(2., -1.))
        stored = 11.226410867773279
        speed = math.sqrt(2*.631*stored/.2432)
        distance = speed**2/9.80665
        self.assertAlmostEqual(prediction["stored_j"], stored)
        self.assertAlmostEqual(prediction["kinetic_j"], stored*.631)
        self.assertAlmostEqual(prediction["speed_m_s"], speed)
        self.assertAlmostEqual(prediction["duration_s"], math.sqrt(2)*speed/9.80665)
        self.assertAlmostEqual(prediction["height_m"], distance/4)
        self.assertAlmostEqual(prediction["range_m"], distance)
        self.assertAlmostEqual(prediction["from_origin_m"], math.hypot(2, distance-1))
        self.assertAlmostEqual(prediction["bearing_deg"], math.degrees(math.atan2(distance-1, 2)))
        path = prediction["path_xyz_m"]
        self.assertEqual(len(path), 33)
        self.assertEqual(path[0], [2., -1., 0.])
        self.assertEqual(path[-1], prediction["landing_xy_m"]+[0.])
        for i, (x, y, z) in enumerate(path):
            fraction = i/32
            self.assertAlmostEqual(x, 2)
            self.assertAlmostEqual(y, -1+fraction*distance)
            self.assertAlmostEqual(z, distance*fraction*(1-fraction))

    def test_csv_midpoint_and_efficiency_override(self):
        mm = (.3237987421383648+1.)/2
        hop = predict_jump(mm, -90, 45, efficiency=.5)
        self.assertAlmostEqual(hop["stored_j"], .0007990296657244595/2, places=14)
        self.assertAlmostEqual(hop["kinetic_j"], hop["stored_j"]*.5)
        self.assertLess(hop["landing_xy_m"][1], 0)
        upper = predict_jump(370.4610566037736, 180, 84.9)
        self.assertAlmostEqual(upper["stored_j"], 11.945956721311475)

    def test_no_extrapolation_or_invalid_launch(self):
        for args in ((-1, 0, 45), (0, 0, 45), (370.462, 0, 45), (350, 181, 45),
                     (350, 0, 0), (350, 0, 85), (350, 0, 90), (350, math.nan, 45)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                predict_jump(*args)
        for kw in (dict(efficiency=0), dict(efficiency=63.1), dict(origin_xy_m=(0, math.inf))):
            with self.subTest(kwargs=kw), self.assertRaises(ValueError):
                predict_jump(350, 0, 45, **kw)
