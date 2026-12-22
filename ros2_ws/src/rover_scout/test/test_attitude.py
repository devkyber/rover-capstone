"""Offline tests of the actual Jetson head reference and quality decisions."""
import math
import unittest
from unittest.mock import patch
from v22_scout.attitude import Attitude, UINT32

def frame(ms=100, heading=0, elevation=0, **override):
    # Signed pitch of +Z. World up and north in the body at a known pose.
    t, h = map(math.radians, (elevation, heading))
    up = [0, math.cos(t), math.sin(t)]
    ref = [math.sin(h), -math.sin(t)*math.cos(h), math.cos(t)*math.cos(h)]
    f = dict(imu_ok=True, att_epoch=1, att_state="STEADY", imu_ms=ms, ms=ms,
             att_up=up, att_ref=ref, wheel_on=False, load_on=False, servo_deg=0)
    f.update(override)
    return f


class PoseTests(unittest.TestCase):
    def setup_ref(self, ms=100, heading=0, elevation=0):
        a = Attitude()
        self.assertTrue(a.update(frame(ms,heading,elevation))["can_forward"])
        self.assertTrue(a.set_forward())
        return a

    def test_bearing_and_tilt(self):
        a = self.setup_ref(heading=150)
        d = a.update(frame(150, -130, 70))
        self.assertAlmostEqual(d["heading_deg"],80)
        self.assertAlmostEqual(d["elevation_deg"],70)
        self.assertAlmostEqual(d["tilt_deg"],20)
        # The other end is now higher, so the upper end is 180° away from +Z.
        self.assertAlmostEqual(a.update(frame(200,80,-35))["heading_deg"],110)

    def test_elevation_before_calibration_for_both_ends(self):
        a = Attitude()
        for ms, pitch in enumerate((0, 16, -16, 45, -45, 80, -80, 84.9, -84.9, 85, -85, 90, -90), 100):
            d = a.update(frame(ms, 45, pitch))
            self.assertAlmostEqual(d["elevation_deg"], abs(pitch))
            self.assertAlmostEqual(d["tilt_deg"], 90-abs(pitch))
            self.assertIsNone(d["heading_deg"])
            self.assertEqual(d["state"], "VERTICAL" if abs(pitch) >= 85 else "SET ZERO")
            self.assertEqual(d["can_forward"], abs(pitch) < 85)

    def test_flat_calibration_adopts_either_end_then_holds_through_jitter(self):
        for sign in (-1, 1):
            a = Attitude()
            self.assertTrue(a.update(frame(100, 15, sign))["can_forward"])
            self.assertTrue(a.begin_calibration())
            for ms in range(200, 3300, 100):
                d = a.update(frame(ms, 15, (-1)**(ms//100)*2.9))
            self.assertAlmostEqual(d["heading_deg"], 0)
            self.assertIsNone(a.end_sign)
            for i, (pitch, expected) in enumerate([(0, 25), (4, 25), (-2.9, 25), (0, 25),
                                                   (-4, -155), (2.9, -155), (4, 25)]):
                d = a.update(frame(3300+i*100, 40, pitch*sign))
                self.assertAlmostEqual(d["heading_deg"], expected)
                self.assertAlmostEqual(d["elevation_deg"], abs(pitch))

    def test_known_end_survives_flat_calibration_and_rezero(self):
        a = self.setup_ref(heading=10, elevation=-20)
        self.assertAlmostEqual(a.update(frame(150, 35, 1))["heading_deg"], 25)
        self.assertTrue(a.begin_calibration())
        for ms in range(200, 3300, 100):
            d = a.update(frame(ms, 35))
        self.assertAlmostEqual(d["heading_deg"], 0)
        self.assertAlmostEqual(a.update(frame(3300, 25, 6))["heading_deg"], 170)
        self.assertTrue(a.set_forward())
        self.assertAlmostEqual(a.update(frame(3350, 45, 7))["heading_deg"], 20)
        a.reset()
        self.assertIsNone(a.end_sign)
        self.assertIsNone(a.zero_sign)
        self.assertIsNone(a.update(frame(3400, 10, 0))["heading_deg"])

    def test_hide_vertical(self):
        for sign in (1, -1):
            a = self.setup_ref(heading=10, elevation=sign*20)
            for i, pitch in enumerate((80, 84.9, 84.999, 85, 86, 87, 88, 89, 90, 84.9, 80)):
                d = a.update(frame(150+i*50, 25+i, sign*pitch))
                self.assertAlmostEqual(d["elevation_deg"], pitch)
                self.assertAlmostEqual(a.zero, 10)
                if pitch >= 85:
                    self.assertEqual(d["state"], "VERTICAL")
                    self.assertIsNone(d["heading_deg"])
                    self.assertFalse(a.set_forward())
                    self.assertFalse(a.begin_calibration())
                else:
                    self.assertEqual(d["state"], "STEADY")
                    self.assertAlmostEqual(d["heading_deg"], 15+i)
                    self.assertTrue(d["can_forward"])

    def test_wire_precision_at_vertical_threshold(self):
        for sign in (1, -1):
            a = self.setup_ref(heading=10, elevation=sign*20)
            for roll in range(0, 360, 5):
                r = math.radians(roll)
                f = frame(150+roll, 30, sign*85)
                for key in ("att_up", "att_ref"):
                    x, y, z = f[key]
                    v = (x*math.cos(r)-y*math.sin(r), x*math.sin(r)+y*math.cos(r), z)
                    f[key] = [round(value, 6) for value in v]
                d = a.update(f)
                self.assertEqual(d["state"], "VERTICAL")
                self.assertIsNone(d["heading_deg"])
                self.assertEqual(d["elevation_deg"], 85)
                self.assertEqual(d["tilt_deg"], 5)
            self.assertAlmostEqual(a.update(frame(550, 30, sign*84.9))["heading_deg"], 20)

    def test_continuous_heading_through_jump_and_time_wrap(self):
        start = UINT32-249
        a = self.setup_ref(start, 10)
        for diff in range(50, 60001, 50):
            heading = 35 if diff < 15000 else 75
            accel = {15000: 0, 15050: 7}.get(diff, 1)
            d = a.update(frame((start+diff) & UINT32, heading, 20,
                               att_state="STEADY" if accel == 1 else "TRACKING",
                               accel_g=[0, 0, accel]))
            self.assertAlmostEqual(d["heading_deg"], heading-10)
            self.assertAlmostEqual(d["elevation_deg"],20)
        self.assertEqual(d["state"], "STEADY")

    def test_calibration_requires_new_steady_samples_and_circular_mean(self):
        start = UINT32-249
        a = self.setup_ref(start)
        self.assertTrue(a.begin_calibration())
        self.assertIsNone(a.zero)
        self.assertFalse(a.set_forward())
        for i in range(32):
            # 32 samples from 0 to 3000 ms, evenly split across the wrap at ±180°.
            elapsed = round(i*3000/31)
            ms = (start + 50 + elapsed) & UINT32
            d = a.update(frame(ms, 179 if i%2 else -179))
            if i < 31:
                self.assertEqual(d["state"], "CALIBRATING")
                self.assertIsNone(d["heading_deg"])
                self.assertAlmostEqual(d["calibration_remaining_s"], (3000-elapsed)/1000)
                self.assertFalse(d["can_forward"])
                if i == 0:
                    for _ in range(100):
                        self.assertEqual(a.update(frame(ms, -179))["calibration_remaining_s"], 3)
        self.assertFalse(a.calibrating)
        self.assertIsNone(d["calibration_remaining_s"])
        self.assertAlmostEqual(abs(a.zero), 180)
        self.assertAlmostEqual(a.update(frame((ms+50) & UINT32, -160))["heading_deg"], 20)

    def test_motion_and_vertical_restart_the_entire_window(self):
        for change in (dict(wheel_on=True), dict(load_on=True), dict(servo_deg=80),
                       dict(att_state="TRACKING"), dict(elevation=85), dict(elevation=90)):
            with self.subTest(change=change):
                a = self.setup_ref()
                a.begin_calibration()
                for ms in range(200, 3200, 100):
                    a.update(frame(ms, 45))
                d = a.update(frame(3200, **change))
                self.assertEqual(d["calibration_remaining_s"], 3)
                self.assertIsNone(d["heading_deg"])
                for ms in range(3300, 6300, 100):
                    self.assertIsNone(a.update(frame(ms, 60))["heading_deg"])
                self.assertAlmostEqual(a.update(frame(6300, 60))["heading_deg"], 0)
                self.assertAlmostEqual(a.zero, 60)

    def test_bad_stream_cancels_calibration(self):
        for invalid in (None, frame(250, att_state="DISTURBED"), frame(250, att_epoch=2),
                        frame(250, imu_ms=230), frame(250, att_ref=[0,0,0]), frame(500)):
            a = self.setup_ref()
            a.begin_calibration()
            a.update(frame(200))
            a.update(invalid)
            self.assertFalse(a.calibrating)
            self.assertEqual(a.update(frame(550))["state"], "SET ZERO")
        a = self.setup_ref()
        a.begin_calibration()
        with patch("v22_scout.attitude.time.monotonic", return_value=a.received+.2):
            self.assertEqual(a.update(frame(100))["state"], "NO IMU")
            self.assertFalse(a.calibrating)

    def test_invalid_never_reuses_heading(self):
        for bad in [None, {}, frame(150,att_state="DISTURBED"),
                    frame(150,att_state="CALIBRATING"), frame(150,imu_ok=False),
                    frame(150,imu_ms=95), frame(150,att_up=[0,0,1]),frame(150,att_up=[0,0,float("nan")]),
                    frame(150,att_ref=[0,0,0]),frame(150,att_epoch=2),frame(450)]:
            a = self.setup_ref()
            self.assertIsNone(a.update(bad)["heading_deg"])
            self.assertIsNone(a.update(frame(500))["heading_deg"])

    def test_no_calibration_if_moving(self):
        for change in (dict(wheel_on=True),dict(load_on=True),dict(servo_deg=80),
                       dict(att_state="TRACKING")):
            a = self.setup_ref()
            d = a.update(frame(150,**change))
            self.assertFalse(d["can_forward"])
            self.assertFalse(a.set_forward())
            self.assertFalse(a.begin_calibration())

    def test_no_stale_controls_or_old_firmware(self):
        a = self.setup_ref()
        a.update(frame(150))
        with patch("v22_scout.attitude.time.monotonic",return_value=a.received+.26):
            self.assertFalse(a.set_forward())
            self.assertFalse(a.begin_calibration())
            self.assertIsNone(a.update(frame(200))["heading_deg"])
        self.assertEqual(a.update({"imu_ok":True})["state"],"OLD FW")

if __name__ == "__main__":
    unittest.main()
