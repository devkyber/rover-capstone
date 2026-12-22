"""Sensor, trajectory, UI and wire tests with no device or network."""
import math
from pathlib import Path
import tempfile
import unittest

from v22_scout.attitude import UINT32
from v22_scout.flight import EnergyCurve, FlightTracker, MM_PER_COUNT, predict, travel


def sample(ms, event=0, **updates):
    frame = dict(ms=ms, imu_ms=ms, enc_ok=True, imu_ok=True, load_total=-90000,
                 load_seen=True, jump_id=event, jump_ms=0, jump_counts=None,
                 load_counts=12, load_raw=-190001)
    frame.update(updates)
    return frame


def release(ms, event=1, **updates):
    f = sample(ms, event, jump_ms=ms, load_seen=False, jump_counts=-90000)
    f.update(updates)
    return f


def pose(heading=0., elevation=45., state="STEADY"):
    return dict(state=state, heading_deg=heading, elevation_deg=elevation,
                tilt_deg=90-elevation if elevation is not None else None)


class PhysicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.curve = EnergyCurve()

    def test_bundled_table_and_no_extrapolation(self):
        self.assertEqual(len(self.curve.mm), 731)
        self.assertEqual(self.curve.energy(0), 0)
        self.assertEqual(self.curve.energy(120), 2.9095718286834855)
        self.assertEqual(self.curve.energy(350), 11.226410867773279)
        self.assertEqual(self.curve.energy(370.4610566037736), 11.945956721311475)
        midpoint = (1.0+1.3550440251572327)/2
        self.assertAlmostEqual(self.curve.energy(midpoint),
                               (.0007990296657244595+.0012185655737704916)/2, places=15)
        for invalid in (-.0001, 370.462, None, True, math.nan, math.inf):
            with self.assertRaises(ValueError):
                self.curve.energy(invalid)

    def test_missing_or_invalid_table_does_not_stop_telemetry(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"test.csv"
            for rows in (None, "0,500,0\n0,500,1", "0,500,0\n2,498,nan", "2,498,3"):
                if rows:
                    path.write_text("deformation_mm,end_gap_mm,input_energy_6_battens_J\n"+rows)
                tracker = FlightTracker(path=path)
                tracker.update(sample(100), pose(), 1.)
                self.assertIsNone(tracker.current)
                self.assertIn("energy.csv", tracker.message)

    def test_ground_frame_and_energy_balance(self):
        self.assertAlmostEqual(travel(-90427), 119.99945884831705)
        self.assertEqual(travel(90427), travel(-90427))
        for az, unit in [(0, (1, 0)), (90, (0, 1)), (-90, (0, -1)), (-180, (-1, 0))]:
            f = predict(self.curve, -90427, 243.2, .631, az, 45)
            self.assertAlmostEqual(.5*.2432*f.v**2, .631*f.j)
            self.assertAlmostEqual(f.distance, f.v**2/9.80665)
            self.assertAlmostEqual(f.x, unit[0]*f.distance)
            self.assertAlmostEqual(f.y, unit[1]*f.distance)
            self.assertAlmostEqual(f.h, f.distance/4)
            self.assertAlmostEqual(f.bearing, az)
            for fraction in (0., .2, .5, .8, 1.):
                x, y, z = f.point(fraction)
                t = f.t*fraction
                self.assertAlmostEqual(x, f.x*fraction)
                self.assertAlmostEqual(y, f.y*fraction)
                self.assertAlmostEqual(z, f.v*t/math.sqrt(2)-9.80665*t*t/2)

    def test_no_invalid_trajectories(self):
        for change in (dict(mass_g=None), dict(mass_g=math.nan), dict(mass_g=0), dict(mass_g=250),
                       dict(efficiency=0), dict(efficiency=1.1), dict(az=None),
                       dict(el=85), dict(el=-1), dict(el=0), dict(counts=None),
                       dict(counts=True), dict(counts=1), dict(counts=300000)):
            values = dict(counts=90000, mass_g=243.2, efficiency=.631, az=0, el=45)
            values.update(change)
            with self.subTest(change=change), self.assertRaises(ValueError):
                predict(self.curve, **values)


class TrackerTests(unittest.TestCase):
    def setUp(self):
        self.tracker = FlightTracker()

    def test_fixed_mass_and_default_conversion(self):
        t = self.tracker
        self.assertEqual(t.mass_g, 243.2)
        self.assertEqual(t.efficiency, .631)
        with self.assertRaises(AttributeError):
            t.mass_g = 250
        t.update(sample(100, load_total=263747), pose(), 1.)
        self.assertAlmostEqual(t.current.kinetic, 7.08388031344)
        self.assertAlmostEqual(t.current.v, 7.63253527230)
        self.assertAlmostEqual(t.current.distance, 5.94041743948)
        self.assertAlmostEqual(t.current.h, 1.48510435987)
        self.assertAlmostEqual(t.current.t, 1.10068523883)

    def test_preview_uses_total_and_release_freezes_prior_angles(self):
        t = self.tracker
        t.update(sample(100), pose(30, 50), 1.)
        self.assertEqual(t.current.mode, "preview")
        self.assertAlmostEqual(t.current.mm, 90000*MM_PER_COUNT)
        t.update(release(150, jump_counts=-91000, load_total=-20), pose(-50, 32), 1.05)
        frozen = t.current
        self.assertEqual((frozen.mode, frozen.id, frozen.az, frozen.el), ("jump", 1, 30, 50))
        self.assertAlmostEqual(frozen.mm, 91000*MM_PER_COUNT)
        self.assertAlmostEqual(frozen.kinetic, .631*frozen.j)
        self.assertNotIn("kinetic", frozen.wire())
        # The same snapshot on every subsequent response must not count again.
        t.efficiency = .42
        for i in range(20):
            t.update(release(200+i*50, jump_ms=150), pose(None, 90, "VERTICAL"), 1.1+i*.05)
            self.assertIs(t.current, frozen)
        self.assertEqual(len(t.history), 1)
        self.assertEqual(t.origin, (frozen.x, frozen.y))

    def test_multiple_hops_reset_and_no_replay_on_connect(self):
        t = self.tracker
        t.update(release(50, 91), pose(), .05)
        self.assertIsNone(t.current)
        t.update(sample(100, 91), pose(0), .1)
        t.update(release(150, 92), pose(), .15)
        distance = t.current.distance
        t.update(sample(200, 92, load_seen=False, load_total=0), pose(), .2)
        self.assertEqual(t.origin, (distance, 0))
        t.update(sample(250, 92), pose(90), .25)
        self.assertAlmostEqual(t.current.x0, distance)
        self.assertAlmostEqual(t.current.bearing, 45)
        t.update(release(300, 93), pose(), .3)
        self.assertAlmostEqual(t.current.x, distance)
        self.assertAlmostEqual(t.current.y, distance)
        self.assertAlmostEqual(t.current.radius, math.sqrt(2)*distance)
        self.assertEqual(len(t.history), 2)
        t.reset_origin()
        self.assertFalse(t.history)
        self.assertEqual(t.origin, (0, 0))
        self.assertIsNone(t.current)
        t.update(release(350, 93), pose(), .35)
        self.assertIsNone(t.current)
        t.update(sample(400, 93), pose(30), .4)
        self.assertEqual(t.current.x0, 0)
        self.assertAlmostEqual(t.current.mm, 90000*MM_PER_COUNT)

    def test_rejected_or_duplicate_release_keeps_origin(self):
        t = self.tracker
        t.update(sample(100), pose(), .1)
        t.update(sample(150, ok=False, servo_deg=110), pose(), .15)
        self.assertEqual(t.current.mode, "preview")
        self.assertEqual(t.origin, (0., 0.))
        self.assertFalse(t.history)

    def test_counter_and_time_wrap(self):
        t = self.tracker
        t.update(sample(UINT32-70, UINT32), pose(-25), .01)
        t.update(release(54, 1, jump_ms=45), pose(), .135)
        self.assertEqual(t.current.mode, "jump")
        self.assertEqual(t.current.az, -25)

    def test_stale_missing_or_invalid_release_blocks_accumulation_until_origin_reset(self):
        cases = [(sample(100), pose(), release(226, jump_ms=200), .2),
                 (sample(100), pose(), release(150), .226),
                 (sample(100), pose(), release(150, jump_ms=98), .15),
                 (sample(100), pose(), release(150, jump_ms=151), .15),
                 (sample(100), pose(), release(150, 2), .15),
                 (sample(100), pose(), release(150, jump_counts=None), .15),
                 (sample(100), pose(), release(150, jump_counts=-300000), .15),
                 (sample(100), pose(None, 85, "VERTICAL"), release(150), .15),
                 (sample(100, load_total=None), pose(), release(150), .15),
                 (sample(100, imu_ms=80), pose(), release(150), .15)]
        for before, angles, after, when in cases:
            with self.subTest(before=before, after=after, when=when):
                t = self.tracker
                t.reset()
                t.update(before, angles, .1)
                t.update(after, pose(), when)
                self.assertIsNone(t.current)
                self.assertFalse(t.history)
                self.assertTrue(t.error)
                t.update(sample(350, after["jump_id"]), pose(), .35)
                self.assertIsNone(t.current)
                t.reset_origin()
                t.update(sample(400, after["jump_id"]), pose(), .4)
                self.assertEqual(t.current.mode, "preview")

    def test_legacy_and_invalid_fields(self):
        t = self.tracker
        t.update(dict(ms=100), pose(), 1.)
        self.assertIn("Update FW", t.message)
        for change in (dict(load_total=True), dict(load_total=UINT32+1), dict(load_seen=1),
                       dict(jump_id=False), dict(jump_ms=None), dict(jump_counts=.1)):
            t.update(sample(100, **change), pose(), 1.)
            self.assertIsNone(t.current)
