"""Replay regression gate tests on synthetic evidence (no bags needed)."""

import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest

import numpy as np

if __package__:
    from . import replay_gates as gates
else:
    import replay_gates as gates


def status(state, pose, goal=None, **extra):
    return {"state": state, "pose": list(pose), "goal": list(goal) if goal else None,
            "home": [0., 0., 0.], **extra}


def square(cx, cy, half=.25):
    return np.array([(cx + half, cy + half), (cx + half, cy - half),
                     (cx - half, cy - half), (cx - half, cy + half)])


def report(rate=20., zero=(1, 100), stopped=.1, active=30.):
    return {"sensors": {"map_to_odom": {"rate_hz": rate}},
            "commands": {gates.run_report.score_run.score_commands.FINAL:
                         {"active_messages": zero[1], "active_zero_messages": zero[0]}},
            "active_goal_motion": {"stop_time_fraction": stopped, "goal_active_s": active}}


def drive_to(streams, x_end, y=0., steps=21, t0=10.):
    """Straight drive along x with identity map->odom and odom-frame footprints."""
    streams.map_odom = [(t0 - 1, (0., 0., 0.)), (t0 + steps, (0., 0., 0.))]
    for i in range(steps):
        x = x_end * i / (steps - 1)
        streams.odom.append((t0 + i, (x, y, 0.), "base_link"))
        streams.footprints.append((t0 + i, "odom", square(x, y)))
        streams.status.append((t0 + i, status("GOTO", (x, y, 0.), (2., 0.))))


class StopBarTest(unittest.TestCase):
    def test_bars_and_missing_goal_time(self):
        self.assertIs(gates.stop_metrics(report())["pass"], True)
        self.assertIs(gates.stop_metrics(report(rate=7.9))["pass"], False)
        self.assertIs(gates.stop_metrics(report(zero=(10, 100)))["pass"], False)
        self.assertIs(gates.stop_metrics(report(stopped=.2))["pass"], False)
        self.assertIsNone(gates.stop_metrics(report(active=0.))["pass"])


class ArrivalTest(unittest.TestCase):
    def test_dither_counts_active_time_inside_radius_before_done(self):
        rows = [(0., status("GOTO", (0., 0.), (1., 0.))),
                (1., status("GOTO", (.9, 0.), (1., 0.))),   # inside 0.15 m
                (2., status("GOTO", (.92, 0.), (1., 0.))),
                (3., status("GOTO", (.95, 0.), (1., 0.))),
                (4., status("GOTO", (.95, 0.), (1., 0.))),
                (5., status("DONE", (.95, 0.), detail="goal reached"))]
        out = gates.arrival_metrics(rows)
        self.assertAlmostEqual(out["goto_max_inside_without_done_s"], 4.)
        self.assertFalse(out["dither_pass"])
        self.assertTrue(out["goal_reached"])
        self.assertFalse(out["home_reached"])

    def test_status_gap_is_capped_and_explore_then_home(self):
        rows = [(0., status("EXPLORE", (0., 0.), (2., 0.))),
                (1., status("RETURN", (.05, 0.), (0., 0.))),
                (9., status("DONE", (0., 0.), detail="home reached"))]
        out = gates.arrival_metrics(rows)
        self.assertAlmostEqual(out["max_inside_without_done_s"], gates.run_report.MISSION_FRESH_S)
        self.assertTrue(out["explore_then_home"])
        self.assertTrue(out["home_reached"])


class GeometryTest(unittest.TestCase):
    def test_polygon_signed_distance(self):
        poly = square(0., 0., .5).tolist()
        self.assertAlmostEqual(gates.polygon_signed_distance((0., 0.), poly), -.5)
        self.assertAlmostEqual(gates.polygon_signed_distance((1., 0.), poly), .5)

    def test_cloud_xyz_skips_extra_fields_and_nans(self):
        data = np.array([(1., 2., 3., 9.), (np.nan, 0., 0., 9.)], np.float32).tobytes()
        field = lambda name, offset: NS(name=name, offset=offset, datatype=7)
        msg = NS(fields=[field("x", 0), field("y", 4), field("z", 8), field("i", 12)],
                 point_step=16, width=2, height=1, is_bigendian=False, data=data)
        np.testing.assert_allclose(gates.cloud_xyz(msg), [[1., 2., 3.]])


class ShoeTest(unittest.TestCase):
    label = {"ahead_m": 1.0, "radius_m": .1}

    def test_drive_over_is_a_hit_and_plan_entry_is_counted(self):
        s = gates.Streams()
        drive_to(s, 1.5)
        s.plans.append((10., "map", 10., np.array([(0., 0.), (1., 0.), (2., 0.)])))
        out = gates.shoe_metrics(s, self.label, 0.)
        self.assertEqual(out["label_xy_m"], [1., 0.])
        self.assertTrue(out["hit"])
        self.assertFalse(out["pass"])
        self.assertEqual(out["plans_entering_cell"], 1)
        self.assertFalse(out["mark_before_reach"])
        self.assertEqual(out["depth_marks"]["/depth/low_marks"]["run_points"], 0)

    def test_detour_is_clear_and_early_mark_leads(self):
        s = gates.Streams()
        s.status.append((9., status("IDLE", (0., 0.))))
        drive_to(s, 1.5, y=.5)   # 0.5 m beside the label, footprint half 0.25
        s.status[1] = (10., status("GOTO", (0., .5, 0.), (2., 0.)))
        s.status[0] = (9., status("IDLE", (0., 0.)))
        # A base_link mark 1 m ahead of the rover at t=10 s lands on the label.
        s.marks["/depth/low_marks"].append((10., 10., "base_link", np.array([[1., -.5, .05]], np.float32)))
        s.plans.append((10., "odom", 10., np.array([(0., .5), (1., .5), (2., .5)])))
        out = gates.shoe_metrics(s, self.label, 0.)
        self.assertFalse(out["hit"])
        self.assertTrue(out["pass"])
        self.assertAlmostEqual(out["min_clearance_m"], .15, places=6)
        self.assertEqual(out["plans_entering_cell"], 0)
        self.assertTrue(out["mark_before_reach"])
        self.assertGreater(out["depth_marks"]["/depth/low_marks"]["lead_s"], 0)

    def test_missing_transform_gives_no_clearance(self):
        s = gates.Streams()
        drive_to(s, 1.5)
        s.map_odom = []
        out = gates.shoe_metrics(s, self.label, 0.)
        self.assertIsNone(out["min_clearance_m"])
        self.assertFalse(out["pass"])


class FlipTest(unittest.TestCase):
    def test_flip_to_motion_and_retrace(self):
        s = gates.Streams()
        s.wheel_radius = .1
        s.flips = [(0., False, 0), (5., True, 1), (6., True, 1)]
        s.status = [(4., status("IDLE", (1., 0.), estop=True)),
                    (8., status("RETURN", (1., 0.), (0., 0.), estop=False)),
                    (12., status("RETURN", (.5, 0.), (0., 0.), estop=False)),
                    (15., status("DONE", (.05, 0.), detail="home reached via retrace"))]
        s.wheels = [(6., 0.), (9., .1), (10., 1.)]   # 0.1 rad/s * 0.1 m is below 0.02 m/s
        out = gates.flip_metrics(s, 0.)
        event = out["key_event"]
        self.assertEqual(event["flip_to_wheel_motion_s"], 5.)
        self.assertEqual(event["goal_to_wheel_motion_s"], 2.)
        self.assertAlmostEqual(event["retrace_progress"], .95)
        self.assertTrue(event["home_reached"])
        self.assertTrue(out["pass"])

    def test_no_motion_after_flip_fails(self):
        s = gates.Streams()
        s.flips = [(0., False, 0), (5., True, 1)]
        s.status = [(8., status("RETURN", (1., 0.), (0., 0.), estop=False))]
        out = gates.flip_metrics(s, 0.)
        self.assertIsNone(out["key_event"]["goal_to_wheel_motion_s"])
        self.assertFalse(out["pass"])


class PartialBagTest(unittest.TestCase):
    def test_truncated_bag_keeps_readable_prefix(self):
        try:
            from mcap_ros2.writer import Writer
        except ImportError:
            self.skipTest("mcap-ros2-support not installed")
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder) / "20261212-000000_E2_cap70_over_shoe"
            (run / "bag").mkdir(parents=True)
            path = run / "bag" / "bag_0.mcap"
            with path.open("wb") as stream:
                writer = Writer(stream, chunk_size=256)
                schema = writer.register_msgdef("std_msgs/msg/String", "string data")
                for i in range(200):
                    data = json.dumps(status("GOTO", (i * .01, 0.), (2., 0.)))
                    writer.write_message(gates.MISSION, schema, {"data": data},
                                         log_time=i * 10**8, publish_time=i * 10**8)
                writer.finish()
            blob = path.read_bytes()
            path.write_bytes(blob[:len(blob) // 2])
            streams, files = gates.read_streams(run)
            self.assertFalse(files[0]["complete"])
            self.assertGreater(len(streams.status), 10)
            self.assertLess(len(streams.status), 200)


class GateTest(unittest.TestCase):
    def result(self, name, stop=True, **arrival):
        base = {"goal_reached": False, "dither_pass": False, "home_reached": False, "explore_then_home": False}
        return {"run": name, "stop": {"pass": stop}, "arrival": {**base, "goals": [], **arrival},
                "flip": {"pass": False, "key_event": None}}

    def test_gate_needs_event_and_stop_bar(self):
        shoe = self.result("shoe")
        shoe["shoe"] = {"pass": True, "hit": False, "min_clearance_m": .1}
        rows = gates.gates([
            shoe,
            self.result("arrive", goal_reached=True, dither_pass=True),
            self.result("home_slow", stop=False, home_reached=True),
        ])
        verdict = {g["gate"]: g["result"] for g in rows}
        self.assertEqual(verdict, {0: "PASS", 1: "PASS", 2: "FAIL", 3: "FAIL", 4: "FAIL"})
        self.assertIn("stop bar failed", rows[2]["reason"])

    def test_no_shoe_case_fails_gate_zero(self):
        self.assertEqual(gates.gates([self.result("x")])[0]["result"], "FAIL")

    def test_case_patterns(self):
        self.assertEqual(gates.case_for("20261212-032724_E2_cap70_over_shoe")["case"], "shoe_over")
        self.assertEqual(gates.case_for("20261212-025550_G_flip_retrace_blocked")["kind"], "flip")
        self.assertIsNone(gates.case_for("20261210-151147_boot"))


if __name__ == "__main__":
    unittest.main()
