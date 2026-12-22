"""Offline run reporting and stop attribution tests."""

from collections import defaultdict
import importlib.util
import json
import math
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace as NS
import unittest

if __package__:
    from . import run_report as report
else:
    import run_report as report


class RunReportTest(unittest.TestCase):
    def test_outbound_failure_and_return_success_remain_separate_across_status_gaps(self):
        mission, windows = report.mission_summary([
            (0., {"state": "IDLE"}),
            (1., {"state": "GOTO", "goal": [1.5, 0.], "reached": 0}),
            (4., {"state": "GOTO", "goal": [1.5, 0.], "reached": 0, "failed": 1}),
            (5., {"state": "FAILED", "pose": [.1, 0.], "failed": 2}),
            (6., {"state": "RETURN", "goal": [0., 0.], "elapsed_s": 5.}),
            (7., {"state": "DONE", "pose": [.02, 0.], "reached": 1}),
        ], 0., 8.)
        outbound, returning = mission["goals"]
        self.assertEqual(outbound["status_gaps"], 1)
        self.assertIs(outbound["success"], False)
        self.assertAlmostEqual(outbound["final_error_m"], 1.4)
        self.assertIsNone(outbound["time_to_goal_s"])
        self.assertIs(returning["success"], True)
        self.assertEqual(returning["time_to_goal_s"], 1.)
        self.assertEqual(returning["final_error_m"], .02)
        self.assertEqual(windows.intervals, [(1., 2.5), (4., 5.), (6., 7.)])

    def test_waypoint_counter_and_end_of_recording(self):
        mission, _ = report.mission_summary([
            (1., {"state": "PATROL", "goal": [1., 2.], "index": 0, "reached": 4}),
            (2., {"state": "PATROL", "goal": [2., 2.], "index": 1, "reached": 5, "pose": [1., 2.]}),
            (3., {"state": "PATROL", "goal": None, "index": 1, "reached": 5, "pose": [1.5, 2.]}),
        ], 0., 4.)
        first, second = mission["goals"]
        self.assertEqual(first["outcome"], "reached")
        self.assertEqual(first["final_error_m"], 0.)
        self.assertEqual(second["outcome"], "recording_ended")
        self.assertIsNone(second["success"])

    def test_motion_excludes_long_gaps_and_does_not_classify_spins_as_stopped(self):
        zero = (0., 0., 0.)
        rows = [(0., zero), (.25, (0., .2, 0.)), (.5, (0., 0., 1.)),
                (.75, zero), (4., zero), (4.25, zero)]
        motion = report.motion_summary(rows, report.Windows([(.125, .625)]))
        self.assertEqual(motion["observed_s"], .5)
        self.assertEqual(motion["stop_time_fraction"], .25)
        self.assertEqual(motion["turn_in_place_fraction"], .25)
        self.assertAlmostEqual(motion["mean_speed_mps"], .1)
        self.assertAlmostEqual(motion["distance_m"], .05)
        self.assertAlmostEqual(motion["heading_change_deg_per_m"], math.degrees(.125) / .05)
        self.assertEqual(report.motion_summary(rows)["observed_s"], 1.)

    def test_explicit_zero_and_command_silence_have_different_denominators(self):
        windows = report.Windows([(.125, .4), (1., 2.)])
        zero = (0., 0., 0.)
        values = report.command_summary([(0., zero), (.25, zero), (.5, zero), (1.5, (0., 0., .2))], windows)
        self.assertEqual(values["active_zero_messages"], 1)
        self.assertEqual(values["active_messages"], 2)
        self.assertAlmostEqual(values["active_observed_s"], .275)
        self.assertAlmostEqual(values["longest_observed_zero_s"], .275)
        self.assertIsNone(report.command_summary([], windows)["active_zero_messages"])

    def test_sensor_ages_are_signed_and_tf_filters_the_frame_pair(self):
        stamp = struct.pack(">iI", 2, 200_000_000)
        self.assertEqual(report.cdr_header_stamp(b"\0\0\0\0" + stamp), 2_200_000_000)
        stamp = struct.pack("<iI", 2, 200_000_000)
        self.assertEqual(report.cdr_header_stamp(b"\0\1\0\0" + stamp), 2_200_000_000)
        evidence = report.Evidence()
        for t in (2, 3):
            evidence.observe(report.TF, t * 10**9, NS(transforms=[
                NS(header=NS(frame_id="odom", stamp=NS(sec=t, nanosec=0)), child_frame_id="base_link"),
                NS(header=NS(frame_id="map", stamp=NS(sec=t, nanosec=100_000_000)), child_frame_id="odom"),
            ]))
        tf = report.sensor_summary(evidence.sensors["map_to_odom"], 2.)
        self.assertEqual(tf["messages"], 2)
        self.assertEqual(tf["rate_hz"], 1.)
        self.assertEqual(tf["header_age_ms"]["p95"], -100.)

    def test_parked_face_battery_and_cpu_require_valid_samples(self):
        evidence = report.Evidence()
        for i in range(11):
            ns = 10**9 + i * 200_000_000
            evidence.bounds(ns)
            evidence.observe(report.ESTIMATOR, ns, NS(data=json.dumps(
                {"still": True, "pose_valid": True, "inverted": True,
                 "rpy_deg": [179. if i % 2 else -179., -1., 2.]})))
        for t, age, cell in [(1, 520, 4.2), (2, 5, 4.), (3, 2, 3.9)]:
            evidence.observe(report.BATTERY, t * 10**9, NS(data=json.dumps(
                {"status": "ok", "age_ms": age, "battery": {"cell_v": cell}})))
        evidence.observe(report.PLATFORM, 2 * 10**9,
                         NS(data='{"cpu_pct_by_core":{"cpu0":60,"cpu1":80,"cpu2":null}}'))
        result = evidence.report()
        self.assertEqual(result["battery"]["start_cell_v"], 4.)
        self.assertEqual(result["battery"]["end_cell_v"], 3.9)
        self.assertEqual(result["cpu"]["mean_pct"], 70.)
        self.assertEqual(result["parked_attitude"]["inverted"][0]["rpy_deg"]["roll"]["median"], -179.)

    @unittest.skipUnless(importlib.util.find_spec("mcap_ros2") and importlib.util.find_spec("zstandard"),
                         "requires the report's MCAP dependencies")
    def test_cli_recovers_a_truncated_segment_and_reports_missing_inputs(self):
        from mcap_ros2.writer import Writer

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            bag = root / "captures" / "run_a" / "bag"
            bag.mkdir(parents=True)
            capture = bag.parent
            (capture / "run.json").write_text('{"run_id":"original","close_status":"open"}', encoding="utf-8")
            clips = capture / "clips"
            clips.mkdir()
            (clips / "unused.mcap").write_bytes(b"broken event clip")
            missing = root / "captures" / "run_b"
            missing.mkdir()
            (missing / "run.json").write_text("invalid JSON", encoding="utf-8")
            for segment, t, mission in [
                (0, 1, {"state": "GOTO", "goal": [.4, 0.]}),
                (1, 2, {"state": "DONE", "pose": [.39, 0.]}),
            ]:
                path = bag / f"bag_{segment}.mcap"
                with path.open("wb") as file, Writer(file) as writer:
                    schema = writer.register_msgdef("std_msgs/msg/String", "string data")
                    writer.write_message(report.MISSION, schema, {"data": json.dumps(mission)}, log_time=t * 10**9)
                if segment == 1:
                    path.write_bytes(path.read_bytes()[:-16])
            out = root / "output"
            report.main([str(capture.parent), "--output", str(out)])
            result = json.loads((out / "run_a.json").read_text(encoding="utf-8"))
            self.assertEqual(result["duration_s"], 1.)
            self.assertEqual(result["manifest_run_id"], "original")
            self.assertEqual([f["complete"] for f in result["bags"]], [True, False])
            self.assertIs(result["missions"]["goals"][0]["success"], True)
            self.assertIsNone(result["active_goal_motion"]["stop_time_fraction"])
            absent = json.loads((out / "run_b.json").read_text(encoding="utf-8"))
            self.assertIsNone(absent["duration_s"])
            self.assertEqual(len(absent["warnings"]), 2)
            self.assertIn("| run_a | partial |", (out / "summary.md").read_text(encoding="utf-8"))


class StopCausesTest(unittest.TestCase):
    c = report.stop_causes
    cmd = c.COMMAND
    moving = (.1, 0., 0.)
    window = (0., 3., 0., {"state": "GOTO", "goal": [1., 0.]}, False, -math.inf)

    def test_stale_rejection_is_not_a_stale_stop(self):
        events = defaultdict(list)
        for name, source in (("Scan", "scan"), ("PointCloud", "depth")):
            self.c.log_event(events, 0., "collision_monitor", f"[{source}]: Creating {name}")
        self.c.log_event(events, .2, "collision_monitor",
                         "[depth]: Latest source and current collision monitor node timestamps differ "
                         "on 1.2 seconds. Ignoring the source.")
        rows = {self.cmd.SELECT: [(.19, self.moving)], self.cmd.FINAL: [(.21, self.cmd.ZERO)]}
        a = self.c.Attribution(rows, events)
        self.assertEqual(a.cause(.24, self.window, False), "collision_stop_scan")
        self.assertEqual(a.cause(.5, self.window, False), "unknown")
        self.c.log_event(events, .209, "collision_monitor", "Robot to stop due to invalid source")
        self.assertEqual(self.c.Attribution(rows, events).cause(.24, self.window, False), "collision_stale_depth")
        rows[self.cmd.FINAL] = [(.21, self.moving)]
        self.assertEqual(self.c.Attribution(rows, events).cause(.24, self.window, False), "unknown")

    def test_only_compatible_monitor_slowdown_is_attributed(self):
        rows = {self.cmd.SELECT: [(.1, (.1, .05, .2))], self.cmd.FINAL: [(.12, (.01, .005, .02))]}
        self.assertEqual(self.c.Attribution(rows, {}).cause(.14, self.window, False), "collision_slow_unknown")
        rows[self.cmd.FINAL] = [(.12, (.01, .005, -.02))]
        self.assertEqual(self.c.Attribution(rows, {}).cause(.14, self.window, False), "unknown")
        rows[self.cmd.SELECT] = [(.15, self.moving)]  # after the output
        rows[self.cmd.FINAL] = [(.12, self.cmd.ZERO)]
        self.assertEqual(self.c.Attribution(rows, {}).cause(.16, self.window, False), "unknown")

    def test_controller_and_planner_diagnostics_expire_or_reset(self):
        events = defaultdict(list)
        for t, node, message in [
            (.1, "controller_server", "Failed to make progress"),
            (.5, "controller_server", "Passing new path to controller."),
            (.7, "planner_server", "GridBased: failed to create plan, no valid path found."),
        ]:
            self.c.log_event(events, t, node, message)
        rows = {self.cmd.RAW: [(.11, self.cmd.ZERO), (.51, self.cmd.ZERO)]}
        a = self.c.Attribution(rows, events)
        self.assertEqual(a.cause(.2, self.window, False), "nav2_progress_checker")
        self.assertEqual(a.cause(.6, self.window, False), "nav2_zero")
        self.assertEqual(a.cause(.72, self.window, False), "planner_no_path")
        self.assertEqual(a.cause(1.8, self.window, False), "unknown")

    def test_operator_override_recovery_and_steering_evidence(self):
        rows = {self.cmd.FINAL: [(.2, self.moving)],
                self.c.DRIVE: [(.2, {"wheel_radius": .1})], self.c.WHEELS: [(.2, (.3, .01))]}
        a = self.c.Attribution(rows, {"behavior": [(0., True), (2., False)]})
        self.assertEqual(a.cause(.25, self.window, False), "steering_alignment")
        self.assertEqual(a.cause(.25, self.window, True), "recovery")
        self.assertEqual(a.cause(1.5, self.window, False), "recovery")
        rows[self.c.ESTOP] = [(.24, True)]
        self.assertEqual(self.c.Attribution(rows, {}).cause(.25, self.window, False), "operator")

    def test_zero_speed_limit_is_clear_and_cap_does_not_explain_silence(self):
        rows = {self.cmd.RAW: [(.1, (.01, 0., 0.))], self.c.LIMIT: [(0., (False, .01)), (.3, (True, 0.))]}
        a = self.c.Attribution(rows, {})
        self.assertEqual(a.cause(.2, self.window, False), "speed_limit")
        self.assertEqual(a.cause(.31, self.window, False), "unknown")
        self.assertEqual(a.cause(1., self.window, False), "unknown")

    def test_partial_seconds_keep_one_cause_and_exclude_odom_and_heartbeat_gaps(self):
        rows = {
            report.MISSION: [
                (0., {"state": "GOTO", "goal": [1., 0.]}),
                (.75, {"state": "PAUSED", "pause_cause": "operator"}),
                (3., {"state": "IDLE"}),
            ],
            report.ODOM: [(0., self.cmd.ZERO), (.25, self.cmd.ZERO), (.5, self.cmd.ZERO),
                          (.75, (0., 0., 1.)), (1., self.cmd.ZERO), (1.25, self.cmd.ZERO),
                          (2., self.cmd.ZERO), (2.25, self.cmd.ZERO), (2.5, self.cmd.ZERO)],
            self.cmd.RAW: [(0., self.cmd.ZERO), (.25, self.cmd.ZERO), (.5, self.cmd.ZERO)],
        }
        stops = self.c.attribute(rows, {}, report.ODOM, 0., 3., report.goal_xy)
        self.assertEqual(stops["observed_s"], 1.5)
        self.assertEqual(stops["target_s"], 2.25)
        self.assertEqual(stops["rotating_low_speed_s"], .25)
        self.assertEqual([s["primary"] for s in stops["seconds"]], ["nav2_zero", "operator", "operator"])
        self.assertEqual(stops["causes"]["nav2_zero"]["seconds"], 1.)
        self.assertAlmostEqual(sum(stats["pct"] for stats in stops["causes"].values()), 100.)

    def test_reissue_detail_sticks_but_attribution_does_not(self):
        detail = "navigation recovered: reissued the interrupted goal"
        rows = [(.1, {"state": "GOTO", "goal": [1., 0.], "detail": detail}),
                (1.4, {"state": "GOTO", "goal": [1., 0.], "detail": detail})]
        first, later = self.c.mission_windows(rows, report.goal_xy, 2.)
        a = self.c.Attribution({}, {})
        self.assertEqual(a.cause(.2, first, False), "mission_reissue")
        self.assertEqual(a.cause(1.5, later, False), "unknown")

    def test_sim_uses_truth_and_discovery_skips_clips(self):
        evidence = report.Evidence()
        evidence.bounds(0)
        evidence.bounds(500_000_000)
        evidence.rows[report.MISSION] = [(0., self.window[3])]
        evidence.rows[report.ODOM] = [(0., self.moving), (.5, self.moving)]
        evidence.rows[self.c.TRUTH] = [(0., self.cmd.ZERO), (.5, self.cmd.ZERO)]
        self.assertEqual(evidence.report()["stop_causes"]["low_speed_s"], .5)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = root / "case" / "bags" / "run"
            (run / "bag").mkdir(parents=True)
            (run / "clips" / "run").mkdir(parents=True)
            (run / "clips" / "run" / "unused.mcap").touch()
            self.assertEqual(list(report.find_runs(root)), [run])


if __name__ == "__main__":
    unittest.main()
