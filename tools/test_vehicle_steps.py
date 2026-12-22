import importlib.util
import io
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from tools import vehicle_steps as steps


class FakeRover:
    def __init__(self):
        self.time = 0.
        self.drive = {"estop": False, "ready": True, "inverted": False}
        self.mission = {"state": "DONE", "detail": "goal reached"}  # an old terminal report
        self.battery = 3.8
        self.depth = {"ok": True, "depth_backend": "cupy"}
        self.node = NS(get_node_names_and_namespaces=lambda: [("drive", "/"), ("mission", "/")])
        self.measure = None
        self.path_recording = True
        self.position = (0., 0., math.pi / 2)
        self.seen = {}
        self.latest = {}
        self.odom_motion = (0., 0.)
        self.pending = []
        self.events = []
        self.fail_action = None
        self.freeze_action = None
        self.retrace = True

    def spin(self):
        self.time += .1
        self.seen = dict.fromkeys(("drive", "mission", "battery", "depth"), self.time)
        if self.pending and self.time >= self.pending[0][0]:
            _, callback = self.pending.pop(0)
            callback()
        for topic in steps.SENSORS:
            self.latest[topic] = self.time
            if self.measure is not None:
                self.measure.sensor(topic, self.time, self.time + .015)
        if self.measure is not None and self.path_recording:
            self.measure.odom(self.time, *self.position[:2], 0., 0.)

    def now_s(self):
        return self.time

    def fresh(self, key, since=-math.inf):
        return self.seen.get(key, -math.inf) > since

    def good_sensors(self):
        return True

    def pose(self):
        return self.position

    def send(self, msg):
        action = msg["action"]
        self.events.append(msg)
        if self.fail_action == action:
            raise RuntimeError("injected publish failure")
        if self.freeze_action == action:
            return
        if action == "explore":
            self.pending.append((self.time + .2, lambda: self.mission.update(state="EXPLORE", detail="exploring")))
        else:
            def finished():
                if action == "goto":
                    self.position = msg["x"], msg["y"], self.position[2]
                    text = "goal reached"
                else:
                    self.position = 0., 0.04, self.position[2]
                    text = "home reached via retrace" if self.drive["inverted"] and self.retrace else "home reached"
                self.mission.update(state="DONE", detail=text)

            state = "GOTO" if action == "goto" else "RETURN"
            self.pending.extend([
                (self.time + .2, lambda: self.mission.update(state=state, detail="running")),
                (self.time + .4, finished),
            ])


class FakeStop:
    def __init__(self, rover):
        self.rover = rover
        self.missed_cancels = 0
        self.fail_cleanup = False

    def send(self, command):
        r = self.rover
        r.events.append(command)
        if self.fail_cleanup and command == b"C" and b"R" in r.events:
            raise OSError("holder gone")
        held = command != b"R"
        r.drive["estop"] = held
        r.mission.update(drive_ready=not held, estop=held, nav_ready=True, home=[0., 0.])
        if command == b"C":
            if self.missed_cancels:
                self.missed_cancels -= 1
            else:
                r.pending.clear()
                r.mission.update(state="IDLE", detail="cancelled by the operator")

    def check(self):
        pass

    def close(self):
        pass


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.rover = FakeRover()
        self.stop = FakeStop(self.rover)

    def execute(self, step, **kwargs):
        args = NS(step=step, x=1.25, seconds=1., leg_seconds=.5, timeout=10)
        args.__dict__.update(kwargs.pop("args", {}))
        return steps.run_step(args, self.rover, self.stop, kwargs.pop("interrupt", lambda: False),
                              clock=lambda: self.rover.time, **kwargs)

    def check_cleanup(self, report):
        self.assertTrue(self.rover.drive["estop"])
        self.assertEqual(self.rover.events[-1], b"C")
        self.assertEqual(self.rover.mission["state"], "IDLE")
        self.assertEqual(report["battery_end_cell_v"], self.rover.battery)
        self.assertTrue(report["estop_and_cancel_confirmed"])

    def test_d_and_e_send_relative_goal_then_home(self):
        for label in ("D", "E"):
            with self.subTest(step=label):
                self.setUp()
                self.rover.drive["inverted"] = True  # the same contract on either face
                report = self.execute(label)
                self.assertTrue(report["success"], report)
                self.assertEqual(self.rover.events[:2], [b"C", b"R"])
                goal, home = self.rover.events[2:4]
                self.assertEqual(goal["action"], "goto")
                self.assertAlmostEqual(goal["x"], 0)
                self.assertAlmostEqual(goal["y"], 1.25)
                self.assertEqual(home, {"action": "home"})
                self.assertAlmostEqual(report["final_error_m"], .04)
                self.assertEqual(report["mission_terminal"]["state"], "DONE")
                self.check_cleanup(report)

    def test_low_parked_voltage_never_releases(self):
        self.rover.battery = 3.549
        report = self.execute("D")
        self.assertFalse(report["success"])
        self.assertIn("parked battery", report["error"])
        self.assertEqual(self.rover.events, [b"C", b"C"])
        self.check_cleanup(report)

    def test_timeout_and_injected_exception_cancel(self):
        for failure in ("timeout", "injected publish failure"):
            with self.subTest(failure=failure):
                self.setUp()
                if failure == "timeout":
                    self.rover.freeze_action = "goto"
                else:
                    self.rover.fail_action = "goto"
                report = self.execute("E", args={"timeout": 2})
                self.assertFalse(report["success"])
                self.assertIn(failure, report["error"])
                self.check_cleanup(report)

    def test_signal_flag_changes_flow_but_cleanup_ignores_it(self):
        report = self.execute("D", interrupt=lambda: b"R" in self.rover.events)
        self.assertFalse(report["success"])
        self.assertEqual(report["error"], "interrupted")
        self.assertFalse(any(isinstance(event, dict) for event in self.rover.events))
        self.check_cleanup(report)

    def test_unconfirmed_cleanup_fails_the_step(self):
        self.stop.fail_cleanup = True
        report = self.execute("D")
        self.assertFalse(report["success"])
        self.assertFalse(report["estop_and_cancel_confirmed"])
        self.assertIn("holder gone", report["cleanup_error"])

    def test_cancel_retries_while_the_mission_subscriber_discovers(self):
        self.stop.missed_cancels = 1
        report = self.execute("D")
        self.assertTrue(report["success"], report)
        self.assertEqual(self.rover.events[:3], [b"C", b"C", b"R"])
        self.check_cleanup(report)

    def test_f_runs_timed_exploration_then_homes(self):
        report = self.execute("F")
        self.assertTrue(report["success"], report)
        self.assertFalse(report["early_return"])
        self.assertEqual(self.rover.events[2:4], [{"action": "explore"}, {"action": "home"}])
        self.assertGreaterEqual(report["time_s"], 1)
        self.check_cleanup(report)

    def test_h_repeats_explore_and_home_until_time_budget(self):
        report = self.execute("H", args={"seconds": 3})
        self.assertTrue(report["success"], report)
        self.assertGreaterEqual(report["loops_completed"], 2)
        commands = [msg["action"] for msg in self.rover.events if isinstance(msg, dict)]
        self.assertEqual(commands, ["explore", "home"] * report["loops_completed"])
        self.check_cleanup(report)

    def test_g_holds_while_handled_and_requires_retrace_evidence(self):
        for retrace in (True, False):
            with self.subTest(retrace=retrace):
                self.setUp()
                self.rover.retrace = retrace

                def confirm():
                    self.assertTrue(self.rover.drive["estop"])
                    self.assertFalse(self.rover.path_recording)
                    self.rover.drive["inverted"] = True
                    return "\n"

                stdin = NS(isatty=lambda: True, readline=confirm)
                with patch.object(steps.select, "select", return_value=([stdin], [], [])):
                    report = self.execute("G", stdin=stdin)
                self.assertEqual(report["success"], retrace, report)
                self.assertEqual(report["retrace_completed"], retrace)
                self.assertEqual(self.rover.events[3:], [b"P", b"R", {"action": "home"}, b"C"])
                self.check_cleanup(report)

    def test_preflight_reports_inactive_service_and_sensor_samples(self):
        with patch.object(steps.subprocess, "run", return_value=NS(returncode=3, stdout="inactive\n", stderr="")):
            self.stop.send(b"C")
            report = self.execute("preflight")
        self.assertFalse(report["success"])
        self.assertEqual(report["service"], "inactive")
        self.assertEqual(report["depth_backend"], "cupy")
        self.assertTrue(report["estop"])
        self.assertAlmostEqual(report["sensors"][steps.ODOM]["rate_hz"], 10)
        self.check_cleanup(report)


class HolderTests(unittest.TestCase):
    def test_one_release_and_eof_reholds_and_cancels(self):
        listener, peer = Mock(), Mock()
        listener.accept.return_value = peer, None
        peer.recv.side_effect = [b"R", b""]
        events = []
        with patch.object(steps.select, "select",
                          side_effect=[([listener], [], []), ([peer], [], []), ([peer], [], [])]):
            steps.serve_stop(listener, events.append, lambda: events.append("cancel"),
                            lambda: events.count("cancel") > 0)
        self.assertEqual(events, [True, False, True, "cancel", True, "cancel"])
        peer.sendall.assert_called_once_with(b"R")
        peer.close.assert_called_once()

    def test_keepalive_extends_release_but_stalled_runner_loses_lease(self):
        listener, peer = Mock(), Mock()
        listener.accept.return_value = peer, None
        peer.recv.side_effect = [b"R", b"K"]
        events = []
        now = 0.

        def ready(*_):
            nonlocal now
            now += 1.
            if now == 1:
                return [listener], [], []
            if now in (2, 4):
                return [peer], [], []
            return [], [], []

        with patch.object(steps.select, "select", side_effect=ready):
            steps.serve_stop(listener, events.append, lambda: events.append(("cancel", now)),
                            lambda: now >= 7, clock=lambda: now)
        self.assertEqual(events, [True, False, True, ("cancel", 7), True, ("cancel", 7)])
        self.assertEqual([call.args[0] for call in peer.sendall.call_args_list], [b"R", b"K"])
        peer.close.assert_called_once()


class MetricTests(unittest.TestCase):
    def test_integrates_samples_without_bridging_odometry_gap_or_manual_handling(self):
        measure = steps.Measurements()
        measure.sensor(steps.ODOM, 1, 1.01)
        measure.sensor(steps.ODOM, 1, 1.08)
        measure.sensor(steps.ODOM, 0, 1.1)
        measure.odom(1, 0, 0, 0, 0)
        measure.odom(1.25, 0, 0, 0.12, 0)
        measure.odom(1.5, 0.03, 0, 0.12, 0)
        measure.odom(1.4, 50, 50, 99, 0)  # out of order
        measure.odom(3, 10, 10, 0, 0.2)  # gap
        measure.odom(3.25, 10, 10, 0, 0.2)
        measure.previous = None  # hand flip
        measure.odom(3.35, 20, 20, 0, 0)
        report = measure.report(4)
        self.assertAlmostEqual(report["path_length_m"], .03)
        self.assertAlmostEqual(report["stop_time_fraction"], 1 / 3)
        self.assertEqual(report["min_speed_mps"], 0)
        self.assertEqual(report["max_speed_mps"], .12)
        self.assertEqual(report["sensors"][steps.ODOM],
                         {"samples": 3, "rate_hz": .75, "age_p50_s": .01, "age_p90_s": .08})
        self.assertIsNone(report["sensors"][steps.DEPTH]["age_p50_s"])

    def test_journal_filter_and_unavailable_data(self):
        run = Mock(return_value=NS(returncode=0, stderr="", stdout=(
            "[controller_server]: Control loop missed its desired rate\n"
            "[planner_server]: Control loop missed its desired rate\n"
            "No valid path found\nTimestamps differ\nscan unavailable\n"
            "Running backup\nbacking up\n"
        )))
        counts, error = steps.journal_counts(100, 105, run)
        self.assertIsNone(error)
        self.assertEqual(counts, dict(controller_missed_rate=1, no_valid_path=1,
                                      timestamps_differ=1, scan_unavailable=1, backup=2))
        self.assertIn("@100.000000", run.call_args.args[0])
        self.assertIn("@105.000000", run.call_args.args[0])
        run.return_value = NS(returncode=1, stdout="", stderr="No journal files were opened")
        self.assertEqual(steps.journal_counts(100, 105, run), (None, "No journal files were opened"))

    def test_costmap_uses_robot_pose_in_grid_frame_and_marks_unknown(self):
        info = NS(resolution=1., width=3, height=3,
                  origin=NS(position=NS(x=10., y=-3.),
                            orientation=NS(w=math.sqrt(.5), z=math.sqrt(.5), x=0., y=0.)))
        grid = NS(info=info, data=[100, 0, 0, -1, 5, 0, 0, 0, 99])
        drawing, spacing = steps.ascii_costmap(grid, (8.5, -1.5, 0.), 1.)
        self.assertEqual(spacing, 1.)
        self.assertEqual(drawing.splitlines(), ["..#", "?R.", "#.."])
        with self.assertRaisesRegex(steps.StepError, "outside"):
            steps.ascii_costmap(grid, (10.01, -1.5, 0.), 1.)

    def test_cli_validates_numbers_and_requires_output(self):
        with patch("sys.stderr", new_callable=io.StringIO):
            with self.assertRaises(SystemExit):
                steps.parse_args(["D", "nan", "--output", "test.json"])
            with self.assertRaises(SystemExit):
                steps.parse_args(["F", "--seconds", "5"])
        args = steps.parse_args(["H", "--output", "test.json"])
        self.assertEqual(args.seconds, 1800)
        self.assertEqual(args.output, Path("test.json"))


@unittest.skipUnless(importlib.util.find_spec("numpy"), "floor check needs NumPy")
class FloorTests(unittest.TestCase):
    def test_floor_fit_with_outliers(self):
        import numpy as np

        rng = np.random.default_rng(42)
        xy = rng.uniform((.5, -.7), (2., .7), (1200, 2))
        z = xy @ np.array([.04, -.02]) - .105 + rng.normal(0., .001, len(xy))
        points = np.column_stack((xy, z))
        points[::4, 2] -= .15
        report = steps.floor_plane(points)
        self.assertGreaterEqual(report["inliers"], 880)
        self.assertLess(report["rms_m"], .002)
        np.testing.assert_allclose(report["z_coefficients"], [.04, -.02, -.105], atol=.001)
        with self.assertRaisesRegex(steps.StepError, "too few"):
            steps.floor_plane(points[:4])

    def test_depth_projection_handles_padding_and_full_rotation(self):
        import numpy as np

        h, w = 7, 7
        data = np.full((h, w + 1), 1000, dtype=">u2")
        header = NS(frame_id="depth")
        image = NS(header=header, width=w, height=h, encoding="16UC1", is_bigendian=True,
                   step=data.strides[0], data=data.tobytes())
        camera = NS(header=header, width=w, height=h, k=[6., 0., 0., 0., 6., 0., 0., 0., 1.])
        transform = NS(rotation=NS(x=1., y=0., z=0., w=0.), translation=NS(x=0., y=0., z=1.))
        points = steps.depth_points(image, camera, transform)
        np.testing.assert_allclose(points, [[0., 0., 0.], [1., 0., 0.], [0., -1., 0.], [1., -1., 0.]])


if __name__ == "__main__":
    unittest.main()
