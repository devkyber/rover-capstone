"""Regression checks for scorecard denominators, evidence gaps and event accounting."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest

if __package__:
    from . import score_run as s
else:
    import score_run as s


def card():
    return {"observation": {}, "metrics": dict.fromkeys(s.METRICS), "sources": {}, "warnings": []}


def capture(evidence, topic, t, obj):
    evidence.observe(topic, round(t * 1e9), obj)


def status(**kwargs):
    return NS(data=json.dumps(kwargs))


class ScoreTest(unittest.TestCase):
    def test_phantom_score_uses_capture_pose_people_and_the_selector_footprint(self):
        import numpy as np
        if __package__:
            from . import score_phantoms as p
        else:
            import score_phantoms as p

        stamp = 1_500_000_000
        def cloud(xy, frame="base_link"):
            xyz = np.asarray(xy, dtype="<f4").reshape(-1, 2)
            return NS(header=NS(stamp=NS(sec=1, nanosec=500_000_000), frame_id=frame),
                      width=len(xyz), height=1, is_bigendian=False, point_step=8, row_step=8*len(xyz),
                      fields=[NS(name=k, offset=i, datatype=7, count=1) for k, i in (("x",0), ("y",4))],
                      data=xyz.tobytes())
        world = status(name="rotated", segments=[[3,1,3,4]], depth_truth={
            "frame":"sim_start", "low_tops":[[2,2,.6,.6,0]],
            "drop_edges":[[2.5,4,3.5,4]], "people":[[[0.,.1,.03],[0.,-.1,.03]]],
            "footprint_half":[.30,.20]})
        # Origin (3,0), forward is world +Y. Cylinder centres and the low
        # object's top are independent reference geometry. (0.31,0.21) is
        # outside the footprint but inside the actual 27 mm selector allowance.
        data = [(p.WORLD,0,world),
                (p.DEPTH_TRUTH,stamp+10,status(stamp_ns=stamp, pose=[3,0,math.pi/2],
                                               world_started_ns=1, people_xy=[[4,1]])),
                (p.COLLISION,stamp+500_000_000,cloud([[1,0],[2,1],[4,.4],[1.1,-1.03],[.31,.21]])),
                (p.OBSTACLES,stamp+500_000_000,cloud([[1,0],[2,1]]))]
        def audit(data):
            return p.audit(Path("."),stamp-100,stamp+100,lambda *args: iter(data),[])
        result = audit(data)
        self.assertFalse(result["gate_passed"])
        self.assertEqual(result[p.COLLISION]["phantom_pct"],20.)
        self.assertEqual(result[p.COLLISION]["near_1m_frames"],1)
        self.assertEqual(result[p.COLLISION]["footprint_max_per_frame"],1)
        self.assertEqual(result[p.COLLISION]["nonempty_truth_matches"],{"exact exposure":1})
        self.assertEqual(result[p.OBSTACLES]["phantom_pct"],0.)
        self.assertIsNone(audit([*data[:2], (p.COLLISION,stamp,cloud([]))])["gate_passed"])
        self.assertIsNone(audit([data[0],data[2]])["gate_passed"])
        good = [(p.COLLISION, stamp, cloud([[1,0]]))]
        self.assertTrue(audit(data[:2]+good)["gate_passed"])
        self.assertIsNone(audit(data[:2]+good+[(p.COLLISION,stamp,cloud([[1,0]],"odom"))])["gate_passed"])
        # A single false point out of 20 is exactly 5%, outside the strict gate.
        self.assertFalse(audit(data[:2]+[(p.COLLISION,stamp,cloud([[1,0]]*19+[[1,1]]))])["gate_passed"])

    def test_phantom_ground_truth_interpolates_yaw_across_pi_and_rejects_gaps(self):
        import numpy as np
        if __package__:
            from . import score_phantoms as p
        else:
            import score_phantoms as p
        t = [100,200]
        poses = [np.array([0.,0.,math.radians(179)]),np.array([.1,0.,math.radians(-179)])]
        np.testing.assert_allclose(p.interpolate(150,t,poses,100,angular=True),[.05,0.,math.pi])
        self.assertIsNone(p.interpolate(150,t,poses,99,angular=True))
        self.assertIsNone(p.interpolate(99,t,poses,100,angular=True))
    def test_command_pairs_exclude_stale_mixed_and_recovery_outputs(self):
        chain = s.score_commands
        e = s.BagEvidence()
        def twist(topic, t, x=0., turn=0.):
            capture(e, topic, t, NS(linear=NS(x=x,y=0.), angular=NS(z=turn)))
        for t in (1.,1.05,1.1,1.15,1.2,2.):
            twist(chain.SMOOTH,t,.2)
        for t in (1.002,1.004,1.052,1.102,1.152):
            twist(chain.SELECT,t)
        twist(chain.SELECT,1.11,turn=.2)  # one output reverses the zero verdict
        twist(chain.RECOVERY,1.154)
        twist(chain.SELECT,2.101)         # stale; also no output near 1.2
        capture(e,chain.ESCAPE_EVENT,1.003,NS(data="autonomy held: scan unavailable"))
        capture(e,chain.ESCAPE_EVENT,1.053,NS(data="autonomy held: secret-data"))
        capture(e,s.MISSION,.9,status(state="GOTO"))
        c = card()
        e.score(c)
        trace = c["observation"]["command_chain"]
        sel = trace["stages"]["selector"]
        self.assertEqual((sel["comparable_moving"],sel["moving_to_zero"],sel["zero_sequences"]), (2,2,1))
        self.assertEqual((sel["no_fresh_output"],sel["mixed_output_windows"],sel["possible_recovery_overrides"]), (2,1,1))
        self.assertEqual(sel["by_mission"]["GOTO"]["moving_to_zero"],2)
        self.assertEqual(sel["zero_context"],{"autonomy_held_scan_unavailable":1,"unattributed":1})
        self.assertNotIn("secret-data",json.dumps(trace))
        self.assertIsNone(trace["stages"]["collision_monitor"]["moving_to_zero"])

    def test_one_diagnostic_cannot_explain_two_zeros_or_transfer_between_stages(self):
        chain = s.score_commands
        events = [(1.011, "rpp_collision_ahead")]
        self.assertEqual(chain.match_context(events, [1.,1.02]), {"rpp_collision_ahead":1,"unattributed":1})
        e = chain.CommandEvidence()
        e.twists[chain.RAW] = [(1.,chain.ZERO)]
        e.twists[chain.SMOOTH] = [(1.001,chain.ZERO)]
        e.twists[chain.SELECT] = [(1.03,(.1,0.,0.))]
        e.twists[chain.FINAL] = [(1.04,chain.ZERO)]
        e.log(1.01,"controller_server","RegulatedPurePursuitController detected collision ahead!","rosout")
        e.log(1.04,"collision_monitor","Robot to slowdown for 60.000000 percents due to PolygonSlow polygon","rosout")
        result = e.score([],[])
        self.assertEqual(result["nav_source_zero_context"],{"rpp_collision_ahead":1})
        self.assertEqual(result["stages"]["nav_to_smoothed_span"]["moving_to_zero"],0)
        self.assertIsNone(result["stages"]["steering_projection"]["moving_to_zero"])
        self.assertEqual(result["stages"]["collision_monitor"]["zero_context"],{"unattributed":1})
        self.assertIsNone(result["drive_writes"]["nav_moving_to_zero"])

    def test_duplicate_request_stamp_cannot_claim_an_output_and_window_excludes_a_previous_write(self):
        chain = s.score_commands
        out = chain.paired([(1.,(.1,0.,0.)),(1.,chain.ZERO)],[(1.003,chain.ZERO)],[],set(),lambda t:"GOTO")
        self.assertEqual(out["duplicate_input_times"],2)
        self.assertIsNone(out["moving_to_zero"])
        write = {"stamp_ns":999_000_000,"request_moving":True,"moving":False,"source":"nav"}
        self.assertIsNone(chain.drive_writes([(1.01,{"wheel_write":write})],10**9)["nav_moving_to_zero"])

    def test_rotating_command_is_motion_and_legacy_branches_are_explicit(self):
        chain = s.score_commands
        e = chain.CommandEvidence()
        e.twists[chain.BEHAVIOR] = [(1.,(-.1,0.,0.))]
        e.twists[chain.RAW] = [(1.01,chain.ZERO),(1.05,(.1,0.,0.))]
        e.twists[chain.AXIS] = [(1.06,(0.,0.,.4))]
        e.twists[chain.SMOOTH] = [(1.07,(0.,0.,.2))]
        result = e.score([],[])["stages"]
        self.assertEqual(result["steering_projection"]["moving_to_zero"],0)
        self.assertEqual(result["smoother"]["comparable_moving"],1)
        self.assertIsNone(result["behavior_to_shared_nav"]["moving_to_zero"])

    def test_wheel_write_status_dedup_and_time_uncertainty(self):
        write = {"stamp_ns":10**9,"source":"nav","request_moving":True,"moving":False,"steering_blocked":True}
        rows = [(1.02,{"wheel_write":write}), (1.2,{"wheel_write":write}),
                (1.8,{"wheel_write":dict(write,stamp_ns=1_300_000_000)}),
                (2.,{"wheel_write":dict(write,stamp_ns=2_100_000_000)}), (2.2,{"estop":True})]
        result = s.score_commands.drive_writes(rows)
        self.assertEqual((result["sampled_successful_writes"],result["nav_moving_to_zero"]), (1,1))
        self.assertEqual(result["zero_context"],{"steering_blocked":1})
        self.assertEqual(result["status_flags_per_report"],{"estop":1})

    def test_time_weighted_disjoint_motion_without_telemetry_gap(self):
        data = s.BagEvidence()
        data.motion[s.ODOM] = [(0, 1, 0, 0, 0), (.2, 0, .2, 0, 0), (.3, 0, 0, 0, 0),
                               (.4, 0, 0, 0, 0), (10, 0, 0, 0, 0)]
        out = card()
        data.score(out)
        self.assertEqual(out["metrics"]["average_speed_mps"], .5)
        self.assertEqual(out["metrics"]["turning_in_place_pct"], 25)
        self.assertEqual(out["metrics"]["stopped_pct"], 25)
        self.assertEqual(out["observation"]["motion_gap_seconds"], 9.6)
        self.assertIsNone(out["metrics"]["contacts"])

    def test_shock_and_operator_events(self):
        data = s.BagEvidence()
        for t in (0, .5, 1, 1.5, 2):
            capture(data, s.MISSION, t, status(state="EXPLORE"))
            capture(data, s.DRIVE, t, status(source="nav", estop=False))
        capture(data, s.MISSION, 2.5, status(state="PAUSED", detail="operator E-STOP"))
        for t in (2.51, 2.52):
            capture(data, s.ESTOP, t, NS(data=True))
        for t in (.1, .2, 1.7, 2.6):
            capture(data, s.TELEOP, t, NS(linear=NS(x=.1, y=0), angular=NS(z=0)))
        capture(data, s.COMMAND, 0., status(action="explore"))
        for t, g, cov in [(0, 9.8, 0), (.1, 25, 0), (.2, 22, 0), (1, 25, 0), (2, 30, -1)]:
            capture(data, s.IMU, t, NS(linear_acceleration=NS(x=0, y=0, z=-g),
                                       linear_acceleration_covariance=[cov]))
        out = card()
        data.score(out)
        self.assertEqual(out["observation"]["intervention_events"], {"teleop": 2, "estop": 1})
        self.assertEqual(out["metrics"]["interventions"], 3)
        self.assertEqual(out["metrics"]["imu_shock_events"], 2)

    def test_contact_baseline_reset_and_missing_reference(self):
        data = s.BagEvidence()
        for t, n in [(0, 8), (.5, 10)]:
            capture(data, s.SIM, t, status(world="a", contacts=n, world_started_ns=1))
        out = card()
        data.score(out)
        self.assertEqual(out["metrics"]["contacts"], 2)
        self.assertIsNone(out["metrics"]["coverage_pct"])
        capture(data, s.SIM, 1, status(world="a", contacts=0, world_started_ns=2))
        out = card()
        data.score(out)
        self.assertIsNone(out["metrics"]["contacts"])
        self.assertTrue(out["warnings"])

    def test_no_completion_claim_on_estimated_home(self):
        data = s.BagEvidence()
        capture(data, s.MISSION, 0, status(state="RETURN", pose=[4, 3], home=[0, 0], free_m2=15))
        out = card()
        data.score(out)
        self.assertIsNone(out["metrics"]["home_error_m"])
        self.assertEqual(out["metrics"]["final_distance_from_home_m"], 5)
        self.assertIn("estimated", out["sources"]["final_distance_from_home_m"])
        self.assertEqual(out["observation"]["return_outcome"], "in_progress")
        self.assertEqual(out["observation"]["last_mission_state"], "RETURN")
        self.assertIsNone(out["metrics"]["interventions"])
        self.assertIsNone(out["metrics"]["coverage_pct"])

    def test_measure_at_final_return_transition_then_ignore_superseded_mission(self):
        data = s.BagEvidence()
        for t, state, x in [(0, "RETURN", 1), (.5, "DONE", .08), (1, "DONE", 2)]:
            capture(data, s.MISSION, t, status(state=state, pose=[x, 0], home=[0, 0]))
        out = card()
        data.score(out)
        self.assertEqual(out["observation"]["return_outcome"], "reached")
        self.assertEqual(out["metrics"]["home_error_m"], .08)
        self.assertEqual(out["metrics"]["final_distance_from_home_m"], 2)
        capture(data, s.MISSION, 1.5, status(state="GOTO", pose=[3, 0], home=[0, 0]))
        out = card()
        data.score(out)
        self.assertIsNone(out["metrics"]["home_error_m"])

    def test_json_timeout_and_later_mission_supersede_home_measurement(self):
        report = {"scenario": "goreturn", "checks": {"home_reached": False, "home_error_m": 4},
                  "metrics": {"final_distance_from_home_m": 4}, "mission_events": ["10:00:13 returning home: operator request"]}
        out = card()
        s.apply_report(out, report)
        self.assertIsNone(out["metrics"]["home_error_m"])
        self.assertEqual(out["metrics"]["final_distance_from_home_m"], 4)
        report["mission_events"].append("10:00:25 could not reach home after 3 tries")
        s.apply_report(out, report)
        self.assertEqual(out["observation"]["return_outcome"], "failed")
        self.assertEqual(out["metrics"]["home_error_m"], 4)
        report["last_mission_state"] = "PATROL"
        s.apply_report(out, report)
        self.assertIsNone(out["metrics"]["home_error_m"])

    def test_confirmed_mission_interruptions_and_retransmissions(self):
        data = s.BagEvidence()
        for t, state in [(0, "IDLE"), (.5, "EXPLORE"), (1, "RETURN"), (1.5, "DONE"),
                         (2, "RETURN"), (2.5, "PAUSED"), (3, "RETURN"), (3.5, "IDLE")]:
            capture(data, s.MISSION, t, status(state=state))
            capture(data, s.DRIVE, t, status(source="nav", estop=False))
        for t, action in [(.1, "explore"), (.7, "home"), (.8, "home"), (1.7, "home"), (2.2, "pause"),
                          (2.7, "resume"), (3.1, "cancel"), (3.2, "cancel")]:
            capture(data, s.COMMAND, t, status(action=action))
        out = card()
        data.score(out)
        self.assertEqual([e["request"] for e in out["observation"]["mission_interruptions"]], ["home","pause","cancel"])
        self.assertEqual(out["metrics"]["mission_interruptions"], 3)
        self.assertEqual(out["metrics"]["drive_interventions"], 0)
        self.assertEqual(out["metrics"]["interventions"], 3)
        capture(data, s.MISSION, 4, status(state="GOTO", waypoints=[[1, 2]], loop=False))
        capture(data, s.COMMAND, 4.1, status(action="goto", x=1, y=2))
        capture(data, s.COMMAND, 4.2, status(action="goto", x=3, y=4))
        capture(data, s.MISSION, 4.5, status(state="GOTO", waypoints=[[3, 4]], loop=False))
        out = card()
        data.score(out)
        self.assertEqual(out["metrics"]["mission_interruptions"], 4)
        self.assertEqual(out["observation"]["mission_interruptions"][-1]["log_time_s"], 4.2)

    def test_world_report_and_process_restart(self):
        with tempfile.TemporaryDirectory() as d:
            report = Path(d) / "test.json"
            report.write_text(json.dumps(dict(scenario="goreturn", world="lab",
                                  metrics={"contacts": 0, "coverage": .925, "mapped_free_m2": 112},
                                  checks={"no_contact": None}, evidence_gaps=["contact observation gap"])))
            log = report.with_suffix(".launch.log")
            log.write_text("[INFO] [node-1]: process started with pid [4]\n"
                           "[INFO] [node-1]: process started with pid [4]\n"
                           "[INFO] [node-2]: process started with pid [5]\n"
                           "[INFO] [node-1]: process started with pid [6]\n")
            out = s.score(report)
            self.assertEqual(out["metrics"]["coverage_pct"], 92.5)
            self.assertIsNone(out["metrics"]["contacts"])
            self.assertIsNone(out["metrics"]["stopped_pct"])
            self.assertEqual(out["metrics"]["node_restarts"], 1)
            report.write_text(json.dumps({"scenario": "safety", "metrics": {"final_distance_from_home_m": 5.1}}))
            out = s.score(report)
            self.assertIsNone(out["metrics"]["home_error_m"])
            self.assertEqual(out["metrics"]["final_distance_from_home_m"], 5.1)

    def test_scenario_never_became_ready(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "trial.json"
            p.write_text(json.dumps({"scenario": "goreturn", "measurement_start_ns": None,
                                     "measurement_end_ns": 8000, "evaluation": "inconclusive",
                                     "metrics": {"contacts": 0, "coverage": 1}}))
            out = s.score(p)
            self.assertIsNone(out["metrics"]["contacts"])
            self.assertIsNone(out["metrics"]["coverage_pct"])

    def test_survey_registered_to_rotated_map(self):
        data = s.BagEvidence()
        # Map origin at (1, 0) at 90 degrees. Two reachable reference centres
        # land in the map (free, occupied) and the third is just outside it.
        origin = NS(position=NS(x=1, y=0),
                    orientation=NS(x=0, y=0, z=math.sin(math.pi/4), w=math.cos(math.pi/4)))
        capture(data, "/map", 0, NS(header=NS(frame_id="map"),
                                   info=NS(origin=origin, resolution=1, width=2, height=1), data=[0, 100]))
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "reference.json"
            ref = {"frame_id": "map", "reachable_xy_m": [[.5, .5], [.5, 1.5], [.5, -.01]]}
            p.write_text(json.dumps(ref))
            out = card()
            s.coverage_reference(out, data, p)
            self.assertAlmostEqual(out["metrics"]["coverage_pct"], 100/3, places=4)
            ref["frame_id"] = "odom"
            p.write_text(json.dumps(ref))
            with self.assertRaisesRegex(ValueError, "frame differs"):
                s.coverage_reference(out, data, p)

    @unittest.skipUnless(importlib.util.find_spec("mcap_ros2"), "optional Python MCAP reader not installed")
    def test_split_mcap_window_and_exclude_event_clips(self):
        from mcap_ros2.writer import Writer
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            bag = root / "bag"
            bag.mkdir()
            for i, (t, n) in enumerate([(2, 0), (3, 4)]):
                with Writer(str(bag / f"bag_{i}.mcap")) as writer:
                    schema = writer.register_msgdef("std_msgs/msg/String", "string data")
                    writer.write_message(s.SIM, schema, {"data": json.dumps({"world": "lab", "contacts": n})},
                                         log_time=t*10**9, publish_time=t*10**9)
            clips = root / "clips"
            clips.mkdir()
            (clips / "unrelated.mcap").write_bytes(b"this must never be read")
            out = s.score(root)
            self.assertEqual(out["metrics"]["contacts"], 4)
            self.assertEqual(out["observation"]["messages"][s.SIM], 2)
            trial = root / "report.json"
            trial.write_text(json.dumps({"scenario": "goreturn", "world": "lab", "metrics": {},
                                         "measurement_start_ns": 3*10**9, "measurement_end_ns": 4*10**9}))
            out = s.score(trial, root)
            self.assertIsNone(out["metrics"]["contacts"])
            self.assertEqual(out["observation"]["messages"][s.SIM], 1)


if __name__ == "__main__":
    unittest.main()
