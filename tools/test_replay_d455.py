"""Regression checks for the offline D455 pose and Humble monitor comparison."""
from contextlib import redirect_stdout
import io
import json
import os
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import replay_d455 as replay
from replay_d455 import command_guard_config, matching_beam_bearings, monitor_scale, recorded_upright_scans, vehicle_pose
from audit_lidar_tyres import front_ranges, stop_bins, tyre_gap
from replay_lidar_odometry import relative_windows


class FieldReplayTest(unittest.TestCase):
    def test_cupy_matches_numpy_on_recorded_151147_frames(self):
        from rover_autonomy.depth_filter import DepthBackend

        if DepthBackend("cupy").name != "cupy":
            self.skipTest("usable CuPy/CUDA is required")
        runs = os.environ.get("ROVER_D455_TEST_RUNS")
        if not runs or not (Path(runs) / "20261210-151147_boot").is_dir():
            self.skipTest("set ROVER_D455_TEST_RUNS to the archived vehicle_runs directory")
        with TemporaryDirectory() as directory:
            report = Path(directory) / "comparison.json"
            argv = ["replay_d455.py", runs, "--run", "20261210-151147_boot", "--depth-backend", "cupy",
                    "--compare-cupy", "--output", str(report)]
            with patch("sys.argv", argv), redirect_stdout(io.StringIO()):
                replay.main()
            clips = json.loads(report.read_text(encoding="utf-8"))["clips"]
        self.assertEqual({c["clip"] for c in clips}, {"151956_escape", "152110_escape"})
        for clip in clips:
            self.assertEqual(clip["cupy_compared_frames"], clip["candidate"]["frames"])
            self.assertGreater(clip["cupy_compared_frames"], 0)
            for window in ("motion_replay", "all_capture_motion"):
                counts = clip[window]["counts"]
                self.assertEqual(counts["translation_patch_or_guard_stops"], 0)
                self.assertEqual(counts["translation_extra_guard_slows"], 0)

    def test_map_pose_composes_tf_and_does_not_backfill_corrections(self):
        obj = SimpleNamespace

        def tf(t, parent, child, x, y, yaw):
            return obj(header=obj(stamp=obj(sec=t, nanosec=0), frame_id=parent),
                       child_frame_id=child,
                       transform=obj(translation=obj(x=x, y=y, z=0.),
                                     rotation=obj(x=0., y=0., z=np.sin(yaw/2), w=np.cos(yaw/2))))

        first = tf(1, "odom", "base_link", 1., 0., 0.)
        second = tf(2, "odom", "base_link", 2., 0., .1)
        correction = tf(3, "map", "odom", 10., 20., np.pi/2)
        records = [obj(ros_msg=obj(transforms=tfs)) for tfs in ([first], [second, correction])]
        with TemporaryDirectory() as directory:
            run = Path(directory)
            (run / "bag").mkdir()
            (run / "bag" / "synthetic.mcap").touch()
            with patch.object(replay, "read_ros2_messages", return_value=records):
                poses = replay.map_poses(run)
        self.assertEqual([ts for ts, _ in poses], [2_000_000_000])
        np.testing.assert_allclose(poses[0][1], [10., 22., np.pi/2 + .1])

    def test_stable_windows_check_intermediate_corrections(self):
        times = np.arange(81) * .025
        corrections = np.zeros((len(times), 3))
        corrections[20, 0] = .05
        corrections[45, 2] = 2*np.pi
        self.assertEqual(list(relative_windows(times, corrections, 1.0)),
                         [(0, 40, False), (40, 80, True)])

    def test_footprint_coverage_uses_selected_trajectory(self):
        rows = [{"capture_ns": 1_000_000_000, "median_xy_m": [1., 0.]}]
        poses = [(1_000_000_000, (5., 2., np.pi/2)),
                 (2_000_000_000, (5., 3., np.pi/2)),
                 (6_000_000_000, (5., 4., np.pi/2))]
        self.assertEqual(replay.footprint_coverage(None, rows, (.3, .2), poses),
                         {"frames_with_pose": 1, "covered_within_2s": 1,
                          "covered_within_3s": 1, "covered_within_5s": 1})

    def test_reconstruction_joins_native_and_bin_only_scans_in_one_run(self):
        obj = SimpleNamespace
        def header(t, frame):
            return obj(stamp=obj(sec=0,nanosec=t),frame_id=frame)
        def record(topic, t, msg):
            return obj(channel=obj(topic=topic),log_time_ns=t,ros_msg=msg,schema=obj(name="sensor_msgs/msg/PointCloud2"))
        translation = obj(x=0.,y=0.,z=0.)
        rotation = obj(x=0.,y=0.,z=0.,w=1.)
        def tf(t,parent,child):
            return obj(header=header(t,parent),child_frame_id=child,transform=obj(translation=translation,rotation=rotation))
        records = [
            record("/tf_static",0,obj(transforms=[tf(0,"chassis_link","laser")])),
            record("/tf",0,obj(transforms=[tf(0,"base_link","chassis_link")]))]
        inc = np.pi/2
        for t, latency in [(100_000_000,45_000_000),(200_000_000,85_000_000)]:
            h = header(t,"laser")
            scan = obj(header=h, ranges=[.23,.24,.25,.26],angle_min=0.,angle_max=3*inc,angle_increment=inc,
                       range_min=.05,range_max=25.,scan_time=.05)
            native = np.asarray(np.arange(4)*inc+.004,dtype="<f4")
            bearings = obj(header=h,width=4,height=1,is_bigendian=False,point_step=4,row_step=16,
                           fields=[obj(name="bearing",offset=0,datatype=7,count=1)],data=native.tobytes())
            records.extend((record(replay.LIDAR_BEARINGS,t+latency,bearings),record("/scan",t+50_000_000,scan),
                            record("/tf",t+55_000_000,obj(transforms=[tf(t,"base_link","laser_upright")]))))
        trajectory = np.array([100_000_000,200_000_000]), [(np.zeros(3),np.array([0.,0.,0.,1.]))]*2
        with TemporaryDirectory() as directory:
            run = Path(directory)
            (run/"bag").mkdir()
            (run/"bag"/"synthetic.mcap").touch()
            (run/"config").mkdir()
            (run/"config"/"rover.yaml").write_text(
                "drive: {ros__parameters: {wheel_radius: 0.100, wheels: {FL: {x: 0.14, y: 0.12}}}}",
                encoding="utf8")
            with patch.object(replay,"read_ros2_messages",return_value=sorted(records,key=lambda r:r.log_time_ns)), \
                 patch.object(replay.WheelReturnFilter,"mask",return_value=[]) as filtered:
                _, scans = replay.lidar_evidence(run,trajectory,tyre_filter_mode="cad_solid")
        self.assertEqual([s[9] for s in scans],["reconstructed_native_bearings","reconstructed"])
        np.testing.assert_equal(filtered.call_args_list[0].kwargs["beam_bearings"],native)
        self.assertIsNone(filtered.call_args_list[1].kwargs["beam_bearings"])

    def test_native_packet_bearings_require_an_exact_causal_scan_match(self):
        scan = SimpleNamespace(frame_id="laser", ranges=np.array([.15,np.inf,.5]), angle_min=0.,angle_increment=2*np.pi/3)
        bearing = np.array([2*np.pi-.003,np.nan,2*scan.angle_increment+.004],dtype="<f4")
        field = SimpleNamespace(name="bearing", offset=0, datatype=7, count=1)
        cloud = SimpleNamespace(fields=[field],is_bigendian=False,height=1,width=3,point_step=4,row_step=12,data=bearing.tobytes())
        pairs = {(100,"laser"):(125,cloud)}
        np.testing.assert_equal(matching_beam_bearings(pairs,100,125,scan),bearing)
        for stamp,arrival in ((101,130),(99,130),(100,124)):
            self.assertIsNone(matching_beam_bearings(pairs,stamp,arrival,scan))
        other = SimpleNamespace(**dict(vars(scan),frame_id="laser_upright"))
        self.assertIsNone(matching_beam_bearings(pairs,100,130,other))

        for override in ({"fields":[]},{"fields":[SimpleNamespace(name="bearing", offset=0, datatype=8, count=1)]},
                         {"width":2},{"height":2},{"is_bigendian":True},{"row_step":13},{"point_step":8},
                         {"data":bearing[:2].tobytes()},{"data":bearing[::-1].tobytes()},
                         {"data":np.nan_to_num(bearing).tobytes()}):
            with self.subTest(override=override):
                bad = SimpleNamespace(**dict(vars(cloud),**override))
                self.assertIsNone(matching_beam_bearings({(100,"laser"):(125,bad)},100,125,scan))

    def test_endpoint_and_bearing_describe_different_parts_of_the_wheel(self):
        wheel = {"x": .25, "y": 0., "offset": 0.}
        origin = np.array([0.,0.,.06])
        angle = np.array([0.,0.,.3])
        steering = np.zeros(3)
        front = front_ranges(angle,steering,wheel,origin,.1,.02)
        np.testing.assert_allclose(front[:2],[.17,.17])
        self.assertTrue(np.isinf(front[2]))
        # Two endpoints at the same bearing, one external and one at the near face.
        gaps = tyre_gap(np.array([[.16,0.,.06],[.17,0.,.06]]),np.zeros((2,1)),[wheel],.1,.02)
        self.assertGreater(gaps[0],.005)
        self.assertAlmostEqual(gaps[1],0.)

    def test_initial_forecast_attributes_only_bins_that_enter_the_box(self):
        cfg = command_guard_config()[2]["FootprintApproach"]
        sample = (1.,np.array([.33,.33,.33,.33,.6]),0.,.001,.05,20.,np.eye(3),np.zeros(3))
        np.testing.assert_equal(stop_bins(sample,np.eye(4),np.array([.2,0.,0.]),cfg),[0,1,2,3])

    def test_recorded_upright_uses_exact_relay_transform_and_rejects_stale_scan(self):
        stamps = np.array([10_000_000,30_000_000])
        poses = (stamps,[(np.zeros(3),np.array([0.,0.,0.,1.]))]*2)
        msg = SimpleNamespace(ranges=np.array([np.nan,.6]),angle_min=0.,angle_increment=.1,range_min=.05,range_max=25.)
        direct = {20_000_000:(21_000_000,msg),22_000_000:(420_000_000,msg),23_000_000:(25_000_000,msg)}
        tf = {20_000_000:(24_000_000,np.eye(4)),22_000_000:(24_000_000,np.eye(4))}
        rows = recorded_upright_scans(direct,tf,poses)
        self.assertEqual(len(rows),1)
        self.assertEqual(rows[0][0],24_000_000)
        np.testing.assert_equal(rows[0][1][1],msg.ranges)

    def test_quaternion_sign_flip_preserves_measured_roll_and_pitch(self):
        q = np.array([.03,-.08,.12,.98])
        q /= np.linalg.norm(q)
        t = np.array([10_000_000,30_000_000])
        poses = [(np.array([1.,2.,.4]),q),(np.array([2.,2.,.6]),-q)]
        body = vehicle_pose(20_000_000,(t,poses))
        np.testing.assert_allclose(body[:3,3],[1.5,2.,.5])
        np.testing.assert_allclose(body[:3,:3],vehicle_pose(t[0],(t,poses))[:3,:3])
        self.assertGreater(abs(body[2,0]),.1)
        self.assertIsNone(vehicle_pose(20_000_000,(np.array([0,200_000_000]),poses)))

    def test_static_humble_footprint_requires_published_polygon_and_three_points(self):
        cfg = command_guard_config()[2]
        xyz = np.array([[.1,0.],[.12,0.],[.14,0.]])
        self.assertEqual(monitor_scale(xyz,(.15,0.,0.),cfg),0.)
        # Humble ignores the static points parameter for APPROACH.
        empty = dict(cfg,FootprintApproach=dict(cfg["FootprintApproach"],footprint_topic=""))
        self.assertEqual(monitor_scale(xyz,(.15,0.,0.),empty),1.)

    def test_predictive_monitor_distinguishes_parallel_motion_from_approach(self):
        cfg = command_guard_config()[2]
        points = np.array([[0.0, .34], [.04, .34], [.08, .34], [.12, .34]])
        self.assertEqual(monitor_scale(points, (.15, 0., 0.), cfg), 1.)
        self.assertLess(monitor_scale(points, (0., .12, 0.), cfg), 1.)


if __name__ == "__main__":
    unittest.main()
