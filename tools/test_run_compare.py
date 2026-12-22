"""Offline comparison parser tests; synthetic geometry and messages, no vehicle."""

import math
import json
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace as NS
import unittest

import numpy as np

if __package__:
    from . import run_compare as compare
else:
    import run_compare as compare

gates, report, causes = compare.gates, compare.run_report, compare.stop_causes


def header(t=0., frame="base_link"):
    return NS(stamp=NS(sec=int(t),nanosec=round((t-int(t))*1e9)),frame_id=frame)


def pose(x=0.,y=0.,z=0.,yaw=0.):
    return NS(position=NS(x=x,y=y,z=z),orientation=NS(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2)))


class CloudParserTest(unittest.TestCase):
    def test_organized_big_endian_padding_and_nonfinite(self):
        fields=[NS(name=k,offset=i*4,datatype=7) for i,k in enumerate("xyz")]
        data=struct.pack(">3f",1.,2.,3.)+b"pad!"+struct.pack(">3f",4.,5.,math.nan)+b"pad!"
        cloud=NS(fields=fields,point_step=12,row_step=16,width=1,height=2,is_bigendian=True,data=data)
        np.testing.assert_array_equal(gates.cloud_xyz(cloud),[[1.,2.,3.]])
        cloud.data=data[:20]
        with self.assertRaises(ValueError):
            gates.cloud_xyz(cloud)

    def test_empty_and_unsupported_cloud(self):
        cloud=NS(fields=[],point_step=12,width=0,height=1)
        self.assertIsNone(gates.cloud_xyz(cloud))
        cloud.fields=[NS(name=k,offset=i*4,datatype=7) for i,k in enumerate("xyz")]
        np.testing.assert_array_equal(gates.cloud_xyz(cloud),np.zeros((0,3)))


class DepthParserTest(unittest.TestCase):
    def test_big_endian_depth_row_padding_and_invalid_depth(self):
        image=NS(header=header(),width=2,height=2,encoding="16UC1",is_bigendian=True,step=6,
                 data=struct.pack(">2H",1000,0)+b"xx"+struct.pack(">2H",2000,3000)+b"xx")
        info=NS(header=header(),width=2,height=2,k=[2.,0.,0.,0.,2.,0.,0.,0.,1.],
                distortion_model="plumb_bob",d=[0.]*5)
        np.testing.assert_allclose(compare.depth_xyz(image,info),[[0.,0.,1.],[0.,1.,2.],[1.5,1.5,3.]])
        info.width=3
        with self.assertRaisesRegex(ValueError,"mismatch"):
            compare.depth_xyz(image,info)


class GridParserTest(unittest.TestCase):
    def test_layer_inventory_excludes_merged_grids_and_empty_topics(self):
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            (run/"bag").mkdir()
            topics=[{"topic_metadata":{"name":name,"type":"nav_msgs/msg/OccupancyGrid"},"message_count":count}
                    for name,count in (("/local_costmap/costmap",10),
                                       ("/local_costmap/depth_layer/costmap",10),
                                       ("/local_costmap/obstacle_layer/costmap",0))]
            (run/"bag/metadata.yaml").write_text(compare.yaml.safe_dump(
                {"rosbag2_bagfile_information":{"topics_with_message_count":topics}}),encoding="utf-8")
            self.assertEqual(compare.discover_layers(run),{"/local_costmap/depth_layer/costmap"})

    def test_rotated_origin_cell_centres(self):
        grid=NS(info=NS(width=2,height=1,resolution=1.,origin=pose(1.,2.,yaw=math.pi/2)),data=[100,99])
        xyz,data=compare.grid_cells(grid)
        np.testing.assert_allclose(xyz,[[.5,2.5,0.],[.5,3.5,0.]])
        np.testing.assert_array_equal(data,[100,99])

    def test_unknown_interior_corners_and_strip_boundaries(self):
        xyz=np.array([[.3,0,0],[.4,0,0],[0,.4,0],[0,-.4,0],[.4,.4,0],[0,0,0],[1.3,0,0]])
        counts=compare.cost_counts(xyz,np.array([100,-1,99,100,100,100,100]),(.25,.25))
        self.assertEqual(counts,{"front":{"lethal":1,"inscribed":0},
                                 "left":{"lethal":0,"inscribed":1},"right":{"lethal":1,"inscribed":0}})


class TransformParserTest(unittest.TestCase):
    def test_static_chain_inverse_dynamic_expiry_and_inverted_rotation(self):
        tree=gates.FrameTree()
        tree.static["chassis_link","camera"]=np.eye(4)
        q=NS(x=1.,y=0.,z=0.,w=0.)
        matrix=gates.rigid_matrix(NS(x=0.,y=0.,z=0.),q)
        tree.dynamic["base_link","chassis_link"].append((10.,matrix))
        tree.sort()
        np.testing.assert_allclose(gates.transform_xyz(tree.lookup("base_link","camera",10.1),[[1.,2.,3.]]),[[1.,-2.,-3.]])
        np.testing.assert_allclose(tree.lookup("camera","base_link",10.1),np.linalg.inv(matrix))
        self.assertIsNone(tree.lookup("base_link","camera",11.))


class TyreAndCommandTest(unittest.TestCase):
    def test_steered_cylinder_height_offset_and_conservative_sweep(self):
        vehicle={"tyre_outer_radius":.1,"tyre_width":.04,
                 "wheels":{"FL":{"x":0.,"y":0.,"offset":.1}}}
        points=np.array([[0.,.1,0.],[.1,0.,0.],[0.,.1,.2],[0.,0.,0.]])
        sweep,actual=compare.tyre_masks(points,vehicle,{"FL":0.})
        np.testing.assert_array_equal(sweep,[True,True,False,False])
        np.testing.assert_array_equal(actual,[True,False,False,False])
        _,planar=compare.tyre_masks(points,vehicle,{"FL":0.},planar=True)
        self.assertTrue(planar[2])
        self.assertIsNone(compare.tyre_masks(points,vehicle)[1])

    def test_monitor_scalar_ratio_rejects_axis_change_zero_input_and_gaps(self):
        rows=compare.monitor_ratios([(1.,(.2,.1,.4)),(2.,(0.,0.,0.))],
                                    [(1.01,(.1,.05,.2)),(1.02,(.1,.04,.2)),(1.04,(0.,0.,0.)),
                                     (2.01,(0.,0.,0.)),(3.,(0.,0.,0.))])
        self.assertEqual([r["reduction_ratio"] for r in rows],[.5,1.])


class LogParserTest(unittest.TestCase):
    def test_journal_ros_clock_and_navigation_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"journal.txt"
            path.write_text('Dec 12 rover bash[123]: [planner-2] [WARN] [1797018000.250] [planner_server]: GridBased: failed to create plan, no valid path found.\n'
                            'bad timestamp\n[INFO] [1797018001.0] [mission]: waypoint 1 failed (status 6), try 2\n',encoding="utf-8")
            rows=list(causes.launch_rows(path,1797018000.,1797018000.5))
        self.assertEqual(len(rows),1)
        self.assertEqual(causes.comparison_event(rows[0][1],rows[0][2])["result"],"no_valid_path")
        self.assertEqual(causes.comparison_event("mission","waypoint 1 failed (status 6), try 2")["status"],6)
        self.assertEqual(causes.comparison_event("planner_server","GridBased: failed to create plan, invalid use: Starting point in lethal space!")["result"],"start_lethal")

    def test_source_selection_does_not_double_count_and_escape_headings(self):
        msg="reverse blocked: backing -90 deg instead"
        event=causes.comparison_event("escape",msg)
        self.assertEqual(event["heading_body_deg"],-90.)
        bag=[{**event,"t":1.1,"source":"escape_event"}, {**event,"t":1.12,"source":"rosout"}]
        journal=[{**event,"t":1.,"source":"journal"}]
        self.assertEqual(compare.select_events(bag,journal),[bag[0]])
        self.assertIsNone(causes.comparison_event("controller_server","Created goal checker"))
        self.assertEqual(causes.comparison_event("controller_server","Failed to make progress")["result"],"nav2_progress_checker")

    def test_mission_alignment_never_falls_back_to_recording_start(self):
        data={"bag_window_ns":[100_000_000_000,120_000_000_000],"missions":{"goals":[{"start_s":4.}]}}
        self.assertEqual(report.mission_start(data),104.)
        data["missions"]["goals"]=[]
        self.assertIsNone(report.mission_start(data))

    def test_episode_prefers_goto_and_includes_reobservation_targets(self):
        def goal(state,start,end,outcome):
            return {"state":state,"start_s":start,"end_s":end,"outcome":outcome,
                    "success":None,"detail":"observed","final_error_m":1.}
        data={"duration_s":100.,"missions":{
            "goals":[goal("EXPLORE",1.,5.,"paused"),goal("GOTO",10.,15.,"replaced_or_skipped"),
                     goal("GOTO",15.,30.,"paused")],
            "state_transitions":[{"time_s":1.,"state":"EXPLORE"},{"time_s":5.,"state":"PAUSED"},
                                 {"time_s":10.,"state":"GOTO"},{"time_s":30.,"state":"PAUSED"}]}}
        episode=report.mission_episode(data)
        self.assertEqual((episode["state"],episode["start_s"],episode["end_s"]),("GOTO",10.,30.))
        self.assertEqual(episode["outcome"],"paused")
        self.assertEqual(episode["targets_seen"],2)


class SharedReaderTest(unittest.TestCase):
    def test_extra_topic_observer_preserves_standard_scoring_and_partial_prefix(self):
        from mcap_ros2.writer import Writer
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            (run/"bag").mkdir()
            bag=run/"bag/bag_0.mcap"
            with bag.open("wb") as file, Writer(file) as writer:
                schema=writer.register_msgdef("std_msgs/msg/String","string data")
                writer.write_message(report.MISSION,schema,{"data":json.dumps({"state":"GOTO","goal":[1.,0.]})},log_time=10**9)
                writer.write_message("/extra",schema,{"data":"offline evidence"},log_time=2*10**9)
            bag.write_bytes(bag.read_bytes()[:-16])
            observed=[]
            result=report.analyze_run(run,observer=lambda topic,t,msg:observed.append((topic,t,msg.data)),extra_topics={"/extra"})
        self.assertEqual(observed,[("/extra",2.,"offline evidence")])
        self.assertFalse(result["bags"][0]["complete"])
        self.assertEqual(report.mission_start(result),1.)
        self.assertEqual(result["missions"]["goals"][0]["outcome"],"recording_ended")


if __name__=="__main__":
    unittest.main()
