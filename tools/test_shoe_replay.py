"""Offline shoe-event scoring, including a ROS 2 CDR bag with positive and negative ROIs."""
import math
from pathlib import Path
import re

import numpy as np
import pytest

if __package__:
    from . import shoe_replay as s
else:
    import shoe_replay as s


def test_reported_seconds_stay_unresolved_without_clock_or_coordinates(tmp_path):
    out=s.analyze(tmp_path/"20261210-140950_boot")
    assert out["scorecard"] is None and out["streams"]==[]
    first,second=out["reported_incidents"]
    assert first["candidate_unix_ns"]==1796880663000000000
    assert second["candidate_unix_ns"]-first["candidate_unix_ns"]==26_000_000_000
    assert first["impact_in_odom_stamp_span"] is None
    assert first["event_template"]["center_xy_m"] is None
    assert not s.known_reports(Path("20261210-140950_boot"),[1,500])[0]["impact_in_odom_stamp_span"]


def test_swept_translation_and_measured_stop_censoring():
    forward=np.array([.2,0,0])
    assert s.path_clearance(np.array([[.7,.1],[.4,.8]]),[.2,.15],forward)==pytest.approx(.5)
    assert s.path_clearance(np.array([[.7,.2]]),[.2,.15],forward) is None
    assert s.path_clearance(np.array([[.7,0]]),[.2,.15],np.array([.2,0,.2])) is None
    times=[i*50_000_000 for i in range(9)]
    vectors=[forward]*3+[np.zeros(3)]*6
    stop=s.measured_stop((times,vectors),0,times[-1])
    assert stop["distance_m"]==pytest.approx(.025) and stop["stop_onset_ns"]==150_000_000
    censored=s.measured_stop((times,[forward]*9),0,times[4])
    assert censored["distance_m"] is None and censored["observed_travel_m"]==pytest.approx(.04)
    gapped=s.measured_stop(([0,200_000_000],[forward,forward]),0,times[-1])
    assert gapped["distance_m"] is None and "gap" in gapped["reason"]


def test_inputs_must_match_static_target_and_expected_run():
    e={"run":"abc","target":"independently surveyed stationary shoe","provenance":"survey",
       "frame":"odom","center_xy_m":[2.,0.],"size_xy_m":[.20,.10],"yaw_rad":math.pi/2,
       "z_bounds_m":[-.07,-.03],"start_ns":1,"end_ns":2}
    s.validate(e,Path("abc"))
    assert s.in_region(np.array([[2.,.09,-.05],[2.09,0.,-.05],[2.,0.,.20]]),e).tolist()==[True,False,False]
    with pytest.raises(ValueError): s.validate(e,Path("another_run"))
    with pytest.raises(ValueError): s.validate(dict(e,provenance=""),Path("abc"))


def _schema(name,share):
    """Embed installed, official ROS message definitions for MCAP/CDR readers."""
    seen={}
    def collect(typ):
        if typ in seen: return
        pkg,kind=typ.split("/")
        body=(Path(share(pkg))/"msg"/(kind+".msg")).read_text(encoding="utf8")
        seen[typ]=body
        for line in body.splitlines():
            field=line.partition("#")[0].split()
            if len(field)<2: continue
            token=field[0].partition("[")[0]
            if "/" in token:
                collect(token)
            elif token[0].isupper():
                collect(pkg+"/"+token)
    collect(name)
    main=seen.pop(name)
    return main+"".join("\n"+"="*80+"\nMSG: "+t+"\n"+body for t,body in seen.items())


def test_real_ros_cdr_stamped_shoe_and_nonshoe_regions(tmp_path):
    pytest.importorskip("rclpy")
    writer=pytest.importorskip("mcap.writer")
    pytest.importorskip("mcap_ros2")
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    from tf2_msgs.msg import TFMessage
    from builtin_interfaces.msg import Time
    from std_msgs.msg import Header
    run=tmp_path/"fixture"
    bag=run/"bag"
    bag.mkdir(parents=True)
    (run/"config").mkdir()
    (run/"config/rover.yaml").write_text("drive:\n  ros__parameters:\n    wheel_radius: 0.10\n    footprint_half: [0.26, 0.27]\n")
    t0=1_000_000_000
    def header(ts,frame):
        return Header(frame_id=frame,stamp=Time(sec=ts//10**9,nanosec=ts%10**9))
    def tf(ts,a,b):
        m=TransformStamped(header=header(ts,a),child_frame_id=b)
        m.transform.rotation.w=1.
        return m
    with (bag/"fixture_0.mcap").open("wb") as f:
        w=writer.Writer(f)
        w.start(profile="ros2")
        ids={}
        def emit(ts,topic,typ,msg):
            if topic not in ids:
                pkg,kind=typ.split("/")
                key=w.register_schema(pkg+"/msg/"+kind,"ros2msg",_schema(typ,get_package_share_directory).encode())
                ids[topic]=w.register_channel(topic,"cdr",key)
            w.add_message(ids[topic],ts,serialize_message(msg),ts)
        optical=tf(t0,"chassis_link","camera_depth_optical_frame")
        optical.transform.translation.z=.005
        q=optical.transform.rotation
        q.x,q.y,q.z,q.w=-.5,.5,-.5,.5
        emit(t0,"/tf_static","tf2_msgs/TFMessage",TFMessage(transforms=[optical]))
        for i in range(24):
            ts=t0+i*50_000_000
            pos=.1*min(i*.05,.5)
            v=.1 if i<10 else 0.
            od=Odometry(header=header(ts,"odom"),child_frame_id="base_link")
            od.pose.pose.orientation.w=1.
            od.pose.pose.position.x=pos
            od.twist.twist.linear.x=v
            emit(ts,"/odometry/local","nav_msgs/Odometry",od)
            od.header.frame_id,od.child_frame_id="sim_start","sim_base"
            emit(ts,"/sim/ground_truth","nav_msgs/Odometry",od)
            face=tf(ts,"base_link","chassis_link")
            relay=tf(ts,"base_link","laser_upright")
            relay.transform.translation.z=.08
            emit(ts,"/tf","tf2_msgs/TFMessage",TFMessage(transforms=[face,relay]))
            if i%2: continue
            scan=LaserScan(header=header(ts,"laser_upright"),range_min=.05,range_max=5.,angle_min=-1.,
                           angle_max=1.,angle_increment=.05,ranges=[2.]*41)
            emit(ts,"/scan_upright","sensor_msgs/LaserScan",scan)
            h=header(ts,"camera_depth_optical_frame")
            info=CameraInfo(header=h,height=120,width=160,k=[150.,0.,80.,0.,150.,60.,0.,0.,1.])
            emit(ts,s.NATIVE[1],"sensor_msgs/CameraInfo",info)
            image=np.zeros((120,160),dtype="<u2")
            # Front wall of an independently placed 15 cm wide, 6.5 cm
            # shoe rectangle. Missing depth elsewhere is intentional.
            y,x=np.indices(image.shape)
            depth=.75-pos
            horizontal=(80.-x)*depth/150.
            height=.105+(60.-y)*depth/150.
            image[(np.abs(horizontal)<=.075)&(height>=0)&(height<=.065)]=round(depth*1000)
            emit(ts+1_000_000,s.NATIVE[0],"sensor_msgs/Image",Image(header=h,width=160,height=120,
                 encoding="16UC1",step=320,data=image.tobytes()))
        w.finish()
    e={"run":"fixture","frame":"sim_start","target":"fixture shoe","provenance":"synthetic wall defined before pixel generation",
       "center_xy_m":[.75,0.],"size_xy_m":[.06,.16],"z_bounds_m":[-.074,-.03],"yaw_rad":0.,"start_ns":t0,"end_ns":t0+1_200_000_000}
    positive=s.analyze(run,e)
    stream=positive["streams"][0]
    assert stream["first_raw_roi_candidate"]["capture_ns"] < stream["first_roi_mark"]["capture_ns"]
    assert stream["first_retained_roi_witness"] and stream["first_roi_mark"]["measured_actuation_ns"] is None
    assert stream["first_moving_straight_in_path_mark"]["recorded_stop"]["distance_m"] > 0
    assert positive["lidar_target_returns"]["scans_with_positive_3d_roi_return"]==0
    negative=s.analyze(run,dict(e,center_xy_m=[.75,1.]))["streams"][0]
    assert negative["observed_mark"] is False and negative["first_retained_roi_witness"] is None
