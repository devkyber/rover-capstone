"""Isolated D455 input to selector regression. No driver, Nav2 or motor bus."""
import os
import time
import math
from types import SimpleNamespace

import numpy as np
import pytest


def image_surface(degrees, height):
    # Camera at x=.21 m with optical z along base x and image down along -z.
    intr = (384.,384.,320.,240.)
    down = (np.arange(480)-240.)/384.
    z = np.full(len(down), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        flat = height/down
        z[(flat>0)&(flat<.39)] = flat[(flat>0)&(flat<.39)]
        if abs(degrees)<90:
            grade = math.tan(math.radians(degrees))
            plane = (height+.39*grade)/(down+grade)
            select = plane >= .39
            z[select] = np.minimum(z[select],plane[select])
        else:
            for i in range(7):
                start = .39+i*.26
                h = height-i*math.copysign(.12,degrees)
                hit = h/down
                tread = (hit>=start)&(hit<start+.26)
                z[tread] = np.minimum(z[tread],hit[tread])
                if degrees>0 and i:
                    face = (down*start>=h)&(down*start<=h+.12)
                    z[face] = np.minimum(z[face],start)
    image = np.repeat(np.where(z<4.,z,0.)[:,None],640,axis=1)
    return np.round(1000*image).astype(np.uint16), intr


def test_capture_to_selector():
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or int(os.environ.get("ROS_DOMAIN_ID","0")) <= 0:
        pytest.skip("requires an isolated ROS graph")
    pytest.importorskip("rover_autonomy.terrain")
    import rclpy
    from geometry_msgs.msg import Transform, Twist
    from sensor_msgs.msg import Image
    from rover_autonomy.depth_obstacles import _Capture
    from long_run_depth import FieldDepth
    from long_run_escape import FieldEscape
    from ament_index_python.packages import get_package_share_directory
    from rover_autonomy.one.front import monitor_geometry
    from pathlib import Path
    import yaml
    nav = Path(get_package_share_directory("rover_autonomy")) / "config" / "nav2.yaml"
    approach = yaml.safe_load(nav.read_text())["collision_monitor"]["ros__parameters"]["FootprintApproach"]
    (sx, sy), _ = monitor_geometry(approach["points"])
    rclpy.init(args=["--ros-args","-p",f"swept_half_length:={sx}","-p",f"swept_half_width:={sy}"])
    camera = Transform()
    camera.translation.x = .21
    camera.rotation.w, camera.rotation.x, camera.rotation.y, camera.rotation.z = .5,-.5,.5,-.5
    odom = Transform()
    odom.rotation.w = 1.
    try:
        for degrees in (0, 6, -6, 99, -99):
            sensor, selector = FieldDepth(), FieldEscape()
            try:
                sensor.report = SimpleNamespace(publish=selector._terrain)
                sensor.keepout = SimpleNamespace(publish=selector._edges)
                depth, intr = image_surface(degrees,sensor.cfg.base_height)
                for _ in range(4):
                    image = Image()
                    image.header.stamp = sensor.get_clock().now().to_msg()
                    capture = _Capture(image, intr, depth, .001, time.monotonic())
                    sensor._process_capture(capture,camera,odom)
                    time.sleep(.04)
                report = selector.terrain_report
                assert report, sensor.error
                selector.odom_pose = (0.,0.,0.)
                selector.odom_until = time.monotonic()+1.
                demand = Twist()
                demand.linear.x = .22
                actual = selector._terrain_command(demand)
                if degrees == 0:
                    assert report["kind"] == "clear" and actual.linear.x == demand.linear.x
                elif abs(degrees)<90:
                    assert report["confirmed"] and report["grade"]*degrees>0
                    assert 0 < actual.linear.x <= selector.terrain_cfg.terrain_ramp_speed
                    assert sensor.stats["drops"] == sensor.stats["obstacles"] == 0
                else:
                    assert report["kind"] == ("riser" if degrees>0 else "unobserved_edge")
                    assert len(selector.risers if degrees>0 else selector.terrain_edges)>0
                    if degrees<0:
                        assert actual.linear.x == 0.
                    selector.odom_pose = (.43,0.,0.)
                    assert selector._terrain_command(demand).linear.x == 0.
                if degrees == 0:
                    # A face beside the diagonal approach lies inside
                    # the enclosing circle but outside the swept box.
                    selector._edges(SimpleNamespace(data='{"edges": [], "risers": [[0.46,0.40]]}'))
                    assert selector._terrain_command(demand).linear.x > 0
                    selector._edges(SimpleNamespace(data='{"edges":[[0.46,0.40]], "risers": []}'))
                    assert selector._terrain_command(demand).linear.x == 0
                    selector._edges(SimpleNamespace(data='{"edges": [], "risers": [[0.38,0.0]]}'))
                    assert selector._terrain_command(demand).linear.x == 0
                    demand.linear.x = -.1
                    assert selector._terrain_command(demand).linear.x < 0
                selector.displaced = True
                assert selector._terrain_command(demand).linear.x == 0.
            finally:
                sensor.destroy_node()
                selector.destroy_node()
    finally:
        rclpy.shutdown()
