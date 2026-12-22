"""Isolated transport compatibility test, no live rover topics or drivers."""
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

PROFILE = Path(__file__).with_name("field_transport.xml")


def test_vehicle_transport_has_udp_and_local_frames():
    root = ET.parse(PROFILE).getroot()
    transports = {node.findtext("{*}transport_id"): node.findtext("{*}type")
                  for node in root.findall(".//{*}transport_descriptor")}
    selected = root.findall(".//{*}userTransports/{*}transport_id")
    assert {transports[t.text] for t in selected} == {"UDPv4", "SHM"}


def test_local_frame_and_independent_udp_reader():
    if (os.environ.get("ROS_LOCALHOST_ONLY") != "1" or
            int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 0):
        pytest.skip("isolated localhost ROS graph required")
    pytest.importorskip("rclpy")
    path = Path(os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", ""))
    udp = Path("/opt/rover-one/rover-releases/current/src/ros2_ws/install/share/rover_drive/config/fastdds_udp.xml")
    if not udp.is_file() or path.resolve() != PROFILE.resolve():
        pytest.skip("requires the staged Jetson profile")
    import rclpy
    from std_msgs.msg import String
    import time
    readers = []
    rclpy.init(args=[])
    node = rclpy.create_node("field_transport_test")
    try:
        pubs = []
        for suffix, profile, size in (("frame", PROFILE, 614400), ("status", udp, 48)):
            topic = "/transport_check_" + str(os.getpid()) + "_" + suffix
            pubs.append((node.create_publisher(String, topic, 2), String(data="x"*size)))
            env = dict(os.environ, FASTRTPS_DEFAULT_PROFILES_FILE=str(profile))
            readers.append(subprocess.Popen([sys.executable, str(Path(__file__).resolve()), topic, str(size)], env=env))
        end = time.monotonic()+22.
        while time.monotonic()<end and any(p.poll() is None for p in readers):
            for pub, msg in pubs:
                if pub.get_subscription_count():
                    pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=.1)
        assert [p.poll() for p in readers] == [0,0]
    finally:
        for p in readers:
            if p.poll() is None:
                p.terminate()
            p.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    import rclpy
    from std_msgs.msg import String
    rclpy.init(args=[])
    node = rclpy.create_node("transport_reader_" + str(os.getpid()))
    received = []
    node.create_subscription(String, sys.argv[1], lambda s: received.append(s.data), 2)
    while len(received)<3:
        rclpy.spin_once(node, timeout_sec=.5)
    node.destroy_node()
    rclpy.shutdown()
    assert all(v == "x"*int(sys.argv[2]) for v in received)
