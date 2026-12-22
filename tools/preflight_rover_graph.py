"""Read-only ROS graph checks for the parked Jetson preflight."""

import json
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


# Command topics can be silent at rest. Check the bag reader's subscriptions
# even on those topics, so no mission or command is needed for preflight.
FIELD_EVIDENCE = (
    "/scan", "/scan_upright", "/imu/mpu/data_raw", "/camera/camera/imu",
    "/tf", "/tf_static", "/odometry/local", "/rover/drive_status",
    "/cmd_vel_nav", "/cmd_vel/nav", "/rover/depth_status", "/rover/localization_health",
    "/people/tracks", "/people/detections", "/controller_server/people_critic_stats",
)
TF_LINKS = (
    ("map", "odom", True), ("odom", "base_link", True),
    ("base_link", "chassis_link", False), ("chassis_link", "laser", False),
    ("base_link", "laser_upright", False), ("chassis_link", "camera_depth_optical_frame", False),
)


def check_graph(node):
    tf = Buffer()
    listener = TransformListener(tf, node)
    statuses = {}
    for topic in ("/rover/recorder/status", "/rover/depth_status", "/people/detections"):
        node.create_subscription(String, topic,
                                 lambda msg, key=topic: statuses.update({key: json.loads(msg.data)}),
                                 qos_profile_sensor_data)
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    listener.unregister()

    print("TF tree:")
    print(tf.all_frames_as_yaml())
    go = True
    for parent, child, dynamic in TF_LINKS:
        try:
            transform = tf.lookup_transform(parent, child, Time())
        except TransformException as error:
            print(f"Missing TF {parent} → {child}: {error}")
            go = False
            continue
        if dynamic:
            age = (node.get_clock().now().nanoseconds - Time.from_msg(transform.header.stamp).nanoseconds) / 1e9
            print(f"TF {parent} → {child}: {age:.3f} s old")
            go &= -0.5 <= age <= 1.0

    status = statuses.get("/rover/recorder/status", {})
    print(f"Recorder status: {status.get('status', 'missing')}, {status.get('bytes', 0)} bytes")
    go &= bool(status.get("active") and status.get("status") == "recording" and status.get("bytes", 0) > 0)
    missing = [topic for topic in FIELD_EVIDENCE if not any(
        endpoint.node_name == "rosbag2_recorder" and endpoint.node_namespace == "/"
        for endpoint in node.get_subscriptions_info_by_topic(topic))]
    print("Bag subscriptions: " + ("missing " + ", ".join(missing) if missing else f"all {len(FIELD_EVIDENCE)} field topics"))

    depth = statuses.get("/rover/depth_status", {})
    people = statuses.get("/people/detections", {})
    print(f"Native depth processing: ok={depth.get('ok', False)}, rate={depth.get('rate_hz', 'unavailable')} Hz")
    print(f"NanoDet backend: {people.get('backend', 'pending or missing')}, inference ms={people.get('ms', 'unavailable')}")
    nvblox = any(name == "nvblox_node" for name, _ in node.get_node_names_and_namespaces())
    print(f"Optional nvblox: {'running' if nvblox else 'absent or skipped'}")
    return go and not missing and depth.get("ok") is True and bool(people.get("backend"))


def main():
    rclpy.init()
    node = rclpy.create_node("rover_preflight", enable_rosout=False, start_parameter_services=False)
    try:
        return 0 if check_graph(node) else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
