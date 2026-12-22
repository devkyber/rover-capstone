"""Check native camera admission with stamped estimator inputs on localhost."""

from pathlib import Path
import subprocess
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def test_newest_native_image_survives_late_capture_tf_without_rgbd(monkeypatch):
    try:
        exe = Path(get_package_prefix("rover_autonomy")) / "lib/rover_autonomy/depth_obstacles"
    except PackageNotFoundError:
        pytest.skip("native depth executable is not installed")
    if not exe.is_file():
        pytest.skip("native depth executable is not installed")

    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "81")
    image_topic = "/camera/camera/depth/image_rect_raw"
    info_topic = "/camera/camera/depth/camera_info"
    # The physical launch still passes this legacy override.
    args = [str(exe), "--ros-args", "-p", "require_rgbd_pair:=true",
            "-p", "use_sim_time:=true"]
    with subprocess.Popen(args) as process:
        try:
            _check_depth_window(image_topic, info_topic)
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def _check_depth_window(image_topic, info_topic):
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    source = rclpy.create_node("depth_timing_source")
    executor = SingleThreadedExecutor()
    executor.add_node(source)
    try:
        images = source.create_publisher(Image, image_topic, qos_profile_sensor_data)
        infos = source.create_publisher(CameraInfo, info_topic, qos_profile_sensor_data)
        odometry = source.create_publisher(Odometry, "/odometry/local", qos_profile_sensor_data)
        clock_pub = source.create_publisher(Clock, "/clock", 10)
        capture_ns = 10_000_000_000
        last_pose = None
        dynamic_tf = TransformBroadcaster(source)
        static_tf = StaticTransformBroadcaster(source)
        collision = []
        source.create_subscription(PointCloud2, "/depth/collision", collision.append, 10)

        def spin_for(seconds, done=lambda: False):
            until = time.monotonic() + seconds
            while time.monotonic() < until and not done():
                # Repeat the clock and the latest admitted pose, not new sensor
                # evidence. Pending retries remain schedulable with ROS time
                # frozen, independent of the queue host's wall-time load.
                clock_pub.publish(Clock(clock=Time(nanoseconds=capture_ns).to_msg()))
                if last_pose is not None:
                    odometry.publish(last_pose)
                executor.spin_once(timeout_sec=.005)

        def connected():
            return (images.get_subscription_count() == infos.get_subscription_count() == 1
                    and odometry.get_subscription_count() == 1
                    and clock_pub.get_subscription_count() == 2
                    and source.count_publishers("/depth/collision") == 1
                    and source.count_subscribers("/tf") == source.count_subscribers("/tf_static") == 1)

        spin_for(5, connected)
        assert connected()
        qos = source.get_subscriptions_info_by_topic(image_topic)[0].qos_profile
        assert qos.reliability == ReliabilityPolicy.BEST_EFFORT

        def transform(parent, child, stamp):
            msg = TransformStamped(header=Header(frame_id=parent, stamp=stamp), child_frame_id=child)
            msg.transform.rotation.w = 1.
            return msg

        def capture(stamp, calibrated=True):
            header = Header(frame_id="timing_optical", stamp=stamp)
            if calibrated:
                calibrate(header)
            images.publish(Image(header=header, width=6, height=4, encoding="16UC1", step=12,
                                 data=bytes(48)))
            return header

        def calibrate(header):
            infos.publish(CameraInfo(header=header, width=6, height=4,
                                     k=[5., 0., 2.5, 0., 5., 1.5, 0., 0., 1.]))

        def next_stamp(delta_ns=40_000_000):
            nonlocal capture_ns
            capture_ns += delta_ns
            clock_pub.publish(Clock(clock=Time(nanoseconds=capture_ns).to_msg()))
            return Time(nanoseconds=capture_ns).to_msg()

        def pose(stamp):
            nonlocal last_pose
            dynamic_tf.sendTransform(transform("odom", "base_link", stamp))
            last_pose = Odometry(header=Header(frame_id="odom", stamp=stamp), child_frame_id="base_link")
            last_pose.pose.pose.orientation.w = 1.
            odometry.publish(last_pose)

        static_tf.sendTransform([
            transform("base_link", "timing_optical", next_stamp()),
            transform("base_link", "chassis_link", Time(nanoseconds=capture_ns).to_msg()),
        ])
        capture(next_stamp())
        spin_for(.04)
        assert not collision
        newest = capture(next_stamp(), calibrated=False)
        spin_for(.04)
        pose(newest.stamp)
        spin_for(.06)
        assert not collision
        calibrate(newest)
        spin_for(3., lambda: bool(collision))
        assert [cloud.header.stamp for cloud in collision] == [newest.stamp]
        assert collision[0].header.frame_id == "base_link"

        # A late pose for the newer frame does not waste the registered
        # previous exposure. The next successful cloud still moves forward.
        previous = capture(next_stamp())
        spin_for(.04)
        following = capture(next_stamp())
        spin_for(.04)
        pose(previous.stamp)
        spin_for(3., lambda: len(collision) == 2)
        assert [cloud.header.stamp for cloud in collision] == [newest.stamp, previous.stamp]
        pose(following.stamp)
        spin_for(3., lambda: len(collision) == 3)
        expected = [newest.stamp, previous.stamp, following.stamp]
        assert [cloud.header.stamp for cloud in collision] == expected

        # Even a registered exposure newer than the last published frame
        # must be rejected if it was captured too far in the past.
        expired = next_stamp()
        pose(expired)
        next_stamp(400_000_000)
        spin_for(.1)
        capture(expired)
        spin_for(.1)
        assert [cloud.header.stamp for cloud in collision] == expected
    finally:
        executor.shutdown()
        source.destroy_node()
        rclpy.shutdown()
