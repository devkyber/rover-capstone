"""Exercise native RGB-D provenance, unknown-floor publication and ROS cloud layout."""
from collections import deque
from unittest.mock import Mock

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.depth_obstacles import DepthObstacles, xy_cloud
from rover_autonomy.depth_pipeline import NearFieldMemory
from rover_autonomy.terrain import TerrainConfig, swept_limit


def test_cloud_xyz_is_little_endian_tight_and_carries_stamp():
    header = Header(frame_id="base_link")
    cloud = xy_cloud(header, np.array([[0.56, -0.23], [1.1, 0.2]]), 0.10)
    assert cloud.header == header and cloud.row_step == 24 and cloud.point_step == 12
    assert [f.name for f in cloud.fields] == ["x", "y", "z"]
    np.testing.assert_allclose(np.frombuffer(cloud.data, "<f4").reshape(-1, 3),
                               [[0.56, -0.23, 0.1], [1.1, 0.2, 0.1]])
    assert xy_cloud(header, np.empty((0, 2)), 0.10).row_step == 0


@pytest.mark.parametrize("defect", ["calibration", "truncated depth"])
def test_invalid_exposure_breaks_confirmation_while_tf_is_pending(defect):
    from rclpy.time import Time

    node = Mock()
    node.next_frame, node.period, node.last_image_ns = 0., .1, 900_000_000
    node.get_clock.return_value.now.return_value = Time(nanoseconds=1_100_000_000)
    node.retention_queue = deque([object()], maxlen=4)
    node.depth_scale = .001
    header = Header(frame_id="depth_optical", stamp=Time(nanoseconds=1_000_000_000).to_msg())
    image = Image(header=header, height=4, width=6, encoding="16UC1", step=12, data=b"")
    info = CameraInfo(header=header, height=4, width=5 if defect == "calibration" else 6)
    info.k = [5., 0., 2.5, 0., 5., 1.5, 0., 0., 1.]
    DepthObstacles._on_depth(node, image, info)
    assert not node.retention_queue
    node.pipeline.reset_confirmation.assert_called_once()
    node.pub_obs.publish.assert_not_called()
    node.pub_low_marks.publish.assert_not_called()


def test_camera_gap_refreshes_only_retained_braking_guard_at_current_pose():
    from rclpy.time import Time

    node = Mock()
    node.cfg, node.period = DepthConfig(), .1
    node.base_frame, node.odom_frame = "base_link", "odom"
    node.guard_stamp_ns = 1_000_000_000
    node.snapshot_time = 1.
    node.drop_lips = np.empty((0, 2))
    node.retention_queue = deque()
    node.memory = NearFieldMemory(node.cfg.voxel)
    rotation, first_pose = np.eye(3), np.zeros(3)
    mark = np.array([[.643, .02, -.05], [.643, .02, -.04]])
    node.memory._record_pose(1., rotation, first_pose)
    node.memory._observe(1., mark, mark[:, :2], rotation, first_pose)
    node.memory.last_stamp = 1.
    node._refresh_retained_guard.side_effect = lambda now: DepthObstacles._refresh_retained_guard(node, now)
    node._publish_guard.side_effect = lambda header, points: DepthObstacles._publish_guard(node, header, points)
    node.get_clock.return_value.now.return_value = Time(seconds=2.)
    tf = TransformStamped()
    tf.header.stamp = Time(seconds=1.98).to_msg()
    tf.transform.rotation.w = 1.
    tf.transform.translation.x = .32
    node.tf.lookup_transform.return_value = tf

    DepthObstacles._update_memory(node)
    cloud = node.pub_guard.publish.call_args.args[0]
    assert cloud.header.stamp == tf.header.stamp
    assert cloud.header.frame_id == "base_link" and cloud.width == 1
    points = np.frombuffer(cloud.data, "<f4").reshape(-1, 3)[:, :2]
    cfg = TerrainConfig()
    assert swept_limit(points, .2, 0., 0., .32, .30, cfg, .02) == 0.
    assert swept_limit(points, -.2, 0., 0., .32, .30, cfg, .02) == 1.
    node.pub_collision.publish.assert_not_called()
    node.pub_low_marks.publish.assert_not_called()
    node.pub_floor.publish.assert_not_called()
    node.pub_clear.publish.assert_not_called()
    node.pub_patch.publish.assert_not_called()
    node.pub_drop_lips.publish.assert_not_called()

    old = Header(stamp=Time(seconds=1.9).to_msg(), frame_id="base_link")
    DepthObstacles._publish_guard(node, old, np.empty((0, 2)))  # delayed exposure cannot replace the guard
    node.get_clock.return_value.now.return_value = Time(seconds=2.5)
    DepthObstacles._update_memory(node)       # the same TF is now stale
    node.pub_guard.publish.assert_called_once()


def test_hardware_sync_requires_both_infos_at_native_depth_stamp():
    rclpy.init(args=["--ros-args", "-p", "require_rgbd_pair:=true"])
    node = None
    try:
        node = DepthObstacles()
        tf = TransformStamped()
        tf.transform.rotation.w = 1.0
        node.tf = Mock()
        node.tf.lookup_transform.return_value = tf
        node.pub_patch, node.pub_obs, node.pub_floor, node.pub_clear = (Mock() for _ in range(4))
        node.pub_collision = Mock()
        node.pub_low_marks = Mock()
        image = Image(height=4, width=6, encoding="16UC1", step=12, data=bytes(48))
        image.header = Header(frame_id="camera_depth_optical_frame", stamp=node.get_clock().now().to_msg())
        d = CameraInfo(header=image.header, width=6, height=4)
        d.k = [5., 0., 2.5, 0., 5., 1.5, 0., 0., 1.]
        a = CameraInfo()
        a.header.frame_id = "camera_color_optical_frame"
        a.header.stamp.sec = d.header.stamp.sec - 1
        node.inputs[1].signalMessage(d)
        node.inputs[0].signalMessage(image)
        node.inputs[2].signalMessage(a)
        assert not node.pub_patch.publish.called
        a.header.stamp = image.header.stamp
        node.inputs[2].signalMessage(a)
        patch = node.pub_patch.publish.call_args[0][0]
        assert patch.header == Header(frame_id="base_link", stamp=image.header.stamp)
        assert patch.data and all(cell == -1 for cell in patch.data)
        assert node.pub_clear.publish.call_args[0][0].width == 0
        collision = node.pub_collision.publish.call_args.args[0]
        assert collision.header == patch.header and collision.width == 0
        low_marks = node.pub_low_marks.publish.call_args.args[0]
        assert low_marks.header == patch.header and low_marks.width == 0
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()

def test_native_topics_to_collision_and_retained_costmap_release_on_visible_vacancy():
    """Native subscriptions and all three products at controlled capture times."""
    import time
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import PointCloud2
    from nav_msgs.msg import OccupancyGrid

    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"], domain_id=83)
    node, source = DepthObstacles(), Node("vacancy_test_source")
    executor = SingleThreadedExecutor()
    try:
        optical = TransformStamped()
        # Camera optical z -> chassis x; optical x -> -y; optical y -> -z.
        q = optical.transform.rotation
        q.w, q.x, q.y, q.z = .5, -.5, .5, -.5
        odom = TransformStamped()
        odom.transform.rotation.w = 1.
        odom.transform.translation.y = .42
        node.tf = Mock()
        node.tf.lookup_transform.side_effect = lambda target, child, stamp: odom if target == "odom" else optical
        executor.add_node(node)
        executor.add_node(source)
        rgbd = source.create_publisher(Image, "/camera/camera/depth/image_rect_raw", qos_profile_sensor_data)
        intr = source.create_publisher(CameraInfo, "/camera/camera/depth/camera_info", qos_profile_sensor_data)
        clock = source.create_publisher(Clock, "/clock", 1)
        collision, retained, support = [], [], []
        source.create_subscription(PointCloud2, "/depth/obstacles", collision.append, 5)
        source.create_subscription(PointCloud2, "/depth/objects", retained.append,
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        source.create_subscription(OccupancyGrid, "/depth/floor_support", support.append, 1)
        def spin_for(seconds, done=lambda: False):
            until = time.monotonic()+seconds
            while time.monotonic() < until and not done():
                executor.spin_once(timeout_sec=.01)
        def connected():
            return (rgbd.get_subscription_count() and intr.get_subscription_count() and
                    node.pub_objects.get_subscription_count() and node.pub_obs.get_subscription_count() and
                    node.pub_patch.get_subscription_count() and clock.get_subscription_count() == 2)
        spin_for(3., connected)
        assert connected()
        capture_ns = 10_000_000_000
        def send(z):
            nonlocal capture_ns
            # Wall scheduling must not create a camera gap, reset consecutive
            # confirmation or expire a capture while DDS delivers its products.
            spin_for(node.period)
            capture_ns += 130_000_000
            stamp = Time(nanoseconds=capture_ns).to_msg()
            clock.publish(Clock(clock=stamp))
            def clock_received():
                return (node.get_clock().now().nanoseconds == capture_ns and
                        source.get_clock().now().nanoseconds == capture_ns)
            spin_for(3., clock_received)
            assert clock_received()
            height, width = 48, 80
            depth = np.zeros((height,width), dtype="<u2")
            if z == 1200:
                depth[15:24,29:52] = z
            else:
                depth.fill(z)
            header = Header(frame_id="camera_depth_optical_frame", stamp=stamp)
            image = Image(header=header, height=height, width=width, encoding="16UC1", step=width*2, data=depth.tobytes())
            calibration = CameraInfo(header=header, height=height, width=width)
            calibration.k = [65.,0.,39.5,0.,65.,23.5,0.,0.,1.]
            intr.publish(calibration)
            rgbd.publish(image)
            def delivered():
                return (collision and support and collision[-1].header.stamp == stamp and
                        support[-1].header.stamp == stamp)
            spin_for(3., delivered)
            assert delivered(), (capture_ns, node.error)
        def points(cloud):
            return np.frombuffer(cloud.data, dtype="<f4").reshape(-1,3)

        for _ in range(5):
            send(1200)
        near = lambda cloud: points(cloud)[abs(points(cloud)[:,0]-1.2) < .06]
        spin_for(3., lambda: retained and len(near(retained[-1])))
        assert collision and retained and support
        assert len(near(collision[-1])) and len(near(retained[-1]))
        assert retained[-1].header.frame_id == "odom" and collision[-1].header.frame_id == "base_link"
        assert near(retained[-1])[:,1].mean() > near(collision[-1])[:,1].mean()+.30
        for _ in range(3):
            send(0)
        assert not collision[-1].width and len(near(retained[-1]))
        assert all(c == -1 for c in support[-1].data)
        for _ in range(5):
            send(2200)
        spin_for(3., lambda: retained and not len(near(retained[-1])))
        assert not len(near(retained[-1])) and not len(near(collision[-1]))
        assert 0 not in support[-1].data  # a wall behind a former object supplied no floor
    finally:
        executor.shutdown()
        source.destroy_node()
        node.destroy_node()
        rclpy.shutdown()
