import importlib.util
from pathlib import Path

import numpy as np
import pytest

from rover_autonomy.ess_stereo import HEIGHT, WIDTH, calibration, metric_depth


@pytest.fixture
def ess_tools(monkeypatch):
    tools = Path(__file__).resolve().parents[4] / "tools"
    if not (tools / "d455_depth_agreement.py").is_file():
        pytest.skip("repository tool tools/d455_depth_agreement.py is absent")
    monkeypatch.syspath_prepend(str(tools))
    return tools


def projections(width=640):
    left = np.array([[400., 0, width/2 - 0.5, 0], [0, 400, 239.5, 0], [0, 0, 1, 0]])
    right = left.copy()
    right[0, 3] = -38.
    return left, right


@pytest.mark.parametrize("width, expected", [(640, (0, 48, 640, 384)), (848, (24, 0, 800, 480))])
def test_crop_and_depth_follow_real_camera_projection(width, expected):
    left, right = projections(width)
    pair = calibration(width, 480, left, right)
    assert pair.crop == expected
    assert pair.left[0, 2] == pytest.approx((WIDTH-1)/2)
    assert pair.left[1, 2] == pytest.approx((HEIGHT-1)/2)
    assert pair.baseline == pytest.approx(0.095)
    assert -pair.right[0, 3] / pair.right[0, 0] == pytest.approx(pair.baseline)
    pixels = np.full((HEIGHT, WIDTH), pair.left[0, 0]*pair.baseline/1.25, dtype=np.float32)
    pixels[5, 2:6] = [-1, 0, np.nan, np.inf]
    metres = metric_depth(pixels, pair, pair.left[0, 0], -pair.baseline, 0, 120, (2, 4, WIDTH-4, HEIGHT-8))
    assert np.isnan(metres[:4]).all() and np.isnan(metres[5, 2:6]).all()
    np.testing.assert_allclose(metres[np.isfinite(metres)], 1.25)
    with pytest.raises(ValueError):
        metric_depth(pixels, pair, left[0, 0], pair.baseline)
    with pytest.raises(ValueError):
        calibration(width, 480, right, left)


def test_padded_mono_ir_and_matching_camera_headers():
    pytest.importorskip("cv2")
    pytest.importorskip("stereo_msgs")
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Header
    from rover_autonomy.ess_node import fresh, read_pair
    left, right = projections()
    frames = []
    for side, projection, value in (("left", left, 31), ("right", right, 63)):
        header = Header(frame_id=side)
        header.stamp.sec = 12
        padded = np.full((480, 644), value, np.uint8)
        padded[:, 640:] = 255
        msg = Image(header=header, width=640, height=480, encoding="mono8", step=644, data=padded.tobytes())
        info = CameraInfo(header=Header(frame_id="left", stamp=header.stamp), width=640, height=480)
        info.r, info.p = np.eye(3).ravel(), projection.ravel()
        frames.append((msg, info))
    pair, inputs = read_pair(frames[0][0], frames[1][0], frames[0][1], frames[1][1])
    assert (inputs[0][0].header.frame_id, inputs[1][0].header.frame_id) == ("left", "right")
    for (img, info), value in zip(inputs, [31, 63]):
        assert np.all(np.frombuffer(img.data, np.uint8) == value)
        assert img.width == info.width == WIDTH and img.height == info.height == HEIGHT
        assert info.header == img.header
    assert fresh(12_200_000_000, 12_000_000_000)
    assert not fresh(12_350_000_000, 12_000_000_000)
    frames[1][1].header.stamp.nanosec = 11
    with pytest.raises(ValueError):
        read_pair(frames[0][0], frames[1][0], frames[0][1], frames[1][1])


def test_comparison_uses_exact_capture_stamps_and_can_only_add_swept_hazards(ess_tools):
    if not (ess_tools / "compare_ess_bag.py").is_file():
        pytest.skip("repository tool tools/compare_ess_bag.py is absent")
    from compare_ess_bag import compare

    patch = np.full((6, 5), -1, np.int8), .2, -.3, .1
    native = {100: (200, (0, 9)), 101: (210, (0, 9)), 102: (220, (1, 9))}
    ess = {100: (6, 9), 101: (9, 9), 103: (3, 9)}
    marks = {100: ("base", np.array([[.55, 0.]])), 101: ("base", np.array([[.25, 0.]]))}
    result = compare(native, ess, marks, {t: ("base", patch) for t in native},
                     [(198, (.3, 0., 0.))], [], (.2, .2))
    assert result["exact_capture_pairs"] == result["exact_geometry_pairs"] == 2
    assert result["additional_hypothetical_stops"] == 1
    assert result["command_transitions"] == {"unknown_to_hazard": 2}
    assert result["additional_hazard_cell_frames"] == 2  # only the near mark forces zero


def test_disparity_callback_requires_recent_matching_calibration_and_only_publishes_marks():
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("stereo_msgs")
    pytest.importorskip("cv2")
    from unittest.mock import Mock
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import Image
    from std_msgs.msg import Header
    from stereo_msgs.msg import DisparityImage
    from rover_autonomy.ess_node import EssStereo, rectified_info
    rclpy.init(args=[])
    node = None
    try:
        node = EssStereo()
        topics = {p.topic_name for p in node.publishers}
        assert "/depth/ess/obstacles" in topics
        assert not topics & {"/tf_static", "/depth/floor", "/depth/clear", "/depth/floor_support", "/depth/objects"}
        clock = node.get_clock().now()
        header = Header(frame_id="infra1_optical", stamp=clock.to_msg())
        pair = calibration(640, 480, *projections())
        info = rectified_info(header, pair.left)
        pixels = np.full((HEIGHT, WIDTH), -1., dtype="<f4")
        # NITROS sets the outer frame_id after copying the inner header.
        msg = DisparityImage(header=header, f=pair.left[0, 0], t=-pair.baseline,
                             image=Image(header=Header(stamp=header.stamp), width=WIDTH, height=HEIGHT,
                                         step=WIDTH*4, encoding="32FC1", data=pixels.tobytes()))
        node.info, node.depth, node.marks = Mock(), Mock(), Mock()
        node.tf = Mock()
        pose = TransformStamped()
        pose.transform.rotation.w = 1.0
        node.tf.lookup_transform.return_value = pose
        node._disparity(msg)
        node.depth.publish.assert_not_called()
        node.pending[clock.nanoseconds] = (pair, info)
        node._disparity(msg)
        result = node.depth.publish.call_args.args[0]
        assert result.header == header and np.isnan(np.frombuffer(result.data, "<f4")).all()
        mark = node.marks.publish.call_args.args[0]
        assert mark.width == 0 and mark.header.stamp == header.stamp and mark.header.frame_id == "base_link"
        node.pending[clock.nanoseconds] = (pair, info)
        node._disparity(msg)
        assert node.marks.publish.call_count == 1
    finally:
        if node:
            node.destroy_node()
        rclpy.shutdown()


def test_ess_geometry_waits_for_stamped_odom_and_confirms_only_world_fixed_points(monkeypatch):
    pytest.importorskip("stereo_msgs")
    pytest.importorskip("rclpy")
    from collections import deque
    from types import SimpleNamespace
    from unittest.mock import Mock
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from std_msgs.msg import Header
    from tf2_ros import TransformException
    from rover_autonomy import ess_node
    from rover_autonomy.depth_filter import DepthConfig
    from rover_autonomy.depth_pipeline import ConsecutiveSurfaces
    from rover_autonomy.elevation import RollingElevation

    node = SimpleNamespace(captures=deque(maxlen=3), base="base", odom="odom", tf=Mock(),
                           surfaces=ConsecutiveSurfaces(3,.05), elevation=RollingElevation(),
                           cfg=DepthConfig(mark_drops=False), marks=Mock(), get_clock=Mock())
    points = np.array([[.82, .02, .01], [.82, -.42, .01]])
    offsets = {}
    def lookup(target, source, stamp):
        if target == "odom" and stamp.nanoseconds not in offsets:
            raise TransformException("no capture-time odometry")
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        if target == "odom":
            assert source == "base"
            pose.transform.translation.x = offsets[stamp.nanoseconds]
        else:
            assert (target, source) == ("base","left")
        return pose
    node.tf.lookup_transform.side_effect = lookup
    def process(image, intr, rotation, origin, cfg, evidence, *, odom_pose, elevation, stamp_s):
        assert elevation is node.elevation and not cfg.mark_drops
        measured = points.copy()
        measured[0, 0] -= odom_pose[1][0]  # static object observed as the vehicle moves
        evidence["obstacle_points_base"] = measured
    monkeypatch.setattr(ess_node, "process", process)
    for i in range(3):
        ns = 2_000_000_000 + 130_000_000*i
        stamp = Time(nanoseconds=ns)
        node.get_clock.return_value.now.return_value = stamp
        node.captures.append((Header(frame_id="left", stamp=stamp.to_msg()), None, None))
        ess_node.EssStereo._drain(node)
        assert len(node.captures) == 1 and node.marks.publish.call_count == i
        offsets[ns] = .18*i
        ess_node.EssStereo._drain(node)
        cloud = node.marks.publish.call_args.args[0]
        assert cloud.header.frame_id == "base" and cloud.header.stamp == stamp.to_msg()
        assert cloud.width == int(i == 2)
    assert np.frombuffer(cloud.data, dtype="<f4")[1] > 0  # the camera-fixed phantom was rejected

    # Missing odometry until expiry breaks the consecutive witness history.
    node.captures.append((Header(frame_id="left", stamp=stamp.to_msg()), None, None))
    node.get_clock.return_value.now.return_value = Time(nanoseconds=ns+350_000_000)
    ess_node.EssStereo._drain(node)
    assert not node.captures and not node.surfaces.history


def test_optional_launch_requires_model_and_resolves_light_ess(monkeypatch, tmp_path):
    pytest.importorskip("launch_ros")
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from unittest.mock import patch
    src = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location("ess_launch", src / "rover_autonomy/launch/ess.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "get_package_share_directory", lambda package: str(src / package))
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    with pytest.raises(RuntimeError, match="ess_engine_file"):
        module._nodes(context)
    path = tmp_path / "light_ess.engine"
    path.touch()
    context.launch_configurations.update(ess_engine_file=str(path), use_sim_time="true")
    with patch.object(module, "ComposableNode", wraps=module.ComposableNode) as component:
        nodes = module._nodes(context)
    assert len(nodes) == 2
    options = component.call_args.kwargs
    assert options["namespace"] == "depth/ess" and options["plugin"].endswith("::ESSDisparityNode")
    assert options["parameters"][1] == {"engine_file_path": str(path), "input_layer_width": WIDTH,
                                        "input_layer_height": HEIGHT, "image_type": "RGB_U8", "threshold": .4}
    context.launch_configurations["ess_confidence"] = "0"
    with pytest.raises(ValueError, match="ess_confidence"):
        module._nodes(context)


def test_common_view_uses_static_baseline_and_nearest_surface(ess_tools):
    from types import SimpleNamespace
    from d455_depth_agreement import Camera, agreement, paired_depth, record_static
    def transform(child, position):
        return SimpleNamespace(child_frame_id=child, header=SimpleNamespace(frame_id="camera"),
                               transform=SimpleNamespace(translation=SimpleNamespace(x=position, y=0., z=0.),
                                                         rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    def image(frame, data, encoding):
        return SimpleNamespace(header=SimpleNamespace(frame_id=frame), width=5, height=3, data=data.tobytes(),
                               step=5*data.dtype.itemsize, encoding=encoding, is_bigendian=False)
    native = Camera("native", 5, 3, 4., 4., 2., 1.)
    ess = native._replace(frame="left_ir")
    fixed = {}
    record_static(fixed, SimpleNamespace(transforms=[transform("native", .5), transform("left_ir", 0.)]))
    d4 = np.zeros((3, 5), dtype="<u2")
    d4[1, :3] = [1000, 2000, 2000]
    estimated = np.full((3, 5), np.nan, dtype="<f4")
    estimated[1, 2:4] = [1.1, 2.25]
    a, b = image("native", d4, "16UC1"), image("left_ir", estimated, "32FC1")
    def pairs():
        return paired_depth([(1, a), (4, a)], [(2, b), (4, b), (5, b)])
    result = agreement(pairs(), {4: native}, {4: ess}, fixed, 1., 3., .001)
    assert result["calibrated_capture_pairs"] == 1
    assert result["common_view_pixel_frames"] == 9
    assert result["paired_error_samples"] == 2
    assert result["joint_valid_fraction"] == pytest.approx(2/9)
    assert result["absolute_optical_z_error_mm_median"] == 175.
    assert result["absolute_optical_z_error_mm_p95"] == 242.5
    missing = agreement(pairs(), {4: native}, {4: ess}, {}, 1., 3., .001)
    assert missing["absolute_optical_z_error_mm_median"] is None
    assert missing["skipped_pairs"] == {"missing_or_conflicting_static_extrinsics": 1}
    wrong_stamp = agreement(pairs(), {3: native}, {4: ess}, fixed, 1., 3., .001)
    assert wrong_stamp["skipped_pairs"] == {"missing_or_invalid_capture_calibration": 1}
    record_static(fixed, SimpleNamespace(transforms=[transform("native", .4)]))
    assert agreement(pairs(), {4: native}, {4: ess}, fixed, 1., 3., .001)["skipped_pairs"] == missing["skipped_pairs"]
