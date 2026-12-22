from unittest.mock import Mock

import numpy as np
import pytest

pytest.importorskip("rclpy")
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from rover_autonomy.rgb_edges_node import RgbEdges


@pytest.mark.parametrize("order", ["rgb_info_depth", "depth_rgb_info", "info_depth_rgb"])
def test_registration_independent_of_dds_arrival_order(order):
    image = np.zeros((12, 20, 3), np.uint8)
    image[:, 10:, 1] = 160
    stamp = Time(sec=120)
    header = Header(stamp=stamp, frame_id="color")
    rgb = Image(header=header, width=20, height=12, encoding="rgb8", step=60, data=image.tobytes())
    info = CameraInfo(header=header, width=20, height=12, distortion_model="plumb_bob",
                      d=[0.]*5, k=[10., 0., 10., 0., 10., 6., 0., 0., 1.])
    native = Image(header=Header(stamp=stamp, frame_id="depth"))
    tf, late = Mock(), Mock()
    transform = TransformStamped()
    transform.transform.rotation.w = 1.
    tf.lookup_transform.return_value = transform
    rgbd = RgbEdges(Mock(), tf, late)
    base = np.array([[.001, .001, 1.], [.012, .002, 1.]])
    for item in order.split("_"):
        if item == "rgb":
            rgbd._receive(rgbd.images, rgb)
        elif item == "info":
            rgbd._receive(rgbd.infos, info)
        else:
            immediate = rgbd.confirm(native, base, np.eye(3), np.zeros(3), .05)
    cells = late.call_args.args[1] if late.called else immediate
    np.testing.assert_allclose(cells, [[.025, .025]])
    assert bool(len(immediate)) != late.called
    assert rgbd.pending is None
