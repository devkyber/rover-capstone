import struct

import pytest

from rover_estimation.imu_cdr import imu_sample


@pytest.mark.parametrize("order,encoding", [("<", b"\x00\x01"), (">", b"\x00\x00")])
@pytest.mark.parametrize("frame", [b"", b"imu_link", b"imu/offset/frame"])
def test_imu_cdr_alignment_and_field_offsets(order, encoding, frame):
    header = struct.pack(order + "iII", -3, 42, len(frame) + 1) + frame + b"\0"
    header += b"\0" * (-len(header) % 8)
    values = (9.,) * 13 + (1.2, 2.3, 3.4) + (8.,) * 9 + (-4.5, -5.6, -6.7) + (7.,) * 9
    data = encoding + b"\0\0" + header + struct.pack(order + "37d", *values)
    assert imu_sample(data) == (-3 + 42e-9, (1.2, 2.3, 3.4), (-4.5, -5.6, -6.7), frame.decode())
    assert imu_sample(data[:-9]) is None
    assert imu_sample(b"\0\x07" + data[2:]) is None


def test_matches_rclpy_serialization():
    pytest.importorskip("rclpy")
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Imu

    msg = Imu()
    msg.header.stamp.sec = 21
    msg.header.stamp.nanosec = 234
    msg.header.frame_id = "mpu_link"
    msg.angular_velocity.z = .3
    msg.linear_acceleration.y = 9.80665
    data = serialize_message(msg)
    assert imu_sample(data) == (21 + 234e-9, (0., 0., .3), (0., 9.80665, 0.), "mpu_link")
