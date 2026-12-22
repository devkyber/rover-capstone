"""Read the fields used by the estimator from a Humble sensor_msgs/Imu."""
from struct import Struct


# CDR offsets are relative to the payload after the four-byte encapsulation.
# Header is Time (int32, uint32), then a length-prefixed string including NUL.
_CDR = {
    b"\x00\x00": (Struct(">iII"), Struct(">104x3d72x3d")),
    b"\x00\x01": (Struct("<iII"), Struct("<104x3d72x3d")),
}


def imu_sample(data):
    """Return capture time, gyro, acceleration and frame ID, or None for unsupported CDR."""
    layout = _CDR.get(data[:2])
    if layout is None:
        return None
    header, vectors = layout
    if len(data) < 4 + header.size:
        return None
    sec, nanosec, name_size = header.unpack_from(data, 4)
    name_end = 4 + header.size + name_size
    offset = 4 + ((header.size + name_size + 7) & ~7)
    # Skip the quaternion (32 B), its covariance (72 B), and the gyro
    # covariance (72 B). The trailing acceleration covariance is also unused.
    if not name_size or len(data) < offset + vectors.size + 72 or data[name_end - 1] != 0:
        return None
    try:
        frame_id = data[4 + header.size:name_end - 1].decode("utf-8")
    except UnicodeDecodeError:
        return None
    values = vectors.unpack_from(data, offset)
    return sec + nanosec * 1e-9, values[:3], values[3:], frame_id
