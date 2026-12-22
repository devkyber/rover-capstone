"""Return a strided NumPy view of a ROS depth payload, including row padding."""
import numpy as np


def native_depth(data, width, height, step, encoding, big_endian, metres_per_count):
    types = {"16UC1": "u2", "32FC1": "f4"}
    if encoding not in types:
        raise ValueError(f"unsupported encoding {encoding}")
    dtype = np.dtype((">" if big_endian else "<") + types[encoding])
    if width <= 0 or height <= 0 or step < width*dtype.itemsize or len(data) < height*step:
        raise ValueError("invalid depth image size or row stride")
    view = np.ndarray((height, width), dtype=dtype, buffer=data, strides=(step, dtype.itemsize))
    return view, metres_per_count if encoding == "16UC1" else 1.0
