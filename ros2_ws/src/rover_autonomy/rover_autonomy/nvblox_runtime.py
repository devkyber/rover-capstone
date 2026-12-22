"""Probe optional NVIDIA mapping dependencies without importing ROS or CuPy."""
import ctypes
import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_prefix


def unavailable_reason():
    """Return a diagnostic if this process cannot start the GPU mapper."""
    try:
        prefix = Path(get_package_prefix("nvblox_ros"))
    except PackageNotFoundError:
        return "nvblox_ros is missing from the sourced ROS environment"
    if not os.access(prefix / "lib/nvblox_ros/nvblox_node", os.X_OK):
        return "nvblox_node is missing or is not executable"
    try:
        driver = ctypes.CDLL("libcuda.so.1")
        if driver.cuInit(0) == 0:
            count = ctypes.c_int()
            if driver.cuDeviceGetCount(ctypes.byref(count)) == 0 and count.value > 0:
                return None
    except (OSError, AttributeError):
        pass
    return "CUDA driver or a visible CUDA device is unavailable"
