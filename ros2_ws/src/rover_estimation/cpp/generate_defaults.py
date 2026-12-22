"""Make C++ defaults from the Python reference's tuning dataclasses."""
from dataclasses import fields
import json
from pathlib import Path
import sys

from rover_core.flip import FlipConfig
from rover_estimation.eskf import GRAVITY
from rover_estimation.estimator import EstimatorConfig
from rover_estimation.imu_calibration import CALIBRATION_DIR, D455_FILE, D455_TOPIC, MAG_FILE, MAG_TOPIC, MPU_TOPIC
from rover_estimation.lidar_odometry import LidarOdomConfig


def declaration(config):
    lines = [f"struct {type(config).__name__}", "{"]
    for field in fields(config):
        value = getattr(config, field.name)
        kind = type(value)
        literal = {bool: lambda: str(value).lower(), int: lambda: str(value),
                   float: lambda: repr(value)}
        ctype = "double" if kind is float else kind.__name__
        default = f" = {literal[kind]()}" if kind in literal else ""
        lines.append(f"  {ctype} {field.name}{default};")
    return "\n".join([*lines, "};"])


if __name__ == "__main__":
    configs = (FlipConfig(), LidarOdomConfig(), EstimatorConfig())
    calibration = {
        "calibration_dir": CALIBRATION_DIR.as_posix(),
        "mag_file": MAG_FILE,
        "d455_file": D455_FILE,
        "mag_topic": MAG_TOPIC,
        "mpu_topic": MPU_TOPIC,
        "d455_topic": D455_TOPIC,
    }
    Path(sys.argv[1]).write_text(
        "#pragma once\n\nnamespace rover_estimation\n{\n"
        f"inline constexpr double gravity_mps2 = {GRAVITY!r};\n\n"
        + "".join(f"inline constexpr char {key}[] = {json.dumps(value)};\n"
                  for key, value in calibration.items()) + "\n"
        + "\n\n".join(map(declaration, configs)) + "\n}\n", encoding="utf-8")
