"""Validated, rover-local sensor calibration artifacts shared with offline tools."""
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

CALIBRATION_DIR = Path("~/rover-capstone/private/calibration")
MAG_FILE = "mpu9250_mag.yaml"
D455_FILE = "d455_gyro.yaml"
MAG_TOPIC = "/imu/mpu/mag"
MPU_TOPIC = "/imu/mpu/data_raw"
D455_TOPIC = "/camera/camera/imu"


def _array(data, key, shape):
    values = np.asarray(data[key], dtype=float)
    if values.shape != shape or not np.isfinite(values).all():
        raise ValueError(f"invalid {key}")
    return values


def _header(data, sensor):
    if not isinstance(data, dict) or data.get("version") != 1 or data.get("sensor") != sensor:
        raise ValueError(f"expected version 1 {sensor} calibration")
    frame = data.get("frame_id")
    if not isinstance(frame, str) or not frame.strip():
        raise ValueError("missing sensor frame_id")
    return frame


@dataclass(frozen=True)
class MagCalibration:
    frame_id: str
    offset: np.ndarray
    correction: np.ndarray
    field: float

    @classmethod
    def from_data(cls, data):
        frame = _header(data, "mpu9250_mag")
        offset = _array(data, "offset_uT", (3,))
        correction = _array(data, "soft_iron", (3, 3))
        field = float(data["field_uT"])
        if not np.allclose(correction, correction.T):
            raise ValueError("soft_iron must be symmetric")
        eigenvalues = np.linalg.eigvalsh(correction)
        if not (0.1 <= eigenvalues[0] <= eigenvalues[-1] <= 10 and 10 <= field <= 100):
            raise ValueError("implausible magnetic calibration")
        return cls(frame, offset, correction, field)

    def correct(self, raw):
        return self.correction @ (np.asarray(raw, float) - self.offset)


@dataclass(frozen=True)
class D455Calibration:
    frame_id: str
    mpu_frame_id: str
    bias: np.ndarray
    sigma: np.ndarray
    rotation: np.ndarray  # MPU sensor axes <- D455 IMU message axes

    @classmethod
    def from_data(cls, data):
        frame = _header(data, "d455_gyro")
        mpu_frame = data.get("mpu_frame_id")
        if not isinstance(mpu_frame, str) or not mpu_frame.strip():
            raise ValueError("missing mpu_frame_id")
        bias = _array(data, "bias_rad_s", (3,))
        sigma = _array(data, "sample_sigma_rad_s", (3,))
        rotation = _array(data, "mpu_from_d455", (3, 3))
        if np.any(sigma <= 0) or np.any(sigma > 0.05) or np.linalg.norm(bias) > 0.2:
            raise ValueError("implausible gyro bias or noise")
        if not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-5) or np.linalg.det(rotation) < 0:
            raise ValueError("mpu_from_d455 must be a proper rotation")
        return cls(frame, mpu_frame, bias, sigma, rotation)


def load_calibration(path, calibration_type):
    """Return the artifact and a reason suitable for estimator diagnostics."""
    try:
        with path.expanduser().open(encoding="utf-8") as stream:
            return calibration_type.from_data(yaml.safe_load(stream)), "loaded"
    except FileNotFoundError:
        return None, "missing"
    except (OSError, ValueError, TypeError, OverflowError, KeyError, yaml.YAMLError, np.linalg.LinAlgError) as exc:
        return None, f"invalid: {exc}"
