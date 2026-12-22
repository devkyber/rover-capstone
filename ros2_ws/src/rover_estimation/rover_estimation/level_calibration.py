"""Fit the MPU mount offline from known-level, stationary MCAP intervals."""
import argparse
import json
from pathlib import Path
from struct import error as StructError

import numpy as np

from .eskf import GRAVITY, quat_from_rpy, quat_to_rot


def _center(means):
    return (means.min(axis=0) + means.max(axis=0)) / 2


def fit_level(upright, inverted, yaw_deg, existing_bias=None):
    """Return sensor-axis bias, sensor-to-chassis RPY and per-capture tilt errors."""
    upright = np.asarray(upright, dtype=float).reshape(-1, 3)
    inverted = np.asarray(inverted, dtype=float).reshape(-1, 3)
    yaw_deg = float(yaw_deg)
    if not len(upright) or not np.isfinite(yaw_deg) or not np.isfinite(np.r_[upright, inverted]).all():
        raise ValueError("expected a finite mount yaw and finite still captures including upright")
    if len(inverted):
        bias = (_center(upright) + _center(inverted)) / 2
    elif existing_bias is not None:
        bias = np.asarray(existing_bias, dtype=float)
    else:
        raise ValueError("an inverted capture is needed to separate tilt from accelerometer bias")
    if bias.shape != (3,) or not np.isfinite(bias).all():
        raise ValueError("expected three finite sensor-axis accelerometer offsets")

    # Both settled faces see the same gravity in opposite directions.
    forces = np.r_[upright - bias, bias - inverted]
    if np.any(forces[:, 2] < 0.85 * GRAVITY) or np.any(
            np.abs(np.linalg.norm(forces, axis=1) - GRAVITY) > 0.5):
        raise ValueError("capture face or specific force disagrees with the chip-up mount")
    x, y, z = _center(forces)
    rpy = np.array([np.degrees(np.arctan2(y, z)), np.degrees(np.arctan2(-x, np.hypot(y, z))), yaw_deg])
    x, y, z = (quat_to_rot(quat_from_rpy(*np.radians(rpy))) @ forces.T)
    residual = np.degrees(np.array([np.arctan2(y, z), np.arctan2(-x, np.hypot(y, z))]).T)
    return bias, rpy, residual


def capture_mean(path, start, end):
    """Recover the sensor reading before the offset logged by the MPU driver."""
    from mcap.reader import NonSeekingReader
    from mcap_ros2.decoder import DecoderFactory

    if not (0 <= start <= end - 1):
        raise ValueError("each capture needs at least one second")
    imu, wheel, status = "/imu/mpu/data_raw", "/rover/wheel_states", "/imu/mpu/status"
    samples, speeds, biases, frames = [], [], set(), set()
    t0 = None
    with path.open("rb") as f:
        reader = NonSeekingReader(f, decoder_factories=[DecoderFactory()])
        try:
            for _, channel, _, msg in reader.iter_decoded_messages(
                    topics=[imu, wheel, status], log_time_order=False):
                if channel.topic == status:
                    data = json.loads(msg.data)
                    if data.get("ok"):
                        biases.add(tuple(data.get("accel_bias_mps2", [0., 0., 0.])))
                    continue
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if t0 is None and channel.topic == imu:
                    t0 = stamp
                if t0 is None or not start <= stamp - t0 < end:
                    continue
                if channel.topic == wheel:
                    if len(msg.wheels) == 4:
                        speeds.append((stamp - t0, max(abs(w.wheel_rate) for w in msg.wheels)))
                else:
                    a, g = msg.linear_acceleration, msg.angular_velocity
                    samples.append((stamp - t0, a.x, a.y, a.z, g.x, g.y, g.z))
                    frames.add(msg.header.frame_id)
        except (EOFError, StructError):
            # An interrupted recorder can leave a short trailer after complete chunks.
            if f.tell() != path.stat().st_size:
                raise
    if len(biases) != 1 or len(frames) != 1:
        raise ValueError(f"{path}: need one MPU frame and one applied bias from driver status")
    if len(samples) < 30 * (end - start) or len(speeds) < 10 * (end - start):
        raise ValueError(f"{path}: incomplete MPU or wheel capture")
    t, *vectors = np.asarray(samples).T
    wt, rates = np.asarray(speeds).T
    if any(np.diff(np.r_[start, np.sort(stamps), end]).max() > 0.5 for stamps in (t, wt)):
        raise ValueError(f"{path}: MPU or wheel capture gap exceeds 0.5 s")
    accel, gyro = np.asarray(vectors[:3]), np.asarray(vectors[3:])
    if (not np.isfinite(vectors).all() or not np.isfinite(rates).all() or rates.max() >= 0.05
            or accel.std(axis=1).max() >= 0.15 or gyro.std(axis=1).max() >= np.radians(.5)
            or np.linalg.norm(gyro.mean(axis=1)) >= np.radians(10)):
        raise ValueError(f"{path}: capture moved or was disturbed")
    return accel.mean(axis=1) + next(iter(biases))


def main():
    import yaml

    parser = argparse.ArgumentParser(description=__doc__)
    for face in ("upright", "inverted"):
        parser.add_argument(f"--{face}", nargs=3, action="append", required=face == "upright",
                            metavar=("MCAP", "START_S", "END_S"), default=[],
                            help="interval in seconds from the first MPU sample, repeatable")
    parser.add_argument("--estimation-config", type=Path, required=True, help="reads the measured mount yaw")
    parser.add_argument("--reuse-bias", type=Path, help="MPU bias JSON for a mount-only refit on the same sensor")
    args = parser.parse_args()
    if bool(args.inverted) == bool(args.reuse_bias):
        parser.error("provide either inverted captures or an existing bias")
    try:
        params = yaml.safe_load(args.estimation_config.read_text(encoding="utf-8"))["estimator"]["ros__parameters"]
        yaw = params["imu_rpy_deg"][2]
        existing = None
        if args.reuse_bias:
            existing = json.loads(args.reuse_bias.read_text(encoding="utf-8"))["accel_bias_mps2"]
        upright, inverted = ([capture_mean(Path(p), float(lo), float(hi)) for p, lo, hi in group]
                             for group in (args.upright, args.inverted))
        bias, rpy, residual = fit_level(upright, inverted, yaw, existing)
    except (ValueError, OSError, KeyError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    print(json.dumps({"accel_bias_mps2": bias.round(5).tolist(), "imu_rpy_deg": rpy.round(3).tolist(),
                      "capture_roll_pitch_deg": residual.round(3).tolist()}, indent=2))


if __name__ == "__main__":
    main()
