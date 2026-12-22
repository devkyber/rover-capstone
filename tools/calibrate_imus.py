# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard"]
# ///
"""Fit mounted MPU magnetic and D455 gyro calibrations from ROS 2 MCAP bags."""
import argparse
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile

from mcap.exceptions import McapError
from mcap_ros2.reader import read_ros2_messages
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_estimation"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_core"))
from rover_estimation.eskf import quat_from_rpy, quat_to_rot
from rover_estimation.estimator import EstimatorConfig
from rover_estimation.imu_calibration import (
    CALIBRATION_DIR, D455_FILE, D455_TOPIC, MAG_FILE, MAG_TOPIC, MPU_TOPIC,
    D455Calibration, MagCalibration,
)


def vector(v):
    return v.x, v.y, v.z


def read_capture(path, topics):
    if (path / "bag").is_dir():
        path = path / "bag"
    files = [path] if path.is_file() else sorted(path.glob("*.mcap"))
    if not files:
        raise ValueError(f"{path}: no MCAP files")
    samples = {topic: {} for topic in topics}
    frames = {}
    for file in files:
        for record in read_ros2_messages(str(file), topics=topics):
            topic, msg = record.channel.topic, record.ros_msg
            stamp = msg.header.stamp
            t = stamp.sec * 10**9 + stamp.nanosec
            frame = msg.header.frame_id
            if not frame or t <= 0:
                continue
            if frames.setdefault(topic, frame) != frame:
                raise ValueError(f"{path}: {topic} changes frame_id")
            if topic == MAG_TOPIC:
                sample = tuple(x * 1e6 for x in vector(msg.magnetic_field))
            else:
                if msg.angular_velocity_covariance[0] == -1:
                    continue
                sample = (*vector(msg.angular_velocity), *vector(msg.linear_acceleration))
            if np.isfinite(sample).all():
                if t in samples[topic] and samples[topic][t] != sample:
                    raise ValueError(f"{path}: {topic} has conflicting duplicate header stamps")
                samples[topic][t] = sample
    result = {}
    for topic, series in samples.items():
        if len(series) < 2:
            raise ValueError(f"{path}: no usable {topic}")
        stamps = sorted(series)
        result[topic] = (np.array(stamps, dtype=np.int64), np.array([series[t] for t in stamps]), frames[topic])
    return result


def interpolate(query, stamps, values, max_distance_s):
    """Interpolate only over a bracket close to the query on both sides."""
    j = np.clip(np.searchsorted(stamps, query, side="right"), 1, len(stamps) - 1)
    before, after = query - stamps[j - 1], stamps[j] - query
    valid = (np.minimum(before, after) >= 0) & (np.maximum(before, after) <= max_distance_s * 1e9)
    ratio = before[valid] / (before[valid] + after[valid])
    return valid, values[j[valid] - 1] + ratio[:, None] * (values[j[valid]] - values[j[valid] - 1])


def _ellipsoid(samples):
    center = np.mean(samples, axis=0)
    scale = np.std(samples - center)
    if scale <= 0:
        raise ValueError("magnetic samples have no span")
    x, y, z = ((samples - center) / scale).T
    terms = np.column_stack((x*x, y*y, z*z, 2*x*y, 2*x*z, 2*y*z, x, y, z))
    p, _, rank, singular = np.linalg.lstsq(terms, np.ones(len(x)), rcond=None)
    if rank != 9 or singular[-1] < 0.01 * singular[0]:
        raise ValueError("magnetic fit needs tilted rotations spanning three axes")
    shape = np.array([[p[0], p[3], p[4]], [p[3], p[1], p[5]], [p[4], p[5], p[2]]])
    eigenvalues = np.linalg.eigvalsh(shape)
    if eigenvalues[0] <= 0:
        raise ValueError("magnetic fit is not a positive ellipsoid. Record tilted rotations spanning three axes")
    offset = np.linalg.solve(shape, -0.5 * p[6:])
    shape /= (1 + offset @ shape @ offset) * scale**2
    eigenvalues, directions = np.linalg.eigh(shape)
    if eigenvalues[-1] / eigenvalues[0] > 25:
        raise ValueError("magnetic distortion or poor rotation coverage")
    # Unit determinant keeps the fitted geometric-mean radius in microtesla.
    field = float(np.prod(eigenvalues) ** (-1/6))
    correction = (directions * (field * np.sqrt(eigenvalues))) @ directions.T
    return center + scale * offset, correction, field


def fit_mag(samples, face_z, frame):
    upright, inverted = face_z > .7, face_z < -.7
    if min(upright.sum(), inverted.sum()) < 100:
        raise ValueError("record at least 100 valid magnetic samples with each face up")
    offset, correction, field = _ellipsoid(samples)
    residual = np.abs(np.linalg.norm((samples - offset) @ correction.T, axis=1) / field - 1)
    keep = residual <= 0.12
    if keep.mean() < 0.90:
        raise ValueError("magnetic field was inconsistent during capture")
    if min((keep & upright).sum(), (keep & inverted).sum()) < 100:
        raise ValueError("need at least 100 inlier magnetic samples with each face up")
    offset, correction, field = _ellipsoid(samples[keep])
    corrected = (samples - offset) @ correction.T / field
    p95 = float(np.quantile(np.abs(np.linalg.norm(corrected, axis=1) - 1), .95))
    if p95 > 0.08 or np.min(np.linalg.eigvalsh(np.cov(corrected[keep].T))) < 0.08:
        raise ValueError("magnetic residual or 3D coverage failed")
    data = {"version": 1, "sensor": "mpu9250_mag", "frame_id": frame,
            "offset_uT": offset.tolist(), "soft_iron": correction.tolist(), "field_uT": field,
            "fit": {"samples": len(samples), "upright_inliers": int((keep & upright).sum()),
                    "inverted_inliers": int((keep & inverted).sum()), "norm_error_p95_fraction": p95}}
    MagCalibration.from_data(data)
    return data


def _stationary(samples, stamps):
    gaps = np.diff(stamps) * 1e-9
    span = (stamps[-1] - stamps[0]) * 1e-9
    if span < 10 or len(samples) < 500:
        raise ValueError("record at least 10 s and 500 samples of stationary IMU data")
    gyro, accel = samples[:, :3], samples[:, 3:]
    if (gyro.std(axis=0).max() > 0.015 or np.linalg.norm(gyro.mean(axis=0)) > .2
            or accel.std(axis=0).max() > .15 or abs(np.linalg.norm(accel.mean(axis=0)) - 9.81) > .7):
        raise ValueError("stationary capture shows motion, vibration or invalid acceleration")
    if gaps.max() > 0.1:
        raise ValueError("stationary IMU contains a gap longer than 100 ms")
    return gyro.mean(axis=0), gyro.std(axis=0, ddof=1), gaps


def _gyro_rotation(camera, mpu):
    u, values, vt = np.linalg.svd(mpu.T @ camera)
    if values[-1] < .08 * values[0]:
        raise ValueError("turn capture needs rotations about all three axes")
    return u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt


def characterize_d455(stationary, turns):
    ts, samples, frame = stationary[D455_TOPIC]
    bias, sigma, gaps = _stationary(samples, ts)
    m_ts, m_samples, mpu_frame = stationary[MPU_TOPIC]
    mpu_bias, _, _ = _stationary(m_samples, m_ts)
    st_match, _ = interpolate(ts, m_ts, m_samples[:, :3], EstimatorConfig().d455_max_age_s)
    c_t, c, c_frame = turns[D455_TOPIC]
    m_t, m, m_frame = turns[MPU_TOPIC]
    if (c_frame, m_frame) != (frame, mpu_frame):
        raise ValueError("IMU frames differ between captures")
    cfg = EstimatorConfig()
    match, primary = interpolate(c_t, m_t, m[:, :3] - mpu_bias, cfg.d455_max_age_s)
    if min(match.mean(), st_match.mean()) < .9:
        raise ValueError("MPU and D455 header stamps overlap poorly or have gaps")
    camera = c[match, :3] - bias
    moving = np.linalg.norm(primary, axis=1) > .15
    camera, primary = camera[moving], primary[moving]
    if len(camera) < 300:
        raise ValueError("record more slow turns about all three axes")
    rotation = _gyro_rotation(camera[::3], primary[::3])
    held_out = np.arange(len(camera)) % 3 != 0
    residual = np.linalg.norm(camera[held_out] @ rotation.T - primary[held_out], axis=1)
    p95 = float(np.quantile(residual, .95))
    if p95 > cfg.d455_max_disagreement / 2:
        raise ValueError("D455 gyro does not agree with the time-matched MPU on validation samples")
    sigma = np.maximum(sigma, 1e-5)  # finite floor for quantized stationary samples
    median_gap = float(np.median(gaps))
    camera_accel = samples[:, 3:]
    accel_offset = camera_accel.mean(axis=0) - rotation.T @ m_samples[:, 3:].mean(axis=0)
    data = {"version": 1, "sensor": "d455_gyro", "frame_id": frame, "mpu_frame_id": mpu_frame,
            "bias_rad_s": bias.tolist(), "sample_sigma_rad_s": sigma.tolist(),
            "mpu_from_d455": rotation.tolist(),
            "characterization": {"stationary_samples": len(ts), "sample_hz": 1 / median_gap,
                                 "gap_p95_ms": float(np.quantile(gaps, .95) * 1000),
                                 "max_gap_ms": float(gaps.max() * 1000),
                                 "white_noise_rad_s_sqrt_hz": (sigma * np.sqrt(median_gap)).tolist(),
                                 "matched_turn_fraction": float(match.mean()),
                                 "validation_samples": len(residual), "agreement_p95_rad_s": p95,
                                 "accel_sample_sigma_m_s2": camera_accel.std(axis=0, ddof=1).tolist(),
                                 "accel_offset_vs_mpu_m_s2": accel_offset.tolist()}}
    D455Calibration.from_data(data)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="sensor", required=True)
    mag = sub.add_parser("mag", help="fit from one upright/inverted and tilted rotation bag")
    mag.add_argument("rotation_bag", type=Path)
    mag.add_argument("--output", type=Path, default=CALIBRATION_DIR / MAG_FILE)
    d455 = sub.add_parser("d455", help="characterize the gyro and fit its rotation to the MPU")
    d455.add_argument("stationary_bag", type=Path)
    d455.add_argument("rotation_bag", type=Path)
    d455.add_argument("--output", type=Path, default=CALIBRATION_DIR / D455_FILE)
    args = parser.parse_args()
    try:
        if args.sensor == "mag":
            capture = read_capture(args.rotation_bag, [MAG_TOPIC, MPU_TOPIC])
            ts, magnetic, frame = capture[MAG_TOPIC]
            imu_t, imu, mpu_frame = capture[MPU_TOPIC]
            if frame != mpu_frame:
                raise ValueError("MPU magnetic and acceleration frames differ")
            match, accel = interpolate(ts, imu_t, imu[:, 3:], .02)
            with (ROOT / "ros2_ws/src/rover_estimation/config/estimation.yaml").open(encoding="utf-8") as f:
                rpy = yaml.safe_load(f)["estimator"]["ros__parameters"]["imu_rpy_deg"]
            chassis = accel @ quat_to_rot(quat_from_rpy(*np.deg2rad(rpy))).T
            magnitude = np.linalg.norm(chassis, axis=1)
            quiet = (magnitude > 8.8) & (magnitude < 10.8)
            data = fit_mag(magnetic[match][quiet], chassis[quiet, 2] / magnitude[quiet], frame)
        else:
            topics = [D455_TOPIC, MPU_TOPIC]
            data = characterize_d455(read_capture(args.stationary_bag, topics),
                                     read_capture(args.rotation_bag, topics))
        output = args.output.expanduser()
        output.parent.mkdir(parents=True, exist_ok=True)
        text = yaml.safe_dump(data, sort_keys=False)
        with NamedTemporaryFile("w", dir=output.parent, encoding="utf-8", delete=False) as f:
            f.write(text)
        temporary = Path(f.name)
        try:
            temporary.replace(output)
        finally:
            temporary.unlink(missing_ok=True)
        print(text, end="")
        print(f"Saved {output}")
    except (OSError, ValueError, McapError, np.linalg.LinAlgError) as exc:
        parser.exit(2, f"{exc}\n")


if __name__ == "__main__":
    main()
