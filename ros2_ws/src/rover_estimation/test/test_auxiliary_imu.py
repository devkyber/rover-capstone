import numpy as np
import pytest

from rover_estimation.estimator import Estimator, EstimatorConfig
from rover_estimation.eskf import GRAVITY
from rover_estimation.imu_calibration import D455Calibration, MagCalibration, load_calibration


def mag_calibration():
    return MagCalibration.from_data({"version": 1, "sensor": "mpu9250_mag", "frame_id": "imu_mpu",
        "offset_uT": [18, 4, -12], "soft_iron": [[2, 0, 0], [0, .5, 0], [0, 0, 1]], "field_uT": 50})


def d455_calibration():
    return D455Calibration.from_data({"version": 1, "sensor": "d455_gyro", "frame_id": "camera_imu",
        "mpu_frame_id": "imu_mpu", "bias_rad_s": [.01, -.02, .01], "sample_sigma_rad_s": [.006] * 3,
        "mpu_from_d455": [[0, -1, 0], [1, 0, 0], [0, 0, 1]]})


def aligned(inverted=False, **calibrations):
    est = Estimator(EstimatorConfig(), [], .1, **calibrations)
    sign = -1 if inverted else 1
    for i in range(220):
        est.add_imu(1 + i / 200, [0, 0, 0], [0, 0, sign * GRAVITY], "imu_mpu")
    assert est.aligned and est.inverted is inverted
    return est


@pytest.mark.parametrize("inverted", [False, True])
def test_calibrated_mag_initializes_and_updates_on_both_faces(inverted):
    cal = mag_calibration()
    est = aligned(inverted, mag_calibration=cal)
    raw = np.linalg.solve(cal.correction, [40., 0., 30.]) + cal.offset
    est.add_mag(est.t, raw, "other")
    est.add_mag(est.t - .1, raw, cal.frame_id)
    assert est.mag_ref is None
    est.add_mag(est.t, raw + [500, 0, 0], cal.frame_id)
    assert est.mag_ref is None
    est.add_mag(est.t + .002, raw, cal.frame_id)
    est.add_mag(est.t + .004, raw, cal.frame_id)
    assert est.counts["mag"] == 1


@pytest.mark.parametrize("inverted", [False, True])
def test_camera_gyro_blends_once_and_degrades_to_mpu_on_disagreement_and_staleness(inverted):
    cal = d455_calibration()
    est = aligned(inverted, d455_calibration=cal)
    plain = aligned(inverted)
    accel = [0, 0, -GRAVITY if inverted else GRAVITY]
    for i in range(1, 16):
        t = est.t + .005
        camera = cal.bias + [0., 0., .28]
        if i in (8, 9):
            camera = cal.bias + [1., 0., 0.]
        if i <= 9:
            est.add_d455_gyro(t - .001, camera, cal.frame_id)
        est.add_imu(t, [0, 0, .24], accel, "imu_mpu")
        plain.add_imu(t, [0, 0, .24], accel, "imu_mpu")
    assert est.counts["d455_fused"] == 3
    assert est.counts["d455_rejected"] == 2
    assert est.d455_state == "stale"
    assert abs(est.base_rpy()[2]) > abs(plain.base_rpy()[2])
    assert est.gyro_body[2] == plain.gyro_body[2]
    est.reset()
    assert not est.d455_pending and est.d455_state == "unseen"


def test_invalid_calibration_does_not_enable_fusion(tmp_path):
    path = tmp_path / "test.yaml"
    assert load_calibration(path, D455Calibration) == (None, "missing")
    path.write_text("version: 1\nsensor: d455_gyro\nframe_id: camera_imu\n", encoding="utf-8")
    calibration, reason = load_calibration(path, D455Calibration)
    assert calibration is None and reason.startswith("invalid:")
    est = aligned(mag_calibration=calibration, d455_calibration=calibration)
    est.add_mag(est.t, [40., 0., 30.], "imu_mpu")
    est.add_d455_gyro(est.t, [0., 0., 0.], "camera_imu")
    assert est.mag_ref is None and est.d455_state == "uncalibrated"
