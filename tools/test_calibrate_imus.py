import numpy as np
import pytest

from calibrate_imus import characterize_d455, fit_mag
from rover_estimation.imu_calibration import D455_TOPIC, MPU_TOPIC


def test_mag_recovers_mounted_offset_and_soft_iron_with_both_faces():
    rng = np.random.default_rng(18)
    field = rng.normal(size=(2400, 3))
    field /= np.linalg.norm(field, axis=1)[:, None]
    distortion = np.array([[1.2, .2, 0], [.2, .95, .1], [0, .1, .9]])
    offset = [30., -7., 19.]
    raw = 48 * field @ distortion + offset + rng.normal(0, .06, field.shape)
    result = fit_mag(raw, field[:, 2], "imu_mpu")
    np.testing.assert_allclose(result["offset_uT"], offset, atol=.02)
    assert result["fit"]["norm_error_p95_fraction"] < .004
    with pytest.raises(ValueError, match="each face"):
        fit_mag(raw, np.ones(len(raw)), "imu_mpu")
    # Two level circles have both faces and plenty of samples, but insufficient tilt.
    planar_turns = raw.copy()
    planar_turns[:, 2] = np.sign(field[:, 2]) * 25
    with pytest.raises(ValueError, match="magnetic"):
        fit_mag(planar_turns, field[:, 2], "imu_mpu")


def test_camera_characterization_recovers_bias_noise_and_axes():
    rng = np.random.default_rng(200)
    t = np.arange(2400, dtype=np.int64) * 5_000_000 + 20_000_000_000
    lag = 1_000_000
    bias = [.018, -.013, .003]
    noise = [.002, .004, .003]
    mount = np.array([[0, 1, 0], [0, 0, -1], [-1, 0, 0]])
    accel = np.tile([0., 0., 9.81], (len(t), 1))
    mpu_bias = [-.004, .003, .002]

    def capture(mpu, camera, frameshift=0):
        return {MPU_TOPIC: (t, np.column_stack((mpu + mpu_bias, accel)), "imu_mpu"),
                D455_TOPIC: (t + lag + frameshift, np.column_stack((camera @ mount + bias +
                    rng.normal(0, noise, (len(t), 3)), accel)), "camera_imu_optical_frame")}

    def rotation(seconds):
        return np.sin(seconds[:, None] * [1.8, 2.4, 3.2]) * [.3, .5, .45]

    still = capture(np.zeros((len(t), 3)), np.zeros((len(t), 3)))
    turns = capture(rotation((t - t[0]) * 1e-9), rotation((t + lag - t[0]) * 1e-9))
    result = characterize_d455(still, turns)
    assert result["characterization"]["sample_hz"] == 200
    assert result["characterization"]["agreement_p95_rad_s"] < .012
    np.testing.assert_allclose(result["bias_rad_s"], bias, atol=.0003)
    np.testing.assert_allclose(result["sample_sigma_rad_s"], noise, atol=.0002)
    np.testing.assert_allclose(result["mpu_from_d455"], mount, atol=.002)
    unsynced = capture(np.zeros((len(t), 3)), np.zeros((len(t), 3)), frameshift=40_000_000_000)
    with pytest.raises(ValueError, match="stamps overlap poorly"):
        characterize_d455(unsynced, turns)
