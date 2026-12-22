import numpy as np
import pytest

from rover_estimation.eskf import GRAVITY, quat_from_rpy, quat_to_rot
from rover_estimation.estimator import Estimator, EstimatorConfig
from rover_estimation.level_calibration import fit_level


@pytest.mark.parametrize("inverted", [False, True])
@pytest.mark.parametrize("base_rpy", [(0., 0., 0.), (2., -4., 0.)])
def test_mount_calibration_preserves_grade_on_either_face(inverted, base_rpy):
    mount_rpy = np.array([6.4, -.75, -90.])
    mount = quat_to_rot(quat_from_rpy(*np.radians(mount_rpy)))
    sensor_bias = np.array([.06, .11, .04])
    upright = GRAVITY * mount[2]
    bias, rpy, errors = fit_level([sensor_bias + upright], [sensor_bias - upright], mount_rpy[2])
    np.testing.assert_allclose(bias, sensor_bias, atol=1e-12)
    np.testing.assert_allclose(rpy, mount_rpy, atol=1e-12)
    np.testing.assert_allclose(errors, 0., atol=1e-12)

    base = quat_to_rot(quat_from_rpy(*np.radians(base_rpy)))
    chassis = base @ np.diag([1., -1., -1.]) if inverted else base
    accel = mount.T @ ((GRAVITY - .13) * chassis[2]) + sensor_bias
    est = Estimator(EstimatorConfig(), [], .1, imu_rpy=np.radians(rpy))
    for i in range(700):
        est.add_imu(i / 200, (0., 0., 0.), accel - bias)
    assert est.aligned and est.inverted == inverted
    np.testing.assert_allclose(np.degrees(est.base_rpy()[:2]), base_rpy[:2], atol=.01)
    np.testing.assert_allclose(est.kf.ba, -.13 * chassis[2], atol=1e-6)


def test_single_face_needs_a_known_bias():
    upright = [0., 0., GRAVITY]
    with pytest.raises(ValueError, match="separate tilt"):
        fit_level([upright], [], 0.)
    with pytest.raises(ValueError, match="capture face"):
        fit_level([upright], [upright], 0.)
    bias, rpy, _ = fit_level([upright], [], 0., existing_bias=[0., 0., 0.])
    np.testing.assert_allclose([bias, rpy], 0.)
