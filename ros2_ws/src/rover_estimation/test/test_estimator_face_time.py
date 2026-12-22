"""Alignment is evidence even when the slope never classifies as settled."""
import math

import numpy as np
import pytest

from rover_estimation.estimator import Estimator, EstimatorConfig, GRAVITY


@pytest.mark.parametrize('axis', ('roll', 'pitch'))
@pytest.mark.parametrize('inverted', (False, True))
@pytest.mark.parametrize('rewind', (False, True))
def test_alignment_and_retention_use_source_clock(axis, inverted, rewind):
    est = Estimator(EstimatorConfig(), [], .1, axis=axis)
    angle = math.radians(135 if inverted else 45)
    up = (math.sin(angle), 0., math.cos(angle)) if axis == 'pitch' else (
        0., math.sin(angle), math.cos(angle))
    accel = np.array(up) * GRAVITY
    aligned_at = None
    for i in range(800):
        source = 10 + i / 200
        ros = source - (5 if rewind and i >= 400 else 0)
        was = est.aligned
        est.add_imu(ros, (0., 0., 0.), accel, face_time=source)
        if est.aligned:
            assert est.inverted == inverted
            assert est.flip_status.state == 'TRANSITION'
            if not was:
                aligned_at = source
            assert est.flip_status.confirmed_at == aligned_at
    assert est.aligned and aligned_at is not None
