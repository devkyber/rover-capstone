import json
from pathlib import Path

import numpy as np
import pytest
import yaml

pytest.importorskip("rclpy")
from rover_core.swerve import Twist2D, Wheel, limit_twist
from rover_drive.controller import steering_intervals, SwerveDrive, WheelConfig
from rover_estimation.estimator import Estimator, EstimatorConfig
from rover_sim.world_node import _imu_from_chassis, _flip_rot


@pytest.mark.parametrize("mount", [(0, 0, -90), (10, -15, 20)])
@pytest.mark.parametrize("angle", [0, np.pi / 2, np.pi])
def test_mpu_samples_round_trip_to_chassis(mount, angle):
    est = Estimator(EstimatorConfig(), [], .1, imu_rpy=np.radians(mount))
    for base in ([1., 0., 9.81], [0., .25, .3]):
        chassis = _flip_rot("roll", angle).T @ base
        raw = _imu_from_chassis(mount) @ chassis
        np.testing.assert_allclose(est.mount(raw), chassis, atol=1e-12)


def test_sim_uses_drive_limits_and_keeps_a_reachable_arc():
    path = Path(__file__).resolve().parents[2]/"rover_drive/config/rover.yaml"
    cfg = yaml.safe_load(path.read_text(encoding="utf8"))["drive"]["ros__parameters"]
    drive = SwerveDrive([WheelConfig(name=n, **w) for n, w in cfg["wheels"].items()],
                        cfg["wheel_radius"], cfg["max_drive_raw"], steer_asymmetric_limits=True)
    wheels = [Wheel(*w) for w in json.loads(json.dumps(steering_intervals(cfg)))]
    assert wheels == drive.geometry
    cmd = limit_twist(Twist2D(.15, 0., .1), wheels)
    assert cmd.vx > 0 and cmd.wz > 0


def test_distance_challenge_only_moves_the_far_wall():
    folder = Path(__file__).resolve().parents[1] / "worlds"
    short, long = [yaml.safe_load((folder / f"{name}.yaml").read_text(encoding="utf8"))
                   for name in ("long_hall", "range_hall")]
    end = short["size"][0]
    assert end < long["size"][0]
    short.update(name=long["name"], size=[long["size"][0], short["size"][1]])
    for wall in short["walls"]:
        wall[::2] = [long["size"][0] if x == end else x for x in wall[::2]]
    assert short == long
