import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml


def test_simulated_mpu_mount_preserves_estimated_yaw_through_roll_inversion():
    pytest.importorskip("rclpy")
    from rclpy.time import Time
    from rover_estimation.estimator import Estimator, EstimatorConfig
    from rover_sim.terrain import Attitude
    from rover_sim.world_node import WorldNode, _quat_rpy, _rot

    config = Path(__file__).resolve().parents[2] / "rover_estimation/config/estimation.yaml"
    mount = yaml.safe_load(config.read_text(encoding="utf-8"))["estimator"]["ros__parameters"]["imu_rpy_deg"]
    rpy = tuple(math.radians(a) for a in mount)

    def turn_over(R_imu_chassis):
        estimator = Estimator(EstimatorConfig(), [], 0.1, axis="roll", imu_rpy=rpy)
        now = 0.

        def receive(msg):
            stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
            gyro, a = msg.angular_velocity, msg.linear_acceleration
            estimator.add_imu(stamp, (gyro.x, gyro.y, gyro.z), (a.x, a.y, a.z))

        world = SimpleNamespace(
            axis="roll", imu_count=0, last_imu_stamp=None,
            twist=np.zeros(3), acc_body=np.zeros(2), gyro_bias=np.zeros(3),
            attitude=Attitude(), tilt_rates=(0., 0.),
            vibration=0., gyro_noise=0., accel_noise=0., rng=np.random.default_rng(7),
            R_imu_chassis=R_imu_chassis, pub_imu=SimpleNamespace(publish=receive),
            get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=now)))
        for tick in range(1, 301):
            now = tick / 50.
            elapsed = now - 2.
            world.phi = math.pi * min(1., max(0., elapsed / 2.))
            world.flip_rate = math.pi / 2 if 0 < elapsed <= 2. else 0.
            WorldNode._emit_imu(world, now, 0.02)
        assert estimator.flip_status.state == "INVERTED"
        return estimator.base_rpy()

    roll, pitch, yaw = turn_over(_rot(_quat_rpy(*rpy)).T)
    assert max(abs(roll), abs(pitch), abs(yaw)) < math.radians(1.)
    _, _, old_yaw = turn_over(np.eye(3))  # previous publisher emitted chassis axes
    assert abs(old_yaw) == pytest.approx(math.pi, abs=math.radians(1.))
