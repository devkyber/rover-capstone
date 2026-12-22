import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from rover_autonomy.final_approach import ApproachConfig, PoseController, pose_error
from rover_autonomy.terrain import TerrainConfig, swept_limit
from rover_core.swerve import Twist2D, Wheel, base_to_chassis, reachable
from rover_drive.controller import configured_steering_limits


@pytest.fixture
def profiles():
    src = Path(__file__).resolve().parents[2]
    nav = yaml.safe_load((src / "rover_autonomy/config/nav2.yaml").read_text(encoding="utf-8"))
    drive = yaml.safe_load((src / "rover_drive/config/rover.yaml").read_text(encoding="utf-8"))
    smoother = nav["velocity_smoother"]["ros__parameters"]
    monitor = nav["collision_monitor"]["ros__parameters"]
    drive_params = drive["drive"]["ros__parameters"]
    wheels = [Wheel(*row) for row in configured_steering_limits(drive_params)]
    speed = drive_params["steer_hold_speed"]
    args = (ApproachConfig(), smoother["min_velocity"], smoother["max_velocity"], smoother["deadband_velocity"])
    return PoseController(*args), PoseController(*args, wheels, speed), monitor


@pytest.mark.parametrize("limited", [False, True])
@pytest.mark.parametrize("goal", [(0.18, 0.18, 0.4), (-0.17, 0.22, -2.8),
                                  (0.025, -0.02, 2.9), (0.02, 0.0, -3.13),
                                  (-0.24, -0.14, 1.56)])
def test_converges_in_position_and_yaw(profiles, limited, goal):
    controller = profiles[limited]
    pose = (0.0, 0.0, 0.28)
    dt = 0.1
    for tick in range(int(controller.config.timeout_s / dt)):
        command, settled = controller.step(pose, goal, tick * dt)
        if settled:
            xy = math.dist(pose[:2], goal[:2])
            assert xy <= controller.config.xy_tolerance_m
            assert abs(pose_error(pose, goal)[2]) <= controller.yaw_tolerance
            assert command == Twist2D()
            break
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        pose = (x + dt * (c * command.vx - s * command.vy),
                y + dt * (s * command.vx + c * command.vy), yaw + dt * command.wz)
    else:
        pytest.fail(f"pose {pose} did not converge to {goal}")


def test_saturation_uses_asymmetric_navigation_limits(profiles):
    controller = profiles[0]
    positive, _ = controller.step((0., 0., 0.), (5., 3., 2.), 0.)
    negative, _ = controller.step((0., 0., 0.), (-5., -3., -2.), 0.)
    assert (positive.vx, positive.vy, positive.wz) == pytest.approx(controller.maximum)
    assert (negative.vx, negative.vy, negative.wz) == pytest.approx(
        (-controller.reverse[0], -controller.reverse[0] * 3 / 5, -controller.reverse[2]))


def test_limited_profile_selects_reachable_axes_on_both_faces(profiles):
    controller = profiles[1]
    goal = (0.19, 0.18, 0.3)
    assert not reachable(Twist2D(0.08, 0.08, 0.0), controller.wheels)
    for pose, axis in [((0., 0., 0.), "vx"), ((0.182, 0., 0.), "vy"),
                       ((0.182, 0.17, 0.), "wz")]:
        command, settled = controller.step(pose, goal, 1.)
        assert not settled
        assert [name for name in ("vx", "vy", "wz") if getattr(command, name)] == [axis]
        for inverted, flip_axis in [(False, "roll"), (True, "roll"), (True, "pitch")]:
            assert reachable(base_to_chassis(command, inverted, flip_axis), controller.wheels)


def test_checker_requires_both_tolerances_and_advancing_pose_time(profiles):
    controller = profiles[0]
    goal = (0., 0., -math.pi + 0.01)
    t = controller.config.xy_tolerance_m
    wrap_pose = (t * .5, 0., math.pi - 0.01)
    assert controller.step((t * .8, t * .8, goal[2]), goal, 0.)[0] != Twist2D()
    assert controller.step((0., 0., goal[2] + controller.yaw_tolerance * 1.01), goal, 0.)[0].wz < 0.
    assert controller.step(wrap_pose, goal, 1.) == (Twist2D(), False)
    assert controller.step(wrap_pose, goal, 1.) == (Twist2D(), False)
    assert controller.step(wrap_pose, goal, 1. + controller.config.settle_s + .01) == (Twist2D(), True)


@pytest.mark.parametrize("pose, goal", [
    ((1.421, .198, .037), (1.4923, .0877, .0562)),
    ((-.010, .130, -.014), (-.0005, -.0001, .0075)),
])
def test_e2_arrival_errors_settle_without_correction(profiles, pose, goal):
    controller = profiles[1]
    assert controller.within_tolerance(pose, goal)
    assert controller.step(pose, goal, 0.) == (Twist2D(), False)
    assert controller.step(pose, goal, controller.config.settle_s) == (Twist2D(), True)


def test_pose_command_reuses_swept_collision_footprint(profiles):
    _, controller, monitor = profiles
    polygon = monitor["FootprintApproach"]["points"]
    half = (max(map(abs, polygon[::2])), max(map(abs, polygon[1::2])))
    points = np.array([[half[0] + 0.035, 0.]])
    ahead, _ = controller.step((0., 0., 0.), (.24, 0., 0.), 0.)
    away, _ = controller.step((0., 0., 0.), (-.24, 0., 0.), 0.)
    terrain = TerrainConfig()
    assert swept_limit(points, ahead.vx, ahead.vy, ahead.wz, *half, terrain, 0.) == 0.
    assert swept_limit(points, away.vx, away.vy, away.wz, *half, terrain, 0.) == 1.
