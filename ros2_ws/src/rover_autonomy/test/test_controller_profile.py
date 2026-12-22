from pathlib import Path

import pytest
import yaml

from rover_autonomy.controller_profile import controller_profile


CONFIG = Path(__file__).resolve().parents[1] / "config"


def params(path, node):
    return yaml.safe_load(path.read_text(encoding="utf8"))[node]["ros__parameters"]


def test_limited_mppi_passes_encoder_limits_and_projects_commands():
    wheels = [["FL", .14, .12, .10, -1.67, .26], ["FR", .14, -.12, -.10, -.26, 1.67]]
    (profile, critic), project = controller_profile(CONFIG, wheels)
    assert project
    controller = params(CONFIG / "nav2.yaml", "controller_server")
    plugin = controller["FollowPath"] | params(Path(profile), "controller_server")["FollowPath"]
    assert plugin["motion_model"] == "Omni"
    assert plugin["plugin"] == "nav2_mppi_controller::MPPIController"
    assert "PeopleCritic" in plugin["critics"]
    assert critic["FollowPath.SwerveSteerCritic.steer_min"] == [-1.67, -.26]
    assert critic["FollowPath.SwerveSteerCritic.steer_max"] == [.26, 1.67]
    assert critic["FollowPath.SwerveSteerCritic.wheel_y"] == [.12, -.12]
    assert critic["FollowPath.SwerveSteerCritic.infeasible_weight"] == 3.0


def test_mppi_path_progress_tuning_uses_humble_parameter_names():
    config = CONFIG / "nav2.yaml"
    controller = params(config, "controller_server")
    mppi = controller["FollowPath"]
    navigator = params(config, "bt_navigator")
    assert navigator["default_server_timeout"] >= 1000 / controller["controller_frequency"]
    assert mppi["PathFollowCritic"]["threshold_to_consider"] == mppi["GoalCritic"]["threshold_to_consider"]


@pytest.mark.parametrize("wheels", [[], [["FL", .14, .12, .10, -1.67, .26]]])
def test_omni_prefers_sidestep_without_removing_camera_or_goal_heading(wheels):
    overlays, project = controller_profile(CONFIG, wheels)
    assert project == bool(wheels)
    profile = params(CONFIG / "nav2.yaml", "controller_server")["FollowPath"]
    effective = profile.copy()
    for overlay in overlays:
        if isinstance(overlay, str):
            effective.update(params(Path(overlay), "controller_server")["FollowPath"])
        else:
            for name, value in overlay.items():
                fields = name.split(".")[1:]
                if len(fields) == 2:
                    critic, parameter = fields
                    effective[critic] = {**effective[critic], parameter: value}
                else:
                    effective[fields[0]] = value

    assert effective["motion_model"] == "Omni"
    assert effective["vy_std"] == profile["vy_std"]
    assert effective["vy_max"] == profile["vy_max"]
    assert effective["wz_std"] == 0.10
    assert effective["wz_max"] == 0.35
    assert effective["PathAngleCritic"]["max_angle_to_furthest"] == 1.0
    assert effective["PathAngleCritic"]["forward_preference"] is True
    assert effective["TwirlingCritic"] == {"enabled": True, "cost_power": 1, "cost_weight": 10.0}
    for critic in ("GoalAngleCritic", "PreferForwardCritic", "ObstaclesCritic", "PeopleCritic"):
        assert critic in effective["critics"]
        if critic in profile:
            assert effective[critic] == profile[critic]
    assert effective["time_steps"] == profile["time_steps"]
    assert effective["batch_size"] == (320 if wheels else profile["batch_size"])
    assert ("infeasible_weight" in effective["SwerveSteerCritic"]) == bool(wheels)


def test_pursuit_is_only_a_fixture():
    assert not (CONFIG / "axis_controller.yaml").exists()
    assert (CONFIG.parent / "test/fixtures/pure_pursuit.yaml").is_file()
