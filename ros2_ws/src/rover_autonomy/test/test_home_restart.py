"""Real Humble mission boundary: restored frames, pending HOME and degraded return."""
from concurrent.futures import Future
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from rover_autonomy.breadcrumbs import Breadcrumbs
from rover_autonomy.mission_home import Snapshot
from rover_autonomy import mission_node
from test_mission_tree import mission, command


def saved_trail(tmp_path):
    trail = Breadcrumbs()
    for i in range(11):
        trail.record(1_000_000_000 + i * 100_000_000, (3. + .1 * i, 2., 0.), (.1 * i, 0., 0.))
    return Snapshot(tmp_path / "snapshot", (0., 0., 0.), (1., 0., 0.), (0., 0., 0.), .05,
                    (100, 100, 0., 0.), (4., 2., 0.), trail.snapshot(), True)


def test_home_received_while_loading_survives_and_uses_original_target(mission, tmp_path):
    saved = saved_trail(tmp_path)
    mission.home, mission.home_candidate, mission.home_waiting = saved.home, saved, True
    mission.home_service = Future()
    mission.home_deadline = 30.
    command(mission, "home")
    mission._tick()
    assert mission.state == "IDLE"
    mission.nav.send_goal_async.assert_not_called()
    mission._finish_home_restore(saved, (.02, 0., 0.), saved.anchor, 10_000_000_000)
    # The queued command must be consumed even if a callback finished the restore.
    mission._tick()
    assert mission.mission["points"] == [[0., 0., 0.]]
    assert mission.home == saved.home


def test_degraded_parked_restart_dispatches_continuous_rebased_odom_path(mission, tmp_path):
    saved = saved_trail(tmp_path)
    mission.home_unconfirmed = True
    mission.home_store = None
    mission._recheck_home_reference = Mock()
    mission._finish_home_restore(saved, (0., 0., 0.), saved.anchor, 10_000_000_000)
    mission._breadcrumb_poses = lambda *_: (round(mission.seconds * 1e9), (0., 0., 0.), None)
    command(mission, "home")
    mission._tick()
    assert mission.retrace is not None
    assert mission.follow.send_goal_async.call_count == 1
    assert mission.nav.send_goal_async.call_count == 0
    goal = mission.follow.send_goal_async.call_args.args[0]
    assert goal.path.header.frame_id == "odom"
    assert goal.path.poses[0].pose.position.x == pytest.approx(0.)
    assert goal.path.poses[-1].pose.position.x == pytest.approx(-1.)
    assert mission.home == saved.home


@pytest.mark.parametrize("action", ["pause", "cancel", "estop"])
def test_operator_stop_retires_a_home_command_queued_during_loading(mission, action):
    from std_msgs.msg import Bool
    mission.home_waiting = True
    command(mission, "home")
    assert mission.home_command == {"action": "home"}
    if action == "estop":
        mission._on_estop(Bool(data=True))
    else:
        command(mission, action)
    assert mission.home_command is None


def test_failed_scan_fit_keeps_home_and_never_changes_it_to_here(mission, tmp_path):
    saved = saved_trail(tmp_path)
    mission.home, mission.home_candidate, mission.home_waiting = saved.home, saved, True
    mission.home_deadline = 0.
    mission._home_inputs = Mock(return_value=NS(pose=(8., 0., 0.)))
    mission._restore_session_home()
    assert mission.home_waiting and mission.home == saved.home
    assert "retained" in mission.home_note


def test_deserialize_error_is_not_a_successful_restore(mission, tmp_path):
    saved = saved_trail(tmp_path)
    mission.home, mission.home_candidate, mission.home_waiting = saved.home, saved, True
    mission.home_service = Future()
    mission.home_service.set_exception(RuntimeError("SLAM service unavailable"))
    mission.home_deadline = 30.
    mission._restore_session_home()
    assert mission.home_waiting and mission.home == saved.home
    assert "service failed" in mission.home_note


def test_humble_empty_deserialize_response_is_supported(mission, tmp_path):
    from slam_toolbox.srv import DeserializePoseGraph
    saved = saved_trail(tmp_path)
    mission.home, mission.home_candidate, mission.home_waiting = saved.home, saved, True
    mission.home_unconfirmed = True
    mission.home_seed = (0., 0., 0.), saved.anchor, 10_000_000_000
    mission.home_service = Future()
    mission.home_service.set_result(DeserializePoseGraph.Response())
    mission.home_deadline = 30.
    mission._restore_session_home()
    assert not mission.home_waiting and mission.home == saved.home


def test_good_fit_restores_the_trail_even_with_a_new_odom_origin(mission, tmp_path):
    saved = saved_trail(tmp_path)
    mission._finish_home_restore(saved, (0., 0., 0.), saved.anchor, 10_000_000_000)
    mission.breadcrumbs.begin()
    assert mission.breadcrumbs.points[0].odom == pytest.approx((-1., 0., 0.))
    assert mission.breadcrumbs.points[-1].odom == pytest.approx((0., 0., 0.))
    assert mission.home == saved.home and not mission.home_waiting


def test_loaded_map_requires_fresh_agreeing_native_and_tf_poses(mission, tmp_path):
    from rclpy.time import Time
    from slam_toolbox.srv import DeserializePoseGraph
    saved = saved_trail(tmp_path)
    mission.home, mission.home_candidate, mission.home_waiting = saved.home, saved, True
    mission.home_seed = (0., 0., 0.), saved.anchor, 100
    mission.home_service = Future()
    mission.home_service.set_result(DeserializePoseGraph.Response())
    mission.home_deadline = 30.
    mission._home_inputs = Mock(return_value=NS(stamp=120, odom=(0., 0., 0.), pose=saved.anchor))
    mission._home_map_ready = Mock(return_value=True)
    mission.home_fit = Time(nanoseconds=110), (9., 0., 0.)
    transform = NS(translation=NS(x=0., y=0.), rotation=NS(x=0., y=0., z=0., w=1.))
    mission.tf = Mock(lookup_transform=Mock(return_value=NS(transform=transform)))
    mission._restore_session_home()
    assert mission.home_waiting and mission.home == saved.home
    mission.home_fit = Time(nanoseconds=110), saved.anchor
    mission._restore_session_home()
    assert not mission.home_waiting and mission.home == saved.home


def test_estop_preserves_restart_state_and_home_dispatches_on_release(mission, tmp_path):
    from std_msgs.msg import Bool
    from slam_toolbox.srv import DeserializePoseGraph
    saved = saved_trail(tmp_path)
    mission.home, mission.home_candidate, mission.home_waiting = saved.home, saved, True
    mission.home_deadline = 30.
    mission.home_store = None
    mission.wheel_motion = False
    mission.home_loader = NS(service_is_ready=lambda: True, call_async=Mock(return_value=Future()))
    mission._home_inputs = Mock(return_value=NS(stamp=10_000_000_000, odom=(0., 0., 0.)))
    mission._breadcrumb_poses = lambda *_: (round(mission.seconds * 1e9), (0., 0., 0.), None)
    mission._on_estop(Bool(data=True))
    mission.drive_until = -float("inf")
    mission._tick()
    mission.home_loader.call_async.assert_called_once()
    assert mission.home_unconfirmed and mission.home == saved.home
    mission.follow.send_goal_async.assert_not_called()
    mission._on_estop(Bool(data=False))
    mission.drive_until = float("inf")
    command(mission, "home")
    mission.home_service.set_result(DeserializePoseGraph.Response())
    mission._home_inputs.return_value = None  # No successful scan registration.
    mission._tick()
    assert not mission.home_waiting and mission.retrace is not None
    assert mission.follow.send_goal_async.call_count == 1
    mission.nav.send_goal_async.assert_not_called()
    assert mission.home == saved.home and mission.home_unconfirmed
