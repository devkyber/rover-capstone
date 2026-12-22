"""Restart state transitions using production methods and deterministic transport."""
from concurrent.futures import Future
from collections import deque
from dataclasses import replace
import os
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from rover_autonomy import mission_home
from rover_autonomy.breadcrumbs import Breadcrumbs
from rover_autonomy.flip_match import compose
from rover_autonomy.final_approach import ApproachConfig, PoseController
from test_s3_regressions import completed, probe


@pytest.fixture
def restart(probe, tmp_path):
    node, clock = probe
    scope = node._restore_session_home.__func__.__globals__
    scope.update(mission_home=mission_home, Breadcrumbs=Breadcrumbs, replace=replace,
                 _planar=lambda p, q: (p.x, p.y, 0.))
    scope['DeserializePoseGraph'] = NS(Request=lambda: NS(initial_pose=NS(), START_AT_GIVEN_POSE=2))
    trail = Breadcrumbs()
    for i in range(11):
        trail.record(1_000_000_000 + i * 100_000_000, (3. + i * .1, 2., 0.), (i * .1, 0., 0.))
    saved = mission_home.Snapshot(tmp_path / 'saved', (0., 0., 0.), (1., 0., 0.),
                                  (0., 0., 0.), .05, (100, 100, 0., 0.),
                                  (4., 2., 0.), trail.snapshot(), True)
    node.home = saved.home
    node.home_snapshot = node.home_candidate = saved
    node.home_waiting, node.home_unconfirmed = True, False
    node.home_service = node.home_seed = node.home_fit = node.home_recheck = None
    node.home_probe_odom, node.home_deadline = (0., 0., 0.), 30.
    node.home_work = completed(None)
    node.wheel_motion = False
    node.home_loader = NS(service_is_ready=lambda: True, call_async=Mock(return_value=Future()))
    sample = NS(stamp=10_000_000_000, odom=(0., 0., 0.), pose=(1., 0., 0.))
    node._home_inputs = Mock(return_value=sample)
    return node, clock, saved


def test_parked_poor_fit_restores_the_graph_and_rebased_trail(restart):
    node, _, saved = restart
    node._restore_session_home()
    assert node.home_waiting and node.home_unconfirmed
    req = node.home_loader.call_async.call_args.args[0]
    assert req.filename == str(saved.prefix) and req.match_type == req.START_AT_GIVEN_POSE
    assert (req.initial_pose.x, req.initial_pose.y, req.initial_pose.theta) == saved.anchor
    node.home_service.set_result(NS())  # Humble response has no result field.
    node._restore_session_home()
    assert not node.home_waiting and node.home == saved.home
    assert node.breadcrumbs.reverse_path(node.breadcrumbs.begin())[-1] == pytest.approx((-1., 0., 0.))
    node.nav.send_goal_async.assert_not_called()


def test_a_moving_or_missing_saved_trail_never_invents_a_restart_route(restart):
    node, _, saved = restart
    node.home_candidate = replace(saved, breadcrumbs=None)
    node._restore_session_home()
    assert node.home_waiting and not node.home_unconfirmed
    node.home_loader.call_async.assert_not_called()


def test_failed_deserialization_cannot_release_queued_home(restart):
    node, _, saved = restart
    node.home_service = Future()
    node.home_service.set_exception(RuntimeError("SLAM service unavailable"))
    node._restore_session_home()
    assert node.home_waiting and node.home == saved.home
    assert 'service failed' in node.home_note


def test_timeout_retains_the_original_home(restart):
    node, _, saved = restart
    node.home_deadline = 0.
    node._restore_session_home()
    assert node.home == saved.home and node.home_waiting
    assert 'retained' in node.home_note


def test_home_command_is_consumed_once_after_loading(restart):
    node, _, _ = restart
    node.home_waiting, node.home_unconfirmed, node.home_store = False, False, None
    node.home_command = {'action': 'home'}
    node._run_tree = Mock()
    node._reconcile_actions = Mock()
    node._tick()
    node._tick()
    assert node._run_tree.call_args_list[0].args == ('command', {'action': 'home'})
    assert sum(call.args[0] == 'command' for call in node._run_tree.call_args_list) == 1


def test_loading_before_drive_readiness_does_not_drop_home(restart):
    node, clock, _ = restart
    node.home_waiting, node.home_unconfirmed, node.home_store = False, False, None
    node.home_command = {'action': 'home'}
    node.drive_until = clock.seconds - 1.
    node._run_tree = Mock()
    node._reconcile_actions = Mock()
    node._tick()
    assert node.home_command == {'action': 'home'}
    assert [call.args[0] for call in node._run_tree.call_args_list] == ['tick']
    node.drive_until = clock.seconds + 1.
    node._tick()
    assert node.home_command is None
    assert node._run_tree.call_args_list[-2].args == ('command', {'action': 'home'})


def test_fresh_matching_map_recovers_without_waiting_for_the_retrace_to_finish(restart):
    node, _, _ = restart
    node.home_unconfirmed = True
    node.home_recheck = completed((1., 0., 0.))
    node._recheck_home_reference()
    assert not node.home_unconfirmed


def test_rebase_after_clock_rewind_preserves_corner_order(restart):
    node, _, saved = restart
    node._finish_home_restore(saved, (.2, -.1, .5), saved.anchor, 1_000_000_000)
    points = node.breadcrumbs.points + node.breadcrumbs.tail
    stamps = [p.stamp_ns for p in points]
    assert 0 < stamps[0] < stamps[-1] < 1_000_000_000
    assert stamps == sorted(set(stamps))
    assert points[0].mapped == saved.home
    assert points[-1].odom == pytest.approx((.2, -.1, .5))


@pytest.mark.parametrize("route", [{"cursor": 1}, {"cursor": None, "saved_cursor": 1}])
def test_a_second_stack_restart_keeps_the_remaining_return(restart, route):
    node, _, saved = restart
    node._finish_home_restore(saved, (0., 0., 0.), saved.anchor, 10_000_000_000)
    node.breadcrumbs.begin()
    node.retrace = route
    before = node.breadcrumbs.snapshot()
    sample = NS(stamp=11_000_000_000, odom=(-.5, 0., 0.))
    remaining = Breadcrumbs()
    assert remaining.restore(node._session_trail(sample))
    remaining.begin()
    assert remaining.points[-1].odom == pytest.approx(sample.odom)
    assert remaining.points[0].odom == pytest.approx((-1., 0., 0.))
    assert node.breadcrumbs.snapshot() == before


def test_home_refines_inside_ten_centimetres_and_other_points_keep_their_tolerance(restart):
    node, _, _ = restart
    point = ApproachConfig()
    node.final_point_config = point
    node.final_controller = PoseController(point, (-.2, -.2, -.5), (.2, .2, .5), (.01, .01, .02))
    node._select_final_config(True)
    twist, settled = node.final_controller.step((.11, 0., 0.), (0., 0., 0.), 10.)
    assert twist.vx < 0 and not settled
    assert node.final_controller.config.xy_tolerance_m <= .1
    node._select_final_config(False)
    assert node.final_controller.config is point


def test_return_dispatch_supports_a_namespace_policy_adapter(restart):
    node, _, _ = restart
    adapter = NS(state="GOTO", home=(0., 0., 0.), retrace=None,
                 _can_start=lambda: True, _cancel_goal=Mock(),
                 goal_retry=NS(reset=Mock()), event=Mock(), decide=Mock())
    assert type(node)._go_home(adapter, "low battery")
    assert adapter.state == "RETURN" and adapter.mission["points"] == [[0., 0., 0.]]


def test_snapshot_defers_before_reading_map_geometry_if_slam_is_unavailable(restart):
    node, _, _ = restart
    node.home_service = node.home_work = node.home_snapshot = None
    node.home_retry_at = 0.
    node._home_inputs = Mock(return_value=None)
    node._home_map_ready = Mock(side_effect=AssertionError("map must not be read"))
    node.saver = NS(service_is_ready=lambda: False)
    node._save_session_home()
    node._home_map_ready.assert_not_called()


@pytest.mark.parametrize("source", ["estop", "drive_estop"])
@pytest.mark.parametrize("wheel_motion", [False, None])
def test_estop_saves_parked_state_despite_drive_not_ready(restart, source, wheel_motion):
    node, _, saved = restart
    setattr(node, source, True)
    node.drive_until, node.wheel_motion = -float("inf"), wheel_motion
    node.home_work = node.home_service = node.home_live_work = None
    node.home_retry_at = float("inf")
    node.breadcrumbs = Breadcrumbs()
    node.breadcrumbs.restore(saved.breadcrumbs)
    node.localization_state = "ok"
    node.home_worker = NS(submit=Mock(return_value=Future()))
    node.home_store = NS(save_trail=Mock())
    node._save_session_home()
    assert node.home_worker.submit.call_args.args[-1] is True
    assert node.home_snapshot == saved and node.home == saved.home


@pytest.mark.parametrize("source", ["estop", "drive_estop"])
def test_parked_estop_loads_graph_without_waiting_for_a_scan_fit(restart, source):
    node, _, saved = restart
    setattr(node, source, True)
    node.drive_until = -float("inf")
    node.home_work = Future()  # Even an unfinished matcher must not delay it.
    node._restore_session_home()
    node.home_loader.call_async.assert_called_once()
    assert node.home_unconfirmed and node.home == saved.home
    node.home_service.set_result(NS())
    node._restore_session_home()
    assert not node.home_waiting and node.breadcrumbs.points
    assert node.home == saved.home and node.home_unconfirmed


def test_moving_wheel_report_prevents_parked_restore_even_during_estop(restart):
    node, _, _ = restart
    node.estop, node.wheel_motion, node.home_work = True, True, completed(None)
    node._restore_session_home()
    node.home_loader.call_async.assert_not_called()
    assert node.home_waiting and not node.home_unconfirmed


def test_expired_boot_does_not_leave_missions_in_an_empty_restore_loop(restart, tmp_path, monkeypatch):
    node, _, _ = restart
    node.maps_dir = str(tmp_path)
    node.map_frame, node.odom_frame, node.base_frame = "map", "odom", "base_link"
    node.context = NS(get_domain_id=lambda: 7)
    store = mission_home.HomeStore(tmp_path / ".mission-home-7", "old-boot",
                                   ("map", "odom", "base_link"))
    store.folder.mkdir()
    store.manifest.write_text('{"boot": "old-boot"}', encoding="utf-8")
    monkeypatch.setattr(mission_home, "boot_id", lambda: "new-boot")
    node._init_home_session.__func__.__globals__.update(
        os=os, deque=deque, ThreadPoolExecutor=lambda **_: NS())
    node._init_home_session(None, False)
    assert not node.home_waiting and node.home_candidate is None
    assert node._can_start()
