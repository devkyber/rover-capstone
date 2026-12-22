import json
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

pytest.importorskip("rclpy")
from rover_drive.station_autonomy import AutonomyRelay, encode_grid


def test_failure_clip_only_on_transition_into_failed():
    pytest.importorskip("rclpy")
    pytest.importorskip("rosbag2_py")
    from rover_drive.clip_recorder import ClipRecorder

    clips = []
    recorder = SimpleNamespace(last_mission_state=None, trigger=clips.append)

    def report(state, detail):
        data = json.dumps({"state": state, "detail": detail})
        ClipRecorder._on_mission(recorder, SimpleNamespace(data=data))

    report("GOTO", "turn blocked")
    assert recorder.mission_active and not clips
    report("FAILED", "no route")
    report("FAILED", "failed")
    assert not recorder.mission_active and clips == ["failed"]
    report("PAUSED", "blocked")
    assert not recorder.mission_active
    report("EXPLORE", "yield at entry")
    report("FAILED", "yield at entry")
    assert clips == ["failed", "failed"]


def test_codes_and_downsampling():
    data = [-1, 0, 100, 50] * 4                  # 4 x 4
    raw, w, h, res = encode_grid(data, 4, 4, 0.05)
    assert (w, h, res) == (4, 4, 0.05)
    assert list(raw[:4]) == [0, 1, 2, 3]
    big = np.zeros((10, 10), int)
    big[0, 0] = 100
    raw, w, h, res = encode_grid(big.ravel().tolist(), 10, 10, 0.05, max_cells=25)
    assert (w, h) == (5, 5) and abs(res - 0.1) < 1e-9
    assert raw[0] == 2                            # occupied wins inside a block


def test_station_targets_use_the_current_grid_and_patrol_is_all_or_nothing():
    sent = []
    relay = SimpleNamespace(map_info=None, pub_cmd=SimpleNamespace(publish=lambda m: sent.append(json.loads(m.data))))
    def send(action, **fields):
        return AutonomyRelay.handle(relay, {"action": action, **fields})

    assert "waiting for the SLAM map" in send("goto", x=0, y=0)
    assert not sent
    send("cancel")
    assert sent.pop() == {"action": "cancel"}

    relay.map_info = (94, 115, 0.05, -2.0, -3.0)
    assert "outside" in send("goto", x=37.16, y=-54.78)
    for x, y in [(-2.001, 0), (0, -3.001), (-2.0 + 94 * 0.05, 0), (0, -3.0 + 115 * 0.05)]:
        assert "outside" in send("patrol", points=[[0, 0], [x, y]])
    assert not sent

    send("goto", x=-2.0, y=-3.0, yaw=0.5)
    send("patrol", points=[[0, 0], [2.69, 2.74]], loop=False)
    assert sent == [
        {"action": "goto", "x": -2.0, "y": -3.0, "yaw": 0.5},
        {"action": "patrol", "points": [[0.0, 0.0], [2.69, 2.74]], "loop": False},
    ]


def test_duplicate_explore_only_suppressed_during_fresh_active_status(monkeypatch):
    now = [10.]
    monkeypatch.setattr("rover_drive.station_autonomy.time.monotonic", lambda: now[0])
    relay = SimpleNamespace(mission=None, mission_at=0., pub_cmd=Mock())

    def send(action):
        return AutonomyRelay.handle(relay, {"action": action})

    send("explore")
    AutonomyRelay._on_mission(relay, SimpleNamespace(data='{"state":"EXPLORE"}'))
    assert "already active" in send("explore")
    send("pause")
    send("cancel")
    now[0] += .5
    send("explore")
    AutonomyRelay._on_mission(relay, SimpleNamespace(data='{"state":"IDLE"}'))
    send("explore")
    assert [json.loads(c.args[0].data)["action"] for c in relay.pub_cmd.publish.call_args_list] == [
        "explore", "pause", "cancel", "explore", "explore"]


def test_station_forwards_pilot_and_drive_diagnostics(monkeypatch):
    monkeypatch.setattr("rover_drive.station_autonomy.time.monotonic", lambda: 10.)
    status = dict(state="EXPLORE", drive_ready=False, estop=True, pilot_reason="turn blocked",
                  depth_movers=2, scan_age_s=.14)
    relay = SimpleNamespace(mission=status, mission_at=9.9, sim_at=0., map_msg=None,
                            _map_pose=lambda: None, _detail_at=0.)
    mission = AutonomyRelay.telemetry_fields(relay)["mission"]
    assert all(mission[k] == value for k, value in status.items())


def test_station_telemetry_timer_only_runs_with_control_clients():
    from rover_drive.station_link import StationLink

    timer = Mock()
    peer = Mock()
    state = SimpleNamespace(_stations=set(), _lock=Lock(), _telemetry_timer=timer,
                            _telemetry=Mock(return_value={"type": "telemetry"}),
                            _wheel_subscription=None, _on_wheels=Mock(),
                            create_subscription=Mock(), destroy_subscription=Mock())
    StationLink._sync_telemetry_timer(state)
    StationLink._publish_telemetry(state)
    timer.cancel.assert_called_once()
    state.create_subscription.assert_not_called()
    state._telemetry.assert_not_called()
    state._stations.add(peer)
    timer.is_canceled.return_value = True
    StationLink._sync_telemetry_timer(state)
    timer.reset.assert_called_once()
    state.create_subscription.assert_called_once()
    StationLink._publish_telemetry(state)
    peer.send.assert_called_once_with('{"type":"telemetry"}')
    state._stations.clear()
    StationLink._sync_telemetry_timer(state)
    state.destroy_subscription.assert_called_once_with(state.create_subscription.return_value)
    assert state._wheels is None and state._wheel_subscription is None


def test_depth_preview_subscribes_only_while_viewers_are_connected():
    from rover_drive.station_link import StationLink

    state = SimpleNamespace(_lock=Lock(), _depth_clients=0, _depth_subscription=None,
                            _on_depth_preview=Mock(), create_subscription=Mock(),
                            destroy_subscription=Mock(), _depth_preview=None)
    StationLink._sync_depth_subscription(state)
    state.create_subscription.assert_not_called()
    state._depth_clients = 2
    StationLink._sync_depth_subscription(state)
    subscription = state._depth_subscription
    state._depth_clients = 1
    StationLink._sync_depth_subscription(state)
    state.create_subscription.assert_called_once()
    state.destroy_subscription.assert_not_called()
    state._depth_preview = (1., "frame")
    state._depth_clients = 0
    StationLink._sync_depth_subscription(state)
    state.destroy_subscription.assert_called_once_with(subscription)
    assert state._depth_preview is None and state._depth_subscription is None
