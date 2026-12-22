"""No driver, vehicle graph, control messages or recording required."""
from unittest.mock import patch

import pytest
import os
import json
from unittest.mock import Mock
pytest.importorskip("rclpy")
import long_run_companion as module


def test_passive_recorder_does_not_change_events():
    existing = ("/tf", "/rover/drive_status")
    result = module.passive_streams(existing)
    assert len(result) == len(set(result))
    assert set(existing).issubset(result) and "/imu/mpu/data_raw" in result
    assert not set(result).intersection(("/tf_static", "/map", "/rover/mission/command",
                                       "/rover/estop", "/camera/camera/extrinsics/depth_to_color"))


def test_station_and_clips_without_vehicle_or_network(monkeypatch):
    if (os.getenv("ROS_LOCALHOST_ONLY") != "1" or int(os.getenv("ROS_DOMAIN_ID", "0")) <= 0):
        pytest.skip("isolated graph required")
    import rclpy
    from rclpy.serialization import serialize_message
    from rover_drive import clip_recorder, video_link, station_link
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    from socketserver import ThreadingTCPServer

    # Nothing binds a TCP port. Use the actual underlay's constructor and QoS.
    monkeypatch.setattr(ThreadingTCPServer, "__init__", lambda *a: None)
    monkeypatch.setattr(ThreadingTCPServer, "serve_forever", lambda *a: None)
    monkeypatch.setattr(ThreadingTCPServer, "shutdown", lambda *a: None)
    rclpy.init(args=[])
    nodes = []
    try:
        relay, station = module.display_types(station_link)
        monkeypatch.setattr(station_link, "AutonomyRelay", relay)
        s = station(shared_tf=Mock())
        nodes.append(s)
        send = s.autonomy.broadcast = Mock()
        plan = next(sub for sub in s.subscriptions if sub.topic_name == "/plan")
        assert plan.raw
        for i in range(5):
            p = PoseStamped()
            p.pose.position.x = float(i)
            plan.callback(serialize_message(Path(poses=[p])))
        assert not s.autonomy.plan_dirty
        s.autonomy._push_plan()
        s.autonomy._push_plan()
        send.assert_called_once()
        assert json.loads(send.call_args.args[0])["points"] == [[4., 0.]]
        plan.callback(serialize_message(Path()))
        s.autonomy._push_plan()
        assert json.loads(send.call_args.args[0])["points"] == []

        video, clips = module.shared_camera_types(video_link, clip_recorder)
        v = video()
        nodes.append(v)
        c = clips()
        nodes.append(c)
        rgb = [sub for n in nodes for sub in n.subscriptions if sub.topic_name == v.topic]
        assert len(rgb) == 1 and rgb[0].raw
        v._on_image = Mock()
        payload = serialize_message(Image(width=1, height=1, encoding="rgb8",
                                          step=3, data=[3, 2, 1]))
        rgb[0].callback(payload)
        assert c.buf[-1][2] == payload
        v._on_image.assert_not_called()
        with patch.object(v.video, "watching", return_value=True):
            v._subscription()
            rgb[0].callback(payload)
        v._on_image.assert_called_once_with(payload)
        v._subscription()
        assert v._sub is rgb[0]
    finally:
        for n in reversed(nodes):
            n.destroy_node()
        rclpy.shutdown()


def test_rebuild_only_retired_qos_wait_set():
    # Recreate the exact failing Humble stack frame without a ROS domain.
    scope = dict(InvalidHandle=module.InvalidHandle)
    exec(compile("def add_to_wait_set():\n    raise InvalidHandle('retired')",
                 "qos_event.py", "exec"), scope)
    class Harness(module.CompanionExecutor):
        def __init__(self):
            self._cb_iter = object()

        def __del__(self):
            pass  # No rclpy objects allocated in this harness.

    with patch.object(module.MultiThreadedExecutor, "wait_for_ready_callbacks") as wait:
        obj = Harness()
        def retire():
            if wait.call_count == 1:
                scope["add_to_wait_set"]()
            return "ready"
        wait.side_effect = retire
        assert obj.wait_for_ready_callbacks() == "ready"
        assert wait.call_count == 2 and obj._cb_iter is None
        wait.side_effect = scope["add_to_wait_set"]
        with pytest.raises(module.InvalidHandle):
            obj.wait_for_ready_callbacks()
        assert wait.call_count == 5
        wait.side_effect = module.InvalidHandle("different source")
        with pytest.raises(module.InvalidHandle):
            obj.wait_for_ready_callbacks()
        assert wait.call_count == 6
