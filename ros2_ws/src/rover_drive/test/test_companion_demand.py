from collections import deque
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")

from rover_drive import pico_battery, run_recorder, video_link


def test_pico_keeps_partial_line_and_prefers_newest_valid_report():
    reports = deque([b"P,101,19200,10,0,0,0,0,0,0,0,15\nP,102,",
                     b"19200,10,0,0,0,0,0,0,0,16\nnoisy\r\n", b"", b"x" * 300,
                     b"P,103,19200,10,0,0,0,0,0,0,0,15\n"])
    port = SimpleNamespace(in_waiting=300, read=lambda _: reports.popleft())
    partial, report = pico_battery.read_report(port, b"", .002, 6)
    assert report[0] == 101 and partial == b"P,102,"
    partial, report = pico_battery.read_report(port, partial, .002, 6)
    assert partial == b"" and report[0] == 102 and report[2] == 16
    assert report[1]["cell_v"] == 4.
    for _ in range(3):
        partial, report = pico_battery.read_report(port, partial, .002, 6)
        assert report is None
    assert partial == b""


def test_recorder_size_sampling_counts_bag_and_clips_in_one_pass(tmp_path):
    bag = tmp_path / "bag"
    bag.mkdir()
    clips = tmp_path / "clips"
    clips.mkdir()
    (clips / "clip.mcap").write_bytes(b"clip")
    state = SimpleNamespace(proc=object(), status="starting", session=str(tmp_path), _size_at=-1.)
    refresh = run_recorder.RunRecorder._refresh_size
    refresh(state, 0.)
    assert state.status == "starting" and state._size_bytes == 4
    (bag / "main.mcap").write_bytes(b"main")
    refresh(state, 1.)
    assert state.status == "recording" and state._size_bytes == 8
    (clips / "clip2.mcap").write_bytes(b"more")
    refresh(state, 2.)
    assert state._size_bytes == 8
    refresh(state, 3., force=True)
    assert state._size_bytes == 12


def test_video_admits_frames_before_ros_deserialization(monkeypatch):
    now = [10.0]
    monkeypatch.setattr(video_link.time, "monotonic", lambda: now[0])
    decode = Mock(return_value=SimpleNamespace(width=640, height=360, encoding="rgb8", data=b"img"))
    monkeypatch.setattr(video_link, "deserialize_message", decode)
    stream = SimpleNamespace(_viewers=set(), _lock=Lock(), recording=None, fps=8, _next_due=9., push=Mock())
    link = SimpleNamespace(video=stream, _next_record_frame=0.)
    offer = video_link.VideoLink._on_image
    offer(link, b"no demand")
    decode.assert_not_called()
    stream.recording = object()
    offer(link, b"record")
    now[0] += .125
    offer(link, b"decimated")
    assert decode.call_count == 1
    stream._viewers.add(object())
    offer(link, b"view")
    assert decode.call_count == 2
    stream._next_due = 10.25
    offer(link, b"early")
    assert decode.call_count == 2
    stream.push.assert_called_with(640, 360, "rgb8", b"img")


def test_video_camera_subscription_tracks_demand(monkeypatch):
    monkeypatch.setattr(video_link.camera_stream, "available", lambda: True)
    watching = Mock(return_value=False)
    link = SimpleNamespace(video=SimpleNamespace(watching=watching), topic="/rgb",
                           _sub=None, _on_image=Mock(), create_subscription=Mock(),
                           destroy_subscription=Mock(), _next_record_frame=0.)
    sync = video_link.VideoLink._subscription
    sync(link)
    link.create_subscription.assert_not_called()
    watching.return_value = True
    sync(link)
    sync(link)
    link.create_subscription.assert_called_once()
    assert link.create_subscription.call_args.kwargs == {"raw": True}
    assert link.create_subscription.call_args.args[3].depth == 1
    watching.return_value = False
    sync(link)
    link.destroy_subscription.assert_called_once_with(link.create_subscription.return_value)
    assert link._sub is None
