"""The relay has no dependency on the Scout package or an actual vehicle."""
import json
import threading
import time
from types import SimpleNamespace

from rover_drive.websocket import ControlWriter
from rover_drive.station_scout import ScoutRelay


def make_relay():
    commands = []
    node = SimpleNamespace(
        declare_parameter=lambda *a: SimpleNamespace(value=""),
        create_publisher=lambda *a: SimpleNamespace(publish=lambda m: commands.append(json.loads(m.data))),
        create_subscription=lambda *a: None)
    relay = ScoutRelay(node, lambda text: None)
    ws = SimpleNamespace(sock=SimpleNamespace(getpeername=lambda: ("192.0.2.1", 999)),
                         origin="http://localhost:8765", send=lambda text: None)
    relay.open(ws)
    stamp = time.monotonic()
    data = dict(stamp=stamp, scouts={"scout_1": {"session": "s"}})
    relay._update(SimpleNamespace(data=json.dumps(data)))
    event = dict(api="v22", action="WHEEL", scout_id="scout_1", request_id=1, session="s", stamp=stamp)
    return relay, ws, commands, event


def test_websocket_identity_duplicates_and_close_revoke():
    relay, ws, commands, event = make_relay()
    relay.handle(ws, dict(event, client="forged"), False)
    relay.handle(ws, event, False)
    relay.handle(ws, dict(event, request_id=2, action="KEEP"), False)
    relay.handle(ws, dict(event, action="KEEP"), False)
    relay.close(ws)
    relay.handle(ws, dict(event, action="KEEP"), False)
    assert [m["action"] for m in commands] == ["WHEEL", "KEEP", "END"]
    assert all(m["client"] == ws.scout_client for m in commands)


def test_gate_origin_ip_estop_old_session_and_v12():
    relay, ws, commands, event = make_relay()
    relay.handle(ws, event, True)
    relay.handle(ws, dict(event, request_id=2, session="old"), False)
    relay.handle(ws, dict(event, request_id=3, stamp=1.), False)
    relay.handle(ws, dict(event, request_id=4, api="scout-process-v12"), False)
    relay.operator_ip = "192.0.2.2"
    assert not relay.open(ws)["operator"]
    relay.handle(ws, event, False)
    relay.operator_ip = ""
    ws.origin = "http://localhost.example.com:8765"
    assert not relay.open(ws)["operator"]
    relay.handle(ws, event, False)
    assert not commands


def test_stopped_calibration_cannot_hold_or_start_motion():
    relay, ws, commands, event = make_relay()
    for i, op in enumerate(("CALIBRATE", "CANCEL_CAL", "LOAD", "RELEASE", "KEEP"), 1):
        relay.handle(ws, dict(event, action=op, request_id=i), True)
    assert [m["action"] for m in commands] == ["CALIBRATE", "CANCEL_CAL"]
    assert ws.scout_hold is None


def test_slow_viewer_only_gets_latest_sample_and_ordered_events():
    waiting, resume, done = threading.Event(), threading.Event(), threading.Event()
    received = []

    def send(text):
        received.append(text)
        if text == "first":
            waiting.set()
            resume.wait(2)
        if text == "last":
            done.set()

    writer = ControlWriter(SimpleNamespace(send=send))
    try:
        writer.post("first", telemetry=True)
        assert waiting.wait(1)
        writer.post("old", telemetry=True)
        writer.post("PENDING")
        writer.post("last", telemetry=True)
        writer.post("ACCEPTED")
        resume.set()
        assert done.wait(1)
        assert received == ["first", "PENDING", "ACCEPTED", "last"]
    finally:
        resume.set()
        writer.stop()
