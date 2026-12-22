"""Offline protocol and integration checks. No devices, key files or sockets."""
import hashlib
import hmac
import json
import math
import time
import unittest
from unittest.mock import patch

from v22_scout import API, Jumper, JumperButtons, JumperLink, LinkError
from v22_scout.jumper import HISTORY, check_reply
from v22_scout.link import check_outputs


def reply(seq=1):
    # Deliberately synthetic coordinates. The receiver must preserve them exactly.
    jump = dict(ms=600, mode="jump", jump_id=2, launch_heading_deg=-15,
                elevation_deg=42, compression_mm=123, stored_j=1.5, kinetic_j=.95,
                speed_m_s=2.8, start_xy_m=[.1, .2], landing_xy_m=[.8, -.1],
                range_m=.72, from_origin_m=.81, bearing_deg=None,
                height_m=.2, duration_s=.4)
    points = [[i/100, -.01, 0] for i in range(33)]
    onboard = dict(boot_id=7, ms=1234, mass_g=243.2, efficiency=.631, history_count=1,
                   compression_mm=123, stored_j=1.5, prediction_status="Preview",
                   pose=dict(state="STEADY", heading_deg=-15, elevation_deg=42,
                             can_forward=True, still=True, calibration_remaining_s=None),
                   state=dict(phase="LOAD_SEEN", motion="STILL"),
                   flight=dict(jump, mode="preview", path_xyz_m=points), last_jump=jump)
    return dict(api=API, ok=True, ready=True, seq=seq, ms=1236, reason="IDLE",
                driver_ok=True, enc_ok=True, battery_mv=7400, servo_deg=0,
                wheel_on=False, wheel_counts=0, wheel_raw=0, wheel_left_ms=0,
                load_on=False, load_counts=0, load_raw=0, load_left_ms=0, load_seen=True,
                load_total=19, jump_id=2, jump_ms=600, jump_counts=10,
                imu_ok=True, imu_ms=1234, accel_g=[0, .7, .7], gyro_dps=[0, 0, 0],
                imu_gap=False, onboard=onboard)


class SignedPeer:
    """In-memory fake, independent sequence and command-MAC checks."""
    nonce = b"0"*32

    def __init__(self):
        self.buf = b"V22X1 " + self.nonce + b"\n"
        self.ops, self.bad, self.closed = [], "", False

    def setsockopt(self, *args): pass
    def settimeout(self, delay): pass
    def close(self): self.closed = True

    def recv(self, n):
        chunk, self.buf = self.buf[:min(n, 127)], self.buf[min(n, 127):]
        return chunk

    def tag(self, side, content):
        msg = b" ".join((side, self.nonce, content))
        return hmac.new(bytes(32), msg, hashlib.sha256).hexdigest().encode()

    def sendall(self, raw):
        body, tag = raw.rstrip(b"\n").rsplit(b" ", 1)
        seq, stamp, op = body.decode().split()
        assert tag == self.tag(b"C", body)
        assert int(stamp) == (1236 if self.ops else 0)
        self.ops.append(op)
        assert int(seq) == len(self.ops)
        f = reply(int(seq))
        d = f["onboard"]
        if op in HISTORY:
            d["history"] = True
            d["flight"] = None if op == "HISTORY3" else dict(d["flight"], mode="jump")
        if op == "CALIBRATE":
            d["pose"].update(state="CALIBRATING", can_forward=False,
                             heading_deg=None, calibration_remaining_s=3.)
        if self.bad == "api": f["api"] = "v22-exec/1"
        if self.bad == "sequence": f["seq"] += 1
        if self.bad == "restart": d["boot_id"] += 1
        encoded = json.dumps(f).encode()
        if self.bad == "duplicate": encoded = b'{"ok":true,' + encoded[1:]
        if self.bad == "overflow": encoded += b" " * 5200
        sig = self.tag(b"S", encoded) if self.bad != "signature" else b"0" * 64
        self.buf = encoded + b" " + sig + b"\n"


class Onboard(unittest.TestCase):
    def setUp(self):
        for target, value in (("read_key", bytes(32)), ("socket.create_connection", None)):
            p = patch("v22_scout.jumper." + target, return_value=value)
            mock = p.start()
            self.addCleanup(p.stop)
        self.connect = mock

    def peer(self):
        self.connect.return_value = peer = SignedPeer()
        return peer

    def test_accept_missing_pose_and_no_prediction(self):
        f = reply()
        d = f["onboard"]
        d.update(flight=None, last_jump=None, compression_mm=None, stored_j=None)
        d["pose"].update(state="NO IMU", can_forward=False, heading_deg=None, elevation_deg=None)
        self.assertEqual(check_reply(f, 1), f)

    def test_reject_nonfinite_and_incomplete_data(self):
        for path, invalid in (
                ("battery_mv", True), ("imu_gap", None), ("accel_g", [1, 2, math.nan]),
                ("onboard.ms", -1), ("onboard.boot_id", False), ("onboard.stored_j", math.inf),
                ("onboard.pose.heading_deg", 181), ("onboard.pose.still", 0),
                ("onboard.state.phase", 3), ("onboard.efficiency", .8),
                ("onboard.flight.path_xyz_m", [[0, 0, 0]]*32),
                ("onboard.flight.path_xyz_m", [[math.inf, 0, 0]]*33),
                ("onboard.last_jump.mode", "preview"), ("onboard.last_jump.duration_s", -1)):
            f = reply()
            target = f
            parts = path.split(".")
            for part in parts[:-1]:
                target = target[part]
            target[parts[-1]] = invalid
            with self.subTest(field=path), self.assertRaises(LinkError):
                check_reply(f, 1)
        del f["onboard"]
        with self.assertRaises(LinkError):
            check_reply(f, 1)

    def test_signed_operations_and_history(self):
        peer = self.peer()
        with Jumper() as client:
            with self.assertRaises(LinkError):
                client.command("HISTORY")
            client.command("STATUS")
            client.command("CALIBRATE")
            client.command("CANCEL_CAL")
            for op in HISTORY:
                d = client.command(op)["onboard"]
                self.assertTrue(d["history"])
                if d["flight"]:
                    self.assertEqual(d["flight"]["mode"], "jump")
            self.assertIsNone(d["flight"])
        self.assertEqual(peer.ops, ["STATUS", "CALIBRATE", "CANCEL_CAL", *HISTORY, "STOP"])
        self.assertTrue(peer.closed)

    def test_close_on_auth_version_framing_and_boot_error(self):
        for failure in ("api", "signature", "sequence", "duplicate", "overflow", "restart"):
            peer = self.peer()
            client = Jumper()
            client.command("STATUS")
            peer.bad = failure
            with self.subTest(failure=failure), self.assertRaises(LinkError):
                client.command("STATUS")
            self.assertTrue(peer.closed)

    def test_worker_forwarding_calibration_and_cancel(self):
        peer = self.peer()
        link = JumperLink()
        seen = []
        def next_event(due):
            if not seen:
                seen.append(None)
                return "STATUS"
            seen.append(link.snapshot())
            if len(seen) == 4:
                return None
            op = "CALIBRATE" if len(seen) == 2 else "CANCEL_CAL"
            link.control_alive()
            self.assertIsNotNone(link.request(op))
            return JumperLink._next(link, 0)
        link._next = next_event
        link._run()
        self.assertEqual(peer.ops, ["STATUS", "CALIBRATE", "CANCEL_CAL"])
        self.assertEqual(seen[1]["flight"], reply()["onboard"]["flight"])
        self.assertEqual(seen[1]["last_jump"], reply()["onboard"]["last_jump"])
        self.assertEqual(seen[2]["pose"]["calibration_remaining_s"], 3)
        self.assertIsNone(seen[3]["pose"]["calibration_remaining_s"])
        self.assertEqual(seen[3]["last_command"]["status"], "ACCEPTED")
        self.assertEqual(seen[1]["board"]["ms"], 1236)
        self.assertEqual(seen[1]["ms"], 1234)
        self.assertEqual(seen[1]["history_count"], 1)
        self.assertIsNone(link.snapshot()["flight"])
        with self.assertRaises(ValueError):
            link.request("HISTORY")

    def test_interlocks_stale_link_and_stop_priority(self):
        b = reply()
        link = JumperLink()
        link._data = dict(b.pop("onboard"), board=b)
        link._stamp = time.monotonic()
        buttons = JumperButtons(link)
        self.assertIsNone(buttons.tick({"WHEEL"}, allowed=True))
        buttons.tick(set(), allowed=True)
        ticket = buttons.tick({"WHEEL"}, allowed=True)
        self.assertIsNotNone(ticket)
        buttons.tick({"STOPW", "STOPL"}, allowed=True)
        self.assertEqual(link.result(ticket)["status"], "CANCELLED")
        self.assertEqual(link._next(0), "STOP")
        link._stamp -= 1.
        self.assertIsNone(link.snapshot()["last_jump"])
        self.assertFalse(link.snapshot()["connected"])
        self.assertIsNone(link.request("LOAD"))
        with self.assertRaises(LinkError):
            check_outputs("STATUS", {}, dict(b, wheel_on=True))
