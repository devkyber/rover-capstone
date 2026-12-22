"""Offline V22X1 protocol tests. No network interface or controller is used."""
import contextlib
import hashlib
import hmac
import io
import json
from pathlib import Path
import socket
import tempfile
import unittest
from unittest import mock

import v22_scout.jumper as j

KEY = bytes(range(32))
NONCE = b"0123456789abcdef0123456789abcdef"


class Board:
    """Independent request checks and signed replies, fragmented like a TCP stream."""

    def __init__(self):
        self.pending = b"V22X1 " + NONCE + b"\n"
        self.ops = []
        self.stamp = 0
        self.closed = False
        self.overrides = {}
        self.invalid_json = None
        self.reply_nonce = NONCE
        self.timeout_on = None
        self.chunk = 7

    def setsockopt(self, *args):
        assert args == (socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def settimeout(self, seconds):
        assert 0 < seconds <= 2

    def recv(self, limit):
        assert not self.closed
        part = self.pending[:min(limit, self.chunk)]
        self.pending = self.pending[len(part):]
        return part

    def sendall(self, line):
        assert not self.closed and not self.pending
        assert line.endswith(b"\n") and line.count(b"\n") == 1
        body, tag = line[:-1].rsplit(b" ", 1)
        mac = hmac.new(KEY, b"C " + NONCE + b" " + body, hashlib.sha256)
        assert tag == mac.hexdigest().encode("ascii")
        seq, stamp, op = body.decode("ascii").split(" ")
        assert seq == str(len(self.ops) + 1) and stamp == str(self.stamp)
        assert self.ops or op == "STATUS"
        self.ops.append(op)
        if self.timeout_on == op:
            raise socket.timeout("no reply")
        self.stamp = (0xfffffff0 + (int(seq) - 1) * 50) & 0xffffffff
        state = dict(api="v22-exec/1", seq=int(seq), ms=self.stamp, ok=True,
                     ready=True, reason="OK", battery_mv=7500, driver_ok=True,
                     enc_ok=True, imu_ok=True, wheel_on=op == "WHEEL", load_on=op == "LOAD",
                     wheel_counts=-500, load_counts=22, servo_deg=0,
                     accel_g=[0, 0, 1.03], gyro_dps=[0.2, -0.5, 0],
                     wheel_raw=2, load_raw=12, wheel_left_ms=0, load_left_ms=0,
                     imu_ms=self.stamp, samples="", imu_gap=False, load_seen=True,
                     load_total=2400, jump_id=0, jump_ms=0, jump_counts=None)
        state.update(self.overrides)
        raw = self.invalid_json or json.dumps(state).encode("ascii")
        mac = hmac.new(KEY, b"S " + self.reply_nonce + b" " + raw, hashlib.sha256)
        self.pending = raw + b" " + mac.hexdigest().encode("ascii") + b"\n"

    def close(self):
        self.closed = True


class JumperTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.key = Path(tmp.name) / "test.key"
        self.key.write_bytes(KEY.hex().encode("ascii") + b"\n")
        self.cal = Path(tmp.name) / "test.json"
        patch = mock.patch.object(j.socket, "create_connection")
        self.connect = patch.start()
        self.addCleanup(patch.stop)
        self.reset_board()

    def reset_board(self):
        self.board = Board()
        self.connect.return_value = self.board

    def test_operations_and_wrap(self):
        with j.Jumper(key=self.key) as link:
            self.assertEqual(self.board.ops, [])
            for op in ("PING", "WHEEL", "ZERO", "START", "status", "STATUS\nLOAD", None):
                with self.assertRaises(j.LinkError):
                    link.command(op)
            self.assertEqual(self.board.ops, [])
            ops = "STATUS PING WHEEL STOPW LOAD STOPL PULL LOCK RELEASE CENTER STOP PING"
            for op in ops.split():
                state = link.command(op)
                if op == "STATUS":
                    with self.assertRaises(j.LinkError):
                        link.command("ZERO")
                    self.assertEqual(self.board.ops, ["STATUS"])
                self.assertIsNone(state["turn_deg"])
                self.assertEqual(state["load_total"], 2400)
                self.assertIsNone(state["jump_counts"])
        link.close()
        self.assertEqual(self.board.ops, ops.split() + ["STOP"])
        self.assertTrue(self.board.closed)
        self.connect.assert_called_once_with(("v22-scout.local", 9000), timeout=j.CONNECT_TIMEOUT)

    def test_command_refusal_preserves_session(self):
        with j.Jumper(key=self.key) as link:
            link.command("STATUS")
            self.board.overrides = dict(ok=False, reason="BUSY")
            state = link.command("LOCK")
            self.assertFalse(state["ok"])
            self.assertEqual(state["reason"], "BUSY")
            self.board.overrides = dict(load_total=-200)
            self.assertEqual(link.command("PING")["load_total"], -200)

    def test_turn_calibration(self):
        geometry = dict(wheel_counts_per_rev=1000, wheel_diameter_mm=50, turn_radius_mm=100)
        for cal, expected in (({}, None), (dict(wheel_diameter_mm=50), None),
                              (dict(turn_radius_mm=100), None), (geometry, -45),
                              (dict(geometry, wheel_sign=-1), 45),
                              (dict(counts_per_turn=2000), -90),
                              (dict(geometry, counts_per_turn=2000, wheel_sign=-1), 90)):
            self.reset_board()
            self.cal.write_text(json.dumps(cal), encoding="utf-8")
            with self.subTest(cal=cal), j.Jumper(key=self.key, calibration=self.cal) as link:
                self.assertEqual(link.command("STATUS")["turn_deg"], expected)
                self.board.overrides = dict(enc_ok=False)
                self.assertIsNone(link.command("PING")["turn_deg"])

    def test_invalid_config_never_connects(self):
        for cal in ([], {"unknown": 1}, {"wheel_sign": 0}, {"wheel_sign": True},
                    {"wheel_counts_per_rev": None}, {"counts_per_turn": 0},
                    {"wheel_diameter_mm": float("nan")}, {"wheel_counts_per_rev": -1},
                    {"turn_radius_mm": "30"}, {"counts_per_turn": float("inf")}):
            self.cal.write_text(json.dumps(cal), encoding="utf-8")
            with self.subTest(cal=cal), self.assertRaises(j.LinkError):
                j.Jumper(key=self.key, calibration=self.cal)
        for text in ('{"wheel_sign":1,"wheel_sign":-1}', 'bad'):
            self.cal.write_text(text, encoding="utf-8")
            with self.assertRaises(j.LinkError):
                j.Jumper(key=self.key, calibration=self.cal)
        for args in (dict(port=True), dict(port=65536), dict(port=0), dict(host="")):
            with self.assertRaises(j.LinkError):
                j.Jumper(key=self.key, **args)
        for key in ("", "x"*64, "A"*64, KEY.hex()+"\n\n"):
            self.key.write_text(key, encoding="ascii")
            with self.assertRaises(j.LinkError):
                j.Jumper(key=self.key)
        self.connect.assert_not_called()

    def test_invalid_greetings(self):
        for greeting in (b"", b"V22J1 "+NONCE+b"\n", b"V22X1 123\n", b"x"*1200,
                         b"V22X1 "+NONCE+b"\nstray"):
            self.reset_board()
            self.board.pending = greeting
            self.board.chunk = 1200
            with self.assertRaises(j.LinkError):
                j.Jumper(key=self.key)
            self.assertTrue(self.board.closed)
            self.assertFalse(self.board.ops)

    def test_invalid_signed_replies_disconnect(self):
        for field, bad in (("api", "scout-v22"), ("seq", True), ("seq", 2), ("ms", -1),
                           ("ms", 2**32), ("ok", 1), ("wheel_on", None), ("reason", 1),
                           ("servo_deg", 0.5), ("battery_mv", True), ("wheel_counts", False),
                           ("accel_g", [1, 2]), ("gyro_dps", [1, 2, float("nan")]),
                           ("load_total", False), ("jump_counts", float("inf")),
                           ("samples", "00"), ("samples", "00"*17*65), ("samples", "zz"*17),
                           ("samples", "00"*4+"02"+"00"*12), ("imu_gap", 1),
                           ("imu_ms", "10"), ("wheel_raw", None), ("extra", "x"*4000)):
            self.reset_board()
            self.board.overrides = {field: bad}
            with self.subTest(field=field, bad=bad), self.assertRaises(j.LinkError):
                with j.Jumper(key=self.key) as link:
                    link.command("STATUS")
            self.assertTrue(self.board.closed)
            self.assertEqual(self.board.ops, ["STATUS"])

    def test_bad_signature_or_malformed_json(self):
        for raw in (None, b"broken", b'{"api":1,"api":2}', b"\xff"):
            self.reset_board()
            if raw is None:
                self.board.reply_nonce = NONCE[::-1]
            self.board.invalid_json = raw
            with self.assertRaises(j.LinkError):
                j.Jumper(key=self.key).command("STATUS")
            self.assertTrue(self.board.closed)

    def test_no_retry_after_ambiguous_command(self):
        link = j.Jumper(key=self.key)
        link.command("STATUS")
        self.board.timeout_on = "WHEEL"
        for op in ("WHEEL", "PING", "STATUS", "STOP"):
            with self.assertRaises(j.LinkError):
                link.command(op)
        link.close()
        self.assertTrue(self.board.closed)
        self.assertEqual(self.board.ops, ["STATUS", "WHEEL"])
        self.connect.assert_called_once()

    def test_fragments_share_one_reply_deadline(self):
        link = j.Jumper(key=self.key)
        link.command("STATUS")
        with mock.patch.object(j.time, "monotonic", side_effect=[0.0, 0.1, 0.3, 0.41]):
            with self.assertRaisesRegex(j.LinkError, "timed out"):
                link.command("PING")
        self.assertTrue(self.board.closed)
        self.assertEqual(self.board.ops, ["STATUS", "PING"])

    def test_unconfirmed_stop_still_disconnects(self):
        for override in (dict(ok=False), dict(load_on=True), dict(wheel_on=True), dict(servo_deg=80)):
            self.reset_board()
            link = j.Jumper(key=self.key)
            link.command("STATUS")
            self.board.overrides = override
            with self.assertRaises(j.LinkError):
                link.close()
            self.assertTrue(self.board.closed)
            self.assertEqual(self.board.ops, ["STATUS", "STOP"])

    def test_cli_reads_one_status(self):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(j.main(["--key", str(self.key), "--host", "mock", "--port", "9001",
                                     "--calibration", str(j.CALIBRATION_PATH)]), 0)
        self.assertEqual(json.loads(out.getvalue())["api"], "v22-exec/1")
        self.assertTrue(self.board.closed)
        self.assertEqual(self.board.ops, ["STATUS"])
        self.connect.assert_called_once_with(("mock", 9001), timeout=j.CONNECT_TIMEOUT)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            j.main(["WHEEL"])
        self.connect.assert_called_once()


if __name__ == "__main__":
    unittest.main()
