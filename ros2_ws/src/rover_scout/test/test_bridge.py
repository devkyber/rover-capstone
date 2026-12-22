"""Exercise the real TCP worker against the supplier's signed in-memory peer."""
import time
import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
from unittest.mock import patch

from test_jumper import Board, KEY
from rover_scout.bridge import Device, Fleet, ScoutAddress
from v22_scout.jumper import CONNECT_TIMEOUT, RESPONSE_TIMEOUT


class AddressTests(unittest.TestCase):
    def test_only_use_the_configured_peer(self):
        host = "scout.local"
        ip = "192.0.2.9"
        mac = "02:00:00:00:00:01"
        with self.assertRaises(ValueError):
            ScoutAddress(host, ip)
        hint = ScoutAddress(host, ip, mac)
        with patch.object(Path, "read_text", return_value="header\n") as entries:
            self.assertEqual(ScoutAddress(host).target(0), host)
            self.assertEqual(hint.target(0), ip)
            self.assertEqual(hint.target(5), host)
            entries.return_value += f"{ip} 0x1 0x2 02:00:00:00:00:02 * wifi\n"
            self.assertEqual(hint.target(1), host)
            entries.return_value += f"192.0.2.11 0x1 0x2 {mac} * wifi\n"
            self.assertEqual(hint.target(2), "192.0.2.11")


class BridgeTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.key = Path(tmp.name) / "fake.key"
        self.key.write_bytes(KEY.hex().encode())
        self.board = Board()
        factory = patch("v22_scout.jumper.socket.create_connection", return_value=self.board)
        self.connect = factory.start()
        self.addCleanup(factory.stop)
        self.results = []
        self.d = Device("scout_1", "mock", self.key)
        self.fleet = Fleet([self.d], self.results.append)
        self.addCleanup(self.fleet.close)

    def wait(self, predicate):
        until = time.monotonic() + 2
        while time.monotonic() < until:
            self.status = self.fleet.tick()["scouts"]["scout_1"]
            if predicate():
                return
            time.sleep(.003)
        self.fail(str((self.status, self.results)))

    def online(self):
        self.wait(lambda: self.status["connected"])

    def send(self, op, **override):
        event = dict(action=op, session=self.d.session, stamp=time.monotonic(),
                     scout_id=self.d.name, client="one", request_id=1)
        self.fleet.handle({**event, **override})

    def test_raw_captured_and_no_drive_on_boot(self):
        self.board.overrides = {"samples": "00" * 17}
        self.online()
        self.assertEqual(len(self.d.raw[0]["board"]["samples"]), 1)
        self.assertNotIn("samples", self.status["board"])
        self.assertEqual(self.board.ops, ["STATUS"])
        self.send("WHEEL")
        self.assertEqual(self.results[-1]["status"], "INHIBITED")
        self.assertIsNone(self.fleet.owner)

    def test_estop_only_permits_idle_calibration_without_motion_lease(self):
        from test_onboard import SignedPeer
        peer = SignedPeer()
        self.connect.return_value = peer
        self.key.write_bytes(b"0" * 64)
        self.online()
        self.fleet.set_estop(True)
        self.send("CALIBRATE", stamp=time.monotonic()-1)
        self.assertEqual(self.results[-1]["status"], "EXPIRED")
        self.send("CALIBRATE")
        self.wait(lambda: self.results[-1]["status"] == "ACCEPTED")
        self.assertIn("CALIBRATE", peer.ops)
        self.assertFalse(self.status["control_enabled"])
        self.assertIsNone(self.fleet.owner)
        for op in ("WHEEL", "LOAD", "LOCK", "PULL", "CENTER", "RELEASE", "KEEP"):
            self.send(op)
            self.assertEqual(self.results[-1]["status"], "INHIBITED")
            self.assertNotIn(op, peer.ops)

    def test_late_idle_reply_does_not_reconnect_or_replay(self):
        original = self.board.recv
        late = []

        def delayed(size):
            if len(self.board.ops) == 2 and not late:
                late.append(True)
                time.sleep(RESPONSE_TIMEOUT + .08)
            return original(size)

        self.board.recv = delayed
        self.online()
        session = self.d.session
        self.wait(lambda: bool(late))
        self.fleet.drive_status(False)
        self.send("WHEEL")
        self.wait(lambda: self.status["state"] == "STALE")
        self.assertFalse(self.status["connected"])
        self.assertIsNone(self.status["board"])
        self.wait(lambda: self.status["late_replies"] and self.status["connected"])
        self.assertEqual(self.d.session, session)
        self.assertEqual(self.connect.call_count, 1)
        self.assertEqual(self.status["losses"], 0)
        self.assertIsNone(self.fleet.owner)
        self.assertTrue(all(op == "STATUS" for op in self.board.ops))
        self.assertFalse(self.status["control_enabled"])

    def test_fast_open_only_for_paired_hint(self):
        self.d.address = ScoutAddress("mock", "192.0.2.3", "02:00:00:00:00:01")
        self.connect.side_effect = [OSError("offline"), self.board]
        self.wait(lambda: self.status["state"] == "RETRY")
        self.assertEqual(self.status["last_fault"], "TCP OPEN")
        self.assertLess(self.d.retry_at - time.monotonic(), .2)
        self.online()
        self.connect.assert_called_with(("192.0.2.3", 9000), timeout=CONNECT_TIMEOUT)
        self.assertEqual(self.board.ops[0], "STATUS")

    def test_operator_lock_end_estop_and_delayed_input(self):
        self.online()
        self.fleet.drive_status(False)
        self.send("WHEEL", stamp=time.monotonic()-1)
        self.assertEqual(self.results[-1]["status"], "EXPIRED")
        self.send("WHEEL")
        self.wait(lambda: self.results[-1]["status"] == "ACCEPTED")
        deadline = self.fleet.until
        self.send("KEEP", client="two")
        self.assertEqual(deadline, self.fleet.until)
        self.send("KEEP")
        self.assertGreater(self.fleet.until, deadline)
        self.send("LOAD", client="two")
        self.assertEqual(self.results[-1]["status"], "BUSY")
        self.send("END", client="two")
        self.assertIsNotNone(self.fleet.owner)
        self.fleet.set_estop(True)
        self.wait(lambda: "STOP" in self.board.ops)
        self.assertIsNone(self.fleet.owner)
        self.fleet.drive_status(False)
        self.send("LOAD")
        self.assertEqual(self.results[-1]["status"], "INHIBITED")
        self.assertNotIn("LOAD", self.board.ops)

    def test_stopped_refresh_does_not_resume(self):
        self.online()
        self.fleet.drive_status(False)
        self.send("WHEEL")
        self.wait(lambda: "WHEEL" in self.board.ops)
        self.wait(lambda: self.fleet.owner is None)
        self.send("KEEP")
        self.assertFalse(self.d.link.snapshot()["control_enabled"])
        self.assertEqual(self.board.ops.count("WHEEL"), 1)

    def test_connection_retry_and_uncertain_action_never_replayed(self):
        fresh = Board()
        self.connect.side_effect = [OSError("offline"), self.board, fresh]
        self.wait(lambda: self.status["state"] == "RETRY")
        self.d.retry_at = 0
        self.online()
        old = self.d.session
        self.board.timeout_on = "WHEEL"
        self.fleet.drive_status(False)
        self.send("WHEEL")
        self.wait(lambda: self.status["state"] == "RETRY")
        self.assertEqual(self.results[-1]["status"], "UNCONFIRMED")
        self.d.retry_at = 0
        self.online()
        self.assertNotEqual(self.d.session, old)
        self.assertEqual(self.status["losses"], 1)
        self.send("WHEEL", session=old)
        self.send("KEEP", session=old)
        self.assertEqual(self.results[-1]["status"], "EXPIRED")
        self.assertFalse(self.d.link.snapshot()["control_enabled"])
        self.assertTrue(all(op == "STATUS" for op in fresh.ops))

    def test_bad_signature_and_explicit_disconnect_suppress_retries(self):
        self.board.reply_nonce = b"f"*32
        self.wait(lambda: self.status["state"] == "LINK LOST")
        self.assertFalse(self.d.auto)
        self.connect.return_value = Board()
        self.send("CONNECT")
        self.online()
        self.send("DISCONNECT")
        self.wait(lambda: not self.d.link.running())
        self.d.retry_at = 0
        self.fleet.tick()
        self.assertFalse(self.d.auto)
        self.assertEqual(self.connect.call_count, 2)

    def test_dual_scout_arbitration(self):
        second = Device("scout_2", "mock2", self.key)
        self.fleet.devices["scout_2"] = second
        peer = Board()
        self.connect.side_effect = lambda addr, **kw: peer if addr[0] == "mock2" else self.board
        self.wait(lambda: self.status["connected"] and second.link.snapshot()["connected"])
        self.fleet.drive_status(False)
        self.send("WHEEL")
        self.send("WHEEL", scout_id="scout_2", session=second.session)
        self.assertEqual(self.results[-1]["status"], "BUSY")
        self.send("END")
        self.assertIsNone(self.fleet.owner)
        self.assertNotIn("WHEEL", peer.ops)

    def test_no_key_no_connection(self):
        self.d.key = self.key.with_suffix(".missing")
        self.fleet.tick()
        self.assertEqual(self.d.state, "KEY MISSING")
        self.connect.assert_not_called()
