"""Offline tests for the integration surface and the Rover button adapter."""
import json
import time
import unittest
from unittest.mock import Mock, patch

from examples.rover_adapter import ScoutAdapter
from v22_scout import JumperLink, JumperButtons
from v22_scout.jumper import LinkError
from v22_scout.link import check_outputs


def frame(**kw):
    f = dict(ok=True, ready=True, wheel_on=False, load_on=False, servo_deg=0)
    f.update(kw)
    return f


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.link = JumperLink()
        self.link._data = dict(board=frame(), pose={"can_forward": True})
        self.link._stamp = time.monotonic()

    def test_stop_overrides_unexecuted_drive(self):
        self.assertIsNone(self.link.request("WHEEL"))
        self.assertTrue(self.link.keep_alive())
        a = self.link.request("WHEEL")
        self.assertEqual(self.link.result(a)["status"], "PENDING")
        self.assertIsNone(self.link.request("LOAD"))
        b = self.link.request("STOPW")
        c = self.link.request("STOPL")
        self.assertEqual(self.link.result(a)["status"], "CANCELLED")
        self.assertEqual(self.link.result(b)["status"], "CANCELLED")
        self.assertEqual(self.link.result(c)["command"], "STOP")
        self.assertEqual(self.link._next(0), "STOP")

    def test_expire_no_operator(self):
        self.link.control_alive(True)
        a = self.link.request("RELEASE")
        self.link._until = 0.
        self.assertEqual(self.link._next(0), "STATUS")
        self.assertEqual(self.link.result(a)["status"], "CANCELLED")
        self.link._data["board"]["wheel_on"] = True
        self.assertEqual(self.link._next(0), "STOP")

    def test_old_command_never_replayed(self):
        self.link.control_alive(True)
        a = self.link.request("LOAD")
        self.link._pending = (a, "LOAD", time.monotonic() - .11)
        self.assertEqual(self.link._next(0), "STATUS")
        self.assertEqual(self.link.result(a)["status"], "EXPIRED")

    def test_stale_snapshot_and_disconnect(self):
        self.link.control_alive(True)
        self.link._stamp -= .21
        s = self.link.state()
        self.assertIsNone(s["board"])
        self.assertFalse(s["connected"] or s["control_enabled"])
        self.assertEqual(s["state"]["phase"], "UNKNOWN")
        json.dumps(s, allow_nan=False)
        self.assertIsNone(self.link.request("LOAD"))
        self.assertTrue(self.link.close())

    def test_forbid_unexplained_outputs(self):
        for cmd, report in (("STATUS", frame(load_on=True)), ("LOCK", frame(servo_deg=110)),
                            ("STOP", frame(servo_deg=170)), ("LOAD", frame()),
                            ("PING", frame(wheel_on=True)), ("STOPW", frame(wheel_on=True))):
            with self.subTest(cmd=cmd), self.assertRaises(LinkError):
                check_outputs(cmd, frame(), report)
        check_outputs("LOCK", frame(), frame(servo_deg=80))
        check_outputs("LOAD", frame(), frame(ok=False))
        check_outputs("PING", frame(servo_deg=80), frame())
        check_outputs("STOPW", frame(wheel_on=True, load_on=True), frame(load_on=True))

    def test_neutral_after_connect_and_stale_held_button(self):
        fake = Mock()
        fake.control_alive.side_effect = lambda allowed: allowed
        buttons = JumperButtons(fake)
        for held, allowed in [({"WHEEL"}, True), (set(), True), ({"LOAD"}, True),
                              ({"LOAD"}, True), ({"LOAD"}, False), ({"LOAD"}, True),
                              (set(), True), ({"LOAD","RELEASE"}, True),
                              ({"RELEASE"}, True), ({"STOPW","STOPL"}, True)]:
            buttons.tick(held, allowed=allowed)
        self.assertEqual([c.args[0] for c in fake.request.call_args_list], ["LOAD", "STOP"])
        with self.assertRaises(ValueError):
            buttons.tick({"FORGED"}, allowed=True)
        fake.control_alive.assert_called_with(False)

    def test_example_no_motion_on_start_or_permission_loss(self):
        with patch("examples.rover_adapter.JumperLink") as factory:
            scout = ScoutAdapter("my.key")
            link = factory.return_value
            link.control_alive.side_effect = lambda flag: flag
            scout.start()
            for live, selected, estop, buttons in [(True,True,False,set()),
                    (True,True,False,{"LOCK"}), (False,True,False,{"LOAD"}),
                    (True,False,False,{"LOAD"}), (True,True,True,{"RELEASE"}),
                    (True,True,False,{"RELEASE"})]:
                scout.tick(operator_live=live, jumper_selected=selected,
                           emergency_stop=estop, pressed=buttons)
            link.request.assert_called_once_with("LOCK")
            scout.close()
            link.control_alive.assert_called_with(False)
            link.close.assert_called_once()
