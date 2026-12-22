import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import final_api
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "jetson"))
import final_capture as capture


class FinalTests(unittest.TestCase):
    def test_poweron_recording_target(self):
        addr = "192.168.50.243"
        with patch.object(subprocess, "run") as run:
            run.return_value.stdout = b'{"phase":"recording"}'
            for action in ("status", "start", "stop"):
                final_api.remote(action, "b" * 32, addr)
                args = run.call_args.args[0]
                self.assertEqual(args[-2], "taeholee@" + addr)
                self.assertIn("StrictHostKeyChecking=yes", args)
            with self.assertRaises(ValueError):
                final_api.remote("start", None, "192.168.50.244")
            with self.assertRaises(ValueError):
                final_api.remote("ab_A", None, addr)
            self.assertEqual(run.call_count, 3)
        self.assertIsNot(final_api.STATUS[addr], final_api.STATUS[final_api.ROVER])

    def test_fresh_status_reuses_read_only_connection(self):
        with patch.object(subprocess, "Popen") as popen:
            proc = popen.return_value
            proc.poll.return_value = None
            proc.stdout.readline.side_effect = [b'{"phase":"starting"}', b'{"phase":"recording"}']
            link = final_api.StatusLink()
            self.assertEqual(link.read()["phase"], "starting")
            self.assertEqual(link.read()["phase"], "recording")
            self.assertEqual(popen.call_count, 1)
            self.assertTrue(popen.call_args.args[0][-1].endswith("final_capture.py watch"))
            self.assertEqual(proc.stdin.write.call_count, 2)
            proc.stdin.write.assert_called_with(b"status\n")

    def test_load_monitor(self):
        m = capture.LoadMonitor()
        self.assertFalse(m.settled(0))
        def sample(t, cpu, age=.12):
            m.update("depth", {"age_s": age}, t)
            m.update("drive", {}, t)
            m.update("cpu", {"cpu_pct_by_core": {"a": cpu, "b": None}}, t)
            return m.check(t)
        self.assertEqual(sample(0, 97), "Load high")
        self.assertFalse(sample(1, 75))
        self.assertTrue(m.settled(1))
        self.assertFalse(m.settled(1.6))
        for i in range(2, 6):
            self.assertEqual(sample(i, 96), "Load high")
        self.assertIn("stopped", sample(6, 96))
        self.assertFalse(sample(7, 70))
        self.assertEqual(sample(8, 70, None), "Load high")
        self.assertIn("delay", m.check(12))

    def test_navigation_pin(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            bag = root / "boot" / "bag" / "bag_0.mcap"
            bag.parent.mkdir(parents=True)
            bag.write_bytes(b"live")
            meta = dict(run_id="boot", session_dir=str(bag.parent.parent), status="recording", active=True)
            with patch.object(capture, "ROOT", root):
                with self.assertRaises(RuntimeError):
                    capture.link_navigation(root, dict(meta, active=False))
                with self.assertRaises(RuntimeError):
                    capture.link_navigation(root, dict(meta, run_id="../boot"))
                pinned = capture.link_navigation(root, meta)
                bag.write_bytes(b"closed")
                self.assertEqual(pinned.read_bytes(), b"closed")
                self.assertNotIn("/rover/wheel_states", capture.CAMERA)

    def test_remux_failure_keeps_video(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(subprocess, "run", side_effect=OSError):
            root = Path(tmp)
            (root / "edit").mkdir()
            source = root / "original.mp4"
            source.write_bytes(b"original")
            data = {"warnings": []}
            capture.save_edit(source, root, data)
            self.assertTrue(data["warnings"])
            self.assertEqual((root / "edit/RGB.mp4").read_bytes(), b"original")

    def test_endpoint_rejects_non_capture_actions(self):
        with patch.object(subprocess, "run") as run:
            for action, token in [("explore", None), ("stop", "a" * 32 + " "), ("stop", None)]:
                with self.assertRaises(ValueError):
                    final_api.remote(action, token)
            run.assert_not_called()

    def test_cli_uses_fixed_target(self):
        with patch.object(subprocess, "run") as run:
            run.return_value.stdout = b'{"phase":"idle"}'
            final_api.remote("status", "; echo bad")
            args = run.call_args.args[0]
            self.assertEqual(args[-2], "taeholee@" + final_api.ROVER)
            self.assertTrue(args[-1].endswith("final_capture.py status"))

    def test_partial_save(self):
        preroll = dict(phase="saved", skipped=3, mp4_preroll=3)
        capture.quality(preroll)
        self.assertEqual(preroll["phase"], "saved")
        info = dict(phase="saved", skipped=2, scout_gap=True)
        capture.quality(info)
        capture.quality(info)
        self.assertEqual(info["phase"], "check")
        self.assertEqual(len(info["warnings"]), 2)

    @unittest.skipIf(sys.platform == "win32", "Jetson file lock")
    def test_session_ownership_and_disk(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with patch.multiple(capture, ROOT=root, HERE=root, STATE=root / "state.json"), \
                    patch.object(capture, "free", return_value=24), patch.object(subprocess, "run") as run:
                with self.assertRaises(ValueError):
                    capture.request("start")
                token = "a" * 32
                capture.STATE.write_text(json.dumps({"phase": "recording", "token": token}))
                self.assertEqual(capture.request("start")["token"], token)
                with self.assertRaises(ValueError):
                    capture.request("stop", "b" * 32)
                self.assertEqual(capture.request("stop", token)["phase"], "saving")
                self.assertTrue((root / ("stop-" + token)).exists())
                run.assert_not_called()
