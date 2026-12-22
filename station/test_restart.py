import http.client
import json
import threading
import unittest
from unittest.mock import patch

if __package__:
    from . import station, restart_guard
else:
    import station
    import restart_guard


class RestartTest(unittest.TestCase):
    def test_verified_parked_launchers_only(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as name:
            root = Path(name).resolve() / 'rover-staging' / 'stage'
            root.mkdir(parents=True)
            for script_name in ('start-flat-parked.sh','start-parked.sh','other.sh'):
                script = root / script_name
                script.write_text("export ROVER_START_ESTOP=1")
                with patch.object(restart_guard, 'active', return_value=True), \
                     patch.object(restart_guard.Path,'home',return_value=root.parent.parent), \
                     patch.object(restart_guard,'systemctl',side_effect=[
                         "no",str(root),f"argv[]=/bin/bash {script} ;"]), \
                     patch.object(restart_guard.subprocess,'run') as checked:
                    ok = restart_guard.verified_release()
                    self.assertEqual(ok,script_name != 'other.sh')
                    self.assertEqual(checked.called,ok)

    def test_parked(self):
        d = dict(estop=True, ready=False, error="starting")
        m = dict(estop=True, state="IDLE", goal=None)
        self.assertTrue(restart_guard.parked(d, m))
        for change in [dict(estop=False), dict(battery_critical=True), dict(ready=True),
                       dict(wheel_write=dict(moving=True, request_moving=False)),
                       dict(wheel_write=dict(moving=False, request_moving=True))]:
            self.assertFalse(restart_guard.parked({**d, **change}, m))
        for change in [dict(state="EXPLORE"), dict(goal=[0, 0]), dict(state="GOTO")]:
            self.assertFalse(restart_guard.parked(d, {**m, **change}))

    def test_preflight_is_read_only(self):
        with patch.object(station.subprocess, "run") as call:
            call.return_value.returncode = 0
            call.return_value.stdout = b"ROVER_RESULT=checked\n"
            self.assertEqual(station.guard("rover.local"), "checked")
            self.assertNotIn("--restart", call.call_args.args[0][-1])
            self.assertEqual(station.guard("-o ProxyCommand=x"), "address")
            call.assert_called_once()

    def test_station_endpoint(self):
        with station.StationServer(("127.0.0.1", 0), station.Handler) as server:
            server.rover = "rover.local"
            server.restart_lock = threading.Lock()
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            def post(rover="rover.local", parked=True, origin=None):
                conn = http.client.HTTPConnection(*server.server_address, timeout=2)
                try:
                    conn.request("POST", "/api/service/restart",
                                 json.dumps(dict(rover=rover, parked=parked)),
                                 {"Content-Type": "application/json",
                                  "Origin": origin or f"http://127.0.0.1:{server.server_port}"})
                    return json.loads(conn.getresponse().read())["result"]
                finally:
                    conn.close()
            try:
                with patch.object(station, "guard", return_value="ok") as run:
                    self.assertEqual(post(parked=False), "invalid")
                    self.assertEqual(post(rover="other"), "address")
                    self.assertEqual(post(origin="https://elsewhere.invalid"), "forbidden")
                    with server.restart_lock:
                        self.assertEqual(post(), "busy")
                    run.assert_not_called()
                    self.assertEqual(post(), "ok")
                    run.assert_called_once_with("rover.local", restart=True)
            finally:
                server.shutdown()
                thread.join()
