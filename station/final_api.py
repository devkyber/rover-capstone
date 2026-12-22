"""Restricted, loopback-only recording endpoint for the operator station."""
import json
from pathlib import Path
import queue
import re
import subprocess
import threading

LOCK = threading.Lock()
RESTART = threading.Lock()
PORT = 8768
ROVER = "192.168.0.200"
CAPTURE_HOSTS = (ROVER, "192.168.50.243")
ENDPOINT = "/api/final-capture"
CAPTURE = "python3 ~/rover-staging/final-capture-1217/final_capture.py "


def ssh(command, rover=ROVER):
    if rover not in CAPTURE_HOSTS:
        raise ValueError("Unknown recording address")
    return ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", "HostKeyAlias=192.168.50.243", "-o", "ConnectTimeout=4",
            "-i", str(Path.home() / ".ssh/id_ed25519_jetson"), "taeholee@" + rover, command]


class StatusLink:
    """Reuse one read-only SSH process across tabs. Each poll gets a new reply."""
    def __init__(self, rover=ROVER):
        self.rover = rover
        self.proc = None

    def read(self):
        with LOCK:
            for attempt in range(2):
                if not self.proc or self.proc.poll() is not None:
                    self.proc = subprocess.Popen(ssh(CAPTURE + "watch", self.rover), stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                p = self.proc
                try:
                    p.stdin.write(b"status\n")
                    p.stdin.flush()
                    replies = queue.Queue()
                    threading.Thread(target=lambda: replies.put(p.stdout.readline()), daemon=True).start()
                    reply = replies.get(timeout=5)
                    if not reply:
                        raise EOFError
                    return json.loads(reply)
                except (OSError, EOFError, ValueError, queue.Empty):
                    self.proc = None
                    p.kill()
                    p.wait(timeout=1)
                    p.stdout.close()
                    p.stdin.close()
                    if attempt:
                        raise OSError("Status connection lost")


STATUS = {host: StatusLink(host) for host in CAPTURE_HOSTS}


def restart_parked():
    """Only the pinned Jetson. Restarting cannot issue a motion command."""
    if not RESTART.acquire(blocking=False):
        return {"result": "busy"}
    try:
        setup = ('set -e; export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; '
                 'source /opt/ros/humble/setup.bash; '
                 'source /opt/rover-one/rover-releases/current/src/ros2_ws/install/setup.bash; '
                 'field=$(systemctl --user show rover-long-run -p WorkingDirectory --value); '
                 'test -f "$field/field_transport.xml"; '
                 'export FASTRTPS_DEFAULT_PROFILES_FILE="$field/field_transport.xml"; '
                 'exec python3 -B - --restart')
        with LOCK:
            r = subprocess.run(
                ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
                 "-o", "HostKeyAlias=192.168.50.243", "-o", "ConnectTimeout=4",
                 "-i", str(Path.home() / ".ssh/id_ed25519_jetson"), "taeholee@" + ROVER, setup],
                input=Path(__file__).with_name("restart_guard.py").read_bytes(),
                capture_output=True, timeout=150)
        if r.returncode == 0:
            for line in r.stdout.decode(errors="replace").splitlines():
                if line.startswith("ROVER_RESULT="):
                    return {"result": line.split("=", 1)[1]}
        return {"result": "unconfirmed"}
    finally:
        RESTART.release()


def remote(action, token, rover=ROVER):
    if RESTART.locked() and action != "status":
        return {"error": "Restart in progress"}
    if action in ("ab_A", "ab_B", "ab_off", "ab_status"):
        if rover != ROVER:
            raise ValueError("Wrong trial address")
        command = ("python3 ~/rover-staging/long151147-1216-1206/field-tyre12g-ab/"
                   "src/rover_autonomy/rover_autonomy/side_trial.py " + action)
    elif action in ("start", "stop", "status"):
        command = CAPTURE + action
    else:
        raise ValueError("Unknown action")
    if action == "stop":
        if not isinstance(token, str) or not re.fullmatch("[0-9a-f]{32}", token):
            raise ValueError("Invalid session")
        command += " " + token
    with LOCK:
        result = subprocess.run(
            ssh(command, rover),
            capture_output=True, check=True, timeout=12)
    return json.loads(result.stdout)


def handle(h):
    origin = h.headers.get("Origin")
    if (h.server.server_address != ("127.0.0.1", PORT)
            or h.client_address[0] != "127.0.0.1" or h.server.rover not in CAPTURE_HOSTS
            or h.headers.get("Host") not in (f"localhost:{PORT}", f"127.0.0.1:{PORT}")
            or origin not in {f"http://{host}:{port}" for host in ("127.0.0.1", "localhost")
                              for port in (8765, 8766, PORT)}):
        h.send_error(403)
        return
    if h.command == "OPTIONS":
        h.send_response(204)
        h.send_header("Access-Control-Allow-Methods", "POST")
        h.send_header("Access-Control-Allow-Headers", "Content-Type")
    else:
        try:
            length = int(h.headers.get("Content-Length", 0))
            if not 0 < length <= 512 or h.headers.get_content_type() != "application/json":
                raise ValueError("Invalid request")
            req = json.loads(h.rfile.read(length))
            if not isinstance(req, dict) or req.get("rover") not in CAPTURE_HOSTS:
                raise ValueError("Wrong rover")
            rover, action = req["rover"], req.get("action")
            if action not in ("status", "start", "stop") and (rover != ROVER or h.server.rover != ROVER):
                raise ValueError("Unsupported action for recording address")
            if action == "restart" and req.get("parked") is True:
                value = restart_parked()
            elif action == "status":
                value = STATUS[rover].read()
            else:
                value = remote(action, req.get("token"), rover)
        except ValueError:
            value = {"error": "Invalid recording request"}
        except (OSError, subprocess.SubprocessError):
            value = {"error": "Jetson unreachable. Recording state unknown."}
        body = json.dumps(value).encode()
        h.send_response(200 if value.get("phase") or value.get("session") or value.get("result") else 409)
        h.send_header("Content-Type", "application/json")
        h.send_header("Content-Length", str(len(body)))
    h.send_header("Access-Control-Allow-Origin", origin)
    h.send_header("Vary", "Origin")
    h.end_headers()
    if h.command != "OPTIONS":
        h.wfile.write(body)
