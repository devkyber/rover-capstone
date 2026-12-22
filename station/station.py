"""
The operator station. Run it on the laptop:

    python3 station/station.py --rover rover.local          # home Wi-Fi
    python3 station/station.py --rover 192.168.0.200        # field router

It serves station/web/ at http://localhost:8765 and opens it in the browser.
The page connects straight to the rover's station_link node (port 8000) for
telemetry, commands and video.

The page is served from the laptop, not the rover, because the browser's
H.264 decoder (WebCodecs) is only enabled on https or localhost.
Use Chrome or Edge. ?view=control gives controls only, ?view=monitor a
passive dashboard. Adapted from devkyber/Rover station/station.py; the Clegg
receiver and sensor preview are not part of this vehicle.
"""
import argparse
import functools
import final_api
import http.client
import http.server
import ipaddress
import json
from pathlib import Path
import subprocess
import threading
import os
import sys
import time
import urllib.parse
import webbrowser

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")


def guard(rover, *, restart=False):
    """Only the operator-supplied local launch argument can select a host."""
    if rover != "rover.local":
        try:
            ipaddress.IPv4Address(rover)
        except ValueError:
            return "address"
    setup = ("export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; "
             "source /opt/ros/humble/setup.bash && "
             "source /opt/rover-one/rover-releases/current/src/ros2_ws/install/setup.bash && "
             "export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/rover-one/rover-releases/current/src/"
             "ros2_ws/install/share/rover_drive/config/fastdds_udp.xml && "
             "exec /usr/bin/python3 -")
    if restart:
        setup += " --restart"
    try:
        result = subprocess.run(
            ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
             "-o", "ConnectTimeout=5", "-i", str(Path.home()/".ssh"/"id_ed25519_jetson"),
             "taeholee@" + rover, setup],
            input=Path(__file__).with_name("restart_guard.py").read_bytes(),
            capture_output=True, timeout=145)
    except (OSError, subprocess.TimeoutExpired):
        return "unconfirmed"
    if result.returncode == 0:
        for line in result.stdout.decode(errors="replace").splitlines():
            if line.startswith("ROVER_RESULT="):
                return line.split("=", 1)[1]
    return "unconfirmed"


class StationServer(http.server.ThreadingHTTPServer):
    # On Windows SO_REUSEADDR can let another server bind the same endpoint.
    allow_reuse_address = os.name != "nt"


class Handler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        # Always load the files as they are on disk now.
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, *args):
        pass

    # The page reports its own JavaScript errors and each load here, so a
    # browser problem shows in this terminal (Safari has no remote console).
    _seen = {}

    def restart_request(self):
        host = self.headers.get("Host")
        port = self.server.server_port
        if (self.server.server_address[0] != "127.0.0.1" or self.client_address[0] != "127.0.0.1"
                or host not in (f"127.0.0.1:{port}", f"localhost:{port}")
                or self.headers.get("Origin") != f"http://{host}"
                or self.headers.get_content_type() != "application/json"):
            return "forbidden"
        try:
            n = int(self.headers.get("Content-Length", 0))
            data = json.loads(self.rfile.read(n)) if 0 < n <= 256 else None
        except (OSError, ValueError):
            return "invalid"
        if not isinstance(data, dict) or data.get("parked") is not True:
            return "invalid"
        if not self.server.rover or data.get("rover") != self.server.rover:
            return "address"
        if not self.server.restart_lock.acquire(blocking=False):
            return "busy"
        try:
            return guard(self.server.rover, restart=True)
        finally:
            self.server.restart_lock.release()

    def do_OPTIONS(self):
        if self.path == final_api.ENDPOINT:
            return final_api.handle(self)
        self.send_error(404)

    def do_POST(self):
        if self.path == final_api.ENDPOINT:
            return final_api.handle(self)
        if self.path == "/api/service/restart":
            result = self.restart_request()
            body = json.dumps({"result": result}).encode()
            self.send_response(200 if result == "ok" else 403 if result == "forbidden" else 409)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path != "/client-log":
            self.send_error(404)
            return
        try:
            n = int(self.headers.get("Content-Length", 0))
            entry = json.loads(self.rfile.read(min(n, 8192)) or b"{}")
        except (ValueError, OSError):
            entry = {}
        text = str(entry.get("text", ""))[:600]
        count = Handler._seen.get(text, 0) + 1
        Handler._seen[text] = count
        if count == 1 or count in (10, 100, 1000):      # no flood from a per-frame error
            repeat = f" (x{count})" if count > 1 else ""
            print(time.strftime("%H:%M:%S"), f"[page {entry.get('kind', '?')}]{repeat}", text,
                  file=sys.stderr, flush=True)
        self.send_response(204)
        self.end_headers()


def station_running(port):
    """Reuse a local server only if it serves this checkout's Station page."""
    with open(os.path.join(WEB_DIR, "index.html"), "rb") as page:
        expected = page.read()
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=1)
    try:
        connection.request("GET", "/")
        response = connection.getresponse()
        return response.status == 200 and response.read(len(expected) + 1) == expected
    except (OSError, http.client.HTTPException):
        return False
    finally:
        connection.close()


def main():
    ap = argparse.ArgumentParser(description="Serve the rover station page on this laptop.")
    ap.add_argument("--rover", default="", help="rover address, e.g. rover.local or 192.168.0.200")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--bind", default="127.0.0.1",
                    help="listen address; a LAN address serves phones (no video there)")
    ap.add_argument("--no-browser", action="store_true", help="do not open the browser")
    ap.add_argument("--reuse", action="store_true", help="open an existing local Station if one is already running")
    args = ap.parse_args()

    page_host = "localhost" if args.bind == "127.0.0.1" else args.bind
    url = f"http://{page_host}:{args.port}/"
    if args.rover:
        url += "?rover=" + urllib.parse.quote(args.rover)
    try:
        server = StationServer(
            (args.bind, args.port), functools.partial(Handler, directory=WEB_DIR))
    except OSError:
        if not args.reuse or args.bind != "127.0.0.1" or not station_running(args.port):
            raise
        print(f"Station page already running: {url}")
        if not args.no_browser:
            webbrowser.open(url)
        return
    server.rover = args.rover
    server.restart_lock = threading.Lock()
    print(f"Station page: {url}    (Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
