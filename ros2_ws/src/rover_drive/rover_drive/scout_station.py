"""Scout-only endpoint for a vehicle running a different Station release.

This process only publishes /scout/command. It never constructs StationLink
or advertises drive, flip, mission, recorder or rover E-STOP commands.
"""
import json
import socket
import socketserver
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from . import websocket
from .station_scout import ScoutRelay


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


class ScoutStation(Node):
    def __init__(self):
        super().__init__("scout_station")
        port = self.declare_parameter("port", 8002).value
        address = self.declare_parameter("bind", "0.0.0.0").value
        # A field IP may appear after startup. Allow loopback for local diagnostics.
        field_ip = self.declare_parameter("field_ip", "").value
        self.lock = threading.Lock()
        self.writers = set()
        self.scout = ScoutRelay(self, self.broadcast)
        self.create_timer(.025, self.update)
        station = self

        class Handler(socketserver.BaseRequestHandler):
            def handle(self):
                if field_ip and self.request.getsockname()[0] not in ("127.0.0.1", field_ip):
                    return
                self.request.settimeout(5)
                self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                try:
                    ws = websocket.accept(self.request)
                    if ws and ws.path == "/control":
                        station.serve(ws)
                except (OSError, ValueError, RecursionError):
                    pass

        self.server = Server((address, port), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def broadcast(self, text, telemetry=False):
        with self.lock:
            writers = list(self.writers)
        for writer in writers:
            writer.post(text, telemetry=telemetry)

    def update(self):
        if self.writers:
            data = self.scout.telemetry()
            self.broadcast(json.dumps(dict(type="telemetry", jumper=data,
                                cmd=dict(estop=not (data and data.get("allowed")))),
                                separators=(",", ":")), telemetry=True)

    def serve(self, ws):
        ws.send(json.dumps(dict(type="hello", scout=self.scout.open(ws))))
        writer = websocket.ControlWriter(ws)
        with self.lock:
            self.writers.add(writer)
        try:
            while True:
                text = ws.recv()
                if text is None:
                    return
                msg = json.loads(text)
                if not isinstance(msg, dict):
                    continue
                if msg.get("type") == "ping":
                    writer.post(json.dumps(dict(type="pong", id=msg.get("id"))))
                elif msg.get("type") == "jumper":
                    current = self.scout.telemetry()
                    self.scout.handle(ws, msg, not (current and current.get("allowed")))
        finally:
            with self.lock:
                self.writers.discard(writer)
            writer.stop()
            self.scout.close(ws)
            ws.close()

    def destroy_node(self):
        self.server.shutdown()
        self.server.server_close()
        super().destroy_node()


def main():
    rclpy.init()
    station = ScoutStation()
    try:
        rclpy.spin(station)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        station.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
