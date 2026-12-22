"""Local ROS 2 transport for the optional V22 bridge."""
import json
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from v22_scout.jumper import HOST, KEY_PATH, PORT
from .bridge import Device, Fleet


def encode(data):
    return String(data=json.dumps(data, allow_nan=False, separators=(",", ":")))


class ScoutBridge(Node):
    def __init__(self):
        super().__init__("scout_bridge")
        devices = []
        for i in (1, 2):
            name = f"scout_{i}"
            host = self.declare_parameter(f"{name}.host", HOST if i == 1 else "").value.strip()
            port = self.declare_parameter(f"{name}.port", PORT).value
            hint = self.declare_parameter(f"{name}.ip_hint", "").value.strip()
            mac = self.declare_parameter(f"{name}.wifi_mac", "").value.strip().lower()
            key = self.declare_parameter(f"{name}.key", str(
                KEY_PATH if i == 1 else KEY_PATH.with_name("v22-2.key"))).value
            if host:
                if any(d.host == host.lower() or d.key.resolve() == Path(key).expanduser().resolve() for d in devices):
                    raise ValueError("Configure distinct Scout hosts and pairing files")
                if hint and any(d.address.hint == hint or d.address.mac == mac for d in devices):
                    raise ValueError("Configure distinct Scout addresses")
                devices.append(Device(name, host, key, port, hint=hint, mac=mac))
        self.status = self.create_publisher(String, "/scout/status", 1)
        self.results = self.create_publisher(String, "/scout/result", 32)
        self.raw = self.create_publisher(String, "/scout/raw", 64)
        self.fleet = Fleet(devices, lambda result: self.results.publish(encode(result)))
        self.create_subscription(String, "/scout/command", self._command, 16)
        self.create_subscription(String, "/rover/drive_status", self._drive, 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/rover/estop", lambda m: self.fleet.set_estop(m.data), latched)
        self.create_timer(0.025, self._tick)

    def _drive(self, msg):
        self.fleet.drive_status(decode(msg).get("estop"))

    def _command(self, msg):
        self.fleet.handle(decode(msg))

    def _tick(self):
        self.status.publish(encode(self.fleet.tick()))
        for device in self.fleet.devices.values():
            for _ in range(min(len(device.raw), 4)):
                self.raw.publish(encode(device.raw.popleft()))


def decode(msg):
    try:
        data = json.loads(msg.data)
        return data if isinstance(data, dict) else {}
    except (ValueError, RecursionError):
        return {}


def main():
    rclpy.init()
    node = ScoutBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.fleet.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
