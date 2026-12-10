"""Pico battery monitor -> /rover/battery (JSON String, 10 Hz).

The Pico (old vehicle's firmware) sends one line every 50 ms:

    P,ms,bus,shunt,charge,pulse1,pulse2,pulse3,pulse4,flags,bad,age

bus and shunt are raw INA226 counts (1.25 mV and 2.5 uV per count), charge
is shunt counts x milliseconds. Flags: 1 failsafe, 2 no INA226 reading,
4 waiting for the Jetson's first servo command, 8 charge count has a gap.

This vehicle drives no servos from the Pico, so this node only listens. It
never sends S or N lines: the Pico keeps its outputs at the boot stop
pulse and stays in failsafe, which is expected here. The only line sent is
Z (restart the mAh count) when the Station asks for it on
/rover/battery/zero.

Published JSON: {"status": "ok"|"lost", "battery": {v, a, w, mah, cell_v}
or null, "age_ms": INA reading age}. "lost" = no line for 0.5 s.
"""
import json
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, String
import serial

BUS_V_PER_COUNT = 1.25e-3
SHUNT_V_PER_COUNT = 2.5e-6
FLAG_NO_BATTERY = 2
REPORT_TIMEOUT_S = 0.5


def parse(line, shunt_ohm, cells):
    """One P line -> (ms, battery dict or None, ina age ms), or None."""
    f = line.strip().split(",")
    if len(f) != 12 or f[0] != "P":
        return None
    try:
        ms, bus, shunt, charge, _, _, _, _, flags, _, age = (int(x) for x in f[1:])
    except ValueError:
        return None
    if flags & FLAG_NO_BATTERY:
        return ms, None, age
    v = bus * BUS_V_PER_COUNT
    a = shunt * SHUNT_V_PER_COUNT / shunt_ohm
    mah = charge * SHUNT_V_PER_COUNT / shunt_ohm / 3600.0
    return ms, {"v": round(v, 3), "a": round(a, 3), "w": round(v * a, 2),
                "mah": round(mah, 1), "cell_v": round(v / cells, 3)}, age


class PicoBattery(Node):
    def __init__(self):
        super().__init__("pico_battery")
        p = self.declare_parameter
        self.port = p("port", "/dev/pico").value
        self.shunt_ohm = p("shunt_ohm", 0.002).value
        self.cells = p("cells", 6).value
        self._lock = threading.Lock()
        self._report = None
        self._report_at = -1e9
        self._zero = False
        self._running = True
        self.pub = self.create_publisher(String, "/rover/battery", 10)
        self.create_subscription(Empty, "/rover/battery/zero", self._on_zero, 10)
        self.create_timer(0.1, self._publish)
        threading.Thread(target=self._run, daemon=True).start()

    def _on_zero(self, _):
        with self._lock:
            self._zero = True

    def _run(self):
        while self._running:
            try:
                port = serial.Serial(self.port, 115200, timeout=0.2, write_timeout=0.5)
            except (serial.SerialException, OSError) as e:
                self.get_logger().warn(f"cannot open {self.port}: {e}", throttle_duration_sec=30)
                time.sleep(2.0)
                continue
            self.get_logger().info(f"Pico on {self.port}")
            try:
                while self._running:
                    raw = port.readline()
                    if raw:
                        r = parse(raw.decode("ascii", "replace"), self.shunt_ohm, self.cells)
                        if r:
                            with self._lock:
                                self._report, self._report_at = r, time.monotonic()
                    with self._lock:
                        zero, self._zero = self._zero, False
                    if zero:
                        port.write(b"Z\n")
            except (serial.SerialException, OSError):
                self.get_logger().warn("Pico connection lost, retrying")
            finally:
                port.close()
            time.sleep(2.0)

    def _publish(self):
        with self._lock:
            r, at = self._report, self._report_at
        if r is None or time.monotonic() - at > REPORT_TIMEOUT_S:
            out = {"status": "lost", "battery": None, "age_ms": None}
        else:
            out = {"status": "ok", "battery": r[1], "age_ms": r[2]}
        self.pub.publish(String(data=json.dumps(out)))

    def destroy_node(self):
        self._running = False
        super().destroy_node()


def main():
    rclpy.init()
    node = PicoBattery()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():         # a SIGINT mid-spin can surface as RCLError
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
