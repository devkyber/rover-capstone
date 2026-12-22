"""Critical battery cut-off for autonomous driving (Layer 0).

A 6S LiPo is damaged by discharge much below 3.3 V per cell under load. The
mission returns home at 3.55 V (rover_autonomy mission_node low_cell_v) and the
Station warns at 3.5 V (rover.yaml battery_low_v). If the pack still reaches
critical_cell_v, this guard stops autonomy commands: the drive node ignores
/cmd_vel/nav and reports battery_critical, and the mission pauses. The operator
keeps teleop to drive the rover to a charger. Voltage sags under load, so the
cut-off needs the loaded cell voltage below the limit for hold_s, and it
latches until the pack reads clear_cell_v or more for clear_s (charged or
swapped). A missing battery report never trips it: the Pico link is not the
battery, and Layer 0 must keep running without it. Both timers need an
unbroken series of fresh readings: a gap longer than max_gap_s, or a reading
older than max_age_s, restarts the pending timer and leaves the latch as it is.
"""
import json
import time


class BatteryGuard:
    def __init__(self, critical_cell_v=3.3, hold_s=5.0, clear_cell_v=3.5, clear_s=10.0, max_gap_s=1.0):
        if not 0 < critical_cell_v < clear_cell_v:
            raise ValueError("battery cut-off needs 0 < critical_cell_v < clear_cell_v")
        self.critical_cell_v, self.hold_s = critical_cell_v, hold_s
        self.clear_cell_v, self.clear_s = clear_cell_v, clear_s
        self.max_gap_s = max_gap_s
        self.critical = False
        self.low_since = self.high_since = None
        self.cell_v = None
        self.last_at = None

    def update(self, cell_v, fresh=True, now=None):
        """Feed one loaded cell voltage; returns True while the cut-off holds."""
        now = time.monotonic() if now is None else now
        if not fresh or type(cell_v) not in (int, float) or not 2.0 < cell_v < 4.5:  # also rejects NaN, bool
            self.low_since = self.high_since = None  # no reading, a stale or a bad one: restart timers
            return self.critical
        if self.last_at is not None and now - self.last_at > self.max_gap_s:
            self.low_since = self.high_since = None
        self.last_at = now
        self.cell_v = cell_v
        if not self.critical:
            self.low_since = None if cell_v >= self.critical_cell_v else (now if self.low_since is None else self.low_since)
            if self.low_since is not None and now - self.low_since >= self.hold_s:
                self.critical, self.high_since = True, None
        else:
            self.high_since = None if cell_v < self.clear_cell_v else (now if self.high_since is None else self.high_since)
            if self.high_since is not None and now - self.high_since >= self.clear_s:
                self.critical, self.low_since = False, None
        return self.critical


def cell_voltage(data, max_age_ms=500):
    """(loaded cell voltage or None, fresh) from a /rover/battery JSON message.

    fresh is False when the Pico reports an INA226 reading older than
    max_age_ms (the same line repeated without a new measurement)."""
    try:
        msg = json.loads(data)
        if msg.get("status") != "ok":
            return None, False
        age = msg.get("age_ms")
        fresh = not (type(age) in (int, float) and age > max_age_ms)
        return float(msg["battery"]["cell_v"]), fresh
    except (TypeError, ValueError, KeyError, AttributeError):
        return None, False
