"""Passive V22 phase estimates. No control output, no latch or contact sensor.

A fresh release counter edge opens a short observation window. Only a sustained
low specific force can start a flight estimate, and only a subsequent return of
force followed by continuous rest can settle it. Thresholds below are initial
heuristics for 416 Hz samples, not calibrated for shock, rotation or soft soil.
These estimates are for display/logging only, never a permission to actuate.
"""
from math import hypot, isfinite

_MASK = (1 << 32) - 1
_MAX_FRAME_MS = 125
_MAX_SAMPLE_US = 20_000
_RELEASE_MS = 1_000
_AIR_MS = 3_000
_SETTLE_MS = 6_000
_FREEFALL_US = 35_000
_SUPPORT_US = 30_000
_STILL_US = 350_000


def _u32(x):
    return type(x) is int and 0 <= x <= _MASK


def _elapsed(now, then):
    return (now - then) & _MASK


def _valid(frame):
    return (isinstance(frame, dict)
            and all(_u32(frame.get(k)) for k in ("ms", "imu_ms", "jump_id", "jump_ms"))
            and (frame["jump_id"] or not frame["jump_ms"])
            and all(type(frame.get(k)) is bool
                    for k in ("ready", "wheel_on", "load_on", "load_seen", "imu_ok"))
            and isinstance(frame.get("reason"), str)
            and type(frame.get("servo_deg")) is int
            and frame["servo_deg"] in (0, 80, 90, 110, 170)
            and not (frame["servo_deg"] and (frame["load_on"] or frame["wheel_on"]))
            and "load_total" in frame
            and (frame["load_total"] is None or
                 (type(frame["load_total"]) is int and abs(frame["load_total"]) <= _MASK)))


def _activity(frame):
    if frame["load_on"]:
        return "LOADING", "Loader output active."
    if frame["wheel_on"]:
        return "WHEEL_ACTIVE", "Wheel output active."
    return {
        80: ("LOCKING", "Lock pulse active. Waiting for the encoder reference."),
        90: ("CENTERING", "Center pulse active."),
        110: ("RELEASE_COMMAND", "Release pulse active. No new jump observed."),
        170: ("PULLING", "Pull pulse active."),
    }.get(frame["servo_deg"])


class PhaseEstimator:
    """Call update(frame, samples) once per reply, in order. Reset on reconnect.

    Each sample is (uint32 us, idle, ax, ay, az, gx, gy, gz) in g and deg/s.
    imu_ms labels the latest sample in a reply, not the time of receipt.
    Pass gap=True for a missing packet or FIFO overflow. An empty batch is
    permitted only when the board still reports the same fresh sample.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self._ms = self._imu_ms = self._us = None
        self._jump = self._when = None
        self._reference = False
        self._motion = "UNKNOWN"
        self._g = self._rate = None
        self._quiet = self._rest_vector = None
        self._clear_flight()

    def _clear_flight(self):
        self._stage = self._low = self._support = None

    def _result(self, phase, detail):
        return dict(phase=phase, detail=detail, jump_id=self._jump,
                    reference_set=self._reference, motion=self._motion,
                    accel_g=self._g, gyro_dps=self._rate)

    def _unknown(self, detail):
        # Discard the event baseline too: never replay a release across a gap.
        self.reset()
        return self._result("UNKNOWN", detail)

    def _observe(self, row, latest_us):
        us, idle, ax, ay, az, gx, gy, gz = row
        if (not _u32(us) or type(idle) is not bool or
                not all(type(v) in (int, float) and isfinite(v) for v in row[2:]) or
                (self._us is not None and not 0 < _elapsed(us, self._us) <= _MAX_SAMPLE_US)):
            raise ValueError("bad IMU sample")
        self._us = us
        self._g, self._rate = hypot(ax, ay, az), hypot(gx, gy, gz)
        if not isfinite(self._g) or not isfinite(self._rate):
            raise ValueError("bad IMU magnitude")
        if idle and abs(self._g - 1) <= .10 and self._rate <= 4:
            # Constant |a| alone can also describe a rocking chassis.
            if (self._quiet is None or
                    hypot(*(a-b for a, b in zip(row[2:5], self._rest_vector))) > .055):
                self._quiet = us
                self._rest_vector = row[2:5]
            self._motion = "STILL" if _elapsed(us, self._quiet) >= _STILL_US else "UNCONFIRMED"
        else:
            self._quiet = None
            self._motion = "MOVING" if abs(self._g - 1) > .15 or self._rate > 8 else "UNCONFIRMED"

        if self._stage not in ("RELEASE_COMMAND", "AIRBORNE", "LANDING_CANDIDATE"):
            return
        # A reply to the release can include samples from before that command.
        # Align the two wrapping clocks via the latest IMU timestamp and skip
        # the ambiguous millisecond at the boundary.
        age = _elapsed(self._imu_ms, self._when)
        sample_age_us = age * 1000 - _elapsed(latest_us, us)
        if age > _SETTLE_MS or sample_age_us < 1000:
            return
        # A packet can straddle a timeout. New samples after the deadline
        # must not retroactively validate a missed flight or contact.
        if ((self._stage == "RELEASE_COMMAND" and sample_age_us > 1000*_RELEASE_MS) or
                (self._stage == "AIRBORNE" and sample_age_us > 1000*_AIR_MS)):
            return

        if self._g < .35:
            self._support = None
            if self._low is None:
                self._low = us
            if _elapsed(us, self._low) >= _FREEFALL_US:
                self._stage = "AIRBORNE"  # Includes a bounce before settling.
            return
        self._low = None
        if self._stage == "AIRBORNE":
            if self._g < .75:
                self._support = None
            else:
                if self._support is None:
                    self._support = us
                if self._g >= 1.8 or _elapsed(us, self._support) >= _SUPPORT_US:
                    self._stage = "LANDING_CANDIDATE"
        if self._stage == "LANDING_CANDIDATE" and self._motion == "STILL":
            self._stage = "SETTLED"

    def update(self, frame, samples, *, gap=False):
        """Return a fresh, JSON-compatible snapshot; no commands or clock reads."""
        if gap or not _valid(frame) or frame.get("imu_gap", False):
            return self._unknown("Telemetry gap or invalid state.")
        ms, imu_ms = frame["ms"], frame["imu_ms"]
        if not frame["imu_ok"] or _elapsed(ms, imu_ms) >= 20:
            return self._unknown("IMU missing or stale.")
        event, when = frame["jump_id"], frame["jump_ms"]
        if self._ms is not None:
            dt = _elapsed(ms, self._ms)
            if (dt > _MAX_FRAME_MS or _elapsed(imu_ms, self._imu_ms) > _MAX_FRAME_MS + 20 or
                    (event == self._jump and when != self._when)):
                return self._unknown("Discontinuous telemetry.")
            if event != self._jump:
                if (event != ((self._jump + 1) & _MASK or 1) or _elapsed(ms, when) > dt or
                        self._stage in ("AIRBORNE", "LANDING_CANDIDATE") or
                        frame["load_seen"] or frame["servo_deg"] not in (0, 110) or
                        frame["load_on"] or frame["wheel_on"]):
                    return self._unknown("Unobserved or inconsistent release.")
                self._clear_flight()
                self._stage = "RELEASE_COMMAND"

        previous_imu_ms = self._imu_ms
        self._ms, self._imu_ms = ms, imu_ms
        self._jump, self._when = event, when
        self._reference = frame["load_total"] is not None and frame.get("enc_ok", True) is True
        if not frame["ready"]:
            self._clear_flight()
            self._quiet = self._us = self._g = self._rate = None
            self._motion = "UNKNOWN"
            return self._result("FAULT", "Board not ready: " + frame["reason"])

        try:
            rows = tuple(samples)
            if not rows and (self._us is None or imu_ms != previous_imu_ms):
                return self._unknown("Missing IMU samples.")
            for row in rows:
                self._observe(row, rows[-1][0])
        except (IndexError, KeyError, TypeError, ValueError, OverflowError):
            return self._unknown("Discontinuous or invalid IMU samples.")

        activity = _activity(frame)
        if activity and frame["servo_deg"] != 110:
            self._clear_flight()
            return self._result(*activity)
        age = _elapsed(ms, when)
        if self._stage == "RELEASE_COMMAND":
            if age > _RELEASE_MS:
                return self._unknown("Release observed without sustained low force.")
            return self._result(self._stage, "Release observed. Liftoff unconfirmed.")
        if self._stage == "AIRBORNE":
            if age > _AIR_MS:
                return self._unknown("Flight estimate expired.")
            return self._result(self._stage, "Sustained low force after release.")
        if self._stage == "LANDING_CANDIDATE":
            if age > _SETTLE_MS:
                return self._unknown("No sustained rest after apparent contact.")
            return self._result(self._stage, "Force returned. Waiting for sustained rest.")
        if self._stage == "SETTLED":
            if self._motion == "STILL" and not activity and not frame["load_seen"]:
                return self._result(self._stage, "Estimated rest after flight.")
            self._clear_flight()
        if activity:
            return self._result(*activity)
        if self._motion == "MOVING":
            return self._result("MOVING", "Motion detected by IMU.")
        if not self._reference:
            return self._result("AWAITING_LOCK", "No valid load reference.")
        if frame["load_seen"]:
            return self._result("LOAD_SEEN", "Loader ran. Mechanical load unverified.")
        return self._result("REFERENCED", "Encoder reference available.")
