"""Relative bearing of the upper end and elevation of the V22's Z axis."""
import math
import time

CALIBRATION_MS = 3000
MAX_ELEVATION = 85.0
LEVEL_DEG = 3.0
END_THRESHOLD = math.sin(math.radians(LEVEL_DEG))
UINT32 = 0xffffffff


def dot(a, b):
    return sum(i*j for i, j in zip(a, b))


def cross(a, b):
    x, y, z = a
    i, j, k = b
    return (y*k-z*j, z*i-x*k, x*j-y*i)


def unit(a):
    if (not isinstance(a, (list, tuple)) or len(a) != 3 or
            any(type(x) not in (float, int) or not -1.01 <= x <= 1.01 for x in a)):
        raise ValueError("Invalid orientation vector")
    n = math.sqrt(dot(a, a))
    if not .99 < n < 1.01:
        raise ValueError("Invalid orientation norm")
    return tuple(x/n for x in a)


def u32(v):
    return type(v) is int and 0 <= v <= UINT32


class Attitude:
    def __init__(self):
        self.reset()

    def reset(self):
        self.epoch = self.zero = self.heading = None
        self.end_sign = self.zero_sign = None
        self.stamp = self.received = None
        self.can_forward = False
        self.calibrating = False
        self._clear_samples()

    def _clear_samples(self):
        self._first_ms = None
        self._sin_sum = self._cos_sum = 0.

    def _recent(self):
        return self.received is not None and time.monotonic() - self.received < .16

    def set_forward(self):
        """Use one verified sample for an explicit programmatic reference."""
        if not (self._recent() and self.can_forward):
            return False
        self.zero = self.heading
        self.zero_sign = self.end_sign
        return True

    def begin_calibration(self):
        """Start a local average with the first new sample after the click."""
        if not (self._recent() and self.can_forward):
            return False
        self.zero = self.zero_sign = None
        self.can_forward = False
        self.calibrating = True
        self._clear_samples()
        return True

    def _collect(self, stationary, fresh):
        if not stationary or self.heading is None:
            self._clear_samples()
        elif fresh:
            if self._first_ms is None:
                self._first_ms = self.stamp
            # Average on a circle so +179 and -179 stay close to 180.
            angle = math.radians(self.heading)
            self._sin_sum += math.sin(angle)
            self._cos_sum += math.cos(angle)
        elapsed = 0 if self._first_ms is None else (self.stamp-self._first_ms) & UINT32
        if elapsed < CALIBRATION_MS:
            return (CALIBRATION_MS-elapsed) / 1000.
        if math.hypot(self._sin_sum, self._cos_sum) < 1e-6:
            self._clear_samples()  # No defined mean direction.
            return CALIBRATION_MS / 1000.
        self.zero = math.degrees(math.atan2(self._sin_sum, self._cos_sum))
        self.zero_sign = self.end_sign
        self.calibrating = False
        return None

    def update(self, f):
        d = dict(heading_deg=None, elevation_deg=None, tilt_deg=None, still=False,
                 can_forward=False, calibration_remaining_s=None, state="OFFLINE")

        def unavailable(status):
            self.reset()
            d["state"] = status
            return d

        if not f:
            return unavailable("OFFLINE")
        if f.get("imu_ok") is not True:
            return unavailable("NO IMU")
        if "att_state" not in f:
            return unavailable("OLD FW")
        status = f["att_state"]
        if status not in ("TRACKING", "STEADY"):
            return unavailable("CALIBRATING" if status == "CALIBRATING" else "DISTURBED")
        epoch, now, stamp = f.get("att_epoch"), f.get("ms"), f.get("imu_ms")
        if (not all(map(u32, (epoch, now, stamp))) or ((now-stamp) & UINT32) >= 20):
            return unavailable("NO IMU")
        try:
            up, ref = unit(f.get("att_up")), unit(f.get("att_ref"))
            if abs(dot(up, ref)) > .002:
                raise ValueError("Invalid orientation basis")
        except ValueError:
            return unavailable("NO IMU")
        received = time.monotonic()
        if self.epoch == epoch and self.stamp == stamp and not self._recent():
            return unavailable("NO IMU")
        if (self.epoch != epoch or self.stamp is None or ((stamp-self.stamp) & UINT32) > 250 or
                self.received is None or received - self.received > .25):
            self.reset()
        fresh = stamp != self.stamp
        if fresh:
            self.received = received
        self.epoch, self.stamp = epoch, stamp
        idle = not (f.get("wheel_on") or f.get("load_on") or f.get("servo_deg"))
        stationary = status == "STEADY" and idle
        self.can_forward = False
        # Both ends of Z can be the head. Keep the previous choice near level.
        vertical = up[2]
        if abs(vertical) >= END_THRESHOLD:
            self.end_sign = 1 if vertical > 0 else -1
            if self.zero is not None and self.zero_sign is None:
                # A flat start uses +Z provisionally. Resolve both signs together
                # at the first clear tilt, preserving any turn since calibration.
                self.zero_sign = self.end_sign
        elevation = math.degrees(math.asin(min(1., abs(vertical))))
        # V22 sends three components rounded to six decimals. Their combined
        # rounding error can shift an exact 85° pose by up to 0.00005°.
        if math.isclose(elevation, MAX_ELEVATION, rel_tol=0., abs_tol=.00005):
            elevation = MAX_ELEVATION
        d.update(still=stationary, elevation_deg=elevation, tilt_deg=90.-elevation)
        if elevation >= MAX_ELEVATION:
            self.heading = None
        else:
            # Average the fixed +Z bearing. ref x up points to the right.
            self.heading = math.degrees(math.atan2(cross(ref, up)[2], ref[2]))
        if self.calibrating:
            remaining = self._collect(stationary, fresh)
            if remaining is not None:
                d.update(state="CALIBRATING", calibration_remaining_s=remaining)
                return d
        if self.heading is None:
            d["state"] = "VERTICAL"
            return d
        d["can_forward"] = self.can_forward = stationary
        if self.zero is None:
            d["state"] = "SET ZERO"
        else:
            offset = 180. if self.end_sign != self.zero_sign else 0.
            d.update(heading_deg=(self.heading-self.zero+offset+180.) % 360.-180.,
                     state="STEADY" if stationary else "TRACKING")
        return d
