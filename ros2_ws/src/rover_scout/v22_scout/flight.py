"""Display-only, equal-height jump estimates in the calibrated ground frame."""
from bisect import bisect_left
from collections import deque
import csv
from dataclasses import dataclass
import math
from pathlib import Path

from .attitude import MAX_ELEVATION, UINT32, u32

G = 9.80665
MM_PER_COUNT = math.pi * 5.0 / 11836.92
MASS_G = 243.2
DEFAULT_EFFICIENCY = .631  # Assumed conversion, editable as a percentage.
ENERGY_FILE = Path(__file__).resolve().with_name("energy.csv")
EVENT_FIELDS = {"load_total", "load_seen", "jump_id", "jump_ms", "jump_counts"}
MAX_POSE_AGE_MS = 125


def number(value, low, high):
    return type(value) in (int, float) and low <= value <= high


def is_count(value):
    return type(value) is int and -UINT32 <= value <= UINT32


def travel(counts):
    if not is_count(counts):
        raise ValueError("No load reference. Lock 80° sets 0 mm.")
    return abs(counts) * MM_PER_COUNT


class EnergyCurve:
    """Six battens together. The third column is already in joules."""
    def __init__(self, path=ENERGY_FILE):
        self.mm, self.j = [], []
        with Path(path).open(encoding="utf-8-sig", newline="") as f:
            rows = csv.reader(f, strict=True)
            if next(rows, None) != ["deformation_mm", "end_gap_mm", "input_energy_6_battens_J"]:
                raise ValueError("Check energy.csv headers.")
            for row in rows:
                mm, gap, j = map(float, row)
                if (not all(math.isfinite(v) and v >= 0 for v in (mm, gap, j))
                        or abs(mm+gap-500) > 1e-5
                        or self.mm and (mm <= self.mm[-1] or j < self.j[-1])):
                    raise ValueError("Invalid energy.csv row.")
                self.mm.append(mm)
                self.j.append(j)
        if (len(self.mm) != 731 or self.mm[0] != 0 or self.j[0] != 0
                or abs(self.mm[-1]-370.4610566037736) > 1e-8):
            raise ValueError("Incomplete six-batten energy.csv.")

    def energy(self, mm):
        if not number(mm, self.mm[0], self.mm[-1]):
            raise ValueError(f"Outside CSV range (0–{self.mm[-1]:.3f} mm).")
        i = bisect_left(self.mm, mm)
        if self.mm[i] == mm:
            return self.j[i]
        ratio = (mm-self.mm[i-1]) / (self.mm[i]-self.mm[i-1])
        return self.j[i-1] + ratio*(self.j[i]-self.j[i-1])


@dataclass(frozen=True)
class Flight:
    id: int
    mode: str
    x0: float
    y0: float
    x: float
    y: float
    h: float
    t: float
    az: float
    el: float
    mm: float
    j: float
    v: float
    kinetic: float

    @property
    def distance(self):
        return math.hypot(self.x-self.x0, self.y-self.y0)

    @property
    def radius(self):
        return math.hypot(self.x, self.y)

    @property
    def bearing(self):
        return math.degrees(math.atan2(self.y, self.x)) if self.radius > 1e-6 else None

    def point(self, fraction):
        """Fraction of flight time, from launch at 0 to landing at 1."""
        return (self.x0+fraction*(self.x-self.x0), self.y0+fraction*(self.y-self.y0),
                4*self.h*fraction*(1-fraction))

    def wire(self):
        return {k: float(f"{v:.9g}") if type(v) is float else v
                for k, v in vars(self).items() if k != "kinetic"}


def predict(curve, counts, mass_g, efficiency, az, el, *, origin=(0., 0.), event=0, mode="preview"):
    if curve is None:
        raise ValueError("Check the supplied energy.csv.")
    mm = travel(counts)
    return _solve(curve, mm, mass_g, efficiency, az, el, origin, event, mode)


def _solve(curve, mm, mass_g, efficiency, az, el, origin, event, mode):
    j = curve.energy(mm)
    if not j:
        raise ValueError("No stored energy at this displacement.")
    if mass_g != MASS_G:
        raise ValueError(f"Scout mass is fixed at {MASS_G:g} g.")
    if not number(efficiency, 0, 1) or not efficiency:
        raise ValueError("Efficiency must be above 0 and at most 1.")
    if not number(az, -180, 180) or not number(el, 0, MAX_ELEVATION) or el >= MAX_ELEVATION:
        raise ValueError("A fresh heading and elevation are required.")
    if el == 0:
        raise ValueError("Elevation must be above 0°.")
    speed = math.sqrt(2*efficiency*j/(MASS_G/1000))
    azimuth, elevation = math.radians(az), math.radians(el)
    vz = speed*math.sin(elevation)
    duration = 2*vz/G
    height = vz*vz/(2*G)
    distance = speed*math.cos(elevation)*duration
    x0, y0 = origin
    x, y = x0+distance*math.cos(azimuth), y0+distance*math.sin(azimuth)
    if not all(map(math.isfinite, (speed, duration, height, x, y))) or distance <= 0:
        raise ValueError("Check mass and energy values.")
    return Flight(event, mode, x0, y0, x, y, height, duration, az, el, mm, j, speed, efficiency*j)


class FlightTracker:
    """Use the firmware event counter once per release. Never synthesize an event."""
    @property
    def mass_g(self):
        return MASS_G

    def __init__(self, *, efficiency=DEFAULT_EFFICIENCY, path=ENERGY_FILE):
        self.efficiency = efficiency
        try:
            self.curve = EnergyCurve(path)
        except (OSError, ValueError, csv.Error):
            self.curve = None
        self.history = deque(maxlen=12)
        self.reset()

    def reset(self):
        self.last_id = None
        self.reset_origin()
        self.message = "Waiting for telemetry."

    def reset_origin(self):
        self.origin = (0., 0.)
        self.history.clear()
        self.previous = self.current = self.frozen = None
        self.current_mm = self.current_j = None
        self.error = None
        self.message = "Waiting for calibration."

    def _lost(self, reason):
        # A skipped or unobservable launch makes subsequent absolute coordinates
        # unknowable. A new heading calibration starts a new local frame.
        self.current = self.previous = self.frozen = None
        self.history.clear()
        self.error = self.message = reason

    def _flight(self, counts, angles, mode):
        return predict(self.curve, counts, self.mass_g, self.efficiency, *angles,
                       origin=self.origin, event=self.last_id, mode=mode)

    def update(self, f, pose, received):
        self.current = None
        self.current_mm = self.current_j = None
        if not EVENT_FIELDS.issubset(f):
            self.previous = None
            self.message = "Update FW for jump estimates."
            return
        if (not u32(f["jump_id"]) or not u32(f["jump_ms"]) or not u32(f.get("ms"))
                or type(f["load_seen"]) is not bool
                or any(f[k] is not None and not is_count(f[k]) for k in ("load_total", "jump_counts"))):
            self.previous = None
            self.message = "Invalid encoder or release data."
            return
        if f.get("enc_ok") is True and is_count(f["load_total"]):
            self.current_mm = travel(f["load_total"])
            if self.curve and self.current_mm <= self.curve.mm[-1]:
                self.current_j = self.curve.energy(self.current_mm)
        old_id, self.last_id = self.last_id, f["jump_id"]
        # A snapshot at connection may contain a historical jump, never replay it.
        changed = old_id is not None and old_id != self.last_id
        before, self.previous = self.previous, None
        if self.error:
            self.message = self.error
            return
        if changed:
            when = f["jump_ms"]
            # Firmware skips zero on wrap. Zero is the startup sentinel.
            if self.last_id != (((old_id+1) & UINT32) or 1):
                self._lost("Missed a jump. Recalibrate.")
                return
            if (before is None or not 0 <= received-before[0] <= MAX_POSE_AGE_MS/1000
                    or ((when-before[1]) & UINT32) > MAX_POSE_AGE_MS
                    or ((f["ms"]-when) & UINT32) > MAX_POSE_AGE_MS
                    or ((f["ms"]-before[1]) & UINT32) > MAX_POSE_AGE_MS):
                self._lost("No fresh pre-release pose. Recalibrate.")
                return
            try:
                self.frozen = self._flight(f["jump_counts"], before[2], "jump")
            except ValueError as exc:
                self._lost(str(exc))
                return
            self.history.append(self.frozen)
            self.origin = self.frozen.x, self.frozen.y
        if self.frozen and not f["load_seen"]:
            self.current = self.frozen
            self.message = "Frozen at release"
            return
        if f["load_seen"]:
            self.frozen = None
        self.message = "Ready for a new load."
        if f.get("enc_ok") is not True or f["load_total"] is None:
            self.message = "No load reference. Lock 80° sets 0 mm."
            return
        if self.curve is None:
            self.message = "Check the supplied energy.csv."
            return
        if self.current_j is None:
            self.message = f"Outside CSV range (0–{self.curve.mm[-1]:.3f} mm)."
            return
        stamp = f.get("imu_ms")
        angles = pose.get("heading_deg"), pose.get("elevation_deg")
        if (pose.get("state") not in ("TRACKING", "STEADY") or f.get("imu_ok") is not True
                or not u32(stamp) or ((f["ms"]-stamp) & UINT32) >= 20 or None in angles):
            self.message = (f"Tilt below {MAX_ELEVATION:g}° for a heading." if pose.get("state") == "VERTICAL"
                            else "Waiting for a calibrated heading.")
            return
        self.previous = received, stamp, angles
        if not f["load_seen"]:
            return
        try:
            self.current = self._flight(f["load_total"], angles, "preview")
            self.message = "Live preview"
        except ValueError as exc:
            self.message = str(exc)
