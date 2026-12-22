"""LDROBOT D800 serial protocol (the LD06/LD19/STL family packet), no ROS.

One 47-byte packet every ~0.55 ms at 921600 baud:

    0x54 0x2C | speed u16 | start u16 | 12 x (distance u16, intensity u8)
              | end u16 | timestamp u16 | crc8
    little-endian; speed deg/s, angles 0.01 deg, distance mm, timestamp ms.

CRC-8 is polynomial 0x4D, init 0, over the first 46 bytes. The sensor turns
clockwise seen from above: angles grow clockwise. Distance 0 means no return.
Checked on the rover's unit 2026-12-09: 599/599 packets passed the CRC,
3575 deg/s (9.9 rev/s), 12 points every ~1.8 deg (~2180 points per turn).
"""
from array import array
from dataclasses import dataclass
import math
import struct

HEADER, VER_LEN = 0x54, 0x2C
PACKET = 47
POINTS = 12


def _crc_table():
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x4D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return table


_CRC = _crc_table()


def crc8(data):
    c = 0
    for b in data:
        c = _CRC[c ^ b]
    return c


@dataclass
class Packet:
    speed_dps: float
    angles_deg: list          # clockwise, sensor frame, 0..360
    ranges_m: list            # 0.0 = no return
    intensities: list
    stamp_ms: int


def decode(p):
    speed, start = struct.unpack_from("<HH", p, 2)
    end, stamp = struct.unpack_from("<HH", p, 6 + 3 * POINTS)
    start, end = start / 100.0, end / 100.0
    span = (end - start) % 360.0
    step = span / (POINTS - 1)
    angles, ranges, inten = [], [], []
    for k in range(POINTS):
        dist, i = struct.unpack_from("<HB", p, 6 + 3 * k)
        angles.append((start + step * k) % 360.0)
        ranges.append(dist / 1000.0)
        inten.append(float(i))
    return Packet(float(speed), angles, ranges, inten, stamp)


class PacketReader:
    """Feed raw bytes, get CRC-checked packets; resynchronises on garbage."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf += data
        out = []
        b = self.buf
        i = 0
        while len(b) - i >= PACKET:
            if b[i] != HEADER or b[i + 1] != VER_LEN:
                i += 1
                continue
            p = bytes(b[i:i + PACKET])
            if crc8(p[:-1]) != p[-1]:
                self.bad += 1
                i += 1
                continue
            out.append(decode(p))
            i += PACKET
        del b[:i]
        return out


class ScanAssembler:
    """Packets -> one full turn binned to a fixed angular grid.

    Output angles are ROS convention: counter-clockwise from the sensor's
    0 deg mark, plus angle_offset (rad). Each bin keeps its nearest return.
    """

    def __init__(self, resolution_deg=0.2, angle_offset=0.0, range_min=0.05, range_max=25.0,
                 *, capture_bearings=True):
        self.n = int(round(360.0 / resolution_deg))
        self.res = 2 * math.pi / self.n
        self.offset = angle_offset
        self.range_min, self.range_max = range_min, range_max
        self.capture_bearings = capture_bearings
        self.completed_bearings = None
        self._clear()
        self._last_angle = None
        self.speed_dps = 0.0

    def _clear(self):
        self.ranges = [math.inf] * self.n
        self.intensities = [0.0] * self.n
        self.bearings = array("f", [math.nan]) * self.n if self.capture_bearings else None
        self.points = 0
        self.first_angle = None
        self.max_gap = 0.0

    # A revolution is published only when its sampled angles are continuous.
    # Serial loss under CPU load produced a 258-of-1800-beam first turn that
    # seeded SLAM with a front-only map (vehicle 2026-12-11 23:44). The normal
    # packet span is ~1.8 deg; 15 deg rejects missing packets with margin.
    MAX_GAP_DEG = 15.0

    def complete(self):
        if self.first_angle is None or self._last_angle is None:
            return False
        wrap_gap = (self.first_angle + 360.0) - self._last_angle
        return max(self.max_gap, wrap_gap, self.first_angle) <= self.MAX_GAP_DEG

    def add(self, pkt):
        """Returns (ranges, intensities, speed_dps) when a turn completes, else None."""
        done = None
        self.speed_dps = pkt.speed_dps
        for a, r, it in zip(pkt.angles_deg, pkt.ranges_m, pkt.intensities):
            if self._last_angle is not None and a < self._last_angle - 180.0:
                if self.points and self.complete():
                    done = (self.ranges, self.intensities, self.speed_dps)
                    self.completed_bearings = self.bearings
                else:
                    self.dropped = getattr(self, "dropped", 0) + 1
                self._clear()
            elif self._last_angle is not None and self.first_angle is not None:
                self.max_gap = max(self.max_gap, a - self._last_angle)
            if self.first_angle is None:
                self.first_angle = a
            self._last_angle = a
            self.points += 1
            if not (self.range_min <= r <= self.range_max):
                continue
            ccw = (-math.radians(a) + self.offset) % (2 * math.pi)
            k = int(ccw / self.res + 0.5) % self.n
            if r < self.ranges[k]:
                self.ranges[k] = r
                self.intensities[k] = it
                if self.bearings is not None:
                    self.bearings[k] = ccw
        return done
