"""Flip state: which face of the symmetric chassis is down.

The flip state only selects frames and signs (base_link <- chassis_link
rotation, drive contact sign, image rotation). It never stops or limits the
wheels: on a side, on a slope or mid-tumble the wheels keep running with the
last settled mapping.

Input is the gravity "up" direction in chassis_link, normally the ESKF
attitude (R^T * [0, 0, 1]) or, before the filter is ready, the normalised
accelerometer reading at rest. up_z = +1 upright, -1 inverted.
"""
from dataclasses import dataclass
import math

UPRIGHT = "UPRIGHT"
INVERTED = "INVERTED"
ON_SIDE = "ON_SIDE"
TRANSITION = "TRANSITION"


@dataclass(frozen=True)
class FlipConfig:
    enter_face: float = math.cos(math.radians(40))   # |up_z| above -> a face is down
    side_band: float = math.cos(math.radians(65))    # |up_z| below -> on a side
    settle_s: float = 0.30                           # face must hold this long
    tumble_rate: float = math.radians(120)           # |gyro| above -> tumbling


@dataclass(frozen=True)
class FlipStatus:
    state: str               # UPRIGHT / INVERTED / ON_SIDE / TRANSITION
    inverted: bool           # mapping in use (last settled face)
    up_z: float
    confirmed_at: float = None  # source time of face selection, retained on slopes


class FlipClassifier:
    """Gravity-based classifier with hysteresis and a settle timer."""

    def __init__(self, config=FlipConfig(), inverted=False):
        self.cfg = config
        self.inverted = inverted
        self._candidate = None
        self._since = None
        self.confirmed_at = None

    def update(self, up, gyro_norm, t):
        """up: (x, y, z) up vector in chassis_link; gyro_norm rad/s; t seconds."""
        n = math.sqrt(up[0] ** 2 + up[1] ** 2 + up[2] ** 2) or 1.0
        up_z = up[2] / n
        cfg = self.cfg

        if gyro_norm > cfg.tumble_rate:
            self._candidate = None
            return FlipStatus(TRANSITION, self.inverted, up_z, self.confirmed_at)

        if up_z > cfg.enter_face:
            face = False
        elif up_z < -cfg.enter_face:
            face = True
        else:
            self._candidate = None
            state = ON_SIDE if abs(up_z) < cfg.side_band else TRANSITION
            return FlipStatus(state, self.inverted, up_z, self.confirmed_at)

        if face == self.inverted:
            self._candidate = None
            self.confirmed_at = t
            return FlipStatus(INVERTED if face else UPRIGHT, face, up_z, t)

        if self._candidate != face:
            self._candidate, self._since = face, t
        if t - self._since >= cfg.settle_s:
            self.inverted = face
            self._candidate = None
            self.confirmed_at = t
            return FlipStatus(INVERTED if face else UPRIGHT, face, up_z, t)
        return FlipStatus(TRANSITION, self.inverted, up_z, self.confirmed_at)
