"""All pose, mechanism phase and trajectory inference lives on the Jetson."""
from functools import lru_cache
import math
import time
from .attitude import Attitude, UINT32
from .imu import ImuFilter
from .state import PhaseEstimator
from .flight import DEFAULT_EFFICIENCY, MASS_G, EnergyCurve, FlightTracker, _solve


def describe(hop):
    """Metres. X = initial forward, Y = initial right, Z = upwards."""
    if hop is None:
        return None
    return dict(mode=hop.mode, jump_id=hop.id, launch_heading_deg=hop.az,
                elevation_deg=hop.el, compression_mm=hop.mm, stored_j=hop.j,
                kinetic_j=hop.kinetic, speed_m_s=hop.v,
                start_xy_m=[hop.x0, hop.y0], landing_xy_m=[hop.x, hop.y],
                range_m=hop.distance, from_origin_m=hop.radius, bearing_deg=hop.bearing,
                height_m=hop.h, duration_s=hop.t,
                path_xyz_m=[list(hop.point(i/32)) for i in range(33)])


@lru_cache(maxsize=1)
def _table():
    return EnergyCurve()


def predict_jump(compression_mm, heading_deg, elevation_deg, *,
                 origin_xy_m=(0., 0.), efficiency=DEFAULT_EFFICIENCY):
    """Pure prediction. No socket or actuator is accessed."""
    if (len(origin_xy_m) != 2 or not all(math.isfinite(x) for x in origin_xy_m)):
        raise ValueError("Expected an X,Y origin in metres")
    return describe(_solve(_table(), compression_mm, MASS_G, efficiency,
                           heading_deg, elevation_deg, origin_xy_m, 0, "preview"))


class ScoutModel:
    """Process a single ordered V22X1 stream. Create anew on each connection."""

    def __init__(self, *, efficiency=DEFAULT_EFFICIENCY):
        if type(efficiency) not in (float, int) or not 0 < efficiency <= 1:
            raise ValueError("Use a fraction, e.g. 0.631")
        self.imu = ImuFilter()
        self.attitude = Attitude()
        self.phase = PhaseEstimator()
        self.flight = FlightTracker(efficiency=efficiency)
        if self.flight.curve is None:
            raise ValueError("Cannot read the bundled energy.csv")
        self._last_sample = None

    def calibrate(self):
        if not self.attitude.begin_calibration():
            return False
        self.flight.reset_origin()
        return True

    def update(self, frame, received=None):
        now = time.monotonic() if received is None else received
        board = dict(frame)
        samples = board.pop("samples")
        gap = board["imu_gap"] or not board["imu_ok"]
        for row in samples:
            stamp = row[0]
            if self._last_sample is not None and not 0 < (stamp-self._last_sample) & UINT32 <= 20000:
                gap = True
            self._last_sample = stamp
        state = self.phase.update(board, samples, gap=gap)
        fused = self.imu.update(samples, gap=gap)
        pose = self.attitude.update({**board, **fused})
        if gap:
            # A missing block at release invalidates the pre-release pose.
            self.flight.previous = None
        self.flight.update(board, pose, now)
        return dict(board=board, samples_received=len(samples), pose=pose, state=state,
                    compression_mm=self.flight.current_mm, stored_j=self.flight.current_j,
                    flight=describe(self.flight.current), prediction_status=self.flight.message,
                    mass_g=MASS_G, efficiency=self.flight.efficiency)

    def station_packet(self, snapshot):
        hop = self.flight.current
        return dict(snapshot["pose"], demo=False, flight=hop.wire() if hop else None)
