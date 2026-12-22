"""Full-rate V22 IMU fusion in the Jetson process.

One instance consumes one ordered sensor stream. World up and a horizontal
reference are represented in body coordinates, independent of packet cadence.
"""
import math

from .attitude import UINT32, cross, dot, u32

MAX_GAP_US = 20_000
ALIGN_US = 2_000_000
STILL_US = 550_000
MAX_STILL_DIFF2 = .055**2
FLOAT32_MAX = 3.4028234663852886e38
X, Y, Z = (1., 0., 0.), (0., 1., 0.), (0., 0., 1.)


def _diff(a, b):
    return a[0]-b[0], a[1]-b[1], a[2]-b[2]


def _plus(a, b, k=1.):
    return a[0]+k*b[0], a[1]+k*b[1], a[2]+k*b[2]


def _norm2(v):
    x, y, z = v
    return x*x + y*y + z*z


def _unit(v):
    scale = 1./math.sqrt(_norm2(v))
    return v[0]*scale, v[1]*scale, v[2]*scale


def _horizontal(v, up):
    return _unit(_plus(v, up, -dot(v, up)))


def _rotate(v, delta, s, c):
    # Rodrigues' formula with the angle included in the rotation vector.
    w = cross(delta, v)
    return _plus(_plus(v, w, s), cross(delta, w), c)


class ImuFilter:
    """Estimate the two inertial axes used by Attitude.update()."""

    def __init__(self):
        self._epoch = 1
        self._aligned = False
        self.reset()

    def reset(self):
        """Forget alignment and begin a fresh stationary calibration."""
        self._clear(disturbed=False)

    def _clear(self, disturbed=True):
        if self._aligned:
            # A burst of errors invalidates a given heading reference only once.
            self._epoch = (self._epoch+1) & UINT32
        self._disturbed = disturbed
        self._aligned = self._still = False
        self._last = self._quiet_since = None
        self._n = 0
        self._up, self._ref = Z, X

    def update(self, samples, *, gap=False):
        """Consume (us, idle, ax, ay, az, gx, gy, gz) tuples in g and degrees/s.

        Set gap when a loss or overflow precedes this batch. Samples after the
        break can start a new alignment. An empty batch advances no sensor time.
        """
        if gap:
            self._clear()
        for sample in samples:
            if (not isinstance(sample, (list, tuple)) or len(sample) != 8
                    or not u32(sample[0]) or type(sample[1]) is not bool
                    or any(type(x) not in (float, int) or abs(x) > FLOAT32_MAX for x in sample[2:])):
                self._clear()
                continue
            self._sample(sample[0], sample[1], sample[2:5], sample[5:])
        if self._aligned:
            state = "STEADY" if self._still else "TRACKING"
        else:
            state = "DISTURBED" if self._disturbed else "CALIBRATING"
        return dict(att_state=state, att_epoch=self._epoch,
                    att_up=list(self._up), att_ref=list(self._ref))

    def _sample(self, us, idle, accel, gyro):
        # Match the sensor-side single-precision finite-norm check. Zero g in
        # flight and a large impact can still carry valid angular rates.
        aa = _norm2(accel)
        if not (0 <= aa <= FLOAT32_MAX and all(abs(g) < 1900 for g in gyro)):
            self._clear()
            return
        elapsed = None if self._last is None else (us-self._last) & UINT32
        if elapsed is not None and not 0 < elapsed <= MAX_GAP_US:
            self._clear()
        self._last = us
        near_g = .94**2 < aa < 1.06**2
        if not self._aligned:
            if idle and near_g and _norm2(gyro) <= 9.:
                self._align(us, accel, gyro)
            else:
                self._n = 0
            return

        # Integrate both inertial axes with the inverse body rotation. The
        # trapezoid spans consecutive IMU timestamps, including batch edges.
        dt = elapsed * 1e-6
        rate = _diff(gyro, self._bias)
        k = -.5 * (math.pi/180.) * dt
        delta = tuple((a+b)*k for a, b in zip(self._prev_rate, rate))
        self._prev_rate = rate
        theta = math.sqrt(_norm2(delta))
        if theta > .001:
            s, c = math.sin(theta)/theta, (1.-math.cos(theta))/(theta*theta)
        else:
            s, c = 1., .5
        self._up = _unit(_rotate(self._up, delta, s, c))
        self._ref = _rotate(self._ref, delta, s, c)

        quiet = idle and near_g and _norm2(rate) < .55**2
        if not quiet:
            self._quiet_since = None
            self._still = False
        elif self._quiet_since is None or _norm2(_diff(accel, self._quiet_a)) > MAX_STILL_DIFF2:
            self._quiet_since, self._quiet_a = us, accel
            self._still = False
        elif ((us-self._quiet_since) & UINT32) >= STILL_US:
            self._still = True

        if self._still:
            measured = _unit(accel)
            if dot(self._up, measured) < .97:
                self._clear()
                return
            # Rotate both axes by the shortest tilt correction, preserving yaw.
            corrected = _unit(_plus(self._up, _diff(measured, self._up), dt/(.16+dt)))
            axis = cross(self._up, corrected)
            d = cross(axis, self._ref)
            self._ref = _plus(_plus(self._ref, d), cross(axis, d), 1./(1.+dot(self._up, corrected)))
            self._up = corrected
        self._ref = _horizontal(self._ref, self._up)

    def _align(self, us, accel, gyro):
        if (not self._n or _norm2(_diff(accel, self._mean_a)) > MAX_STILL_DIFF2
                or _norm2(_diff(gyro, self._mean_g)) > 1.):
            self._n, self._since = 1, us
            self._mean_a, self._mean_g = accel, gyro
            return
        self._n += 1
        self._mean_a = _plus(self._mean_a, _diff(accel, self._mean_a), 1./self._n)
        self._mean_g = _plus(self._mean_g, _diff(gyro, self._mean_g), 1./self._n)
        if ((us-self._since) & UINT32) < ALIGN_US or self._n < 200:
            return
        self._up = _unit(self._mean_a)
        self._ref = _horizontal(X if abs(self._up[0]) < .8 else Y, self._up)
        self._bias = self._mean_g
        self._prev_rate = _diff(gyro, self._bias)
        self._quiet_since, self._quiet_a = us, self._mean_a
        self._aligned = self._still = True
        self._disturbed = False
