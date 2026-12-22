"""15-state error-state Kalman filter for the capstone rover.

Nominal state (all at the IMU point):
    p   position in odom, m
    v   velocity in odom, m/s
    q   attitude, chassis_link -> odom, quaternion [w, x, y, z]
    bg  gyro bias, chassis frame, rad/s
    ba  accelerometer bias, chassis frame, m/s^2
Error state dx = [dp, dv, dtheta, dbg, dba] (15), with the attitude error
expressed in the chassis frame: R_true = R_est * Exp(dtheta).

The filter knows nothing about wheels, flips or ROS; rover_estimation.estimator
decides which update to apply and with what noise. Attitude is a full 3D
quaternion, so upside down is just another attitude.
"""
import math

import numpy as np

GRAVITY = 9.80665
G_WORLD = np.array([0.0, 0.0, -GRAVITY])
UP_FORCE = np.array([0.0, 0.0, GRAVITY])        # specific force at rest, odom frame

P, V, TH, BG, BA = slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 12), slice(12, 15)
_I3 = np.eye(3)
_I15 = np.eye(15)
_DIAGONAL = np.diag_indices(15)


# ── small rotation helpers ────────────────────────────────────────────────

def skew(w):
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw])


def quat_exp(theta):
    """Rotation vector -> unit quaternion."""
    a = float(np.linalg.norm(theta))
    if a < 1e-9:
        q = np.array([1.0, *(0.5 * np.asarray(theta))])
        return q / np.linalg.norm(q)
    s = math.sin(a / 2) / a
    return np.array([math.cos(a / 2), theta[0] * s, theta[1] * s, theta[2] * s])


def quat_to_rot(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def rpy_from_rot(R):
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])


def quat_from_up(up_body):
    """Smallest rotation whose odom +z, seen in the chassis frame, is up_body.

    Yaw comes out as zero twist about the up axis. Upside down (up_body near
    -z) the rotation is 180 deg about chassis x.
    """
    u = np.asarray(up_body, float)
    u = u / np.linalg.norm(u)
    z = np.array([0.0, 0.0, 1.0])
    c = float(u @ z)
    if c < -0.999999:
        return np.array([0.0, 1.0, 0.0, 0.0])
    axis = np.cross(u, z)                    # rotates u onto z: chassis -> odom
    q = np.array([1.0 + c, *axis])
    return q / np.linalg.norm(q)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ── filter ────────────────────────────────────────────────────────────────

class Eskf:
    def __init__(self, gyro_noise, accel_noise, gyro_bias_rw, accel_bias_rw):
        self._transition = _I15.copy()
        self._noise_diagonal = np.repeat(
            [0., accel_noise ** 2, gyro_noise ** 2, gyro_bias_rw ** 2, accel_bias_rw ** 2], 3)
        self.reset()

    def reset(self):
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bg = np.zeros(3)
        self.ba = np.zeros(3)
        self.P = np.eye(15) * 1e-6
        self.last_nis = {}

    # nominal attitude
    @property
    def R(self):
        return quat_to_rot(self.q)

    def up_in_chassis(self):
        w, x, y, z = self.q
        return np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])

    def align(self, accel_mean, gyro_mean, yaw=0.0, sigma_tilt=math.radians(2),
              sigma_yaw=math.radians(0.5), sigma_bg=math.radians(0.5), sigma_ba=0.3):
        """Start at rest: tilt from gravity, gyro bias from the mean rate."""
        self.reset()
        self.q = quat_mul(quat_from_rpy(0.0, 0.0, yaw), quat_from_up(accel_mean))
        self.bg = np.asarray(gyro_mean, float).copy()
        # Attribute the magnitude residual to bias along the measured up axis.
        self.ba = (np.linalg.norm(accel_mean) - GRAVITY) * self.up_in_chassis()
        diag = np.r_[[1e-6] * 3, [1e-4] * 3, [sigma_tilt ** 2] * 2, [sigma_yaw ** 2],
                     [sigma_bg ** 2] * 3, [sigma_ba ** 2] * 3]
        self.P = np.diag(diag)

    def predict(self, gyro, accel, dt, gyro_bias_scale=1.0):
        w = np.asarray(gyro, float) - gyro_bias_scale * self.bg
        a = np.asarray(accel, float) - self.ba
        R = self.R
        acc_w = R @ a + G_WORLD
        self.p = self.p + self.v * dt + 0.5 * acc_w * dt * dt
        self.v = self.v + acc_w * dt
        self.q = quat_mul(self.q, quat_exp(w * dt))
        self.q /= np.linalg.norm(self.q)

        # The same blocks are overwritten every sample. The identity and
        # structural zero blocks were set once when the filter was built.
        F = self._transition
        F[P, V] = _I3 * dt
        F[V, TH] = -R @ skew(a) * dt
        F[V, BA] = -R * dt
        F[TH, TH] = _I3 - skew(w) * dt
        F[TH, BG] = -_I3 * (dt * gyro_bias_scale)
        self.P = F @ self.P @ F.T
        self.P[_DIAGONAL] += self._noise_diagonal * dt

    def _update(self, name, r, H, Rn, gate=None):
        """Generic update; returns NIS, or None when the chi-square gate rejects it."""
        r = np.atleast_1d(np.asarray(r, float))
        Rn = np.atleast_2d(Rn)
        S = H @ self.P @ H.T + Rn
        Sinv = np.linalg.inv(S)
        nis = float(r @ Sinv @ r)
        self.last_nis[name] = nis
        if gate is not None and nis > gate:
            return None
        K = self.P @ H.T @ Sinv
        dx = K @ r
        IKH = _I15 - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ Rn @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self.p += dx[P]
        self.v += dx[V]
        self.q = quat_mul(self.q, quat_exp(dx[TH]))
        self.q /= np.linalg.norm(self.q)
        self.bg += dx[BG]
        self.ba += dx[BA]
        return nis

    # ── measurements ─────────────────────────────────────────────────────
    def update_body_velocity(self, v_chassis, sigmas, gate=None):
        """Velocity of the IMU point in the chassis frame (wheel odometry)."""
        R = self.R
        vb = R.T @ self.v
        H = np.zeros((3, 15))
        H[:, V] = R.T
        H[:, TH] = skew(vb)
        return self._update("wheel", np.asarray(v_chassis) - vb, H,
                            np.diag(np.square(sigmas)), gate)

    def update_scan_speed(self, residual, variance, chassis_direction, r_imu, gate=None):
        """Apply a capture-interval velocity residual along one chassis-frame axis."""
        Rt = self.R.T
        H = np.zeros((1, 15))
        H[0, V] = chassis_direction @ Rt
        H[0, TH] = chassis_direction @ skew(Rt @ self.v)
        H[0, BG] = -chassis_direction @ skew(r_imu)
        return self._update("lidar", [residual], H, [[variance]], gate)

    def update_zupt(self, sigma):
        H = np.zeros((3, 15))
        H[:, V] = _I3
        return self._update("zupt", -self.v, H, _I3 * sigma ** 2)

    def update_zaru(self, gyro_mean, sigma):
        """At rest the mean gyro reading is the bias."""
        H = np.zeros((3, 15))
        H[:, BG] = _I3
        return self._update("zaru", np.asarray(gyro_mean) - self.bg, H, _I3 * sigma ** 2)

    def update_gravity(self, accel_mean, sigma, gate=None):
        """At rest the accelerometer reads the up vector times g, plus bias."""
        f = self.R.T @ UP_FORCE
        H = np.zeros((3, 15))
        H[:, TH] = skew(f)
        H[:, BA] = _I3
        return self._update("gravity", np.asarray(accel_mean) - (f + self.ba), H,
                            _I3 * sigma ** 2, gate)

    def field_heading(self, mag_chassis):
        m = self.R @ np.asarray(mag_chassis, float)
        return math.atan2(m[1], m[0]), m

    def update_heading(self, mag_chassis, reference, sigma, gate=None):
        """Horizontal direction of the magnetic field in odom must stay at reference."""
        mb = np.asarray(mag_chassis, float)
        heading, m = self.field_heading(mb)
        h2 = m[0] ** 2 + m[1] ** 2
        if h2 < 1e-12:
            return None
        J = np.array([-m[1], m[0], 0.0]) / h2
        H = np.zeros((1, 15))
        H[0, TH] = J @ (-self.R @ skew(mb))
        return self._update("mag", [wrap(reference - heading)], H, [[sigma ** 2]], gate)

    def inflate(self, pos_sigma, vel_sigma):
        """Add uncertainty after an unmodelled event (landing after a flip, data gap)."""
        self.P[P, P] += _I3 * pos_sigma ** 2
        self.P[V, V] += _I3 * vel_sigma ** 2
