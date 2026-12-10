"""Local state estimator: MPU-9250 + swerve wheel odometry + flip state.

This is the part a teammate tunes. It owns every gate and noise value
(EstimatorConfig), turns sensor data into ESKF predictions and updates, runs
the flip classifier, and reports what it did. It has no ROS dependency, so
the same code runs in the node, in tests and in bag replay.

Update order for each input:
  IMU sample   -> mount into chassis_link -> (align | predict) -> flip state
                  -> standstill check -> ZUPT + ZARU + gravity when still
  wheel states -> swerve WLS twist (contact sign from the settled face)
                  -> slip / yaw-rate checks -> body-velocity update
  magnetometer -> heading update (off by default; motors and steel bend it)
"""
from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

from rover_core.flip import (FlipClassifier, FlipConfig, INVERTED, ON_SIDE,
                             TRANSITION, UPRIGHT)
from rover_core.swerve import Twist2D, base_to_chassis, body_twist

from .eskf import GRAVITY, Eskf, quat_from_rpy, quat_mul, quat_to_rot, rpy_from_rot


@dataclass
class EstimatorConfig:
    # IMU noise. Datasheet MPU-9250: gyro 0.01 deg/s/rtHz (1.7e-4), accel
    # 300 ug/rtHz (2.9e-3). Driving vibration is far larger, so these are
    # raised until a recording on the chassis gives better numbers.
    gyro_noise: float = 2e-3            # rad/s/rtHz
    accel_noise: float = 5e-2           # m/s^2/rtHz
    gyro_bias_rw: float = 2e-5          # rad/s^2/rtHz
    accel_bias_rw: float = 5e-4         # m/s^3/rtHz

    # Start / NEW RUN alignment: this long at rest
    align_s: float = 1.0
    still_gyro: float = math.radians(2.0)    # rad/s, every bias-corrected sample (after alignment)
    still_gyro_std: float = math.radians(0.5)  # rad/s, per-axis std before alignment
    still_gyro_max_mean: float = math.radians(10.0)  # rad/s; MPU-9250 offset spec is +-5 deg/s
    still_check_every: int = 10              # samples between stillness checks (200 Hz -> 20 Hz)
    still_accel_std: float = 0.15            # m/s^2, per-axis std over the window
    still_window_s: float = 0.4
    still_wheel_rate: float = 0.05           # rad/s, every drive servo

    # Wheel odometry update
    wheel_sigma: float = 0.04                # m/s, x and y
    wheel_sigma_per_mps: float = 0.10        # added per m/s of speed
    wheel_sigma_z: float = 0.05              # m/s, chassis-normal velocity ~ 0
    slip_rms_soft: float = 0.05              # m/s WLS residual: above -> inflate
    slip_rms_hard: float = 0.20              # m/s: above -> skip the update
    yaw_rate_gate: float = 0.5               # rad/s |wheel wz - gyro wz|: above -> inflate
    inflate_factor: float = 4.0
    wheel_nis_gate: float = 30.0             # chi-square, 3 dof
    wheel_reject_limit: int = 5              # consecutive gate rejections -> trust wheels again
    wheel_timeout_s: float = 0.5             # older wheel data counts as absent

    # Standstill updates
    zupt_sigma: float = 0.01                 # m/s
    # Without wheel data the IMU alone cannot measure translation (double
    # integration drifts metres per minute), so velocity is held near zero
    # and the position is reported as not valid. Attitude stays valid.
    no_wheel_vel_sigma: float = 0.02         # m/s
    zaru_sigma: float = math.radians(0.05)   # rad/s
    gravity_sigma: float = 0.05              # m/s^2

    # Magnetometer heading (needs a hard/soft-iron calibration on the chassis)
    use_mag: bool = False
    mag_sigma: float = math.radians(10.0)
    mag_norm_tolerance: float = 0.15         # fraction of the reference field strength

    # Flips and gaps
    landing_pos_sigma: float = 0.10          # m, added when a face settles after a flip
    landing_vel_sigma: float = 0.50          # m/s
    # While the chassis turns over the wheels are off the floor and the
    # accelerometer sees the tumble, so velocity is held loosely near zero
    # instead of integrating it (a flip turns the chassis in place).
    flip_vel_sigma: float = 0.10             # m/s
    # Roll/pitch rate above this means the chassis is tipping: the wheels are
    # leaving the floor before the flip classifier (40 deg) calls it.
    tip_rate_skip: float = math.radians(30)  # rad/s
    imu_gap_s: float = 0.10                  # longer gap: skip, inflate
    flip: FlipConfig = field(default_factory=FlipConfig)


FLIP_Q = {"roll": np.array([0.0, 1.0, 0.0, 0.0]), "pitch": np.array([0.0, 0.0, 1.0, 0.0])}


class Estimator:
    def __init__(self, config, wheels, radius, axis="roll",
                 imu_rpy=(0.0, 0.0, 0.0), imu_position=(0.0, 0.0, 0.0)):
        self.cfg = config
        self.wheels = wheels
        self.radius = radius
        self.axis = axis
        self.R_ci = quat_to_rot(quat_from_rpy(*imu_rpy))     # chassis <- sensor
        self.r_imu = np.asarray(imu_position, float)        # IMU in chassis_link, m
        self.kf = Eskf(config.gyro_noise, config.accel_noise,
                       config.gyro_bias_rw, config.accel_bias_rw)
        self.flip = FlipClassifier(config.flip)
        self.flip_status = None
        self._prev_flip_state = None
        self._checked = False
        self.reset()

    # ── lifecycle ────────────────────────────────────────────────────────
    def reset(self, inverted=None):
        """Forget the run and re-align at the next rest (start, NEW RUN)."""
        self.aligned = False
        self.t = None
        self.window = deque()            # (t, gyro, accel) in chassis frame
        self.still = False
        self._n = 0
        self.gyro_body = np.zeros(3)
        self.wheel_t = None
        self.wheel_still = None
        self.mag_ref = None
        self.rejects = 0
        self.counts = {"imu": 0, "wheel": 0, "wheel_skipped": 0, "zupt": 0, "hold": 0, "mag": 0, "gaps": 0,
                       "lidar": 0, "lidar_skipped": 0}
        self.last = {"slip_rms": None, "wheel_twist": None, "skip_reason": ""}
        if inverted is not None:
            self.flip = FlipClassifier(self.cfg.flip, inverted=inverted)

    def mount(self, v):
        return self.R_ci @ np.asarray(v, float)

    # ── inputs ───────────────────────────────────────────────────────────
    def add_imu(self, t, gyro, accel):
        g, a = self.mount(gyro), self.mount(accel)
        self.counts["imu"] += 1
        if self.t is not None:
            dt = t - self.t
            if dt <= 0:
                return
            if dt > self.cfg.imu_gap_s:
                self.counts["gaps"] += 1
                self.window.clear()
                self.still = False
                if self.aligned:
                    self.kf.inflate(0.05, 0.3)
                self.t = t
                return
        else:
            dt = None
        self.t = t
        self.gyro_body = g
        self._push_window(t, g, a)

        if not self.aligned:
            self._flip_update(a, float(np.linalg.norm(g)), t)
            if self._checked and self.still and t - self.window[0][0] >= self.cfg.align_s:
                gm, am = self._window_mean()
                self.kf.align(am, gm)
                self.aligned = True
                self.flip = FlipClassifier(self.cfg.flip, inverted=bool(self.kf.up_in_chassis()[2] < 0))
            return

        if dt is not None:
            self.kf.predict(g, a, dt)
        self._flip_update(self.kf.up_in_chassis(), float(np.linalg.norm(g - self.kf.bg)), t)
        if self._checked and self.still and self._wheels_allow_still(t):
            gm, am = self._window_mean()
            self.kf.update_zupt(self.cfg.zupt_sigma)
            self.kf.update_zaru(gm, self.cfg.zaru_sigma)
            self.kf.update_gravity(am, self.cfg.gravity_sigma, gate=30.0)
            self.counts["zupt"] += 1
        elif self._checked and not self.wheels_present(t):
            self.kf.update_zupt(self.cfg.no_wheel_vel_sigma)
            self.counts["hold"] += 1
        elif self._checked and self._tipping():
            self.kf.update_zupt(self.cfg.flip_vel_sigma)
            self.counts["hold"] += 1

    def add_wheels(self, t, measurements):
        """measurements: rover_core.swerve.WheelMeasurement list (chassis convention)."""
        self.wheel_t = t
        self.wheel_still = all(abs(m.rate) < self.cfg.still_wheel_rate for m in measurements)
        if not self.aligned:
            return
        if self._tipping():
            return self._skip("tipping or flip state " + self.flip_status.state)
        inverted = self.flip_status.inverted if self.flip_status else False
        odo = body_twist(measurements, self.wheels, self.radius, inverted, self.axis)
        if odo is None:
            return self._skip("fewer than two wheels")
        c = base_to_chassis(odo.twist, inverted, self.axis)          # chassis frame
        self.last["slip_rms"] = odo.residual_rms
        self.last["wheel_twist"] = (c.vx, c.vy, c.wz)
        cfg = self.cfg
        if odo.residual_rms > cfg.slip_rms_hard:
            return self._skip("slip residual")
        speed = math.hypot(c.vx, c.vy)
        s_xy = cfg.wheel_sigma + cfg.wheel_sigma_per_mps * speed
        s_z = cfg.wheel_sigma_z
        gyro_wz = float(self.gyro_body[2] - self.kf.bg[2])
        if odo.residual_rms > cfg.slip_rms_soft or abs(c.wz - gyro_wz) > cfg.yaw_rate_gate:
            s_xy *= cfg.inflate_factor
        # velocity of the IMU point: v + w x r, with the gyro's rate
        w = self.gyro_body - self.kf.bg
        v_imu = np.array([c.vx, c.vy, 0.0]) + np.cross(w, self.r_imu)
        gate = cfg.wheel_nis_gate
        if self.rejects >= cfg.wheel_reject_limit:
            # The filter, not the wheels, has drifted: reopen velocity and accept.
            self.kf.inflate(0.0, cfg.landing_vel_sigma)
            gate = None
        nis = self.kf.update_body_velocity(v_imu, (s_xy, s_xy, s_z), gate=gate)
        if nis is None:
            self.rejects += 1
            return self._skip("NIS gate")
        self.rejects = 0
        self.counts["wheel"] += 1
        self.last["skip_reason"] = ""

    def add_lidar_velocity(self, t, vx, vy, sigma, r_lidar=(0.0, 0.0, 0.0)):
        """Chassis velocity of the LiDAR point from scan matching (lidar_odometry.py).

        Same gated body-velocity update as the wheels, so a wedged chassis
        whose wheels keep turning is pulled back to the scan's answer."""
        if not self.aligned or self._tipping():
            self.counts["lidar_skipped"] += 1
            return False
        w = self.gyro_body - self.kf.bg
        v_imu = np.array([vx, vy, 0.0]) + np.cross(w, self.r_imu - np.asarray(r_lidar, float))
        nis = self.kf.update_body_velocity(v_imu, (sigma, sigma, self.cfg.wheel_sigma_z),
                                           gate=self.cfg.wheel_nis_gate)
        if nis is None:
            self.counts["lidar_skipped"] += 1
            return False
        self.counts["lidar"] += 1
        self.last["lidar_twist"] = (vx, vy)
        return True

    def add_mag(self, t, mag):
        if not (self.aligned and self.cfg.use_mag):
            return
        m = self.mount(mag)
        norm = float(np.linalg.norm(m))
        if self.mag_ref is None:
            if self.still:
                self.mag_ref = (self.kf.field_heading(m)[0], norm)
            return
        if abs(norm - self.mag_ref[1]) > self.cfg.mag_norm_tolerance * self.mag_ref[1]:
            return
        if self.flip_status and self.flip_status.state == TRANSITION:
            return
        if self.kf.update_heading(m, self.mag_ref[0], self.cfg.mag_sigma, gate=9.0) is not None:
            self.counts["mag"] += 1

    # ── helpers ──────────────────────────────────────────────────────────
    def _skip(self, reason):
        self.counts["wheel_skipped"] += 1
        self.last["skip_reason"] = reason

    def _push_window(self, t, g, a):
        self.window.append((t, g, a))
        horizon = max(self.cfg.align_s, self.cfg.still_window_s) if not self.aligned \
            else self.cfg.still_window_s
        # Keep the sample bracketing the start. With asynchronous IMU stamps,
        # dropping it makes a full quiet window appear one sample too short.
        while len(self.window) > 1 and t - self.window[1][0] >= horizon:
            self.window.popleft()
        cfg = self.cfg
        self._n += 1
        self._checked = self._n % cfg.still_check_every == 0
        if not self._checked:
            return
        gyros = np.array([x[1] for x in self.window])
        accs = np.array([x[2] for x in self.window])
        long_enough = t - self.window[0][0] >= cfg.still_window_s
        if self.aligned:
            gyro_quiet = np.linalg.norm(gyros - self.kf.bg, axis=1).max() < cfg.still_gyro
        else:
            # The bias is unknown yet (alignment measures it): judge by spread, not size.
            gyro_quiet = (gyros.std(axis=0).max() < cfg.still_gyro_std
                          and np.linalg.norm(gyros.mean(axis=0)) < cfg.still_gyro_max_mean)
        quiet = (gyro_quiet and accs.std(axis=0).max() < cfg.still_accel_std
                 and abs(np.linalg.norm(accs.mean(axis=0)) - GRAVITY) < 0.5)
        if not quiet and not self.aligned:
            # restart the alignment window at the latest sample
            self.window = deque([(t, g, a)])
        self.still = long_enough and quiet

    def _window_mean(self):
        gyros = np.array([x[1] for x in self.window])
        accs = np.array([x[2] for x in self.window])
        return gyros.mean(axis=0), accs.mean(axis=0)

    def wheels_present(self, t=None):
        t = self.t if t is None else t
        return self.wheel_t is not None and t is not None and t - self.wheel_t <= self.cfg.wheel_timeout_s

    def _wheels_allow_still(self, t):
        if self.wheel_t is None or t - self.wheel_t > self.cfg.wheel_timeout_s:
            return True                    # no drive data: trust the IMU alone
        return bool(self.wheel_still)

    def _tipping(self):
        """Wheels unreliable: mid-flip, on a side, or rolling/pitching fast."""
        if self.flip_status and self.flip_status.state in (TRANSITION, ON_SIDE):
            return True
        w = self.gyro_body - self.kf.bg
        return math.hypot(w[0], w[1]) > self.cfg.tip_rate_skip

    def _flip_update(self, up, gyro_norm, t):
        st = self.flip.update(tuple(up), gyro_norm, t)
        prev = self._prev_flip_state
        if (self.aligned and prev in (TRANSITION, ON_SIDE)
                and st.state in (UPRIGHT, INVERTED)):
            self.kf.inflate(self.cfg.landing_pos_sigma, self.cfg.landing_vel_sigma)
        self._prev_flip_state = st.state
        self.flip_status = st

    # ── outputs ──────────────────────────────────────────────────────────
    @property
    def inverted(self):
        return bool(self.flip_status and self.flip_status.inverted)

    def base_quat(self):
        """odom <- base_link: the chassis attitude with the flip mapping applied."""
        q = self.kf.q
        return quat_mul(q, FLIP_Q[self.axis]) if self.inverted else q.copy()

    def base_position(self):
        """Chassis origin (= base_link origin) in odom."""
        return self.kf.p - self.kf.R @ self.r_imu

    def base_twist(self):
        """(v, w) of base_link in base_link axes."""
        Rb = quat_to_rot(self.base_quat())
        v = Rb.T @ self.kf.v
        w_c = self.gyro_body - self.kf.bg
        Rcb = quat_to_rot(FLIP_Q[self.axis]) if self.inverted else np.eye(3)
        return v, Rcb.T @ w_c

    def base_rpy(self):
        return rpy_from_rot(quat_to_rot(self.base_quat()))

    def align_progress(self):
        if self.aligned:
            return 1.0
        if not self.still or not self.window:
            return 0.0
        return min(1.0, (self.window[-1][0] - self.window[0][0]) / self.cfg.align_s)

    def status(self):
        st = self.flip_status
        return {
            "aligned": self.aligned,
            "align": round(self.align_progress(), 2),
            "still": bool(self.still),
            "position_valid": self.wheels_present(),
            "flip_state": st.state if st else None,
            "inverted": self.inverted,
            "up_z": round(st.up_z, 3) if st else None,
            "gyro_bias": [round(float(x), 5) for x in self.kf.bg],
            "accel_bias": [round(float(x), 4) for x in self.kf.ba],
            "slip_rms": None if self.last["slip_rms"] is None else round(self.last["slip_rms"], 4),
            "wheel_skip": self.last["skip_reason"],
            "nis": {k: round(v, 2) for k, v in self.kf.last_nis.items()},
            "counts": dict(self.counts),
            "pos_sigma": [round(math.sqrt(max(self.kf.P[i, i], 0.0)), 4) for i in range(3)],
            "yaw_sigma_deg": round(math.degrees(math.sqrt(max(self.kf.P[8, 8], 0.0))), 3),
            "mag_ref": self.mag_ref is not None,
        }
