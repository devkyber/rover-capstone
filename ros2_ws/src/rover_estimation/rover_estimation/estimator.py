"""Local state estimator: MPU-9250, swerve wheels, upright LiDAR and flip state.

This is the part a teammate tunes. It owns the filter settings
(EstimatorConfig), turns sensor data into ESKF predictions and updates, runs
the flip classifier, and reports what it did. It has no ROS dependency, so
the same code runs in the node, in tests and in bag replay.

Update order for each input:
  IMU sample   -> mount into chassis_link -> (align | predict) -> flip state
                  -> standstill check -> ZUPT + ZARU + gravity when still
  wheel states -> swerve WLS twist (contact sign from the settled face)
                  -> slip / yaw-rate checks -> body-velocity update
  upright scan -> scan-pair twist and covariance -> time-aligned planar velocity update
  magnetometer -> mounted hard/soft-iron correction, then relative heading
  D455 gyro   -> matched and checked against MPU before blending into prediction
"""
from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

from rover_core.flip import (FlipClassifier, FlipConfig, INVERTED, ON_SIDE,
                             TRANSITION, UPRIGHT)
from rover_core.swerve import base_to_chassis, body_twist

from .eskf import GRAVITY, Eskf, quat_from_rpy, quat_mul, quat_to_rot, rpy_from_rot
from .lidar_odometry import LidarOdomConfig, match_scans


@dataclass
class EstimatorConfig:
    # IMU noise. Datasheet MPU-9250: gyro 0.01 deg/s/rtHz (1.7e-4), accel
    # 300 ug/rtHz (2.9e-3). Driving vibration is far larger, so these are
    # raised until a recording on the chassis gives better numbers.
    gyro_noise: float = 2e-3            # rad/s/rtHz
    accel_noise: float = 5e-2           # m/s^2/rtHz
    gyro_bias_rw: float = 2e-5          # rad/s^2/rtHz
    accel_bias_rw: float = 5e-4         # m/s^3/rtHz
    accel_bias_prior_sigma: float = 0.03  # residual after the MPU calibration, m/s^2

    # Start / NEW RUN alignment: this long at rest
    align_s: float = 1.0
    align_vibration_hz: float = 10.0  # parked chassis tone, initial alignment only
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

    lidar: LidarOdomConfig = field(default_factory=LidarOdomConfig)
    lidar_nis_gate: float = 10.83            # 99.9% chi-square, 1 dof
    lidar_yaw_gate: float = 0.18             # rad/s agreement with the interval gyro
    lidar_idle_speed: float = 0.02           # m/s, skip translation updates at rest
    lidar_max_wheel_change: float = 0.025    # m/s, bound transport from the scan interval
    lidar_slip_gate: float = 6.63            # 99% chi-square, 1 dof
    lidar_slip_linear_sigma: float = 0.020  # m/s, noise of interval-averaged wheel twist
    lidar_slip_pairs: int = 2
    lidar_slip_hold_s: float = 0.45         # don't use an old disagreement
    lidar_wheel_gap_s: float = 0.08         # max unsupported time in a wheel interval

    # Standstill updates
    zupt_sigma: float = 0.01                 # m/s
    # Without wheel data the IMU alone cannot measure translation (double
    # integration drifts metres per minute), so velocity is held near zero
    # and the position is reported as not valid. Attitude stays valid.
    no_wheel_vel_sigma: float = 0.02         # m/s
    zaru_sigma: float = math.radians(0.05)   # rad/s
    gravity_sigma: float = 0.05              # m/s^2

    # Magnetometer heading (needs a hard/soft-iron calibration on the chassis)
    mag_sigma: float = math.radians(10.0)
    mag_norm_tolerance: float = 0.15         # fraction of the reference field strength
    mag_dip_tolerance: float = 0.15          # change in vertical field fraction
    mag_max_age_s: float = 0.05
    d455_max_age_s: float = 0.015            # matching window on header stamps
    d455_max_disagreement: float = 0.10     # rad/s, norm in three chassis axes
    d455_recovery_samples: int = 5          # distinct agreeing camera samples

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
UPRIGHT_Q = np.array([1.0, 0.0, 0.0, 0.0])


class Estimator:
    def __init__(self, config, wheels, radius, axis="roll",
                 imu_rpy=(0.0, 0.0, 0.0), imu_position=(0.0, 0.0, 0.0),
                 mag_calibration=None, d455_calibration=None):
        self.cfg = config
        self.wheels = wheels
        self.radius = radius
        self.axis = axis
        self.R_ci = quat_to_rot(quat_from_rpy(*imu_rpy))     # chassis <- sensor
        self.r_imu = np.asarray(imu_position, float)        # IMU in chassis_link, m
        self.mag_calibration = mag_calibration
        self.d455_calibration = d455_calibration
        if d455_calibration is not None:
            self.R_cd = self.R_ci @ d455_calibration.rotation
            self.d455_sigma = float(max(d455_calibration.sigma))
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
        self._high_accel_at = None
        self.still = False
        self._n = 0
        self.gyro_body = np.zeros(3)
        self.wheel_t = None
        self.wheel_still = None
        self.mag_ref = None
        self.mag_time = None
        self.d455_time = None
        self.d455_match_time = None
        self.d455_pending = deque(maxlen=8)
        self.d455_agreement = 0
        self.d455_residual = None
        self.d455_state = "unseen" if self.d455_calibration is not None else "uncalibrated"
        self.rejects = 0
        self.counts = {"imu": 0, "wheel": 0, "wheel_skipped": 0, "zupt": 0, "hold": 0, "mag": 0, "gaps": 0,
                       "lidar": 0, "lidar_skipped": 0, "lidar_slip_events": 0,
                       "d455_fused": 0, "d455_rejected": 0}
        self.last = {"slip_rms": None, "wheel_twist": None, "skip_reason": ""}
        self._reset_lidar()
        if inverted is not None:
            self.flip = FlipClassifier(self.cfg.flip, inverted=inverted)

    def mount(self, v):
        return self.R_ci @ np.asarray(v, float)

    # ── inputs ───────────────────────────────────────────────────────────
    def add_imu(self, t, gyro, accel, frame_id=None, face_time=None):
        # The node supplies host steady time; offline traces use their source time.
        face_time = t if face_time is None else face_time
        g, a = self.mount(gyro), self.mount(accel)
        self.counts["imu"] += 1
        if self.t is not None:
            dt = t - self.t
            if dt == 0:
                return
            if dt < 0:
                # A ROS clock epoch changed. Keep face evidence, re-align dynamics.
                self.reset()
                dt = None
            if dt is not None and dt > self.cfg.imu_gap_s:
                self.counts["gaps"] += 1
                self.window.clear()
                self._high_accel_at = None
                self.still = False
                if self.aligned:
                    self.kf.inflate(0.05, 0.3)
                self.t = t
                if self.d455_calibration is not None:
                    self._reset_d455_check("stale")
                    self.d455_time = None
                self._reset_lidar()
                return
        else:
            dt = None
        self.t = t
        self.gyro_body = g
        self._push_window(t, g, a)

        if not self.aligned:
            self._flip_update(a, float(np.linalg.norm(g)), face_time)
            if self._checked and self.still and t - self.window[0][0] >= self.cfg.align_s:
                gm, am = self._window_mean()
                self.kf.align(am, gm, sigma_ba=self.cfg.accel_bias_prior_sigma)
                self.aligned = True
                inverted = bool(self.kf.up_in_chassis()[2] < 0)
                self.flip = FlipClassifier(self.cfg.flip, inverted=inverted)
                self.flip.confirmed_at = face_time
                self._flip_update(self.kf.up_in_chassis(), float(np.linalg.norm(g)), face_time)
            return

        if dt is not None:
            if self.d455_calibration is None:
                self.kf.predict(g, a, dt)
            elif frame_id != self.d455_calibration.mpu_frame_id:
                self._reset_d455_check("mpu_frame_mismatch")
                self.kf.predict(g, a, dt)
            else:
                gyro, weight = self._checked_gyro(t, g, dt)
                self.kf.predict(gyro, a, dt, gyro_bias_scale=1.0 - weight)
        self._flip_update(self.kf.up_in_chassis(), float(np.linalg.norm(g - self.kf.bg)), face_time)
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
            if not self.wheel_still:
                self.window.clear()
                self._high_accel_at = None
                self.still = False
            return
        if self._tipping():
            if self._scan_ref is not None:
                self._reset_lidar()
            return self._skip("tipping")
        inverted = self.flip_status.inverted if self.flip_status else False
        odo = body_twist(measurements, self.wheels, self.radius, inverted, self.axis)
        cfg = self.cfg
        if not self._wheel_history or t > self._wheel_history[-1][0]:
            twist = (odo.twist.vx, odo.twist.vy, odo.twist.wz) if (
                odo is not None and odo.residual_rms <= cfg.slip_rms_hard) else None
            self._wheel_history.append((t, twist))
            while len(self._wheel_history) > 1 and t - self._wheel_history[1][0] > (
                    cfg.lidar.max_interval_s + cfg.lidar.max_age_s + cfg.lidar_wheel_gap_s):
                self._wheel_history.popleft()
        if odo is None:
            return self._skip("fewer than two wheels")
        c = base_to_chassis(odo.twist, inverted, self.axis)          # chassis frame
        self.last["slip_rms"] = odo.residual_rms
        self.last["wheel_twist"] = (c.vx, c.vy, c.wz)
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

    def _reset_lidar(self):
        self._lidar_after = self.t
        self._scan_ref = None
        self._wheel_history = deque()
        self._slip_count = 0
        self._slip_until = -math.inf
        self.lidar_result = "waiting for scan"

    def lidar_slip(self, t=None):
        t = self.t if t is None else t
        return t is not None and t < self._slip_until

    def _pair_wheel_twist(self, start, end):
        """Time-weighted wheel twist over the scan interval, with bounded gaps."""
        twist, stamp = None, -math.inf
        integral = np.zeros(3)
        cursor = start
        for t, sample in self._wheel_history:
            if t >= end:
                break
            if t > start:
                if twist is None or t - stamp > self.cfg.lidar_wheel_gap_s:
                    return None
                integral += (t - cursor) * np.asarray(twist)
                cursor = t
            stamp, twist = t, sample
        if twist is None or end - stamp > self.cfg.lidar_wheel_gap_s:
            return None
        return (integral + (end - cursor) * np.asarray(twist)) / (end - start)

    def add_lidar_scan(self, scan):
        """Consume a capture-time upright scan. Return a reason for attempted pairs."""
        cfg = self.cfg
        if (not self.aligned or self._tipping() or scan.sweep_s < 0
                or not 0 <= self.t - scan.midpoint <= self.t - scan.t <= cfg.lidar.max_age_s
                or (self._lidar_after is not None and scan.t <= self._lidar_after)):
            return None
        old = self._scan_ref
        if old is not None and (scan.t <= old.t or scan.midpoint - old.midpoint < cfg.lidar.interval_s):
            return None
        self._scan_ref = scan
        if old is None:
            return None
        if scan.midpoint - old.midpoint > cfg.lidar.max_interval_s:
            self._slip_count = 0
            self._slip_until = -math.inf
            self.lidar_result = "scan gap"
            self.counts["lidar_skipped"] += 1
            return self.lidar_result
        why = self._fuse_lidar_pair(old, scan)
        if why == "ok":
            self.counts["lidar"] += 1
        else:
            self.counts["lidar_skipped"] += 1
            self._slip_count = 0
            self._slip_until = -math.inf
        self.lidar_result = why
        return why

    def _fuse_lidar_pair(self, old, scan):
        cfg = self.cfg
        start, end = old.midpoint, scan.midpoint
        wheels = self._pair_wheel_twist(start, end)
        latest = next(((t, v) for t, v in reversed(self._wheel_history) if t <= self.t), None)
        if wheels is None or latest is None or latest[1] is None or self.t - latest[0] > cfg.lidar_wheel_gap_s:
            return "no capture wheels"
        speed = math.hypot(*wheels[:2])
        if speed < cfg.lidar_idle_speed:
            return "idle translation"
        change = np.asarray(latest[1][:2]) - wheels[:2]
        if math.hypot(*change) > cfg.lidar_max_wheel_change:
            return "changing wheel velocity"
        gyros = [g[2] for t, g, _ in self.window if start < t <= end]
        if not gyros or self.window[0][0] > start:
            return "no capture gyro"
        face = quat_to_rot(self.chassis_quat_in_base())
        yaw_rate = face[2, 2] * (sum(gyros) / len(gyros) - self.kf.bg[2])
        motion, why = match_scans(old, scan, cfg.lidar, (*wheels[:2], yaw_rate))
        if motion is None:
            return why
        if abs(motion.twist[2] - yaw_rate) > cfg.lidar_yaw_gate:
            return "gyro disagreement"
        covariance = motion.covariance[:2, :2]
        # Carry the same-interval residual forward only while wheel motion is steady.
        # Project both the correction and its uncertainty along measured travel.
        residual = motion.twist[:2] - wheels[:2]
        direction = wheels[:2] / speed
        speed_error = float(direction @ residual)
        variance = float(direction @ covariance @ direction)
        accepted = self.kf.update_scan_speed(speed_error, variance, direction @ face[:2],
                                            self.r_imu, gate=cfg.lidar_nis_gate)
        if accepted is None:
            return "ESKF gate"
        self._compare_lidar_wheels(end, speed_error, variance)
        return "ok"

    def _compare_lidar_wheels(self, stamp, speed_error, variance):
        cfg = self.cfg
        if speed_error ** 2 > cfg.lidar_slip_gate * (variance + cfg.lidar_slip_linear_sigma ** 2):
            self._slip_count = max(0, self._slip_count) + 1
            if self._slip_count >= cfg.lidar_slip_pairs:
                if not self.lidar_slip():
                    self.counts["lidar_slip_events"] += 1
                self._slip_until = stamp + cfg.lidar_slip_hold_s
        else:
            self._slip_count = min(0, self._slip_count) - 1
            if self._slip_count <= -cfg.lidar_slip_pairs:
                self._slip_until = -math.inf

    def add_d455_gyro(self, t, gyro, frame_id):
        calibration = self.d455_calibration
        if calibration is None or self.t is None:
            return
        if (frame_id != calibration.frame_id or not math.isfinite(t) or t <= 0
                or abs(t - self.t) > self.cfg.d455_max_age_s or not np.isfinite(gyro).all()):
            self._reset_d455_check("invalid_sample")
            self.counts["d455_rejected"] += 1
            return
        if self.d455_time is not None and t <= self.d455_time:
            return
        self.d455_time = t
        self.d455_pending.append((t, self.R_cd @ (gyro - calibration.bias)))

    def _reset_d455_check(self, state):
        self.d455_pending.clear()
        self.d455_agreement = 0
        self.d455_match_time = None
        self.d455_state = state

    def _checked_gyro(self, t, mpu, dt):
        cfg = self.cfg
        sample = None
        while self.d455_pending and self.d455_pending[0][0] <= t:
            sample = self.d455_pending.popleft()
        if self.d455_match_time is not None and t - self.d455_match_time > cfg.d455_max_age_s:
            self.d455_agreement = 0
            self.d455_state = "stale"
        if sample is None or t - sample[0] > cfg.d455_max_age_s:
            if self.d455_time is not None and t - self.d455_time > cfg.d455_max_age_s:
                self.d455_agreement = 0
                self.d455_state = "stale"
            return mpu, 0.0
        self.d455_match_time = sample[0]
        self.d455_residual = float(np.linalg.norm(sample[1] - (mpu - self.kf.bg)))
        if self.d455_residual > cfg.d455_max_disagreement:
            self.d455_agreement = 0
            self.d455_state = "disagrees_with_mpu"
            self.counts["d455_rejected"] += 1
            return mpu, 0.0
        self.d455_agreement = min(self.d455_agreement + 1, cfg.d455_recovery_samples)
        if self.d455_agreement < cfg.d455_recovery_samples:
            self.d455_state = "checking_agreement"
            return mpu, 0.0
        self.d455_state = "fused"
        self.counts["d455_fused"] += 1
        mpu_variance = cfg.gyro_noise ** 2 / dt
        weight = min(0.5, mpu_variance / (mpu_variance + self.d455_sigma ** 2))
        return (1.0 - weight) * mpu + weight * sample[1], weight

    def add_mag(self, t, mag, frame_id):
        calibration = self.mag_calibration
        if not (self.aligned and calibration is not None and frame_id == calibration.frame_id
                and math.isfinite(t) and abs(t - self.t) <= self.cfg.mag_max_age_s
                and (self.mag_time is None or t > self.mag_time)):
            return
        self.mag_time = t
        if self._tipping() or not np.isfinite(mag).all():
            return
        m = self.mount(calibration.correct(mag))
        norm = float(np.linalg.norm(m))
        if abs(norm - calibration.field) > self.cfg.mag_norm_tolerance * calibration.field:
            return
        heading, world = self.kf.field_heading(m)
        if math.hypot(*world[:2]) < 0.15 * norm:
            return
        dip = world[2] / norm
        if self.mag_ref is None:
            if self.still and self._wheels_allow_still(t):
                self.mag_ref = (heading, dip)
            return
        if abs(dip - self.mag_ref[1]) > self.cfg.mag_dip_tolerance:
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
        std = accs.std(axis=0).max()
        gravity_ok = abs(np.linalg.norm(accs.mean(axis=0)) - GRAVITY) < 0.5
        quiet = gyro_quiet and gravity_ok and std < cfg.still_accel_std
        if not self.aligned:
            if not (gyro_quiet and gravity_ok and self._wheels_allow_still(t)
                    and std < 2*cfg.still_accel_std):
                self.window = deque([(t, g, a)])
                self._high_accel_at = None
                self.still = False
                return
            if std >= cfg.still_accel_std:
                self._high_accel_at = t
            if self._high_accel_at is not None and self._high_accel_at >= self.window[0][0]:
                quiet = t-self.window[0][0] >= cfg.align_s and self._only_vibration(accs)
        self.still = long_enough and quiet

    def _only_vibration(self, accs):
        # A narrow parked vibration can exceed the raw acceleration limit.
        # Require a whole, densely sampled window with small residuals. The
        # filter still aligns from raw means and uses raw motion after startup.
        stamps = np.array([sample[0] for sample in self.window])
        if len(stamps) < 100 or np.any(np.diff(stamps) > .01):
            return False
        phase = (2*math.pi*self.cfg.align_vibration_hz)*(stamps-stamps[0])
        design = np.column_stack((np.cos(phase), np.sin(phase)))
        design -= design.mean(axis=0)
        gram = design.T @ design
        if not np.linalg.det(gram) > 1.e-12:
            return False
        centered = accs-accs.mean(axis=0)
        residual = centered - design @ np.linalg.solve(gram, design.T @ centered)
        return (np.max(abs(residual)) < self.cfg.still_accel_std
                and residual.std(axis=0).max() < .5*self.cfg.still_accel_std)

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
        if prev != st.state or (self._scan_ref is not None and self._tipping()):
            self._reset_lidar()

    # ── outputs ──────────────────────────────────────────────────────────
    @property
    def inverted(self):
        return bool(self.flip_status and self.flip_status.inverted)

    def chassis_quat_in_base(self):
        """base_link <- chassis_link, using the last selected face."""
        return (FLIP_Q[self.axis] if self.inverted else UPRIGHT_Q).copy()

    def base_quat(self):
        """odom <- base_link: the chassis attitude with the flip mapping applied."""
        # The face rotation is its own inverse.
        return quat_mul(self.kf.q, self.chassis_quat_in_base())

    def base_position(self):
        """Chassis origin (= base_link origin) in odom."""
        return self.kf.p - self.kf.R @ self.r_imu

    def base_twist(self):
        """(v, w) of base_link in base_link axes."""
        Rb = quat_to_rot(self.base_quat())
        v = Rb.T @ self.kf.v
        w_c = self.gyro_body - self.kf.bg
        Rbc = quat_to_rot(self.chassis_quat_in_base())
        return v, Rbc @ w_c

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
            "lidar_slip": self.lidar_slip(),
            "lidar_update": self.lidar_result,
            "nis": {k: round(v, 2) for k, v in self.kf.last_nis.items()},
            "counts": dict(self.counts),
            "pos_sigma": [round(math.sqrt(max(self.kf.P[i, i], 0.0)), 4) for i in range(3)],
            "yaw_sigma_deg": round(math.degrees(math.sqrt(max(self.kf.P[8, 8], 0.0))), 3),
            "mag_ref": self.mag_ref is not None,
            "d455_gyro": self.d455_state,
            "d455_gyro_disagreement_rad_s": self.d455_residual,
        }
