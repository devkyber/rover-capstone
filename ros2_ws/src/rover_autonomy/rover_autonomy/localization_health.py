"""Scalar SLAM health logic shared by the live node and field-bag replay."""
from collections import deque
from dataclasses import dataclass
from math import atan2, degrees, hypot, isfinite, remainder, sqrt, tau


TOPIC = "/rover/localization_health"
POSE_TOPIC = "/pose"
PERIOD_S = 0.2
REPORT_TIMEOUT_S = 1.0
LEVELS = ("ok", "degraded", "lost")


@dataclass(frozen=True)
class HealthLimits:
    scan_window_s: float = 2.0
    min_scan_hz: float = 5.0
    degraded_age_s: float = 0.6
    lost_age_s: float = 2.0
    degraded_jump_m: float = 0.20
    lost_jump_m: float = 0.60
    degraded_jump_deg: float = 8.0
    lost_jump_deg: float = 18.0
    jump_hold_s: float = 1.0
    recovery_s: float = 2.0
    covariance_max_age_s: float = 5.0
    degraded_xy_sigma_m: float = 0.30
    degraded_yaw_sigma_deg: float = 15.0


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def correction(tf):
    p, q = tf.transform.translation, tf.transform.rotation
    if not all(map(isfinite, (p.x, p.y, q.x, q.y, q.z, q.w))) or abs(hypot(q.x, q.y, q.z, q.w) - 1) > .01:
        return None
    return p.x, p.y, atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def match_sigma(cov):
    """Largest planar principal-axis standard deviation, plus yaw."""
    xx, xy, yx, yy, yaw = (cov[i] for i in (0, 1, 6, 7, 35))
    if not all(map(isfinite, (xx, xy, yx, yy, yaw))) or min(xx, yy, yaw) < 0:
        return None
    major = (xx + yy + hypot(xx - yy, xy + yx)) / 2
    if not isfinite(major) or major <= 0 or major > xx + yy + 1e-9:
        return None
    return sqrt(major), degrees(sqrt(yaw))


class LocalizationHealth:
    def __init__(self, limits=HealthLimits()):
        self.limits = limits
        self._reset()

    def _reset(self):
        self.start = self.now = None
        self.scan_stamp = self.tf_stamp = self.pose_stamp = 0
        self.scan_times = deque(maxlen=256)
        self.first_scan = self.last_scan = self.last_tf = self.last_pose = None
        self.transform = self.sigma = None
        self.jump = (0., 0.)
        self.trigger_jump = None
        self.jump_time = self.jump_until = None
        self.jump_level = 0
        self.level = 1
        self.better_since = None

    def _clock(self, now):
        if self.now is not None and now < self.now:
            self._reset()
        if self.start is None:
            self.start = now
        self.now = now

    def scan(self, now, stamp, delay_s=0.):
        self._clock(now)
        if stamp <= self.scan_stamp:
            return
        self.scan_stamp, self.last_scan = stamp, now - max(0., delay_s)
        # Count every new scan for the rate. Delivery delay already ages the
        # scan through last_scan; dropping late scans here as well made a
        # CPU-starved subscriber report scan loss (vehicle run 2026-12-11
        # 23:15: LiDAR 10 Hz, health saw 2.5 Hz and paused navigation).
        if self.first_scan is None:
            self.first_scan = now
        self.scan_times.append(now)

    def tf(self, now, stamp, pose, delay_s=0.):
        self._clock(now)
        if stamp <= 0 or stamp < self.tf_stamp or pose is None:
            return None
        if stamp > self.tf_stamp:
            self.tf_stamp, self.last_tf = stamp, now - max(0., delay_s)
        old, self.transform = self.transform, pose
        if old is None or old == pose:
            return None
        metres = hypot(pose[0] - old[0], pose[1] - old[1])
        angle = abs(degrees(remainder(pose[2] - old[2], tau)))
        self.jump, self.jump_time = (metres, angle), now
        c = self.limits
        if metres >= c.lost_jump_m or angle >= c.lost_jump_deg:
            self.jump_level, self.jump_until = 2, now + c.jump_hold_s
            self.trigger_jump = self.jump
        elif metres >= c.degraded_jump_m or angle >= c.degraded_jump_deg:
            if self.jump_level < 2 or now >= self.jump_until:
                self.jump_level, self.jump_until = 1, now + c.jump_hold_s
                self.trigger_jump = self.jump
        return self.jump

    def covariance(self, now, stamp, cov, delay_s=0.):
        self._clock(now)
        if stamp > self.pose_stamp:
            self.pose_stamp, self.last_pose = stamp, now - max(0., delay_s)
            self.sigma = match_sigma(cov)

    def update(self, now):
        self._clock(now)
        c = self.limits
        while self.scan_times and self.scan_times[0] <= now - c.scan_window_s:
            self.scan_times.popleft()
        scan_hz = (len(self.scan_times) / c.scan_window_s
                   if self.first_scan is not None and now - self.first_scan >= c.scan_window_s else None)
        scan_age = None if self.last_scan is None else now - self.last_scan
        tf_age = None if self.last_tf is None else now - self.last_tf
        cov_age = None if self.last_pose is None else now - self.last_pose
        cov_fresh = self.sigma is not None and cov_age <= c.covariance_max_age_s
        raw, reasons = 0, []
        for source, age in (("scan", scan_age), ("map_odom", tf_age)):
            if age is None or age >= c.degraded_age_s:
                elapsed = now - self.start if age is None else age
                raw = max(raw, 2 if elapsed >= c.lost_age_s else 1)
                reasons.append(source + ("_missing" if age is None else "_stale"))
        if scan_hz is not None and scan_hz < c.min_scan_hz:
            raw = max(raw, 1)
            reasons.append("scan_rate")
        if self.jump_until is not None and now < self.jump_until:
            raw = max(raw, self.jump_level)
            reasons.append("map_odom_jump")
        if cov_fresh and (self.sigma[0] >= c.degraded_xy_sigma_m or self.sigma[1] >= c.degraded_yaw_sigma_deg):
            raw = max(raw, 1)
            reasons.append("scan_match_covariance")
        if raw >= self.level:
            self.level, self.better_since = raw, None
        else:
            if self.better_since is None:
                self.better_since = now
            if now - self.better_since >= c.recovery_s:
                self.level, self.better_since = raw, None
            else:
                reasons.append("recovering")
        jump_age = None if self.jump_time is None else now - self.jump_time
        return {"state": LEVELS[self.level], "observed_state": LEVELS[raw], "reasons": reasons,
                "scan_hz": scan_hz, "scan_age_s": scan_age, "map_odom_age_s": tf_age,
                "jump_m": self.jump[0], "jump_deg": self.jump[1], "jump_age_s": jump_age,
                "trigger_jump_m": self.trigger_jump[0] if self.trigger_jump else None,
                "trigger_jump_deg": self.trigger_jump[1] if self.trigger_jump else None,
                "covariance_age_s": cov_age, "covariance_fresh": cov_fresh,
                "xy_sigma_m": self.sigma[0] if self.sigma else None,
                "yaw_sigma_deg": self.sigma[1] if self.sigma else None}
