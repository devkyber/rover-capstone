# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard"]
# ///
"""Compare the C++ ESKF with the Python reference at each accepted input."""
import argparse
from collections import Counter, deque
from dataclasses import replace
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
for name in ("rover_core", "rover_estimation"):
    sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / name))

from rover_core.swerve import Wheel, WheelMeasurement
from rover_estimation.eskf import GRAVITY, quat_from_rpy, quat_to_rot
from rover_estimation.estimator import Estimator, EstimatorConfig
from rover_estimation.imu_calibration import (D455_FILE, D455_TOPIC, MAG_FILE, MAG_TOPIC, D455Calibration,
                                             MagCalibration, load_calibration)

COUNT_KEYS = ("imu", "wheel", "wheel_skipped", "zupt", "hold", "mag", "gaps",
              "lidar", "lidar_skipped", "lidar_slip_events", "d455_fused", "d455_rejected")
NIS_KEYS = ("wheel", "lidar", "zupt", "zaru", "gravity", "mag")


def words(*values):
    return " ".join(map(str, values)) + "\n"


def snapshot(est):
    flags = (est.aligned, est.still, est.inverted, est.wheels_present(), est.lidar_slip(),
             est.mag_ref is not None)
    counts = [est.counts[key] for key in COUNT_KEYS]
    state = (est.flip_status.state if est.flip_status else "",
             est.last["skip_reason"], est.lidar_result, est.d455_state)
    slip = est.last["slip_rms"]
    q = est.base_quat()
    v, w = est.base_twist()
    numeric = np.r_[est.flip_status.up_z if est.flip_status else 0.,
                    est.align_progress(), -1. if slip is None else slip,
                    est.base_position(), q[[1, 2, 3, 0]], v, w, est.kf.bg, est.kf.ba,
                    est.kf.P.ravel(), [est.kf.last_nis.get(key, -1.) for key in NIS_KEYS],
                    -1. if est.d455_residual is None else est.d455_residual,
                    est.flip_status.confirmed_at if est.flip_status and est.flip_status.confirmed_at is not None else -1.]
    return state, (*flags, *counts), numeric


class Comparison:
    def __init__(self, process, config, wheels, radius, axis="roll", rpy=(0., 0., 0.),
                 position=(0., 0., 0.), mag=None, d455=None):
        self.process = process
        self.est = Estimator(config, wheels, radius, axis, rpy, position,
                             mag_calibration=mag, d455_calibration=d455)
        self.max_error = np.zeros_like(snapshot(self.est)[2])
        self.events = Counter()
        self.totals = Counter()
        self.faces = Counter()
        process.stdin.write(words(axis, radius, int(mag is not None), int(d455 is not None),
                                  len(wheels), *rpy, *position))
        if mag is not None:
            process.stdin.write(words(json.dumps(mag.frame_id), mag.field, *mag.offset, *mag.correction.ravel()))
        if d455 is not None:
            process.stdin.write(words(json.dumps(d455.frame_id), json.dumps(d455.mpu_frame_id),
                                      *d455.bias, *d455.sigma, *d455.rotation.ravel()))
        for wheel in wheels:
            process.stdin.write(words(wheel.name, wheel.x, wheel.y, wheel.offset))

    def step(self, kind, *args):
        if kind in ("i", "j"):
            t, g, a, frame, *source = args
            self.est.add_imu(t, g, a, frame, face_time=source[0] if source else None)
            payload = (t, json.dumps(frame), *g, *a, *source)
        elif kind == "w":
            t, measurements = args
            self.est.add_wheels(t, measurements)
            payload = (t, len(measurements), *(item for m in measurements
                       for item in (m.name, m.steer, m.steer_rate, m.rate, m.weight)))
        elif kind == "s":
            s, = args
            s = replace(s, ranges=np.asarray(s.ranges, dtype=np.float32))
            self.est.add_lidar_scan(s)
            payload = (s.t, s.sweep_s, s.angle_min, s.angle_increment, s.range_min,
                       s.range_max, *s.mount_xy, s.mount_yaw, len(s.ranges), *map(float, s.ranges))
        elif kind in ("m", "d"):
            t, sample, frame = args
            add = self.est.add_mag if kind == "m" else self.est.add_d455_gyro
            add(t, sample, frame)
            payload = (t, json.dumps(frame), *sample)
        else:
            self.totals.update(self.est.counts)
            self.est.reset()
            payload = ()
        self.process.stdin.write(words(kind, *payload))
        self.process.stdin.flush()
        text = self.process.stdout.readline()
        parts = text.split('"', 8)
        self.events[kind] += 1
        where = f"{kind} #{self.events[kind]} at filter time {self.est.t}"
        if len(parts) != 9:
            raise AssertionError(f"{where}: invalid C++ snapshot {text!r}")
        state, flags, values = snapshot(self.est)
        self.faces[state[0]] += 1
        actual_state = tuple(parts[1:8:2])
        if actual_state != state:
            raise AssertionError(f"{where}: C++ status {actual_state!r}, Python {state!r}")
        actual = np.fromstring(parts[8], sep=" ")
        if tuple(actual[:len(flags)]) != flags:
            raise AssertionError(f"{where}: C++ flags/counters {actual[:len(flags)]!r}, Python {flags!r}")
        actual = actual[len(flags):]
        if np.dot(actual[6:10], values[6:10]) < 0:
            actual[6:10] *= -1
        delta = np.abs(actual - values)
        if not np.allclose(actual, values, atol=2e-9, rtol=2e-8):
            np.testing.assert_allclose(actual, values, atol=2e-9, rtol=2e-8, err_msg=where)
        np.maximum(self.max_error, delta, out=self.max_error)

    def report(self, name):
        counts = self.totals + Counter(self.est.counts)
        e = self.max_error
        return dict(run=name, events=dict(self.events), faces=dict(self.faces), counts=dict(counts),
                    max_position_m=float(max(e[3:6])), max_quaternion_component=float(max(e[6:10])),
                    max_twist_component=float(max(e[10:16])), max_bias_component=float(max(e[16:22])),
                    max_covariance_element=float(max(e[22:247])), max_nis=float(max(e[247:-1])),
                    max_d455_residual_rad_s=float(e[-1]))


def synthetic_case(process, axis, sign, room, raycast):
    from test_auxiliary_imu import d455_calibration, mag_calibration

    wheels = [Wheel(name, x, y, .018) for name, x, y in
              (("FL", .15, .12), ("FR", .15, -.12), ("RL", -.15, .12), ("RR", -.15, -.12))]
    mag, d455 = mag_calibration(), d455_calibration()
    check = Comparison(process, EstimatorConfig(), wheels, .05, axis,
                       position=(.02, -.04, .01), mag=mag, d455=d455)
    accel = (0., 0., sign * GRAVITY)
    raw_mag = np.linalg.solve(mag.correction, [40., 0., 30. * sign]) + mag.offset
    for i in range(630):
        t = i / 200
        check.step("i", t, (0., 0., .002), accel, d455.mpu_frame_id)
        if i % 4 == 0:
            check.step("w", t, [WheelMeasurement(w.name, 0., 0., 0. if i < 320 else sign * 2.8)
                                for w in wheels])
        if i % 40 == 0:
            check.step("m", t, raw_mag, mag.frame_id)
            if i >= 320:
                check.step("s", raycast(room, (1.5, 1.5, 0.), t))
    if not (check.est.aligned and check.est.inverted == (sign < 0) and
            check.est.counts["lidar"] > 0 and check.est.counts["lidar_slip_events"] > 0 and
            check.est.counts["mag"] > 0):
        raise AssertionError("synthetic fixture did not exercise alignment, fusion, slip and heading")
    for i in range(1, 16):
        t = check.est.t + .005
        if i <= 9:
            camera = d455.bias + ([1., 0., 0.] if i in (8, 9) else [0., 0., .28])
            check.step("d", t - .001, camera, d455.frame_id)
        check.step("i", t, (0., 0., .24), accel, d455.mpu_frame_id)
    if (check.est.counts["d455_fused"], check.est.counts["d455_rejected"], check.est.d455_state) != (3, 2, "stale"):
        raise AssertionError("synthetic fixture did not exercise gyro fusion, disagreement and staleness")
    check.step("i", 4., (0., 0., 0.), accel, d455.mpu_frame_id)
    check.step("r")
    return check.report(f"synthetic-{axis}-{sign:+d}")


def tumble_case(process):
    from rover_core.swerve import Twist2D, wheel_commands

    wheels = [Wheel(name, x, y, .018) for name, x, y in
              (("FL", .15, .12), ("FR", .15, -.12), ("RL", -.15, .12), ("RR", -.15, -.12))]
    radius = .1
    check = Comparison(process, EstimatorConfig(), wheels, radius)
    dt = .005

    def segment(samples, start_roll, angular_rate=0., inverted=False, drive=False):
        velocity = Twist2D(.16, .06, 0.) if drive else Twist2D(0., 0., 0.)
        commands = wheel_commands(velocity, wheels, radius, inverted=inverted)
        for i in range(1, samples + 1):
            t = (check.est.t or 0.) + dt
            roll = start_roll + i * dt * angular_rate
            check.step("i", t, (angular_rate, 0., 0.),
                       (0., GRAVITY * math.sin(roll), GRAVITY * math.cos(roll)), "imu_mpu")
            if i % 4 == 0:
                check.step("w", t, [WheelMeasurement(w.name, w.steer, 0., w.rate) for w in commands])

    segment(320, 0.)
    assert check.est.aligned and check.est.flip_status.state == "UPRIGHT"
    segment(400, 0., math.pi / 2)
    segment(140, math.pi, inverted=True)
    assert check.est.flip_status.state == "INVERTED"
    assert len({"TRANSITION", "ON_SIDE"} & check.faces.keys()) > 0
    before = check.est.base_position().copy()
    segment(220, math.pi, inverted=True, drive=True)
    assert check.est.flip_status.state == "INVERTED"
    assert np.all(check.est.base_position()[:2] - before[:2] > [.12, .04])
    segment(100, math.pi, inverted=True)
    segment(400, math.pi, math.pi / 2, inverted=True)
    segment(140, 2 * math.pi)
    assert check.est.flip_status.state == "UPRIGHT"
    return check.report("tumble-roll-and-inverted-crab")


def mounted_level_case(process, sign):
    rpy = np.deg2rad([6.4, -.75, -90.])
    check = Comparison(process, EstimatorConfig(), [], .1, rpy=rpy)
    mount = quat_to_rot(quat_from_rpy(*rpy))
    accel = sign * (GRAVITY - .13) * mount[2]
    for i in range(500):
        check.step("i", i / 200, (0., 0., 0.), accel, "imu_mpu")
    assert check.est.aligned and check.est.inverted == (sign < 0)
    np.testing.assert_allclose(check.est.base_rpy()[:2], 0., atol=1e-6)
    np.testing.assert_allclose(check.est.kf.ba, [0., 0., -sign * .13], atol=1e-6)
    return check.report(f"mounted-level-{sign:+d}")


def recorded(process, run):
    sys.path.insert(0, str(ROOT / "tools"))
    from mcap_ros2.reader import read_ros2_messages
    import yaml
    from replay_lidar_odometry import upright_inputs, odometry, IMU, WHEELS, RESET, xyz

    config_dir = run / "config"
    with (config_dir / "estimation.yaml").open(encoding="utf-8") as stream:
        e = yaml.safe_load(stream)["estimator"]["ros__parameters"]
    with (config_dir / "rover.yaml").open(encoding="utf-8") as stream:
        d = yaml.safe_load(stream)["drive"]["ros__parameters"]
    wheels = [Wheel(name, w["x"], w["y"], w.get("offset", 0.)) for name, w in d["wheels"].items()]
    mag, mag_status = load_calibration(config_dir / MAG_FILE, MagCalibration)
    d455, d455_status = load_calibration(config_dir / D455_FILE, D455Calibration)
    for status in (mag_status, d455_status):
        if status.startswith("invalid:"):
            raise ValueError(f"{run.name}: {status}")
    check = Comparison(process, EstimatorConfig(), wheels,
                       e.get("wheel_radius", d["wheel_radius"]), d.get("flip_axis", "roll"),
                       np.deg2rad(e.get("imu_rpy_deg", [0., 0., 0.])),
                       e.get("imu_position", [0., 0., 0.]), mag=mag, d455=d455)
    scans, sources, _ = upright_inputs(run, odometry(run))
    if e.get("instantaneous_scans"):
        scans = [(receipt, replace(scan, sweep_s=0.)) for receipt, scan in scans]
    pending, cursor = deque(maxlen=4), 0
    bags = sorted((run / "bag").glob("*.mcap"))
    if len(bags) != 1:
        raise ValueError(f"{run.name} requires one MCAP bag, found {len(bags)}")
    topics = [IMU, WHEELS, RESET, *([MAG_TOPIC] if mag is not None else []),
              *([D455_TOPIC] if d455 is not None else [])]
    for rec in read_ros2_messages(str(bags[0]), topics=topics):
        msg, topic, receipt = rec.ros_msg, rec.channel.topic, rec.log_time_ns
        while cursor < len(scans) and scans[cursor][0] <= receipt:
            if check.est.aligned:
                pending.append(scans[cursor][1])
            cursor += 1
        while pending:
            scan = pending[0]
            age = receipt * 1e-9 - scan.t
            if abs(age) > check.est.cfg.lidar.max_age_s:
                pending.popleft()
            elif check.est.t >= scan.midpoint:
                check.step("s", pending.popleft())
            else:
                break
        if topic == RESET:
            check.step("r")
            pending.clear()
            continue
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        if topic == IMU:
            check.step("i", t, xyz(msg.angular_velocity), xyz(msg.linear_acceleration), msg.header.frame_id)
        elif topic == WHEELS:
            check.step("w", t or receipt * 1e-9,
                       [WheelMeasurement(w.name, w.steer, w.steer_rate, w.wheel_rate,
                                         0. if w.hardware_error else 1.) for w in msg.wheels])
        elif topic == MAG_TOPIC:
            check.step("m", t, tuple(x * 1e6 for x in xyz(msg.magnetic_field)), msg.header.frame_id)
        elif topic == D455_TOPIC and msg.angular_velocity_covariance[0] != -1.:
            check.step("d", t, xyz(msg.angular_velocity), msg.header.frame_id)
    result = check.report(run.name)
    if not (result["counts"].get("wheel") and result["events"].get("s")):
        raise AssertionError(f"{run.name}: expected aligned wheel updates and upright scan inputs")
    return dict(result, scan_sources=dict(sources))


def alignment_clock_case(process, axis, inverted, rewind):
    check = Comparison(process, EstimatorConfig(), [], .1, axis)
    angle = math.radians(135 if inverted else 45)
    up = np.array((math.sin(angle), 0., math.cos(angle)) if axis == 'pitch' else
                  (0., math.sin(angle), math.cos(angle)))
    for i in range(800):
        source = 10 + i / 200
        ros = source - (5 if rewind and i >= 400 else 0)
        check.step('j', ros, (0., 0., 0.), up * GRAVITY, 'imu', source)
    assert check.est.aligned and check.est.inverted == inverted
    assert check.est.flip_status.state == 'TRANSITION'
    assert check.est.flip_status.confirmed_at >= (12 if rewind else 10)
    return check.report(f'alignment-{axis}-{inverted}-rewind-{rewind}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cpp", type=Path, required=True, help="built estimator_equivalence executable")
    parser.add_argument("--runs", type=Path)
    parser.add_argument("--run", action="append", help="bag directory name, repeatable")
    args = parser.parse_args()
    if bool(args.runs) != bool(args.run):
        parser.error("--runs and one or more --run must be supplied together")
    if args.runs:
        cases = [(recorded, (args.runs / name,)) for name in args.run]
    else:
        from test_lidar_odometry import ROOM, scan
        cases = [(synthetic_case, (axis, sign, ROOM, scan))
                 for axis, sign in (("roll", 1), ("roll", -1), ("pitch", -1))]
        cases.append((tumble_case, ()))
        cases.extend((mounted_level_case, (sign,)) for sign in (1, -1))
        cases.extend((alignment_clock_case, (axis, face, rewind))
                     for axis in ('roll', 'pitch') for face in (False, True)
                     for rewind in (False, True))
    for replay, inputs in cases:
        with subprocess.Popen([str(args.cpp.resolve())], stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, text=True) as process:
            try:
                print(json.dumps(replay(process, *inputs)), flush=True)
            finally:
                # A failed comparison may leave the child waiting for a new event.
                process.stdin.close()
            if process.wait() != 0:
                raise RuntimeError(f"C++ comparison runner exited with status {process.returncode}")


if __name__ == "__main__":
    main()
