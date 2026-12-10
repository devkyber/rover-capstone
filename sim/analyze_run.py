#!/usr/bin/env python3
"""Driving metrics from one run bag, vehicle or simulator, so the two compare.

  source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
  python3 sim/analyze_run.py logs/vehicle_runs/<run>/bag [--json out.json]

Only recorded topics are used (no ground truth), so the numbers mean the same
on the rover and in the simulator:
  autonomy time    mission state not IDLE
  distance         integral of |odometry speed|
  speed            odometry speed while Nav2 commands motion
  tracking         measured / commanded speed (median), commanded from /cmd_vel/nav
  sideways share   fraction of commanded motion more than 30 deg off the chassis axis
  steering motion  sum of |steering change| over the four wheels per metre driven,
                   and direction reversals of the steering per minute of motion
  reverse share    time Nav2 commands backwards (recovery back-ups)
  mapped free area final /map cells 0..25
  gyro vs odometry correlation of IMU z rate and the odometry yaw rate
"""
import argparse
import json
import math
import re
from collections import Counter

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = ["/odometry/local", "/cmd_vel/nav", "/cmd_vel/teleop", "/rover/wheel_states",
          "/rover/mission_status", "/map", "/imu/mpu/data_raw", "/rover/battery"]


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
    out = {t: [] for t in TOPICS}
    cls = {t: get_message(types[t]) for t in TOPICS if t in types}
    last_map = None
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == "/map":
            last_map = (t * 1e-9, data)            # only the final map is needed
            continue
        out[topic].append((t * 1e-9, deserialize_message(data, cls[topic])))
    if last_map:
        out["/map"] = [(last_map[0], deserialize_message(last_map[1], cls["/map"]))]
    return out


def series(rows, f):
    if not rows:
        return np.zeros(0), np.zeros((0,))
    return np.array([t for t, _ in rows]), np.array([f(m) for _, m in rows], dtype=float)


def interp_hold(t_src, v_src, t):
    """Value of a step signal (last sample) at times t."""
    if len(t_src) == 0:
        return np.zeros(len(t))
    i = np.clip(np.searchsorted(t_src, t, side="right") - 1, 0, len(t_src) - 1)
    out = v_src[i]
    return np.where(t < t_src[0], 0.0, out)


def analyze(path):
    d = read(path)
    res = {}
    # mission
    states, details = [], []
    for t, m in d["/rover/mission_status"]:
        try:
            s = json.loads(m.data)
        except ValueError:
            continue
        states.append((t, s.get("state", "")))
        details.append(s.get("detail", ""))
    ts = np.array([t for t, _ in states])
    active = np.array([s not in ("IDLE", "") for _, s in states])
    res["mission_states"] = dict(Counter(s for _, s in states))
    # odometry
    to, vx = series(d["/odometry/local"], lambda m: m.twist.twist.linear.x)
    _, vy = series(d["/odometry/local"], lambda m: m.twist.twist.linear.y)
    _, wz = series(d["/odometry/local"], lambda m: m.twist.twist.angular.z)
    if len(to) < 2:
        return {"error": "no odometry"}
    dt = np.clip(np.diff(to, prepend=to[0]), 0, 0.2)
    speed = np.hypot(vx, vy)
    res["duration_s"] = round(float(to[-1] - to[0]), 1)
    act = interp_hold(ts, active.astype(float), to) > 0.5 if len(ts) else np.zeros(len(to), bool)
    res["autonomy_time_s"] = round(float(dt[act].sum()), 1)
    res["distance_m"] = round(float((speed * dt).sum()), 2)
    res["distance_autonomy_m"] = round(float((speed * dt)[act].sum()), 2)
    # commands
    tc, cx = series(d["/cmd_vel/nav"], lambda m: m.linear.x)
    _, cy = series(d["/cmd_vel/nav"], lambda m: m.linear.y)
    _, cw = series(d["/cmd_vel/nav"], lambda m: m.angular.z)
    res["teleop_messages"] = len(d["/cmd_vel/teleop"])
    if len(tc):
        cvx, cvy = interp_hold(tc, cx, to), interp_hold(tc, cy, to)
        cmd_speed = np.hypot(cvx, cvy)
        moving = act & (cmd_speed > 0.01)
        res["nav_moving_time_s"] = round(float(dt[moving].sum()), 1)
        if moving.any():
            res["speed_mps"] = {"mean": round(float(speed[moving].mean()), 3),
                                "p95": round(float(np.percentile(speed[moving], 95)), 3),
                                "cmd_mean": round(float(cmd_speed[moving].mean()), 3)}
            res["tracking_ratio_median"] = round(float(np.median(speed[moving] / cmd_speed[moving])), 2)
            off = np.abs(np.arctan2(np.abs(cvy), np.abs(cvx)))[moving]
            res["sideways_share"] = round(float((off > math.radians(30)).mean()), 2)
            res["reverse_share"] = round(float(((cvx < -0.01) & (np.abs(cvy) < np.abs(cvx)))[moving].mean()), 2)
        # how much the commanded heading moves: deg per second of motion
        nz = np.hypot(cx, cy) > 0.01
        hd = np.unwrap(np.arctan2(cy[nz], cx[nz]))
        if len(hd) > 2:
            tt = tc[nz]
            res["cmd_heading_change_deg_per_s"] = round(
                float(np.degrees(np.abs(np.diff(hd))).sum() / max(1e-3, (tt[-1] - tt[0]))), 1)
    # steering
    tw = [t for t, _ in d["/rover/wheel_states"]]
    if tw:
        st = np.array([[w.steer for w in m.wheels] for _, m in d["/rover/wheel_states"]])
        tw = np.array(tw)
        dst = np.abs(np.diff(st, axis=0))
        dst[dst > 1.0] = 0                                   # wrap or glitch
        sp_w = interp_hold(to, speed, tw[1:])
        act_w = interp_hold(ts, active.astype(float), tw[1:]) > 0.5 if len(ts) else np.zeros(len(tw) - 1, bool)
        dist_w = (sp_w * np.clip(np.diff(tw), 0, 0.2))[act_w].sum()
        res["steer_deg_per_m"] = round(float(np.degrees(dst[act_w].sum()) / max(dist_w, 1e-3)), 1)
        # reversals: sign changes of a smoothed steering rate above 2 deg/s
        k = 5
        sm = np.apply_along_axis(lambda c: np.convolve(c, np.ones(k) / k, "same"), 0, st)
        rate = np.diff(sm, axis=0) / np.clip(np.diff(tw), 1e-3, 0.2)[:, None]
        sig = np.sign(np.where(np.abs(rate) > math.radians(2), rate, 0))
        flips = 0
        for c in range(sig.shape[1]):
            s = sig[:, c][act_w]
            s = s[s != 0]
            flips += int((s[1:] != s[:-1]).sum())
        move_min = max(1e-3, (np.clip(np.diff(tw), 0, 0.2)[act_w & (sp_w > 0.01)]).sum() / 60)
        res["steer_reversals_per_wheel_per_min"] = round(flips / 4 / move_min, 1)
    # map
    if d["/map"]:
        m = d["/map"][0][1]
        g = np.asarray(m.data, dtype=np.int16)
        a = m.info.resolution ** 2
        res["mapped_free_m2"] = round(float(((g >= 0) & (g <= 25)).sum() * a), 1)
        res["mapped_occupied_m2"] = round(float((g > 65).sum() * a), 2)
    # gyro vs odometry yaw rate
    ti, gz = series(d["/imu/mpu/data_raw"], lambda m: m.angular_velocity.z)
    if len(ti) and np.std(wz) > 1e-3:
        g_at = np.interp(to, ti, gz)
        res["gyro_vs_odom_yaw_corr"] = round(float(np.corrcoef(g_at, wz)[0, 1]), 3)
    def volts(m):
        try:
            v = (json.loads(m.data).get("battery") or {}).get("v")
        except ValueError:
            v = None
        return float("nan") if v is None else v
    tb, bv = series(d["/rover/battery"], volts)
    if len(bv) and np.isfinite(bv).any():
        res["battery_v"] = [round(float(np.nanmax(bv[:20])), 2), round(float(np.nanmin(bv[-20:])), 2)]
    # mission events (distinct detail lines in order)
    ev, last = [], None
    for x in details:
        key = re.sub(r"[-0-9.]+", "#", x)              # countdowns and coordinates
        if key != last:
            ev.append(x)
            last = key
    res["mission_details"] = ev[:40]
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--json")
    a = ap.parse_args()
    r = analyze(a.bag)
    print(json.dumps(r, indent=1, ensure_ascii=False))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(r, f, indent=1)


if __name__ == "__main__":
    main()
