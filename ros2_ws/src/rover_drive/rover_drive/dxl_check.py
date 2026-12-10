"""Read-only DYNAMIXEL bus check and steering-zero helper.

  ros2 run rover_drive dxl_check                  # ping, model, mode, errors, positions
  ros2 run rover_drive dxl_check --watch-steering # read angles and allowed ranges with all torques off
  ros2 run rover_drive dxl_check --release-steering
        # also turns steering torque OFF so the wheels can be set straight by
        # hand; then run again without the flag and copy the printed zeros.
  ros2 run rover_drive dxl_check --center
        # MOVES the steering servos (slowly) to 2048, the horn's centre mark,
        # and holds them there with torque on: mount the wheels straight ahead
        # in this state and steer_zero is 2048. Wheels must be off or free.

Stop the drive service first (it owns the port):  sudo systemctl stop rover-capstone
Only --center commands motion.
"""
import argparse
from datetime import datetime, timezone
import json
import math
import os
import sys
import threading
import time

import yaml

from .bus import (ADDR_GOAL_POSITION, ADDR_HARDWARE_ERROR, ADDR_OPERATING_MODE,
                  ADDR_PROFILE_ACCEL, ADDR_PROFILE_VELOCITY, ADDR_TORQUE_ENABLE,
                  BusError, DxlBus)
from .controller import SwerveDrive, WheelConfig, effective_zero, steering_limits_required

MODE_POSITION = 3          # single-turn 0..4095: the move to the centre stays within one turn
CENTER = 2048
ADDR_PRESENT_POSITION = 132



def default_config():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("rover_drive"), "config", "rover.yaml")


def watch_steering(bus, params, recording=None, done=None):
    wheels = [WheelConfig(name, **cfg) for name, cfg in params["wheels"].items()]
    drive = SwerveDrive(wheels, params["wheel_radius"], params["max_drive_raw"],
                        steer_outward_only=params.get("steer_outward_only", False),
                        steer_asymmetric_limits=params.get("steer_asymmetric_limits", False))
    intervals = drive.steer_limits_deg
    servo_ids = [w.drive_id for w in wheels] + [w.steer_id for w in wheels]
    seen = {}
    outside = dict.fromkeys(intervals, 0)
    samples = 0
    start = time.monotonic()
    completed = False

    def write(record):
        if recording is not None:
            print(json.dumps(record), file=recording, flush=True)

    write({"type": "start", "utc": datetime.now(timezone.utc).isoformat(),
           "wheel_radius_m": drive.radius, "steer_limits_deg": intervals,
           "steer_ids": {w.name: w.steer_id for w in wheels},
           "configured_zero": {w.name: w.steer_zero for w in wheels}})
    try:
        while done is None or not done.is_set():
            enabled = [motor for motor in servo_ids if bus.read1(motor, ADDR_TORQUE_ENABLE)]
            if enabled:
                raise BusError(f"torque is on for servo IDs {enabled}; end the sweep and stop the drive service")
            pos = {w.name: bus.read4(w.steer_id, ADDR_PRESENT_POSITION) for w in wheels}
            if not seen:
                drive.zero = {w.name: effective_zero(w.steer_zero, pos[w.name]) for w in wheels}
                write({"type": "zero", "effective_zero": drive.zero})
            row = []
            angles = {}
            for w in wheels:
                n = w.name
                angle = math.degrees(drive.steer_angle(w, pos[n]))
                angles[n] = angle
                lo, hi = intervals[n]
                previous_low, previous_high = seen.get(n, (angle, angle))
                seen[n] = min(previous_low, angle), max(previous_high, angle)
                inside = lo <= angle <= hi
                outside[n] += int(not inside)
                state = "OK" if inside else "OUTSIDE"
                row.append(f"{n} {angle:+6.2f} deg [{lo:g}, {hi:g}] {state}")
            samples += 1
            write({"type": "sample", "elapsed_s": round(time.monotonic() - start, 6),
                   "present_position": pos, "angle_deg": angles, "all_torques_off": True})
            print(" | ".join(row), flush=True)
            if done is None:
                time.sleep(0.25)
            else:
                done.wait(0.25)
        completed = True
    except KeyboardInterrupt:
        completed = True
    finally:
        write({"type": "summary", "completed": completed, "samples": samples,
               "observed_range_deg": seen, "outside_samples": outside})
        print("\nObserved encoder range with torque off:")
        for n, (lo, hi) in seen.items():
            print(f"  {n}: {lo:+.2f} to {hi:+.2f} deg")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", help="drive parameter YAML (default: installed rover.yaml)")
    action = ap.add_mutually_exclusive_group()
    action.add_argument("--release-steering", action="store_true")
    action.add_argument("--center", action="store_true",
                        help="move steering servos to 2048 and hold (motion)")
    action.add_argument("--watch-steering", action="store_true",
                        help="print current and allowed steering angles while all servo torque is off")
    action.add_argument("--release-all", action="store_true", help="turn torque off for all eight servos")
    ap.add_argument("--record", help="write a new JSON Lines file while watching steering")
    a = ap.parse_args()
    if a.record and not a.watch_steering:
        ap.error("--record requires --watch-steering")
    with open(a.config or default_config()) as f:
        params = yaml.safe_load(f)["drive"]["ros__parameters"]
    restricted = params.get("steer_asymmetric_limits", False) or params.get("steer_outward_only", False)
    if a.center and steering_limits_required(params["wheel_radius"], restricted):
        ap.error("--center writes raw angles. Use --release-steering to set the Ø200 straight-ahead positions.")
    DRIVE = {n: w["drive_id"] for n, w in params["wheels"].items()}
    STEER = {n: w["steer_id"] for n, w in params["wheels"].items()}
    bus = DxlBus(params["port"], params["baud"])
    try:
        if a.release_all:
            ids = [*DRIVE.values(), *STEER.values()]
            bus.torque(ids, False)
            enabled = [motor for motor in ids if bus.read1(motor, ADDR_TORQUE_ENABLE)]
            if enabled:
                ap.error(f"torque is still on for servo IDs {enabled}")
            print("All drive and steering servo torques are off.")
            return
        if a.watch_steering:
            try:
                if a.record:
                    done = threading.Event()
                    if sys.stdin.isatty():
                        def wait_for_enter():
                            if sys.stdin.readline():
                                done.set()
                        print("Move one wheel at a time. Press Enter to finish and save.", flush=True)
                        threading.Thread(target=wait_for_enter, daemon=True).start()
                    with open(a.record, "x", encoding="utf8") as recording:
                        watch_steering(bus, params, recording, done)
                else:
                    watch_steering(bus, params)
            except (BusError, OSError) as exc:
                ap.error(str(exc))
            return
        print(f"{'corner':6} {'role':5} {'id':>3} {'model':>6} {'mode':>4} {'torque':>6} {'hw_err':>6} {'position':>9}")
        for role, table in (("drive", DRIVE), ("steer", STEER)):
            for name, i in table.items():
                model = bus.ping(i)
                if model is None:
                    print(f"{name:6} {role:5} {i:>3}   -- no reply --")
                    continue
                try:
                    mode = bus.read1(i, ADDR_OPERATING_MODE)
                    torque = bus.read1(i, ADDR_TORQUE_ENABLE)
                    hw = bus.read1(i, ADDR_HARDWARE_ERROR)
                    pos = bus.read4(i, ADDR_PRESENT_POSITION)
                except BusError as e:
                    print(f"{name:6} {role:5} {i:>3} {model:>6}  read failed: {e}")
                    continue
                print(f"{name:6} {role:5} {i:>3} {model:>6} {mode:>4} {torque:>6} {hw:>#6x} {pos:>9}")
        if a.center:
            ids = [i for i in STEER.values() if bus.ping(i) is not None]
            bus.torque(ids, False)
            for i in ids:
                bus.write1(i, ADDR_OPERATING_MODE, MODE_POSITION)
                bus.write4(i, ADDR_PROFILE_ACCEL, 10)
                bus.write4(i, ADDR_PROFILE_VELOCITY, 30)      # about 7 rpm
            bus.torque(ids, True)
            for i in ids:
                bus.write4(i, ADDR_GOAL_POSITION, CENTER)
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline:
                pos = {i: bus.read4(i, ADDR_PRESENT_POSITION) for i in ids}
                if all(abs(v - CENTER) <= 4 for v in pos.values()):
                    break
                time.sleep(0.1)
            print("steering at centre, torque ON (holding):",
                  {n: bus.read4(i, ADDR_PRESENT_POSITION) for n, i in STEER.items() if i in ids})
            print("mount the wheels pointing straight ahead; release with --release-steering")
        if a.release_steering:
            bus.torque(STEER.values(), False)
            print("steering torque OFF: set each wheel straight ahead by hand, then rerun without the flag")
        print("\nsteer_zero values for config/rover.yaml (valid only if the wheels point straight ahead now):")
        for name, i in STEER.items():
            try:
                print(f"  {name}: steer_zero: {bus.read4(i, ADDR_PRESENT_POSITION) % 4096}")
            except BusError:
                print(f"  {name}: no reading")
    finally:
        bus.close()


if __name__ == "__main__":
    main()
