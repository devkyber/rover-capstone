"""Check every corner's IDs and directions in one pass (MOVES the servos).

  sudo -n /usr/bin/systemctl stop rover-capstone.service   # it owns the port
  ros2 run rover_drive dxl_direction_test
  ros2 run rover_drive dxl_direction_test --only FL       # one corner

Lift the chassis so no wheel touches anything. For each corner in turn
(FL, FR, RL, RR) the tool:

  1. spins the DRIVE servo slowly for 2 s with the sign from rover.yaml,
     so the wheel should roll the chassis FORWARD (top of the tyre moving
     toward the front) with the wheel pointing straight ahead;
  2. turns the STEERING servo 20 deg with the sign from rover.yaml, so the
     front of that wheel should point LEFT (counter-clockwise seen from
     above), then back to straight ahead.

After each motion answer what you saw:
  y  right corner, right direction
  r  right corner, REVERSED direction
  w  a different corner moved (then type which one: FL/FR/RL/RR)
  n  nothing moved

At the end it prints the rover.yaml lines to change. Nothing is written to
the file. Ctrl-C stops the drive servos and leaves steering where it is.
"""
import argparse
import os
import time

import yaml

from .bus import (ADDR_GOAL_POSITION, ADDR_GOAL_VELOCITY, ADDR_OPERATING_MODE,
                  ADDR_PROFILE_ACCEL, ADDR_PROFILE_VELOCITY, MODE_EXTENDED_POSITION,
                  MODE_VELOCITY, BusError, DxlBus)
from .controller import effective_zero, steering_limits_required

CORNERS = ("FL", "FR", "RL", "RR")
DRIVE_RAW = 20           # x 0.229 rpm = 4.6 rpm: 0.05 m/s at the 0.100 m wheel
DRIVE_S = 3.0
STEER_DEG = 20.0
ADDR_PRESENT_VELOCITY = 128
ADDR_PRESENT_POSITION = 132


def default_config():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("rover_drive"), "config", "rover.yaml")


def signed32(v):
    """Bus reads may already be signed; only convert raw unsigned values."""
    return v - (1 << 32) if v >= (1 << 31) else v


def ask(prompt):
    while True:
        a = input(prompt).strip().lower()
        if a in ("y", "r", "n"):
            return a, None
        if a == "w":
            c = input("    which corner moved? (FL/FR/RL/RR) ").strip().upper()
            if c in CORNERS:
                return a, c
        print("    answer y, r, w or n")


def drive_step(bus, name, w):
    i, sign = w["drive_id"], w["drive_sign"]
    bus.torque([i], False)
    bus.write1(i, ADDR_OPERATING_MODE, MODE_VELOCITY)
    bus.torque([i], True)
    goal = sign * DRIVE_RAW
    print(f"  DRIVE {name} id {i}: goal {goal:+d} for {DRIVE_S:.0f} s -> expect FORWARD roll")
    seen = []
    try:
        bus.write4(i, ADDR_GOAL_VELOCITY, goal)
        t_end = time.monotonic() + DRIVE_S
        while time.monotonic() < t_end:
            seen.append(signed32(bus.read4(i, ADDR_PRESENT_VELOCITY)))
            time.sleep(0.1)
    finally:
        bus.write4(i, ADDR_GOAL_VELOCITY, 0)
    mean = sum(seen[5:]) / max(1, len(seen[5:]))
    print(f"    encoder: mean present velocity {mean:+.1f} (goal {goal:+d})")
    return ask("    forward roll on this corner? [y/r/w/n] ")


def steer_step(bus, name, w):
    i, sign = w["steer_id"], w["steer_sign"]
    bus.torque([i], False)
    bus.write1(i, ADDR_OPERATING_MODE, MODE_EXTENDED_POSITION)
    bus.write4(i, ADDR_PROFILE_ACCEL, 10)
    bus.write4(i, ADDR_PROFILE_VELOCITY, 30)          # about 7 rpm
    present = signed32(bus.read4(i, ADDR_PRESENT_POSITION))
    zero = effective_zero(w["steer_zero"], present)
    left = zero + sign * round(STEER_DEG / 360.0 * 4096)
    bus.torque([i], True)
    print(f"  STEER {name} id {i}: straight {zero}, then {STEER_DEG:.0f} deg -> {left} "
          f"-> expect wheel front pointing LEFT")
    bus.write4(i, ADDR_GOAL_POSITION, zero)
    time.sleep(1.5)
    print("    -> turning LEFT now")
    bus.write4(i, ADDR_GOAL_POSITION, left)
    time.sleep(3.0)
    reached = signed32(bus.read4(i, ADDR_PRESENT_POSITION))
    bus.write4(i, ADDR_GOAL_POSITION, zero)
    print(f"    encoder: reached {reached} (goal {left})")
    ans = ask("    front of this wheel turned LEFT? [y/r/w/n] ")
    time.sleep(1.0)
    return ans


def all_wheels(bus, wheels):
    """Steer every wheel straight, then drive all four together forward and back."""
    steer = {n: w["steer_id"] for n, w in wheels.items()}
    drive = {n: w["drive_id"] for n, w in wheels.items()}
    for n, i in steer.items():
        bus.torque([i], False)
        bus.write1(i, ADDR_OPERATING_MODE, MODE_EXTENDED_POSITION)
        bus.write4(i, ADDR_PROFILE_ACCEL, 10)
        bus.write4(i, ADDR_PROFILE_VELOCITY, 30)
    bus.torque(steer.values(), True)
    for n, i in steer.items():
        zero = effective_zero(wheels[n]["steer_zero"], signed32(bus.read4(i, ADDR_PRESENT_POSITION)))
        bus.write4(i, ADDR_GOAL_POSITION, zero)
    time.sleep(1.5)
    for i in drive.values():
        bus.torque([i], False)
        bus.write1(i, ADDR_OPERATING_MODE, MODE_VELOCITY)
    bus.torque(drive.values(), True)
    for label, d in (("FORWARD", 1), ("BACKWARD", -1)):
        goals = {w["drive_id"]: d * w["drive_sign"] * DRIVE_RAW for w in wheels.values()}
        print(f"  all wheels {label} 3 s: goals {goals}")
        bus.sync_write4(ADDR_GOAL_VELOCITY, goals)
        time.sleep(3.0)
        print("    encoder:", {n: signed32(bus.read4(i, ADDR_PRESENT_VELOCITY)) for n, i in drive.items()})
        bus.sync_write4(ADDR_GOAL_VELOCITY, {i: 0 for i in drive.values()})
        time.sleep(1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", help="drive parameter YAML (default: installed rover.yaml)")
    ap.add_argument("--only", choices=CORNERS, help="test one corner")
    ap.add_argument("--steer-only", action="store_true", help="skip the drive servos")
    ap.add_argument("--drive-only", action="store_true", help="skip the steering servos")
    ap.add_argument("--all-wheels", action="store_true",
                    help="steer all straight, drive all forward 3 s, stop, backward 3 s")
    a = ap.parse_args()
    path = a.config or default_config()
    with open(path) as f:
        params = yaml.safe_load(f)["drive"]["ros__parameters"]
    restricted = params.get("steer_asymmetric_limits", False) or params.get("steer_outward_only", False)
    if steering_limits_required(params["wheel_radius"], restricted):
        if a.all_wheels or a.steer_only or not a.drive_only:
            ap.error("the raw steering sweep is outside the Ø200 profile. --drive-only tests wheel spin with the chassis lifted.")
    wheels = params["wheels"]
    corners = [a.only] if a.only else list(CORNERS)
    print(f"config: {path}")
    for n in corners:
        w = wheels[n]
        print(f"  {n}: drive {w['drive_id']} (sign {w['drive_sign']:+d}), "
              f"steer {w['steer_id']} (sign {w['steer_sign']:+d}, zero {w['steer_zero']})")
    if input("\nAll wheels lifted off the ground and clear of hands? type yes: ").strip() != "yes":
        print("stopped: nothing moved")
        return
    bus = DxlBus(params["port"], params["baud"])
    drive_ids = [wheels[n]["drive_id"] for n in CORNERS]
    results = {}
    try:
        missing = [(n, r, wheels[n][k]) for n in corners for r, k in (("drive", "drive_id"), ("steer", "steer_id"))
                   if bus.ping(wheels[n][k]) is None]
        for n, r, i in missing:
            print(f"  no reply from {n} {r} id {i}")
        if a.all_wheels:
            all_wheels(bus, wheels)
            return
        for n in corners:
            print(f"\n== {n}")
            steps = [("drive", drive_step), ("steer", steer_step)]
            if a.steer_only:
                steps = steps[1:]
            if a.drive_only:
                steps = steps[:1]
            for role, step in steps:
                i = wheels[n][role + "_id"]
                if any(m[2] == i for m in missing):
                    results[(n, role)] = ("n", None)
                    continue
                try:
                    results[(n, role)] = step(bus, n, wheels[n])
                except BusError as e:
                    print(f"    bus error: {e}")
                    results[(n, role)] = ("n", None)
    finally:
        try:
            bus.sync_write4(ADDR_GOAL_VELOCITY, {i: 0 for i in drive_ids})
        finally:
            bus.close()

    print("\n== result")
    changes = []
    for (n, role), (ans, other) in results.items():
        key = role + "_sign"
        if ans == "y":
            print(f"  {n} {role}: OK")
        elif ans == "r":
            print(f"  {n} {role}: reversed -> {key}: {-wheels[n][key]}")
            changes.append(f"{n}: {key}: {-wheels[n][key]}")
        elif ans == "w":
            print(f"  {n} {role}: id {wheels[n][role + '_id']} is on corner {other} -> "
                  f"set {other}: {role}_id: {wheels[n][role + '_id']} (then rerun to check signs)")
            changes.append(f"{other}: {role}_id: {wheels[n][role + '_id']}")
        else:
            print(f"  {n} {role}: did not move (id {wheels[n][role + '_id']}: power, cable or id)")
    print("\nrover.yaml changes:" if changes else "\nrover.yaml needs no change.")
    for c in changes:
        print("  " + c)


if __name__ == "__main__":
    main()
