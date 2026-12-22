"""Compare simplified local controllers on frozen global paths in the mixed course.

The controllers use exact pose and a shared obstacle distance field. They omit
Nav2 plugin code, SLAM, perception, replanning, wheel transients and recoveries.
The reported stop drill measures a zero request through a simplified smoother.
A separate equal-speed stop drives the existing SimServo plant to zero.

python sim/controller_trials.py routes.json --output trials.json
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml

ROOT = Path(__file__).resolve().parents[1]
PACKAGES = ROOT / "ros2_ws/src"
for package in ("rover_sim", "rover_drive", "rover_core"):
    sys.path.insert(0, str(PACKAGES / package))

from rover_core.swerve import Twist2D, Wheel, limit_twist, reachable
from rover_drive.controller import configured_steering_limits
from rover_sim.world import World

CELL_M = 0.025


def load_yaml(package, relative):
    return yaml.safe_load((PACKAGES / package / relative).read_text(encoding="utf8"))


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


class Experiment:
    def __init__(self, snapshot, route):
        self.drive = load_yaml("rover_drive", "config/rover.yaml")["drive"]["ros__parameters"]
        self.wheels = [Wheel(*row) for row in configured_steering_limits(self.drive)]
        self.half = load_yaml("rover_sim", "config/d200_geometry.yaml")["footprint_half"]
        self.spec = load_yaml("rover_sim", "worlds/terrain_crossing.yaml")
        self.noise = load_yaml("rover_sim", "config/sim.yaml")["sim_world"]["ros__parameters"]
        self.start = np.asarray(snapshot["start"])
        self.goal = np.asarray(snapshot["goal"])
        self.person = snapshot["people"][0][:2]
        # The archive has a position, not a heading. Start at that position
        # heading toward the southern end on every trial.
        self.spec["people"][0]["path"].reverse()
        path = np.asarray(snapshot[route])
        arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        sample = np.arange(0, arc[-1], CELL_M)
        dense = np.column_stack([np.interp(sample, arc, path[:, i]) for i in (0, 1)])
        self.path = np.vstack((dense, self.goal[:2]))
        world = World(self.spec)
        mask = world.free_area_mask(CELL_M, (0, 0, *world.size))
        self.static = distance_transform_edt(mask) * CELL_M
        nav = load_yaml("rover_autonomy", "config/nav2.yaml")["controller_server"]["ros__parameters"]
        self.mppi = nav["FollowPath"] | load_yaml(
            "rover_autonomy", "config/limited_mppi.yaml")["controller_server"]["ros__parameters"]["FollowPath"]
        self.rpp = load_yaml("rover_autonomy", "test/fixtures/pure_pursuit.yaml")["controller_server"]["ros__parameters"]["FollowPath"]
        self.dt = self.mppi["model_dt"]
        self.xy_tol = nav["goal_checker"]["xy_goal_tolerance"]
        self.yaw_tol = nav["goal_checker"]["yaw_goal_tolerance"]

    def clearance(self, world, x, y):
        radius = math.hypot(*self.half)
        ix = np.clip((x / CELL_M).astype(int), 0, self.static.shape[1] - 1)
        iy = np.clip((y / CELL_M).astype(int), 0, self.static.shape[0] - 1)
        clear = self.static[iy, ix] - radius
        for person in world.people:
            gap = np.hypot(x - person.pos[0], y - person.pos[1]) - person.radius - radius
            clear = np.minimum(clear, gap)
        return clear

    def steer_cost(self, speed, yaw):
        # A wheel can roll in either direction. Its unit heading must fall
        # within half the servo interval around the mid-angle, modulo pi.
        bad = np.zeros_like(speed)
        for wheel in self.wheels:
            vx, vy = speed - yaw * wheel.y, yaw * wheel.x
            centre = (wheel.steer_max + wheel.steer_min) / 2
            half = (wheel.steer_max - wheel.steer_min) / 2
            dot = vx * math.cos(centre) + vy * math.sin(centre)
            speed2 = vx * vx + vy * vy
            bad += (dot * dot + 1e-12 < math.cos(half) ** 2 * speed2) & (speed2 > 1e-8)
        return bad

    def pursue(self, pose, progress):
        cfg = self.rpp
        i = min(len(self.path) - 1, progress + round(cfg["lookahead_dist"] / CELL_M))
        offset = self.path[i] - pose[:2]
        heading = wrap(math.atan2(offset[1], offset[0]) - pose[2])
        remaining = np.linalg.norm(self.goal[:2] - pose[:2])
        max_yaw = cfg["rotate_to_heading_angular_vel"]
        if remaining < self.xy_tol - .005:
            return 0., np.clip(1.8 * wrap(self.goal[2] - pose[2]), -max_yaw, max_yaw)
        if abs(heading) > cfg["rotate_to_heading_min_angle"]:
            return 0., np.clip(2 * heading, -max_yaw, max_yaw)
        curve = 2 * math.sin(heading) / max(.03, np.linalg.norm(offset))
        desired = cfg["desired_linear_vel"]
        speed = np.clip(remaining / cfg["approach_velocity_scaling_dist"] * desired,
                        cfg["min_approach_linear_velocity"], desired)
        speed *= min(1., 1. / max(cfg["regulated_linear_scaling_min_radius"] * abs(curve), 1e-9))
        return speed, np.clip(speed * curve, -max_yaw, max_yaw)


class Predictive:
    def __init__(self, experiment, seed):
        self.cfg = cfg = experiment.mppi
        self.horizon = cfg["time_steps"]
        rng = np.random.default_rng(seed)
        self.noise = rng.normal(size=(cfg["batch_size"], self.horizon, 2)) * [cfg["vx_std"], cfg["wz_std"]]
        self.nominal = np.zeros((self.horizon, 2))

    def command(self, task, world, pose, progress):
        cfg = self.cfg
        yaw_max = cfg["wz_max"]
        remaining = np.linalg.norm(task.goal[:2] - pose[:2])
        if remaining < task.xy_tol:
            return 0., np.clip(2 * wrap(task.goal[2] - pose[2]), -yaw_max, yaw_max)
        idx = min(len(task.path) - 1, progress + round(cfg["forward_sampling_distance"] / CELL_M))
        carrot = task.path[idx] - pose[:2]
        heading = wrap(math.atan2(carrot[1], carrot[0]) - pose[2])
        if np.linalg.norm(carrot) > .2 and abs(heading) > cfg["angular_dist_threshold"]:
            return 0., np.clip(2 * heading, -yaw_max, yaw_max)

        controls = np.clip(self.nominal + self.noise, [cfg["vx_min"], -yaw_max], [cfg["vx_max"], yaw_max])
        v, yaw = controls[:, :, 0], controls[:, :, 1]
        angles = pose[2] + np.cumsum(yaw * task.dt, axis=1)
        head = np.roll(angles, 1, axis=1)
        head[:, 0] = pose[2]
        x = pose[0] + np.cumsum(np.cos(head) * v * task.dt, axis=1)
        y = pose[1] + np.cumsum(np.sin(head) * v * task.dt, axis=1)
        offsets = np.rint(np.arange(1, self.horizon + 1) * cfg["vx_max"] * task.dt / CELL_M).astype(int)
        ref = task.path[np.minimum(progress + offsets, len(task.path) - 1)]
        distance = np.hypot(x - ref[:, 0], y - ref[:, 1])
        clear = task.clearance(world, x, y)
        # These costs approximate path tracking, obstacle clearance, steering
        # feasibility and goal alignment. The Humble critics have other terms.
        costs = 8 * distance.mean(axis=1) + 8 * distance[:, -1]
        costs += 100 * (clear < 0).any(axis=1) + 4 * np.maximum(.20 - clear, 0).mean(axis=1)
        costs += cfg["SwerveSteerCritic"]["infeasible_weight"] * task.steer_cost(v, yaw).mean(axis=1)
        costs += .02 * np.abs(yaw).mean(axis=1) + 4 * np.maximum(-v, 0).mean(axis=1)
        if remaining < .45:
            costs += 2 * np.abs(wrap(angles[:, -1] - task.goal[2]))
        weights = np.exp(-(costs - costs.min()) / cfg["temperature"])
        self.nominal = np.einsum("n,nhd->hd", weights / weights.sum(), controls)
        first = self.nominal[0].copy()
        self.nominal[:-1] = self.nominal[1:].copy()
        return first


def run_trial(task, kind, route, seed):
    rng = np.random.default_rng(seed)
    world = World(task.spec)
    world.people[0].pos[:] = task.person
    predictive = Predictive(task, seed)
    pose, progress = task.start.copy(), 0
    speed = yaw = distance = 0.
    stopped = turns = contacts = 0
    touching = False
    drill_start = entry_speed = stop_time = None
    dt = task.dt
    for tick in range(round(90 / dt)):
        now = tick * dt
        window = task.path[progress:progress + 80]
        progress += int(np.argmin(np.linalg.norm(window - pose[:2], axis=1)))
        target = (task.pursue(pose, progress) if kind == "pursuit_surrogate"
                  else predictive.command(task, world, pose, progress))
        wanted = limit_twist(Twist2D(target[0], 0., target[1]), task.wheels)
        gv, gw = wanted.vx, wanted.wz
        look = np.arange(.1, 1.201, .1)
        px = pose[0] + np.cos(pose[2] + gw * look * .5) * gv * look
        py = pose[1] + np.sin(pose[2] + gw * look * .5) * gv * look
        current_clear = task.clearance(world, pose[0], pose[1])
        if np.min(task.clearance(world, px, py)) < min(.015, current_clear - .002):
            gv = gw = 0.
        if drill_start is None and now >= 5. and abs(speed) > .075:
            drill_start, entry_speed = now, speed
        if drill_start is not None and now < drill_start + 1:
            gv = gw = 0.
        speed += float(np.clip(gv - speed, -.6 * dt, .4 * dt))
        yaw += float(np.clip(gw - yaw, -2. * dt, 1.5 * dt))
        blended = limit_twist(Twist2D(speed, 0., yaw), task.wheels)
        if not reachable(blended, task.wheels):
            raise AssertionError("post-limiter twist outside calibrated steering interval")
        speed, yaw = blended.vx, blended.wz
        if drill_start is not None and stop_time is None and abs(speed) < .005:
            stop_time = now + dt - drill_start
        move = speed * (1 + rng.normal(0, task.noise["slip_sigma"]))
        spin = yaw * (1 + rng.normal(0, task.noise["slip_sigma"]))
        spin += rng.normal(0, task.noise["yaw_slip_sigma"]) * move
        world.step(dt, (pose, *task.half))
        candidate = pose + [move * dt * np.cos(pose[2]), move * dt * np.sin(pose[2]), spin * dt]
        hit = world.footprint_hits(candidate, *task.half)
        if hit:
            contacts += int(not touching)
            speed = yaw = move = spin = 0.
        else:
            pose = candidate
        touching = bool(hit)
        distance += abs(move) * dt
        stopped += abs(move) < .02 and abs(spin) < .1
        turns += abs(move) < .02 and abs(spin) >= .1
        error = np.linalg.norm(task.goal[:2] - pose[:2])
        yaw_error = abs(wrap(task.goal[2] - pose[2]))
        reached = bool(error < task.xy_tol and yaw_error < task.yaw_tol)
        if reached:
            break
    n = tick + 1
    return {"model": kind, "route": route, "seed": seed, "reached": reached,
            "duration_s": round(n * dt, 2), "stopped_pct": round(100 * stopped / n, 3),
            "turning_pct": round(100 * turns / n, 3), "mean_speed_mps": round(distance / (n * dt), 5),
            "contacts": contacts, "stop_time_s": None if stop_time is None else round(stop_time, 2),
            "speed_at_stop_mps": None if entry_speed is None else round(entry_speed, 3),
            "error_m": round(float(error), 3), "yaw_error_rad": round(float(yaw_error), 3)}


def equal_speed_stops(drive):
    from rover_drive.sim_bus import MODEL_DRIVE, SimServo
    dt = 1. / drive["rate_hz"]
    metres_per_count = math.tau * drive["wheel_radius"] / 4096
    results = []
    for entry in (.10, .15, .20):
        servo = SimServo(MODEL_DRIVE)
        servo.torque = True
        servo.velocity = entry / metres_per_count
        servo.goal_velocity = 0
        distance = 0.
        for n in range(1, round(2 / dt) + 1):
            servo.step(dt)
            speed = abs(servo.velocity) * metres_per_count
            distance += speed * dt
            if speed < .005:
                break
        results.append({"entry_mps": entry, "stop_s": round(n * dt, 3), "distance_m": round(distance, 5)})
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path, help="frozen seed-23 route input with world-frame coordinates")
    parser.add_argument("--seeds", nargs="+", type=int, default=[101, 103, 107, 109, 113])
    parser.add_argument("--routes", nargs="+", choices=["grid_path", "hybrid_path"], default=["grid_path", "hybrid_path"])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    raw = args.snapshot.read_bytes()
    snapshot = json.loads(raw)
    rows = []
    for route in args.routes:
        experiment = Experiment(snapshot, route)
        for seed in args.seeds:
            for kind in ("pursuit_surrogate", "mppi_surrogate"):
                rows.append(run_trial(experiment, kind, route, seed))
    summary = {}
    for kind in ("pursuit_surrogate", "mppi_surrogate"):
        cases = [row for row in rows if row["model"] == kind]
        summary[kind] = {"cases": len(cases), "reached": sum(c["reached"] for c in cases),
                         "contacts": sum(c["contacts"] for c in cases)}
        for metric in ("turning_pct", "stopped_pct", "mean_speed_mps", "stop_time_s", "speed_at_stop_mps", "error_m"):
            observed = [c[metric] for c in cases if c[metric] is not None]
            summary[kind][metric] = round(statistics.mean(observed), 4) if observed else None
    result = {"method": "closed-loop controller surrogate on fixed paths, perfect pose and obstacle geometry",
              "snapshot_sha256": hashlib.sha256(raw).hexdigest(), "metrics": summary,
              "equal_entry_speed_motor_stops": equal_speed_stops(experiment.drive), "runs": rows}
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
