"""Closed-loop surrogate starting at the mixed course's recorded controller timeout.

Both policies get the same short reverse, sensor ray casts, known world map,
moving person, grid replanner, pursuit controller, actuator limits and seed.
Only the time at which the first backup can be requested changes.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

from controller_trials import CELL_M, Experiment, Twist2D, limit_twist, wrap
from planner_geometry import ROOT, SIM, World, load_yaml, make_reader, DecoderFactory, search, yaw
from replay_backup import EARLY_BACKUP_M, EARLY_BACKUP_MPS, measured_reverse, log_times, xy_cloud
from terrain_trials import camera
from rover_autonomy.depth_filter import DepthConfig, NearFieldMemory, Persistence, process, view_clear
from rover_autonomy.terrain import TerrainConfig, TerrainRelease, assess, forward_limit, swept_limit


def initial_condition(bag, text):
    failures = log_times(text, "Failed to make progress")
    backup = next((t for t in log_times(text, "Running backup") if failures and t > failures[0]), None)
    if backup is None:
        raise ValueError("launch log must contain a progress failure followed by a baseline backup")
    failed = failures[0]
    states = []
    plan = goal = goal_yaw = guard = odom = mission_state = None
    with bag.open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        for _, channel, raw, msg in reader.iter_decoded_messages(
                topics=["/sim/status", "/plan", "/rover/mission_status", "/depth/guard", "/rover/terrain"]):
            if raw.log_time * 1e-9 > failed:
                break
            if channel.topic == "/sim/status":
                states.append(json.loads(msg.data))
            elif channel.topic == "/plan" and msg.poses:
                plan = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]
                goal_yaw = yaw(msg.poses[-1].pose.orientation)
            elif channel.topic == "/depth/guard":
                guard = msg
            elif channel.topic == "/rover/terrain":
                odom = json.loads(msg.data).get("odom_pose")
            elif channel.topic == "/rover/mission_status":
                mission = json.loads(msg.data)
                mission_state = mission["state"]
                if mission_state == "GOTO":
                    goal = mission["goal"]
    if (len(states) < 2 or states[-1]["world"] != "terrain_crossing" or plan is None
            or mission_state != "GOTO" or goal is None or guard is None or odom is None):
        raise ValueError("expected mixed-course GOTO, truth, person, depth guard and published plan at timeout")
    w = World(load_yaml(SIM / "worlds/terrain_crossing.yaml"))
    sx, sy, _ = w.start
    p, q = states[-1], states[-2]
    return {"start": (p["truth"][0]+sx, p["truth"][1]+sy, p["truth"][2]),
            "goal": (goal[0]+sx, goal[1]+sy, goal_yaw), "path": (np.asarray(plan)+[sx, sy]).tolist(),
            "guard_xy": xy_cloud(guard), "odom": odom,
            "people": [[x+sx, y+sy, r] for x, y, r in p["people"]],
            "person_southbound": p["people"][0][1] < q["people"][0][1],
            "standard_delay_s": backup - failed}


class Sensors:
    def __init__(self, task):
        params = load_yaml(ROOT / "ros2_ws/src/rover_autonomy/config/depth.yaml")["depth_obstacles"]["ros__parameters"]
        self.depth = DepthConfig(**{k: v for k, v in params.items() if k in vars(DepthConfig())})
        self.depth.base_height = task.drive["wheel_radius"]
        self.depth.decimation = 1
        self.terrain = TerrainConfig(**{k: v for k, v in params.items() if k in vars(TerrainConfig())})
        self.mount = np.asarray(params["mount_xyz"])
        self.size = tuple(task.noise["depth_size"])
        self.spec, self.rotation, self.rays, self.norm = camera(*self.size, task.noise["depth_focal_px"], 0, 0)
        self.persist = Persistence(voxel=self.depth.voxel)
        self.memory = NearFieldMemory(self.depth)
        self.angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        self.noise = task.noise

    def observe(self, world, pose, odom, rng):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        xyz = self.mount @ rot.T + [*pose[:2], self.depth.base_height]
        ranges = world.cast3d(xyz, self.rays @ rot.T, self.noise["depth_range"][1])
        z = np.where(np.isfinite(ranges), ranges / self.norm, 0.0)
        sigma = self.noise["depth_subpixel"] / (self.noise["depth_focal_full_px"] * self.noise["depth_baseline"])
        z += rng.standard_normal(z.shape) * sigma * z**2
        z[(z < self.depth.min_range) | (rng.random(z.shape) < self.noise["depth_fill_dropout"])] = 0.0
        extra = {}
        marks, drops, _, _ = process(z.reshape(self.size[::-1]), self.spec, self.rotation,
                                     self.mount, self.depth, extra)
        points = extra["points_base"]
        decision, _, _ = assess(points, self.mount, self.depth.base_height, self.terrain)
        raw = np.vstack((marks, drops))
        clear = view_clear(points, self.mount, raw, self.depth)
        marked = self.memory.update(self.persist.update(marks, odom), clear, self.mount, odom)
        marked = np.vstack((marked, drops))
        # The SIL LiDAR has its x/y origin at the chassis centre in this profile.
        scan = world.cast(pose[:2], self.angles + pose[2], self.noise["lidar_range_max"])
        valid = np.isfinite(scan) & (rng.random(len(scan)) >= self.noise["lidar_dropout"])
        a = self.angles[valid]
        pts = np.column_stack([scan[valid] * np.cos(a), scan[valid] * np.sin(a)])
        surround = len(np.unique(np.floor(a % math.tau * 12 / math.tau))) == 12
        return decision, marked, np.vstack((pts, marked)), surround


def set_route(task, route):
    xy = np.asarray(route)
    arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    sample = np.arange(0, arc[-1], CELL_M)
    task.path = np.vstack((np.column_stack([np.interp(sample, arc, xy[:, i]) for i in (0, 1)]),
                           task.goal[:2]))


def run(snapshot, policy, seed, deadline, planner_marks):
    task = Experiment(snapshot, "path")
    if not snapshot["person_southbound"]:
        task.spec["people"][0]["path"].reverse()
    world = World(task.spec)
    world.people[0].pos[:] = task.person
    sensors = Sensors(task)
    odom_start = np.asarray(snapshot["odom"])
    dh = odom_start[2] - task.start[2]
    odom_rotation = np.array([[math.cos(dh), -math.sin(dh)], [math.sin(dh), math.cos(dh)]])
    sensors.memory.update(snapshot["guard_xy"], np.empty((0, 2)), sensors.mount, odom_start)
    nav = load_yaml(ROOT / "ros2_ws/src/rover_autonomy/config/nav2.yaml")
    progress_checker = nav["controller_server"]["ros__parameters"]["progress_checker"]
    polygon = nav["collision_monitor"]["ros__parameters"]["FootprintApproach"]["points"]
    swept = max(map(abs, polygon[::2])), max(map(abs, polygon[1::2]))
    resolution = .05
    static = distance_transform_edt(world.free_area_mask(resolution, (0, 0, *world.size))) * resolution
    y, x = np.indices(static.shape) * resolution + resolution/2
    geometry = load_yaml(ROOT / "ros2_ws/src/rover_autonomy/test/fixtures/hybrid_planner.yaml")
    profile = geometry["planner_server"]["ros__parameters"]["GridBased"]
    pose = task.start.copy()
    goal = task.goal
    release = TerrainRelease()
    dt = task.dt
    eligible = 0 if policy == "early" else snapshot["standard_delay_s"]
    speed = angular = reverse_m = distance = 0.
    start_at = finish_at = None
    contacts = replans = held = 0
    swept_stops = 0
    touching = False
    # A genuine progress timeout was recorded at the start of the replay.
    progress_pose = pose[:2].copy()
    last_progress = -progress_checker["movement_time_allowance"]
    initial = None
    n = int(deadline/dt)
    for tick in range(n):
        t = tick * dt
        # Per-tick independent streams keep simulated slip and sensor noise
        # pairable even when the two trajectories see different obstacles.
        rng = np.random.default_rng([seed, tick])
        odom_xy = odom_start[:2] + odom_rotation @ (pose[:2] - task.start[:2])
        decision, marked, measured, surround = sensors.observe(world, pose, (*odom_xy, pose[2]+dh), rng)
        blind = sensors.mount[0] + sensors.depth.min_range
        cap = forward_limit(decision.kind, decision.hazard_x, blind, task.half[0], sensors.terrain)
        if initial is None:
            initial = {"kind": decision.kind, "hazard_x": decision.hazard_x, "forward_cap": cap}
            if cap != 0:
                raise RuntimeError(f"initial held observation was not reproduced: {initial}")
        if np.linalg.norm(pose[:2] - progress_pose) >= progress_checker["required_movement_radius"]:
            progress_pose = pose[:2].copy()
            last_progress = t
        if start_at is None and t >= eligible and t - last_progress >= progress_checker["movement_time_allowance"]:
            start_at = t
        reversing = start_at is not None and finish_at is None and t-start_at < 8 and reverse_m < EARLY_BACKUP_M
        if start_at is not None and not reversing and finish_at is None:
            finish_at = t
        if reversing:
            gv = -EARLY_BACKUP_MPS if measured_reverse(measured, surround, True, *swept, .04) else 0.
            gw = 0.
        else:
            if tick and (tick % round(1/dt) == 0 or t == finish_at):
                clear = static.copy()
                for person in world.people:
                    clear = np.minimum(clear, np.hypot(x-person.pos[0], y-person.pos[1])-person.radius)
                if planner_marks and len(marked):
                    c, s = math.cos(pose[2]), math.sin(pose[2])
                    world_xy = marked @ np.array([[c, s], [-s, c]]) + pose[:2]
                    ix, iy = np.floor(world_xy.T / resolution).astype(int)
                    valid = (ix >= 0) & (ix < clear.shape[1]) & (iy >= 0) & (iy < clear.shape[0])
                    if np.any(valid):
                        free = np.ones(clear.shape, dtype=bool)
                        free[iy[valid], ix[valid]] = False
                        clear = np.minimum(clear, distance_transform_edt(free)*resolution)
                route = search(pose, goal, clear, resolution, math.hypot(*task.half),
                               profile["minimum_turning_radius"], profile["angle_quantization_bins"], grid=True)
                if len(route) > 1:
                    set_route(task, route)
                    replans += 1
            nearest = int(np.argmin(np.linalg.norm(task.path-pose[:2], axis=1)))
            gv, gw = task.pursue(pose, nearest)
        cmd = limit_twist(Twist2D(gv, 0., gw), task.wheels)
        # Smoother precedes the depth selector. A measured hazard can stop the
        # output immediately, and the release cap controls its later increase.
        speed += float(np.clip(cmd.vx-speed, -.6*dt, .4*dt))
        angular += float(np.clip(cmd.wz-angular, -2*dt, 1.5*dt))
        blend = limit_twist(Twist2D(speed, 0., angular), task.wheels)
        speed, angular = blend.vx, blend.wz
        scale = swept_limit(marked, speed, 0., angular, *swept, sensors.terrain, 0.)
        swept_stops += scale < .01 and (abs(speed) > .01 or abs(angular) > .03)
        if speed > 0:
            scale = min(scale, cap/speed)
            held += cap == 0.
        if abs(speed) > 1e-6:
            scale = min(scale, release.update(abs(speed), abs(speed)*scale, t)/abs(speed))
        else:
            release.update(0, 0, t)
        v = scale * speed * (1 + rng.normal(0, task.noise["slip_sigma"]))
        w = scale * angular * (1 + rng.normal(0, task.noise["slip_sigma"]))
        world.step(dt, (pose, *task.half))
        next_pose = pose + [v*dt*math.cos(pose[2]), v*dt*math.sin(pose[2]), w*dt]
        hit = world.footprint_hits(next_pose, *task.half)
        if hit:
            contacts += not touching
        else:
            pose = next_pose
            distance += abs(v)*dt
            if reversing:
                reverse_m += max(0., -v)*dt
        touching = bool(hit)
        error = np.linalg.norm(goal[:2]-pose[:2])
        arrived = error < task.xy_tol and abs(wrap(pose[2]-goal[2])) < task.yaw_tol
        if arrived:
            break
    return {"seed": seed, "policy": policy, "arrived": bool(arrived), "contacts": contacts,
            "duration_s": round((tick+1)*dt, 2), "backup_start_s": start_at,
            "backup_end_s": round(finish_at, 3) if finish_at is not None else None,
            "backed_m": round(reverse_m, 3), "distance_m": round(distance, 3), "goal_error_m": round(error, 3),
            "goal_yaw_error_rad": round(abs(wrap(pose[2]-goal[2])), 3), "plans_found": replans,
            "held_forward_s": round(held*dt, 2), "held_swept_s": round(swept_stops*dt, 2),
            "initial_observation": initial}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", type=Path)
    p.add_argument("launch_log", type=Path)
    p.add_argument("--seeds", nargs="+", type=int, default=[23, 53, 71])
    p.add_argument("--deadline", type=float, default=115)
    p.add_argument("--planner-marks", action="store_true", help="also project live retained depth marks into search grid")
    p.add_argument("--out", required=True, type=Path)
    args = p.parse_args()
    if not math.isfinite(args.deadline) or args.deadline < 1 or min(args.seeds) < 0:
        p.error("--deadline must be at least one finite second and seeds must be non-negative")
    initial = initial_condition(args.bag, args.launch_log.read_text(encoding="utf-8"))
    study = {"method": "moving-body recovery timing ablation with per-pose raycast D455, perfect pose and map",
             "planner_reads_depth_marks": args.planner_marks, "standard_delay_s": initial["standard_delay_s"], "runs": []}
    for seed in args.seeds:
        for policy in ("standard", "early"):
            result = run(initial, policy, seed, args.deadline, args.planner_marks)
            study["runs"].append(result)
            print(json.dumps(result), flush=True)
            args.out.write_text(json.dumps(study, indent=2), encoding="utf-8")
