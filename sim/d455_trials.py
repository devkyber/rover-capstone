"""Offline raw-stereo stress test of the production depth processor, without ROS.

    python sim/d455_trials.py --seeds 64

The static suite takes three captures per pose. --approaches moves the D455
past a graded surface or toward labeled objects and wheel-track openings.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np
import yaml

SRC = Path(__file__).resolve().parents[1] / "ros2_ws" / "src"
sys.path[:0] = [str(SRC / "rover_autonomy"), str(SRC / "rover_sim")]
from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.depth_pipeline import DepthPipeline
from rover_autonomy.floor_support import motion_policy
from rover_autonomy.terrain import TerrainConfig, swept_limit
from rover_sim.depth_noise import StereoNoise
from rover_sim.world import World


def optical_to_body(pitch_deg):
    # Upright chassis and physically inverted D455. Optical right is body left.
    optical = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
    c, s = np.cos(np.deg2rad(pitch_deg)), np.sin(np.deg2rad(pitch_deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ optical


def run(seeds, first_seed=0):
    sim = yaml.safe_load((SRC / "rover_sim/config/sim.yaml").read_text(encoding="utf8"))
    sim = sim["sim_world"]["ros__parameters"]
    depth = yaml.safe_load((SRC / "rover_autonomy/config/depth.yaml").read_text(encoding="utf8"))
    depth = depth["depth_obstacles"]["ros__parameters"]
    cfg = DepthConfig(**{k: v for k, v in depth.items() if k in DepthConfig.__dataclass_fields__})
    geometry = yaml.safe_load((SRC / "rover_sim/config/d200_geometry.yaml").read_text(encoding="utf8"))
    half_length, half_width = geometry["footprint_half"]
    cfg.decimation, cfg.base_height = 1, geometry["wheel_radius"]
    cfg.corridor_half_width = half_width
    origin = np.array(depth["mount_xyz"])
    camera_z = cfg.base_height + origin[2]
    w, h, focal = 160, 120, 97.5
    intr = focal, focal, (w-1)/2, (h-1)/2
    v, u = np.mgrid[:h, :w]
    rays = np.stack([(u-intr[2])/focal, (v-intr[3])/focal, np.ones_like(u)], -1).reshape(-1, 3)
    norm = np.linalg.norm(rays, axis=1)
    unit = rays / norm[:, None]
    coeff = sim["depth_subpixel"] / (sim["depth_focal_full_px"] * sim["depth_baseline"])
    dry = StereoNoise(sim["depth_fill_dropout"], coeff, 0, 0, 15, .10)
    gloss = StereoNoise(sim["depth_fill_dropout"], coeff, sim["depth_grazing_dropout"],
                        sim["depth_grazing_mirror"], sim["depth_grazing_deg"], sim["depth_mirror_depth"])
    cases = ("matte", "gloss", "unreturned_floor", "mirror_floor", "mirror_patch",
             "left_track_opening", "left_visible_drop", "right_visible_drop",
             "board_1cm", "board_4cm", "leg_3cm")
    totals = {}
    for i in range(first_seed, first_seed + seeds):
        rng = np.random.default_rng(i)
        pitch = (0., 8.)[i % 2]       # actual and proposed mount on alternating trials
        actual = optical_to_body(pitch + rng.uniform(-2., 2.))
        nominal = optical_to_body(pitch)
        dirs = unit @ actual.T
        ox = rng.uniform(.66, .95)     # camera origin is x=0 in world coordinates
        oy = rng.uniform(-.13, .13)
        for case in cases:
            spec = {"walls": [[3., -3., 3., 3.]]}
            if case.startswith("board"):
                spec["low"] = [[ox, oy, .14, .19, 0., .01 if case=="board_1cm" else .04]]
            elif case == "leg_3cm":
                spec["posts"] = [[ox, oy, .015]]
            elif case == "left_track_opening":
                spec["drops"] = [[.64, .19, .43, .18, 0., .32]]
            elif case in ("left_visible_drop", "right_visible_drop"):
                # Near floor is visible before the .64 m lip. The opening
                # extends to 2.20 m so the lower surface can also be seen.
                lateral = .19 if case == "left_visible_drop" else -.19
                spec["drops"] = [[1.42, lateral, 1.56, .22, 0., .12]]
            world = World(spec)
            ranges = world.cast3d((0., 0., camera_z), dirs, sim["depth_range"][1])
            if case in ("unreturned_floor", "mirror_floor", "mirror_patch"):
                finite = np.isfinite(ranges)
                floor = finite.copy()
                floor[finite] = abs(camera_z + dirs[finite, 2]*ranges[finite]) < 1e-5
                if case == "mirror_patch":
                    # Real floor surrounds a reflective strip on one wheel
                    # track. Selected rays return a virtual image below it.
                    xy = ranges[floor, None] * dirs[floor, :2]
                    floor[floor] = ((xy[:, 0] >= .64) & (xy[:, 0] <= 1.4)
                                    & (np.abs(xy[:, 1] - .19) <= .11))
                if case in ("mirror_floor", "mirror_patch"):
                    ranges[floor] += .10 / -dirs[floor, 2]
                else:
                    ranges[floor] = np.inf
            noise = gloss if case == "gloss" or case.startswith("board") else dry
            pipeline = DepthPipeline(cfg)
            counts = totals.setdefault(case, dict(poses=0, obstacle_roi=0, forward_supported=0,
                                                  clearing_frames=0, drop_mark_frames=0,
                                                  stopped=0, capped=0, full_speed=0, frames=0))
            detected = False
            for capture in range(3):
                z = noise.sample(camera_z, dirs, ranges, norm, *sim["depth_range"], rng)
                result = pipeline.update(capture/10, z.reshape(h, w), 1., intr, nominal, origin,
                                         np.eye(3), np.array([-origin[0], 0., cfg.base_height]))
                kept, drops = result.obstacles, result.drops
                scale, _ = motion_policy(result.patch, .20, 0., 0., half_length, half_width)
                counts["stopped" if scale == 0 else "capped" if scale < 1 else "full_speed"] += 1
                counts["drop_mark_frames"] += int(bool(len(drops)))
                near = abs(kept[:, 0] - (ox + origin[0])) <= .11
                detected |= bool(np.any(near & (abs(kept[:, 1]-oy) <= .12)))
                counts["forward_supported"] += int(result.stats["forward_floor_observed"])
                counts["clearing_frames"] += int(bool(len(result.extra["clear"])))
                counts["frames"] += 1
            counts["poses"] += 1
            counts["obstacle_roi"] += int(detected)
    return totals


APPROACHES = ("flat_gloss", "unreturned_floor", "mirror_full", "mirror_strip",
              "ramp_up_8", "ramp_down_8", "board_10", "board_20", "board_25", "board_30",
              "board_40", "board_50", "board_60",
              "small_boards_40", "moved_board_40", "shoe_25", "shoe_40", "shoe_65", "post_30",
              "drop_left", "drop_right", "narrow_unresolved_drop")


def shoe_range(eye, directions, center, yaw, height):
    """First return on a rounded, rigid proxy for a loaded 26 x 10 cm shoe."""
    c, s = np.cos(yaw), np.sin(yaw)
    axes = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    radii = np.array([.13, .05, height])
    o = (eye - np.array([*center, 0.])) @ axes / radii
    d = directions @ axes / radii
    a = np.sum(d*d, axis=1)
    b = d @ o
    disc = b*b-a*(o@o-1)
    t = (-b-np.sqrt(np.maximum(0, disc))) / a
    return np.where((disc >= 0) & (t > 0) & (eye[2]+t*directions[:,2] >= 0.), t, np.inf)


def grade_range(eye, dirs, toe, gradient, wall):
    """Exact nearest of a horizontal approach, inclined half-plane, and far wall."""
    with np.errstate(divide="ignore", invalid="ignore"):
        level = -eye[2]/dirs[:,2]
        incline = (gradient*(eye[0]-toe)-eye[2]) / (dirs[:,2]-gradient*dirs[:,0])
        wall_t = (wall-eye[0])/dirs[:,0]
        level = np.where((level > 0) & (eye[0]+level*dirs[:,0] <= toe), level, np.inf)
        incline = np.where((incline > 0) & (eye[0]+incline*dirs[:,0] >= toe), incline, np.inf)
        wall_t = np.where((wall_t > 0) & (eye[2]+wall_t*dirs[:,2] >= gradient*(wall-toe)), wall_t, np.inf)
    return np.minimum(np.minimum(level, incline), wall_t)


def z_rotation(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])


def near_target(xy, center, size, yaw, voxel):
    """Cell square overlapping the labeled physical target's oriented rectangle."""
    axes = z_rotation(yaw)[:2, :2]
    local = (xy-center) @ axes
    # Project the cell's square, rather than accepting any detection in the lane.
    half = np.array(size)/2 + voxel/2 * np.sum(np.abs(axes), axis=0)
    return bool(np.any(np.all(np.abs(local) <= half, axis=1)))


def advance_speed(speed, target, dt, acceleration):
    """Travel and final speed for a rate-limited straight-line velocity response."""
    duration = min(dt,abs(target-speed)/acceleration)
    end = speed + np.sign(target-speed)*acceleration*duration
    return (speed+end)*duration/2 + end*(dt-duration), end


def advance_commands(now, end, speed, target, pending, decel):
    """Integrate delayed motor setpoints up to the next exposure or selector tick."""
    distance = 0.
    while pending and pending[0][0] <= end:
        switch, new_target = pending.pop(0)
        step, speed = advance_speed(speed, target, switch-now, decel)
        distance += step
        now, target = switch, new_target
    step, speed = advance_speed(speed, target, end-now, decel)
    return distance + step, speed, target


def approach(case, seed, sim, cfg, origin, dims, rays, norm, shape, intr,
             through_obstacle=False, brake_response=False, capture_times=None, selector_hz=None, dynamics=None):
    """Move the camera toward fixed geometry and evaluate witnessed, registered cells."""
    rng = np.random.default_rng(seed)
    start = rng.uniform(-.35, .35, 2)
    center = start + [rng.uniform(.98, 1.16), rng.uniform(-.12, .12)]
    yaw = rng.uniform(-.6, .6)
    toe = start[0]+rng.uniform(.53, .65)
    slope = np.tan(np.deg2rad(8)) * (-1 if case == "ramp_down_8" else 1) if case.startswith("ramp") else 0.
    wall = start[0]+3.
    spec = {"walls": [[wall, -5., wall, 5.]]}
    objects = []
    if case.startswith("board_"):
        height = int(case.split("_")[1])/1000.
        objects = [(center, (.14,.19))]
        spec["low"] = [[*center,.14,.19,np.rad2deg(yaw),height]]
    elif case in ("small_boards_40","moved_board_40"):
        # Both independently surveyed targets must be marked. A single large
        # tolerance around their midpoint would allow a one-board miss to pass.
        objects = [(center+[0.,dy], (.08,.095)) for dy in (-.14,.14)]
        exposed = objects[:1] if case == "moved_board_40" else objects
        spec["low"] = [[*p,*size,np.rad2deg(yaw),.040] for p,size in exposed]
    elif case.startswith("shoe"):
        objects = [(center, (.26,.10))]
    elif case == "post_30":
        objects = [(center,(.03,.03))]
        spec["posts"] = [[*center,.015]]
    elif case.startswith("drop_") or case == "narrow_unresolved_drop":
        lateral = -.19 if case == "drop_right" else .19
        lip = start + [rng.uniform(.86,.95), lateral]
        length = .36 if case == "narrow_unresolved_drop" else 1.56
        depth = .32 if case == "narrow_unresolved_drop" else .12
        spec["drops"] = [[lip[0]+length/2,lip[1],length,.22,0.,depth]]
    world = World(spec)
    pipeline = DepthPipeline(cfg)
    pitch = (0., 8.)[seed%2]
    actual = optical_to_body(pitch+rng.uniform(-.8,.8))
    nominal = optical_to_body(pitch)
    coeff = sim["depth_subpixel"]/(sim["depth_focal_full_px"]*sim["depth_baseline"])
    noisy = case in ("flat_gloss", "mirror_strip") or bool(objects)
    noise = StereoNoise(sim["depth_fill_dropout"], coeff,
                        sim["depth_grazing_dropout"] if noisy else 0.,
                        sim["depth_grazing_mirror"] if noisy else 0.,
                        sim["depth_grazing_deg"], sim["depth_mirror_depth"])
    n = 24 if objects and through_obstacle else 20 if "drops" in spec else 18 if slope else 12
    if brake_response:
        n = 84                       # 15 seconds at the native synthetic capture rate
    if capture_times is None:
        clock = np.arange(n + 1) * .18
    else:
        # Take a contiguous window in timestamp order. Different seeds start
        # at different phases of the recorded cadence, without wrapping gaps.
        n = min(n, len(capture_times) - 1)
        start_frame = (seed * 37) % (len(capture_times) - n)
        clock = capture_times[start_frame:start_frame+n+1] - capture_times[start_frame]
    found = np.zeros(len(objects), dtype=bool)
    first = None
    counts = Counter(poses=1)
    first_brake_clearance = None
    travel, actual_speed, active_target = 0., .25, .25
    pending, stopped_frames, final_clearance = [], 0, None
    dynamics = dynamics or TerrainConfig()
    for k in range(n):
        if case == "moved_board_40" and k == n//2:
            p,size = objects[1]
            spec["low"] = [[*p,*size,np.rad2deg(yaw),.040]]
            world = World(spec)
        if not brake_response:
            travel = k*.045                   # 0.25 m/s at 5.56 native captures/s
        xy = start + [travel, 0. if brake_response else .018*np.sin(travel*5)]
        angle = 0. if brake_response else .035*np.cos(travel*5)
        grade = np.arctan(slope) if xy[0] >= toe else 0.
        c, s = np.cos(grade), np.sin(grade)
        body = np.array([[c,0.,-s],[0.,1.,0.],[s,0.,c]]) @ z_rotation(angle)
        base = np.array([*xy, cfg.base_height + slope*max(0.,xy[0]-toe)])
        eye = body @ origin + base
        dirs = rays @ (body @ actual).T
        ranges = grade_range(eye,dirs,toe,slope,wall) if slope else world.cast3d(eye, dirs, cfg.max_range)
        if case.startswith("shoe"):
            ranges = np.minimum(ranges, shoe_range(eye,dirs,center,yaw,int(case.split("_")[1])/1000.))
        if case in ("unreturned_floor", "mirror_full", "mirror_strip"):
            hit = np.isfinite(ranges)
            hit[hit] = abs(eye[2]+dirs[hit,2]*ranges[hit]) < 1e-5
            if case == "mirror_strip":
                p = eye[:2]+dirs[hit,:2]*ranges[hit,None]
                hit[hit] = (abs(p[:,1]-start[1]-.19) <= .11) & (p[:,0] > start[0]+.86) & (p[:,0] < start[0]+1.7)
            if case == "unreturned_floor":
                ranges[hit] = np.inf
            else:
                ranges[hit] += .10/-dirs[hit,2]
        z = noise.sample(eye[2], dirs, ranges, norm, *sim["depth_range"], rng)
        result = pipeline.update(clock[k], z.reshape(shape), 1., intr, nominal, origin, body, base)
        # Recover each confirmed native pixel in the camera that generated it.
        # Score that ray's exact first physical surface, before range noise
        # or mount error. A tolerated XY overlap on nearby floor earns no hit.
        witnesses = result.extra["confirmed_obstacle_points_base"]
        if objects and len(witnesses):
            optical = (witnesses - origin) @ nominal
            u = np.rint(intr[0]*optical[:,0]/optical[:,2]+intr[2]).astype(int)
            v = np.rint(intr[1]*optical[:,1]/optical[:,2]+intr[3]).astype(int)
            idx = v*shape[1]+u
            idx = idx[np.isfinite(ranges[idx])]
            surfaces = eye + dirs[idx]*ranges[idx,None]
            fixed = surfaces[surfaces[:,2] > .001, :2]
            for j, (target, size) in enumerate(objects):
                found[j] |= near_target(fixed,target,np.array(size)+1.e-6,yaw,0.)
        if len(objects) and found.all() and first is None:
            first = clock[k]
        directed, reason = motion_policy(result.patch,.25,0.,0.,*dims, braking=dynamics)
        brake = swept_limit(result.guard,.25*directed,0.,0.,*dims,dynamics,0.)
        if "drops" in spec or objects:
            # Leading corner of the yawed actual footprint. A hold after this
            # point has crossed the surveyed edge cannot earn a pre-edge stop.
            front_x = xy[0] + abs(np.cos(angle))*dims[0] + abs(np.sin(angle))*dims[1]
            if "drops" in spec:
                clearance = lip[0]-front_x
            else:
                if case.startswith("shoe"):
                    extent = np.hypot(.13*np.cos(yaw),.05*np.sin(yaw))
                elif case == "post_30":
                    extent = .015
                else:
                    extent = sum(abs(z_rotation(yaw)[0,:2])*np.array(objects[0][1]))/2
                clearance = center[0]-extent-front_x
            if selector_hz is None and directed*brake == 0. and first_brake_clearance is None:
                first_brake_clearance = clearance
        counts["frames"] += 1
        counts["hold_frames"] += int(directed*brake == 0.)
        counts["patch_hold_frames"] += int(directed == 0.)
        counts["retained_guard_extra_hold_frames"] += int(directed > 0. and brake == 0.)
        counts["caution_frames"] += int(0 < directed*brake < 1)
        # Controls end at a real wall. Score their empty approach separately
        # so the expected wall stop cannot hide a false stop on ramp or glare.
        if brake_response and not objects and "drops" not in spec and wall - (xy[0] + dims[0]) > .50:
            counts["open_approach_frames"] += 1
            counts["open_approach_held"] += int(directed*brake == 0.)
            counts["open_approach_capped"] += int(0. < directed*brake < 1.)
        counts["drop_frames_any"] += bool(len(result.drops))
        counts["spatial_drop_proposal_frames"] += bool(len(result.extra["drop_candidates_base"]))
        if "drops" in spec and len(result.drops):
            # Lift each lip XY to the true upper surface (flat in the drop cases).
            fixed = (np.column_stack((result.drops, np.full(len(result.drops),-cfg.base_height))) @ body.T + base)[:,:2]
            counts["localized_drop_frames"] += near_target(fixed,lip,(.10,.22),0.,cfg.voxel)
        if brake_response:
            now, end = clock[k:k+2]
            if selector_hz is None:
                ticks = [now]
            else:
                # A selector tick coinciding with an exposure sees the new frame.
                first_tick, after_last = np.ceil(clock[k:k+2]*selector_hz - 1e-9).astype(int)
                ticks = np.arange(first_tick, after_last)/selector_hz
            step_distance = 0.
            for tick in ticks:
                tick = max(now, tick)
                step, actual_speed, active_target = advance_commands(
                    now, tick, actual_speed, active_target, pending, dynamics.terrain_brake_mps2)
                step_distance += step
                now = tick
                if selector_hz is not None:
                    age = tick - clock[k]
                    # Same straight-line, ideal odometry as the renderer. The patch
                    # belongs to the capture; the retained guard is fixed in odom.
                    if age < .35:  # this control uses escape_node's default sensor timeout
                        directed, _ = motion_policy(result.patch, .25, 0., 0., *dims,
                                                    observation_age=age, braking=dynamics)
                        local = result.guard - [step_distance, 0.]
                        brake = swept_limit(local, .25*directed, 0., 0., *dims, dynamics, age)
                    else:
                        directed, brake = 1., 1.
                    counts["selector_ticks"] += 1
                    counts["held_selector_ticks"] += int(directed*brake == 0.)
                    if directed*brake == 0. and first_brake_clearance is None and (objects or "drops" in spec):
                        first_brake_clearance = clearance - step_distance
                pending.append((now+dynamics.terrain_latency_s, .25*directed*brake))
            step, actual_speed, active_target = advance_commands(
                now, end, actual_speed, active_target, pending, dynamics.terrain_brake_mps2)
            step_distance += step
            travel += step_distance
            if "drops" in spec or objects:
                final_clearance = clearance-step_distance
                stopped_frames = stopped_frames+1 if actual_speed < 1e-5 else 0
                if final_clearance <= 0. or stopped_frames >= 6:
                    break
    counts.update(targets=len(objects), witnessed_targets=int(found.sum()),
                  all_targets_marked=int(bool(len(objects)) and found.all()),
                  poses_with_hold=int(counts["hold_frames" if selector_hz is None else "held_selector_ticks"] > 0),
                  poses_with_confirmed_drop=int(counts["drop_frames_any"] > 0),
                  poses_with_localized_drop=int(counts["localized_drop_frames"] > 0))
    if brake_response and final_clearance is not None:
        counts["modeled_stopped_clear"] = int(stopped_frames >= 6 and final_clearance > 0.)
        counts["modeled_time_limit"] = int(stopped_frames < 6 and final_clearance > 0.)
    if brake_response and slope:
        counts["poses_wholly_on_ramp"] = int(start[0] + travel - dims[0] > toe)
    return counts, first, first_brake_clearance, final_clearance


def run_approaches(seeds, first_seed, cases, through_obstacle=False, brake_response=False, capture_times=None,
                   selector_hz=None, command_period_s=None):
    from dataclasses import fields
    sim = yaml.safe_load((SRC/"rover_sim/config/sim.yaml").read_text(encoding="utf8"))["sim_world"]["ros__parameters"]
    params = yaml.safe_load((SRC/"rover_autonomy/config/depth.yaml").read_text(encoding="utf8"))["depth_obstacles"]["ros__parameters"]
    geom = yaml.safe_load((SRC/"rover_sim/config/d200_geometry.yaml").read_text(encoding="utf8"))
    cfg = DepthConfig(**{f.name:params[f.name] for f in fields(DepthConfig) if f.name in params})
    cfg.base_height, cfg.corridor_half_width, cfg.decimation = geom["wheel_radius"],geom["footprint_half"][1],1
    h,w,focal = 120,160,97.5
    intr = focal, focal, (w-1)/2, (h-1)/2
    v,u = np.mgrid[:h,:w]
    rays = np.stack(((u-intr[2])/focal,(v-intr[3])/focal,np.ones_like(v)),-1).reshape(-1,3)
    norm = np.linalg.norm(rays,axis=1)
    rays = rays/norm[:,None]
    summary = {}
    dynamics = TerrainConfig() if command_period_s is None else TerrainConfig(terrain_command_period_s=command_period_s)
    for case in cases:
        counts = Counter()
        missed, hold, latencies = [], [], []
        unresolved = []
        first_edge_brakes = []
        final_clearances = []
        for seed in range(first_seed, first_seed+seeds):
            obs, first, clearance, final_gap = approach(case, seed, sim, cfg, np.array(params["mount_xyz"]),
                                  geom["footprint_half"], rays, norm, (h,w), intr,through_obstacle,brake_response,
                                  capture_times, selector_hz, dynamics)
            counts.update(obs)
            if obs["targets"] and obs["witnessed_targets"] < obs["targets"]:
                missed.append(seed)
            if obs["poses_with_hold"]:
                hold.append(seed)
            if case.startswith("drop_") and not obs["poses_with_localized_drop"]:
                unresolved.append(dict(seed=seed, proposal_frames=obs["spatial_drop_proposal_frames"],
                                       confirmed_frames=obs["drop_frames_any"]))
            if first is not None:
                latencies.append(first)
            if clearance is not None:
                first_edge_brakes.append(clearance)
            if final_gap is not None:
                final_clearances.append(final_gap)
        summary[case] = dict(counts, missed_target_seeds=missed, held_seeds=hold, unresolved_drops=unresolved,
                             pre_edge_stops=sum(int(x > 0.) for x in first_edge_brakes),
                             minimum_lead_cm=round(100*min(first_edge_brakes),2) if first_edge_brakes else None,
                             modeled_contact_plane_crossings=sum(int(x<=0.) for x in final_clearances),
                             modeled_final_gap_cm=np.round(np.percentile(final_clearances,[0,50,100])*100,2).tolist()
                             if final_clearances else None,
                             max_detection_s=round(max(latencies),2) if latencies else None)
    return summary


def read_capture_clock(bag):
    """Native acquisition stamps only. Bag arrival includes a different clock and transport lag."""
    from mcap_ros2.reader import read_ros2_messages

    stamps = []
    for record in read_ros2_messages(str(bag), topics=["/camera/camera/depth/image_rect_raw"]):
        stamp = record.ros_msg.header.stamp
        stamps.append(stamp.sec * 1_000_000_000 + stamp.nanosec)
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0):
        raise ValueError(f"{bag}: need at least two increasing native depth header stamps")
    return (np.asarray(stamps, dtype=np.int64) - stamps[0]) * 1e-9


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--seeds", type=int, default=64)
    cli.add_argument("--first-seed", type=int, default=0,
                     help="Start a disjoint set of poses and noise draws.")
    cli.add_argument("--approaches", action="store_true", help="Moving-camera ground-truth trials on fixed terrain.")
    cli.add_argument("--cases", nargs="+", choices=APPROACHES, default=APPROACHES)
    cli.add_argument("--through-obstacle", action="store_true",
                     help="Continue a scripted obstacle approach beyond the first physical contact plane to test braking.")
    cli.add_argument("--brake-response", action="store_true",
                     help="Straight-line model with TerrainConfig delay and bounded deceleration. No wheel/contact physics.")
    cli.add_argument("--capture-clip", type=Path,
                     help="Use a native depth MCAP's acquisition intervals for feedback. Depth and scene remain synthetic.")
    cli.add_argument("--selector-hz", type=float,
                     help="Independent selector cadence using the latest capture, retained odometry guard and its age.")
    cli.add_argument("--command-budget", type=float,
                     help="Override the selector's held-command allowance (seconds). Physical actuation delay is unchanged.")
    cli.add_argument("--output", type=Path)
    args = cli.parse_args()
    if args.seeds < 1 or args.first_seed < 0:
        cli.error("--seeds must be positive and --first-seed nonnegative")
    if (args.capture_clip or args.selector_hz is not None or args.command_budget is not None) and not (
            args.approaches and args.brake_response):
        cli.error("feedback timing options require --approaches and --brake-response")
    if args.selector_hz is not None and not (np.isfinite(args.selector_hz) and args.selector_hz > 0):
        cli.error("--selector-hz must be finite and positive")
    clock = read_capture_clock(args.capture_clip) if args.capture_clip else None
    report = (run_approaches(args.seeds,args.first_seed,args.cases,args.through_obstacle,args.brake_response,clock,
                             args.selector_hz,args.command_budget)
              if args.approaches else run(args.seeds,args.first_seed))
    if clock is not None:
        budget = TerrainConfig().terrain_command_period_s if args.command_budget is None else args.command_budget
        report["capture_clock"] = dict(clip=args.capture_clip.name, depth_headers=len(clock),
                                        selector_hz=args.selector_hz, command_budget_s=budget,
                                        interval_p50_p95_max_s=np.percentile(np.diff(clock), [50,95,100]).round(3).tolist())
    rendered = json.dumps(report, indent=2)
    if args.output:
        args.output.write_text(rendered + "\n", encoding="utf8")
    print(rendered)
