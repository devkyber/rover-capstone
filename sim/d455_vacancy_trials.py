"""Walking person crossing a moving camera, then a D455 blackout, in the CPU ray caster."""
import argparse
import json
import math
import time

from d455_trials import SRC, optical_to_body
import numpy as np
import yaml

from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.depth_pipeline import DepthPipeline
from rover_sim.world import World


def run(seed, delayed_walk=False, reveal=None, corroborate=False):
    rng = np.random.default_rng(seed)
    depth = yaml.safe_load((SRC/"rover_autonomy/config/depth.yaml").read_text(encoding="utf8"))["depth_obstacles"]["ros__parameters"]
    cfg = DepthConfig(**{k: v for k, v in depth.items() if k in DepthConfig.__dataclass_fields__})
    cfg.decimation, cfg.base_height = 1, .10
    origin = np.array(depth["mount_xyz"])
    opt = optical_to_body(rng.uniform(-2.,2.))
    pipeline = DepthPipeline(cfg, obstacle_frames=depth["obstacle_confirm_frames"])
    store = pipeline.memory
    h,w, focal = 120,160,97.5
    intr = (focal,focal,(w-1)/2,(h-1)/2)
    v,u = np.mgrid[:h,:w]
    rays = np.stack(((u-intr[2])/focal, (v-intr[3])/focal, np.ones_like(u)), -1).reshape(-1,3)
    norm = np.linalg.norm(rays, axis=1)
    sy = -.66 + rng.uniform(-.04,.04)
    px = 1.18 + rng.uniform(-.08,.08)
    # In the second scenario a stationary person sets out after 1.5 s
    # and passes in front of a previously observed, stationary 9 cm box.
    box = np.array([1.45, -.03 if delayed_walk else -.68])
    box_width, box_height = .14, .09
    if reveal:
        delayed_walk = True
        sy = rng.uniform(-.18,.18)
        box_width, box_height = .10, .05 if reveal == "low" else .25
        # The initial angular extent of the person occludes the fixture
        # completely. It first emerges immediately beside the verified mover.
        bx = px + .22
        box = np.array([bx, sy*(bx-origin[0])/(px-origin[0])])
    world = World({"walls": [[2.65,-3.,2.65,3.]],
                   "low": [[*box,box_width,box_width,0.,box_height]],
                   "people": [{"radius":.115,"path":[[px,sy],[px,1.5]],"speed":rng.uniform(.35,.55)}]})
    last_person_seen, removed = {}, {}
    retired_at = {}
    last_occupied = {}
    static_visible = set()
    pre_crossing, missing_during_crossing = set(), set()
    timed_at_blackout = set()
    spent = []
    last_visible = 2.3 if reveal else 4.0 if delayed_walk else 2.4
    shift_start = last_visible
    if corroborate:
        last_visible += 1.8
    for tick in range(round(10*last_visible)+46):
        t = tick/10.
        yaw = .07*np.sin(.7*t)
        c,s = np.cos(yaw),np.sin(yaw)
        body = np.array([[c,-s,0],[s,c,0],[0,0,1]])
        base = np.array([.045*min(3.,t), .025*np.sin(t), cfg.base_height])
        if corroborate:
            # Expose the stationary obstacle from a second position beyond
            # the production 25 cm baseline before the sustained dropout.
            base[1] += .32*np.clip((t-shift_start)/1.35,0.,1.)
        eye = body@origin + base
        dirs = (rays/norm[:,None]) @ (body@opt).T
        ranges = world.cast3d(eye, dirs, cfg.max_range)
        raw = (ranges/norm).reshape(h,w)
        raw = np.where((raw >= cfg.min_range)&(raw <= cfg.max_range), raw, 0.).astype(np.float32)
        if t > last_visible:
            raw.fill(0.)
        before = set(store.cells)
        start = time.perf_counter()
        result = pipeline.update(t, raw, 1., intr, opt, origin, body, base)
        spent.append((time.perf_counter()-start)*1000.)
        for k in before-store.cells.keys():
            if k in last_person_seen:
                removed[k] = t-last_person_seen[k]
                retired_at[k] = t
        # Score native visible surfaces, not a permissive neighborhood around
        # an actor: that would mislabel parts of furniture as a walking person.
        xyz = result.extra["confirmed_obstacle_points_base"] @ body.T + base
        radius = np.linalg.norm(xyz[:,:2]-world.people[0].pos, axis=1)
        on_person = np.abs(radius-world.people[0].radius) < 1.e-4
        on_box = np.all(np.abs(xyz[:,:2]-box) <= .5*box_width+.0001, axis=1) & (xyz[:,2] <= box_height+.0001)
        def fresh_keys(mask):
            keys = np.unique(np.floor(xyz[mask,:2]/cfg.voxel).astype(np.int32),axis=0)
            return {k for k in map(tuple, keys) if k in store.cells and store.cells[k].seen == t}
        for k in fresh_keys(on_person):
            last_person_seen[k] = t
            removed.pop(k,None)
            retired_at.pop(k,None)
        static_visible.update(fresh_keys(on_box))
        if delayed_walk and tick == 14:
            pre_crossing = static_visible & store.cells.keys()
        if t <= last_visible:
            missing_during_crossing.update(pre_crossing-store.cells.keys())
        if abs(t-last_visible)<.001:
            timed_at_blackout = set(store.expiring) & last_person_seen.keys()
            static_at_blackout = set(store.cells) & static_visible
            static_multiview = static_at_blackout - store.single_view.keys()
            static_motion_timed = static_at_blackout & store.expiring.keys()
        # Ground truth: disk versus cell square. A stationary person's cell
        # may be unseen for a second while that person is still standing in it.
        # Last camera measurement and physical departure are separate clocks.
        for cell in last_person_seen:
            center = (np.array(cell)+.5)*cfg.voxel
            d = np.maximum(np.abs(center-world.people[0].pos)-.5*cfg.voxel, 0)
            if np.linalg.norm(d) <= world.people[0].radius:
                last_occupied[cell] = t
        if not delayed_walk or t >= 1.5:
            world.step(.1)
    ghost = last_person_seen.keys() & store.cells.keys()
    def overlaps_static(k):
        c = (np.array(k)+.5)*cfg.voxel
        box_hit = np.all(np.abs(c-box) <= .5*(box_width+cfg.voxel))
        wall_hit = abs(c[0]-2.65) <= cfg.voxel/2 and abs(c[1]) <= 3.+cfg.voxel/2
        return bool(box_hit or wall_hit)
    shared = sum(overlaps_static(k) for k in ghost)
    max_lag = max(removed.values(), default=None)
    # Model scheduler phases independently; this is not wall-clock Nav2.
    # The layer core and ROS transport are exercised by separate package tests.
    settings = yaml.safe_load((SRC/"rover_autonomy/config/nav2.yaml").read_text(encoding="utf8"))
    def next_tick(t, period, phase):
        return phase + period*math.ceil((t-phase)/period-1.e-10)
    phases = [rng.random() for _ in range(3)]
    display_lag = {}
    master_lag = {}
    departures = {k: last_occupied[k]+.1 for k in removed if k in last_occupied}
    departure_lags = [retired_at[k]-when for k,when in departures.items()]
    for scope in ("local_costmap","global_costmap"):
        conf = settings[scope][scope]["ros__parameters"]
        # A withdrawal publishes in the depth callback or the 20 Hz expiry
        # timer. Use the slower bound of one timer tick for serialization.
        periods = (.05, 1/conf["update_frequency"], 1/conf["publish_frequency"])
        ages = []
        planner = []
        for cell, departure in departures.items():
            delivered = retired_at[cell]
            for stage, (phase, period) in enumerate(zip(phases, periods)):
                delivered = next_tick(delivered, period, phase*period)
                if stage == 1:
                    planner.append(delivered-departure)
            ages.append(delivered-departure)
        display_lag[scope] = round(max(ages),3) if ages else None
        master_lag[scope] = round(max(planner),3) if planner else None
    return {"seed":seed, "person_cells_observed":len(last_person_seen), "remaining_unknown_motion":len(ghost)-shared,
            "remaining_coincident_static":shared,
            "retired":len(removed), "max_retired_age_s":round(max_lag,3) if max_lag else None,
            "max_retired_after_departure_s":round(max(departure_lags),3) if departure_lags else None,
            "moving_cells_at_blackout":len(timed_at_blackout), "moving_cells_left":len(timed_at_blackout&store.cells.keys()),
            "static_at_blackout":len(static_at_blackout), "static_remain":len(static_at_blackout&store.cells.keys()),
            "static_multiview":len(static_multiview), "static_multiview_remain":len(static_multiview&store.cells.keys()),
            "static_motion_timed":len(static_motion_timed),
            "static_before_crossing":len(pre_crossing), "static_lost_during_crossing":len(missing_during_crossing),
            "pipeline_ms_p95":round(float(np.percentile(spent,95)),3),
            "modeled_max_master_removal_s":master_lag,
            "modeled_max_published_removal_s":display_lag}


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--seeds", type=int, default=8)
    cli.add_argument("--first-seed", type=int, default=0)
    cli.add_argument("--delayed-walk", action="store_true", help="Park a person, then walk past a stationary low box.")
    cli.add_argument("--reveal", choices=("low", "tall"), help="Hide the fixture until the person starts walking.")
    cli.add_argument("--corroborate", action="store_true", help="Move the camera sideways for a second baseline before blackout.")
    args = cli.parse_args()
    if args.first_seed < 0 or args.seeds < 1:
        cli.error("first seed must be nonnegative and seeds must be positive")
    print(json.dumps([run(i,args.delayed_walk,args.reveal,args.corroborate)
                      for i in range(args.first_seed,args.first_seed+args.seeds)], indent=2))
