"""Check primary and alternate approaches against a frozen exploration map.

Read a simulator MCAP with /map, /rover/mission_status, /sim/world and /sim/status.
Follow each known-free grid path with an ideal rotate/translate controller,
rejecting proposed motion when its D200 swept box intersects recorded walls or
people. The default replays the recorded pedestrian tracks. With --people
interactive, the actors start at the recorded phase and react to the rover
with the simulator's yield behaviour. The trial uses a frozen map and an
ideal controller. Pose alignment, routing costs and path smoothing are selectable.
"""
import argparse
import json
import math
from pathlib import Path
import sys

from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse.csgraph import dijkstra
import yaml

WS = Path(__file__).resolve().parents[1] / "ros2_ws/src"
sys.path[:0] = [str(WS / "rover_autonomy"), str(WS / "rover_sim")]
from rover_autonomy.alternate_viewpoint import alternatives
from rover_autonomy.explore_budget import ReturnRoutes
from rover_autonomy.frontier import connected_free, find_frontiers, interior_viewpoints
from rover_autonomy.frontier_gain import visible_unknown_from
from rover_sim.world import Person, World


def read_snapshot(bag, time_s):
    last = {}
    frames = []
    with bag.open("rb") as file:
        reader = make_reader(file, decoder_factories=[DecoderFactory()])
        start = reader.get_summary().statistics.message_start_time
        topics = ["/map", "/rover/mission_status", "/sim/status", "/sim/world"]
        for _, ch, rec, msg in reader.iter_decoded_messages(topics=topics):
            t = (rec.log_time-start)*1e-9
            if ch.topic == "/sim/status":
                value = json.loads(msg.data)
                frames.append((t, value["people"]))
            if t <= time_s:
                last[ch.topic] = msg if ch.topic == "/map" else json.loads(msg.data)
    return last, frames


def routing_graph(routes, cost):
    """Edge cost is 1 plus a linear penalty inside the specified wall distance."""
    if np.all(cost == 1.):
        return routes.graph
    weights = cost[routes.ids >= 0]
    graph = routes.graph.tocoo()
    graph.data = .5*(weights[graph.row]+weights[graph.col])
    return graph.tocsr()


def known_path(routes, graph, pose, goal):
    start, finish = routes._endpoint(pose[:2]), routes._endpoint(goal)
    if start is None or finish is None:
        return None
    distance, previous = dijkstra(graph, indices=start[0], return_predecessors=True)
    if not math.isfinite(distance[finish[0]]):
        return None
    cells = np.argwhere(routes.ids >= 0)
    idx = finish[0]
    points = [goal]
    while True:
        row, col = cells[idx]
        points.append((routes.origin[0]+(col+.5)*routes.resolution, routes.origin[1]+(row+.5)*routes.resolution))
        if idx == start[0]:
            break
        idx = previous[idx]
    return list(reversed(points))


def simplify(route, pose, points, max_offset, swept_clear, cost):
    """Replace safe zigzags with a chord of equal or lower integrated wall cost."""
    if max_offset <= 0:
        return points
    path = np.asarray([pose[:2], *points])
    indices = np.floor((path-route.origin)/route.resolution).astype(int)
    density = cost[indices[:,1],indices[:,0]]
    arc_cost = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1)*.5*(density[:-1]+density[1:]))]
    def span(low, high):
        if high <= low+1:
            return [high]
        start, finish = path[low], path[high]
        step = finish-start
        section = path[low+1:high]-start
        weights = np.clip(section @ step / max(1e-12, step @ step), 0., 1.)
        distances = np.linalg.norm(section-weights[:,None]*step, axis=1)
        farthest = int(np.argmax(distances))
        if distances[farthest] <= max_offset:
            n = math.ceil(math.dist(start,finish)/(.25*route.resolution))+1
            cells = np.floor((np.linspace(start,finish,n)-route.origin)/route.resolution).astype(int)
            x, y = cells.T
            # Test both sides of diagonal crossings.
            density = cost[y,x]
            length = math.dist(start,finish)
            chord_cost = 0. if length == 0 else np.mean(.5*(density[:-1]+density[1:])) * length
            if (swept_clear[y,x].all() and swept_clear[y[1:],x[:-1]].all()
                    and swept_clear[y[:-1],x[1:]].all() and chord_cost <= arc_cost[high]-arc_cost[low]+1e-9):
                return [high]
        mid = (low+high)//2 if distances[farthest] <= max_offset else low+1+farthest
        return span(low, mid)+span(mid, high)
    return [tuple(path[i]) for i in span(0, len(path)-1)]


def wrap(angle):
    return (angle+math.pi) % math.tau-math.pi


def archive_velocity(times, positions, now):
    last = int(np.searchsorted(times, now, side="right"))-1
    first = max(int(np.searchsorted(times, now-1.0)), 0)
    if first >= last:
        return np.zeros_like(positions[0])
    return (positions[last]-positions[first]) / (times[last]-times[first])


def restore_people(spec, positions, velocity):
    """Place each walking person back on its YAML path, choosing direction from observed history."""
    sx, sy, angle = spec["start"]
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    to_start = np.array([[c, -s], [s, c]])
    people, restored = [], []
    for entry, (x,y,r), vel in zip(spec.get("people", []), positions, velocity, strict=True):
        path = (np.asarray(entry["path"])-(sx, sy)) @ to_start
        xy = np.array([x,y])
        person = Person(path, **{k:v for k,v in entry.items() if k != "path"})
        person.pos = xy
        error_m = float(np.linalg.norm(path[0]-xy))
        person._i = 0
        if len(path) > 1:
            steps = np.diff(path, axis=0)
            lengths2 = np.maximum(np.sum(steps**2, axis=1), 1e-12)
            along = np.clip(np.sum((xy-path[:-1])*steps, axis=1)/lengths2, 0., 1.)
            error = np.linalg.norm(path[:-1]+along[:,None]*steps-xy, axis=1)
            i = int(np.argmin(error))
            error_m = float(error[i])
            person._dir = 1 if steps[i] @ vel >= 0 else -1
            person._i = i+1 if person._dir == 1 else i
        people.append(person)
        restored.append({"position": xy.tolist(), "direction_to": path[person._i].tolist(), "path_error_m": error_m,
                         "observed_speed_m_s": float(np.linalg.norm(vel)), "world_speed_m_s": person.speed,
                         "radius_m": r})
    return people, restored


def yield_for_crossing(current, proposed, dt, people, velocity, radius):
    """Stop before a predicted crossing when waiting farther back improves closest approach."""
    now = np.asarray(current[:2])
    drive = (np.asarray(proposed[:2])-now)/dt
    if np.linalg.norm(drive) < 1e-8:
        return False
    for person, vel in zip(people, velocity):
        gap = person.pos-now
        def closest(relative):
            t = np.clip(-(gap @ relative)/max(relative @ relative, 1e-12), 0., 2.)
            return np.linalg.norm(gap+t*relative)
        moving, waiting = closest(vel-drive), closest(vel)
        if moving < radius+person.radius+.12 and waiting > moving+.01:
            return True
    return False


def follow(world, half, pose, truth, points, final_yaw, frames, start_time, person_spec, anticipate):
    # Rigid map-to-truth alignment from the simultaneous pose pair.
    delta = truth[2]-pose[2]
    c, s = math.cos(delta), math.sin(delta)
    def true_pose(x, y, yaw):
        dx, dy = x-pose[0], y-pose[1]
        return truth[0]+c*dx-s*dy, truth[1]+s*dx+c*dy, yaw+delta
    x, y, yaw = pose
    times = np.array([f[0] for f in frames])
    people = np.asarray([f[1] for f in frames]).reshape(len(frames), -1, 3)
    if person_spec is None:
        world.people = [Person([(0., 0.)], radius=p[2], speed=0.) for p in people[0]]
    else:
        initial = np.array([[np.interp(start_time,times,people[:,i,j]) for j in range(3)]
                            for i in range(people.shape[1])])
        observed = archive_velocity(times, people[:,:,:2], start_time)
        world.people, _ = restore_people(person_spec, initial, observed)
    dt, t, waited, leg, nearest = .1, 0., 0., 0, math.inf
    contacts, vetoes, touching, vetoed = 0, 0, False, False
    yielding_s = 0.
    observed_people = []
    while start_time+t < times[-1]:
        while leg < len(points) and math.dist((x,y), points[leg]) < 1e-6:
            leg += 1
        if person_spec is None:
            for i, person in enumerate(world.people):
                person.pos[:] = [np.interp(start_time+t, times, people[:, i, j]) for j in range(2)]
        elif t > 0:
            world.step(dt, rover=(true_pose(x,y,yaw),*half))
        if anticipate and person_spec is not None:
            observed_people.append((t, np.array([p.pos.copy() for p in world.people])))
            while len(observed_people)>1 and observed_people[1][0] < t-1.:
                observed_people.pop(0)
        current = true_pose(x, y, yaw)
        contact = bool(world.footprint_hits(current, *half))
        nearest = min(nearest, world.clearance(current))
        contacts += int(contact and not touching)
        touching = contact
        xy = points[leg] if leg < len(points) else (x, y)
        dx, dy = xy[0]-x, xy[1]-y
        gap = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx) if gap > 0 else final_yaw
        error = wrap(target_yaw-yaw)
        if leg == len(points) and abs(error) < .01:
            return {"reached": True, "t_s": round(t, 1), "contacts": contacts, "veto_episodes": vetoes,
                    "anticipatory_wait_s": round(yielding_s,1),
                    "min_centre_clearance_m": round(nearest, 3)}
        nx, ny, nyaw = x, y, yaw
        if abs(error) > .01:
            nyaw += max(-.65*dt, min(.65*dt, error))
        else:
            step = min(gap, .18*dt)
            nx, ny = x+step*dx/gap, y+step*dy/gap
        if anticipate:
            if person_spec is None:
                # The policy sees the last sampled positions and prior samples.
                # Future archive frames are accessed only by the environment.
                velocities = archive_velocity(times, people[:,:,:2], start_time+t)
                last = np.searchsorted(times, start_time+t, side="right")-1
                observations = [Person([row[:2]], radius=row[2], speed=0.) for row in people[max(0,last)]]
            else:
                observations = world.people
                velocities = (observed_people[-1][1]-observed_people[0][1])/max(dt,t-observed_people[0][0])
            if yield_for_crossing(true_pose(x,y,yaw), true_pose(nx,ny,nyaw), dt, observations,
                                  velocities, math.hypot(*half)):
                nx, ny, nyaw = x, y, yaw
                yielding_s += dt
        hit = world.footprint_hits(true_pose(nx, ny, nyaw), *half)
        vetoes += int(bool(hit) and not vetoed)
        vetoed = bool(hit)
        if hit:
            waited += dt
            if waited >= 6.:
                return {"reached": False, "t_s": round(t,1), "blocked_by": hit,
                        "contacts": contacts, "veto_episodes": vetoes, "anticipatory_wait_s": round(yielding_s,1),
                        "last_map_xy": [round(x,3), round(y,3)], "residual_m": round(math.dist((x,y),points[-1]),3)}
        else:
            waited = 0.
            x, y, yaw = nx, ny, nyaw
            nearest = min(nearest, world.clearance(true_pose(x,y,yaw)))
        t += dt
    return {"reached": None, "t_s": round(t, 1), "contacts": contacts, "veto_episodes": vetoes,
            "anticipatory_wait_s": round(yielding_s,1),
            "residual_m": round(math.dist((x,y),points[-1]),3),
            "reason": "recorded person trajectories ended" if person_spec is None else "matched time window ended"}


def replay(bag, time_s, wall_weight, clearance, pose_model, simplify_m, person_model, anticipate):
    archive, frames = read_snapshot(bag, time_s)
    state, msg = archive["/rover/mission_status"], archive["/map"]
    pose, truth = state["pose"], archive["/sim/status"]["truth"]
    grid = np.asarray(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
    res, op = msg.info.resolution, msg.info.origin.position
    origin = op.x, op.y
    interior = interior_viewpoints(grid, res, .36)
    routes = ReturnRoutes(grid, res, origin, .3)
    wall_distance = distance_transform_edt(grid < 65)*res
    cost = 1. + wall_weight*np.maximum(0., 1.-wall_distance/clearance)
    graph = routing_graph(routes, cost)
    frontiers = find_frontiers(grid, res, origin, pose[:2], reachable=connected_free(grid, res, origin, pose[:2]),
                               viewpoints=interior)
    failures = [tuple(xy) for xy in state["blacklist"]]
    options = alternatives(grid, res, origin, frontiers, failures, {}, [], interior, routes, pose)
    world = World({"walls": archive["/sim/world"]["segments"]})
    person_spec, initial_people = None, None
    if person_model == "interactive":
        name = archive["/sim/status"]["world"]
        if Path(name).name != name:
            raise ValueError("world must match a packaged simulator world name")
        person_spec = yaml.safe_load((WS / "rover_sim/worlds" / (name+".yaml")).read_text())
        times = np.array([row[0] for row in frames])
        people = np.asarray([row[1] for row in frames]).reshape(len(frames), -1, 3)
        initial = np.array([[np.interp(time_s,times,people[:,i,j]) for j in range(3)]
                            for i in range(people.shape[1])])
        _, initial_people = restore_people(person_spec, initial, archive_velocity(times,people[:,:,:2],time_s))
    half = yaml.safe_load((WS / "rover_sim/config/d200_geometry.yaml").read_text())["footprint_half"]
    # Source and destination raster cells each have a half-diagonal uncertainty.
    # Approved chords keep even a turning swept D200 box inside measured space.
    interior_distance = distance_transform_edt(np.pad((grid >= 0) & (grid <= 25),1))[1:-1,1:-1]*res
    swept_clear = interior_distance >= math.hypot(*half)+math.sqrt(2.)*res
    rows = []
    for xy, option in options.items():
        f = min(frontiers, key=lambda f: math.dist(option.failed, (f.x, f.y)))
        primary = (f.x, f.y)
        for kind, target, yaw in (("primary", primary, math.atan2(f.y-pose[1], f.x-pose[0])),
                                  ("alternate", xy, option.yaw)):
            raw_path = known_path(routes, graph, pose, target)
            shared = visible_unknown_from(grid, res, origin, target) & visible_unknown_from(grid, res, origin, primary)
            if raw_path is None:
                rows.append({"kind": kind, "failed": option.failed, "target": target, "yaw": yaw,
                             "route_m": None, "shared_unknown_m2": len(shared)*res**2,
                             "outcome": {"reached": False, "t_s": 0., "contacts": 0, "reason": "no mapped route"}})
                continue
            path = simplify(routes, pose, raw_path, simplify_m, swept_clear, cost)
            rows.append({"kind": kind, "failed": option.failed, "target": target, "yaw": yaw,
                         "route_m": sum(math.dist(a,b) for a,b in zip([pose[:2], *path], path)),
                         "shared_unknown_m2": len(shared)*res**2,
                         "outcome": follow(world, half, pose, truth if pose_model == "recorded" else pose,
                                           path, yaw, frames, time_s, person_spec, anticipate)})
    return {"source": str(bag.name), "snapshot_s": time_s, "map_pose": pose, "truth_pose": truth,
            "wall_weight": wall_weight, "clearance_cost_range_m": clearance, "pose_model": pose_model,
            "simplify_max_offset_m": simplify_m,
            "people": person_model, "interactive_initial_state": initial_people,
            "causal_yield": anticipate, "yield_horizon_s": 2.0, "yield_buffer_m": .12,
            "grid_resolution_m": res, "full_speed_m_s": .18, "turn_speed_rad_s": .65,
            "box_half_m": half, "max_blocked_s": 6., "rows": rows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--at", type=float, required=True, help="seconds from first bag message")
    parser.add_argument("--wall-weight", type=float, default=0., help="extra edge cost next to a measured wall")
    parser.add_argument("--clearance-cost-range", type=float, default=.65, help="wall distance where extra cost reaches zero, metres")
    parser.add_argument("--pose-model", choices=["recorded", "perfect"], default="recorded")
    parser.add_argument("--simplify-m", type=float, default=0., help="max offset to simplify grid zigzags, metres")
    parser.add_argument("--people", choices=["archive", "interactive"], default="archive")
    parser.add_argument("--anticipate", action="store_true", help="yield to a predicted crossing using past positions")
    args = parser.parse_args()
    if args.wall_weight < 0 or args.clearance_cost_range <= 0 or args.simplify_m < 0:
        parser.error("wall weight and simplification offset must be nonnegative; cost range must be positive")
    print(json.dumps(replay(args.bag, args.at, args.wall_weight, args.clearance_cost_range, args.pose_model,
                            args.simplify_m, args.people, args.anticipate),
                     indent=2, allow_nan=False))
