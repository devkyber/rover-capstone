# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard", "Pillow"]
# ///
"""Pair every command in archived RGB-D clips to causal native depth and audit stop runs.

uv run tools/audit_d455_stops.py PATH/20261210-151147_boot OUTPUT --ref dfec08d
"""
from argparse import ArgumentParser
from bisect import bisect_left, bisect_right
from collections import Counter
import csv
import hashlib
from dataclasses import dataclass, fields
from datetime import datetime, timedelta, timezone
import importlib
from html import escape
import json
from pathlib import Path
import subprocess
import types
import sys

from mcap_ros2.reader import read_ros2_messages
import numpy as np
from PIL import Image, ImageDraw
import yaml

import replay_d455 as replay


def load_pipeline(ref):
    """Keep the reference executable while a different worktree version is evaluated."""
    if ref == "working":
        from rover_autonomy import depth_filter, floor_support
        data = (replay.ROOT / replay.PKG / "config/depth.yaml").read_text(encoding="utf8")
    else:
        ref = subprocess.check_output(["git", "rev-parse", "--verify", ref + "^{commit}"],
                                      cwd=replay.ROOT, text=True).strip()
        def source(path):
            return subprocess.check_output(["git", "show", f"{ref}:{replay.PKG.as_posix()}/{path}"],
                                           cwd=replay.ROOT).decode()
        package = f"stop_audit_{ref[:12]}"
        sys.modules[package] = types.ModuleType(package)
        sys.modules[package].__path__ = []
        for name in ("floor_support", "depth_filter"):
            mod = types.ModuleType(f"{package}.{name}")
            mod.__package__ = package
            sys.modules[mod.__name__] = mod
            exec(compile(source(f"rover_autonomy/{name}.py"), f"{ref}:{name}", "exec"), mod.__dict__)
        depth_filter = importlib.import_module(f"{package}.depth_filter")
        floor_support = importlib.import_module(f"{package}.floor_support")
        data = source("config/depth.yaml")
    return ref, depth_filter, floor_support, yaml.safe_load(data)["depth_obstacles"]["ros__parameters"]


def xy_keys(xy, voxel):
    k = np.floor(xy / voxel).astype(np.int32)
    return (k[:, 0].astype(np.int64) << 32) | k[:, 1].astype(np.uint32)


@dataclass
class Frame:
    stamp: int
    patch: tuple
    spots: np.ndarray
    lips: np.ndarray
    plane: np.ndarray
    texture: Image.Image
    guard_world: np.ndarray | None = None
    provenance: dict | None = None
    cloud_xyz: np.ndarray | None = None
    collision_provenance: dict | None = None
    twist_available: bool | None = None


def patch_frame(msg, cfg, module, memory, intr, pose, body):
    mm = np.ndarray((msg.height, msg.width), dtype=">u2" if msg.is_bigendian else "<u2",
                    buffer=msg.data, strides=(msg.step, 2))
    if msg.encoding != "16UC1":
        raise ValueError(f"unsupported archived native depth {msg.encoding}")
    extra = {}
    origin = pose[:3, 3]
    if module is replay.candidate:
        result = memory.update(replay.stamp(msg.header)/1e9, mm, .001, intr, pose[:3, :3], origin,
                               body[:3, :3], body[:3, 3])
        extra, marks, drops, patch = result.extra, result.obstacles, result.drops, result.patch
    else:
        raw, drops, _, _ = module.process(mm, intr, pose[:3, :3], origin, cfg, extra, depth_scale=.001)
        marks = memory.update(raw)
        patch = module.decision_patch(extra, marks, drops, origin, cfg)
    xyz = extra["obstacle_points_base"]
    xyz = xyz[np.isin(xy_keys(xyz[:, :2], cfg.voxel), xy_keys(marks, cfg.voxel))]
    plane = module.fit_floor(extra["points_base"], origin, cfg)
    if plane is None:
        plane = np.array([0., 0., -cfg.base_height])
    lip_z = (drops - origin[:2]) @ plane[:2] + plane[2]
    # A native-pixel image with missing stereo black, 0.4 m white and 3 m dark.
    small = mm[::-2, ::-2]
    shade = np.where(small > 0, np.clip(256 - small.astype(float)/12, 20, 245), 0).astype(np.uint8)
    guard, cloud = None, None
    provenance, collision_provenance = {}, {}
    if module is replay.candidate:
        axes = replay.planar_axes(body)
        guard = result.guard @ axes.T + body[:2,3]
        cloud = np.column_stack((result.collision,np.full(len(result.collision),cfg.mark_height))) @ body[:3,:3].T + body[:3,3]
        for ids, published, source in (("guard_odom_keys",result.guard,provenance),
                                       ("collision_odom_keys",result.collision,collision_provenance)):
            keys = result.extra[ids]
            if len(keys) != len(published):
                raise ValueError("published depth points and odom cell identities differ")
            for i,k in enumerate(keys):
                key = tuple(k)
                state = memory.memory.cells.get(key)
                if state is not None:
                    source[i] = [dict(odom_cell=list(map(int,key)),seen=state.seen,xyz_odom=state.witnesses.copy())]
    return Frame(replay.stamp(msg.header), patch, xyz, np.column_stack((drops, lip_z)),
                 plane, Image.fromarray(shade).convert("RGB"), guard, provenance, cloud,collision_provenance)


def read_clip(path, pipeline, pose, unstable, vehicle, odom, scans,chassis, twists=()):
    _, module, _, params = pipeline
    settings = {f.name: params[f.name] for f in fields(module.DepthConfig) if f.name in params}
    settings.update(base_height=vehicle["wheel_radius"], corridor_half_width=vehicle["footprint_half"][1])
    cfg = module.DepthConfig(**settings)
    memory = (replay.production_pipeline(cfg, params) if module is replay.candidate else
              module.Persistence(params["persist_frames"], params["persist_need"], cfg.voxel))
    infos = {}
    for rec in read_ros2_messages(str(path), topics=[replay.DINFO, replay.CINFO]):
        infos[rec.channel.topic] = rec.ros_msg
    arrival, frames, rgb_stamps, rgb = [], [], [], []
    historical = []
    last = 0
    previous_arrival = None
    for rec in read_ros2_messages(str(path), topics=[replay.DEPTH, replay.COLOR]):
        m = rec.ros_msg
        t = replay.stamp(m.header)
        if rec.channel.topic == replay.COLOR:
            a = np.ndarray((m.height, m.width, 3), dtype=np.uint8, buffer=m.data, strides=(m.step, 3, 1))
            if m.encoding == "bgr8":
                a = a[:, :, ::-1]
            elif m.encoding != "rgb8":
                raise ValueError(m.encoding)
            rgb.append(Image.fromarray(a[::-1, ::-1]))
            rgb_stamps.append(t)
            continue
        arrival.append(rec.log_time_ns)
        if module is replay.candidate:
            replay.apply_twists(memory.memory, twists, previous_arrival, rec.log_time_ns)
            replay.apply_scans(memory.memory, scans, previous_arrival, rec.log_time_ns)
        previous_arrival = rec.log_time_ns
        prev = bisect_right(unstable, t)-1
        historical.append(prev < 0 or t-unstable[prev] >= 1e9)
        if not historical[-1] and module is not replay.candidate:
            frames.append(None)
            continue
        body = replay.vehicle_pose(t, odom)
        face = replay.vehicle_pose(t,chassis)
        fresh = -50_000_000 <= rec.log_time_ns-t < 350_000_000
        if module is replay.candidate and (body is None or face is None or not fresh):
            frames.append(None)
            continue
        if module is not replay.candidate and t-last > 350_000_000:
            memory.history.clear()
        frame_pose = face @ pose if face is not None else pose
        frames.append(patch_frame(m, cfg, module, memory,replay.intrinsics(infos[replay.DINFO]), frame_pose,body))
        if module is replay.candidate:
            frames[-1].twist_available = memory.memory.yaw_difference is not None
        last = t
    return arrival, frames, np.array(rgb_stamps), rgb, infos, historical


def projected(points, tf, info, distort):
    xyz = points @ tf[:3, :3].T + tf[:3, 3]
    x, y = xyz[:, 0] / xyz[:, 2], xyz[:, 1] / xyz[:, 2]
    if distort:
        k1, k2, p1, p2, k3 = info.d
        r = x*x + y*y
        f = 1 + r*(k1 + r*(k2 + r*k3))
        x, y = x*f + 2*p1*x*y + p2*(r+2*x*x), y*f + p1*(r+2*y*y) + 2*p2*x*y
    fx, fy, cx, cy = replay.intrinsics(info)
    return np.column_stack((info.width-1-(fx*x+cx), info.height-1-(fy*y+cy)))


def implicated(frame, cmd, dims, policy):
    grid, x0, y0, res = frame.patch
    mask = np.zeros(grid.shape, bool)
    for y, x in zip(*np.nonzero(grid == 100)):
        trial = np.full_like(grid, -1)
        trial[y, x] = 100
        _, reason = policy((trial, x0, y0, res), *cmd, *dims)
        mask[y, x] = reason == "hazard"
    def select(xyz):
        ix = np.floor((xyz[:, 0]-x0)/res).astype(int)
        iy = np.floor((xyz[:, 1]-y0)/res).astype(int)
        valid = (ix >= 0) & (iy >= 0) & (ix < grid.shape[1]) & (iy < grid.shape[0])
        return xyz[valid][mask[iy[valid], ix[valid]]]
    return select(frame.spots), select(frame.lips), mask


def visible_sweep(frame, exposure, dims, policy):
    """Use the actual safety decision to find tested cells, including in no-stop controls."""
    grid, x0, y0, res = frame.patch
    swept = np.zeros(grid.shape, bool)
    for vx, vy, wz in set(tuple(row["twist"]) for row in exposure):
        trial = np.full_like(grid, -1)
        for y, x in zip(*np.nonzero(~swept)):
            trial[y, x] = 100
            _, reason = policy((trial, x0, y0, res), vx, vy, wz, *dims)
            swept[y, x] = reason == "hazard"
            trial[y, x] = -1
    return swept


def commands_in_clip(timeline, arrival, frames, policy, dims, trajectory, scans):
    times, cmds, _ = timeline
    rows = []
    config = replay.command_guard_config()
    for j in range(bisect_left(times, arrival[0]), bisect_right(times, arrival[-1])):
        t = times[j]
        i = bisect_right(arrival, t)-1
        f = frames[i]
        cmd = cmds[j]
        reason, local, guard, implicated_guard = "unpaired", "unpaired", None, []
        downstream = {}
        if f is not None and 0 <= t-f.stamp < 350_000_000:
            kwargs = {} if f.guard_world is None else dict(observation_age=(t-f.stamp)/1e9, braking=config[0])
            factor, local = policy(f.patch, *cmd, *dims, **kwargs)
            reason = local
            if local == "hazard" and factor > 0.:
                reason = "hazard_slow" if factor < 1. else "hazard_ahead"
            if f.guard_world is not None:
                body = replay.vehicle_pose(t,trajectory)
                guard = replay.guard_scale(f.guard_world, f.stamp, t, body,
                                           np.array(cmd)*factor, dims, config)
                if guard == 0:
                    reason = "hazard"
                    nearby = np.flatnonzero(np.linalg.norm(f.guard_world-body[:2,3],axis=1) <= 1.)
                    implicated_guard = [int(k) for k in nearby if replay.guard_scale(
                        f.guard_world[k:k+1], f.stamp,t,body,np.array(cmd)*factor,dims,config) == 0.]
                if body is not None and np.hypot(*cmd[:2]) > 1e-6:
                    cloud,laser,fresh = replay.monitor_points(f.cloud_xyz,body,t,scans,config[2])
                    selected = np.asarray(cmd)*factor*guard
                    scales = {k:replay.monitor_scale(pts,selected,config[2]) for k,pts in
                              (("depth",cloud),("lidar",laser),("both",np.vstack((laser,cloud))))}
                    source = "moving"
                    if factor == 0:
                        source = "current_patch"
                    elif guard == 0:
                        source = "depth_guard"
                    elif scales["both"] == 0:
                        contributors = [key for key in ("depth","lidar") if scales[key] == 0]
                        source = "+".join(contributors) if contributors else "combined_threshold"
                    earlier = replay.vehicle_pose(t-40_000_000,trajectory)
                    odom_speed = (np.linalg.norm(body[:2,3]-earlier[:2,3])/.04 if earlier is not None else None)
                    hx,hy = config[1]
                    inner = laser[(abs(laser[:,0]) <= hx) & (abs(laser[:,1]) <= hy)]
                    monitor_guard = []
                    if source in ("depth","combined_threshold","depth+lidar"):
                        xyz = (f.cloud_xyz-body[:3,3]) @ body[:3,:3]
                        cfg = config[2]
                        height = (xyz[:,2]>=cfg["depth"]["min_height"]) & (xyz[:,2]<=cfg["depth"]["max_height"])
                        in_box = (abs(xyz[:,0])<=hx) & (abs(xyz[:,1])<=hy)
                        if np.count_nonzero(height & in_box)+len(inner) < cfg["FootprintApproach"]["max_points"]:
                            dt = cfg["FootprintApproach"]["simulation_time_step"]
                            c,s = np.cos(selected[2]*dt),np.sin(selected[2]*dt)
                            projected = (xyz[:,:2]-selected[:2]*dt) @ np.array([[c,-s],[s,c]])
                            in_box = (abs(projected[:,0])<=hx) & (abs(projected[:,1])<=hy)
                        monitor_guard = np.flatnonzero(height & in_box).tolist()
                    downstream = dict(source=source,selector_scale=factor*guard,monitor=scales,
                                      monitor_guard_indices=monitor_guard,
                                      fresh_lidar=fresh,original_lidar_scale=replay.monitor_scale(laser,cmd,config[2]),
                                      command_speed=float(np.hypot(*cmd[:2])),odom_speed=odom_speed,
                                      scan_points_inside=len(inner),
                                      scan_inner_xy=inner.round(3).tolist() if source not in ("depth_guard","moving") else [])
        end = min(t+350_000_000, arrival[-1], times[j+1] if j+1 < len(times) else arrival[-1])
        rows.append(dict(t=t, frame=i, twist=cmd, reason=reason, patch_reason=local, guard_scale=guard,
                         guard_indices=implicated_guard, downstream=downstream, translating=np.hypot(*cmd[:2]) > 1e-6,
                         exposure_ns=max(0,end-t)))
    return rows


def stop_runs(rows):
    runs = []
    for j, row in enumerate(rows):
        if row["reason"] != "hazard" or not row["translating"]:
            continue
        if not runs or runs[-1][-1] != j-1 or row["t"]-rows[j-1]["t"] > 350_000_000:
            runs.append([])
        runs[-1].append(j)
    return runs


def chain_summary(rows):
    """Nonoverlapping translation sources, and contiguous command-time hold events."""
    totals, clusters = {}, []
    last = None
    for i,row in enumerate(rows):
        d = row["downstream"]
        if not d:
            continue
        kind = d["source"]
        bucket = totals.setdefault(kind,dict(commands=0,seconds=0.,command_mps=[],odom_mps=[]))
        bucket["commands"] += 1
        bucket["seconds"] += row["exposure_ns"]/1e9
        bucket["command_mps"].append(d["command_speed"])
        if d["odom_speed"] is not None:
            bucket["odom_mps"].append(d["odom_speed"])
        if kind != "moving":
            if (not clusters or last != i-1 or row["t"]-rows[i-1]["t"] > 350_000_000
                    or clusters[-1]["source"] != kind):
                clusters.append(dict(source=kind,first_ns=row["t"],last_ns=row["t"],commands=0,seconds=0.))
            c = clusters[-1]
            c.update(last_ns=row["t"],commands=c["commands"]+1,seconds=c["seconds"]+row["exposure_ns"]/1e9)
            last = i
    for b in totals.values():
        for key in ("command_mps","odom_mps"):
            data = b.pop(key)
            b[key+"_p50"] = round(float(np.median(data)),4) if data else None
        b["seconds"] = round(b["seconds"],4)
    for c in clusters:
        c["seconds"] = round(c["seconds"],4)
    return dict(by_source=totals,clusters=clusters)


def tiles(group, rows, frames, rgb_stamps, rgb, infos, pose, color_tf, policy, dims, odom):
    unique = {}
    for j in group:
        row = rows[j]
        unique.setdefault(row["frame"], []).append(row)
    tiles, evidence = [], []
    for i, exposure in unique.items():
        f = frames[i]
        k = int(np.argmin(abs(rgb_stamps-f.stamp)))
        delta_ms = (int(rgb_stamps[k])-f.stamp)/1e6
        color = rgb[k].resize((400, 300))
        depth = f.texture.resize((400, 300))
        groups = [implicated(f, row["twist"], dims, policy) for row in exposure]
        spots = np.unique(np.concatenate([item[0] for item in groups]), axis=0)
        lips = np.unique(np.concatenate([item[1] for item in groups]), axis=0)
        cells = np.logical_or.reduce([item[2] for item in groups])
        grid, x0, y0, res = f.patch
        def floor_z(xy):
            return (xy-pose[:2, 3]) @ f.plane[:2] + f.plane[2]
        # Show the same front sensor strip for positive and control exposures.
        swept = visible_sweep(f, exposure, dims, policy)
        edges = []
        for y, x in zip(*np.nonzero(swept)):
            for dy,dx,a,b in [(-1,0,(0,0),(1,0)),(1,0,(0,1),(1,1)),(0,-1,(0,0),(0,1)),(0,1,(1,0),(1,1))]:
                if 0 <= y+dy < swept.shape[0] and 0 <= x+dx < swept.shape[1] and swept[y+dy,x+dx]:
                    continue
                xy = np.array([a,b])*res + (x0+x*res,y0+y*res)
                edges.append(np.column_stack((xy, floor_z(xy))))
        first_pose = replay.vehicle_pose(f.stamp, odom)
        second_pose = replay.vehicle_pose(int(rgb_stamps[k]), odom)
        compensated = first_pose is not None and second_pose is not None
        move = np.linalg.inv(second_pose) @ first_pose if compensated else np.eye(4)
        guard_sources, guard_xyz = {}, []
        selected_guard = {j for row in exposure for j in row.get("guard_indices",[])}
        selected_collision = {j for row in exposure for j in row["downstream"].get("monitor_guard_indices",[])}
        for observed, source in ((selected_guard,f.provenance),(selected_collision,f.collision_provenance)):
            for item in (datum for j in observed for datum in source.get(j,[])):
                key = tuple(item["odom_cell"])
                if key in guard_sources:
                    continue
                xyz = item["xyz_odom"]
                guard_xyz.extend((xyz-first_pose[:3,3]) @ first_pose[:3,:3])
                guard_sources[key] = dict(odom_cell=item["odom_cell"], last_seen_ns=round(item["seen"]*1e9),
                                          xyz_odom=xyz.round(4).tolist())
        guard_xyz = np.asarray(guard_xyz).reshape(-1,3)
        for panel, tf, ci, distorted in ((color, color_tf @ np.linalg.inv(pose) @ move, infos[replay.CINFO], True),
                                        (depth, np.linalg.inv(pose), infos[replay.DINFO], False)):
            draw = ImageDraw.Draw(panel)
            for boundary in edges:
                uv = projected(boundary, tf, ci, distorted)*[400/ci.width,300/ci.height]
                draw.line([tuple(a) for a in uv], fill="cyan", width=1)
            for xyz, ink in ((spots, "#ff5738"), (lips, "yellow"), (guard_xyz, "magenta")):
                xyz = xyz[xyz @ tf[2,:3] + tf[2,3] > .02]
                uv = projected(xyz, tf, ci, distorted)*[400/ci.width,300/ci.height]
                for x, y in uv:
                    if 0 <= x < 400 and 0 <= y < 300:
                        draw.ellipse((x-2,y-2,x+2,y+2), fill=ink)
        tile = Image.new("RGB", (800,327))
        tile.paste(color,(0,0))
        tile.paste(depth,(400,0))
        clock = datetime.fromtimestamp(f.stamp/1e9, timezone(timedelta(hours=9))).strftime("%H:%M:%S.%f")[:-3]
        text = f"{clock} KST | depth #{i}  RGB #{k}, offset {delta_ms:+.0f} ms  |  sweep cells {cells.sum()}  |  native marks {len(spots)} / lip {len(lips)}"
        ImageDraw.Draw(tile).text((6,305),text,fill="white")
        heights = (spots[:, 2]-floor_z(spots[:, :2]))*1000
        evidence.append(dict(depth_index=i, rgb_index=k, offset_ms=round(delta_ms,1), capture_ns=f.stamp,
                             commands=len(exposure), odom_compensated=compensated, cells=int(cells.sum()),
                             visible_sweep_cells=int(swept.sum()),
                             height_p50_mm=round(float(np.median(heights)),1) if len(heights) else None,
                             spots=len(spots), lips=len(lips), guard_sources=list(guard_sources.values())))
        tiles.append(tile)
    return tiles, evidence


def save_sheet(path, name, items):
    sheet = Image.new("RGB", (800, 35+len(items)*327))
    title = name + " | RGB / native | red: current, yellow: lip, magenta: retained, cyan: tested strip"
    ImageDraw.Draw(sheet).text((5,10),title,fill="white")
    for i, item in enumerate(items):
        sheet.paste(item,(0,35+i*327))
    sheet.save(path,quality=88)


def source_sheet(path, name, event, frames, rgb_ns, rgb, infos, mount, color_tf, trajectory, axle):
    """Project a retained stop's archived witnesses at their last native observation."""
    by_stamp = {}
    for f in event:
        for src in f["guard_sources"]:
            by_stamp.setdefault(src["last_seen_ns"], {})[tuple(src["odom_cell"])] = src["xyz_odom"]
    captures = {round(f.stamp/1e6): (i,f) for i,f in enumerate(frames) if f is not None}
    tiles, out = [], []
    for t, cells in sorted(by_stamp.items()):
        if round(t/1e6) not in captures:
            continue
        i, frame = captures[round(t/1e6)]
        k = int(np.argmin(abs(rgb_ns-t)))
        fixed = np.array(list(cells.values())).reshape(-1,3)
        rgb_panel = rgb[k].resize((400,300))
        depth_panel = frame.texture.resize((400,300))
        source_body = replay.vehicle_pose(frame.stamp,trajectory)
        points_body = (fixed-source_body[:3,3]) @ source_body[:3,:3]
        for panel, stamp, tf, ci, distort in (
                (rgb_panel,int(rgb_ns[k]),color_tf @ np.linalg.inv(mount),infos[replay.CINFO],True),
                (depth_panel,frame.stamp,np.linalg.inv(mount),infos[replay.DINFO],False)):
            body = replay.vehicle_pose(stamp,trajectory)
            if body is None:
                continue
            xyz = (fixed-body[:3,3]) @ body[:3,:3]
            xyz = xyz[xyz @ tf[2,:3] + tf[2,3] > .02]
            uv = projected(xyz,tf,ci,distort)*[400/ci.width,300/ci.height]
            draw = ImageDraw.Draw(panel)
            for x,y in uv:
                if 0 <= x < 400 and 0 <= y < 300:
                    draw.ellipse((x-4,y-4,x+4,y+4),outline="magenta",width=2)
        tile = Image.new("RGB",(800,327))
        tile.paste(rgb_panel,(0,0))
        tile.paste(depth_panel,(400,0))
        delta_ms = (int(rgb_ns[k])-frame.stamp)/1e6
        heights = (points_body[:,2]+axle)*1000
        ImageDraw.Draw(tile).text((5,305),f"Source depth #{i} / RGB #{k}, {delta_ms:+.0f} ms; "
                                 f"{len(cells)} bins; chassis heights {min(heights):.0f}..{max(heights):.0f} mm",
                                 fill="white")
        tiles.append(tile)
        out.append(dict(source_ns=t,depth_index=i,rgb_index=k,rgb_skew_ms=round(delta_ms,2),
                        cells=list(map(list,cells)),chassis_heights_mm=np.round(heights,1).tolist()))
    if tiles:
        save_sheet(path,name+" last native observations",tiles)
    return out


def adjudication(reference, candidate, labels):
    """Keep original appearance labels fixed across implementations, including uncovered cases."""
    review = {}
    for clip, data in reference["clips"].items():
        for e in data["events"]:
            group = e["name"].rsplit("-",1)[1]
            annot = labels[clip,group]
            frames = {f["depth_index"]:f for f in e["frames"]}
            for r in data["commands"]:
                if not e["first_ns"] <= r["t"] <= e["last_ns"]:
                    continue
                f = frames[r["frame"]]
                label = annot["appearance"]
                if label == "visible_floor":
                    if not f["visible_sweep_cells"]:
                        label = "unseen_sweep"
                    elif not f["odom_compensated"] or abs(f["offset_ms"]) > 100:
                        label = "time_uncertain"
                review[clip,r["t"]] = (group,label)
    exposure,weighted = Counter(),Counter()
    matrix,group_counts = {}, {}
    new_stop_review = Counter()
    for clip, old in reference["clips"].items():
        new = {r["t"]:r for r in candidate["clips"][clip]["commands"]}
        for r in old["commands"]:
            if not r["translating"] or r["reason"] == "unpaired":
                continue
            other = new[r["t"]]
            if other["reason"] == "unpaired" or tuple(other["twist"]) != tuple(r["twist"]):
                raise ValueError("unmatched selector input")
            before,after = r["reason"]=="hazard",other["reason"]=="hazard"
            key = ("stop" if before else "go")+" -> "+("stop" if after else "go")
            exposure[key] += 1
            weighted[key] += r["exposure_ns"]
            group,label = review.get((clip,r["t"]),("","unaudited_control"))
            matrix.setdefault(label,Counter())[key] += 1
            if group:
                group_counts.setdefault(clip+"-"+group,Counter())[key] += 1
            if not before and after:
                posthoc = labels.get((clip, f"N{r['frame']:03d}"))
                new_stop_review[posthoc["appearance"] if posthoc else "unreviewed"] += 1
    return dict(reference=reference["ref"], candidate=candidate["ref"], command_counts=exposure,
                bounded_exposure_s={k:round(v/1e9,4) for k,v in weighted.items()},
                visual_class_by_command=matrix, reference_groups=group_counts,
                posthoc_new_stop_review=new_stop_review)


def evidence_index(output, report, reference, labels):
    entries = []
    for clip, data in report["clips"].items():
        for e in data["events"]:
            matching = [old for old in reference["clips"][clip]["events"]
                        if e["first_ns"] <= old["last_ns"] and e["last_ns"] >= old["first_ns"]]
            refs = []
            for old in matching:
                label = labels[clip,old["name"].rsplit("-",1)[1]]
                refs.append(f'{old["name"]}: {label["appearance"]}. {label["visual_evidence"]}')
            if "-S" in e["name"] and not report["ref"].startswith("dfec08d"):
                for f in e["frames"]:
                    label = labels.get((clip, f"N{f['depth_index']:03d}"))
                    if label:
                        refs.append("Post-hoc review of a newly stopped exposure. " + label["visual_evidence"])
            caption = " ".join(refs) if refs else "Outside the frozen descriptive annotations."
            first = datetime.fromtimestamp(e["first_ns"]/1e9,timezone(timedelta(hours=9))).strftime("%H:%M:%S.%f")[:-3]
            last = datetime.fromtimestamp(e["last_ns"]/1e9,timezone(timedelta(hours=9))).strftime("%H:%M:%S.%f")[:-3]
            skews = [abs(f["offset_ms"]) for f in e["frames"]]
            name = escape(e["name"])
            source_link = f'<br><a href="{name}-sources.jpg">Last native witnesses</a>' if e.get("retained_sources") else ""
            entries.append(f'<tr><td><a href="{name}.jpg">{name}</a>{source_link}<br>{first} to {last} KST</td>'
                           f'<td>{e["commands"]}</td><td>{len(e["frames"])}<br>{min(skews):.1f}–{max(skews):.1f} ms</td>'
                           f'<td>{escape(caption)}</td></tr>')
    counts = report["comparison"]["command_counts"]
    stopped = sum(v for k,v in counts.items() if k.endswith("stop"))
    before = sum(v for k,v in counts.items() if k.startswith("stop"))
    matrix = []
    for label, changes in report["comparison"]["visual_class_by_command"].items():
        old_stops = sum(v for k,v in changes.items() if k.startswith("stop"))
        new_stops = sum(v for k,v in changes.items() if k.endswith("stop"))
        matrix.append(f'<tr><td>{escape(label.replace("_"," "))}</td><td>{sum(changes.values())}</td>'
                      f'<td>{old_stops}</td><td>{new_stops}</td></tr>')
    html = f"""<!doctype html><meta charset="utf-8"><title>D455 recorded stop review</title>
<style>body{{font:16px system-ui,sans-serif;max-width:1100px;margin:2rem auto;padding:0 1rem}}
table{{border-collapse:collapse;width:100%}}td,th{{text-align:left;vertical-align:top;padding:.65rem;border-bottom:1px solid #ccc}}
th{{background:#f0f3f3}}td:first-child{{min-width:14rem}}a{{color:#075e70}}</style>
<h1>D455 recorded stop review</h1><p>{before} reference stops and {stopped} evaluated stops in
{sum(counts.values())} eligible translating commands. Select a group to inspect native depth and the nearest RGB exposures.
The outline is the commanded sweep inside the observed grid. Red points are protrusions
and yellow points are candidate drop lips. The RGB overlay compensates static scene geometry
for planar odometry between exposure times. Moving objects and unsurveyed floor remain uncertain.</p>
<details><summary>Paired decisions by frozen RGB appearance label</summary>
<table><tr><th>Label</th><th>Commands</th><th>Reference stops</th><th>Evaluated stops</th></tr>
{''.join(matrix)}</table></details>
<table><tr><th>Group and time</th><th>Commands</th><th>Depth frames / RGB offset</th><th>Frozen RGB review</th></tr>
{''.join(entries)}</table>"""
    (output/"index.html").write_text(html,encoding="utf8")


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument("run",type=Path)
    ap.add_argument("output",type=Path)
    ap.add_argument("--ref",default="dfec08d",help="decision stack Git commit or 'working'")
    ap.add_argument("--tyre-filter-mode", choices=("calibrated_echo", "cad_solid", "cad_echo", "off"),
                    help="reconstruct from raw scans with this steering filter on a working-tree audit")
    ap.add_argument("--reference-audit",type=Path,
                    help="dfec08d audit.json for comparing decisions on fixed timestamped labels")
    args = ap.parse_args()
    if args.tyre_filter_mode and args.ref != "working":
        ap.error("--tyre-filter-mode requires --ref working")
    if args.run.name != "20261210-151147_boot":
        ap.error("the fixed RGB annotation indices apply only to 20261210-151147_boot")
    args.output.mkdir(parents=True,exist_ok=True)
    pipeline = load_pipeline(args.ref)
    _, _, support, _ = pipeline
    pose, color_tf, unstable = replay.calibration(args.run)
    vehicle = yaml.safe_load((args.run/"config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    timeline = replay.read_commands(args.run)
    twists = []
    odom = replay.odometry(args.run, twists=twists if args.ref == "working" else None)
    chassis = replay.chassis_poses(args.run)
    scans = replay.lidar_evidence(args.run, odom, tyre_filter_mode=args.tyre_filter_mode) if args.ref == "working" else ([],[])
    with Path(__file__).with_name("d455_stop_labels.csv").open(encoding="utf8",newline="") as f:
        annotations = {(row["clip"],row["group"]):row for row in csv.DictReader(f)}
    summary = {"ref": pipeline[0], "run": args.run.name, "clips":{}}
    if args.ref == "working":
        summary["working_source_sha256"] = replay.production_fingerprint()
        summary["tyre_filter_override"] = args.tyre_filter_mode
        summary["paired_scan_sources_full_run"] = dict(Counter(s[9] for s in scans[1]))
    for path in sorted((args.run/"clips").glob("*/*.mcap")):
        arrival, frames, stamps, rgb, infos,historical = read_clip(path,pipeline,pose,unstable,vehicle,odom,scans,
                                                                  chassis,twists)
        rows = commands_in_clip(timeline,arrival,frames,support.motion_policy,vehicle["footprint_half"],odom,scans)
        groups = stop_runs(rows)
        # Independent of image appearance. Uniform positions among remaining translating
        # commands, one control per distinct exposure and at least two seconds apart.
        controls = [j for j,r in enumerate(rows) if r["translating"] and r["reason"] not in ("hazard","unpaired")]
        selected = []
        for j in (controls[k] for k in np.linspace(0,len(controls)-1,min(8,len(controls)),dtype=int)):
            if not selected or rows[j]["t"]-rows[selected[-1]]["t"] >= 2e9:
                selected.append(j)
        # Supplement temporal controls with tightly paired visible-forward commands,
        # at least 1 s from any chosen control. Selection does not inspect RGB content.
        for j in controls:
            row = rows[j]
            vx, _, wz = row["twist"]
            if vx <= .015 or abs(wz)*vehicle["footprint_half"][1] >= vx:
                continue
            if np.min(np.abs(stamps-frames[row["frame"]].stamp)) > 30_000_000:
                continue
            if all(abs(row["t"]-rows[k]["t"]) >= 1_000_000_000 for k in selected):
                selected.append(j)
        events = []
        monitor_rows = [dict(row,reason="hazard" if row["downstream"].get("source") in
                             ("depth","combined_threshold","depth+lidar","lidar") else "clear") for row in rows]
        for prefix, runs in (("S",groups),("M",stop_runs(monitor_rows)),("C",[[j] for j in selected])):
            for n, group in enumerate(runs,1):
                name = f"{path.parent.name}-{prefix}{n:02d}"
                panels,evidence = tiles(group,rows,frames,stamps,rgb,infos,pose,color_tf,support.motion_policy,
                                        vehicle["footprint_half"], odom)
                save_sheet(args.output/(name+".jpg"),name,panels)
                sources = source_sheet(args.output/(name+"-sources.jpg"),name,evidence,frames,stamps,rgb,
                                       infos,pose,color_tf,odom,vehicle["wheel_radius"])
                events.append(dict(name=name,commands=len(group),first_ns=rows[group[0]]["t"],
                                   last_ns=rows[group[-1]]["t"],frames=evidence,retained_sources=sources))
        with path.open("rb") as bag:
            digest = hashlib.file_digest(bag,"sha256").hexdigest()
        common = [row if historical[row["frame"]] else dict(row,downstream={}) for row in rows]
        summary["clips"][path.parent.name] = dict(events=events,commands=rows,chain=chain_summary(common),
                                                   all_capture_chain=chain_summary(rows),
                                                   raw_bag_sha256=digest)
        if args.ref == "working":
            processed = [f for f in frames if f is not None]
            summary["clips"][path.parent.name]["twist_bracketed_captures"] = sum(f.twist_available for f in processed)
            summary["clips"][path.parent.name]["processed_captures"] = len(processed)
    reference = json.loads(args.reference_audit.read_text(encoding="utf8")) if args.reference_audit else summary
    if not reference["ref"].startswith("dfec08d"):
        ap.error("supply --reference-audit from dfec08d for the frozen appearance labels")
    summary["comparison"] = adjudication(reference,summary,annotations)
    evidence_index(args.output,summary,reference,annotations)
    (args.output/"audit.json").write_text(json.dumps(summary,indent=2,default=lambda v:v.item())+"\n",encoding="utf8")


if __name__ == "__main__":
    main()
