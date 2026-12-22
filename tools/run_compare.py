# /// script
# requires-python = ">=3.11"
# dependencies = ["mcap-ros2-support", "numpy", "matplotlib", "PyYAML", "lz4", "zstandard"]
# ///
"""Compare two or more archived vehicle runs; no ROS runtime or vehicle access.

    uv run tools/run_compare.py RUN1 RUN2 [RUN3 ...] --output comparison/

summary.md, per-run JSON and PNGs align on the first GOTO, or the first mission
goal when there is no GOTO. Reobservation targets stay in that episode. Unavailable
layer grids, transforms and action results are reported rather than inferred.
"""

import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

if __package__:
    from . import replay_gates as gates, run_report, stop_causes
else:
    import replay_gates as gates
    import run_report
    import stop_causes

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_core"))
from rover_drive.controller import configured_steering_limits

CMD = stop_causes.COMMAND
DEPTH_IMAGE = "/rover/depth_sample/image"
DEPTH_INFO = "/rover/depth_sample/camera_info"
CLOUDS = (*gates.MARKS, "/depth/collision", "/depth/guard")
LOCAL = "/rover/recording/local_costmap"
GLOBAL = "/rover/recording/global_costmap"
TOPICS = {*gates.TOPICS, *CLOUDS, *CMD.TWISTS, "/tf_static", CMD.ROSOUT,
          CMD.ESCAPE_EVENT, LOCAL, GLOBAL, DEPTH_IMAGE, DEPTH_INFO}


def stamp(msg):
    return run_report.header_stamp(msg.header) / 1e9


def grid_cells(msg):
    """Cell centres, including a rotated OccupancyGrid origin; preserve costs."""
    w, h, resolution = msg.info.width, msg.info.height, msg.info.resolution
    data = np.asarray(msg.data, dtype=np.int16)
    if w <= 0 or h <= 0 or not math.isfinite(resolution) or resolution <= 0 or len(data) != w * h:
        raise ValueError("invalid OccupancyGrid dimensions/data")
    y, x = np.indices((h, w))
    xyz = np.column_stack(((x.ravel() + .5) * resolution, (y.ravel() + .5) * resolution,
                          np.zeros(w * h)))
    pose = msg.info.origin
    return gates.transform_xyz(gates.rigid_matrix(pose.position, pose.orientation), xyz), data


def regions(xyz, half):
    """Disjoint strips 1 m out from the front/left/right footprint edges.

    Corner squares and the interior are excluded; +x front, +y left in base.
    """
    x, y = np.asarray(xyz)[:, :2].T
    hx, hy = half
    return {"front": (x > hx) & (x <= hx + 1.) & (abs(y) <= hy),
            "left": (y > hy) & (y <= hy + 1.) & (abs(x) <= hx),
            "right": (y < -hy) & (y >= -hy - 1.) & (abs(x) <= hx)}


def cost_counts(xyz, data, half):
    # Nav2 costmap_2d OccupancyGrid translation: 254->100, 253->99,
    # 1..252->1..98, 255->-1. Unknown is never counted as inscribed.
    return {region: {"lethal": int((mask & (data == 100)).sum()),
                     "inscribed": int((mask & (data == 99)).sum())}
            for region, mask in regions(xyz, half).items()}


def depth_xyz(image, info):
    """Reconstruct the recorded sampled depth only, with its own CameraInfo."""
    if ((image.width, image.height) != (info.width, info.height) or
            image.header.frame_id != info.header.frame_id):
        raise ValueError("sample depth/calibration mismatch")
    if info.distortion_model not in ("", "plumb_bob", "rational_polynomial") or any(abs(d) > 1e-9 for d in info.d):
        raise ValueError("unrectified sampled depth calibration")
    if image.encoding == "16UC1":
        dtype, scale = np.dtype(">u2" if image.is_bigendian else "<u2"), .001
    elif image.encoding == "32FC1":
        dtype, scale = np.dtype(">f4" if image.is_bigendian else "<f4"), 1.
    else:
        raise ValueError(f"unsupported depth encoding: {image.encoding}")
    if image.step < image.width * dtype.itemsize or len(image.data) < image.step * image.height:
        raise ValueError("short sampled depth buffer")
    z = np.ndarray((image.height, image.width), dtype, buffer=bytes(image.data),
                   strides=(image.step, dtype.itemsize)).astype(float) * scale
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if not all(map(math.isfinite, (fx, fy, cx, cy))) or min(fx, fy) <= 0:
        raise ValueError("invalid sampled depth intrinsics")
    v, u = np.indices(z.shape)
    valid = np.isfinite(z) & (z > 0)
    return np.column_stack(((u[valid]-cx)*z[valid]/fx, (v[valid]-cy)*z[valid]/fy, z[valid]))


def tyre_masks(xyz, vehicle, angles=None, planar=False):
    """CAD-cylinder overlap, plus a conservative unrestricted steering sweep.

    Coordinates are chassis_link, axle at z=0. The sweep is the union over
    360 degrees (a superset of the drive's limited steering range). An overlap
    is a candidate self return, not proof of the physical object's identity.
    Processed clouds can flatten height: their planar overlaps stay separate.
    """
    xyz = np.asarray(xyz, float)
    radius, hw = vehicle["tyre_outer_radius"], vehicle["tyre_width"] / 2
    sweep, steered = np.zeros(len(xyz), bool), np.zeros(len(xyz), bool)
    radial2 = np.full(len(xyz), radius**2) if planar else radius**2 - xyz[:, 2]**2
    for name, wheel in vehicle["wheels"].items():
        dx, dy = xyz[:, 0]-wheel["x"], xyz[:, 1]-wheel["y"]
        offset = wheel["offset"]
        rho2 = dx*dx + dy*dy
        sweep |= ((radial2 >= 0) & (rho2 >= max(0., abs(offset)-hw)**2) &
                  (rho2 <= (abs(offset)+hw)**2 + radial2))
        if angles is not None and math.isfinite(angles.get(name, math.nan)):
            c, s = math.cos(angles[name]), math.sin(angles[name])
            along, across = dx*c+dy*s, -dx*s+dy*c-offset
            steered |= (along*along <= radial2) & (abs(across) <= hw)
    return sweep, steered if angles is not None else None


def monitor_ratios(selected, final):
    """Nearest command pair within score_commands.PAIR_S; reject changed axes.

    Ratio is retained Twist/input Twist, reduction is 1-ratio. A scalar fit
    checks vx, vy and wz together; zero input and unmatched outputs are missing.
    """
    trace = gates.Series(selected)
    rows = []
    for t, out in final:
        before = trace.nearest(t, CMD.PAIR_S)
        if before is None or out is None:
            continue
        a, b = np.asarray(before), np.asarray(out)
        if not (np.isfinite(a).all() and np.isfinite(b).all()) or not np.any(a):
            continue
        axis = np.argmax(abs(a))
        ratio = b[axis] / a[axis]
        if 0 <= ratio <= 1.000001 and np.allclose(b, a*ratio, atol=1e-6, rtol=0):
            rows.append({"t": t, "retained_ratio": float(min(1., ratio)),
                         "reduction_ratio": float(max(0., 1-ratio))})
    return rows


def select_events(bag, journal):
    """One source per node/kind: journal supplies complete transitions when present.

    Journal contains rosout emissions as well. Never add both copies. The
    dedicated escape topic has priority because it is not rosout-throttled.
    """
    def group(rows):
        groups = defaultdict(list)
        for row in rows:
            groups[row["node"], row["kind"]].append(row)
        return groups
    bg, jg = group(bag), group(journal)
    out = []
    for key in bg.keys() | jg.keys():
        dedicated = [e for e in bg[key] if e["source"] == "escape_event"]
        rows = dedicated or jg[key] or bg[key]
        # Duplicated rosout subscriptions can record the identical emission.
        seen = set()
        for row in sorted(rows, key=lambda e: e["t"]):
            identity = (round(row.get("emission_t", row["t"]), 6), row["message"])
            if identity not in seen:
                out.append(row)
                seen.add(identity)
    return sorted(out, key=lambda e: e["t"])


class ComparisonStreams(gates.Streams):
    def __init__(self, grid_topics=()):
        super().__init__()
        self.frames = gates.FrameTree()
        self.commands = defaultdict(list)
        self.velocity = []
        self.steering = []
        self.grids = defaultdict(list)
        self.clouds = defaultdict(list)
        self.images, self.infos, self.events = [], [], []
        self.seen = Counter()
        self.grid_topics = {LOCAL, GLOBAL, *grid_topics}

    def observe(self, topic, t, msg):
        self.seen[topic] += 1
        if topic in gates.TOPICS:
            super().observe(topic, t, msg)
        if topic in ("/tf", "/tf_static"):
            self.frames.observe(msg, topic == "/tf_static")
        elif topic == gates.ODOM:
            # Odometry child_frame_id owns the twist frame; do not assume odom.
            self.velocity.append((t, msg.child_frame_id.lstrip("/"), run_report.twist_values(msg.twist.twist)))
            p = msg.pose.pose
            if msg.child_frame_id.lstrip("/") == "base_link":
                self.frames.dynamic[(msg.header.frame_id.lstrip("/"), "base_link")].append(
                    (stamp(msg), gates.rigid_matrix(p.position, p.orientation)))
        elif topic in CMD.TWISTS:
            self.commands[topic].append((t, run_report.twist_values(getattr(msg, "twist", msg))))
        elif topic == gates.WHEELS:
            angles = {w.name: float(w.steer) for w in msg.wheels if math.isfinite(w.steer)}
            self.steering.append((stamp(msg), angles))
        elif topic in self.grid_topics:
            xyz, data = grid_cells(msg)
            self.grids[topic].append((t, stamp(msg), msg.header.frame_id.lstrip("/"), xyz, data,
                                      float(msg.info.resolution)))
        elif topic in CLOUDS:
            xyz = gates.cloud_xyz(msg)
            if xyz is None:
                raise ValueError("cloud has no FLOAT32 XYZ")
            self.clouds[topic].append((t, stamp(msg), msg.header.frame_id.lstrip("/"), xyz))
        elif topic == DEPTH_IMAGE:
            self.images.append((t, msg))
        elif topic == DEPTH_INFO:
            self.infos.append((stamp(msg), msg))
        elif topic in (CMD.ROSOUT, CMD.ESCAPE_EVENT):
            node = msg.name if topic == CMD.ROSOUT else "escape"
            message = msg.msg if topic == CMD.ROSOUT else msg.data
            event = stop_causes.comparison_event(node, message)
            if event:
                self.events.append({**event, "t": t, "source": "rosout" if topic == CMD.ROSOUT else "escape_event",
                                    "emission_t": msg.stamp.sec+msg.stamp.nanosec*1e-9 if topic == CMD.ROSOUT else t})

    def sort(self):
        super().sort()
        self.frames.sort()
        for rows in (self.steering, self.images, self.infos, self.velocity, *self.commands.values(),
                     *self.grids.values(), *self.clouds.values()):
            rows.sort(key=lambda row: row[0])


def discover_layers(run):
    """Only explicit named OccupancyGrid layers can support source cell counts."""
    path = run / "bag/metadata.yaml"
    if not path.is_file():
        return set()
    metadata = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    rows = metadata.get("rosbag2_bagfile_information", {}).get("topics_with_message_count", [])
    return {row["topic_metadata"]["name"] for row in rows
            if row["topic_metadata"].get("type") == "nav_msgs/msg/OccupancyGrid"
            and row.get("message_count", 0) > 0
            and row["topic_metadata"]["name"] not in ("/local_costmap/costmap", "/global_costmap/costmap")
            and any(part in row["topic_metadata"]["name"] for part in
                    ("/costmap/", "/local_costmap/", "/global_costmap/"))}


def aggregate(rows, getter):
    return run_report.distribution([getter(row) for row in rows if getter(row) is not None])


def analyze(run):
    vehicle = yaml.safe_load((run / "config/rover.yaml").read_text(encoding="utf-8-sig"))["drive"]["ros__parameters"]
    for key in ("tyre_outer_radius", "tyre_width", "footprint_half", "wheels"):
        if key not in vehicle:
            raise ValueError(f"{run.name}: archived rover.yaml missing {key}")
    layers = discover_layers(run)
    streams = ComparisonStreams(layers)
    journal = run / "journal.txt"
    report = run_report.analyze_run(run, launch_log=journal if journal.is_file() else None,
                                   observer=streams.observe, extra_topics=TOPICS | layers)
    streams.sort()
    first = run_report.mission_episode(report)
    if first is None:
        raise ValueError(f"{run.name}: no observed mission goal; cannot align")
    origin = run_report.mission_start(report, first["state"])
    end = report["bag_window_ns"][1] / 1e9
    first_end = origin + first["duration_s"]
    goal_window = lambda t: origin <= t <= first_end
    rows = []
    if journal.is_file():
        for t, node, message in stop_causes.launch_rows(journal, report["bag_window_ns"][0]/1e9, end):
            if event := stop_causes.comparison_event(node, message):
                rows.append({**event, "t": t, "source": "journal"})
    events = select_events(streams.events, rows)
    events.extend({"t": t, "kind": "planner", "node": "plan_topic", "result": "published_path",
                   "message": f"/plan published ({len(xy)} poses)", "source": "/plan"}
                  for t, frame, ts, xy in streams.plans if len(xy))
    events.sort(key=lambda e: e["t"])
    pose_trace = gates.Series([(s, (p, child)) for s, p, child in streams.odom])
    headings = gates.Series([(t, v) for t, v in streams.commands[CMD.BEHAVIOR] if v is not None and math.hypot(*v[:2]) > .001])
    for event in events:
        if event["kind"] == "recovery" and event["result"] == "started":
            command = headings.nearest(event["t"], .5)
            event["heading_body_deg"] = math.degrees(math.atan2(command[1], command[0])) if command is not None else None
            event["heading_basis"] = "behavior_requested command; escape events report selector heading"
        if "heading_body_deg" in event:
            pose = pose_trace.nearest(event["t"])
            event["heading_odom_deg"] = (math.degrees(pose[0][2]) + event["heading_body_deg"]
                                          if pose and event["heading_body_deg"] is not None else None)
    costmap = defaultdict(list)
    missing = Counter()
    for topic, samples in streams.grids.items():
        for t, ts, frame, xyz, data, resolution in samples:
            tf = streams.frames.lookup("base_link", frame, ts)
            if tf is None:
                missing[f"grid_tf:{topic}"] += 1
                continue
            body = gates.transform_xyz(tf, xyz)
            costmap[topic].append({"t": t, "stamp": ts, "resolution_m": resolution,
                                   **cost_counts(body, data, vehicle["footprint_half"])})
    steering = gates.Series(streams.steering)
    tyre = defaultdict(list)
    examples = {}

    def record_cloud(topic, t, ts, frame, xyz, planar):
        tf = streams.frames.lookup("chassis_link", frame, ts)
        if tf is None:
            missing[f"cloud_tf:{topic}"] += 1
            return
        chassis = gates.transform_xyz(tf, xyz)
        angles = steering.nearest(ts)
        if angles is None or set(vehicle["wheels"]) - angles.keys():
            angles = None
            missing[f"steering:{topic}"] += 1
        sweep, actual = tyre_masks(chassis, vehicle, angles, planar=planar)
        row = {"t": t, "points": len(xyz), "sweep_points": int(sweep.sum()),
               "steered_points": int(actual.sum()) if actual is not None else None,
               "planar": planar}
        tyre[topic].append(row)
        if goal_window(t) and row["sweep_points"] > examples.get(topic, {}).get("sweep_points", -1):
            examples[topic] = {**row, "xyz_chassis_m": chassis[sweep][:2000].tolist()}

    for topic, samples in streams.clouds.items():
        for t, ts, frame, xyz in samples:
            record_cloud(topic, t, ts, frame, xyz, planar=True)
    info = gates.Series(streams.infos)
    for t, image in streams.images:
        calibration = info.nearest(stamp(image), 1.)
        if calibration is None:
            missing["sample_calibration"] += 1
            continue
        try:
            xyz = depth_xyz(image, calibration)
        except ValueError as exc:
            missing[f"sample_decode:{exc}"] += 1
            continue
        record_cloud(DEPTH_IMAGE, t, stamp(image), image.header.frame_id, xyz, planar=False)
    ratios = monitor_ratios(streams.commands[CMD.SELECT], streams.commands[CMD.FINAL])
    tyre_summary = {}
    for topic, samples in tyre.items():
        selected = [r for r in samples if goal_window(r["t"])]
        tyre_summary[topic] = {"frames": len(selected), "points": sum(r["points"] for r in selected),
                               "sweep_points": sum(r["sweep_points"] for r in selected),
                               "sweep_frames": sum(r["sweep_points"] > 0 for r in selected),
                               "steered_observed_frames": sum(r["steered_points"] is not None for r in selected),
                               "steered_points": sum(r["steered_points"] or 0 for r in selected),
                               "sweep_per_frame": aggregate(selected, lambda r: r["sweep_points"]),
                               "steered_per_frame": aggregate(selected, lambda r: r["steered_points"]),
                               "planar": topic != DEPTH_IMAGE}
    grids_summary = {}
    for topic, samples in costmap.items():
        selected = [r for r in samples if goal_window(r["t"])]
        grids_summary[topic] = {"frames": len(selected), "resolution_m": sorted({r["resolution_m"] for r in selected}),
                               **{side: {kind: aggregate(selected, lambda r: r[side][kind])
                                         for kind in ("lethal", "inscribed")}
                                  for side in ("front", "left", "right")}}
    first_events = [e for e in events if goal_window(e["t"])]
    summary = {"run": run.name, "origin_receipt_s": origin, "first_goal_end_s": first_end-origin,
               "recording_interval_s": [report["bag_window_ns"][0]/1e9-origin, end-origin],
               "first_goal": first, "bags": report["bags"], "decode_errors": report["decode_errors"],
               "missing_evidence": dict(missing), "topic_messages": dict(streams.seen),
               "footprint_half_m": vehicle["footprint_half"],
               "steering_limits": configured_steering_limits(vehicle),
               "stop_bar": gates.stop_metrics(report), "costmaps": grids_summary, "tyre": tyre_summary,
               "first_goal_events": dict(Counter(
                   e["kind"] + ":" + str(e.get("result", e.get("action", e.get("status")))) for e in first_events)),
               "monitor_reduction": aggregate([r for r in ratios if goal_window(r["t"])], lambda r: r["reduction_ratio"]),
               "layer_attribution": "recorded named grids only" if layers else "unavailable: merged grids only",
               "action_results": "planner/controller logs; ROS action result topics absent"}
    # JSON clocks are aligned too. Header stamps stay explicit only in the full
    # run_report; plots never join unstamped geometry on bag receipt time.
    aligned = lambda rows: [{**r, "t": r["t"]-origin} for r in rows]
    result = {**summary, "events": aligned(events), "costmap_series": {k: aligned(v) for k,v in costmap.items()},
              "tyre_series": {k: aligned(v) for k,v in tyre.items()}, "monitor_series": aligned(ratios),
              "tyre_examples": {k: {**v, "t": v["t"]-origin} for k,v in examples.items()}}
    return result, report, streams


def plot_run(result, streams, output, xlim):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    origin, duration = result["origin_receipt_s"], result["first_goal_end_s"]
    fig, axes = plt.subplots(10, 1, figsize=(15, 23), sharex=True, layout="constrained")
    fig.suptitle(result["run"] + " | first GOTO (else first goal) at t=0", fontsize=14)

    def line(ax, rows, value, label, **kwargs):
        points = [(t-origin, value(v)) for t,v in rows if v is not None]
        if points:
            x,y = map(np.asarray, zip(*points))
            # Explicit NaNs break lines across unobserved intervals.
            gap = np.flatnonzero(np.diff(x) > run_report.COMMAND_GAP_S)+1
            ax.plot(np.insert(x,gap,np.nan), np.insert(y.astype(float),gap,np.nan), label=label, **kwargs)

    for i, name in enumerate(("vx (m/s)", "vy (m/s)", "wz (rad/s)")):
        for topic, style, label in ((CMD.RAW, ":", "Nav2"), (CMD.SELECT, "--", "selected"), (CMD.FINAL, "-", "monitor out")):
            line(axes[i], streams.commands[topic], lambda v:v[i], label, linestyle=style, linewidth=.9)
        measured = [(t,v) for t,frame,v in streams.velocity if frame == "base_link"]
        line(axes[i], measured, lambda v:v[i], "measured odom", linewidth=.9, alpha=.8)
        axes[i].set_ylabel(name)
    for name in result["steering_limits"]:
        wheel = name[0]
        line(axes[3], streams.steering, lambda v:math.degrees(v.get(wheel,math.nan)), wheel, linewidth=.8)
    axes[3].set_ylabel("steer (deg)\nchassis frame")
    colors = {"front":"tab:red", "left":"tab:green", "right":"tab:blue"}
    for topic, samples in result["costmap_series"].items():
        ax = axes[4] if topic == LOCAL or ("local" in topic) else axes[5]
        for side,color in colors.items():
            for kind,style in (("lethal","-"),("inscribed","--")):
                ax.plot([r["t"] for r in samples], [r[side][kind] for r in samples],
                        label=f'{topic.rsplit("/",1)[-1]} {side} {kind}', color=color, linestyle=style,
                        marker=".", markersize=3, linewidth=.8)
    axes[4].set_ylabel("local cells\nwithin 1 m")
    axes[5].set_ylabel("global cells\nwithin 1 m")
    for topic,samples in result["tyre_series"].items():
        ax = axes[6] if topic != DEPTH_IMAGE else axes[7]
        label = topic.rsplit("/",1)[-1] if topic != DEPTH_IMAGE else "sampled depth 3D"
        ax.scatter([r["t"] for r in samples], [r["sweep_points"] for r in samples], label=label+" sweep", s=4)
        ax.scatter([r["t"] for r in samples], [r["steered_points"] if r["steered_points"] is not None else np.nan for r in samples],
                   label=label+" steered", s=4, marker="x")
    axes[6].set_ylabel("cloud points\nplanar tyre overlap")
    axes[7].set_ylabel("depth sample points\n3D tyre overlap")
    ratios = result["monitor_series"]
    axes[8].scatter([r["t"] for r in ratios], [r["reduction_ratio"] for r in ratios], s=4, label="1 - output/input")
    actions = {"resume":0., "approach":.35, "slowdown":.65, "stop":1.}
    monitors = [e for e in result["events"] if e["kind"] == "monitor"]
    axes[8].scatter([e["t"] for e in monitors], [actions.get(e["action"],np.nan) for e in monitors],
                    marker="x", color="black", label="action (resume=0, approach=.35, slow=.65, stop=1)")
    axes[8].set_ylabel("monitor reduction\nand log action")
    categories = ("planner", "planner_abort", "navigation_status", "controller", "recovery", "escape")
    for i,kind in enumerate(categories):
        samples = [e for e in result["events"] if e["kind"] == kind]
        axes[9].scatter([e["t"] for e in samples], [i]*len(samples), s=13, label=kind)
        for e in samples:
            if e.get("result") == "started" and "heading_body_deg" in e and e["heading_body_deg"] is not None:
                axes[9].annotate(f'{e["heading_body_deg"]:.0f}°', (e["t"],i), fontsize=6, rotation=60)
    axes[9].set_yticks(range(len(categories)), categories, fontsize=8)
    axes[9].set_xlabel("seconds from first GOTO, else first goal (receipt clock)")
    for ax in axes:
        ax.axvline(0,color="black",linewidth=.8)
        ax.axvline(duration,color="black",linestyle=":",linewidth=.8)
        ax.set_xlim(*xlim)
        ax.grid(alpha=.2)
        handles, labels = ax.get_legend_handles_labels()
        if handles:
            ax.legend(loc="upper right", fontsize=6, ncols=3)
    fig.savefig(output / f'{result["run"]}_time.png', dpi=130)
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(13,6), layout="constrained")
    poses = [(t,p) for t,s in streams.status if t>=origin and (p:=s.get("pose")) and len(p)>=3]
    if poses:
        xy = np.array([p for _,p in poses])
        color = axes[0].scatter(xy[:,0],xy[:,1],c=[t-origin for t,_ in poses],s=9,cmap="viridis")
        fig.colorbar(color,ax=axes[0],label="seconds from goal")
        axes[0].quiver(xy[::10,0],xy[::10,1],np.cos(xy[::10,2]),np.sin(xy[::10,2]),scale=15,width=.004)
        axes[0].scatter(*xy[0,:2],marker="o",color="green",label="goal start pose")
    goal = result["first_goal"].get("goal_xy_m")
    if goal:
        axes[0].scatter(*goal,marker="*",s=130,color="red",label="first goal")
    axes[0].set(xlabel="map x (m)",ylabel="map y (m)",title="Recorded mission pose track (map estimate)")
    # Show the strongest sampled physical overlap, falling back to a labelled
    # processed planar-cloud example if raw samples are unavailable.
    examples = result["tyre_examples"]
    key = DEPTH_IMAGE if DEPTH_IMAGE in examples else next(iter(examples), None)
    if key:
        ex = examples[key]
        xyz = np.array(ex["xyz_chassis_m"]).reshape(-1,3)
        axes[1].scatter(xyz[:,0],xyz[:,1],s=8,label=f'{key} t={ex["t"]:.1f}s ({len(xyz)} shown)')
        if not len(xyz):
            axes[1].text(.5,.85,"Zero overlaps in observed samples",ha="center",transform=axes[1].transAxes)
    # Draw conservative sweep bounds directly from the archived geometry.
    vehicle = yaml.safe_load((Path(result["run_path"])/"config/rover.yaml").read_text(encoding="utf-8-sig"))["drive"]["ros__parameters"]
    for wheel in vehicle["wheels"].values():
        reach = math.hypot(vehicle["tyre_outer_radius"], abs(wheel["offset"])+vehicle["tyre_width"]/2)
        axes[1].add_patch(plt.Circle((wheel["x"],wheel["y"]),reach,fill=False,alpha=.4))
    axes[1].set(xlabel="chassis x (m)",ylabel="chassis y (m)",title="Tyre sweep overlap candidates (not object identification)")
    for ax in axes:
        ax.set_aspect("equal",adjustable="datalim")
        ax.grid(alpha=.2)
        handles,_=ax.get_legend_handles_labels()
        if handles:
            ax.legend(fontsize=7)
    fig.suptitle(result["run"])
    fig.savefig(output / f'{result["run"]}_track.png',dpi=130)
    plt.close(fig)


def fmt(value):
    return "unavailable" if value is None else f"{value:.1f}"


def markdown(results):
    lines = ["# Vehicle run comparison", "",
             "Time zero is the first recorded GOTO (or first goal if no GOTO exists). The table covers that mission episode, including reobservation targets, "
             "until it leaves that state; PNGs and JSON retain the whole recording. The dotted vertical line is its observed end. "
             "Earlier EXPLORE/HOME and later missions are separate in each run_report JSON.", "",
             "Cell counts use recorded merged OccupancyGrids: 100 lethal, 99 inscribed; unknown excluded. "
             "Front/left/right are disjoint 1 m strips beyond the archived drive footprint edges; corner squares and footprint interior are excluded. "
             "Cell centres and clouds use stamped recorded TF (nearest within 0.25 s). No missing sample is treated as zero.", "",
             "Tyre sweep counts are geometric candidate overlaps: an unrestricted 360-degree cylindrical sweep, a conservative superset of permitted steering. "
             "Steered counts use fresh measured wheel angles. Processed depth clouds are tested in XY because their heights may be flattened; "
             "sampled raw depth is reconstructed in 3D using recorded optical TF and sample CameraInfo (16UC1 mm / 32FC1 m). "
             "Counts sum repeated observed points, not unique objects. They cannot identify the physical source of a return.", "",
             "Monitor reduction is 1 minus the retained command ratio for matched scalar Twist pairs within 0.10 s. "
             "Log actions are transitions, not duration samples. Journal is selected per node/event kind; the dedicated escape topic takes precedence. "
             "Backup body headings come from the behavior request; escape events report the selector's chosen heading. "
             "No action result is inferred from the absence of a failure message.", "",
             "| Run | Bag | GOTO episode outcome / s | Front lethal median/max | Front inscribed median/max | Left / right lethal median | Depth sample sweep / steered points (frames) | Collision cloud planar sweep / steered points | Planner no-path / start-lethal | Nav status 6 | Backup starts | Monitor approach / stop |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in results:
        cm=r["costmaps"].get(LOCAL,{})
        def stat(side,kind,field):
            return fmt((cm.get(side,{}).get(kind) or {}).get(field))
        def tyre(topic):
            s=r["tyre"].get(topic)
            if not s or not s["frames"]:
                return "unavailable"
            steered = str(s["steered_points"]) if s["steered_observed_frames"] else "unavailable"
            return f'{s["sweep_points"]} / {steered} ({s["frames"]})'
        e=r["first_goal_events"]
        bag="read" if all(b["complete"] for b in r["bags"]) else "partial"
        values=[r["run"],bag,f'{r["first_goal"]["outcome"]} / {r["first_goal_end_s"]:.1f}',
                stat("front","lethal","median")+"/"+stat("front","lethal","max"),
                stat("front","inscribed","median")+"/"+stat("front","inscribed","max"),
                stat("left","lethal","median")+" / "+stat("right","lethal","median"),
                tyre(DEPTH_IMAGE),tyre("/depth/collision"),
                f'{e.get("planner:no_valid_path",0)} / {e.get("planner:start_lethal",0)}',
                str(e.get("navigation_status:6",0)),
                str(sum(1 for v in r["events"] if 0<=v["t"]<=r["first_goal_end_s"] and v["kind"]=="recovery" and v.get("behavior")=="backup" and v.get("result")=="started")),
                f'{e.get("monitor:approach",0)} / {e.get("monitor:stop",0)}']
        lines.append("| "+" | ".join(values)+" |")
    for r in results:
        lines += ["", f'## {r["run"]}', "", f'Layer attribution: {r["layer_attribution"]}. {r["action_results"]}.', "",
                  f'![Aligned time series]({r["run"]}_time.png)', "", f'![Pose and tyre overlap]({r["run"]}_track.png)', "",
                  "### Costmap counts during aligned mission episode", "",
                  "| Grid | Frames | Region | Lethal median / max | Inscribed median / max |",
                  "| --- | --- | --- | --- | --- |"]
        for topic,cm in r["costmaps"].items():
            for side in ("front","left","right"):
                stats=[cm[side][k] or {} for k in ("lethal","inscribed")]
                lines.append(f'| {topic} | {cm["frames"]} | {side} | '+" | ".join(f'{fmt(s.get("median"))} / {fmt(s.get("max"))}' for s in stats)+" |")
        lines += ["", "### Tyre overlap during aligned mission episode", "",
                  "| Topic | Frames transformed | Steered frames | Valid points | Sweep overlaps | Steered overlaps |",
                  "| --- | --- | --- | --- | --- | --- |"]
        for topic, stats in r["tyre"].items():
            actual = str(stats["steered_points"]) if stats["steered_observed_frames"] else "unavailable"
            lines.append(f'| {topic} | {stats["frames"]} | {stats["steered_observed_frames"]} | {stats["points"]} | {stats["sweep_points"]} | {actual} |')
        lines += ["", "### Planner, controller and monitor observations (aligned mission episode)", ""]
        lines += [f'- {kind}: {count}' for kind,count in sorted(r["first_goal_events"].items())]
        lines += ["", "### Recovery and backup events (whole recording)", "",
                  "| Goal-relative s | Source | Event | Body heading deg | Odom heading deg |",
                  "| --- | --- | --- | --- | --- |"]
        for e in r["events"]:
            if e["kind"] not in ("escape","recovery"):
                continue
            lines.append(f'| {e["t"]:.2f} | {e["source"]} | {e["message"].replace(chr(124),chr(92)+chr(124))} | {fmt(e.get("heading_body_deg"))} | {fmt(e.get("heading_odom_deg"))} |')
        lines += ["", "### Evidence coverage", "",
                  f'- Decode errors: `{json.dumps(r["decode_errors"],sort_keys=True)}`.',
                  f'- Missing transform/calibration/steering samples: `{json.dumps(r["missing_evidence"],sort_keys=True)}`.',
                  f'- Archived footprint half extents (m): `{r["footprint_half_m"]}`.',
                  f'- Per-topic counts, 3D/planar tyre counts, monitor ratios, timed events and readable bag status: [{r["run"]}.json]({r["run"]}.json).']
        for bag in r["bags"]:
            if not bag["complete"]:
                lines.append(f'- Partial bag: {bag["path"]}: {bag.get("read_error")}. Readable prefix only.')
    return "\n".join(lines)+"\n"


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs",type=Path,nargs="+")
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args(argv)
    if len(args.runs)<2 or len({p.resolve() for p in args.runs})<2:
        parser.error("provide at least two different run folders")
    for run in args.runs:
        if not run_report.bag_paths(run):
            parser.error(f"no main MCAP: {run}")
    args.output.mkdir(parents=True,exist_ok=True)
    results, traces=[],[]
    for run in args.runs:
        print(f"reading {run.name}",file=sys.stderr)
        result,report,streams=analyze(run)
        result["run_path"]=str(run.resolve())
        (args.output/f"{run.name}.json").write_text(json.dumps(gates.clean(result),indent=2,allow_nan=False)+"\n",encoding="utf-8")
        (args.output/f"{run.name}_run_report.json").write_text(json.dumps(gates.clean(report),indent=2,allow_nan=False)+"\n",encoding="utf-8")
        results.append(result)
        traces.append(streams)
    # Use the same x scale across runs; preserve all pre-goal samples as well.
    xlim=(min(-10., min(r["recording_interval_s"][0] for r in results)),
          max(r["recording_interval_s"][1] for r in results))
    for result,streams in zip(results,traces):
        plot_run(result,streams,args.output,xlim)
    (args.output/"summary.md").write_text(markdown(results),encoding="utf-8")
    print(f"wrote {args.output / 'summary.md'}")
    return 0


if __name__=="__main__":
    sys.exit(main())
