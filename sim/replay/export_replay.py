"""Turn a simulated run (MCAP bag) into a replay file for sim/replay/index.html.

    python sim/replay/export_replay.py logs/sim_runs/<run>/bag/bag_0.mcap \
        --result logs/sim_results/lab_flip.json --out sim/replay/data/lab_flip.json

Reads the bag directly (pip install mcap mcap-ros2-support pyyaml numpy); no
ROS installation is needed. Everything is written in the simulator's start
frame (= the SLAM map frame at start, x forward from the start pose):

  frames   10 Hz: true pose, flip angle, SLAM pose, wheel steer and spin,
           speed, flip state, battery, people
  scans    5 Hz: LiDAR hits as 3-D points (traced from the true pose, so a
           scan taken mid-flip hits the floor and ceiling as it did in the sim)
  maps     SLAM occupancy grid keyframes as PNG
  plans    Nav2 global plans
  events   mission commands and decisions
  world    walls, boxes, posts, low obstacles, drops from the world file

The flip angle is rebuilt from the /sim/flip time: the simulator turns the
chassis linearly over flip_duration (rover_sim/config/sim.yaml).
"""
import argparse
import base64
import bisect
import json
import math
import struct
import zlib
from pathlib import Path

import numpy as np
import yaml
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

SRC = Path(__file__).resolve().parents[2] / "ros2_ws" / "src"
FLIP_CODES = {0: "UPRIGHT", 1: "INVERTED", 2: "ON_SIDE", 3: "TRANSITION"}


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def png(grid, w, h):
    """Occupancy grid (row 0 = map origin row) -> RGBA PNG, unknown transparent."""
    g = np.asarray(grid, dtype=np.int16).reshape(h, w)[::-1]      # image rows top-down
    rgba = np.zeros((h, w, 4), np.uint8)
    free, occ = (g >= 0) & (g < 50), g >= 50
    rgba[free] = (70, 96, 130, 70)            # mapped free floor: a faint blue wash
    rgba[occ] = (225, 232, 242, 235)         # mapped walls: bright, read against the dark floor
    raw = b"".join(b"\x00" + rgba[r].tobytes() for r in range(h))

    def chunk(t, d):
        c = struct.pack(">I", len(d)) + t + d
        return c + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    data = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
    return base64.b64encode(data).decode()


def world_geometry(name):
    """World file -> shapes in the start frame."""
    w = yaml.safe_load((SRC / "rover_sim" / "worlds" / f"{name}.yaml").read_text())
    sx, sy, syaw = w["start"][0], w["start"][1], math.radians(w["start"][2])
    c, s = math.cos(-syaw), math.sin(-syaw)

    def tp(x, y):
        dx, dy = x - sx, y - sy
        return [round(c * dx - s * dy, 3), round(s * dx + c * dy, 3)]

    def tbox(b):
        p = tp(b[0], b[1])
        return p + [b[2], b[3], round(math.radians(b[4]) - syaw, 4)] + list(b[5:])
    walls = []
    for poly in w.get("walls", []):
        pts = [tp(poly[i], poly[i + 1]) for i in range(0, len(poly), 2)]
        walls += [a + b for a, b in zip(pts, pts[1:])]
    return {"name": name, "size": w.get("size"),
            "walls": walls,
            "boxes": [tbox(b) for b in w.get("boxes", [])],
            "posts": [tp(p[0], p[1]) + [p[2]] for p in w.get("posts", [])],
            "low": [tbox(b) for b in w.get("low", [])],
            "drops": [tbox(b) for b in w.get("drops", [])]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--result", help="scenario report JSON, copied into the header")
    ap.add_argument("--out", required=True)
    ap.add_argument("--map-every", type=float, default=6.0, help="s between map keyframes")
    ap.add_argument("--scan-every", type=float, default=0.2, help="s between exported scans")
    ap.add_argument("--beams", type=int, default=360, help="beams kept per scan")
    args = ap.parse_args()

    sim = yaml.safe_load((SRC / "rover_sim" / "config" / "sim.yaml").read_text())
    flip_s = next(iter(sim.values()))["ros__parameters"].get("flip_duration", 2.0)
    rover = yaml.safe_load((SRC / "rover_drive" / "config" / "rover.yaml").read_text())
    wheels = rover["drive"]["ros__parameters"]["wheels"]

    truth, wheel, status, fstate, batt, scans, maps, plans, events = [], [], [], [], [], [], [], [], []
    tf_map_odom, odom = [], []
    flips, world_name = [], None
    with open(args.bag, "rb") as f:
        r = make_reader(f, decoder_factories=[DecoderFactory()])
        for _, ch, msg, m in r.iter_decoded_messages():
            t, topic = msg.log_time * 1e-9, ch.topic
            if topic == "/sim/ground_truth":
                p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
                truth.append((t, p.x, p.y, yaw_of(q), math.hypot(v.x, v.y)))
            elif topic == "/rover/wheel_states":
                wheel.append((t, {w.name: (w.steer, w.wheel_rate) for w in m.wheels}))
            elif topic == "/sim/status":
                status.append((t, json.loads(m.data)))
            elif topic == "/sim/world":
                world_name = json.loads(m.data)["name"]
            elif topic == "/sim/flip":
                flips.append(t)
            elif topic == "/rover/flip_state":
                fstate.append((t, FLIP_CODES.get(m.state, str(m.state))))
            elif topic == "/rover/battery":
                soc = (json.loads(m.data).get("battery") or {}).get("soc")
                batt.append((t, None if soc is None else 100.0 * soc))
            elif topic == "/scan":
                scans.append((t, m))
            elif topic == "/map":
                maps.append((t, m))
            elif topic == "/plan":
                plans.append((t, [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]))
            elif topic == "/tf":
                for tr in m.transforms:
                    if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                        tt, q = tr.transform.translation, tr.transform.rotation
                        tf_map_odom.append((t, tt.x, tt.y, yaw_of(q)))
            elif topic == "/odometry/local":
                p, q = m.pose.pose.position, m.pose.pose.orientation
                odom.append((t, p.x, p.y, yaw_of(q)))
            elif topic == "/rover/decision":
                events.append((t, f"{m.decider}: {m.action} - {m.reason}"))
            elif topic == "/rover/mission/command":
                events.append((t, "command " + m.data))
    if not truth:
        raise SystemExit("no /sim/ground_truth in this bag")
    t0, t_end = truth[0][0], truth[-1][0]

    def at(series, t):
        i = bisect.bisect_right([s[0] for s in series], t) - 1 if series else -1
        return series[i] if i >= 0 else None
    # faster lookups: keep key lists
    keys = {id(s): [x[0] for x in s] for s in (truth, wheel, status, fstate, batt, tf_map_odom, odom)}

    def last(series, t):
        k = keys[id(series)]
        i = bisect.bisect_right(k, t) - 1
        return series[i] if i >= 0 else None

    def phi_at(t):
        """Rotation about the flip axis: each /sim/flip adds pi over flip_s."""
        a = 0.0
        for tf in flips:
            if t >= tf:
                a += math.pi * min(1.0, (t - tf) / flip_s)
        return a

    frames = {k: [] for k in ("t", "x", "y", "yaw", "phi", "sx", "sy", "syaw", "v", "flip", "batt")}
    frames["steer"], frames["spin"], frames["people"] = [], [], []
    spin = {n: 0.0 for n in wheels}
    t_prev = t0
    t = t0
    while t <= t_end:
        tr = last(truth, t)
        frames["t"].append(round(t - t0, 2))
        frames["x"].append(round(tr[1], 3)); frames["y"].append(round(tr[2], 3))
        frames["yaw"].append(round(tr[3], 3)); frames["v"].append(round(tr[4], 3))
        frames["phi"].append(round(phi_at(t), 3))
        mo, od = last(tf_map_odom, t), last(odom, t)
        if od:
            ox, oy, oyaw = mo[1:] if mo else (0.0, 0.0, 0.0)
            c, s = math.cos(oyaw), math.sin(oyaw)
            frames["sx"].append(round(ox + c * od[1] - s * od[2], 3))
            frames["sy"].append(round(oy + s * od[1] + c * od[2], 3))
            frames["syaw"].append(round(oyaw + od[3], 3))
        else:
            frames["sx"].append(None); frames["sy"].append(None); frames["syaw"].append(None)
        ws = last(wheel, t)
        if ws:
            for n in spin:
                spin[n] += ws[1].get(n, (0, 0))[1] * (t - t_prev)
            frames["steer"].append([round(ws[1].get(n, (0, 0))[0], 3) for n in wheels])
        else:
            frames["steer"].append([0, 0, 0, 0])
        frames["spin"].append([round(spin[n] % (2 * math.pi), 2) for n in wheels])
        st = last(status, t)
        frames["people"].append([[round(p[0], 2), round(p[1], 2), p[2]] for p in st[1].get("people", [])] if st else [])
        fs, bt = last(fstate, t), last(batt, t)
        frames["flip"].append(fs[1] if fs else "UPRIGHT")
        frames["batt"].append(round(bt[1], 1) if bt and bt[1] is not None else None)
        t_prev = t
        t += 0.1

    scan_out, last_scan = [], -1.0
    for ts, m in scans:
        if ts - last_scan < args.scan_every:
            continue
        last_scan = ts
        tr = last(truth, ts)
        if not tr:
            continue
        x, y, yaw, phi = tr[1], tr[2], tr[3], phi_at(ts)
        zc = 0.055 * abs(math.cos(phi)) + 0.26 * abs(math.sin(phi))
        rng = np.asarray(m.ranges, dtype=float)
        ang = m.angle_min + m.angle_increment * np.arange(len(rng))
        step = max(1, len(rng) // args.beams)
        rng, ang = rng[::step], ang[::step]
        ok = np.isfinite(rng) & (rng > m.range_min) & (rng < min(m.range_max, 12.0))
        lx, ly = rng[ok] * np.cos(ang[ok]), rng[ok] * np.sin(ang[ok])
        # chassis -> world: yaw about z after phi about the chassis x axis (roll flip)
        cy_, sy_ = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(phi), math.sin(phi)
        bx, by, bz = lx, ly * cp, ly * sp
        wx, wy, wz = x + cy_ * bx - sy_ * by, y + sy_ * bx + cy_ * by, zc + bz
        pts = np.round(np.stack([wx, wy, np.clip(wz, -1.0, 3.0)], 1).ravel(), 2).tolist()
        scan_out.append({"t": round(ts - t0, 2), "p": pts})

    map_out, last_map = [], -1e9
    for i, (tm, m) in enumerate(maps):
        if tm - last_map < args.map_every and i != len(maps) - 1:
            continue
        last_map = tm
        info = m.info
        map_out.append({"t": round(tm - t0, 2), "res": info.resolution, "w": info.width, "h": info.height,
                        "ox": round(info.origin.position.x, 3), "oy": round(info.origin.position.y, 3),
                        "png": png(m.data, info.width, info.height)})

    plan_out, last_plan = [], -1.0
    for tp_, pts in plans:
        if tp_ - last_plan < 1.0:
            continue
        last_plan = tp_
        stepp = max(1, len(pts) // 120)
        plan_out.append({"t": round(tp_ - t0, 2),
                         "p": [round(c, 2) for xy in pts[::stepp] + pts[-1:] for c in xy]})

    out = {"meta": {"bag": str(args.bag), "world": world_name, "duration": round(t_end - t0, 1),
                    "flip_duration": flip_s, "wheels": list(wheels),
                    # steering pivot x, y and tyre offset along the axle (rover.yaml)
                    "wheel_geo": [[w["x"], w["y"], w.get("offset", 0.0)] for w in wheels.values()]},
           "world": world_geometry(world_name),
           "frames": frames, "scans": scan_out, "maps": map_out, "plans": plan_out,
           "events": [{"t": round(t - t0, 1), "text": e} for t, e in sorted(events)],
           "flips": [round(t - t0, 2) for t in flips]}
    if args.result:
        res = json.loads(Path(args.result).read_text())
        out["meta"]["result"] = {k: res.get(k) for k in ("scenario", "world", "success", "checks", "source_sha")}
        out["meta"]["result"]["metrics"] = {k: res.get("metrics", {}).get(k) for k in
                                            ("slam_error_m", "distance_m", "duration_s", "contacts", "coverage")}
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(out, separators=(",", ":")))
    print(f"{args.out}: {len(frames['t'])} frames, {len(scan_out)} scans, {len(map_out)} maps, "
          f"{len(plan_out)} plans, {Path(args.out).stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
