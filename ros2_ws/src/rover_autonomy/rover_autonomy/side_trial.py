"""One-shot GOTO experiment. The selector never publishes a motion command."""
import csv
import json
import math
from pathlib import Path
import sys
import time
import uuid

ROOT = Path.home() / "rover-capstone/logs/side_trials"
MODES = ("A", "B")


def put(path, data):
    tmp = path.with_suffix("." + uuid.uuid4().hex)
    tmp.write_text(json.dumps(data, allow_nan=False))
    tmp.replace(path)


def read(path):
    return json.loads(path.read_text()) if path.exists() else {}


def choice(root, session):
    arm = read(root / "next.json")
    if arm.get("session") == session and 0 < arm["until"] - time.monotonic() <= 120:
        return arm.get("mode")
    return None


def station(action, root=ROOT):
    status = read(root / "live.json")
    if not status or not 0 <= time.monotonic() - status["updated"] < 4 or (
            status["boot"] != Path("/proc/sys/kernel/random/boot_id").read_text().strip()):
        return {"error": "A/B manager offline"}
    session = status["session"]
    if action in ("ab_A", "ab_B", "ab_off"):
        if action != "ab_off" and not status["idle"]:
            return {"error": "Finish the current mission first"}
        put(root / "next.json", dict(session=session, mode=action[3:] if action != "ab_off" else None,
                                      until=time.monotonic()+120))
    status["next"] = choice(root, session)
    path = root / (session + ".csv")
    status["rows"] = []
    if path.exists():
        with path.open(newline="") as f:
            status["rows"] = list(csv.DictReader(f))
    return status


class Trials:
    def __init__(self, root=ROOT):
        self.root = root
        root.mkdir(parents=True, exist_ok=True)
        self.session = uuid.uuid4().hex
        self.boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self.run = None
        self.idle = False
        self.heartbeat = -math.inf

    def consume(self, action, pose, target, now):
        # Consume before any mission replacement. Never change a running arm.
        path = self.root / "next.json"
        mode = choice(self.root, self.session)
        path.unlink(missing_ok=True)
        if action != "GOTO" or not self.idle or mode not in MODES or not pose:
            return
        self.idle = False
        self.last = pose
        self.last_at = self.started = self.anchor_at = now
        self.anchor = pose
        self.run = dict(trial=uuid.uuid4().hex[:12], mode=mode, start_ns=str(time.time_ns()),
                        start_x=pose[0], start_y=pose[1], start_yaw=pose[2],
                        goal_x=target[0], goal_y=target[1], goal_yaw=target[2],
                        end="", valid=1, success="", duration_s="", arrival_s="",
                        stalled_s=0., distance_m=0., slides=0, side_waypoints=0, repeats=0,
                        max_gap_s=0., issue="")
        self.previous_avoidance = None
        return mode

    def avoid(self, kind, pose, now):
        if not self.run or not pose:
            return
        self.run[kind] += 1
        if self.previous_avoidance:
            t, p = self.previous_avoidance
            if now-t <= 10 and math.dist(p[:2], pose[:2]) <= .50:
                self.run["repeats"] += 1
        self.previous_avoidance = now, pose

    def sample(self, pose, now):
        r = self.run
        gap = now-self.last_at
        r["max_gap_s"] = max(r["max_gap_s"], gap)
        if pose is None or gap > 1.5:
            r.update(valid=0, issue="missing pose or sampling gap")
        if pose is None:
            return
        step = math.dist(pose[:2], self.last[:2])
        if step > .45:
            r.update(valid=0, issue="pose jump")
        if step >= .005:
            r["distance_m"] += step
            self.last = pose
        # Count the whole stationary interval once it reaches two seconds.
        if math.dist(self.anchor[:2], pose[:2]) >= .04:
            self.anchor, self.anchor_at = pose, now
        elif now-self.anchor_at >= 2.:
            r["stalled_s"] += gap if self.last_at-self.anchor_at >= 2. else now-self.anchor_at
        self.last_at = now

    def finish(self, state, now):
        r = self.run
        if not r:
            return
        r.update(end=state, duration_s=now-self.started)
        if state in ("DONE", "FAILED"):
            r["success"] = int(state == "DONE")
            if state == "DONE":
                r["arrival_s"] = r["duration_s"]
        else:
            r.update(valid=0, issue="interrupted")
        row = {k:round(v, 4) if isinstance(v, float) else v for k,v in r.items()}
        path = self.root / (self.session + ".csv")
        with path.open("a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(row))
            if not f.tell():
                writer.writeheader()
            writer.writerow(row)
        self.run = None
        return row

    def tick(self, state, pose, now, invalid=False):
        if self.run:
            self.sample(pose, now)
            if invalid or state != "GOTO":
                self.finish("INVALID" if invalid else state, now)
        idle = state in ("IDLE", "DONE", "FAILED") and not invalid
        if now-self.heartbeat >= 1. or idle != self.idle:
            put(self.root / "live.json", dict(updated=now, idle=idle, session=self.session,
                boot=self.boot, running=self.run and self.run["mode"], state=state))
            self.heartbeat = now
        self.idle = idle


if __name__ == "__main__":
    print(json.dumps(station(sys.argv[1])))
