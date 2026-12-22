"""Measure CPU of a running Linux rover service without ROS observers."""
import argparse
from collections import defaultdict
import csv
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "jetson"))
from jetson_profile import _process_name


def service_cgroup(unit, root=Path("/sys/fs/cgroup")):
    result = subprocess.run(["systemctl", "show", "--property=ControlGroup", "--value", unit],
                            capture_output=True, text=True, check=False)
    group = result.stdout.strip()
    if result.returncode or not group.startswith("/") or group == "/":
        raise RuntimeError(f"No active cgroup for {unit}. Use --ros-only for a standalone stack.")
    group = group.lstrip("/")
    if (root / group / "cpu.stat").is_file() and (root / "cgroup.controllers").is_file():
        return root / group
    for mount in ("cpu,cpuacct", "cpuacct,cpu", "cpuacct"):
        candidate = root / mount / group
        if (candidate / "cpuacct.usage").is_file():
            return candidate
    raise RuntimeError(f"CPU accounting for {unit} is unavailable under {root}")


def group_cpu_seconds(group):
    accounting = group / "cpuacct.usage"
    if accounting.is_file():
        return int(accounting.read_text()) / 1e9
    for line in (group / "cpu.stat").read_text().splitlines():
        key, value = line.split()
        if key == "usage_usec":
            return int(value) / 1e6
    raise RuntimeError(f"No CPU usage counter in {group}")


def process_name(argv, pid):
    # Companion names are positional arguments before the launch ROS arguments.
    for i, arg in enumerate(argv):
        if arg == "--ros-args":
            break
        if Path(arg).name == "companion_nodes":
            names = []
            for name in argv[i+1:]:
                if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name):
                    break
                names.append(name)
            return "+".join(names) or "companion_nodes"
    if any(Path(arg).name == "ros2" and argv[i+1:i+2] == ["launch"]
           for i, arg in enumerate(argv[:2])):
        return "ros2_launch"
    return _process_name(argv, pid)


def process_snapshot(group, proc=Path("/proc")):
    if group is None:
        folders = proc.glob("[0-9]*")
    else:
        pids = set()
        for members in group.rglob("cgroup.procs"):
            try:
                pids.update(members.read_text().split())
            except FileNotFoundError:
                if members.parent == group:
                    raise  # the service stopped during sampling
        folders = (proc / pid for pid in pids)
    found, encoders = {}, {}
    for folder in folders:
        try:
            pid = int(folder.name)
            argv = (folder / "cmdline").read_bytes().decode(errors="replace").split("\0")
        except (OSError, ValueError):
            continue
        name = process_name(argv, pid)
        program = Path(argv[0]).name
        if group is None and not name and program != "ffmpeg":
            continue
        try:
            # comm can contain spaces and parentheses. Fields start at stat field 3.
            head, tail = (folder / "stat").read_text().rsplit(")", 1)
            fields = tail.split()
            key = pid, int(fields[19])
            ticks = int(fields[11]) + int(fields[12])
            if group is None and program == "ffmpeg":
                encoders[key] = int(fields[1]), ticks
            else:
                found[key] = name or program or head.split("(", 1)[1], ticks
        except (OSError, ValueError, IndexError):
            continue  # the process exited or /proc restricted access
    video = {pid for (pid, _), (name, _) in found.items() if name == "video_link"}
    for key, (parent, ticks) in encoders.items():
        if parent in video:
            found[key] = "video_link", ticks
    return found


def measure(seconds, out, excluded, group):
    hz = os.sysconf("SC_CLK_TCK")
    previous = process_snapshot(group)
    group_start = group_cpu_seconds(group) if group is not None else None
    start = before = time.monotonic()
    ticks_by_pid = defaultdict(int)
    names = {}
    while before - start < seconds:
        time.sleep(min(1., seconds - (before - start)))
        current = process_snapshot(group)
        group_end = group_cpu_seconds(group) if group is not None else None
        before = time.monotonic()
        for key, (name, ticks) in current.items():
            if key in previous and ticks >= previous[key][1]:
                ticks_by_pid[key] += ticks - previous[key][1]
                names[key] = name
        previous = current
    if not ticks_by_pid and group is None:
        raise RuntimeError("No matching processes had two readable /proc samples")

    measured = before - start
    cpu_by_name, pids_by_name = defaultdict(float), defaultdict(int)
    details = []
    for key, ticks in sorted(ticks_by_pid.items(), key=lambda item: (-item[1], item[0])):
        name, cpu = names[key], ticks / hz
        if name not in excluded:
            cpu_by_name[name] += cpu
            pids_by_name[name] += 1
            details.append((name, 1, cpu, *key))
    rows = [(name, pids_by_name[name], cpu, "", "") for name, cpu in
            sorted(cpu_by_name.items(), key=lambda item: (-item[1], item[0]))]
    displayed = sum(cpu_by_name.values())
    if group is not None:
        if group_end < group_start:
            raise RuntimeError("Service CPU counter reset during sampling")
        if excluded:
            rows.append(("SUBTOTAL", len(details), displayed, "", ""))
        rows.append(("TOTAL", len(ticks_by_pid), group_end - group_start, "", ""))
    else:
        rows.append(("TOTAL", len(details), displayed, "", ""))
    width = max(30, *(len(row[0]) for row in rows))
    with out.open("x", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("process", "pid_count", "cpu_seconds", "wall_seconds", "cpu_pct_one_core", "cores",
                         "pid", "start_ticks"))
        if group is not None:
            print(f"Service cgroup {group}")
        print(f"{'Process':{width}} {'PID':>7} {'PIDs':>6} {'CPU %':>9} {'Cores':>8}")
        for name, count, cpu, pid, start_ticks in rows + details:
            cores = cpu / measured
            writer.writerow((name, count, f"{cpu:.4f}", f"{measured:.4f}", f"{100*cores:.2f}",
                             f"{cores:.4f}", pid, start_ticks))
            print(f"{name:{width}} {pid:>7} {count:6d} {100*cores:9.2f} {cores:8.4f}")
    print(f"{measured:.2f} s sampled. CSV saved to {out}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=60.)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--service", default="rover-capstone.service", help="systemd unit to measure")
    parser.add_argument("--ros-only", action="store_true", help="sample ROS processes in a standalone PID namespace")
    parser.add_argument("--exclude", action="append", default=[], metavar="PROCESS",
                        help="omit this group from the process table and subtotal (repeatable)")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("seconds must be positive and finite")
    if not Path("/proc/self/stat").is_file():
        parser.error("Linux /proc is required")
    excluded = set(args.exclude)
    try:
        group = None if args.ros_only else service_cgroup(args.service)
        if args.ros_only:
            excluded.update(("rover_compute_observer", "ros2_topic_hz_observer"))
        measure(args.seconds, args.out, excluded, group)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
