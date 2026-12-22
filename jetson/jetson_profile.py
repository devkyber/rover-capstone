"""Observe one running ROS stack on Linux, without sending a motion command."""
import argparse
from collections import Counter, defaultdict
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time
from jetson_hz import TopicHz


TOPICS = {
    "/scan": "sensor_msgs/msg/LaserScan",
    "/imu/mpu/data_raw": "sensor_msgs/msg/Imu",
    "/camera/camera/depth/camera_info": "sensor_msgs/msg/CameraInfo",
    "/depth/guard": "sensor_msgs/msg/PointCloud2",
    "/odometry/local": "nav_msgs/msg/Odometry",
    "/local_costmap/costmap": "nav_msgs/msg/OccupancyGrid",
    "/cmd_vel_nav": "geometry_msgs/msg/Twist",
    "/cmd_vel/nav": "geometry_msgs/msg/Twist",
}


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[max(0, math.ceil(fraction*len(ordered))-1)]


class Rate:
    def __init__(self):
        self.first = self.last = None
        self.gaps = []
        self.seconds = Counter()

    def observe(self, t):
        self.seconds[int(t)] += 1
        if self.first is None:
            self.first = t
        else:
            self.gaps.append(t-self.last)
        self.last = t

    def summary(self, duration):
        count = sum(self.seconds.values())
        since = self.last-self.first if self.gaps else 0.
        return {"samples": count, "arrival_hz": round(len(self.gaps)/since, 3) if since > 0 else None,
                "samples_per_window_s": round(count/duration, 3) if count and duration > 0 else None,
                "first_arrival_s": self.first, "last_arrival_s": self.last,
                "gap_p95_ms": round(1000*percentile(self.gaps, .95), 3) if self.gaps else None,
                "gap_max_ms": round(1000*max(self.gaps), 3) if self.gaps else None}


def _process_name(argv, pid):
    if pid == os.getpid():
        return "rover_compute_observer"
    for i, arg in enumerate(argv[:2]):
        program = Path(arg).name
        if program == "ros2" and argv[i+1:i+3] == ["bag", "record"]:
            return "ros2_bag_record"
        if program == "ros2" and argv[i+1:i+3] == ["topic", "hz"]:
            return "ros2_topic_hz_observer"
    remap = next((arg[8:] for arg in argv if arg.startswith("__node:=")), None)
    if remap:
        return remap
    program = next((p for p in argv[:2] if "/lib/" in p and
                    ("/ros/" in p or "/install/" in p)), None)
    return Path(program).name if program else None


def process_snapshot(proc=Path("/proc")):
    """Return cumulative user+system ticks keyed by (pid,starttime), keeping command arguments private."""
    found, encoders = {}, {}
    for folder in proc.glob("[0-9]*"):
        try:
            argv = (folder/"cmdline").read_bytes().decode(errors="replace").split("\0")
            pid = int(folder.name)
            node = _process_name(argv, pid)
            encoder = Path(argv[0]).name == "ffmpeg"
            if not node and not encoder:
                continue
            # comm (field 2) can contain spaces and parentheses.
            fields = (folder/"stat").read_text().rsplit(")", 1)[1].split()
            affinity = next((line.split()[-1] for line in (folder/"status").read_text().splitlines()
                             if line.startswith("Cpus_allowed_list:")), "")
            key = pid, int(fields[19])
            stats = int(fields[11])+int(fields[12]), int(fields[16]), int(fields[36]), int(fields[21]), affinity
            if node:
                found[key] = (node, *stats)
            elif encoder:
                encoders[key] = int(fields[1]), stats  # PPID
        except (OSError, ValueError, IndexError):
            continue  # process exited or /proc is restricted
    video = {pid for (pid, _), stats in found.items() if stats[0] == "video_link"}
    for key, (parent, stats) in encoders.items():
        if parent in video:
            found[key] = ("video_link", *stats)
    return found


def cpu_rows(previous, current, elapsed, hz, page_size):
    for key, (name, ticks, nice, core, rss, affinity) in current.items():
        if key not in previous or elapsed <= 0:
            continue
        delta = ticks-previous[key][1]
        if delta >= 0:
            yield (name, *key, 100.*delta/(hz*elapsed), rss*page_size/1048576, nice, core, affinity)


def tegra_fields(line):
    def match(pattern, kind=float):
        value = re.search(pattern, line)
        return kind(value[1]) if value else None
    temperatures = [float(x) for x in re.findall(r"\b[\w-]+@(-?[\d.]+)C\b", line)]
    return {"ram_used_mb": match(r"\bRAM (\d+)/\d+MB", int),
            "gpu_pct": match(r"\bGR3D_FREQ\s+(\d+)%", int),
            "max_temperature_c": max(temperatures, default=None),
            "input_power_mw": match(r"\b(?:VDD_IN|POM_5V_IN)\s+(\d+)(?:mW)?/", int)}


class Tegrastats:
    def __init__(self, file, interval=1000):
        self.values = defaultdict(list)
        self.lines = 0
        self.error = None
        self.proc = self.thread = None
        try:
            self.proc = subprocess.Popen(["tegrastats", "--interval", str(interval)], stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, text=True, errors="replace")
        except OSError as exc:
            self.error = str(exc)
            return

        def read():
            for line in self.proc.stdout:
                file.write(f"{time.time_ns()}\t{line}")
                file.flush()
                fields = tegra_fields(line)
                if any(v is not None for v in fields.values()):
                    self.lines += 1
                    for key, value in fields.items():
                        if value is not None:
                            self.values[key].append(value)
        self.thread = threading.Thread(target=read, daemon=True)
        self.thread.start()

    def close(self):
        if self.proc:
            if self.proc.poll() is None:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait()
            self.thread.join()
            self.proc.stdout.close()
            if not self.lines:
                self.error = f"no telemetry samples; inspect tegrastats.log (exit {self.proc.returncode})"
        return {"samples": self.lines, "unavailable": self.error,
                "peak": {key: max(vals) for key, vals in self.values.items()}}


class RosWatch:
    def __init__(self, controller_hz):
        self.rates = {topic: Rate() for topic in TOPICS}
        self.feedback = Rate()
        self.misses = []
        self.counters = []
        self.start = None
        self.node = self.ros = None
        self.error = None
        self.controller_hz = controller_hz
        try:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from rclpy.signals import SignalHandlerOptions
            from rcl_interfaces.msg import Log
            from rosidl_runtime_py.utilities import get_message
            from std_msgs.msg import String
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            self.ros = rclpy
            self.node = rclpy.create_node("rover_compute_observer", enable_rosout=False,
                                          start_parameter_services=False)

            def callback(rate):
                def receive(_):
                    if self.start is not None:
                        rate.observe(time.monotonic()-self.start)
                return receive

            for topic, type_name in TOPICS.items():
                self.node.create_subscription(get_message(type_name), topic, callback(self.rates[topic]),
                                              qos_profile_sensor_data, raw=True)
            try:
                from nav2_msgs.action import FollowPath
            except ImportError:
                pass  # A drive-only workspace can still measure the sensor streams.
            else:
                self.node.create_subscription(FollowPath.Impl.FeedbackMessage, "/follow_path/_action/feedback",
                                              callback(self.feedback), qos_profile_sensor_data, raw=True)
            self.node.create_subscription(Log, "/rosout", self.on_log, 100)
            for topic, key in (("/imu/mpu/status", "fifo_overflows"), ("/rover/lidar_status", "crc_errors")):
                self.node.create_subscription(String, topic, self.counter_callback(topic, key), qos_profile_sensor_data)
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"
            self.close()

    def counter_callback(self, topic, key):
        def receive(msg):
            if self.start is not None:
                try:
                    value = json.loads(msg.data).get(key)
                except (ValueError, AttributeError):
                    return
                if type(value) is int:
                    self.counters.append({"unix_ns": time.time_ns(), "topic": topic, "counter": key, "value": value})
        return receive

    def on_log(self, msg):
        if (self.start is not None and msg.name.rsplit(".", 1)[-1].rsplit("/", 1)[-1] == "controller_server"
                and "Control loop missed its desired rate" in msg.msg):
            self.misses.append({"unix_ns": time.time_ns(), "message": msg.msg})

    def step(self, seconds):
        if self.node:
            try:
                self.ros.spin_once(self.node, timeout_sec=seconds)
            except Exception as exc:
                self.error = f"{type(exc).__name__}: {exc}"
                self.close()
        else:
            time.sleep(seconds)

    def summary(self, duration):
        controller_seen = False
        if self.node:
            controller_seen = any(info.node_name == "controller_server"
                                  for info in self.node.get_publishers_info_by_topic("/rosout"))
        active = sum(self.feedback.seconds.values())
        result = {"ros_error": self.error, "topics": {t: r.summary(duration) for t,r in self.rates.items()},
                  "follow_path_feedback": active, "controller_rosout_discovered": controller_seen,
                  "controller_loop_warning_count": len(self.misses) if self.misses or (controller_seen and active) else None,
                  "control_loop_warnings": self.misses, "sensor_counters": self.counters}
        if self.controller_hz:
            result["cmd_vel_nav_arrival_gaps_over_1_5_periods"] = (
                sum(gap > 1.5/self.controller_hz for gap in self.rates["/cmd_vel_nav"].gaps)
                if self.rates["/cmd_vel_nav"].gaps else None)
        return result

    def close(self):
        if self.node:
            self.node.destroy_node()
            self.node = None
        if self.ros and self.ros.ok():
            self.ros.shutdown()


def sample_cpu(file, stopped, per_pid, errors):
    """Sample /proc off the ROS executor thread to avoid introducing callback gaps."""
    writer = csv.writer(file)
    writer.writerow(["unix_ns","process","pid","start_ticks","cpu_pct_one_core","rss_mib","nice","last_cpu","affinity"])
    try:
        ticks = os.sysconf("SC_CLK_TCK")
        page = os.sysconf("SC_PAGE_SIZE")
        previous = process_snapshot()
        before = time.monotonic()
        while True:
            done = stopped.wait(1.)
            current = process_snapshot()
            now = time.monotonic()
            for row in cpu_rows(previous, current, now-before, ticks, page):
                writer.writerow((time.time_ns(), *row))
                per_pid[row[:3]].append((row[3], row[4], now-before))
            file.flush()
            if done:
                break
            previous, before = current, now
    except (AttributeError, ValueError, OSError) as exc:
        errors.append(str(exc))


def profile(seconds, out, controller_hz):
    out.mkdir(parents=True, exist_ok=True)
    # Open exclusively: preserve previous captures, including interrupted ones.
    with (out/"cpu.csv").open("x", newline="") as cpu, (out/"tegrastats.log").open("x") as raw, \
            (out/"topic_hz.log").open("x") as hz_log:
        stopped = threading.Event()
        handlers = {sig: signal.signal(sig, lambda *_: stopped.set()) for sig in (signal.SIGINT, signal.SIGTERM)}
        ros = RosWatch(controller_hz)
        chip = cpu_thread = cli = None
        cpu_stop, cpu_errors = threading.Event(), []
        per_pid = defaultdict(list)
        try:
            until = time.monotonic()+2.
            while ros.node and time.monotonic() < until and not stopped.is_set():
                ros.step(.05)
            chip = Tegrastats(raw)
            cli = TopicHz(hz_log)
            cpu_thread = threading.Thread(target=sample_cpu, args=(cpu, cpu_stop, per_pid, cpu_errors))
            cpu_thread.start()
            ros.start = start = time.monotonic()
            started_ns = time.time_ns()
            while not stopped.is_set():
                now = time.monotonic()
                if now-start >= seconds:
                    break
                ros.step(min(.05, max(0., start+seconds-now)))
            duration = time.monotonic()-start
            result = ros.summary(duration)
            result.update(start_utc_ns=started_ns, measured_s=round(duration,3), interrupted=stopped.is_set())
        finally:
            cpu_stop.set()
            if cpu_thread:
                cpu_thread.join()
            try:
                cli_rates = cli.close() if cli else {}
            finally:
                try:
                    telemetry = chip.close() if chip else {}
                finally:
                    ros.close()
                    for sig, handler in handlers.items():
                        signal.signal(sig, handler)
        result["tegrastats"] = telemetry
        result["ros2_topic_hz"] = cli_rates
        result["cpu_unavailable"] = cpu_errors or None
    rows = []
    for (name, pid, start_ticks), values in per_pid.items():
        pct, ram, dt = zip(*values)
        rows.append({"process": name, "pid": pid, "start_ticks": start_ticks,
                     "avg_cpu_pct": round(sum(p*d for p,d in zip(pct,dt))/sum(dt),2),
                     "p95_cpu_pct": round(percentile(pct,.95),2), "peak_rss_mib": round(max(ram),2)})
    result["processes"] = sorted(rows, key=lambda row: -row["avg_cpu_pct"])
    with (out/"topic_counts.csv").open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["second_from_start", *TOPICS])
        for i in range(math.ceil(duration)):
            writer.writerow([i, *[ros.rates[t].seconds[i] for t in TOPICS]])
    with (out/"summary.json").open("x", encoding="utf-8") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")
    print("Process                         PID   CPU mean%    p95%   peak MiB")
    for row in result["processes"]:
        print("{process:30} {pid:5d} {avg_cpu_pct:10.2f} {p95_cpu_pct:7.2f} {peak_rss_mib:10.2f}".format(**row))
    if not rows:
        print("No ROS process had two readable /proc samples")
    print("\nTopic                                    samples   arrival Hz    max gap ms")
    for topic, stats in result["topics"].items():
        hz, gap = stats["arrival_hz"], stats["gap_max_ms"]
        print(f"{topic:40} {stats['samples']:7} {hz if hz is not None else 'n/a':>12} {gap if gap is not None else 'n/a':>13}")
    print("Nav2 controller loop warnings:", result["controller_loop_warning_count"])
    print("ros2 topic hz (last observed window):", cli_rates.get("latest_observed_hz"))
    if cli_rates.get("unavailable"):
        print("ros2 topic hz unavailable:", cli_rates["unavailable"])
    print("Tegrastats:", telemetry)
    if ros.error:
        print("ROS observer unavailable:", ros.error)
    print(out/"summary.json")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", "--duration", type=float, default=300.)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--controller-hz", type=float, help="report raw command arrival gaps >1.5 periods at this rate")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or (args.controller_hz is not None and
            (not math.isfinite(args.controller_hz) or args.controller_hz <= 0)):
        parser.error("duration and controller frequency must be positive and finite")
    path = args.out or Path("logs/jetson-profile") / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    profile(args.seconds, path, args.controller_hz)
