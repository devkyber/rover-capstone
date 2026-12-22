"""Station final capture. Isolated from run_recorder and all motion commands."""
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
import uuid

HERE = Path(__file__).resolve().parent
ROOT = Path.home() / "rover-capstone/logs/one"
STATE = HERE / "state.json"
UNIT = "rover-final-capture"
ACTIVE = ("starting", "recording", "saving")
RGB = "/camera/camera/color/image_raw"
DEPTH = "/camera/camera/depth/image_rect_raw"
EXTRINSICS = "/camera/camera/extrinsics/depth_to_color"
SCOUT = ("/scout/raw", "/scout/status", "/scout/result")
CAMERA = (RGB, DEPTH, EXTRINSICS, "/camera/camera/depth/camera_info",
          "/camera/camera/color/camera_info", "/tf_static")
REQUIRED = CAMERA + SCOUT[:2]


def link_navigation(folder, recorder):
    """The default recorder uses one unsplit MCAP. Pin its inode through close."""
    session = (ROOT / recorder["run_id"]).resolve()
    if (session.parent != ROOT.resolve() or session.name != recorder["run_id"]
            or session != Path(recorder["session_dir"]).resolve()
            or not recorder.get("active") or recorder.get("status") != "recording"):
        raise RuntimeError("Check main navigation recorder")
    bag = session / "bag" / "bag_0.mcap"
    if bag.resolve() != bag or not bag.is_file() or not bag.stat().st_size:
        raise RuntimeError("Navigation MCAP unavailable")
    target = folder / "navigation.mcap"
    os.link(bag, target)
    return target


class LoadMonitor:
    """Observe telemetry only. Shed FINAL REC on sustained overload."""
    def __init__(self):
        self.seen = {}
        self.cpu = self.age = self.since = None
        self.gap = 0.

    def update(self, key, value, now):
        if key == "drive":
            self.gap = max(self.gap, now - self.seen.get(key, now))
        elif key == "cpu":
            cores = [v for v in value["cpu_pct_by_core"].values() if v is not None]
            self.cpu = round(sum(cores) / len(cores), 1) if cores else None
        elif key == "depth":
            self.age = value.get("age_s")
        self.seen[key] = now

    def check(self, now):
        # Drive publishes at 5 Hz and perception/platform reports at 1 Hz.
        # A transient spike alone must not end a take.
        late = (now - self.seen.get("drive", -100) > .65 or
                now - self.seen.get("depth", -100) > 2.5 or
                self.age is None or self.age > .65)
        saturated = (self.cpu is not None and self.cpu >= 95
                     and now - self.seen["cpu"] < 2.5)
        if not (late or saturated):
            self.since = None
            return ""
        if self.since is None:
            self.since = now
        if now - self.since >= 4:
            return "FINAL REC stopped: " + ("drive/depth delay" if late else "high CPU")
        return "Load high"

    def settled(self, now):
        return (self.since is None and self.cpu is not None and self.cpu < 90
                and self.age is not None and self.age <= .35
                and now - self.seen.get("cpu", -100) < 2
                and now - self.seen.get("depth", -100) < 2
                and now - self.seen.get("drive", -100) < .4)


def free():
    return round(shutil.disk_usage(ROOT).free / 1e9, 2)


def write(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n")
    tmp.replace(path)


def quality(data):
    warnings = data.setdefault("warnings", [])
    if data.get("skipped") and "mp4_preroll" not in data and "MP4 frames skipped" not in warnings:
        warnings.append("MP4 frames skipped")
    if (data.get("scout_gap") or data.get("scout_ok") is False) and "Scout gap" not in warnings:
        warnings.append("Scout gap")
    if warnings:
        data["phase"] = "check"


def save_edit(owned, folder, data):
    # The camera writes fragmented MP4 with implicit trun offsets. Some
    # decoders stop at frame 1. Repackage the encoded stream without encoding.
    target = folder / "edit" / "RGB.mp4"
    original = target.with_name("RGB.fragmented.mp4")
    try:
        os.link(owned, original)
    except OSError:
        shutil.copyfile(owned, original)
    tmp = target.with_name("RGB.tmp.mp4")
    try:
        subprocess.run(["nice", "-n", "16", "gst-launch-1.0", "-q", "filesrc",
                        "location=" + str(original), "!", "qtdemux", "!", "mp4mux",
                        "!", "filesink", "location=" + str(tmp)],
                       timeout=30, check=True)
        if tmp.stat().st_size < .95 * original.stat().st_size:
            raise OSError("short remux")
        tmp.replace(target)
    except (OSError, subprocess.SubprocessError):
        tmp.unlink(missing_ok=True)
        os.link(original, target)
        data["warnings"].append("MP4 remux failed, use fragmented original")
    data["video_bytes"] = target.stat().st_size


def status():
    data = json.loads(STATE.read_text()) if STATE.exists() else {"phase": "idle"}
    if data["phase"] in ACTIVE and time.time() - STATE.stat().st_mtime > 15:
        if subprocess.run(["systemctl", "--user", "is-active", "--quiet", UNIT]).returncode:
            data.update(phase="error", error="Recording process ended unexpectedly, check files")
    if data["phase"] in ("saved", "check"):
        quality(data)
    data["free_gb"] = free()
    return data


def request(action, token=""):
    import fcntl
    ROOT.mkdir(parents=True, exist_ok=True)
    if action == "status":
        return status()
    with (HERE / ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        data = status()
        if action == "stop":
            if data.get("token") != token or not re.fullmatch("[0-9a-f]{32}", token):
                raise ValueError("Session changed")
            if data["phase"] in ACTIVE:
                (HERE / ("stop-" + token)).touch()
                data["phase"] = "saving"
            return data
        if action != "start":
            raise ValueError("Invalid command")
        if data["phase"] in ACTIVE:
            return data
        if free() < 25:
            raise ValueError("Need 25 GB free on Jetson")
        token = uuid.uuid4().hex
        data = dict(token=token, phase="starting", free_gb=free())
        write(STATE, data)
        try:
            subprocess.run(["systemd-run", "--user", "--collect", "--unit", UNIT,
                            "-p", "KillMode=mixed", "-p", "TimeoutStopSec=45s",
                            "/bin/bash", "-c",
                            'set -e; export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; '
                            'source /opt/ros/humble/setup.bash; '
                            'source /opt/rover-one/rover-releases/current/src/ros2_ws/install/setup.bash; '
                            'field=$(systemctl --user show rover-long-run -p WorkingDirectory --value); '
                            'test -f "$field/field_transport.xml"; '
                            'export FASTRTPS_DEFAULT_PROFILES_FILE="$field/field_transport.xml"; '
                            'exec python3 "$1" worker "$2"', "final", str(Path(__file__).resolve()), token],
                           check=True, timeout=8)
        except Exception:
            data.update(phase="error", error="Jetson recorder did not start")
            write(STATE, data)
        return data


def inspect_bag(folder, data):
    import yaml
    info = yaml.safe_load((folder / "raw/metadata.yaml").read_text())["rosbag2_bagfile_information"]
    counts = {t["topic_metadata"]["name"]: t["message_count"] for t in info["topics_with_message_count"]}
    duration = info["duration"]["nanoseconds"] / 1e9
    first = info["starting_time"]["nanoseconds_since_epoch"]
    data.update(duration=round(duration, 2), start_ns=str(first),
                end_ns=str(first + info["duration"]["nanoseconds"]),
                frames=[counts.get(k, 0) for k in (RGB, DEPTH)], scout_raw=counts.get(SCOUT[0], 0))
    data["warnings"].extend("missing " + k for k in REQUIRED if not counts.get(k))
    for topic in (RGB, DEPTH):
        if counts.get(topic, 0) < duration * 13.5:
            data["warnings"].append("low frame count " + topic)
    write(folder / "counts.json", counts)


def capture(data):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    import yaml

    stop = HERE / ("stop-" + data["token"])
    rclpy.init()
    signal.signal(signal.SIGTERM, lambda *_: stop.touch())
    node = rclpy.create_node("station_final_capture")
    video = {}
    seen = {}
    recorder = {}
    monitor = LoadMonitor()
    def nav_status(msg):
        recorder.clear()
        recorder.update(json.loads(msg.data))
        seen["nav"] = time.monotonic()

    node.create_subscription(String, "/rover/recorder/status", nav_status, qos_profile_sensor_data)
    for name, key in (("drive", "drive"), ("platform", "cpu"), ("depth", "depth")):
        node.create_subscription(String, "/rover/" + name + "_status",
            lambda msg, key=key: monitor.update(key, json.loads(msg.data), time.monotonic()),
            qos_profile_sensor_data)
    def receive(msg):
        video.clear()
        video.update(json.loads(msg.data).get("recording") or {})
        seen["video"] = time.monotonic()

    node.create_subscription(String, "/rover/video_status", receive, qos_profile_sensor_data)
    def scout(_):
        now = time.monotonic()
        if data.get("phase") == "recording" and now - seen.get("scout", now) > 1:
            data["scout_gap"] = True
        seen["scout"] = now
    node.create_subscription(String, SCOUT[0], scout, qos_profile_sensor_data)
    cmd = node.create_publisher(String, "/rover/video/command", 10)

    def wait(predicate, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if predicate():
                return True
        return False

    def video_cmd(action):
        cmd.publish(String(data=json.dumps({"action": action})))

    if not wait(lambda: video and recorder.get("status") == "recording" and
                cmd.get_subscription_count() > 0 and
                all(node.count_publishers(t) for t in (RGB, DEPTH)), 7):
        raise RuntimeError("Check navigation log, RGB, depth and video link")
    if not video.get("available") or video.get("requested") or video["status"] == "saving":
        raise RuntimeError("MP4 unavailable or already in use")
    if stop.exists():
        stop.unlink()
        data.update(phase="idle")
        return
    number = 1 + max((int(p.name.rsplit("_", 1)[1]) for p in ROOT.glob("final_depth_*")
                      if p.name.rsplit("_", 1)[1].isdigit()), default=0)
    folder = ROOT / f"final_depth_{number:02d}"
    folder.mkdir()
    (folder / "edit").mkdir()
    data.update(name=folder.name, path=str(folder), warnings=[],
                release=Path(os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"]).parent.name)
    write(STATE, data)
    nav = link_navigation(folder, recorder)
    data.update(nav_run=recorder["run_id"], navigation=nav.name,
                navigation_scope="Full run. Index closes with main log. Select start_ns through end_ns.")
    topics = CAMERA + SCOUT
    qos = {k: dict(history="keep_last", depth=3, reliability="best_effort",
                   durability="volatile") for k in topics if k not in (EXTRINSICS, "/tf_static")}
    for k in (EXTRINSICS, "/tf_static"):
        qos[k] = dict(history="keep_last", depth=100, reliability="reliable",
                      durability="transient_local")
    profile = folder / "qos.yaml"
    profile.write_text(yaml.safe_dump(qos))
    log = folder / "capture.log"
    with log.open("w") as out:
        proc = subprocess.Popen(["nice", "-n", "8", "ros2", "bag", "record", "-s", "mcap",
                                 "--max-cache-size", "67108864", "--qos-profile-overrides-path",
                                 str(profile), "-o", str(folder / "raw"), *topics],
                                stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
    owned = None
    asked = False
    try:
        if not wait(lambda: proc.poll() is not None or all(
                any(s.node_name.startswith("rosbag2_recorder") and s.qos_profile.reliability.name == "BEST_EFFORT"
                    for s in node.get_subscriptions_info_by_topic(t)) for t in (RGB, DEPTH)), 12
                ) or proc.poll() is not None:
            raise RuntimeError("RGB-D recorder unavailable, inspect capture.log")
        if stop.exists() or video.get("requested") or video.get("status") == "saving":
            raise RuntimeError("Cancelled or MP4 busy")
        video_cmd("start")
        asked = True
        if not wait(lambda: video.get("requested") and video.get("file"), 7):
            raise RuntimeError("MP4 start unconfirmed")
        owned = Path(video["directory"]) / video["file"]
        start = time.monotonic()
        data.update(mp4=owned.name, video_ack_ns=str(time.time_ns()))
        stable_since = None
        last_growth = start
        nav_growth = start
        nav_size = nav.stat().st_size
        monitor.gap = 0.
        size = 0
        while not stop.exists():
            now = time.monotonic()
            if proc.poll() is not None:
                raise RuntimeError("MCAP exited early")
            current = sum(f.stat().st_size for f in (folder / "raw").glob("*.mcap"))
            if current > size:
                last_growth = now
                size = current
            if now - last_growth > 8:
                raise RuntimeError("MCAP stopped growing")
            if nav.stat().st_size > nav_size:
                nav_size = nav.stat().st_size
                nav_growth = now
            if (now - nav_growth > 15 or now - seen["nav"] > 5
                    or not recorder.get("active") or recorder.get("run_id") != data["nav_run"]):
                data["warnings"].append("Navigation log changed or stalled")
                break
            load = monitor.check(now)
            data.update(cpu_pct=monitor.cpu, depth_age_s=monitor.age,
                        drive_max_gap_ms=round(1000 * monitor.gap), load=load)
            with (folder / "timing.jsonl").open("a") as timing:
                timing.write(json.dumps([time.time_ns(), monitor.cpu, monitor.age,
                                         data["drive_max_gap_ms"], load]) + "\n")
            if load.startswith("FINAL REC stopped"):
                data["warnings"].append(load)
                break
            good = (video.get("requested") and video.get("file") == owned.name and
                    now - seen["video"] < 4 and video.get("synced_bytes", 0) > 0)
            # Raw capture already runs. Only show REC after DDS startup
            # settles and the first MP4 fragment is actually on disk.
            if data["phase"] == "starting":
                if not (size and good and monitor.settled(now)):
                    stable_since = None
                elif stable_since is None:
                    stable_since = now
                elif now - stable_since >= 1.5:
                    data.update(phase="recording", ready_ns=str(time.time_ns()))
                if data["phase"] == "starting" and now - start > 15:
                    data["warnings"].append("Startup did not settle, check video and load")
                    break
            data.update(seconds=int(now - start), mb=round(size / 1e6, 1), free_gb=free(),
                        video_ok=bool(good), scout_ok=now - seen.get("scout", -100) < 1)
            if now - start > 1 and not data["scout_ok"]:
                data["scout_gap"] = True
            write(STATE, data)
            if data["free_gb"] < 10:
                data["warnings"].append("Low disk, stopped automatically")
                break
            wait(stop.exists, .8)
    finally:
        data["phase"] = "saving"
        write(STATE, data)
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        if asked and not owned:
            if wait(lambda: video.get("requested") and video.get("file"), 2):
                owned = Path(video["directory"]) / video["file"]
        if owned and video.get("requested") and owned == Path(video["directory"]) / video["file"]:
            video_cmd("stop")
            wait(lambda: not video.get("requested") and video.get("status") in ("saved", "error"), 10)
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)
            data["warnings"].append("MCAP close timeout")
        if (owned and video.get("status") == "saved" and video.get("file") == owned.name
                and owned.is_file() and owned.stat().st_size):
            save_edit(owned, folder, data)
            # VideoFile.write counts frames discarded before the first IDR only.
            data.update(skipped=video.get("skipped", 0), mp4_preroll=video.get("skipped", 0))
        else:
            data["warnings"].append("MP4 save unconfirmed")
        stop.unlink(missing_ok=True)
        node.destroy_node()
        rclpy.shutdown()
    inspect_bag(folder, data)
    data.update(phase="saved")
    quality(data)


def worker(token):
    data = status()
    if data.get("token") != token:
        return
    try:
        capture(data)
    except Exception as exc:
        data.update(phase="error", error=str(exc)[:220])
    write(STATE, data)
    if data.get("path"):
        write(Path(data["path"]) / "final_capture.json", data)


if __name__ == "__main__":
    if sys.argv[1] == "worker":
        worker(sys.argv[2])
    elif sys.argv[1:] == ["watch"]:
        # The Station opens one read-only connection. Idle tabs cost nothing.
        import select
        while select.select([sys.stdin], [], [], 35)[0]:
            if sys.stdin.readline(16) != "status\n":
                break
            print(json.dumps(status()), flush=True)
    else:
        try:
            print(json.dumps(request(*sys.argv[1:])))
        except Exception as exc:
            print(json.dumps({"error": str(exc)[:200]}))
