"""Sent to the Jetson via stdin. Default mode is a read-only preflight."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

UNIT = "rover-long-run.service"
WATCHDOG = "rover-battery-shutdown.service"


def systemctl(*args):
    return subprocess.check_output(["systemctl", "--user", *args], text=True, timeout=55).strip()


def active():
    return all(systemctl("is-active", unit) == "active" for unit in (UNIT, WATCHDOG))


def verified_release():
    if not active() or systemctl("show", UNIT, "-p", "NeedDaemonReload", "--value") != "no":
        return False
    root = Path(systemctl("show", UNIT, "-p", "WorkingDirectory", "--value")).resolve()
    if not root.is_relative_to(Path.home() / "rover-staging"):
        return False
    start = systemctl("show", UNIT, "-p", "ExecStart")
    scripts = [root / name for name in ("start-parked.sh", "start-flat-parked.sh")
               if f"argv[]=/bin/bash {root / name} ;" in start]
    if len(scripts) != 1 or scripts[0].is_symlink():
        return False
    script = scripts[0]
    if "export ROVER_START_ESTOP=1" not in script.read_text().splitlines():
        return False
    # Only allow the tested native driver and parked field launch. This
    # binary leaves its bus closed until a separate explicit E-stop release.
    binary = Path("/opt/rover-one/rover-releases/current/src/ros2_ws/install/lib/rover_drive/drive_node_cpp")
    if (hashlib.sha256(binary.read_bytes()).hexdigest() !=
            "4f45923a803edd8ca2282cad0bec837838ebcb674c721b593d49a5f0fc8db8de"
            or hashlib.sha256((root/"long_run_field.launch.py").read_bytes()).hexdigest() !=
            "78f0df2b652b45af54e03025bcda2d22d35a6af2e8a8ce5a1ba42621b4eb883c"):
        return False
    subprocess.run(["bash", "verify-only.sh"], cwd=root, check=True, timeout=20)
    return True


def parked(drive, mission):
    if (drive.get("estop") is not True or drive.get("steering_aligning")
            or drive.get("battery_critical") is True
            or mission.get("state") not in ("IDLE", "PAUSED", "DONE", "FAILED")
            or "goal" not in mission or mission["goal"] is not None):
        return False
    wheels = drive.get("wheel_write")
    if wheels is None:
        return drive.get("ready") is False and drive.get("error") == "starting"
    if drive.get("ready") is True and (drive.get("error") or drive.get("bus_failures")):
        return False
    return wheels.get("moving") is False and wheels.get("request_moving") is False


def still(msg):
    return (len(msg.wheels) == 4 and len({w.name for w in msg.wheels}) == 4 and
            all(abs(w.wheel_rate) < .05 and abs(w.steer_rate) < .05 for w in msg.wheels))


def observe(after=False):
    import rclpy
    from rover_interfaces.msg import WheelStates
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_msgs.msg import Bool, String

    rclpy.init(args=[])
    node = rclpy.create_node("station_restart_check")
    seen, stamps, counts = {}, {}, {}
    quiet_since = wheel_at = None
    topics = ["drive_status", "mission_status", "battery", "video_status"]
    if after:
        topics += ["lidar_status", "depth_status"]
        pub = node.create_publisher(Bool, "/rover/estop",
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def receive(key, msg):
        seen[key] = json.loads(msg.data)
        stamps[key] = time.monotonic()
        counts[key] = counts.get(key, 0)+1

    def measured(msg):
        nonlocal quiet_since, wheel_at
        now = time.monotonic()
        stamp = msg.header.stamp
        age = (node.get_clock().now().nanoseconds - stamp.sec*10**9 - stamp.nanosec)*1.e-9
        if not still(msg) or not -.05 <= age <= .25:
            quiet_since = None
        elif quiet_since is None or now-wheel_at > .25:
            quiet_since = now
        wheel_at = now

    try:
        node.create_subscription(WheelStates, "/rover/wheel_states", measured, qos_profile_sensor_data)
        for key in topics:
            node.create_subscription(String, "/rover/"+key, lambda msg, k=key: receive(k, msg),
                                     qos_profile_sensor_data)
        end = time.monotonic() + (55 if after else 10)
        sent = False
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if any(counts.get(k, 0) < 2 or now-stamps[k] > 1.25 for k in topics):
                continue
            d, m, b = (seen[k] for k in topics[:3])
            if not parked(d, m) or b.get("status") != "ok" or not 0 <= b.get("age_ms", 9999) <= 500:
                return False
            video = seen["video_status"].get("recording") or {}
            if video.get("requested") or video.get("status") in ("recording", "saving", "waiting"):
                return False
            if not after:
                if d.get("ready") is True:
                    if quiet_since is None or now-quiet_since < 2. or now-wheel_at > .25:
                        continue
                elif wheel_at is not None and now-wheel_at < 2.:
                    continue
                return m.get("estop") is True
            if m["state"] != "IDLE" or d.get("ready") is not False or wheel_at is not None:
                return False
            if not sent and pub.get_subscription_count():
                # The mission node can start after the drive's parked latch.
                pub.publish(Bool(data=True))
                sent = True
                counts.clear()
                continue
            if (sent and m.get("estop") is True and m.get("nav_ready") is True
                    and m.get("home") is not None and all(seen[k].get("ok") is True
                    for k in topics[4:])):
                return True
        return False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def run(restart=False):
    import fcntl
    with (Path.home()/".config"/"systemd"/"user"/UNIT).open("r") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return "busy"
        if not verified_release():
            return "verify"
        pid = systemctl("show", UNIT, "-p", "MainPID", "--value")
        if not observe():
            return "park"
        if not restart:
            return "checked"
        if systemctl("show", "rover-final-capture.service", "-p", "ActiveState", "--value") in (
                "activating", "active", "deactivating"):
            return "recording"
        if not active() or systemctl("show", UNIT, "-p", "MainPID", "--value") != pid:
            return "verify"
        systemctl("restart", UNIT)
        if (not observe(after=True) or not active()
                or systemctl("show", UNIT, "-p", "MainPID", "--value") in (pid, "0")):
            return "unconfirmed"
        return "ok"


if __name__ == "__main__":
    print("ROVER_RESULT=" + run(sys.argv[1:] == ["--restart"]))
