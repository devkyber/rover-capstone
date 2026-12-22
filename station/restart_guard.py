"""Sent to the Jetson via stdin. Default mode is a read-only preflight."""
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
    subprocess.run(["bash", "verify-only.sh"], cwd=root, check=True, timeout=20)
    return True


def parked(drive, mission):
    if (drive.get("estop") is not True or drive.get("battery_critical") is True
            or mission.get("state") not in ("IDLE", "PAUSED", "DONE", "FAILED")
            or "goal" not in mission or mission["goal"] is not None):
        return False
    wheels = drive.get("wheel_write")
    if wheels is None:
        return drive.get("ready") is False and drive.get("error") == "starting"
    return wheels.get("moving") is False and wheels.get("request_moving") is False


def observe(after=False):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_msgs.msg import Bool, String

    rclpy.init(args=[])
    node = rclpy.create_node("station_restart_check")
    seen, stamps, counts = {}, {}, {}
    topics = ["drive_status", "mission_status", "battery"]
    if after:
        topics += ["lidar_status", "depth_status"]
        pub = node.create_publisher(Bool, "/rover/estop",
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def receive(key, msg):
        seen[key] = json.loads(msg.data)
        stamps[key] = time.monotonic()
        counts[key] = counts.get(key, 0)+1

    try:
        for key in topics:
            node.create_subscription(String, "/rover/"+key, lambda msg, k=key: receive(k, msg),
                                     qos_profile_sensor_data)
        end = time.monotonic() + (40 if after else 7)
        sent = False
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if any(counts.get(k, 0) < 2 or now-stamps[k] > 1.25 for k in topics):
                continue
            d, m, b = (seen[k] for k in topics[:3])
            if not parked(d, m) or b.get("status") != "ok" or not 0 <= b.get("age_ms", 9999) <= 500:
                return False
            if not after:
                return m.get("estop") is True
            if m["state"] != "IDLE":
                return False
            if not sent and pub.get_subscription_count():
                # The mission node can start after the drive's parked latch.
                pub.publish(Bool(data=True))
                sent = True
                counts.clear()
                continue
            if (sent and m.get("estop") is True and m.get("nav_ready") is True
                    and m.get("home") is not None and all(seen[k].get("ok") is True
                    for k in topics[3:])):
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
        if not active() or systemctl("show", UNIT, "-p", "MainPID", "--value") != pid:
            return "verify"
        systemctl("restart", UNIT)
        if (not observe(after=True) or not active()
                or systemctl("show", UNIT, "-p", "MainPID", "--value") in (pid, "0")):
            return "unconfirmed"
        return "ok"


if __name__ == "__main__":
    print("ROVER_RESULT=" + run(sys.argv[1:] == ["--restart"]))
