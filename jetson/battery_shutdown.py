"""Vehicle-only battery watchdog. No actuator interface except latched stop."""
import json
import math
import os
from pathlib import Path
import subprocess
import time

POWER_OFF = ("/usr/bin/systemctl", "--no-ask-password", "--no-block", "poweroff")


def voltage(data):
    try:
        report = json.loads(data)
        age = report["age_ms"]
        value = report["battery"]["cell_v"]
        if (report["status"] == "ok" and type(age) in (int,float) and 0 <= age <= 500
                and type(value) in (int,float) and 0. < value < 4.5):
            return value
    except (TypeError, ValueError, KeyError):
        pass
    return None


class Cutoff:
    """Latch on the first fresh low pack-average sample, including equality."""
    def __init__(self, limit):
        if not 2. < limit < 4.5:
            raise ValueError("invalid drive cutoff")
        self.limit = limit
        self.reason = None
        self.start = self.retry = math.inf
        self.stopped = False

    def feed(self, data, now, drive=False):
        if drive:
            try:
                state = json.loads(data)
            except (TypeError, ValueError):
                return
            if not isinstance(state, dict):
                return
            if self.reason is not None:
                self.stopped = (state.get("estop") is True and
                                isinstance(state.get("wheel_write"), dict) and
                                state["wheel_write"].get("moving") is False)
            if state.get("battery_critical") is not True:
                return
            reason = "drive battery cutoff"
        else:
            v = voltage(data)
            if v is None or v > self.limit:
                return
            reason = f"battery {v:.3f} V/cell <= {self.limit:.3f}"
        if self.reason is None:
            self.reason, self.start, self.retry = reason, now, now

    def due(self, now):
        if now < self.retry or not (self.stopped or now-self.start >= 1.):
            return False
        self.retry = now+3.
        return True


def poweroff(run):
    for command in (POWER_OFF, ("/usr/bin/sudo","-n",*POWER_OFF)):
        try:
            if run(command, check=False, timeout=1.5, stdin=subprocess.DEVNULL).returncode == 0:
                return True
        except (OSError,subprocess.TimeoutExpired):
            continue
    return False


def record_trip(path, reason):
    # Separate from the active bag so the reason survives even if the
    # recorder is still closing when the last battery reports arrive.
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps({"time_ns": time.time_ns(), "reason": reason}) + "\n")
        stream.flush()
        os.fsync(stream.fileno())


def torque_off(bus, motor_ids, address):
    """Attempt every servo before reading back, even if one does not reply."""
    remaining = set(motor_ids)
    for _ in range(2):
        for motor in sorted(remaining):
            try:
                bus.write1(motor, address, 0)
            except (RuntimeError, OSError):
                pass
        for motor in sorted(remaining):
            try:
                if bus.read1(motor, address) == 0:
                    remaining.discard(motor)
            except (RuntimeError, OSError):
                pass
        if not remaining:
            break
    return sorted(remaining)


def stop_drivers(run):
    # Graceful SIGINT runs Drive::release(), which writes zero speed then
    # disables all drive and steering servos. Never open a second bus owner.
    ctl = "/usr/bin/systemctl"
    for prefix, unit in (((ctl,"--user"),"rover-long-run.service"),
                         ((ctl,),"rover-capstone.service")):
        def state():
            result = run((*prefix,"show","--property=ActiveState","--value",unit),
                         check=True,timeout=1.,capture_output=True,text=True)
            return result.stdout.strip()
        if state() not in ("inactive","failed"):
            cmd = (*prefix,"stop",unit)
            if len(prefix)==1:
                cmd = ("/usr/bin/sudo","-n",*cmd)
            run(cmd,check=True,timeout=7.,stdin=subprocess.DEVNULL)
            if state() not in ("inactive","failed"):
                raise RuntimeError("driver still holds the bus")
    return True


def release_vehicle(cfg):
    from rover_drive.bus import ADDR_TORQUE_ENABLE, DxlBus
    stop_drivers(subprocess.run)
    ids = [int(w[key]) for w in cfg["wheels"].values() for key in ("drive_id","steer_id")]
    if len(set(ids)) != 8:
        raise ValueError("expected eight unique motor IDs")
    bus = DxlBus(cfg["port"],cfg["baud"])
    try:
        missed = torque_off(bus,ids,ADDR_TORQUE_ENABLE)
    finally:
        bus.close()
    return "torque off verified on all eight motors" if not missed else f"torque unconfirmed on {missed}"


def main():
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String
    import yaml
    from rover_drive.bringup import config_path

    model = Path("/proc/device-tree/model")
    if (os.environ.get("ROVER_START_ESTOP") != "1" or not model.is_file()
            or "jetson" not in model.read_text().lower()
            or os.environ.get("ROS_DOMAIN_ID","0") != "0"):
        raise RuntimeError("poweroff watchdog requires the parked vehicle domain on Jetson")
    cfg = yaml.safe_load(config_path().read_text())["drive"]["ros__parameters"]
    latch = Cutoff(cfg["battery_critical_cell_v"])
    rclpy.init()
    node = rclpy.create_node("battery_shutdown")
    stop = node.create_publisher(Bool,"/rover/estop",
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)

    def receive(msg, drive=False):
        first = latch.reason is None
        latch.feed(msg.data,time.monotonic(),drive)
        if first and latch.reason:
            stop.publish(Bool(data=True))
            node.get_logger().error(f"{latch.reason}, stopping and powering off")
            try:
                record_trip(Path.home()/"rover-capstone/logs/battery_shutdown.jsonl",latch.reason)
            except OSError as exc:
                node.get_logger().error(f"battery log unavailable: {exc}")

    verified = False

    def tick():
        nonlocal verified
        if not latch.reason:
            return
        stop.publish(Bool(data=True))
        if latch.due(time.monotonic()):
            if not verified:
                try:
                    result = release_vehicle(cfg)
                    verified = result == "torque off verified on all eight motors"
                except Exception as exc:
                    # A disconnected motor supply cannot acknowledge torque.
                    # Preserve the stop and do not run the pack flat waiting.
                    result = f"motor release unconfirmed: {exc}"
                node.get_logger().warning(result)
                try:
                    record_trip(Path.home()/"rover-capstone/logs/battery_shutdown.jsonl",result)
                except OSError as exc:
                    node.get_logger().error(f"shutdown log unavailable: {exc}")
            # A normal systemd shutdown stops the recorder and flushes files.
            if not poweroff(subprocess.run):
                node.get_logger().error("poweroff refused or timed out, retaining stop and retrying")

    node.create_subscription(String,"/rover/battery",lambda msg: receive(msg),qos)
    node.create_subscription(String,"/rover/drive_status",lambda msg: receive(msg,True),qos)
    node.create_timer(.1,tick)
    node.get_logger().info(f"vehicle cutoff armed at {latch.limit:.3f} V/cell")
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
