"""Exercise the installed native node alone with private topics and no hardware."""
import json
from pathlib import Path
import subprocess
import time
from uuid import uuid4

import pytest
import yaml

rclpy = pytest.importorskip("rclpy")
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rover_interfaces.msg import FaceCorrection, FlipState, WheelStates
from rover_core.face_clock import clock_epoch
from std_msgs.msg import Bool, String


@pytest.mark.parametrize("bus_config", ("base", "roll", "pitch"))
def test_native_drive_ros_contract(monkeypatch, bus_config):
    prefix = Path(get_package_prefix("rover_drive"))
    executable = prefix / "lib" / "rover_drive" / "drive_node_cpp"
    assert executable.is_file(), "Build rover_drive before running its ROS interface test"
    config = Path(get_package_share_directory("rover_drive")) / "config" / "rover.yaml"
    private = f"/native_drive_test_{uuid4().hex}"
    original = ("/cmd_vel/teleop", "/cmd_vel/nav", "/rover/flip_state", "/rover/manual_inverted",
                "/rover/estop", "/rover/battery", "/rover/wheel_states", "/rover/drive_status")
    topics = {name.rsplit("/", 1)[1]: private + name for name in original}
    args = [str(executable), "--ros-args", "--params-file", str(config)]
    if bus_config == "base":
        port = yaml.safe_load(config.read_text())["drive"]["ros__parameters"]["port"]
        if Path(port).exists():
            pytest.skip("The base-config test requires an absent serial device")
    else:
        args += ["-p", "port:=sim", "-p", f"flip_axis:={bus_config}"]
    for name, remapped in zip(original, topics.values()):
        args += ["-r", f"{name}:={remapped}"]

    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("native_drive_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    child = None
    try:
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        estop = node.create_publisher(Bool, topics["estop"], latched)
        manual = node.create_publisher(FaceCorrection, topics["manual_inverted"], latched)
        flip = node.create_publisher(FlipState, topics["flip_state"], 10)
        teleop = node.create_publisher(Twist, topics["teleop"], 1)
        statuses, wheels = [], []
        node.create_subscription(String, topics["drive_status"], lambda msg: statuses.append(json.loads(msg.data)), 10)
        node.create_subscription(WheelStates, topics["wheel_states"], wheels.append, 10)

        def wait_until(accept, timeout=8.0, refresh=None):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and not accept():
                assert child.poll() is None, f"native drive exited with {child.returncode}"
                if refresh:
                    refresh()
                executor.spin_once(timeout_sec=0.05)
            assert accept(), f"last drive status: {statuses[-1] if statuses else None}"

        if bus_config == "base":
            child = subprocess.Popen(args)
            # Observe the first attempt and a retry with the actual base YAML.
            wait_until(lambda: len(statuses) >= 12 and bool(statuses[-1]["last_bus_error"]))
            for status in statuses:
                assert not status["ready"]
                assert "steer_command_deg" not in status
                assert status["wheel_write"] is None
            assert not wheels
            assert teleop.get_subscription_count() == 0
            return

        estop.publish(Bool(data=True))
        child = subprocess.Popen(args)
        wait_until(lambda: statuses and statuses[-1]["estop"] and teleop.get_subscription_count() == 0)
        estop.publish(Bool(data=False))
        wait_until(lambda: statuses[-1]["ready"] and wheels and teleop.get_subscription_count() == 1)
        assert wheels[-1].header.frame_id == "chassis_link"
        assert [wheel.name for wheel in wheels[-1].wheels] == ["FL", "FR", "RL", "RR"]
        assert set(statuses[-1]["steer_command_deg"]) == {"FL", "FR", "RL", "RR"}

        def drive_endpoints(key):
            outbound = key in ("wheel_states", "drive_status")
            discover = node.get_publishers_info_by_topic if outbound else node.get_subscriptions_info_by_topic
            return [ep for ep in discover(topics[key]) if ep.node_name == "drive"]

        wait_until(lambda: all(len(drive_endpoints(key)) == 1 for key in topics))
        for key in topics:
            qos = drive_endpoints(key)[0].qos_profile
            assert qos.reliability == ReliabilityPolicy.RELIABLE
            is_latched = key in ("estop", "manual_inverted")
            assert qos.durability == (DurabilityPolicy.TRANSIENT_LOCAL if is_latched else DurabilityPolicy.VOLATILE)

        forward = Twist()
        forward.linear.x = 0.1
        wait_until(lambda: statuses[-1]["wheel_write"] and statuses[-1]["wheel_write"]["moving"],
                   refresh=lambda: teleop.publish(forward))
        wait_until(lambda: statuses[-1]["source"] == "teleop_timeout")
        assert not statuses[-1]["wheel_write"]["moving"]

        for inverted in (False, True):
            correction = FaceCorrection(inverted=inverted)
            correction.header.stamp = node.get_clock().now().to_msg()
            correction.face_confirmed = True
            correction.face_stamp_ns = time.monotonic_ns()
            correction.face_clock_epoch = clock_epoch()
            manual.publish(correction)
            wait_until(lambda: statuses[-1]["inverted"] == inverted)
            wait_until(lambda: statuses[-1].get("manual_face_ack") == dict(
                face_stamp_ns=str(correction.face_stamp_ns),
                face_clock_epoch=clock_epoch(), inverted=inverted))
            for yaw in (0.12, -0.12):
                previous = statuses[-1]["steer_command_deg"]
                turn = Twist()
                turn.linear.x, turn.angular.z = 0.1, yaw
                wait_until(lambda: statuses[-1]["source"] == "teleop"
                           and statuses[-1]["steer_command_deg"] != previous
                           and statuses[-1]["wheel_write"]["moving"],
                           refresh=lambda: teleop.publish(turn))
                angles = statuses[-1]["steer_command_deg"]
                assert set(angles) == {"FL", "FR", "RL", "RR"}
                assert len(set(angles.values())) > 1
                for name, angle in angles.items():
                    low, high = statuses[-1]["steer_limits_deg"][name]
                    assert low - 0.05 <= angle <= high + 0.05  # One-decimal telemetry.

        # A correction remains latched at Station while estimator evidence moves
        # on. Restart *only drive*, with the estimator now on a slope.
        old = FaceCorrection(inverted=False)
        old.header.stamp = node.get_clock().now().to_msg()
        click_ns = time.monotonic_ns()
        old.face_confirmed = True
        old.face_stamp_ns = click_ns
        old.face_clock_epoch = clock_epoch()
        manual.publish(old)
        retained = FlipState(state=FlipState.TRANSITION, inverted=True,
                            face_confirmed=True, face_stamp_ns=click_ns + 1,
                            face_clock_epoch=clock_epoch())
        wait_until(lambda: statuses[-1]["inverted"] and statuses[-1]["flip_source"] == "estimation",
                   refresh=lambda: flip.publish(retained))
        child.terminate()
        child.wait(timeout=10)
        statuses.clear()
        child = subprocess.Popen(args)
        wait_until(lambda: statuses and statuses[-1]["ready"] and statuses[-1]["inverted"]
                   and statuses[-1]["flip_source"] == "estimation", refresh=lambda: flip.publish(retained))

        # A restarted estimator has no evidence. A new correction then beats
        # retained old evidence; a later retained face beats that correction.
        unknown = FlipState(state=FlipState.TRANSITION, inverted=False)
        count = len(statuses)
        wait_until(lambda: len(statuses) >= count + 2, refresh=lambda: flip.publish(unknown))
        assert statuses[-1]["inverted"]
        fresh = FaceCorrection(inverted=False)
        fresh.header.stamp.sec, fresh.header.stamp.nanosec = divmod(click_ns + 2, 10**9)
        fresh.face_confirmed = True
        fresh.face_stamp_ns = click_ns + 2
        fresh.face_clock_epoch = clock_epoch()
        manual.publish(fresh)
        wait_until(lambda: not statuses[-1]["inverted"] and statuses[-1]["flip_source"] == "manual",
                   refresh=lambda: flip.publish(retained))
        retained.face_stamp_ns = click_ns + 3
        wait_until(lambda: statuses[-1]["inverted"] and statuses[-1]["flip_source"] == "estimation",
                   refresh=lambda: flip.publish(retained))
        # Receipt is acknowledged even if newer IMU evidence already wins.
        # Retries do not make the old click fresh or roll the acknowledgement back.
        manual.publish(fresh)
        wait_until(lambda: statuses[-1].get("manual_face_ack") == dict(
            face_stamp_ns=str(fresh.face_stamp_ns), face_clock_epoch=clock_epoch(), inverted=False))
        manual.publish(old)
        count = len(statuses)
        wait_until(lambda: len(statuses) >= count + 6, refresh=lambda: teleop.publish(forward))
        assert all(st["inverted"] and st["wheel_write"]["moving"] for st in statuses[count + 1:])
        assert statuses[-1]['manual_face_ack']['face_stamp_ns'] == str(fresh.face_stamp_ns)

        # Missing stamps and messages from another boot cannot invent evidence.
        invalid = FaceCorrection(inverted=False, face_clock_epoch=clock_epoch())
        manual.publish(invalid)
        invalid.face_confirmed = True
        invalid.face_stamp_ns = click_ns + 100
        invalid.face_clock_epoch = 'previous-boot'
        manual.publish(invalid)
        unknown.face_confirmed = True
        unknown.face_stamp_ns = click_ns + 100
        unknown.face_clock_epoch = 'previous-boot'
        flip.publish(unknown)
        count = len(statuses)
        wait_until(lambda: len(statuses) >= count + 3, refresh=lambda: teleop.publish(forward))
        assert all(st['inverted'] and st['wheel_write']['moving'] for st in statuses[count + 1:])
        assert statuses[-1]['manual_face_ack']['face_stamp_ns'] == str(fresh.face_stamp_ns)

        estop.publish(Bool(data=True))
        wait_until(lambda: statuses[-1]["estop"] and teleop.get_subscription_count() == 0)
        estop.publish(Bool(data=False))
        wait_until(lambda: not statuses[-1]["estop"] and teleop.get_subscription_count() == 1)
        assert not statuses[-1]["wheel_write"]["moving"]
    finally:
        if child and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
