"""Faults on the in-memory servo bus, using the production drive node."""
import math
from pathlib import Path
from unittest.mock import Mock

import pytest

rclpy = pytest.importorskip("rclpy")
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from rover_drive.bus import ADDR_GOAL_POSITION, ADDR_GOAL_VELOCITY, BusError
from rover_drive.drive_node import DriveNode
from rover_drive.sim_bus import SimBus


def test_d200_angle_capture_records_raw_sample_without_motor_writes(capsys):
    from io import StringIO
    import json
    import yaml
    from rover_drive.dxl_check import watch_steering

    config = Path(get_package_share_directory("rover_drive")) / "config" / "rover.yaml"
    params = yaml.safe_load(config.read_text())["drive"]["ros__parameters"]

    class EncoderBus:
        def read1(self, motor, address):
            assert address == 64
            return 0

        def read4(self, motor, address):
            assert address == 132
            return {7: 1024, 8: 2560, 6: 2048, 5: 2219}[motor]

    class OneSample:
        stopped = False

        def is_set(self):
            return self.stopped

        def wait(self, seconds):
            self.stopped = True

    capture = StringIO()
    watch_steering(EncoderBus(), params, capture, OneSample())
    start, zero, sample, summary = [json.loads(line) for line in capture.getvalue().splitlines()]
    assert start["steer_limits_deg"]["FL"] == pytest.approx([-95.9765625, 14.94140625])
    assert zero["effective_zero"]["FL"] == 2048
    assert sample["present_position"]["FR"] == 2560
    assert sample["angle_deg"]["FR"] == 45.0 and sample["all_torques_off"]
    assert summary["completed"] and summary["samples"] == 1
    assert summary["outside_samples"] == {"FL": 0, "FR": 0, "RL": 0, "RR": 1}
    assert "RR" in capsys.readouterr().out


@pytest.fixture
def drive(request):
    config = Path(get_package_share_directory("rover_drive")) / "config" / "rover.yaml"
    args = ["--ros-args", "--params-file", str(config), "-p", "port:=sim"]
    if getattr(request, "param", None) == "d200":
        args.extend(["-p", "wheel_radius:=0.1"])
    rclpy.init(args=args)
    node = DriveNode()
    try:
        assert node.port_name == "sim" and node._bring_up()
        settle_startup(node)
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def settle_startup(node):
    for _ in range(100):
        if node.ready:
            return
        assert node._alignment_deadline is not None
        node.bus._t -= 1.0 / node.rate_hz
        node._cycle()
    pytest.fail("Simulated startup steering did not settle")


def forward():
    msg = Twist()
    msg.linear.x = 0.1
    return msg


def velocities(node):
    return [node.bus.servos[i].goal_velocity for i in node.drive_ids]


@pytest.mark.parametrize("fault", ["read", "steer", "drive", "serial"])
def test_repeated_transfer_failures_inhibit_and_discard_old_commands(drive, monkeypatch, fault):
    old = drive.bus
    old_input = drive._cmd_subs[1].callback
    old_input(forward())
    drive._cycle()
    assert any(velocities(drive))
    success = drive._last_wheel_write
    assert success["moving"] and success["request_moving"] and success["source"] == "nav"
    writes = []
    original_write = old.sync_write4

    def write(address, goals):
        writes.append((address, dict(goals)))
        if fault == "steer" and address == ADDR_GOAL_POSITION:
            return False
        if fault == "drive" and address == ADDR_GOAL_VELOCITY and any(goals.values()):
            return False
        return original_write(address, goals)

    def broken_read():
        if fault == "serial":
            raise OSError("simulated serial disconnect")
        return None

    monkeypatch.setattr(old, "sync_write4", write)
    if fault in ("read", "serial"):
        monkeypatch.setattr(old, "read_state", broken_read)
    for failures in (1, 2):
        drive._cycle()
        assert drive._last_wheel_write is success
        assert drive.ready and drive.bus is old and drive._bus_failures == failures
        assert velocities(drive) == [0] * 4
        assert all(s.torque for s in old.servos.values())
    drive._cycle()
    assert not drive.ready and drive.last_bus_error
    assert drive._bus_failures == 3
    assert not any(s.torque for s in old.servos.values())
    assert writes[-1] == (ADDR_GOAL_VELOCITY, dict.fromkeys(drive.drive_ids, 0))
    if fault != "drive":
        assert not any(address == ADDR_GOAL_VELOCITY and any(v.values()) for address, v in writes)
    old_input(forward())                     # while disconnected
    assert drive._bring_up()
    settle_startup(drive)
    old_input(forward())                     # callback taken by the previous reader
    drive._cycle()
    assert velocities(drive) == [0] * 4
    drive._cmd_subs[1].callback(forward())    # new reader, new input
    drive._cycle()
    assert any(velocities(drive))


def test_one_bad_read_resumes_on_same_bus(drive, monkeypatch):
    bus = drive.bus
    drive._cmd_subs[0].callback(forward())
    drive._cycle()
    with monkeypatch.context() as patch:
        patch.setattr(bus, "read_state", lambda: None)
        drive._cycle()
        assert drive.ready and drive._bus_failures == 1 and not any(velocities(drive))
    drive._cycle()
    assert drive.bus is bus and drive._bus_failures == 0 and any(velocities(drive))


def test_failed_zero_velocity_escalates_without_retry(drive, monkeypatch):
    bus = drive.bus
    monkeypatch.setattr(bus, "sync_write4", lambda address, goals: False)
    drive._cycle()
    assert not drive.ready and drive._bus_failures == 1
    assert "zero velocity" in drive.error and not any(s.torque for s in bus.servos.values())


def test_nav_expiry_and_estop_require_fresh_commands(drive, monkeypatch):
    from rover_drive import controller, drive_node

    clock = Mock()
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(controller, "time", clock)
    monkeypatch.setattr(drive_node, "time", clock)
    old = drive._cmd_subs[1].callback
    old(forward())
    clock.monotonic.return_value = math.nextafter(drive.nav_timeout_s, 0.)
    drive._cycle()
    assert drive._source == "nav" and any(velocities(drive))
    clock.monotonic.return_value = drive.nav_timeout_s
    drive._cycle()
    assert drive._source == "nav_timeout" and not any(velocities(drive))
    drive._on_estop(Bool(data=True))
    drive._on_estop(Bool(data=False))
    old(forward())
    drive._cycle()
    assert not any(velocities(drive))
    clock.monotonic.return_value = 1.0
    drive._cmd_subs[0].callback(forward())
    drive._cycle()
    assert drive._source == "teleop" and any(velocities(drive))
    clock.monotonic.return_value = 1.0 + drive.teleop_timeout_s
    drive._cycle()
    assert drive._source == "teleop_timeout" and not any(velocities(drive))


def test_startup_hold_failure_never_enables_torque(drive, monkeypatch):
    drive._release()
    enabled = []
    original_torque = SimBus.torque
    def torque(bus, ids, on):
        if on:
            enabled.extend(ids)
        return original_torque(bus, ids, on)
    monkeypatch.setattr(SimBus, "torque", torque)
    monkeypatch.setattr(SimBus, "sync_write4", lambda bus, addr, goals: addr != ADDR_GOAL_POSITION)
    assert not drive._bring_up() and not enabled and not drive._cmd_subs


def test_all_torque_off_ids_attempted_if_zero_and_one_id_fail(drive, monkeypatch):
    bus = drive.bus
    attempted = []
    def fail_write(addr, goals):
        raise OSError("simulated write failure")
    def torque(ids, on):
        attempted.extend(ids)
        if ids == drive.drive_ids[:1]:
            raise BusError("simulated ID failure")
    monkeypatch.setattr(bus, "sync_write4", fail_write)
    monkeypatch.setattr(bus, "torque", torque)
    drive._release()
    assert attempted == drive.drive_ids + drive.steer_ids
    assert "zero velocity" in drive.error and "torque off ID" in drive.error


@pytest.fixture
def steering_feedback(drive):
    original_read = SimBus.read_state

    def read_with_fl_offset(bus, offset):
        state = original_read(bus)
        sid = drive.steer_ids[0]
        current, speed, _ = state[sid]
        state[sid] = current, speed, drive.wheels[0].steer_zero + offset
        return state

    return read_with_fl_offset


@pytest.mark.parametrize("drive", ["d200"], indirect=True)
def test_d200_steering_goals_are_bounded_by_the_calibrated_counts(drive):
    limits = {"FL": (-1092, 170), "FR": (-170, 1092), "RL": (-170, 1092), "RR": (-1092, 170)}
    assert drive.drive.steer_asymmetric_limits and not drive.drive.steer_outward_only
    for wheel in drive.wheels:
        lo, hi = limits[wheel.name]
        assert drive.drive.steer_goal_raw(wheel, -math.pi) == wheel.steer_zero + lo
        assert drive.drive.steer_goal_raw(wheel, math.pi) == wheel.steer_zero + hi


@pytest.mark.parametrize("drive", ["d200"], indirect=True)
@pytest.mark.parametrize("fl_offset", [171, -1093], ids=["past_inward_bound", "past_outward_bound"])
def test_d200_out_of_range_feedback_keeps_driving(drive, monkeypatch, steering_feedback, fl_offset):
    assert drive.drive.steer_asymmetric_limits
    bus = drive.bus
    drive._cmd_subs[0].callback(forward())
    drive._cycle()
    assert any(velocities(drive))
    monkeypatch.setattr(SimBus, "read_state", lambda bus: steering_feedback(bus, fl_offset))
    drive._cycle()
    drive._cycle()
    assert drive.ready and drive.bus is bus and not drive.last_bus_error and not drive.error
    assert drive._source == "teleop"
    assert any(velocities(drive))
    assert all(s.torque for s in bus.servos.values())
    for wheel, geometry in zip(drive.wheels, drive.drive.geometry):
        goal = drive.drive.steer_angle(wheel, bus.servos[wheel.steer_id].goal_position)
        assert geometry.steer_min <= goal <= geometry.steer_max


@pytest.mark.parametrize("drive", ["d200"], indirect=True)
def test_d200_startup_aligns_before_enabling_propulsion(drive, monkeypatch, steering_feedback):
    drive._release()
    original_torque = SimBus.torque

    def torque_resets_position_goal(bus, ids, on):
        original_torque(bus, ids, on)
        if on:
            for motor in ids:
                servo = bus.servos[motor]
                servo.goal_position = round(servo.position)

    with monkeypatch.context() as patch:
        # The wheel starts beyond the driving limits and the observed hand sweep.
        patch.setattr(SimBus, "read_state", lambda bus: steering_feedback(bus, 470))
        patch.setattr(SimBus, "torque", torque_resets_position_goal)
        assert drive._bring_up() and not drive.ready
        drive._cycle()
        assert drive._alignment_deadline is not None and not drive._cmd_subs
        assert not any(drive.bus.servos[i].torque for i in drive.drive_ids)
        assert all(drive.bus.servos[i].torque for i in drive.steer_ids)
        assert all(drive.bus.servos[w.steer_id].goal_position == w.steer_zero for w in drive.wheels)
    settle_startup(drive)
    assert drive.ready and drive._alignment_deadline is None
    assert all(drive.bus.servos[i].torque for i in drive.drive_ids) and not any(velocities(drive))


@pytest.mark.parametrize("drive", ["d200"], indirect=True)
def test_d200_estop_aborts_startup_alignment(drive, monkeypatch, steering_feedback):
    drive._release()
    monkeypatch.setattr(SimBus, "read_state", lambda bus: steering_feedback(bus, 171))
    assert drive._bring_up() and not drive.ready
    bus = drive.bus
    drive._on_estop(Bool(data=True))
    drive._cycle()
    assert drive.bus is None and not drive.ready
    assert not any(servo.torque for servo in bus.servos.values())


@pytest.mark.parametrize("drive", ["d200"], indirect=True)
def test_d200_inward_feedback_disables_torque_during_estop(drive, monkeypatch, steering_feedback):
    bus = drive.bus
    drive._on_estop(Bool(data=True))
    monkeypatch.setattr(SimBus, "read_state", lambda bus: steering_feedback(bus, 171))
    drive._cycle()
    assert not drive.ready and not drive.last_bus_error
    assert not any(s.torque for s in bus.servos.values())
    assert not drive._cmd_subs and not drive.last_bus_error


def test_alignment_timeout_retries_then_gives_up(drive, monkeypatch):
    """A wheel that misses the alignment window is retried, then the drive stays released."""
    from rover_drive import drive_node
    monkeypatch.setattr(DriveNode, "_steering_centered", lambda self, state: False)
    for attempt in range(1, drive_node.STARTUP_ALIGN_ATTEMPTS + 1):
        drive._release()
        assert drive._bring_up() and not drive.ready
        drive._alignment_deadline = 0.0          # window already over
        drive._alignment_cycle()
        assert not drive.ready and drive._align_timeouts == attempt
        if attempt < drive_node.STARTUP_ALIGN_ATTEMPTS:
            assert math.isfinite(drive._next_try) and "retry" in drive.error
    assert drive._next_try == math.inf
