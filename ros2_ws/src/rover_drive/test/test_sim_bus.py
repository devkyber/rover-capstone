import time

from rover_drive.bus import (ADDR_GOAL_POSITION, ADDR_GOAL_VELOCITY, ADDR_OPERATING_MODE,
                             ADDR_PROFILE_ACCEL, ADDR_PROFILE_VELOCITY, MODE_EXTENDED_POSITION)
from rover_drive.sim_bus import MODEL_STEER, SimBus, SimServo


def run(bus, seconds):
    end = time.monotonic() + seconds
    state = None
    while time.monotonic() < end:
        state = bus.read_state()
        time.sleep(0.01)
    return state


def test_bus_bring_up_like_drive_node():
    bus = SimBus([1, 2], [7, 8])
    assert bus.ping(1) == 1020 and bus.ping(7) == 1040 and bus.ping(3) is None
    bus.write1(7, ADDR_OPERATING_MODE, MODE_EXTENDED_POSITION)
    assert bus.read1(7, ADDR_OPERATING_MODE) == MODE_EXTENDED_POSITION
    bus.setup_reader([1, 2, 7, 8])
    assert set(bus.read_state()) == {1, 2, 7, 8}


def test_drive_velocity_and_steer_profile():
    bus = SimBus([1], [7])
    bus.setup_reader([1, 7])
    bus.torque([1, 7], True)
    bus.write4(7, ADDR_PROFILE_VELOCITY, 150)
    bus.write4(7, ADDR_PROFILE_ACCEL, 40)
    start = bus.read_state()[7][2]
    bus.sync_write4(ADDR_GOAL_VELOCITY, {1: 100})
    bus.sync_write4(ADDR_GOAL_POSITION, {7: start + 1024})      # quarter turn
    s = run(bus, 0.3)
    assert abs(s[1][1] - 100) <= 3                               # drive at goal velocity
    assert start < s[7][2] < start + 1024                        # steering still moving (profile)
    s = run(bus, 0.6)
    assert abs(s[7][2] - (start + 1024)) <= 2                    # arrived, ~0.5 s per 90 deg
    bus.torque([1, 7], False)
    s = run(bus, 1.0)
    assert abs(s[1][1]) < 10                                     # coasts down without torque


def test_profile_returns_to_neutral_without_crossing_it():
    for sign in (-1, 1):
        servo = SimServo(MODEL_STEER, 2048 + sign * 580)
        servo.mode = MODE_EXTENDED_POSITION
        servo.torque = True
        servo.profile_accel = 40
        servo.profile_velocity = 150
        servo.goal_position = 2048
        for _ in range(100):
            servo.step(0.02)
            assert sign * (servo.position - 2048) >= 0
        assert servo.position == 2048 and servo.velocity == 0
