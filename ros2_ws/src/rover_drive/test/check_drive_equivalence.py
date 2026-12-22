"""Drive the original Python node and native core with the same clock and bus.

Only ROS messages and node transport are substituted on the Python side.
Run with the path to the compiled drive_equivalence fixture as the argument.
"""
import json
import math
import random
import struct
import subprocess
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace as Msg

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PACKAGE), str(PACKAGE.parent / "rover_core")]

NAMES = ("FL", "FR", "RL", "RR")
READ_FIELDS = ("steer", "steer_rate", "wheel_rate", "drive_current", "steer_current")


def flatten(params, prefix=""):
    for key, value in params.items():
        if isinstance(value, dict):
            yield from flatten(value, f"{prefix}{key}.")
        else:
            yield prefix + key, value


def timed_message():
    return Msg(header=Msg(stamp=None, frame_id=""), wheels=[])


class TransportNode:
    def __init__(self, name):
        self._fixture = fixture

    def declare_parameter(self, name, default):
        return Msg(value=self._fixture.params.get(name, default))

    def create_subscription(self, cls, topic, callback, qos):
        return Msg(callback=callback)

    def destroy_subscription(self, subscription):
        pass

    def create_publisher(self, cls, topic, qos):
        return Msg(publish=lambda msg: self._fixture.published.__setitem__(topic, msg))

    def create_timer(self, period, callback):
        pass

    def get_logger(self):
        return Msg(info=lambda *args, **kwargs: None, warn=lambda *args, **kwargs: None,
                   error=lambda *args, **kwargs: None)

    def get_clock(self):
        return Msg(now=lambda: Msg(nanoseconds=self._fixture.stamp, to_msg=lambda: self._fixture.stamp))

    def destroy_node(self):
        pass


def load_reference():
    # The fixture process owns these modules. A ROS installation is optional.
    modules = {
        "serial": {},  # The physical transport is intentionally unavailable in this fixture.
        "rclpy": {}, "rclpy.executors": {"ExternalShutdownException": RuntimeError},
        "rclpy.node": {"Node": TransportNode},
        "rclpy.qos": {"DurabilityPolicy": Msg(TRANSIENT_LOCAL=1), "QoSProfile": Msg},
        "geometry_msgs": {}, "geometry_msgs.msg": {"Twist": Msg},
        "std_msgs": {}, "std_msgs.msg": {"Bool": Msg, "String": Msg},
        "rover_interfaces": {}, "rover_interfaces.msg": {"FaceCorrection": Msg, "FlipState": Msg, "WheelState": Msg,
                                                         "WheelStates": timed_message},
    }
    for name, fields in modules.items():
        module = ModuleType(name)
        vars(module).update(fields)
        sys.modules[name] = module

    from rover_drive import battery_guard, controller, drive_node, sim_bus
    drive_node.clock_epoch = lambda: 'fixture-boot'
    from rover_drive import bus
    return drive_node, battery_guard, controller, sim_bus, bus


def reference_trace(params, events, sim):
    events = face_evidence(events)
    global fixture
    fixture = Msg(now=1.0, stamp=0, params=dict(flatten(params)), published={},
                  feedback={}, writes=[], fault="none")
    for wheel in params["wheels"].values():
        fixture.feedback[wheel["steer_id"]] = (0, 0, wheel["steer_zero"])
        fixture.feedback[wheel["drive_id"]] = (0, 0, 0)
    drive_node, battery_guard, controller, sim_bus, bus = REFERENCE
    clock = Msg(monotonic=lambda: fixture.now)
    for module in (drive_node, battery_guard, controller, sim_bus):
        module.time = clock

    class TraceBus(sim_bus.SimBus):
        def __init__(self, drive_ids, steer_ids):
            super().__init__(drive_ids, steer_ids)
            self.drive_ids = drive_ids

        def close(self):
            fixture.writes.append("close")

        def write1(self, motor, address, value):
            fixture.writes.append(f"write1 {address} {motor} {value}")
            if address == bus.ADDR_TORQUE_ENABLE and motor == self.drive_ids[0] and fixture.fault == "release":
                raise bus.BusError("torque failure")
            super().write1(motor, address, value)

        def write4(self, motor, address, value):
            fixture.writes.append(f"write4 {address} {motor} {value}")
            super().write4(motor, address, value)

        def read_state(self):
            if fixture.fault == "read":
                return None
            return super().read_state() if sim else fixture.feedback.copy()

        def sync_write4(self, address, goals):
            values = " ".join(f"{motor} {value}" for motor, value in goals.items())
            fixture.writes.append(f"sync {address} {values}")
            if address == bus.ADDR_GOAL_POSITION and fixture.fault == "steer":
                return False
            if address == bus.ADDR_GOAL_VELOCITY and (fixture.fault == "release" or
                                                    fixture.fault == "drive" and any(goals.values())):
                return False
            for motor, value in goals.items():
                super().write4(motor, address, value)
            return True

    drive_node.SimBus = TraceBus
    node = drive_node.DriveNode()
    readers = {}
    result = []

    def callbacks():
        return {source: sub.callback for source, sub in zip(("teleop", "nav"), node._cmd_subs)}

    for now, op, *args in events:
        fixture.now = now
        fixture.stamp += 20000000
        if op == "cycle":
            fixture.published.clear()
            node._cycle()
            node._publish_status()
            state = fixture.published.get("/rover/wheel_states")
            if state is not None:
                assert state.header.frame_id == "chassis_link" and state.header.stamp == fixture.stamp
                assert [item.name for item in state.wheels] == list(NAMES)
            readings = [getattr(wheel, field) for wheel in state.wheels for field in READ_FIELDS] if state else None
            if readings is not None:
                for index in range(len(readings)):
                    if index % len(READ_FIELDS) >= 3:
                        readings[index] = struct.unpack("f", struct.pack("f", readings[index]))[0]
            status = json.loads(fixture.published["/rover/drive_status"].data)
            result.append((status, readings, fixture.writes.copy()))
            fixture.writes.clear()
        elif op == "cmd":
            reader, source, vx, vy, wz = args
            callback = (callbacks() if reader == "current" else readers[reader]).get(source)
            if callback:
                callback(Msg(linear=Msg(x=float(vx), y=float(vy)), angular=Msg(z=float(wz))))
        elif op == "remember":
            readers[args[0]] = callbacks()
        elif op == "estop":
            node._on_estop(Msg(data=bool(args[0])))
        elif op == "manual":
            raise AssertionError("manual trace was not timestamped")
        elif op == "flip":
            raise AssertionError("flip trace was not timestamped")
        elif op == "correction":
            node._on_manual(Msg(inverted=bool(args[0]), face_confirmed=args[1] is not None,
                                face_stamp_ns=args[1] or 0, face_clock_epoch='fixture-boot'))
        elif op == "face":
            node._on_flip(Msg(inverted=bool(args[0]), state=args[1],
                              face_confirmed=args[2] is not None, face_stamp_ns=args[2] or 0,
                              face_clock_epoch='fixture-boot'))
        elif op == "restart":
            node.destroy_node()
            node = drive_node.DriveNode()
            readers.clear()
        elif op == "battery":
            node._on_battery(Msg(data=args[0]))
        elif op == "feedback":
            motor, *feedback = args
            fixture.feedback[motor] = tuple(feedback)
        elif op == "fault":
            fixture.fault = args[0]
    node.destroy_node()
    return result


def atoms(values):
    return " ".join("none" if value is None else str(int(value)) if isinstance(value, bool) else str(value)
                    for value in values)


def native_trace(executable, params, events, sim):
    events = face_evidence(events)
    keys = (
        "align_steering_on_startup", "wheel_radius", "max_drive_raw", "steer_hold_speed", "steer_deadband_deg",
        "steer_asymmetric_limits", "flip_axis", "nav_timeout_s", "teleop_timeout_s",
        "teleop_priority_s", "battery_critical_cell_v", "battery_critical_hold_s", "battery_clear_cell_v",
        "battery_clear_s", "current_lsb_amp", "steer_profile_velocity", "steer_profile_accel",
    )
    wheel_keys = ("drive_id", "steer_id", "x", "y", "drive_sign", "steer_sign", "steer_zero",
                  "steer_limit_deg", "offset", "steer_inward_limit_deg")
    data = [atoms([sim] + [params[key] for key in keys])]
    data.extend(atoms(params["wheels"][name][key] for key in wheel_keys) for name in NAMES)
    data.extend(atoms(event) for event in events)
    output = subprocess.run([str(Path(executable).resolve())], input="\n".join(data) + "\n", text=True, check=True,
                            capture_output=True).stdout
    return [json.loads(line) for line in output.splitlines()]


def face_evidence(events):
    """Supply provenance for the older, explicitly described fixture scenarios.

    A first provisional report in those scenarios comes from a live classifier
    with a previously settled face. A conflicting provisional report describes
    a restarted classifier with no evidence. New ordering tests use explicit
    'face' and 'correction' events and never infer evidence from report state.
    """
    previous = None
    confirmed = None
    manual_seen = False
    for ordinal, (now, op, *args) in enumerate(events):
        if op == "flip":
            face, state = args
            if previous is None or state <= 1:
                previous, confirmed = face, round(now * 10**9) + ordinal
                if state > 1 and manual_seen:
                    confirmed = None
            yield now, "face", face, state, confirmed if face == previous else None
        elif op == "manual":
            manual_seen = True
            yield now, "correction", args[0], round(now * 10**9) + ordinal
        else:
            yield now, op, *args


def equal(actual, reference):
    if isinstance(reference, dict):
        return actual.keys() == reference.keys() and all(equal(actual[key], value) for key, value in reference.items())
    if isinstance(reference, (tuple, list)):
        return actual is not None and len(actual) == len(reference) and all(map(equal, actual, reference))
    if isinstance(reference, float):
        return isinstance(actual, (int, float)) and math.isclose(actual, reference, rel_tol=1e-13, abs_tol=1e-14)
    return type(actual) is type(reference) and actual == reference


def command(now, vx=0.1, vy=0.0, wz=0.0, *, source="nav", reader="current"):
    return now, "cmd", reader, source, vx, vy, wz


def start(now=1.0):
    return [(now, "cycle"), (now + 0.01, "cycle"), (now + 0.02, "cycle")]


def watchdog_events():
    return start() + [
        (1.02, "remember", "before_estop"), command(1.10), (1.11, "cycle"),
        command(1.12, -0.1, source="teleop"), command(1.13), (1.13, "cycle"),
        (1.63, "cycle"), command(1.81), (1.82, "cycle"),
        command(2.125), (2.126, "cycle"), (2.5, "cycle"), command(2.51), (2.52, "cycle"),
        (2.53, "estop", 1), command(2.54), (2.55, "cycle"), (2.56, "estop", 1), (2.57, "cycle"),
        (2.58, "estop", 0), command(2.59, reader="before_estop"), (2.60, "cycle"),
        command(2.61), (2.62, "cycle"), command(2.63, "nan"), (2.64, "cycle"),
        (3.0, "flip", 1, 1), command(3.0), (3.02, "cycle"),
        (3.1, "flip", 1, 2), command(3.1), (3.12, "cycle"),
        (3.2, "flip", 1, 3), command(3.2), (3.22, "cycle"),
        (4.21, "manual", 0), command(4.22), (4.23, "cycle"),
        (4.24, "manual", 1), command(4.25), (4.26, "cycle"),
    ]


def flip_dropout_events(source):
    # A callback at monotonic zero is valid. Refresh only drive commands during
    # the dropout, so command expiry cannot conceal a mapping error.
    events = start(0.0) + [
        (0.02, "manual", 1), command(0.02, source=source), (0.02, "cycle"),
        (0.03, "manual", 0), (0.03, "flip", 1, 1),
    ]
    for now in (0.03, 1.029, 1.03, 1.031, 5.0, 60.0):
        events += [command(now, vy=0.02, source=source), (now, "cycle")]
    # ON_SIDE/TRANSITION retain the confirmed inverted mapping and keep moving.
    for now, state in ((61.0, 2), (62.0, 3)):
        events += [(now, "flip", 1, state), command(now, vy=0.02, source=source), (now, "cycle")]
    return events + [(63.0, "flip", 0, 0), command(63.0, vy=0.02, source=source), (63.0, "cycle")]


def drive_goals(snapshot):
    return next(write for write in reversed(snapshot[2]) if write.startswith("sync 104 "))


def check_flip_dropout(result):
    manual, *confirmed = result[3:]
    assert manual[0]["inverted"] and manual[0]["flip_source"] == "manual"
    baseline = drive_goals(confirmed[0])
    for snapshot in confirmed[:-1]:
        status = snapshot[0]
        assert status["inverted"] and status["flip_source"] == "estimation"
        assert status["wheel_write"]["moving"] and not status["wheel_write"]["steering_blocked"]
        assert drive_goals(snapshot) == baseline, "flip dropout changed wheel signs or speed"
    assert not confirmed[-1][0]["inverted"]
    assert confirmed[-1][0]["flip_source"] == "estimation"
    assert confirmed[-1][0]["wheel_write"]["moving"]
    assert confirmed[-1][2] != confirmed[0][2], "new confirmed face did not change wheel/steering mapping"


def face_update_cases(source):
    """Conflicting restart messages and explicit corrections, on either face."""
    for face in (False, True):
        settled = int(face)
        # Provisional messages carry the opposite mapping, as after a restart.
        events = start(0.0) + [(0.02, "flip", face, settled)]
        for i in range(100):
            now = 2.03 + i * 0.02
            state = (2, 3, 4, 255)[i % 4]
            events += [(now, "flip", not face, state), command(now, source=source), (now, "cycle")]
        yield f"restart holds {face}", events, [(face, "estimation")] * 100

        # A missed flip is corrected once, then held through a one-second outage.
        events = start(0.0) + [(0.03, "flip", not face, int(not face)), (2.03, "manual", face)]
        for i in range(50):
            now = 2.03 + i * 0.02
            events += [command(now, source=source), (now, "cycle")]
        yield f"offline correction {face}", events, [(face, "manual")] * 50

        # Corrections and settled replacements apply on the next cycle, with
        # no fresh command needed. Provisional reports cannot undo either.
        events = start(0.0) + [
            command(0.03, source=source), (0.03, "flip", not face, int(not face)),
            (0.03, "manual", face), (0.03, "cycle"),
            (0.05, "flip", not face, 3), (0.05, "cycle"),
            (0.07, "flip", not face, int(not face)), (0.07, "cycle"),
            (0.09, "manual", face), (0.09, "cycle"),
            (0.11, "flip", not face, 2), (0.11, "cycle"),
        ]
        yield f"immediate replacements {face}", events, [
            (face, "manual"), (face, "manual"), (not face, "estimation"),
            (face, "manual"), (face, "manual"),
        ]

    # A fresh drive can inherit the live estimator's retained face even before
    # bus startup. Later provisional reports must not replace that seed.
    events = [(0.0, "flip", True, 3)] + start(0.0)
    events += [(0.03, "flip", False, 2), command(0.03, source=source), (0.03, "cycle")]
    yield "provisional first callback", events, [(True, "estimation")]

    # Explicit upright is an initialized mapping too, not a missing value.
    events = [(0.0, "manual", False), (0.0, "flip", True, 3)] + start(0.0)
    events += [command(0.03, source=source), (0.03, "cycle")]
    yield "manual upright before estimator", events, [(False, "manual")]

    # Astra 16's cold2.py probe: only drive restarts while the classifier is
    # already settled inverted, then reports TRANSITION on a 45-degree slope.
    # Also cover the symmetric face and ON_SIDE with the real classifier.
    from rover_core.flip import FlipClassifier

    for face in (False, True):
        for up, state in (((0.0, 0.7071, -0.7071 if face else 0.7071), "TRANSITION"),
                          ((0.0, 1.0, 0.0), "ON_SIDE")):
            classifier = FlipClassifier()
            for i in range(11):
                classifier.update((0.0, 0.0, -1.0 if face else 1.0), 0.0, 0.05 * i)
            assert classifier.inverted == face
            events = start(0.0)
            for i in range(50):
                now = 0.03 + i * 0.02
                report = classifier.update(up, 0.0, 1.0 + i * 0.02)
                assert report.state == state and report.inverted == face
                events += [(now, "flip", report.inverted, 3 if state == "TRANSITION" else 2),
                           command(now, vy=0.02, source=source), (now, "cycle")]
            yield f"drive restart {state} {face}", events, [(face, "estimation")] * 50


def check_face_updates(params, events, expected, result):
    assert len(result[3:]) == len(expected)
    # Generate wheel-goal truth with only explicit, known-correct faces. This
    # catches changed signs, added stops and changes to steering or speed.
    oracle_events = []
    faces = iter([(False, "manual")] * 3 + expected)
    for event in events:
        if event[1] in {"flip", "manual"}:
            continue
        if event[1] == "cycle":
            face, _ = next(faces)
            oracle_events.append((event[0], "manual", face))
        oracle_events.append(event)
    oracle = reference_trace(params, oracle_events, sim=False)
    for snapshot, truth, (face, source) in zip(result[3:], oracle[3:], expected):
        status = snapshot[0]
        assert status["inverted"] == face and status["flip_source"] == source
        assert status["wheel_write"]["moving"] and not status["wheel_write"]["steering_blocked"]
        assert snapshot[2] == truth[2], "face update changed wheel goals or interrupted motion"


def battery_events():
    def sample(now, voltage, age=0):
        return now, "battery", json.dumps({"status": "ok", "age_ms": age, "battery": {"cell_v": voltage}})

    events = start() + [sample(2.0, 3.1, 501), (2.1, "battery", "{truncated"), sample(2.2, None)]
    for now in (3 + k * 0.5 for k in range(11)):
        events += [command(now), sample(now, 3.2, 500), (now, "cycle")]
    events += [command(8.1), (8.12, "cycle"), command(8.15, source="teleop"), (8.16, "cycle"), (8.7, "cycle"),
               sample(9.0, 3.6), sample(9.5, 3.6, 501), sample(10.0, 3.6)]
    for now in (12 + k * 0.5 for k in range(21)):
        events += [command(now), sample(now, "3.6"), (now, "cycle")]
    return events + [command(22.1), (22.12, "cycle")]


def faults_events(fault):
    return start() + [
        (1.02, "remember", "old_bus"), command(1.10), (1.11, "cycle"),
        (1.12, "fault", fault), (1.12, "cycle"), (1.13, "cycle"), (1.14, "cycle"),
        (1.15, "fault", "none"), command(1.16, reader="old_bus"), (1.17, "cycle"),
        *start(3.2), command(3.23, reader="old_bus"), (3.24, "cycle"), command(3.25), (3.26, "cycle"),
    ]


def steering_events(params, sim=False):
    rng = random.Random(32)
    events = start()
    for index in range(768 if not sim else 400):
        now = 1.1 + index * 0.02
        if index % 9 == 0:
            events.append((now, "flip", (index // 9) % 2, (index // 9) % 5))
        if not sim:
            for wheel in params["wheels"].values():
                events.append((now, "feedback", wheel["steer_id"], rng.randrange(-20, 20), rng.randrange(-8, 8),
                               wheel["steer_zero"] + rng.randrange(-700, 700)))
                events.append((now, "feedback", wheel["drive_id"], rng.randrange(-20, 20), rng.randrange(-70, 70), 0))
        twist = (rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4), rng.uniform(-2.0, 2.0))
        if index % 13 == 0:
            twist = (0.0, 0.0, 0.0)
        elif index % 11 == 0:
            twist = (0.0, 0.25, 0.0)
        events.extend((command(now, *twist), (now, "cycle")))
    return events


def compare(executable, name, params, events, sim=False):
    expected = reference_trace(params, events, sim)
    actual = native_trace(executable, params, events, sim)
    cycle_times = [event[0] for event in events if event[1] == "cycle"]
    assert len(actual) == len(expected)
    for now, got, reference in zip(cycle_times, actual, expected):
        for label, first, second in zip(("status", "wheel feedback", "bus writes"), got, reference):
            if label == "status":
                # Native-only telemetry has its own write-success checks.
                first = {key: value for key, value in first.items()
                         if key not in ("steer_command_deg", "drive_encoders")}
                # The ROS adapters acknowledge receipt; the hardware-free core
                # has no message delivery. Check this field in the ROS contract.
                second = {key: value for key, value in second.items() if key != "manual_face_ack"}
            assert equal(first, second), f"{name} at {now:g} {label}\nC++: {first}\nPython: {second}"
    return actual


def main(executable):
    global REFERENCE
    REFERENCE = load_reference()
    params = yaml.safe_load((PACKAGE / "config" / "rover.yaml").read_text(encoding="utf-8"))["drive"]["ros__parameters"]
    params.update(port="sim")
    assert params["max_drive_raw"] == 70, "ship the E4 wheel-speed cap"
    regression_cycles = 0
    face_scenarios = 0
    for axis in ("roll", "pitch"):
        for source in ("nav", "teleop"):
            config = {**params, "flip_axis": axis}
            events = flip_dropout_events(source)
            result = (compare(executable, f"{axis} {source} flip dropout", config, events) if executable
                      else reference_trace(config, events, sim=False))
            check_flip_dropout(result)
            regression_cycles += len(result)
            # Reproduce the monotonic-zero edge separately from bus startup.
            zero = [(0.0, "flip", 1, 1)] + start(0.0) + [command(0.03, source=source), (0.03, "cycle")]
            result = (compare(executable, f"{axis} {source} flip at zero", config, zero) if executable
                      else reference_trace(config, zero, sim=False))
            assert result[-1][0]["inverted"] and result[-1][0]["wheel_write"]["moving"]
            regression_cycles += len(result)
            for name, events, expected in face_update_cases(source):
                result = (compare(executable, f"{axis} {source} {name}", config, events) if executable
                          else reference_trace(config, events, sim=False))
                check_face_updates(config, events, expected, result)
                regression_cycles += len(result)
                face_scenarios += 1
    cap_events = start() + [command(1.1, 5.0), (1.1, "cycle"),
                            (2.0, "flip", 1, 1), command(2.0, 5.0), (2.0, "cycle")]
    capped = (compare(executable, "shipped E4 cap", params, cap_events) if executable
              else reference_trace(params, cap_events, sim=False))
    for snapshot in capped[-2:]:
        assert max(abs(int(value)) for value in drive_goals(snapshot).split()[3::2]) == 70
    regression_cycles += len(capped)
    if not executable:
        print(f"Passed dropout and {face_scenarios} face-update regressions for roll/pitch and nav/teleop, "
              "including restart, immediate correction and uninterrupted commands.")
        return
    watchdog = watchdog_events()
    steer_id = params["wheels"]["FL"]["steer_id"]
    zero = params["wheels"]["FL"]["steer_zero"]
    out_of_range = (1.5, "feedback", steer_id, 0, 0, zero + 171)
    startup_limit = [(1.0, "feedback", steer_id, 0, 0, zero + 470), (1.0, "cycle"), (1.01, "cycle")]
    align_timeout = startup_limit + [(now, "cycle") for now in (5, 7, 11, 13, 17, 20)]
    symmetric = {**params, "wheel_radius": 0.06, "steer_asymmetric_limits": False, "flip_axis": "pitch",
                 "wheels": {name: {**wheel, "steer_limit_deg": 90.0} for name, wheel in params["wheels"].items()}}
    full = steering_events(params)
    scenarios = [
        ("watchdogs, E-STOP and flip", params, watchdog),
        ("battery cut-off and clear", params, battery_events()),
        ("measured limit while driving and at E-STOP", params,
         start() + [command(1.4), (1.41, "cycle"), out_of_range, (1.51, "cycle"), (1.52, "estop", 1), (1.53, "cycle")]),
        ("steering startup torque sequencing", params,
         startup_limit + [(1.02, "feedback", steer_id, 0, 2, zero + 8), (1.03, "cycle"), (1.04, "cycle")]),
        ("steering startup E-STOP", params, startup_limit + [(1.1, "estop", 1), (1.11, "cycle")]),
        ("steering startup retries", params, align_timeout),
        ("steering startup without alignment", {**params, "align_steering_on_startup": False}, startup_limit),
        ("custom cap", {**params, "max_drive_raw": 30}, full),
        ("full calibrated steering", params, full),
        ("symmetric seam and pitch mapping", symmetric, steering_events(symmetric)),
        *((f"bus {fault} fault", params, faults_events(fault)) for fault in ("read", "steer", "drive", "release")),
    ]
    count = 0
    for name, config, events in scenarios:
        result = compare(executable, name, config, events)
        count += len(result)
        if name == "watchdogs, E-STOP and flip":
            statuses = [snapshot[0] for snapshot in result]
            assert {"nav_timeout", "teleop_timeout", "invalid_command"} <= {s["source"] for s in statuses}
            assert all(not s["wheel_write"]["moving"] for s in statuses if s["estop"])
            assert all(s["wheel_write"]["moving"] for s in statuses if s["flip_state"] in {"ON_SIDE", "TRANSITION"})
        if name == "battery cut-off and clear":
            statuses = [snapshot[0] for snapshot in result]
            assert any(s["battery_critical"] and s["source"] == "battery_critical" for s in statuses)
            assert any(s["battery_critical"] and s["source"] == "teleop" and s["wheel_write"]["moving"] for s in statuses)
            assert not statuses[-1]["battery_critical"] and statuses[-1]["wheel_write"]["moving"]
        if name == "custom cap":
            peak = max(abs(int(write.split()[index])) for _, _, writes in result for write in writes
                       if write.startswith("sync 104 ") for index in (3, 5, 7, 9))
            assert peak == config["max_drive_raw"]
    simulated = compare(executable, "seeded servo simulation", params, steering_events(params, sim=True), sim=True)
    print(f"Matched {count + len(simulated) + regression_cycles} cycles in {len(scenarios) + 10 + face_scenarios} scenarios "
          f"({len(simulated)} with the simulated servo dynamics), and checked Protocol 2.0 packets.")


if __name__ == "__main__":
    main(None if sys.argv[1] == "--reference-only" else sys.argv[1])
