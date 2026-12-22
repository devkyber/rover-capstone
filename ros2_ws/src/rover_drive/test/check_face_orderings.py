"""Bounded exhaustive face arbitration, using an independent evidence oracle.

Enumerate all 360 orderings of D(rive restart), E(stimator restart), M(anual
delivery), B(egin dropout), F(ace confirmation), R(esume), with B before R.
Cross with both restart switches, absent/latched/stale/fresh corrections,
dropout present/absent, initial/correction faces, change/reconfirmation,
ON_SIDE/TRANSITION and observed/omitted settlement. Each of the 368,640
histories checks every event boundary, late old reports and equal-time ties.
Another 6,912 histories cross missing stamps, 0/2.07/5-second delivery
delays, ROS clock rewind, alignment-only TRANSITION and drive restart.

The Python callbacks and native drive see identical evidence. The oracle
selects the maximum (source timestamp, operator priority) from *all delivered
confirmations since drive boot*. An unobservable physical face after loss of
all evidence is explicitly the Layer 0 upright default, never a wheel gate.
Native checks also compare every steering/velocity write with swerve goals
for the oracle face, for both axes and command sources, with the shipped YAML.
"""
import itertools
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace as Msg

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_drive_equivalence as f


def enumerate_histories(emit):
    drive_node = f.REFERENCE[0]
    node = Msg()
    histories = checks = 0

    def boot():
        node.inverted = False
        node._face_stamp_ns = None
        node._face_clock_epoch = 'fixture-boot'
        node._manual_face_ack = None
        node.flip_source = "manual"
        node.flip_state_name = "UPRIGHT"
        evidence.clear()
        emit("1 boot\n")

    def manual(value):
        if value is None:
            return
        stamp, _, face = value
        sec, nsec = divmod(getattr(node, 'report_wall_ns', stamp or 0), 10**9)
        drive_node.DriveNode._on_manual(node, Msg(inverted=face,
            header=Msg(stamp=Msg(sec=sec, nanosec=nsec)),
            face_confirmed=stamp is not None, face_stamp_ns=stamp or 0,
            face_clock_epoch='fixture-boot'))
        if stamp is not None:
            evidence.append(value)
        emit(f"1 correction {int(face)} {stamp if stamp is not None else 'none'}\n")

    def report(value, state):
        face, stamp = value
        sec, nsec = divmod(getattr(node, 'report_wall_ns', stamp or 0), 10**9)
        drive_node.DriveNode._on_flip(node, Msg(
            header=Msg(stamp=Msg(sec=sec, nanosec=nsec)),
            inverted=face, state=state, face_confirmed=stamp is not None, face_stamp_ns=stamp or 0,
            face_clock_epoch='fixture-boot'))
        if stamp is not None:
            evidence.append((stamp, 0, face))
        emit(f"1 face {int(face)} {state} {stamp if stamp is not None else 'none'}\n")

    def check():
        nonlocal checks
        winner = max(evidence, default=(0, 1, False))
        face, source = winner[2], "manual" if winner[1] else "estimation"
        assert (node.inverted, node.flip_source) == (face, source), (case, order, evidence)
        emit(f"1 verify {int(face)} {source} SOURCE\n")
        checks += 1

    dimensions = itertools.product(
        (False, True), (False, True), ("none", "latched", "stale", "fresh"),
        (False, True), (False, True), (False, True), (False, True), (2, 3), (False, True))
    orders = [p for p in itertools.permutations("DEMBFR") if p.index("B") < p.index("R")]
    assert len(orders) == 360
    for case in dimensions:
        restart_drive, restart_estimator, correction, dropout, initial, corrected, change, state, exposed = case
        for order in orders:
            histories += 1
            evidence = []
            retained = (initial, 10)
            cached = ((5 if correction == "latched" else 9), 1, corrected) if correction in ("latched", "stale") else None
            disconnected = False
            boot()
            manual(cached)
            report(retained, int(initial))
            check()
            for moment, event in enumerate(order, 20):
                if event == "D" and restart_drive:
                    boot()
                    manual(cached)  # DDS replays its original click time.
                elif event == "E" and restart_estimator:
                    retained = (False, None)  # default has no confirmation.
                elif event == "M":
                    if correction == "fresh":
                        cached = (moment, 1, corrected)
                    manual(cached)
                elif event == "B" and dropout:
                    disconnected = True
                elif event == "R":
                    disconnected = False
                elif event == "F":
                    retained = (not initial if change else initial, moment)
                if not disconnected:
                    observed_state = int(retained[0]) if event == "F" and exposed else state
                    report(retained, observed_state)
                check()
            # Delayed delivery of an old confirmation must not undo a fresh one.
            report((initial, 0), state)
            check()
            # Cross-topic ties resolve the same way in both delivery orders.
            manual((100, 1, corrected))
            report((not corrected, 100), state)
            check()
            report((not corrected, 101), state)
            manual((101, 1, corrected))
            check()
    assert histories == 368640
    # Cross source events and delivery delays independently. ROS report time
    # rewinds while the common steady source clock continues. Alignment-only
    # TRANSITION is a face decision even without any settled classification.
    extended = 0
    dimensions = itertools.product(
        (False, True), (False, True), (False, True), (False, True),
        (0, 1, 2, 3), (0, -5_000_000_000),
        itertools.product((0, 2_070_000_000, 5_000_000_000), repeat=3))
    for case in dimensions:
        initial, corrected, align_only, restart_drive, missing, rewind, delays = case
        # A physical alignment, a click, and a later inversion. Missing stamps
        # are invalid evidence, never repaired from the report or arrival time.
        alignment = (initial, None if missing & 1 else 1_000_000_000)
        click = (None if missing & 2 else 1_100_000_000, 1, corrected)
        settled = (not initial, 1_200_000_000)
        events = [(1_000_000_000 + delays[0], 'A'),
                  (1_100_000_000 + delays[1], 'M'),
                  (1_200_000_000 + delays[2], 'F'),
                  (3_000_000_000, 'D')]
        for reverse_ties in (False, True):
            order = sorted(events, key=lambda item: (item[0], item[1]), reverse=False)
            if reverse_ties:
                order = sorted(events, key=lambda item: (item[0], -ord(item[1])))
            extended += 1
            evidence = []
            boot()
            for receipt, event in order:
                # This is deliberately unrelated to the evidence stamp.
                node.report_wall_ns = receipt + rewind
                emit(f'1 wall {node.report_wall_ns}\n')
                if event == 'A':
                    report(alignment, 3)
                elif event == 'M':
                    manual(click)
                elif event == 'F' and not align_only:
                    report(settled, 1 if settled[0] else 0)
                elif event == 'D' and restart_drive:
                    boot()
                    manual(click)
                check()
            report(alignment if align_only else settled, 3)
            manual(click)  # latched and delayed duplicates retain source time
            check()
    assert extended == 6912
    histories += extended
    return histories, checks


def header(params):
    keys = ("align_steering_on_startup", "wheel_radius", "max_drive_raw", "steer_hold_speed", "steer_deadband_deg",
            "steer_asymmetric_limits", "flip_axis", "nav_timeout_s", "teleop_timeout_s", "teleop_priority_s",
            "battery_critical_cell_v", "battery_critical_hold_s", "battery_clear_cell_v", "battery_clear_s",
            "current_lsb_amp", "steer_profile_velocity", "steer_profile_accel")
    wheel_keys = ("drive_id", "steer_id", "x", "y", "drive_sign", "steer_sign", "steer_zero",
                  "steer_limit_deg", "offset", "steer_inward_limit_deg")
    return "\n".join([f.atoms([False] + [params[k] for k in keys])] + [
        f.atoms(params["wheels"][name][k] for k in wheel_keys) for name in f.NAMES]) + "\n"


def main(executable):
    f.REFERENCE = f.load_reference()
    params = yaml.safe_load((f.PACKAGE / "config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "events.txt"
        with path.open("w", encoding="ascii", newline="\n") as stream:
            histories, checks = enumerate_histories(stream.write)
        print(f"Python: {histories} histories, {checks} boundary checks", flush=True)
        if executable:
            for axis, source in itertools.product(("roll", "pitch"), ("nav", "teleop")):
                candidate = Path(directory) / "input.txt"
                with candidate.open("w", encoding="ascii", newline="\n") as out, path.open(encoding="ascii") as events:
                    out.write(header(dict(params, flip_axis=axis)))
                    for line in events:
                        out.write(line.replace("SOURCE", source))
                with candidate.open("r", encoding="ascii") as data:
                    result = subprocess.run([str(Path(executable).resolve())], stdin=data, capture_output=True, text=True)
                assert result.returncode == 0, f"{axis} {source}: {result.stdout} {result.stderr}"
                assert result.stdout.strip() == f"Verified {checks} face selections and moving wheel writes", result.stdout
                print(f"Native {axis} {source}: {result.stdout.strip()}", flush=True)


if __name__ == "__main__":
    main(None if sys.argv[1] == "--reference-only" else sys.argv[1])
