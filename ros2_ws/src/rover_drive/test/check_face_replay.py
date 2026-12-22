"""Astra 19's cold-drive and omitted-settlement wheel-write regressions."""
import itertools
import math
from pathlib import Path
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_drive_equivalence as f
from rover_core.flip import FlipClassifier


def reports(axis, mode):
    classifier = FlipClassifier()
    published, settled = [], []
    last = 0.0
    for j in range(301):
        t = j / 100.0
        if mode == "between":
            angle = min(135.0, t * 100.0) + 10 * math.exp(-math.log(2) * ((t - 1.81) / .155)**2)
        else:
            angle = min(160.0, t * 100.0) - 25 * min(1.0, max(0.0, (t - 1.68) / .32))
        a = math.radians(angle)
        rate, last = abs(a - last) * 100, a
        assert rate < math.radians(120)
        up = (math.sin(a), 0.0, math.cos(a)) if axis == "pitch" else (0.0, math.sin(a), math.cos(a))
        st = classifier.update(up, rate, t)
        state = ("UPRIGHT", "INVERTED", "ON_SIDE", "TRANSITION").index(st.state)
        if state == 1:
            settled.append(t)
        if j % 5 == 0 and (mode != "gap" or t < 1.45 or t >= 2.0):
            stamp = None if st.confirmed_at is None else round((st.confirmed_at + .5) * 10**9)
            published.append((t + .5, "face", st.inverted, state, stamp))
    assert settled and not any(row[3] == 1 for row in published)
    assert all(row[2] and row[3] == 3 for row in published if row[0] >= 2.5)
    return published


def scenarios(axis):
    for face in (False, True):
        classifier = FlipClassifier(inverted=face)
        classifier.update((0.0, 0.0, -1.0 if face else 1.0), 0.0, .4)
        slope = []
        for j in range(20):
            st = classifier.update((0.0, .7071, -.7071 if face else .7071), 0.0, .55 + .05 * j)
            assert st.state == "TRANSITION" and st.inverted == face
            slope.append((.55 + .05 * j, "face", face, 3, round(st.confirmed_at * 10**9)))
        yield f"clean {face}", face, slope, .56
        for when, name in ((.505, "old-first"), (.555, "old-last")):
            yield f"{name} {face}", face, slope + [(when, "correction", not face, 100000000)], .56
    for mode in ("between", "gap"):
        yield mode, True, reports(axis, mode), 2.5


def main(executable):
    f.REFERENCE = f.load_reference()
    params = yaml.safe_load((f.PACKAGE / "config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    count = cycles = 0
    for axis, source, sim in itertools.product(("roll", "pitch"), ("nav", "teleop"), (False, True)):
        config = dict(params, port="sim", flip_axis=axis)
        for name, face, incoming, begin in scenarios(axis):
            warmup = [(j / 50.0, "cycle") for j in range(round(begin * 50))]
            commands = [event for j in range(50) for event in (
                f.command(round(begin + .02 * j, 7), vy=.02, source=source),
                (round(begin + .02 * j, 7), "cycle"))]
            events = sorted(warmup + incoming + commands, key=lambda e: e[0])
            oracle = sorted(warmup + [(0.0, "correction", face, 0)] + commands, key=lambda e: e[0])
            expected = f.reference_trace(config, oracle, sim)[-50:]
            rows = (f.compare(executable, f"{axis} {source} {name} {sim}", config, events, sim) if executable
                    else f.reference_trace(config, events, sim))[-50:]
            assert len(rows) == len(expected) == 50
            for row, truth in zip(rows, expected):
                assert row[0]["inverted"] == face, (axis, source, name)
                assert row[0]["wheel_write"]["moving"], (axis, source, name)
                assert f.equal(row[1:], truth[1:]), (axis, source, name, row, truth)
            count += 1
            cycles += len(rows)
    assert count == 64
    print(f"Astra 19: {count} roll/pitch, nav/teleop, fixed/sim cases; {cycles} moving cycles, zero wrong writes")


if __name__ == "__main__":
    main(None if sys.argv[1] == "--reference-only" else sys.argv[1])
