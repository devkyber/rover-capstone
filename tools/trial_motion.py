"""Measure observed progress offline from sim/long_run_trial.py --trace.

Use the simulator's independent position. Keep turns separate from stops.
This measures motion, not the reason for a stop or the validity of a route.
"""
import argparse
import json
import math
from pathlib import Path


def summarize(samples, outbound_s):
    """Accumulate contiguous time per motion class, never bridge missing samples."""
    result = {phase: {"seconds": {}, "longest_s": {}, "distance_m": 0.}
              for phase in ("outbound", "return")}
    previous = None
    span = 0.
    for a, b in zip(samples, samples[1:]):
        dt = b[0] - a[0]
        if dt < 0 or not math.isfinite(dt):
            raise ValueError("trace times must be finite and ordered")
        if not dt:
            continue
        if dt > .5 or a[1] is None or b[1] is None:
            kind, distance = "gap", 0.
        else:
            distance = math.dist(a[1][:2], b[1][:2])
            yaw = abs(math.remainder(b[1][2] - a[1][2], math.tau))
            if not all(map(math.isfinite, (distance, yaw))):
                raise ValueError("invalid simulator pose")
            kind = ("moving" if distance / dt >= .01 else
                    "turning" if yaw / dt >= .05 else "stationary")
        split = min(b[0], max(a[0], outbound_s))
        for phase, duration in (("outbound", split - a[0]), ("return", b[0] - split)):
            if not duration:
                continue
            row = result[phase]
            span = span + duration if (phase, kind) == previous else duration
            previous = phase, kind
            row["seconds"][kind] = row["seconds"].get(kind, 0.) + duration
            row["longest_s"][kind] = max(span, row["longest_s"].get(kind, 0.))
            row["distance_m"] += distance * duration / dt
    return result


def turns(samples, estimator=()):
    """Summarize sustained turns. Unwrap incremental yaw to keep turns over 180°."""
    windows = []
    active = None
    for a, b in zip(samples, samples[1:]):
        dt = b[0] - a[0]
        if not 0 < dt <= .5 or any(p is None for p in (*a[1:4], *b[1:4])):
            active = None
            continue
        delta = [math.degrees(math.remainder(y[2] - x[2], math.tau))
                 for x, y in zip(a[1:4], b[1:4])]
        if abs(delta[0]) < 10 * dt:
            active = None
            continue
        if active is None or active["truth_deg"] * delta[0] < 0:
            active = dict(start=a[0], truth_deg=0., odom_deg=0., slam_deg=0.)
            windows.append(active)
        active["end"] = b[0]
        for key, angle in zip(("truth_deg", "odom_deg", "slam_deg"), delta):
            active[key] += angle
    windows = [w for w in windows if abs(w["truth_deg"]) >= 45]
    for w in windows:
        observations = [obs for obs in estimator if w["start"] <= obs["t"] <= w["end"]]
        if len(observations) >= 2:
            first, last = observations[0], observations[-1]
            if all(isinstance(o.get(k), int) for o in (first, last) for k in ("imu", "gaps")):
                seconds = last["t"] - first["t"]
                if seconds > 0 and last["imu"] >= first["imu"] and last["gaps"] >= first["gaps"]:
                    w["estimator_imu_hz"] = (last["imu"] - first["imu"]) / seconds
                    w["estimator_gaps"] = last["gaps"] - first["gaps"]
    return windows


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trace", type=Path)
    record = json.loads(p.parse_args().trace.read_text(encoding="utf8"))
    result = summarize(record["samples"], record["result"]["outbound_s"])
    result["turns"] = turns(record["samples"], record.get("estimator", []))
    print(json.dumps(result, indent=2))
