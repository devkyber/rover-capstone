"""Read-only timing comparison for closed Station MCAP bags on the Jetson."""
import json
import math
from pathlib import Path
import statistics
import struct
import sys

TOPICS = ["wheel_states", "platform_status", "mission_status", "drive_status",
          "depth_status", "station_link_status"]


def analyze(path):
    import rosbag2_py as bag
    r = bag.SequentialReader()
    r.open(bag.StorageOptions(uri=str(path), storage_id="mcap"), bag.ConverterOptions("", ""))
    r.set_filter(bag.StorageFilter(topics=["/rover/" + key for key in TOPICS]))
    rows = {}
    state = "UNKNOWN"
    last = None
    while r.has_next():
        name, raw, stamp = r.read_next()
        key = name.split("/")[-1]
        if key == "wheel_states":
            sec, ns = struct.unpack_from("<II", raw, 4)
            ts = sec * 10**9 + ns
            message = {}
        else:
            end = 7 + struct.unpack_from("<I", raw, 4)[0]
            message = json.loads(raw[8:end])
        if key == "mission_status":
            state = message.get("state", "UNKNOWN")
        fields = rows.setdefault(state, {})
        def add(label, value):
            if isinstance(value, (int, float)) and math.isfinite(value):
                fields.setdefault(label, []).append(value)
        if key == "wheel_states":
            if last and last[0] == state and ts > last[1]:
                add("wheel_dt_ms", (ts-last[1])/1e6)
            last = state, ts
        elif key == "platform_status":
            cpu = message.get("cpu_pct_by_core", {})
            values = [p for p in cpu.values() if isinstance(p, (int, float))]
            if values:
                add("cpu_pct", statistics.mean(values))
        elif key == "depth_status":
            add("depth_age_ms", message.get("capture_age_at_publish_ms"))
        elif key == "station_link_status":
            add("rtt_ms", message.get("rtt_ms"))
        elif key == "drive_status":
            add("moving", int((message.get("wheel_write") or {}).get("moving", False)))
    return {k: {n: summary(a) for n, a in v.items()} for k, v in rows.items() if k != "UNKNOWN"}


def summary(values):
    a = sorted(values)
    return dict(samples=len(a), mean=round(statistics.mean(a), 2),
                p95=round(a[math.ceil(.95*len(a))-1], 2), max=round(a[-1], 2))


if __name__ == "__main__":
    for name in sys.argv[1:]:
        print(json.dumps({Path(name).parent.name: analyze(name)}))
