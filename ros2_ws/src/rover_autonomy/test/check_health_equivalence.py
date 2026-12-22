"""Compare native and reference health over late scans, resets and inverted decisions."""
import math
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_autonomy.inverted_health import inverted_report, scan_quality
from rover_autonomy.localization_health import LEVELS, LocalizationHealth, correction, stamp_ns


def verify(executable, events):
    model = LocalizationHealth()
    expected = []
    quality = report = None
    for event in events:
        action, *args = event
        if action == "scan":
            model.scan(*args)
        elif action == "tf":
            now, stamp, delay, *pose = args
            model.tf(now, stamp, tuple(pose), delay)
        elif action == "pose":
            now, stamp, delay, *values = args
            cov = [0.] * 36
            for i, v in zip((0, 1, 6, 7, 35), values):
                cov[i] = v
            model.covariance(now, stamp, cov, delay)
        elif action == "report":
            report = model.update(*args)
            fields = ("scan_hz", "scan_age_s", "map_odom_age_s", "jump_age_s", "covariance_age_s", "jump_m",
                      "jump_deg", "trigger_jump_m", "trigger_jump_deg", "xy_sigma_m", "yaw_sigma_deg")
            expected.append([LEVELS.index(report["state"]), LEVELS.index(report["observed_state"]),
                             int(report["covariance_fresh"]), *(report[k] for k in fields), *report["reasons"]])
        elif action == "quality":
            minimum_angle, step, minimum, maximum, height, x, y, offset, sign, count, *ranges = args
            assert count == len(ranges)
            quality = scan_quality(ranges, minimum_angle, step, minimum, maximum, height, (x, y, 0.), offset, sign)
            expected.append(list(quality.values()))
        elif action == "inverted":
            episode, now, native, match, verified, near = args
            decision = inverted_report(episode, now, quality, (match, .55) if match else None, report,
                                       native, near_fit=bool(near), verified=(verified, .68) if verified else None)
            expected.append([int(decision["state"] == "ok"), decision["reason"]])

    lines = "\n".join(" ".join(map(str, event)) for event in events)
    completed = subprocess.run([str(Path(executable).resolve())], input=lines, text=True, capture_output=True, check=True)
    actual = [line.split() for line in completed.stdout.splitlines()]
    assert len(actual) == len(expected), (len(actual), len(expected))
    for got, want in zip(actual, expected):
        assert len(got) == len(want), (got, want)
        for a, b in zip(got, want):
            if isinstance(b, (int, float)):
                assert math.isclose(float(a), b, rel_tol=1e-10, abs_tol=1e-10), (got, want)
            else:
                assert a == ("null" if b is None else b), (got, want)
    return len(actual)


def fixture():
    events = [("report", 0.)]
    for i in range(1, 65):
        now = i / 10
        stamp = round(now * 1e9)
        events.extend([("scan", now, stamp - 100_000_000, .1 + .32 * (i % 4 == 0)),
                       ("tf", now, stamp, 0., .75 if i >= 30 else .0, 0., .3 if i >= 30 else 0.)])
        if i in (5, 27, 35, 50, 61):
            events.append(("pose", now, stamp, .02, .14 if i == 27 else .015, .01, .01, .04, .0003))
        events.append(("report", now))
    return [*events, ("quality", -.2, .1, .05, 4., .09, -.2, .1, 0., -1,
                      10, math.inf, math.nan, .44, 1.1, .3, 1.5, 2., 3., 1., .09),
            ("inverted", 5_000_000_000, 6.4, 6_100_000_000, 0, 0, 0),
            ("inverted", 5_000_000_000, 6.4, 0, 6_100_000_000, 6_200_000_000, 0),
            ("inverted", 5_000_000_000, 6.4, 0, 6_200_000_000, 6_200_000_000, 0),
            ("inverted", 5_000_000_000, 6.4, 0, 0, 0, 1),
            ("inverted", 5_000_000_000, 6.4, 0, 0, 0, 0),
            ("report", 9.3), ("report", 0.)]


def bag_fixture(path):
    from mcap_ros2.reader import read_ros2_messages

    events = []
    start = None
    next_report = 0.
    for entry in read_ros2_messages(str(path), topics=["/scan_upright", "/tf", "/pose"]):
        if start is None:
            start = entry.log_time_ns - 10_000_000_000
        now = (entry.log_time_ns - start) * 1e-9
        msg = entry.ros_msg
        topic = entry.channel.topic
        if topic == "/tf":
            for tf in msg.transforms:
                if (tf.header.frame_id, tf.child_frame_id) == ("map", "odom") and (pose := correction(tf)):
                    stamp = stamp_ns(tf.header) - start
                    events.append(("tf", now, stamp, now - stamp * 1e-9, *pose))
        elif topic == "/scan_upright":
            stamp = stamp_ns(msg.header) - start
            events.append(("scan", now, stamp, now - stamp * 1e-9))
        elif msg.header.frame_id == "map":
            stamp = stamp_ns(msg.header) - start
            cov = [msg.pose.covariance[i] for i in (0, 1, 6, 7, 35)]
            if all(map(math.isfinite, cov)):
                events.append(("pose", now, stamp, now - stamp * 1e-9, *cov))
        if now >= next_report:
            events.append(("report", now))
            next_report = now + .2
    assert {"scan", "tf", "pose", "report"} <= {event[0] for event in events}
    return events


if __name__ == "__main__":
    events = bag_fixture(sys.argv[2]) if len(sys.argv) > 2 else fixture()
    print(f"Localization health parity passed for {verify(sys.argv[1], events)} reports")
