"""Exercise the same wait/take and report path with a fake Humble graph."""

from collections import defaultdict, deque
from contextlib import nullcontext
import json
import struct
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch

from tools import latency_budget as latency


BASE_NS = 100 * latency.NS
MS = 1_000_000


def stamp(t):
    sec, ns = divmod(BASE_NS + t * MS, latency.NS)
    return Obj(sec=sec, nanosec=ns)


def header(t, frame="base_link"):
    return Obj(stamp=stamp(t), frame_id=frame)


class Reader:
    def __init__(self, events, clock):
        self.events = deque(sorted(events, key=lambda event: event[0]))
        self.clock = clock
        self.pointer = id(self)

    def __enter__(self):
        # Like rclpy's Destroyable::enter, which returns void.
        pass

    def __exit__(self, *args):
        pass

    def take_message(self, msg_type, raw):
        received, published, message = self.events.popleft()
        assert received <= self.clock[0]
        assert raw == isinstance(message, bytes)
        info = {"source_timestamp": BASE_NS + published * MS} if published is not None else {}
        return message, info


class Graph:
    def __init__(self, events, log_discovered=True):
        self.clock = [0]
        self.events = events
        self.log_discovered = log_discovered
        self.context = Obj(handle=nullcontext())
        self.subscribed = []

    def create_subscription(self, msg_type, topic, callback, qos, raw=False):
        self.subscribed.append(topic)
        return Obj(msg_type=msg_type, raw=raw, handle=Reader(self.events[topic], self.clock))

    def get_publishers_info_by_topic(self, topic):
        assert topic == "/rosout"
        return [Obj(node_name="controller_server")] if self.log_discovered else []

    def wait_set(self, subscriptions, *args):
        assert subscriptions == len(self.subscribed)
        return WaitSet(self.clock)

    def run(self, controller_hz=10.):
        types = {stage.message: stage.message for stage in (*latency.STAGES, latency.LOG)}
        with patch.object(latency.time, "monotonic_ns", lambda: self.clock[0] * MS), \
             patch.object(latency.time, "time_ns", lambda: BASE_NS + self.clock[0] * MS):
            return latency.read_graph(self, self.wait_set, types, "best_effort", latency.Budget(controller_hz), 1, .1)


class WaitSet:
    def __init__(self, clock):
        self.clock = clock
        self.handles = []

    def clear_entities(self):
        self.handles.clear()

    def add_subscription(self, handle):
        self.handles.append(handle)

    def wait(self, timeout_ns):
        latest = self.clock[0] + timeout_ns // MS
        self.clock[0] = min([latest] + [max(self.clock[0], h.events[0][0])
                                      for h in self.handles if h.events])

    def get_ready_entities(self, kind):
        assert kind == "subscription"
        return [h.pointer for h in self.handles if h.events and h.events[0][0] <= self.clock[0]]


def wheel_write(t, source="nav"):
    return Obj(data=json.dumps({"wheel_write": {"stamp_ns": BASE_NS + t * MS, "source": source}}))


def drive_events(depth_age=60):
    events = defaultdict(list)
    for t in range(25, 1100, 100):
        sec, ns = divmod(BASE_NS + (t - 20) * MS, latency.NS)
        raw = b"\0\1\0\0" + struct.pack("<iI", sec, ns)
        events["/camera/camera/depth/image_rect_raw"].append((t - 10, t - 15, raw))
        if t >= 100:
            # The probe receives the cloud after the drive status. DDS source
            # times still put the capture before the monitor's decision.
            events["/depth/collision"].append((t + 15, t - 1, Obj(header=header(t - depth_age))))
        events["/scan_upright"].append((t, t - 2, Obj(header=header(t - 15))))
        events["/cmd_vel_nav"].append((t, t - 3, Obj()))
        events["/cmd_vel_smoothed"].append((t + 1, t, Obj()))
        events["/cmd_vel/autonomy_selected"].append((t + 2, t + 1, Obj()))
        events["/cmd_vel/nav"].append((t + 3, t + 2, Obj()))
        events["/rover/drive_status"].append((t + 8, t + 7, wheel_write(t + 5)))
        events["/rover/wheel_states"].append((t + 9, t + 7, Obj(header=header(t + 6))))
        events["/odometry/local"].append((t + 1, t, Obj(header=header(t - 10))))
        tf = [Obj(header=header(t + 40, "map"), child_frame_id="odom"),
              Obj(header=header(t, "odom"), child_frame_id="base_link")]
        events["/tf"].append((t + 1, t, Obj(transforms=tf)))
    return events


class BudgetTest(unittest.TestCase):
    def test_fake_graph_passes_and_reports_all_stages(self):
        events = drive_events()
        events["/rover/drive_status"].extend([(145, 144, wheel_write(130)),
                                             (150, 149, wheel_write(149, "teleop"))])
        graph = Graph(events)
        report = graph.run()
        self.assertEqual(set(graph.subscribed), {s.topic for s in (*latency.STAGES, latency.LOG)})
        self.assertTrue(report["passed"])
        self.assertEqual(report["sampled_autonomy_writes"], 10)
        self.assertEqual(report["end_to_end"]["depth_collision"]["p90_ms"], 65.)
        self.assertEqual(report["end_to_end"]["scan_upright"]["p90_ms"], 20.)
        self.assertEqual(report["stages"]["d455_depth"]["p90_ms"], 10.)
        self.assertEqual(report["stages"]["map_to_odom"]["p90_ms"], -39.)
        self.assertEqual(report["stages"]["controller"]["p90_ms"], 3.)
        self.assertEqual(report["stages"]["escape_recovery"]["rate_hz"], 0.)
        self.assertIn("(10/10 matched)", latency.table(report))
        json.dumps(report, allow_nan=False)

    def test_stale_captures_cannot_pass_at_full_rate(self):
        report = Graph(drive_events(depth_age=300)).run()
        self.assertTrue(report["checks"]["sensor_delivery"])
        self.assertFalse(report["checks"]["wheel_age"])
        self.assertEqual(report["end_to_end"]["depth_collision"]["p90_ms"], 305.)

    def test_controller_cadence_follows_configuration(self):
        events = drive_events()
        events["/cmd_vel_nav"] = [(t, t - 3, Obj()) for t in range(125, 1100, 125)]
        report = Graph(events).run(controller_hz=8.)
        self.assertTrue(report["checks"]["controller"])
        self.assertEqual(report["targets"]["controller_hz"], 8.)
        self.assertFalse(Graph(events).run()["checks"]["controller"])

    def test_missing_source_times_and_duplicate_captures_are_visible(self):
        events = drive_events()
        events["/depth/collision"] = [(r, p, Obj(header=header(50))) for r, p, _ in events["/depth/collision"]]
        events["/cmd_vel/nav"] = [(r, None, m) for r, _, m in events["/cmd_vel/nav"]]
        report = Graph(events).run()
        self.assertEqual(report["stages"]["depth_collision"]["rate_hz"], 10.)
        self.assertEqual(report["stages"]["depth_collision"]["unique_stamp_hz"], 1.)
        self.assertIsNone(report["stages"][latency.MONITOR]["p90_ms"])
        self.assertEqual(report["end_to_end"]["scan_upright"]["samples"], 0)
        self.assertFalse(report["checks"]["sensor_delivery"])
        self.assertFalse(report["checks"]["wheel_age"])

    def test_logs_and_publish_gaps_fail_controller_check(self):
        events = drive_events()
        events["/cmd_vel_nav"].pop(4)
        events["/rosout"] = [(448, 447, Obj(name="other", msg=latency.MISS_LOG, stamp=stamp(447))),
                             (620, 619, Obj(name="controller_server", msg=latency.MISS_LOG, stamp=stamp(619)))]
        report = Graph(events).run()
        self.assertEqual(report["controller_warnings"], 1)
        self.assertEqual(report["controller_publish_gaps"], 1)
        self.assertFalse(report["checks"]["controller"])
        self.assertFalse(Graph(drive_events(), log_discovered=False).run()["checks"]["controller"])


if __name__ == "__main__":
    unittest.main()
