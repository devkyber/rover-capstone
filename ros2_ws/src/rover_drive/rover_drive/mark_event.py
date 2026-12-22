"""Publish one operator label from a sourced ROS shell."""
import argparse
import getpass
import json
import re
import time

EVENT_TOPIC = "/rover/event_marker"


def marker_json(kind, note, operator, stamp_ns):
    kind = kind.strip()
    operator = operator.strip()
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,39}", kind):
        raise ValueError("kind must start with a letter and use at most 40 letters, digits, _ or -")
    if not operator or len(operator) > 80 or len(note) > 1000:
        raise ValueError("operator must be 1–80 characters and note at most 1000")
    return json.dumps({"kind": kind, "note": note.strip(), "operator": operator, "stamp_ns": stamp_ns})


def main():
    import rclpy
    from rclpy.duration import Duration
    from rclpy.utilities import remove_ros_args
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", help="e.g. contact, near_miss, false_stop, clear_control, or sync")
    parser.add_argument("note", nargs="?", default="")
    parser.add_argument("--operator", default=getpass.getuser())
    args = parser.parse_args(remove_ros_args()[1:])
    try:
        payload = marker_json(args.kind, args.note, args.operator, time.time_ns())
    except ValueError as exc:
        parser.error(str(exc))

    rclpy.init()
    node = rclpy.create_node("mark_event")
    try:
        publisher = node.create_publisher(String, EVENT_TOPIC, 10)
        deadline = time.monotonic() + 3.
        while not publisher.get_subscription_count() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not publisher.get_subscription_count():
            raise SystemExit("No event-marker subscriber found. Check that a run is recording.")
        publisher.publish(String(data=payload))
        if not publisher.wait_for_all_acked(Duration(seconds=2.)):
            raise SystemExit("Event marker sent, but acknowledgement timed out.")
        print(payload)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
