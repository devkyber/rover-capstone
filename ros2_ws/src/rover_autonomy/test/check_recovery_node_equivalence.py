"""Exercise both standalone selectors against the Python ROS reference."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

INPUTS = {
    "/tf_static": TFMessage,
    "/scan_upright": LaserScan,
    "/odometry/local": Odometry,
    "/local_costmap/published_footprint": PolygonStamped,
    "/rover/drive_status": String,
    "/rover/mission_status": String,
    "/rover/mission/command": String,
    "/rover/estop": Bool,
    "/cmd_vel_nav": Twist,
    "/cmd_vel_smoothed": Twist,
    "/cmd_vel/behavior_requested": Twist,
    "/depth/floor_support": OccupancyGrid,
    "/depth/guard": PointCloud2,
    "/depth/collision": PointCloud2,
    "/global_costmap/costmap": OccupancyGrid,
    "/local_costmap/costmap": OccupancyGrid,
    "cmd_vel/final_approach": TwistStamped,
}
OUTPUTS = {
    "/cmd_vel/autonomy_selected": Twist,
    "/cmd_vel/escape": Twist,
    "/rover/escape_event": String,
    "cmd_vel/smoother_requested": Twist,
}


def cmd(x=0., y=0., yaw=0.):
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = x, y, yaw
    return msg


def value(msg):
    return msg.data if isinstance(msg, String) else (msg.linear.x, msg.linear.y, msg.angular.z)


class Fixture:
    def __init__(self, ros, executable, backup):
        self.ros = ros
        self.backup = backup
        self.processes = []
        self.pubs = {}
        self.subs = []
        self.messages = {}
        self.prefix = f"/selector_parity_{os.getpid()}_{int(backup)}"
        module = "backup_selector" if backup else "escape_node"
        python = [sys.executable, "-c", f"from rover_autonomy.{module} import main; main()"]
        outputs = {**OUTPUTS, **({"/cmd_vel_nav": Twist} if backup else {})}
        inputs = {k: t for k, t in INPUTS.items() if backup or k not in (
            "/cmd_vel/behavior_requested", "/local_costmap/costmap")}
        try:
            for side, command in (("python", python), ("native", [str(Path(executable).resolve())])):
                ns = f"{self.prefix}/{side}"
                mapped = {topic: ns + "/" + topic.lstrip("/") for topic in inputs.keys() | outputs.keys()}
                args = ["--ros-args", "-r", "__ns:=" + ns]
                for topic, target in mapped.items():
                    if topic.startswith("/"):
                        args += ["-r", f"{topic}:={target}"]
                for name, param in (("sensor_timeout_s", 1.0), ("wedged_s", .4), ("mission_timeout_s", 5.)):
                    args += ["-p", f"{name}:={param}"]
                self.processes.append(subprocess.Popen([*command, *args]))
                for topic, cls in inputs.items():
                    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                    qos = {
                        "/tf_static": latched,
                        "/rover/estop": latched,
                        "/scan_upright": qos_profile_sensor_data,
                        "/rover/drive_status": QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                    }.get(topic, 10)
                    self.pubs.setdefault(topic, []).append(ros.create_publisher(cls, mapped[topic], qos))
                for topic, cls in outputs.items():
                    inbox = self.messages.setdefault(topic, [[], []])[len(self.processes) - 1]
                    self.subs.append(ros.create_subscription(cls, mapped[topic], inbox.append, 10))
            self.wait(lambda: all(p.get_subscription_count() for pubs in self.pubs.values() for p in pubs)
                      and all(ros.count_publishers(s.topic_name) for s in self.subs), 10.)
        except BaseException:
            self.close()
            raise

    def wait(self, done, timeout=2.):
        until = time.monotonic() + timeout
        while not done() and time.monotonic() < until:
            assert all(p.poll() is None for p in self.processes), "selector process exited"
            rclpy.spin_once(self.ros, timeout_sec=.025)
        assert done(), "timed out waiting for selector"

    def settle(self, seconds=.06):
        until = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() >= until, seconds + .2)

    def send(self, topic, msg):
        for p in self.pubs[topic]:
            p.publish(msg)

    def expect(self, topic, wanted, action, timeout=2.):
        inboxes = self.messages[topic]
        offsets = [len(inbox) for inbox in inboxes]
        action()

        def equal(msg):
            actual = value(msg)
            if isinstance(wanted, str):
                return actual == wanted
            return all(math.isclose(a, b, abs_tol=1e-8) for a, b in zip(actual, wanted))

        try:
            self.wait(lambda: all(any(equal(m) for m in inbox[i:]) for inbox, i in zip(inboxes, offsets)), timeout)
        except AssertionError as error:
            raise AssertionError((topic, wanted, [[value(m) for m in inbox[i:]]
                                                 for inbox, i in zip(inboxes, offsets)])) from error

    def clock(self):
        return self.ros.get_clock().now().to_msg()

    def fixed_tf(self):
        transforms = []
        for parent, child in (("odom", "base_link"), ("base_link", "laser_fixture")):
            tf = TransformStamped(child_frame_id=child)
            tf.header.frame_id, tf.header.stamp = parent, self.clock()
            tf.transform.rotation.w = 1.
            transforms.append(tf)
        self.send("/tf_static", TFMessage(transforms=transforms))

    def scan(self, rear=4., front=.9):
        msg = LaserScan(angle_min=-math.pi, angle_increment=math.tau / 120,
                        range_min=.05, range_max=8., ranges=[4.] * 120)
        msg.header.frame_id, msg.header.stamp = "laser_fixture", self.clock()
        msg.ranges[0], msg.ranges[60] = rear, front
        self.send("/scan_upright", msg)

    def publish_sensors(self, speed, collision=True):
        self.send("/rover/drive_status", String(data='{"ready":true,"estop":false}'))
        self.scan()
        msg = Odometry()
        msg.header.stamp = self.clock()
        msg.pose.pose.orientation.w = 1.
        msg.twist.twist.linear.x = speed
        self.send("/odometry/local", msg)
        footprint = PolygonStamped()
        footprint.header.frame_id, footprint.header.stamp = "base_link", self.clock()
        footprint.polygon.points = [Point32(x=x, y=y) for x, y in (
            (.21, .26), (.21, -.26), (-.21, -.26), (-.21, .26))]
        self.send("/local_costmap/published_footprint", footprint)
        self.empty_depth_guard(collision)

    def sensors(self, speed=.1):
        self.publish_sensors(speed)
        self.settle()

    def floor(self, value):
        msg = OccupancyGrid(data=[value] * 32)
        msg.header.frame_id, msg.header.stamp = "base_link", self.clock()
        msg.info.width, msg.info.height, msg.info.resolution = 4, 8, .08
        msg.info.origin.position.x, msg.info.origin.position.y = .26, -.32
        msg.info.origin.orientation.w = 1.
        self.send("/depth/floor_support", msg)

    def reverse_clearance(self):
        grid = OccupancyGrid(data=[0] * 400)
        grid.header.frame_id, grid.header.stamp = "odom", self.clock()
        grid.info.width, grid.info.height, grid.info.resolution = 20, 20, .1
        grid.info.origin.position.x = grid.info.origin.position.y = -1.
        grid.info.origin.orientation.w = 1.
        self.send("/global_costmap/costmap", grid)
        if self.backup:
            self.send("/local_costmap/costmap", grid)
        self.settle()

    def empty_depth_guard(self, collision=True):
        from rover_autonomy.depth_obstacles import xy_cloud
        from std_msgs.msg import Header
        import numpy as np

        cloud = xy_cloud(Header(frame_id="base_link", stamp=self.clock()), np.empty((0, 2)), .1)
        self.send("/depth/guard", cloud)
        if collision:
            self.last_cloud = cloud
            self.send("/depth/collision", cloud)

    def trace(self):
        selected = "/cmd_vel/autonomy_selected"
        requested = "cmd_vel/smoother_requested"
        smoothed = "/cmd_vel_smoothed"
        self.fixed_tf()
        self.settle()
        self.expect(selected, (0., 0., 0.), lambda: self.send(smoothed, cmd(.25)))
        self.sensors()
        self.send("/rover/mission_status", String(data=json.dumps({"state": "GOTO", "goal": [1., 0.]})))
        self.settle()
        self.expect(selected, (.12, 0., 0.), lambda: self.send(smoothed, cmd(.25)))
        # The native delivery guard must veto a duplicate collision frame
        # even while odometry, scan and retained braking data stay fresh.
        self.settle(1.1)
        self.publish_sensors(.1, collision=False)
        self.send("/depth/collision", self.last_cloud)
        self.settle()
        native = self.messages[selected][1]
        before = len(native)
        self.pubs[smoothed][1].publish(cmd(.25))
        self.wait(lambda: len(native) > before)
        self.settle()
        assert all(value(m) == (0., 0., 0.) for m in native[before:])
        self.sensors()
        self.floor(0)
        self.settle()
        self.expect(selected, (.25, .02, .01), lambda: self.send(smoothed, cmd(.25, .02, .01)))
        self.expect(requested, (.20, 0., 0.), lambda: self.send("/cmd_vel_nav", cmd(.20)))

        final = TwistStamped(twist=cmd(.07, -.01, .05))
        final.header.frame_id, final.header.stamp = "base_link", self.clock()
        self.expect(requested, (.07, -.01, .05), lambda: self.send("cmd_vel/final_approach", final))
        before = list(map(len, self.messages[requested]))
        self.send("/cmd_vel_nav", cmd(.31))
        self.settle()
        assert list(map(len, self.messages[requested])) == before
        self.send("/rover/mission_status", String(data='{"state":"EXPLORE","goal":[1,0]}'))
        self.expect(requested, (0., 0., 0.), lambda: None)

        self.sensors()
        self.floor(50)
        self.settle()
        self.expect(selected, (.12, 0., 0.), lambda: self.send(smoothed, cmd(.3)))
        self.floor(0)
        self.settle()
        self.expect(selected, (.3, 0., 0.), lambda: self.send(smoothed, cmd(.3)))

        if self.backup:
            behavior = "/cmd_vel/behavior_requested"
            self.empty_depth_guard()
            self.settle()
            self.expect("/cmd_vel_nav", (0., 0., 0.), lambda: self.send(behavior, cmd(-.08)))
            self.reverse_clearance()
            self.expect("/cmd_vel_nav", (-.08, 0., 0.), lambda: self.send(behavior, cmd(-.08)))
            self.expect("/cmd_vel_nav", (0., 0., 0.), lambda: self.send(behavior, cmd(-.08, .01)))
            self.scan(rear=.33)
            self.settle()
            self.expect("/cmd_vel_nav", (0., 0., 0.), lambda: self.send(behavior, cmd(-.08)))

        self.expect(selected, (0., 0., 0.),
                    lambda: self.send("/rover/mission/command", String(data='{"action":"pause"}')))
        self.expect(selected, (0., 0., 0.), lambda: self.send(smoothed, cmd(.3)))
        self.sensors(0.)
        self.send("/rover/mission/command", String(data='{"action":"resume"}'))
        self.settle()
        self.send("/rover/mission_status", String(data='{"state":"EXPLORE","goal":[1,0]}'))
        self.floor(0)
        self.settle()
        self.expect(selected, (.25, 0., 0.), lambda: self.send(smoothed, cmd(.25)))
        # Keep the observations current through the wedged delay and recovery tick.
        observations = self.ros.create_timer(.1, lambda: self.publish_sensors(0.))
        try:
            self.expect("/cmd_vel/escape", (-.06, 0., 0.), lambda: self.publish_sensors(0.))
        finally:
            self.ros.destroy_timer(observations)
        self.expect("/rover/escape_event", "escape ended: obstacle in remaining slide", lambda: self.scan(rear=.33))

    def close(self):
        for proc in self.processes:
            if proc.poll() is None:
                proc.terminate()
        for proc in self.processes:
            try:
                proc.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        for sub in self.subs:
            self.ros.destroy_subscription(sub)
        for pubs in self.pubs.values():
            for pub in pubs:
                self.ros.destroy_publisher(pub)


if __name__ == "__main__":
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = str(60 + os.getpid() % 30)
    rclpy.init(args=[])
    ros = rclpy.create_node("selector_parity")
    try:
        for backup, exe in enumerate(sys.argv[1:]):
            case = Fixture(ros, exe, bool(backup))
            try:
                case.trace()
            finally:
                case.close()
    finally:
        ros.destroy_node()
        rclpy.shutdown()
    print("Both native selectors matched the Python ROS command and recovery trace")
