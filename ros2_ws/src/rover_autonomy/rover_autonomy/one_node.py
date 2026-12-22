"""Single writer of pilot requests. The selector and monitor own final delivery."""
from array import array
import json
import math
from pathlib import Path as FilePath
import os
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rover_interfaces.msg import Decision
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .mission_recovery import drive_reports_battery_critical, drive_reports_estop
from .mission_state import drive_deadline


def planar(tf):
    q = tf.rotation
    return (tf.translation.x, tf.translation.y,
            math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)))


class OneNode(Node):
    def __init__(self):
        super().__init__("mission")
        from .one.session import Session
        p = self.declare_parameter
        self.session = Session(p("max_speed", 0.).value, p("deadline", 0.).value)
        if self.session.pilot.max_speed <= 0 or self.session.deadline <= 0:
            raise ValueError("drive geometry and command deadline required")
        front = p("front_camera_only", False).value
        self.low_cell = p("low_cell_v", 3.55).value
        self.low_soc = p("low_soc", .2).value
        self.drive_until = self.manual_until = 0.
        self.estop = self.drive_estop = self.critical = False
        self.pending = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.broadcaster = TransformBroadcaster(self)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.velocity = self.create_publisher(Twist, "/cmd_vel_nav", 1)
        self.stamped = self.create_publisher(TwistStamped, "/rover/pilot_request", 1) if front else None
        self.report = self.create_publisher(String, "/rover/mission_status", 1)
        self.decisions = self.create_publisher(Decision, "/rover/decision", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", latched)
        self.plan = self.create_publisher(Path, "/plan", 1)
        self.footprint = self.create_publisher(PolygonStamped, p("footprint_topic", "").value, 1)
        x, y = p("half", [0., 0.]).value
        if front:
            from .one.front import FrontView
            self.session.pilot.front = FrontView(y, half_length=x)
            self.create_subscription(OccupancyGrid, "/depth/floor_support", self.floor, sensor)
        self.box = PolygonStamped()
        self.box.header.frame_id = "base_link"
        self.box.polygon.points = [Point32(x=i, y=j) for i, j in ((x,y), (x,-y), (-x,-y), (-x,y))]
        self.create_subscription(String, "/rover/drive_status", self.on_drive, sensor)
        self.create_subscription(Bool, "/rover/estop", self.on_estop, latched)
        self.create_subscription(Twist, "/cmd_vel/teleop", self.on_manual, sensor)
        self.create_subscription(String, "/rover/mission/command", self.command, 10)
        self.create_subscription(String, "/rover/battery", self.battery, 1)
        self.create_subscription(LaserScan, "/scan_upright", self.scan, sensor)
        self.create_subscription(PointCloud2, "/depth/motion_samples",
                                 lambda m: self.depth("motion", m), sensor)
        for key in ("objects", "drop_lips"):
            self.create_subscription(PointCloud2, "/depth/" + key,
                                     lambda m, k=key: self.depth(k, m), latched)
        self.create_timer(.01, self.process)
        self.create_timer(.2, self.status)
        self.create_timer(.5, self.publish_plan)
        self.create_timer(1., self.publish_map)
        self.elapsed = 0.
        self.count = 0

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def ready(self):
        return (self.manual_until <= time.monotonic() < self.drive_until
                and not (self.estop or self.drive_estop or self.critical))

    def publish_request(self, cmd, source=None):
        # The physical selector consumes only the stamped stream. Preserve
        # /cmd_vel_nav for recorded comparisons and the simulator.
        if self.stamped is not None:
            msg = TwistStamped(twist=cmd)
            msg.header.frame_id = "base_link"
            if source is not None:
                msg.header.stamp = source
            self.stamped.publish(msg)
        self.velocity.publish(cmd)

    def halt(self, action="cancel"):
        self.session.command({"action": action}, False)
        self.publish_request(Twist())
        self.status()

    def on_drive(self, msg):
        self.drive_until = drive_deadline(msg.data)
        self.drive_estop = drive_reports_estop(msg.data)
        self.critical = drive_reports_battery_critical(msg.data)
        if not self.ready() and self.session.pilot.mode in ("goto", "explore", "home"):
            self.halt()

    def on_estop(self, msg):
        self.estop = msg.data
        if self.estop:
            self.halt()

    def on_manual(self, msg):
        self.manual_until = time.monotonic() + 1.
        if self.session.pilot.mode in ("goto", "explore", "home"):
            self.halt("pause")

    def command(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        if self.session.request(cmd, self.ready(), self.now()):
            if self.session.pilot.mode == "idle" or self.session.pending_until is not None:
                self.publish_request(Twist())
            if self.session.pilot.mode == "home":
                self.report_return()
            self.status()

    def report_return(self):
        """Keep the mission decision contract for Station, recording and replay."""
        pilot = self.session.pilot
        msg = Decision()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.decider, msg.action = "mission_node/return", "go"
        msg.reason = "return home: " + pilot.return_reason
        msg.goal.header = msg.header
        x, y, yaw = pilot.home
        msg.goal.pose.position.x, msg.goal.pose.position.y = float(x), float(y)
        msg.goal.pose.orientation.z = math.sin(yaw/2)
        msg.goal.pose.orientation.w = math.cos(yaw/2)
        msg.inputs_json = json.dumps({"pose": pilot.pose.tolist(), "scan_stamp": self.session.stamp})
        self.decisions.publish(msg)

    def battery(self, msg):
        try:
            report = json.loads(msg.data)
            b = report["battery"]
            if report.get("status", "ok") != "ok" or not 0 <= report.get("age_ms", 0) < 1500:
                return
            cell, soc = b.get("cell_v"), b.get("soc")
            low = ((type(cell) in (int, float) and math.isfinite(cell) and cell < self.low_cell)
                   or (type(soc) in (int, float) and 0 <= soc < self.low_soc))
        except (AttributeError, KeyError, TypeError, ValueError):
            return
        if low and self.session.pilot.mode in ("goto", "explore"):
            self.session.pilot.command("home", reason="low battery")
            self.session.battery_rtb = True
            self.report_return()
            self.status()

    def depth(self, key, msg):
        if (msg.header.frame_id != "odom" or msg.is_bigendian or msg.height != 1
                or msg.point_step != 12 or len(msg.data) != 12*msg.width):
            return
        xy = np.frombuffer(msg.data, "<f4").reshape(-1, 3)[:, :2]
        if np.isfinite(xy).all():
            if key == "motion":
                stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
                if 0 <= self.now()-stamp < self.session.deadline:
                    self.session.motion.update(stamp, xy.astype(float))
            else:
                self.session.marks[key] = xy.copy()

    def floor(self, msg):
        w, h = msg.info.width, msg.info.height
        if msg.header.frame_id != "base_link" or not w or not h or len(msg.data) != w*h:
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds*1e-9
        if 0. <= self.now()-stamp < self.session.deadline:
            self.session.pilot.front.observe(stamp, np.asarray(msg.data).reshape(h,w),
                                             msg.info.origin.position.y, msg.info.resolution,
                                             x=msg.info.origin.position.x)

    def scan(self, msg):
        self.pending = msg
        self.process()

    def process(self):
        m = self.pending
        if m is None:
            return
        from .one.session import UprightScan
        stamp = Time.from_msg(m.header.stamp)
        t = stamp.nanoseconds * 1e-9
        s = self.session
        if not stamp.nanoseconds or t <= s.stamp or not 0 <= self.now()-t < s.deadline:
            self.pending = None
            return
        try:
            odom = planar(self.tf.lookup_transform("odom", "base_link", stamp).transform)
            mount = planar(self.tf.lookup_transform("base_link", m.header.frame_id, stamp).transform)
        except TransformException:
            return  # the scan and its TF travel independently, retry only the latest
        self.pending = None
        started = time.perf_counter()
        before = s.pilot.mode
        v = s.step(self.now(), t, odom, UprightScan(m, mount))
        self.elapsed = (time.perf_counter()-started)*1000
        cmd = Twist()
        source = None
        if s.stamp == t:
            self.count += 1
            x, y, yaw = s.correction
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = m.header.stamp, "map", "odom"
            tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
            tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
            self.broadcaster.sendTransform(tf)
            if self.ready() and s.fresh(self.now()):
                source = m.header.stamp
                cmd.linear.x, cmd.linear.y, cmd.angular.z = float(v.x), float(v.y), float(v.w)
        if before != s.pilot.mode:
            if s.pilot.mode == "home":
                self.report_return()
            self.status()
        if before in ("goto", "explore", "home"):
            self.publish_request(cmd, source)

    def status(self):
        s = self.session
        s.expire_request(self.now())
        if not self.ready() and s.pilot.mode in ("goto", "explore", "home"):
            s.command({"action": "cancel"}, False)
            self.publish_request(Twist())
        self.box.header.stamp = self.get_clock().now().to_msg()
        self.footprint.publish(self.box)
        now = self.now()
        data = s.status(now, self.ready(), self.estop or self.drive_estop)
        data.update(depth_movers=len(s.pilot.depth_motion), pilot_ms=self.elapsed, pilot_scans=self.count,
                    scan_age_s=now-s.stamp if s.correction else None, pilot_reason=s.pilot.reason)
        self.report.publish(String(data=json.dumps(data, allow_nan=False)))

    def publish_map(self):
        from .one.session import RES, occupancy
        if not self.session.fresh(self.now()):
            return
        origin, data = occupancy(self.session.pilot.grid)
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp = "map", self.get_clock().now().to_msg()
        msg.info.height, msg.info.width = data.shape
        msg.info.resolution = RES
        msg.info.origin.position.x, msg.info.origin.position.y = origin
        msg.info.origin.orientation.w = 1.
        msg.data = array("b", data.tobytes())
        self.map_pub.publish(msg)

    def publish_plan(self):
        msg = Path()
        msg.header.frame_id, msg.header.stamp = "map", self.get_clock().now().to_msg()
        for x, y in self.session.pilot.route:
            pt = PoseStamped()
            pt.header = msg.header
            pt.pose.position.x, pt.pose.position.y = float(x), float(y)
            pt.pose.orientation.w = 1.
            msg.poses.append(pt)
        self.plan.publish(msg)


def main():
    os.environ["ZERO_GRID"] = str(FilePath(get_package_prefix("rover_autonomy")) / "lib/libone_grid.so")
    rclpy.init()
    node = OneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
