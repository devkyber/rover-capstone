"""LDROBOT D800 -> sensor_msgs/LaserScan on /scan, plus the mount transform.

The scan is published in `frame_id` (default `laser`). A static transform
chassis_link -> laser places it on the body, so when the rover drives
inverted the estimator's base_link -> chassis_link flip turns the scan over
with it. Mount pose and angle offset live in config/lidar.yaml.

The node keeps retrying the serial port every 2 s, so it can start before
the LiDAR is plugged in.
"""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import serial

from rover_lidar.ld_protocol import PacketReader, ScanAssembler
from rover_interfaces.msg import WheelStates
from rover_lidar.wheel_returns import WheelReturnFilter


def quat_from_rpy(roll, pitch, yaw):
    """(w, x, y, z), same convention as rover_estimation.eskf."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def bearing_cloud(header, bearings):
    field = PointField(name="bearing", offset=0, datatype=PointField.FLOAT32, count=1)
    width = len(bearings)
    return PointCloud2(header=header, height=1, width=width, fields=[field], is_bigendian=False,
                       point_step=4, row_step=4*width, is_dense=False,
                       data=np.asarray(bearings, dtype="<f4").tobytes())


class LidarNode(Node):
    def __init__(self):
        super().__init__("lidar")
        p = self.declare_parameter
        self.port = p("port", "/dev/lidar").value
        self.baud = p("baud", 921600).value
        self.frame = p("frame_id", "laser").value
        parent = p("parent_frame", "chassis_link").value
        xyz = list(p("mount_xyz", [0.0, 0.0, 0.0]).value)
        rpy = [math.radians(a) for a in p("mount_rpy_deg", [0.0, 0.0, 0.0]).value]
        mode = p("tyre_filter_mode", "calibrated_echo").value
        wheels = json.loads(p("wheel_geometry_json", "[]").value)
        self.cad_bearings = bool(wheels) and mode in ("cad_solid", "cad_echo")
        self.asm = ScanAssembler(p("angle_resolution_deg", 0.2).value,
                                 math.radians(p("angle_offset_deg", 0.0).value),
                                 p("range_min", 0.05).value, p("range_max", 25.0).value,
                                 capture_bearings=self.cad_bearings)
        self.reader = PacketReader()
        self.ser = None
        self.error = "starting"
        self.scans = 0
        self._rate_mark = (time.monotonic(), 0)
        self.rate_hz = 0.0

        self.pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.pub_bearings = self.create_publisher(PointCloud2, "/rover/lidar_beam_bearings", qos_profile_sensor_data)
        self.pub_status = self.create_publisher(String, "/rover/lidar_status", 10)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = parent, self.frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
        q = quat_from_rpy(*rpy)
        tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = q
        self.external = self.create_publisher(LaserScan, "/scan_external", qos_profile_sensor_data)
        self.wheel_filter = None
        self.self_hits = 0
        if wheels:
            self.wheel_filter = WheelReturnFilter(
                wheels, p("wheel_radius", 0.1).value, p("tyre_echo_half_width", 0.02).value,
                p("tyre_radius_margin", 0.0).value, xyz, q, self.asm.n, self.asm.offset,
                tyre_outer_radius=p("tyre_outer_radius", 0.0).value,
                tyre_half_width=0.5 * p("tyre_width", 0.0).value,
                mode=mode)
            self.create_subscription(WheelStates, "/rover/wheel_states", self._on_wheels, qos_profile_sensor_data)
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform(tf)

        self.create_timer(0.01, self._poll)
        self.create_timer(1.0, self._status)

    def _open(self):
        now = time.monotonic()
        if getattr(self, "_next_try", 0) > now:
            return False
        self._next_try = now + 2.0
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
            self.ser.reset_input_buffer()
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.error = f"cannot open {self.port}: {e}"
            self.get_logger().warn(self.error, throttle_duration_sec=10)
            return False
        self.error = ""
        self.get_logger().info(f"LiDAR on {self.port} at {self.baud} baud")
        return True

    def _poll(self):
        if self.ser is None and not self._open():
            return
        try:
            data = self.ser.read(self.ser.in_waiting or 1)
        except (serial.SerialException, OSError) as e:
            self.error = f"read failed: {e}"
            self.get_logger().error(self.error)
            self.ser.close()
            self.ser = None
            return
        for pkt in self.reader.feed(data):
            turn = self.asm.add(pkt)
            if turn:
                self._publish(*turn)

    def _on_wheels(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.wheel_filter.update_wheels(stamp, msg.wheels)

    def _publish(self, ranges, intensities, speed_dps):
        scan_time = 360.0 / speed_dps if speed_dps > 0 else 0.1
        m = LaserScan()
        stamp = self.get_clock().now().nanoseconds - int(scan_time * 1e9)
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        m.header.frame_id = self.frame
        m.angle_min = 0.0
        m.angle_increment = self.asm.res
        m.angle_max = self.asm.res * (self.asm.n - 1)
        m.scan_time = scan_time
        m.time_increment = scan_time / self.asm.n
        m.range_min, m.range_max = self.asm.range_min, self.asm.range_max
        m.ranges, m.intensities = ranges, intensities
        record_bearings = self.pub_bearings.get_subscription_count() > 0
        self.asm.capture_bearings = self.cad_bearings or record_bearings
        if record_bearings and self.asm.completed_bearings is not None:
            self.pub_bearings.publish(bearing_cloud(m.header, self.asm.completed_bearings))
        self.pub.publish(m)
        if self.wheel_filter is not None:
            indices = self.wheel_filter.mask(ranges, stamp * 1e-9, scan_time,
                                             beam_bearings=self.asm.completed_bearings)
            for i in indices:
                m.ranges[i] = math.nan     # tyre shadow is unobserved space
                m.intensities[i] = 0.0
            self.self_hits = len(indices)
        self.external.publish(m)
        self.scans += 1

    def _status(self):
        now = time.monotonic()
        t0, n0 = self._rate_mark
        self.rate_hz = (self.scans - n0) / (now - t0)
        self._rate_mark = (now, self.scans)
        self.pub_status.publish(String(data=json.dumps({
            "ok": self.ser is not None and self.rate_hz > 0, "error": self.error,
            "port": self.port, "rate_hz": round(self.rate_hz, 2),
            "speed_dps": round(self.asm.speed_dps, 1), "crc_errors": self.reader.bad,
            "tyre_returns": self.self_hits,
            "unresolved_tyre_edge_bins": self.wheel_filter.edge_candidates if self.wheel_filter else [],
            "tyre_filter_mode": self.wheel_filter.mode if self.wheel_filter else "off"})))

    def destroy_node(self):
        if self.ser is not None:
            self.ser.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = LidarNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():         # a SIGINT mid-spin can surface as RCLError
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
