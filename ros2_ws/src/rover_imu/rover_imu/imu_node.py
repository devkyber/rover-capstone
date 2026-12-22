"""ROS node: MPU-9250 FIFO -> sensor_msgs/Imu at 200 Hz, MagneticField at 50 Hz.

Topics (frame imu_mpu, the MPU's own axes):
  /imu/mpu/data_raw  sensor_msgs/Imu (offset-corrected acceleration, no orientation)
  /imu/mpu/mag       sensor_msgs/MagneticField (tesla)
  /imu/mpu/status    std_msgs/String JSON (who_am_i, mag, rate, overflows, error)

Parameters: interface (i2c | spi), device (/dev/i2c-7 | /dev/spidev0.0),
i2c_address (0x68). If the sensor is absent or stops answering, the node keeps retrying every
2 s; it never exits, so the rest of the stack keeps running.
"""
import signal
import json
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import String

from .mpu9250 import MPU9250, SAMPLE_HZ, KNOWN_IDS
from .i2c import I2cRegisters
from .spi import SpiRegisters


class ImuNode(Node):
    def __init__(self):
        super().__init__("imu_mpu")
        self.interface = self.declare_parameter("interface", "i2c").value
        default_dev = "/dev/spidev0.0" if self.interface == "spi" else "/dev/i2c-7"
        self.device = self.declare_parameter("device", default_dev).value
        self.i2c_address = int(self.declare_parameter("i2c_address", 0x68).value)
        self.frame = self.declare_parameter("frame_id", "imu_mpu").value
        path = Path(get_package_share_directory("rover_imu")) / "config" / "mpu_accel.json"
        self.accel_bias = tuple(map(float, json.loads(path.read_text(encoding="utf-8"))["accel_bias_mps2"]))
        if len(self.accel_bias) != 3 or not all(map(math.isfinite, self.accel_bias)):
            raise ValueError("accel_bias_mps2 must contain three finite sensor-axis offsets")
        self.pub_imu = self.create_publisher(Imu, "/imu/mpu/data_raw", 50)
        self.pub_mag = self.create_publisher(MagneticField, "/imu/mpu/mag", 10)
        self.pub_status = self.create_publisher(String, "/imu/mpu/status", 1)
        self.spi = None
        self.mpu = None
        self.error = "not started"
        self.count = 0
        self.rate = 0.0
        self._rate_t = time.monotonic()
        self._next_try = 0.0
        self.last_stamp = None
        self.create_timer(0.02, self._poll)
        self.create_timer(1.0, self._status)

    def _open(self):
        try:
            if self.interface == "spi":
                self.spi = SpiRegisters(self.device)
            else:
                self.spi = I2cRegisters(self.device, self.i2c_address)
            self.mpu = MPU9250(self.spi, spi=self.interface == "spi")
            self.mpu.start()
            self.error = ""
            self.last_stamp = None
            self.get_logger().info(
                f"{KNOWN_IDS[self.mpu.who_am_i]} on {self.device}, magnetometer {self.mpu.has_mag}")
        except Exception as exc:          # noqa: BLE001  absent sensor -> retry
            self.error = str(exc)
            self._close()

    def _close(self):
        if self.spi:
            self.spi.close()
        self.spi = self.mpu = None

    def _poll(self):
        now = time.monotonic()
        if self.mpu is None:
            if now >= self._next_try:
                self._next_try = now + 2.0
                self._open()
            return
        try:
            samples = self.mpu.read_fifo()
            mag = self.mpu.read_mag()
        except Exception as exc:          # noqa: BLE001
            self.error = f"read failed: {exc}"
            self._close()
            return
        if samples and samples[0].accel == (0.0, 0.0, 0.0) and samples[0].gyro == (0.0, 0.0, 0.0):
            self.error = "all-zero data (sensor lost power?)"
            self._close()
            return
        stamp_now = self.get_clock().now().nanoseconds
        dt_ns = int(1e9 / SAMPLE_HZ)
        n = len(samples)
        for i, s in enumerate(samples):
            t_ns = stamp_now - (n - 1 - i) * dt_ns
            if self.last_stamp is not None and t_ns <= self.last_stamp:
                t_ns = self.last_stamp + 1000
            self.last_stamp = t_ns
            msg = Imu()
            msg.header.frame_id = self.frame
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t_ns, 1_000_000_000)
            msg.orientation_covariance[0] = -1.0
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = s.gyro
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = (
                value - bias for value, bias in zip(s.accel, self.accel_bias))
            self.pub_imu.publish(msg)
        self.count += n
        if mag:
            m = MagneticField()
            m.header.frame_id = self.frame
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(stamp_now, 1_000_000_000)
            m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z = (v * 1e-6 for v in mag)
            self.pub_mag.publish(m)

    def _status(self):
        now = time.monotonic()
        self.rate = self.count / max(now - self._rate_t, 1e-3)
        self.count, self._rate_t = 0, now
        st = {"ok": self.mpu is not None and not self.error, "error": self.error,
              "interface": self.interface, "device": self.device, "rate_hz": round(self.rate, 1),
              "accel_bias_mps2": self.accel_bias}
        if self.mpu:
            st.update(who_am_i=self.mpu.who_am_i, magnetometer=self.mpu.has_mag,
                      fifo_overflows=self.mpu.fifo_overflows)
        self.pub_status.publish(String(data=json.dumps(st)))

    def destroy_node(self):
        self._close()
        super().destroy_node()


def main():
    rclpy.init()
    node = ImuNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():         # a SIGINT mid-spin can surface as RCLError
            raise
    finally:
        # A second Ctrl+C / SIGINT must not cut the cleanup short (the drive
        # node zeroes wheel speeds and releases torque here).
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
