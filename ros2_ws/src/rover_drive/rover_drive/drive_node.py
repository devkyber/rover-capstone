"""Layer 0 drive node: owns the DYNAMIXEL bus, maps twists to the 4+4 servos.

Subscribes
  /cmd_vel/teleop   geometry_msgs/Twist   operator (wins while fresh)
  /cmd_vel/nav      geometry_msgs/Twist   collision-monitored autonomy, including recovery
  /rover/flip_state rover_interfaces/FlipState   from estimation, when running
  /rover/manual_inverted rover_interfaces/FaceCorrection  timestamped operator correction
port: sim replaces the U2D2 with sim_bus.SimBus (software-in-the-loop).

Publishes
  /rover/wheel_states rover_interfaces/WheelStates
  /rover/drive_status std_msgs/String (JSON, 5 Hz) for the Station

  /rover/estop      std_msgs/Bool        true: zero speed, ignore commands until released
  /rover/battery    std_msgs/String      Pico JSON; below critical_cell_v the autonomy source is ignored

Both sources must refresh their command: autonomy within nav_timeout_s, the
operator within teleop_timeout_s (the Station sends 20 Hz while an input is held),
so a lost Wi-Fi link stops the wheels. A bus disconnect or E-STOP discards both sources. Flip only selects signs and frames.
"""
import signal
import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from rover_core.swerve import Twist2D
from rover_core.face_clock import clock_epoch
from rover_interfaces.msg import FaceCorrection, FlipState, WheelState, WheelStates

from .bus import (ADDR_GOAL_POSITION, ADDR_GOAL_VELOCITY, ADDR_HARDWARE_ERROR,
                  ADDR_OPERATING_MODE, ADDR_PROFILE_ACCEL, ADDR_PROFILE_VELOCITY,
                  MODE_EXTENDED_POSITION, MODE_VELOCITY, BusError, DxlBus)
from .battery_guard import BatteryGuard, cell_voltage
from .sim_bus import SimBus
from .controller import POS_TO_RAD, VEL_TO_RADS, SteeringFeedbackError, SwerveDrive, WheelConfig

NAMES = ["FL", "FR", "RL", "RR"]
MAX_CONSECUTIVE_BUS_FAILURES = 3
STARTUP_ALIGN_TIMEOUT_S = 4.0
STARTUP_ALIGN_COUNTS = 8
STARTUP_ALIGN_MAX_SPEED_RAW = 2
# A timed-out alignment is retried (a wheel turned far by hand can take more than one
# window, 2026-12-10); after this many timeouts in a row the drive stays released.
STARTUP_ALIGN_ATTEMPTS = 3


class DriveNode(Node):
    def __init__(self):
        super().__init__("drive")
        p = self.declare_parameter
        self.port_name = p("port", "/dev/u2d2").value
        self.baud = p("baud", 4_500_000).value
        self.rate_hz = p("rate_hz", 50.0).value
        self.axis = p("flip_axis", "roll").value
        self.current_lsb = p("current_lsb_amp", 1.34e-3).value
        self.steer_profile_velocity = p("steer_profile_velocity", 150).value
        self.steer_profile_accel = p("steer_profile_accel", 40).value
        self.align_steering_on_startup = p("align_steering_on_startup", False).value
        self.teleop_priority_s = p("teleop_priority_s", 1.0).value
        self.nav_timeout_s = p("nav_timeout_s", 0.35).value
        self.teleop_timeout_s = p("teleop_timeout_s", 0.5).value
        self.battery = BatteryGuard(p("battery_critical_cell_v", 3.3).value, p("battery_critical_hold_s", 5.0).value,
                                    p("battery_clear_cell_v", 3.5).value, p("battery_clear_s", 10.0).value)
        for name in ("nav_timeout_s", "teleop_timeout_s"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        wheels = []
        for n in NAMES:
            q = f"wheels.{n}."
            wheels.append(WheelConfig(
                n, p(q + "drive_id", 0).value, p(q + "steer_id", 0).value,
                p(q + "x", 0.0).value, p(q + "y", 0.0).value,
                p(q + "drive_sign", 1).value, p(q + "steer_sign", 1).value,
                p(q + "steer_zero", 2048).value, p(q + "steer_limit_deg", 90.0).value,
                p(q + "offset", 0.0).value, p(q + "steer_inward_limit_deg", 0.0).value))
        self.drive = SwerveDrive(wheels, p("wheel_radius", 0.100).value,
                                 p("max_drive_raw", 70).value,
                                 steer_hold_speed=p("steer_hold_speed", 0.0).value,
                                 steer_deadband_deg=p("steer_deadband_deg", 0.0).value,
                                 steer_outward_only=p("steer_outward_only", False).value,
                                 steer_asymmetric_limits=p("steer_asymmetric_limits", False).value)
        self.wheels = wheels
        self.drive_ids = [w.drive_id for w in wheels]
        self.steer_ids = [w.steer_id for w in wheels]

        self.bus = None
        self.ready = False
        self.error = "starting"
        self.models = {}
        self.inverted = False
        self._face_stamp_ns = None
        self._face_clock_epoch = clock_epoch()
        self._manual_face_ack = None
        self.flip_source = "manual"
        self.flip_state_name = "UPRIGHT"
        self._teleop_stamp = None
        self._source = ""
        self._request_moving = False
        self._last_wheel_write = None
        self._cmd_subs = []
        self._input_generation = 0
        self._present = {}
        self.last_bus_error = ""
        self._bus_failures = 0
        self._steering_inhibited = False
        self._alignment_deadline = None
        self._align_timeouts = 0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(FlipState, "/rover/flip_state", self._on_flip, 10)
        self.create_subscription(FaceCorrection, "/rover/manual_inverted", self._on_manual, latched)
        self.create_subscription(Bool, "/rover/estop", self._on_estop, latched)
        self.create_subscription(String, "/rover/battery", self._on_battery, 10)
        self.pub_states = self.create_publisher(WheelStates, "/rover/wheel_states", 10)
        self.pub_status = self.create_publisher(String, "/rover/drive_status", 10)

        self.create_timer(1.0 / self.rate_hz, self._cycle)
        self.create_timer(0.2, self._publish_status)
        self.get_logger().info(
            f"max wheel speed {self.drive.max_speed_mps():.3f} m/s; autonomy timeout {self.nav_timeout_s:g} s")

    # ── inputs ────────────────────────────────────────────────────────
    @staticmethod
    def _twist(msg):
        return Twist2D(msg.linear.x, msg.linear.y, msg.angular.z)

    def _close_inputs(self):
        self._input_generation += 1
        for sub in self._cmd_subs:
            self.destroy_subscription(sub)
        self._cmd_subs.clear()
        self.drive.clear_command()
        self._source = ""
        self._teleop_stamp = None

    def _open_inputs(self):
        if self._cmd_subs or not self.ready or self.drive.estop:
            return
        # New volatile readers exclude messages buffered during a fault. A callback
        # already taken by the executor belongs to the old generation as well.
        generation = self._input_generation
        def subscribe(topic, source):
            def receive(msg):
                if generation == self._input_generation:
                    self._on_command(source, msg)
            return self.create_subscription(Twist, topic, receive, 1)
        self._cmd_subs = [subscribe("/cmd_vel/teleop", "teleop"), subscribe("/cmd_vel/nav", "nav")]

    def _on_command(self, source, msg):
        if not self.ready or self.drive.estop:
            return
        now = time.monotonic()
        if source == "teleop":
            self._teleop_stamp = now
        elif self._teleop_stamp is not None and now - self._teleop_stamp < self.teleop_priority_s:
            return
        elif self.battery.critical:
            # Only an autonomy command in force is dropped. Any other source
            # keeps its name, so its watchdog (teleop timeout) still applies.
            if self._source == "nav":
                self.drive.clear_command()
                self._source = "battery_critical"
            return
        twist = self._twist(msg)
        if not all(map(math.isfinite, (twist.vx, twist.vy, twist.wz))):
            self.drive.clear_command()
            self._source = "invalid_command"
            return
        self.drive.command(twist, now)
        self._request_moving = any((twist.vx, twist.vy, twist.wz))
        self._source = source

    def _on_flip(self, msg):
        # Evidence can be newer even when settlement fell between reports.
        if (msg.face_confirmed and msg.face_clock_epoch == self._face_clock_epoch
                and (self._face_stamp_ns is None or msg.face_stamp_ns > self._face_stamp_ns)):
            self.inverted = bool(msg.inverted)
            self._face_stamp_ns = msg.face_stamp_ns
            self.flip_source = "estimation"
        self.flip_state_name = ["UPRIGHT", "INVERTED", "ON_SIDE", "TRANSITION"][min(msg.state, 3)]

    def _on_manual(self, msg):
        if not msg.face_confirmed or msg.face_clock_epoch != self._face_clock_epoch:
            return
        stamp = msg.face_stamp_ns
        if self._manual_face_ack is None or stamp >= int(self._manual_face_ack['face_stamp_ns']):
            self._manual_face_ack = dict(face_stamp_ns=str(stamp),
                face_clock_epoch=msg.face_clock_epoch, inverted=bool(msg.inverted))
        if self._face_stamp_ns is not None and stamp < self._face_stamp_ns:
            return
        self.inverted = bool(msg.inverted)
        self._face_stamp_ns = stamp
        self.flip_source = "manual"
        self.flip_state_name = "INVERTED" if self.inverted else "UPRIGHT"

    def _on_battery(self, msg):
        was = self.battery.critical
        if self.battery.update(*cell_voltage(msg.data)) != was:
            if self.battery.critical:
                if self._source == "nav":
                    self.drive.clear_command()
                    self._source = "battery_critical"
                self.get_logger().error(
                    f"battery critical ({self.battery.cell_v:.2f} V per cell): autonomy stopped, teleop only")
            else:
                self.get_logger().info(f"battery cleared ({self.battery.cell_v:.2f} V per cell)")

    def _on_estop(self, msg):
        if self.drive.estop != msg.data:
            self.drive.set_estop(msg.data)
            if msg.data:
                self._close_inputs()
            else:
                self._next_try = 0.0
                self._align_timeouts = 0       # operator release: full alignment retries again
                self._open_inputs()

    # ── bus bring-up ──────────────────────────────────────────────────
    def _bring_up(self):
        self._steering_inhibited = False
        try:
            if self.port_name == "sim":     # software-in-the-loop servo models
                self.bus = SimBus(self.drive_ids, self.steer_ids)
            else:
                self.bus = DxlBus(self.port_name, self.baud)
            self.models = {}
            for i in self.drive_ids + self.steer_ids:
                model = self.bus.ping(i)
                if model is None:
                    raise BusError(f"no reply from ID {i}")
                self.models[i] = model
            for i in self.drive_ids + self.steer_ids:
                hw = self.bus.read1(i, ADDR_HARDWARE_ERROR)
                if hw:
                    self.get_logger().warn(f"ID {i} hardware error 0x{hw:02x} (reboot the servo to clear)")
            all_ids = self.drive_ids + self.steer_ids
            self.bus.torque(all_ids, False)                 # EEPROM unlocked
            for i in self.drive_ids:
                self.bus.write1(i, ADDR_OPERATING_MODE, MODE_VELOCITY)
                self.bus.write4(i, ADDR_GOAL_VELOCITY, 0)
            for i in self.steer_ids:
                self.bus.write1(i, ADDR_OPERATING_MODE, MODE_EXTENDED_POSITION)
                self.bus.write4(i, ADDR_PROFILE_ACCEL, self.steer_profile_accel)
                self.bus.write4(i, ADDR_PROFILE_VELOCITY, self.steer_profile_velocity)
            for i in self.drive_ids:
                if self.bus.read1(i, ADDR_OPERATING_MODE) != MODE_VELOCITY:
                    raise BusError(f"ID {i}: velocity mode did not stick")
            for i in self.steer_ids:
                if self.bus.read1(i, ADDR_OPERATING_MODE) != MODE_EXTENDED_POSITION:
                    raise BusError(f"ID {i}: extended position mode did not stick")
            self.bus.setup_reader(all_ids)
            state = self.bus.read_state()
            if state is None:
                raise BusError("first sync read failed")
            present = {w.name: state[w.steer_id][2] for w in self.wheels}
            self.drive.set_startup_positions(present, align=self.align_steering_on_startup)
            if self.align_steering_on_startup and self.drive.estop:
                raise SteeringFeedbackError("E-STOP active during steering startup")
            if not self.bus.sync_write4(ADDR_GOAL_POSITION, {w.steer_id: present[w.name] for w in self.wheels}):
                raise BusError("startup steering hold write failed")
            if self.align_steering_on_startup:
                self.bus.torque(self.steer_ids, True)
                # A servo can replace its position goal when torque comes on.
                # Acknowledge the new neutral goal on each servo before waiting.
                for w in self.wheels:
                    self.bus.write4(w.steer_id, ADDR_GOAL_POSITION, self.drive.zero[w.name])
                self.error = ""
                self._alignment_deadline = time.monotonic() + STARTUP_ALIGN_TIMEOUT_S
                self.get_logger().info("aligning steering before enabling propulsion")
                return True
            self.bus.torque(all_ids, True)
        except SteeringFeedbackError as e:
            self._steering_inhibited = True
            self.error = str(e)
            self._release()
            return False
        except (BusError, OSError) as e:
            self.last_bus_error = self.error = str(e)
            self._release()
            return False
        self._mark_ready()
        return True

    def _mark_ready(self):
        names = ", ".join(f"{i}:{m}" for i, m in sorted(self.models.items()))
        self.get_logger().info(f"bus ready on {self.port_name}; model numbers {names}")
        self.error = ""
        self._bus_failures = 0
        self._alignment_deadline = None
        self.ready = True
        self._open_inputs()

    def _steering_centered(self, state):
        return all(abs(state[w.steer_id][2] - self.drive.zero[w.name]) <= STARTUP_ALIGN_COUNTS
                   and abs(state[w.steer_id][1]) <= STARTUP_ALIGN_MAX_SPEED_RAW for w in self.wheels)

    def _alignment_cycle(self):
        timed_out = time.monotonic() >= self._alignment_deadline
        try:
            if self.drive.estop:
                raise SteeringFeedbackError("E-STOP during steering alignment")
            state = self.bus.read_state()
            if state is None:
                raise BusError("steering alignment feedback lost")
            if self._steering_centered(state):
                self.bus.torque(self.drive_ids, True)
                self._align_timeouts = 0
                self._mark_ready()
            elif timed_out:
                raise SteeringFeedbackError("Steering alignment timed out")
        except SteeringFeedbackError as e:
            self._steering_inhibited = True
            self.error = str(e)
            self._release()
            if timed_out:
                self._align_timeouts += 1
            give_up = self._align_timeouts >= STARTUP_ALIGN_ATTEMPTS
            self._next_try = math.inf if give_up else time.monotonic() + 2.0
            if timed_out and not give_up:
                self.error += f" (retry {self._align_timeouts}/{STARTUP_ALIGN_ATTEMPTS - 1})"
        except (BusError, OSError) as e:
            self.last_bus_error = self.error = str(e)
            self._release()
            self._next_try = time.monotonic() + 2.0

    def _write_zero_velocity(self, bus):
        try:
            return bus.sync_write4(ADDR_GOAL_VELOCITY, dict.fromkeys(self.drive_ids, 0))
        except (BusError, OSError):
            return False

    def _release(self):
        self.ready = False
        self._alignment_deadline = None
        self._close_inputs()
        self._present = {}
        if self.bus is None:
            return
        bus, self.bus = self.bus, None
        failed = []
        if not self._write_zero_velocity(bus):
            failed.append("zero velocity")
        for motor in self.drive_ids + self.steer_ids:
            try:
                bus.torque([motor], False)
            except (BusError, OSError):
                failed.append(f"torque off ID {motor}")
        try:
            bus.close()
        except (BusError, OSError):
            failed.append("close")
        if failed:
            self._steering_inhibited = False
            self.last_bus_error = self.error = (self.error + " / " if self.error else "") + ", ".join(failed)
            self.get_logger().error(f"bus release incomplete: {', '.join(failed)}")

    # ── control cycle ─────────────────────────────────────────────────
    def _current_inverted(self):
        return self.inverted

    def _cycle(self):
        if self._alignment_deadline is not None:
            self._alignment_cycle()
            return
        if not self.ready:
            if self.drive.estop:
                return
            now = time.monotonic()
            if getattr(self, "_next_try", 0) <= now:
                self._next_try = now + 2.0
                if not self._bring_up():
                    self.get_logger().warn(f"drive not ready: {self.error}", throttle_duration_sec=10)
            return
        timeout = {"nav": self.nav_timeout_s, "teleop": self.teleop_timeout_s}.get(self._source)
        if timeout is not None and self.drive.command_age() >= timeout:
            self.drive.clear_command()
            self._source = f"{self._source}_timeout"
        try:
            state = self.bus.read_state()
            if state is None:
                raise BusError("sync read failed")
            present_steer = {w.name: state[w.steer_id][2] for w in self.wheels}
            steer_rate = {w.name: w.steer_sign * state[w.steer_id][1] * VEL_TO_RADS for w in self.wheels}
            steer_goal, drive_goal = self.drive.step(
                present_steer, self._current_inverted(), self.axis, steer_rate)
            if not self.bus.sync_write4(ADDR_GOAL_POSITION, {w.steer_id: steer_goal[w.name] for w in self.wheels}):
                raise BusError("steering goal write failed")
            if not self.bus.sync_write4(ADDR_GOAL_VELOCITY, {w.drive_id: drive_goal[w.name] for w in self.wheels}):
                raise BusError("wheel velocity write failed")
        except SteeringFeedbackError as e:
            # Release torque if an E-STOP hold would require a steering correction.
            self._steering_inhibited = True
            self.error = str(e)
            self._release()
            self._next_try = time.monotonic() + 2.0
            return
        except (BusError, OSError) as e:
            self._handle_bus_error(e)
            return
        # Only a successful, normal drive-cycle sync write has these setpoints.
        # Retries, feedback and torque release must never refresh its timestamp.
        self._last_wheel_write = {
            "stamp_ns": self.get_clock().now().nanoseconds, "source": self._source,
            "request_moving": self._source in ("nav", "teleop") and self._request_moving,
            "moving": any(drive_goal.values()), "steering_blocked": bool(self.drive.steering_blocked),
        }
        self._bus_failures = 0
        self._present = state
        self._publish_states(state, present_steer)

    def _handle_bus_error(self, error):
        self.last_bus_error = str(error)
        self._bus_failures += 1
        if self._bus_failures < MAX_CONSECUTIVE_BUS_FAILURES and not self.drive.estop:
            if self._write_zero_velocity(self.bus):
                self.get_logger().warn(f"motor bus retry: {self.last_bus_error}", throttle_duration_sec=1.0)
                return
            self.last_bus_error += " / zero velocity write failed"
        self.error = self.last_bus_error
        self.get_logger().error(f"drive disconnected: {self.error}")
        self._release()
        self._next_try = time.monotonic() + 2.0

    def _publish_states(self, state, present_steer):
        msg = WheelStates()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "chassis_link"
        for w in self.wheels:
            dc, dv, _ = state[w.drive_id]
            sc, sv, _ = state[w.steer_id]
            ws = WheelState()
            ws.name = w.name
            ws.steer = self.drive.steer_angle(w, present_steer[w.name])
            ws.steer_rate = w.steer_sign * sv * VEL_TO_RADS
            ws.wheel_rate = w.drive_sign * dv * VEL_TO_RADS
            ws.drive_current = dc * self.current_lsb
            ws.steer_current = sc * self.current_lsb
            msg.wheels.append(ws)
        self.pub_states.publish(msg)

    def _publish_status(self):
        st = {
            "ready": self.ready, "error": self.error,
            "estop": self.drive.estop,
            "battery_critical": self.battery.critical,
            "source": self._source, "last_bus_error": self.last_bus_error,
            "wheel_write": self._last_wheel_write,
            "bus_failures": self._bus_failures,
            "cmd_age": None if math.isinf(self.drive.command_age()) else round(self.drive.command_age(), 2),
            "inverted": self._current_inverted(), "flip_source": self.flip_source,
            "flip_state": self.flip_state_name,
            "manual_face_ack": self._manual_face_ack,
            "max_speed": round(self.drive.max_speed_mps(), 3),
            "wheel_radius": self.drive.radius,
            "steer_outward_only": self.drive.steer_outward_only,
            "steer_limits_deg": self.drive.steer_limits_deg,
            "steering_aligning": self._alignment_deadline is not None,
            "steering_blocked": self.drive.steering_blocked,
            "steering_limit": self.error if self._steering_inhibited else "",
            "track_m": round(max(w.y for w in self.wheels) - min(w.y for w in self.wheels), 4),
            "wheelbase_m": round(max(w.x for w in self.wheels) - min(w.x for w in self.wheels), 4),
            "models": {str(k): v for k, v in self.models.items()},
        }
        if self._present:
            st["steer_deg"] = {w.name: round(math.degrees(self.drive.steer_angle(w, self._present[w.steer_id][2])), 1)
                               for w in self.wheels}
        self.pub_status.publish(String(data=json.dumps(st)))

    def destroy_node(self):
        self._release()
        super().destroy_node()


def main():
    rclpy.init()
    node = DriveNode()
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
