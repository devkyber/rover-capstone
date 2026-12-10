"""Simulated DYNAMIXEL bus for software-in-the-loop runs (`port: sim`).

Same methods as bus.DxlBus, so drive_node and SwerveDrive run unchanged.
Each servo is a small actuator model in raw Protocol 2.0 units:

  drive (Velocity Mode)   present velocity follows the goal through a
                          first-order lag (tau) with an acceleration limit;
                          position integrates the velocity.
  steering (Extended      trapezoidal move toward the goal limited by the
  Position Mode)          Profile Velocity / Profile Acceleration written
                          by drive_node, as the servo firmware does.

Readings carry one-count quantisation and small noise like the real
encoders. Time advances with time.monotonic() on every read_state(), so
the model runs at whatever rate drive_node polls it. The world simulator
(rover_sim) only sees what drive_node publishes on /rover/wheel_states.
"""
import math
import random
import time

from .bus import (ADDR_GOAL_POSITION, ADDR_GOAL_VELOCITY, ADDR_HARDWARE_ERROR,
                  ADDR_OPERATING_MODE, ADDR_PROFILE_ACCEL, ADDR_PROFILE_VELOCITY,
                  ADDR_TORQUE_ENABLE, MODE_EXTENDED_POSITION, MODE_VELOCITY)

VEL_UNIT = 0.229 / 60.0 * 4096        # counts/s per velocity count (0.229 rev/min)
ACC_UNIT = 214.577 / 3600.0 * 4096    # counts/s^2 per profile-accel count (214.577 rev/min^2)
MODEL_DRIVE = 1020                    # XM430-W350
MODEL_STEER = 1040                    # XH430-V350


class SimServo:
    def __init__(self, model, position=2048.0):
        self.model = model
        self.mode = MODE_VELOCITY
        self.torque = False
        self.goal_velocity = 0
        self.goal_position = position
        self.profile_velocity = 0
        self.profile_accel = 0
        self.position = float(position)   # counts
        self.velocity = 0.0               # counts/s
        self.current = 0.0                # raw current counts

    def step(self, dt, tau=0.04, accel_max=60000.0):
        prev = self.velocity
        if not self.torque:
            self.velocity *= max(0.0, 1.0 - dt / 0.2)        # coasts down
        elif self.mode == MODE_VELOCITY:
            target = self.goal_velocity * VEL_UNIT
            dv = (target - self.velocity) * min(1.0, dt / tau)
            dv = max(-accel_max * dt, min(accel_max * dt, dv))
            self.velocity += dv
        else:
            vmax = (self.profile_velocity or 1000) * VEL_UNIT
            amax = (self.profile_accel or 1000) * ACC_UNIT
            err = self.goal_position - self.position
            # Speed that still stops at the goal under amax.
            v_stop = math.copysign(math.sqrt(2.0 * amax * abs(err)), err)
            target = max(-vmax, min(vmax, v_stop))
            dv = max(-amax * dt, min(amax * dt, target - self.velocity))
            self.velocity += dv
            travel = self.velocity * dt
            # A position profile ends at the goal even if the next simulation
            # sample would otherwise integrate beyond it.
            reached = travel * err > 0 and abs(travel) >= abs(err)
            if reached or (abs(err) < 0.5 and abs(self.velocity) < amax * dt):
                self.velocity = 0.0
                self.position = float(self.goal_position)
        self.position += self.velocity * dt
        accel = (self.velocity - prev) / max(dt, 1e-4)
        self.current = 8.0 * self.velocity / VEL_UNIT / 100.0 + accel / 20000.0


class SimBus:
    """Drop-in for DxlBus. `drive_ids` get XM430 models, the rest XH430."""

    def __init__(self, drive_ids, steer_ids, seed=1):
        self._rng = random.Random(seed)
        self.servos = {i: SimServo(MODEL_DRIVE) for i in drive_ids}
        # Steering starts near straight ahead, a few counts off like a real power-up.
        for i in steer_ids:
            self.servos[i] = SimServo(MODEL_STEER, 2048 + self._rng.uniform(-20, 20))
            self.servos[i].mode = MODE_EXTENDED_POSITION
        self._ids = []
        self._t = time.monotonic()

    def close(self):
        pass

    # ── read-only ─────────────────────────────────────────────────────
    def ping(self, dxl_id):
        s = self.servos.get(dxl_id)
        return s.model if s else None

    def read1(self, dxl_id, addr):
        s = self.servos[dxl_id]
        return {ADDR_OPERATING_MODE: s.mode, ADDR_TORQUE_ENABLE: int(s.torque),
                ADDR_HARDWARE_ERROR: 0}.get(addr, 0)

    def read4(self, dxl_id, addr):
        s = self.servos[dxl_id]
        return int(round(s.position)) if addr == 132 else 0

    def setup_reader(self, ids):
        self._ids = list(ids)

    def _advance(self):
        now = time.monotonic()
        dt = min(0.1, max(0.0, now - self._t))
        self._t = now
        for s in self.servos.values():
            s.step(dt)

    def read_state(self):
        self._advance()
        out = {}
        for i in self._ids:
            s = self.servos[i]
            vel = int(round(s.velocity / VEL_UNIT + self._rng.gauss(0.0, 0.3)))
            out[i] = (int(round(s.current)), vel, int(round(s.position)))
        return out

    # ── writes ────────────────────────────────────────────────────────
    def write1(self, dxl_id, addr, value):
        s = self.servos[dxl_id]
        if addr == ADDR_OPERATING_MODE:
            s.mode = value
        elif addr == ADDR_TORQUE_ENABLE:
            s.torque = bool(value)

    def write4(self, dxl_id, addr, value):
        s = self.servos[dxl_id]
        if addr == ADDR_GOAL_VELOCITY:
            s.goal_velocity = int(value)
        elif addr == ADDR_GOAL_POSITION:
            s.goal_position = int(value)
        elif addr == ADDR_PROFILE_VELOCITY:
            s.profile_velocity = int(value)
        elif addr == ADDR_PROFILE_ACCEL:
            s.profile_accel = int(value)

    def torque(self, ids, on):
        for i in ids:
            self.write1(i, ADDR_TORQUE_ENABLE, 1 if on else 0)

    def sync_write4(self, addr, goals):
        for i, v in goals.items():
            self.write4(i, addr, v)
        return True
