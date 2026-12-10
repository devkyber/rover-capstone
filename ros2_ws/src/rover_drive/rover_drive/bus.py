"""DYNAMIXEL X-series bus access (Protocol 2.0) for the eight wheel-module servos.

Uses the vendored DynamixelSDK 4.0.5 with the 4.5 Mbps patch
(vendor/PATCHES.md), carried over from devkyber/Rover rover/vendor.
Reading never moves anything; every method that can move a servo says so.
"""
from .vendor.dynamixel_sdk import (COMM_SUCCESS, GroupSyncRead, GroupSyncWrite,
                                   PacketHandler, PortHandler)

ADDR_MODEL_NUMBER = 0
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_HARDWARE_ERROR = 70
ADDR_PROFILE_ACCEL = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_VELOCITY = 104
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_CURRENT = 126      # 126 current(2) 128 velocity(4) 132 position(4)
READ_LEN = 10

MODE_VELOCITY = 1
MODE_EXTENDED_POSITION = 4

# X-series servos report Model Numbers in the 1000s and share the addresses
# above. The node logs each model number so the steering model can be
# confirmed against the ROBOTIS e-Manual.


def _bytes4(v):
    v = int(v) & 0xFFFFFFFF
    return [v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, (v >> 24) & 0xFF]


def _signed(v, bits):
    return v - (1 << bits) if v >= 1 << (bits - 1) else v


class BusError(RuntimeError):
    pass


class DxlBus:
    def __init__(self, port, baud):
        self.port = PortHandler(port)
        self.pkt = PacketHandler(2.0)
        try:
            opened = self.port.openPort()
        except Exception as exc:          # pyserial raises when the U2D2 is unplugged
            raise BusError(f"cannot open {port}: U2D2 not connected? ({exc.__class__.__name__})") from exc
        if not opened:
            raise BusError(f"cannot open {port}")
        if not self.port.setBaudRate(baud):
            self.port.closePort()
            raise BusError(f"cannot set {port} to {baud} baud")
        self._reader = None
        self._ids = []

    def close(self):
        self.port.closePort()

    # ── read-only ─────────────────────────────────────────────────────
    def ping(self, dxl_id):
        model, comm, err = self.pkt.ping(self.port, dxl_id)
        return model if comm == COMM_SUCCESS else None

    def read1(self, dxl_id, addr):
        v, comm, err = self.pkt.read1ByteTxRx(self.port, dxl_id, addr)
        if comm != COMM_SUCCESS:
            raise BusError(f"ID {dxl_id}: read {addr} failed: {self.pkt.getTxRxResult(comm)}")
        return v

    def read4(self, dxl_id, addr):
        v, comm, err = self.pkt.read4ByteTxRx(self.port, dxl_id, addr)
        if comm != COMM_SUCCESS:
            raise BusError(f"ID {dxl_id}: read {addr} failed: {self.pkt.getTxRxResult(comm)}")
        return _signed(v, 32)

    def setup_reader(self, ids):
        self._ids = list(ids)
        self._reader = GroupSyncRead(self.port, self.pkt, ADDR_PRESENT_CURRENT, READ_LEN)
        for i in self._ids:
            if not self._reader.addParam(i):
                raise BusError(f"ID {i}: sync read addParam failed")

    def read_state(self):
        """{id: (current_raw, velocity_raw, position_raw)} or None on a bus error."""
        if self._reader.txRxPacket() != COMM_SUCCESS:
            return None
        out = {}
        for i in self._ids:
            if not self._reader.isAvailable(i, ADDR_PRESENT_CURRENT, READ_LEN):
                return None
            cur = _signed(self._reader.getData(i, ADDR_PRESENT_CURRENT, 2), 16)
            vel = _signed(self._reader.getData(i, ADDR_PRESENT_CURRENT + 2, 4), 32)
            pos = _signed(self._reader.getData(i, ADDR_PRESENT_CURRENT + 6, 4), 32)
            out[i] = (cur, vel, pos)
        return out

    # ── writes (these can move the vehicle) ───────────────────────────
    def write1(self, dxl_id, addr, value):
        comm, err = self.pkt.write1ByteTxRx(self.port, dxl_id, addr, value)
        if comm != COMM_SUCCESS or err:
            raise BusError(f"ID {dxl_id}: write {addr}={value} failed (comm {comm}, err {err})")

    def write4(self, dxl_id, addr, value):
        comm, err = self.pkt.write4ByteTxRx(self.port, dxl_id, addr, int(value) & 0xFFFFFFFF)
        if comm != COMM_SUCCESS or err:
            raise BusError(f"ID {dxl_id}: write {addr}={value} failed (comm {comm}, err {err})")

    def torque(self, ids, on):
        for i in ids:
            self.write1(i, ADDR_TORQUE_ENABLE, 1 if on else 0)

    def sync_write4(self, addr, goals):
        """goals: {id: int}. Returns True if the packet went out."""
        w = GroupSyncWrite(self.port, self.pkt, addr, 4)
        for i, v in goals.items():
            if not w.addParam(i, _bytes4(v)):
                raise BusError(f"ID {i}: sync write addParam failed")
        return w.txPacket() == COMM_SUCCESS
