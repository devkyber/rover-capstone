"""Linux i2c-dev register access through ioctl, with no Python package dependency.

J12 pins 3 (SDA) and 5 (SCL) on the Orin Nano developer kit are /dev/i2c-7
(i2c@c250000, 400 kHz). A register read is one combined transaction: write the
register number, repeated start, read n bytes.
"""
import ctypes
import fcntl
import os

_I2C_RDWR = 0x0707
_I2C_M_RD = 0x0001


class _Msg(ctypes.Structure):
    _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16),
                ("len", ctypes.c_uint16), ("buf", ctypes.POINTER(ctypes.c_uint8))]


class _RdWr(ctypes.Structure):
    _fields_ = [("msgs", ctypes.POINTER(_Msg)), ("nmsgs", ctypes.c_uint32)]


class I2cRegisters:
    """read(reg, n) / write(reg, value) for one device address."""

    def __init__(self, path="/dev/i2c-7", address=0x68):
        self.path = path
        self.address = address
        self.fd = os.open(path, os.O_RDWR)

    def _rdwr(self, *msgs):
        arr = (_Msg * len(msgs))(*msgs)
        fcntl.ioctl(self.fd, _I2C_RDWR, _RdWr(arr, len(msgs)))

    def read(self, reg, n=1):
        wbuf = (ctypes.c_uint8 * 1)(reg)
        rbuf = (ctypes.c_uint8 * n)()
        self._rdwr(_Msg(self.address, 0, 1, wbuf), _Msg(self.address, _I2C_M_RD, n, rbuf))
        return bytes(rbuf)

    def write(self, reg, value):
        buf = (ctypes.c_uint8 * 2)(reg, value & 0xFF)
        self._rdwr(_Msg(self.address, 0, 2, buf))

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
