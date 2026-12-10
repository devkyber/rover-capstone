"""Linux spidev access through ioctl, with no Python package dependency.

The Jetson image has /dev/spidev0.0 but no `spidev` module; this file is the
whole SPI layer the MPU-9250 driver needs (full-duplex transfers with CS held
for the whole transfer).
"""
import ctypes
import fcntl
import os

_SPI_IOC_WR_MODE = 0x40016B01
_SPI_IOC_WR_BITS_PER_WORD = 0x40016B03
_SPI_IOC_WR_MAX_SPEED_HZ = 0x40046B04
_SPI_IOC_MESSAGE_1 = 0x40206B00          # _IOW('k', 0, struct spi_ioc_transfer[1])


class _Transfer(ctypes.Structure):
    _fields_ = [("tx_buf", ctypes.c_uint64), ("rx_buf", ctypes.c_uint64),
                ("len", ctypes.c_uint32), ("speed_hz", ctypes.c_uint32),
                ("delay_usecs", ctypes.c_uint16), ("bits_per_word", ctypes.c_uint8),
                ("cs_change", ctypes.c_uint8), ("tx_nbits", ctypes.c_uint8),
                ("rx_nbits", ctypes.c_uint8), ("word_delay_usecs", ctypes.c_uint8),
                ("pad", ctypes.c_uint8)]


assert ctypes.sizeof(_Transfer) == 32


class SpiDevice:
    def __init__(self, path="/dev/spidev0.0", mode=3, speed_hz=1_000_000):
        self.path = path
        self.speed_hz = speed_hz
        self.fd = os.open(path, os.O_RDWR)
        fcntl.ioctl(self.fd, _SPI_IOC_WR_MODE, ctypes.c_uint8(mode))
        fcntl.ioctl(self.fd, _SPI_IOC_WR_BITS_PER_WORD, ctypes.c_uint8(8))
        fcntl.ioctl(self.fd, _SPI_IOC_WR_MAX_SPEED_HZ, ctypes.c_uint32(speed_hz))

    def transfer(self, data):
        n = len(data)
        tx = (ctypes.c_uint8 * n)(*data)
        rx = (ctypes.c_uint8 * n)()
        t = _Transfer(tx_buf=ctypes.addressof(tx), rx_buf=ctypes.addressof(rx), len=n,
                      speed_hz=self.speed_hz, bits_per_word=8)
        fcntl.ioctl(self.fd, _SPI_IOC_MESSAGE_1, t)
        return bytes(rx)

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


class SpiRegisters:
    """read(reg, n) / write(reg, value) over SPI (bit 7 of the first byte = read)."""

    def __init__(self, path="/dev/spidev0.0", speed_hz=1_000_000):
        self.dev = SpiDevice(path, 3, speed_hz)
        self.path = path

    def read(self, reg, n=1):
        return self.dev.transfer(bytes([reg | 0x80]) + bytes(n))[1:]

    def write(self, reg, value):
        self.dev.transfer(bytes([reg & 0x7F, value & 0xFF]))

    def close(self):
        self.dev.close()
