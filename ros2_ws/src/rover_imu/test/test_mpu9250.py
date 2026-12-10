import math
import struct
import unittest

from rover_imu import mpu9250 as m


class FakeRegs:
    """Register map with WHO_AM_I and a FIFO; AK8963 answers through EXT_SENS_DATA."""

    def __init__(self, who=0x71, fifo=b""):
        self.regs = bytearray(128)
        self.regs[m.WHO_AM_I] = who
        self.fifo = bytearray(fifo)
        self.writes = []

    def read(self, reg, n=1):
        if reg == m.FIFO_R_W:
            out, self.fifo = bytes(self.fifo[:n]), self.fifo[n:]
            return out
        if reg == m.FIFO_COUNTH:
            c = len(self.fifo)
            return bytes([c >> 8, c & 0xFF])
        if reg == m.EXT_SENS_DATA_00 and self.regs[m.I2C_SLV0_REG] == m.AK_WIA:
            return bytes([0x48]) + bytes(n - 1)
        if reg == m.EXT_SENS_DATA_00 and self.regs[m.I2C_SLV0_REG] == m.AK_ASAX:
            return bytes([128, 128, 128])[:n]
        return bytes(self.regs[reg:reg + n])

    def write(self, reg, value):
        self.regs[reg] = value
        self.writes.append((reg, value))


class TestMpu9250(unittest.TestCase):
    def test_spi_sets_i2c_if_dis(self):
        regs = FakeRegs()
        m.MPU9250(regs, spi=True, sleep=lambda s: None).start()
        self.assertIn((m.USER_CTRL, m.I2C_IF_DIS), regs.writes[:3])
        self.assertTrue(regs.regs[m.USER_CTRL] & m.I2C_IF_DIS)

    def test_i2c_never_disables_i2c(self):
        regs = FakeRegs()
        m.MPU9250(regs, sleep=lambda s: None).start()
        self.assertFalse(any(r == m.USER_CTRL and v & m.I2C_IF_DIS for r, v in regs.writes))

    def test_start_configures_ranges(self):
        spi = FakeRegs()
        dev = m.MPU9250(spi, sleep=lambda s: None)
        dev.start()
        self.assertEqual(spi.regs[m.GYRO_CONFIG], 0x18)
        self.assertEqual(spi.regs[m.ACCEL_CONFIG], 0x18)
        self.assertEqual(spi.regs[m.SMPLRT_DIV], 4)
        self.assertEqual(spi.regs[m.FIFO_EN], 0x78)
        self.assertTrue(dev.has_mag)

    def test_wrong_id_raises(self):
        with self.assertRaises(m.MPU9250Error):
            m.MPU9250(FakeRegs(who=0x00), sleep=lambda s: None).start()

    def test_mpu6500_has_no_mag(self):
        dev = m.MPU9250(FakeRegs(who=0x70), sleep=lambda s: None)
        dev.start()
        self.assertFalse(dev.has_mag)
        self.assertIsNone(dev.read_mag())

    def test_fifo_units(self):
        one_g = int(m.ACCEL_LSB)
        dps100 = round(100 * m.GYRO_LSB)
        raw = struct.pack(">6h", 0, 0, one_g, 0, 0, dps100) * 3 + b"\x01\x02"  # partial sample stays
        dev = m.MPU9250(FakeRegs(fifo=raw), sleep=lambda s: None)
        dev.has_mag = False
        out = dev.read_fifo()
        self.assertEqual(len(out), 3)
        self.assertAlmostEqual(out[0].accel[2], m.G, places=3)
        self.assertAlmostEqual(out[0].gyro[2], math.radians(100), places=4)

    def test_mag_axes_and_overflow(self):
        raw = struct.pack("<3h", 100, 200, 300) + bytes([0x10])
        x, y, z = m.MPU9250.convert_mag(raw, (1.0, 1.0, 1.0))
        self.assertAlmostEqual(x, 200 * 0.15)       # MPU x = AK y
        self.assertAlmostEqual(y, 100 * 0.15)       # MPU y = AK x
        self.assertAlmostEqual(z, -300 * 0.15)      # MPU z = -AK z
        self.assertIsNone(m.MPU9250.convert_mag(raw[:6] + bytes([0x08]), (1, 1, 1)))


if __name__ == "__main__":
    unittest.main()
