"""MPU-9250 over I2C or SPI: gyro + accelerometer through the FIFO, AK8963
magnetometer through the MPU's internal I2C master.

Units out: gyro rad/s, accel m/s^2, mag microtesla, temperature deg C, all in
the MPU's own sensor frame (the AK8963 axes are converted here). Mounting
into chassis_link is the estimator's job.

`regs` is any object with read(reg, n) -> bytes and write(reg, value):
rover_imu.i2c.I2cRegisters or rover_imu.spi.SpiRegisters on the Jetson, a
register-map fake in the tests. The only difference the chip sees is
I2C_IF_DIS, which must be set for SPI and must stay clear for I2C.
"""
from dataclasses import dataclass
import math
import struct
import time

G = 9.80665

# MPU-9250 registers
SMPLRT_DIV, CONFIG, GYRO_CONFIG, ACCEL_CONFIG, ACCEL_CONFIG2 = 0x19, 0x1A, 0x1B, 0x1C, 0x1D
FIFO_EN, I2C_MST_CTRL = 0x23, 0x24
I2C_SLV0_ADDR, I2C_SLV0_REG, I2C_SLV0_CTRL, I2C_SLV0_DO = 0x25, 0x26, 0x27, 0x63
INT_STATUS, ACCEL_XOUT_H, TEMP_OUT_H, EXT_SENS_DATA_00 = 0x3A, 0x3B, 0x41, 0x49
USER_CTRL, PWR_MGMT_1, PWR_MGMT_2 = 0x6A, 0x6B, 0x6C
FIFO_COUNTH, FIFO_R_W, WHO_AM_I = 0x72, 0x74, 0x75

# USER_CTRL bits
FIFO_ENABLE, I2C_MST_EN, I2C_IF_DIS, FIFO_RST, I2C_MST_RST = 0x40, 0x20, 0x10, 0x04, 0x02

# AK8963
AK_ADDR = 0x0C
AK_WIA, AK_HXL, AK_CNTL1, AK_CNTL2, AK_ASAX = 0x00, 0x03, 0x0A, 0x0B, 0x10

KNOWN_IDS = {0x71: "MPU-9250", 0x73: "MPU-9255", 0x70: "MPU-6500 (no magnetometer)"}

GYRO_LSB = 16.4            # LSB per deg/s at +-2000 deg/s
ACCEL_LSB = 2048.0         # LSB per g at +-16 g
MAG_UT_PER_LSB = 0.15      # 16-bit output
SAMPLE_HZ = 200.0          # 1 kHz internal / (1 + SMPLRT_DIV)
FIFO_BYTES = 12            # accel xyz + gyro xyz per sample
FIFO_SIZE = 512


@dataclass
class ImuSample:
    gyro: tuple            # rad/s, sensor frame
    accel: tuple           # m/s^2, sensor frame


class MPU9250Error(RuntimeError):
    pass


class MPU9250:
    def __init__(self, regs, spi=False, sleep=time.sleep):
        self.regs = regs
        self.if_dis = I2C_IF_DIS if spi else 0
        self.sleep = sleep
        self.who_am_i = None
        self.has_mag = False
        self.mag_adjust = (1.0, 1.0, 1.0)
        self.fifo_overflows = 0

    # ── register access ──────────────────────────────────────────────────
    def read(self, reg, n=1):
        return self.regs.read(reg, n)

    def write(self, reg, value):
        self.regs.write(reg, value)

    def _ak_write(self, reg, value):
        self.write(I2C_SLV0_ADDR, AK_ADDR)
        self.write(I2C_SLV0_REG, reg)
        self.write(I2C_SLV0_DO, value)
        self.write(I2C_SLV0_CTRL, 0x81)
        self.sleep(0.01)

    def _ak_read(self, reg, n):
        self.write(I2C_SLV0_ADDR, AK_ADDR | 0x80)
        self.write(I2C_SLV0_REG, reg)
        self.write(I2C_SLV0_CTRL, 0x80 | n)
        self.sleep(0.01)
        return self.read(EXT_SENS_DATA_00, n)

    # ── setup ────────────────────────────────────────────────────────────
    def identify(self):
        self.who_am_i = self.read(WHO_AM_I)[0]
        return self.who_am_i

    def start(self):
        self.write(PWR_MGMT_1, 0x80)              # device reset
        self.sleep(0.1)
        self.write(USER_CTRL, self.if_dis)        # SPI: stay in SPI mode
        self.write(PWR_MGMT_1, 0x01)              # PLL clock
        self.sleep(0.05)
        who = self.identify()
        if who not in KNOWN_IDS:
            raise MPU9250Error(f"WHO_AM_I 0x{who:02X}: no MPU-9250 answering")
        self.write(PWR_MGMT_2, 0x00)              # all axes on
        self.write(CONFIG, 0x02)                  # gyro DLPF 92 Hz, FIFO overwrites oldest
        self.write(SMPLRT_DIV, int(1000 / SAMPLE_HZ) - 1)
        self.write(GYRO_CONFIG, 0x18)             # +-2000 deg/s
        self.write(ACCEL_CONFIG, 0x18)            # +-16 g
        self.write(ACCEL_CONFIG2, 0x02)           # accel DLPF 99 Hz
        self.has_mag = False
        if who != 0x70:
            for _ in range(3):
                self.has_mag = self._start_mag()
                if self.has_mag:
                    break
            if not self.has_mag:
                self._stop_mag()
        self.reset_fifo()

    def _stop_mag(self):
        # A half-configured internal I2C master stalls the FIFO: leave it fully off.
        self.write(I2C_SLV0_CTRL, 0x00)
        self.write(USER_CTRL, self.if_dis | I2C_MST_RST)
        self.sleep(0.01)
        self.write(USER_CTRL, self.if_dis)
        self.write(I2C_MST_CTRL, 0x00)

    def _start_mag(self):
        self.write(USER_CTRL, self.if_dis | I2C_MST_RST)
        self.sleep(0.01)
        self.write(USER_CTRL, self.if_dis | I2C_MST_EN)
        self.write(I2C_MST_CTRL, 0x0D)            # 400 kHz
        self.sleep(0.01)
        self._ak_write(AK_CNTL2, 0x01)            # soft reset
        self.sleep(0.1)
        if self._ak_read(AK_WIA, 1)[0] != 0x48:
            return False
        self._ak_write(AK_CNTL1, 0x00)
        self._ak_write(AK_CNTL1, 0x0F)            # fuse ROM access
        asa = self._ak_read(AK_ASAX, 3)
        self.mag_adjust = tuple((a - 128) / 256.0 + 1.0 for a in asa)
        self._ak_write(AK_CNTL1, 0x00)
        self._ak_write(AK_CNTL1, 0x16)            # 16-bit, continuous 100 Hz
        # Leave SLV0 reading HXL..ST2 (7 bytes) into EXT_SENS_DATA continuously.
        self.write(I2C_SLV0_ADDR, AK_ADDR | 0x80)
        self.write(I2C_SLV0_REG, AK_HXL)
        self.write(I2C_SLV0_CTRL, 0x87)
        return True

    def reset_fifo(self):
        ctrl = self.if_dis | (I2C_MST_EN if self.has_mag else 0)
        self.write(FIFO_EN, 0x00)
        self.write(USER_CTRL, ctrl | FIFO_RST)
        self.sleep(0.001)
        self.write(USER_CTRL, ctrl | FIFO_ENABLE)
        self.write(FIFO_EN, 0x78)                 # gyro x, y, z + accel

    # ── data ─────────────────────────────────────────────────────────────
    @staticmethod
    def parse_fifo(data):
        out = []
        for i in range(0, len(data) - FIFO_BYTES + 1, FIFO_BYTES):
            ax, ay, az, gx, gy, gz = struct.unpack(">6h", data[i:i + FIFO_BYTES])
            k = math.radians(1.0 / GYRO_LSB)
            out.append(ImuSample((gx * k, gy * k, gz * k),
                                 (ax * G / ACCEL_LSB, ay * G / ACCEL_LSB, az * G / ACCEL_LSB)))
        return out

    def read_fifo(self):
        """All whole samples in the FIFO, oldest first. Overflow resets it."""
        if self.read(INT_STATUS)[0] & 0x10:
            self.fifo_overflows += 1
            self.reset_fifo()
            return []
        hi, lo = self.read(FIFO_COUNTH, 2)
        count = ((hi & 0x1F) << 8) | lo
        if count >= FIFO_SIZE - FIFO_BYTES:
            self.fifo_overflows += 1
            self.reset_fifo()
            return []
        n = (count // FIFO_BYTES) * FIFO_BYTES
        if n == 0:
            return []
        return self.parse_fifo(self.read(FIFO_R_W, n))

    def read_now(self):
        """Latest accel, temperature and gyro registers (no FIFO)."""
        raw = self.read(ACCEL_XOUT_H, 14)
        ax, ay, az, t, gx, gy, gz = struct.unpack(">7h", raw)
        s = self.parse_fifo(struct.pack(">6h", ax, ay, az, gx, gy, gz))[0]
        return s, t / 333.87 + 21.0

    @staticmethod
    def convert_mag(raw7, adjust):
        """EXT_SENS_DATA HXL..ST2 -> microtesla in the MPU sensor frame, or None."""
        if len(raw7) < 7 or raw7[6] & 0x08:      # HOFL: magnetic overflow
            return None
        hx, hy, hz = struct.unpack("<3h", raw7[:6])
        mx = hx * adjust[0] * MAG_UT_PER_LSB
        my = hy * adjust[1] * MAG_UT_PER_LSB
        mz = hz * adjust[2] * MAG_UT_PER_LSB
        return (my, mx, -mz)                       # AK8963 axes -> MPU axes

    def read_mag(self):
        if not self.has_mag:
            return None
        return self.convert_mag(self.read(EXT_SENS_DATA_00, 7), self.mag_adjust)
