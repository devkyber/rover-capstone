"""Compare register writes and signed register payloads with the Python driver."""
import math
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_imu.mpu9250 import MPU9250


class Registers:
    def __init__(self, chip):
        self.reads = {0x75: [chip], 0x49: [0x48 if chip == 0x71 else 0, 128, 255], 0x3a: [0x10]}
        self.writes = []

    def read(self, reg, length):
        return bytes(self.reads[reg][:length])

    def write(self, reg, value):
        self.writes.append(f"{reg}:{value}")


def main(executable):
    lines = iter(subprocess.check_output([str(Path(executable).resolve())], text=True).splitlines())
    for spi in (False, True):
        for chip in (0x70, 0x71, 0x73):
            regs = Registers(chip)
            mpu = MPU9250(regs, spi=spi, sleep=lambda seconds: None)
            mpu.start()
            assert mpu.read_fifo() == []
            assert next(lines).split() == [*regs.writes, str(int(mpu.has_mag)), str(mpu.fifo_overflows)]
    samples = MPU9250.parse_fifo(bytes([128, 0, 127, 255, 0, 0, 254, 121, 2, 34, 16, 0,
                                        0, 1, 255, 255, 0, 7, 0, 2, 0, 3, 0, 4, 17]))
    mag = MPU9250.convert_mag(bytes([1, 255, 2, 1, 3, 0, 0]), (.8, 1., 1.2))
    expected = [value for sample in samples for value in (*sample.gyro, *sample.accel)] + list(mag)
    actual = list(map(float, next(lines).split()))
    assert len(actual) == len(expected)
    assert all(math.isclose(a, b, abs_tol=1e-14) for a, b in zip(actual, expected))
    print(f"MPU parity passed for six register configurations and {len(actual)} decoded values")


if __name__ == "__main__":
    main(sys.argv[1])
