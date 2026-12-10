#!/usr/bin/env python3
"""Check the MPU-9250 wiring from the Jetson. No ROS needed, no motion.

    python3 ~/rover-capstone/ros2_ws/src/rover_imu/rover_imu/mpu_check.py
    ... --watch          keep printing (Ctrl+C to stop)
    ... --spi            the 7-wire SPI wiring instead of I2C (J12 pins 3/5)
    ... --spi --loopback Jetson-side SPI test: jumper J12 pin 19 to pin 21
                         (sensor's AD0 wire off); bytes sent must come back
"""
import argparse
import math
import os
import sys
import time

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rover_imu.mpu9250 import KNOWN_IDS, MPU9250, MPU9250Error, SAMPLE_HZ  # noqa: E402
from rover_imu.i2c import I2cRegisters  # noqa: E402
from rover_imu.spi import SpiDevice, SpiRegisters  # noqa: E402


def open_i2c(device):
    """Find the MPU at 0x68 (AD0 low / open) or 0x69 (AD0 high)."""
    for addr in (0x68, 0x69):
        regs = I2cRegisters(device, addr)
        try:
            regs.read(0x75)
            return regs
        except OSError:
            regs.close()
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--device", help="default /dev/i2c-7, or /dev/spidev0.0 with --spi")
    ap.add_argument("--spi", action="store_true")
    ap.add_argument("--watch", action="store_true")
    ap.add_argument("--loopback", action="store_true")
    args = ap.parse_args()
    device = args.device or ("/dev/spidev0.0" if args.spi else "/dev/i2c-7")
    if args.loopback:
        try:
            spi = SpiDevice(device if args.spi else "/dev/spidev0.0")
        except OSError as exc:
            sys.exit(f"cannot open SPI: {exc}")
        sent = bytes([0xA5, 0x5A, 0xFF, 0x00, 0x3C])
        got = spi.transfer(sent)
        print(f"sent {sent.hex(' ')}  got {got.hex(' ')}")
        print("LOOPBACK OK: Jetson SPI pins 19/21/23 work; check the sensor's power and wires"
              if got == sent else
              "LOOPBACK FAILED: Jetson SPI pins not working (pinmux or the jumper)")
        spi.close()
        return
    if args.spi:
        regs = SpiRegisters(device)
        hint = "check 3.3 V, GND, SCK 23, MOSI 19, MISO 21, CS0 24"
    else:
        regs = open_i2c(device)
        if regs is None:
            sys.exit(f"nothing answers at 0x68 or 0x69 on {device}\n"
                     "  check VCC -> pin 1, GND -> pin 6, SDA -> pin 3, SCL -> pin 5")
        hint = "an I2C device answers but is not an MPU-9250"
        print(f"I2C {device} address 0x{regs.address:02X}")
    mpu = MPU9250(regs, spi=args.spi)
    who = mpu.identify()
    print(f"WHO_AM_I 0x{who:02X} ({KNOWN_IDS.get(who, 'unknown: check wiring')})")
    try:
        mpu.start()
    except MPU9250Error as exc:
        sys.exit(str(exc) + "\n  " + hint)
    print("AK8963 WIA 0x48 (magnetometer ok)" if mpu.has_mag else
          "AK8963 not answering: no magnetometer (MPU-6500 or a bad board)")
    print(f"mag sensitivity adjust {tuple(round(a, 3) for a in mpu.mag_adjust)}")
    while True:
        samples, t_end = [], time.monotonic() + 1.0
        while time.monotonic() < t_end:
            samples += mpu.read_fifo()
            time.sleep(0.02)
        _, temp = mpu.read_now()
        mag = mpu.read_mag()
        if not samples:
            print("no FIFO samples")
        else:
            n = len(samples)
            g = [sum(s.gyro[i] for s in samples) / n for i in range(3)]
            a = [sum(s.accel[i] for s in samples) / n for i in range(3)]
            print(f"{n:4d} samples/s (expect {SAMPLE_HZ:.0f})  "
                  f"accel [{a[0]:+6.2f} {a[1]:+6.2f} {a[2]:+6.2f}] |a| {math.hypot(*a):5.2f} m/s2  "
                  f"gyro [{math.degrees(g[0]):+6.2f} {math.degrees(g[1]):+6.2f} {math.degrees(g[2]):+6.2f}] deg/s  "
                  f"temp {temp:4.1f} C")
        if mag:
            print(f"     mag [{mag[0]:+6.1f} {mag[1]:+6.1f} {mag[2]:+6.1f}] |m| {math.hypot(*mag):5.1f} uT")
        if mpu.fifo_overflows:
            print(f"     FIFO overflows {mpu.fifo_overflows}")
        if not args.watch:
            break
    regs.close()


if __name__ == "__main__":
    main()
