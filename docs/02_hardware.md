# Hardware

## System

```mermaid
flowchart LR
    Station["Laptop · Station"] <-->|"Ethernet"| AP["Router · LAN"]
    AP <-->|"5 GHz Wi-Fi"| Jetson["Jetson Orin Nano Super"]
    AP <-->|"2.4 GHz Wi-Fi"| Scout["Scout 1 / Scout 2 · ESP32"]
    Jetson <-->|"USB"| U2D2["U2D2"]
    U2D2 <-->|"RS-485 · Protocol 2.0"| DXL["4 drive + 4 steering DYNAMIXEL"]
    Jetson <-->|"USB serial"| Pico["Pico 2 · PDB"]
    Pico <-->|"I2C"| INA["INA226 · battery"]
    Jetson <-->|"I2C · /dev/i2c-7"| MPU["MPU-9250 · body IMU + magnetometer"]
    Jetson <-->|"USB 3"| D455["RealSense D455 · RGB, depth, IMU"]
    Jetson <-->|"USB serial"| LiDAR["LDROBOT D800 LiDAR"]
```

| System | Part | Role |
|---|---|---|
| Compute | Jetson Orin Nano Super Developer Kit, NVMe | All ROS nodes, recording |
| Drive | 4 × XH430-V350-R (carried over) | Wheel spin, velocity mode |
| Steering | 4 × XH430-V350-R (model number 1040, read on the bus 2026-12-08) | Wheel heading about a vertical axis, position mode |
| Bus | U2D2, 4.5 Mbps, Protocol 2.0 | One bus for all eight servos |
| Body IMU | MPU-9250 | Gyro, accelerometer, AK8963 magnetometer |
| Depth camera | Intel RealSense D455 | Live video, depth, VO input, second IMU |
| LiDAR | LDROBOT D800 | 2D scan for SLAM and obstacles |
| Power | Rover PDB, 6S battery | Rails and battery measurement |
| Battery monitor | Pico 2 + INA226 on the PDB | Pack voltage, current, charge |
| Scouts | Two ESP32 Scout units | Their own sensors; raw data recorded by the Rover |

Mounting rules that follow from the flip-capable chassis (the software
assumes them; [06](06_autonomy.md)):

- **LiDAR on the flip axis.** Turning over mirrors anything off the axis
  (y → −y for a roll flip). SLAM keeps the laser offset it saw first, so an
  off-axis LiDAR would leave a constant position error after every flip.
- **D455 faces forward.** A level camera on the chassis mid-plane preserves
  similar floor coverage on both faces. A fixed downward tilt points up after
  a roll flip. See the [D455 mount calculation and calibration](03_setup.md#d455-depth-and-mount).

Removed from the old vehicle: Clegg hammer and its cylinder, STRING
wind/release servos, camera pan servo, Arducam B0201, BMI088, Nano Clegg
receiver.

## MPU-9250 on the Jetson header

The MPU-9250 is the body IMU: gyro and accelerometer for the ESKF prediction,
plus the AK8963 magnetometer. It is connected by **I²C with four wires** to
J12 pins 3/5, which are `/dev/i2c-7` (`i2c@c250000`, 400 kHz) on the
Orin Nano developer kit.

![MPU-9250 to J12 wiring](assets/mpu9250_wiring.svg)

This table is for the **Jetson Orin Nano Super Developer Kit (P3768) J12
40-pin header** and a **GY-9250-style breakout** (pins VCC, GND, SCL, SDA, EDA,
ECL, AD0, INT, NCS, FSYNC). J12 numbers are **physical pin numbers**; read
them from the pin-1 mark on the board. Odd pins are one row, even pins the
other.

| J12 | Jetson signal | Breakout pin |
|---|---|---|
| 1 | 3.3 V | VCC |
| 6 | GND | GND |
| 3 | I2C SDA (`/dev/i2c-7`) | SDA |
| 5 | I2C SCL (`/dev/i2c-7`) | SCL |
| — | — | EDA, ECL, AD0, INT, NCS, FSYNC: leave open |

- Power off before wiring. **Do not use the 5 V pins 2 and 4.**
- NCS left open is pulled high on the breakout, which keeps the chip in I²C
  mode. AD0 left open is pulled low, which sets address **0x68** (AD0 to
  3.3 V gives 0x69; the check tool tries both).
- The developer kit already has pull-up resistors on pins 3/5, and so do most
  breakouts; no extra resistors are needed.
- Keep the wires short (under about 20 cm).
- Mount the board rigidly near the middle of the chassis, flat, with no foam.
  The default mounting is chip side toward the chassis top, the board's
  printed **+X toward the front** and **+Y toward the left**. Any other fixed
  orientation is fine: set `imu_rpy_deg` in
  `rover_estimation/config/estimation.yaml`.
- Keep it away from motors, the battery leads and steel; this matters for the
  magnetometer.

After wiring, check it from the Jetson (no ROS needed):

```bash
python3 ~/rover-capstone/ros2_ws/src/rover_imu/rover_imu/mpu_check.py
```

Expected: `I2C /dev/i2c-7 address 0x68`, `WHO_AM_I 0x71 (MPU-9250)`,
`AK8963 WIA 0x48`, about 200 samples/s, accelerometer norm near 9.8 m/s², gyro
near 0 with the rover still, and a magnetometer field of roughly 25–65 µT.
`0x70` means an MPU-6500 (no magnetometer); `0x73` is an MPU-9255 and works
the same. "Nothing answers at 0x68 or 0x69" means power, ground or SDA/SCL.

First connection on this chassis (2026-12-08, sensor held in hand, not yet
mounted): `WHO_AM_I 0x71`, AK8963 `WIA 0x48`, 196–202 samples/s, accelerometer
norm 9.85–9.93 m/s², field 52–73 µT. The bias, noise and mounting values in
the estimator still have to come from a recording with the sensor mounted.

**SPI alternative.** The driver also runs over SPI0 (faster, seven wires:
SDA→19 MOSI, AD0→21 MISO, SCL→23 SCK, NCS→24 CS0, FSYNC→9 GND, plus power).
Set the `imu_mpu` node's `interface` parameter to `spi` and run
`mpu_check.py --spi`. On 2026-12-08 the SPI pins were enabled on the
replacement board ([03 Setup](03_setup.md#spi-for-the-mpu-9250)) and
`mpu_check.py --spi --loopback` with a 19–21 jumper returned every byte; a
four-wire connection to the SPI pins read `0x00` because the chip was still
in I²C mode with NCS open.

Driver settings (owned by `rover_imu/mpu9250.py`):

| Item | Setting | Why |
|---|---|---|
| Bus | I²C 400 kHz at 0x68 (SPI mode 3, 1 MHz as the alternative) | Four wires; 200 Hz of 12-byte samples needs about a quarter of the I²C bandwidth |
| Interface bit | `I2C_IF_DIS` clear on I²C, set right after reset on SPI | The bit switches the chip's host interface |
| Gyro / accel range | ±2000 °/s, ±16 g | Tumbles and landings must not clip |
| Filter and rate | DLPF about 92 Hz gyro and 99 Hz accel, 200 Hz sample rate | Matches the ESKF prediction rate |
| Sample path | FIFO, read in batches every 20 ms; overflow resets the FIFO and is counted | No lost samples between reads |
| Magnetometer | AK8963 read by the MPU's internal I²C master into `EXT_SENS_DATA`, 100 Hz, 16-bit | Same code path on I²C and SPI |
| Identity check | `WHO_AM_I` (0x75): 0x71 MPU-9250, 0x73 MPU-9255, 0x70 MPU-6500; AK8963 `WIA` = 0x48 | Many breakouts sold as MPU-9250 are MPU-6500 |

The AK8963 axes differ from the gyro and accelerometer axes (x and y swapped,
z reversed). The driver converts magnetometer data into the MPU's sensor
frame before anything else uses it.

## LiDAR (LDROBOT D800 = STL-27L sensor)

From the STL-27L datasheet V0.3 (2022-10-12), section 5.3. The sensor has a
ZH1.5T-4P (1.5 mm) connector; the D800 kit's CP2102 adapter board turns it
into USB (`/dev/lidar`).

| Pin | Signal | Direction | Level |
|---|---|---|---|
| 1 | Tx | Output, LiDAR data | 3.3 V (max 3.6 V) |
| 2 | PWM | Input, motor speed | 0–3.6 V; **ground it** when not controlling speed (then 10 Hz internal) |
| 3 | GND | Power | 0 V |
| 4 | P5V | Power | 4.5–5.5 V, typ 5 V, ≤ 290 mA |

UART 921600 baud, 8N1, transmit only. Scan 6–13 Hz (10 Hz default),
21 600 points/s, 0.167° at 10 Hz. Range 0.03–25 m (80 % white),
0.03–10 m (4 % black).

Angles: 0° is where the small triangle (△) on the top cover points (the
sensor's X axis, datasheet figure 5.5), the origin is the centre of rotation, and the angle grows
**clockwise** seen from above. ROS wants counter-clockwise; `rover_lidar`
converts (`ld_protocol.py`, `-angle + angle_offset_deg`). After mounting, set
`angle_offset_deg` in `rover_lidar/config/lidar.yaml` so a wall straight
ahead of the chassis appears at 0° in `/scan`.

Datasheet copies: [morpheusTEK](https://resources.ampheo.com/static/datasheets/morpheus-tek/stl-27l.pdf),
[Waveshare wiki](https://www.waveshare.com/wiki/DTOF_LIDAR_STL27L).

## DYNAMIXEL bus

| IDs | Joint | Mode |
|---|---|---|
| 1–4 | Drive | Velocity |
| 5–8 | Steering | Position (Extended Position only if the steering passes ±180°) |

IDs by corner, drive / steering (top view, front up; steering set on the
vehicle 2026-12-08, drive from the 2026-12-09 sketch):

```text
              Front
   FL  3 / 7 ┌────────┐ 4 / 8  FR
             │        │
             │        │
   RL  2 / 6 └────────┘ 1 / 5  RR
              Back
```

The present configuration is for nominal 200 mm wheels. The drive and
estimator share the radius in [rover.yaml](../ros2_ws/src/rover_drive/config/rover.yaml).
The footprint is the provisional tyre sweep from the USD model.
[Loaded rolling-radius calibration](05_estimation.md#wheel-radius-and-lidar-range-check)

Mass: 3.04 kg complete, weighed 2026-12-09 with the 100 mm wheels
(`sim/physics/flip_study.py` uses it).

The IDs go around the chassis (5 RR → 6 RL → 7 FL → 8 FR), so the steering
ID is not the drive ID + 4. The driver's parameter file maps each corner name
to its two IDs explicitly.
ID 5 was the old vehicle's cylinder; that servo is not on this bus. Every cycle uses one sync
write for goals and one sync read for Present Position, Velocity, Current
and Hardware Error Status, so eight servos cost two bus transactions.

Steering encoder notes:

- Present Position has 4096 counts per turn (about 0.09°). Set the
  straight-ahead zero with Homing Offset once the modules are assembled.
- Gear backlash or a belt between servo and wheel adds error the encoder
  cannot see. Record the gearing in the driver parameters.
- Multi-turn counts reset when power is lost. The drive controller selects
  the nearest copy of the calibrated straight-ahead zero. For Ø200 the four
  modules have asymmetric [steering ranges](04_kinematics_and_flip.md#ø200-steering-limits).
- Under load the steering servo can be pushed off its goal. The odometry uses
  Present Position, not the goal.

Check the voltage rating of each chosen servo model against the motor rail
before connecting it.

## PDB and Pico

The same Rover PDB is used. Its CAD, BOM and pinout live in the
[PCB repository](https://github.com/devkyber/PCB/blob/main/projects/rover-pdb/README.md).
On this vehicle the Pico only measures the battery through the INA226
(I2C0 on GP16/GP17). The servo outputs GP0–GP3 and the spare J9 header
(3V3, GP18–GP21, GND) are unused. There is no Pico deadman; stopping on lost
commands is done on the Jetson in Layer 0.

## Network

The router LAN, Wi-Fi profiles, SSH aliases and recovery steps are the same
as the old vehicle; see `docs/11_jetson_bringup.md` in devkyber/Rover until
they are moved here. Credentials live only in ignored `*.local.md` files or
the credential store.
