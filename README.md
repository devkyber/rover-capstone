# Rover Capstone

Flip-tolerant, four-wheel independent-steering rover for the graduation
capstone. The chassis is symmetric: it detects which face is down and
drives normally either way up. ROS 2 Humble on a Jetson Orin Nano Super.

## Field results

In the longer indoor trial the rover drove **90.00 m autonomously** and mapped **502.8 m² of free space** across a corridor and lobby. The rover also returned through a column course. Three completed returns ended within **4.41–6.10 cm** of the start on the onboard map.

[Indoor results and CSV data](docs/evidence/indoor/README.md) · [Ramp experiments](docs/evidence/ramp-2026-12-17/README.md) · [Technical presentation](docs/evidence/rover-technical-presentation.pdf)

The team developed the rover chassis and wheels, electronics and navigation, and the jumping Scout mechanism and control boards. The indoor measurements describe the main rover operating independently. The two platforms underwent separate motion trials.

## Source guide

The `main` branch contains the integration workspace. The `field-long-run-2026` and `field-one-2026` tags preserve the original field code.

Start with the [project handoff](docs/11_handoff.md) for the source snapshots,
field status and recorded results. For a Scout bench test, start with the
[Scout test guide](scout/README.md).

The field-certified skid-steer predecessor stays in
[devkyber/rover-contest](https://github.com/devkyber/rover-contest) as a reference and
manual-drive fallback.

## What is here

| Path | Contents |
|---|---|
| [docs/](docs/README.md) | Handbook: architecture, hardware, setup, kinematics and flip, estimation, autonomy, data, plan |
| `ros2_ws/src/rover_interfaces` | Message contracts between layers (`FlipState`, `WheelStates`, `Observation`, `TerrainAssessment`, `Decision`) |
| `ros2_ws/src/rover_core` | Hardware-free swerve kinematics and flip classifier, with tests |
| `ros2_ws/src/rover_imu` | MPU-9250 SPI driver, `imu_node`, `mpu_check` wiring check |
| `ros2_ws/src/rover_estimation` | ESKF written for this vehicle: MPU-9250 prediction, swerve wheel velocity, standstill and flip handling; `estimator_node` |
| `ros2_ws/src/rover_drive` | Layer 0: drive node for the 4 + 4 DYNAMIXEL servos (or the simulated bus), `station_link` (old Station protocol), recorder, video, launch file, `dxl_check` tool |
| `ros2_ws/src/rover_scout` | V22 Scout LAN client, Station controls and board telemetry. [Pairing and recovery](docs/03_setup.md#v22-scout) and [field status](docs/08_plan.md#v22-scout-update). |
| `ros2_ws/src/rover_lidar` | LDROBOT D800 driver (`/scan`) |
| `ros2_ws/src/rover_autonomy` | slam_toolbox and Nav2 settings for the swerve drive, frontier exploration, mission manager |
| `ros2_ws/src/rover_sim` | Software-in-the-loop world: chassis, IMU, LiDAR, battery, people; scored scenarios |
| `sim/` | Docker image and scripts to run the simulation on a laptop |
| `station/` | Operator Station page, reworked from the Rover contest Station; served from the laptop |
| [`scout/`](scout/README.md) | V22 ESP32-S3 firmware, USB Mac GUI and offline verification |
| `jetson/` | Jetson installation, calibration and recording helpers |
| `tools/check_docs.py` | Checks that relative links in the docs resolve |

The remaining work includes Scout validation on the vehicle, visual odometry and terrain assessment.
See the [project plan](docs/08_plan.md).

## Autonomy and simulation

The autonomy stack (SLAM, Nav2, frontier exploration, patrols, return home,
E-STOP and low-battery rules)
is in [docs/06_autonomy.md](docs/06_autonomy.md). Try it without the
vehicle; the simulator runs the same code against a simulated chassis
([docs/09_simulation.md](docs/09_simulation.md)):

```bash
sim/start_sim.sh lab
```

Then start the Station (below) with `--rover localhost` and press EXPLORE
on the MAP · AUTONOMY panel. On the vehicle the runtime starts autonomy too
(`use_autonomy` defaults to true since 2026-12-09); it moves only on a mission
command, and `use_autonomy:=false` leaves it out.

## Drive the rover

1. Power the motors, connect the U2D2 to the Jetson.
2. The `rover-capstone` service starts the drive stack at boot
   (`sudo systemctl restart rover-capstone` after a deploy).
3. On the laptop (same network as the rover), start the Station:

   ```bash
   python3 station/station.py --rover rover.local
   ```

   At the field use `--rover 192.168.0.200`. It opens
   `http://localhost:8765/` in Chrome/Edge; the page talks to the rover's
   `station_link` node on port 8000.
4. Drive with the on-screen pad, W/S (forward), A/D (turn), Q/E or the arrow
   keys (sideways), or a gamepad. Releasing all input stops the wheels;
   E-STOP latches until an operator releases it. The drive node stops
   after the operator or collision-monitored autonomy command expires.
   INVERTED sets
   the flip mapping by hand until the IMU estimate runs.

First time on a new chassis, set the steering zeros before driving
([03 Setup](docs/03_setup.md#steering-zero)).

## Quick checks (any computer, no ROS)

```bash
cd ros2_ws/src/rover_core && PYTHONPATH=. python3 -m unittest discover -s test -p 'test_*.py'
```

```bash
cd ros2_ws/src/rover_imu && PYTHONPATH=. python3 -m unittest discover -s test -p 'test_*.py'
```

```bash
cd ros2_ws/src/rover_estimation && PYTHONPATH=.:../rover_core python3 -m unittest discover -s test -p 'test_*.py'
```

```bash
python3 tools/check_docs.py
```

The ESKF test needs NumPy. Building the workspace on the Jetson is in
[docs/03_setup.md](docs/03_setup.md).
