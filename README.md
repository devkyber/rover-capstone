# Rover Capstone

## One hardware runtime source snapshot

This branch archives the available One worktree at `c293a88`, including
local edits to the hardware runtime and Station. The field long-run
evaluation used the native drive, LiDAR and depth components from an
installed One release. See the [field launcher](https://github.com/devkyber/rover-capstone/blob/codex/field-long-run/jetson/long_run_field.launch.py)
and the [main handoff](https://github.com/devkyber/rover-capstone/blob/main/docs/11_handoff.md).
The [operator notes](OPERATOR.md) describe this branch's original setup.
The running release and exact binary hashes were not verified at closeout.

**Rover One · HOLD · 14 December**. On `one/drive`, start with the
[integration plan](ONE_PLAN.md), [field failure register](PAST_PROBLEMS.md)
and [operator card](OPERATOR.md). The [decision log](docs/08_plan.md)
identifies which parts of the original navigation stack remain active.
The archived vehicle instructions below do not authorize deployment.

Flip-tolerant, four-wheel independent-steering rover for the graduation
capstone. The chassis is symmetric: it detects which face is down and
drives normally either way up. ROS 2 Humble on a Jetson Orin Nano Super.

This repository starts fresh. The field-certified predecessor (skid-steer,
BMI088, hammer and camera pan) stays in
[devkyber/Rover](https://github.com/devkyber/Rover) as the reference and
manual-drive fallback. Code is carried over only where it still fits, with
its origin noted.

## What is here

| Path | Contents |
|---|---|
| [docs/](docs/README.md) | Handbook: architecture, hardware, setup, kinematics and flip, estimation, autonomy, data, plan |
| `ros2_ws/src/rover_interfaces` | Message contracts between layers (`FlipState`, `WheelStates`, `Observation`, `TerrainAssessment`, `Decision`) |
| `ros2_ws/src/rover_core` | Hardware-free swerve kinematics and flip classifier, with tests |
| `ros2_ws/src/rover_imu` | MPU-9250 SPI driver, `imu_node`, `mpu_check` wiring check |
| `ros2_ws/src/rover_estimation` | ESKF written for this vehicle: MPU-9250 prediction, swerve wheel velocity, standstill and flip handling; `estimator_node` |
| `ros2_ws/src/rover_drive` | Layer 0: drive node for the 4 + 4 DYNAMIXEL servos (or the simulated bus), `station_link` (old Station protocol), recorder, video, launch file, `dxl_check` tool |
| `ros2_ws/src/rover_lidar` | LDROBOT D800 driver (`/scan`) |
| `ros2_ws/src/rover_autonomy` | slam_toolbox and Nav2 settings for the swerve drive, frontier exploration, mission manager |
| `ros2_ws/src/rover_depth_layer` | Nav2 costmap plugin for D455 object and drop-edge occupancy |
| `ros2_ws/src/rover_sim` | Software-in-the-loop world: chassis, IMU, LiDAR, battery, people; scored scenarios |
| `sim/` | Docker image and scripts to run the simulation on a laptop |
| `station/` | Operator Station page, reworked from the Rover contest Station; served from the laptop |
| `jetson/install_ros.sh` | One-time Jetson setup: ROS 2 Humble, packages, runtime service |
| `tools/check_docs.py` | Checks that relative links in the docs resolve |

The remaining work includes the Scout bridge, visual odometry and terrain assessment.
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
on the MAP · AUTONOMY panel. The same launch starts autonomy on the vehicle
and in simulation. Select `profile:=vehicle` or `profile:=sim` on
`ros2 launch rover_drive drive.launch.py`. Autonomy moves on a mission
command. The independent drive and Station entry point is
`ros2 launch rover_drive layer0.launch.py`.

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
   E-STOP latches until an operator releases it. During manual driving, loss
   of Wi-Fi holds the last stick command. Autonomy stops on expiry of its
   collision-monitored command. INVERTED sets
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
cd ros2_ws/src/rover_estimation && PYTHONPATH=.:../rover_core python3 -m pytest test
```

```bash
python3 tools/check_docs.py
```

The estimation tests need NumPy and pytest. Building the workspace on the Jetson is in
[docs/03_setup.md](docs/03_setup.md).
