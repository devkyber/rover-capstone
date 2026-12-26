# Handbook

Start here if you are new to the project. Read in order the first time; later,
jump to the page that owns the fact you need.

| # | Page | Read it for |
|---|---|---|
| 01 | [Architecture](01_architecture.md) | Layers, ROS nodes and topics, frame tree, what runs where |
| 02 | [Hardware](02_hardware.md) | Parts, wiring (MPU-9250 on the Jetson header), Dynamixel IDs, PDB and Pico, network |
| 03 | [Setup](03_setup.md) | Jetson OS and ROS 2, building the workspace, device permissions, laptop |
| 04 | [Kinematics and flip](04_kinematics_and_flip.md) | Swerve equations, flip state, sign table, a worked example |
| 05 | [Estimation](05_estimation.md) | Local ESKF and global SLAM, every sensor's role, behaviour through a flip |
| 06 | [Autonomy](06_autonomy.md) | SLAM, Nav2 for swerve, missions and exploration, Station MAP panel, limits, contracts |
| 07 | [Data and logging](07_data_and_logging.md) | What a run records, file layout, clock, video |
| 08 | [Plan and decisions](08_plan.md) | Baseline scope, build order, decisions taken and still open |
| 09 | [Simulation](09_simulation.md) | Software-in-the-loop: our code against a simulated chassis and sensors, scored scenarios |
| 10 | [Research review](10_research_review.md) | Published work and fielded robots against this stack: 12 ranked improvements with sources and code locations (2026-12-10) |
| 11 | [Project handoff](11_handoff.md) | Source branches, field and test status, presentation and data inventory |

## Where each fact lives

| Fact | Owner |
|---|---|
| Swerve and flip equations | `rover_core/swerve.py`, `rover_core/flip.py`; explained in [04](04_kinematics_and_flip.md) |
| ESKF equations | `rover_estimation/eskf.py`; explained in [05](05_estimation.md) |
| Estimator update order, noise and gates | `rover_estimation/estimator.py` (`EstimatorConfig`) |
| IMU mounting and estimator node settings | `rover_estimation/config/estimation.yaml` |
| MPU-9250 register settings | `rover_imu/mpu9250.py` |
| Message contracts | `rover_interfaces/msg/*.msg` |
| SLAM and Nav2 settings (speeds, footprint, controller) | `rover_autonomy/config/slam.yaml`, `nav2.yaml`; explained in [06](06_autonomy.md) |
| Mission rules (battery, stall, frontier choice) | `rover_autonomy/mission_node.py`, `frontier.py` |
| Simulation noise and truth | `rover_sim/config/sim.yaml`; worlds in `rover_sim/worlds/`; explained in [09](09_simulation.md) |
| Pin-level wiring | [02 Hardware](02_hardware.md) |
| PDB schematic, BOM, Pico pinout | [PCB repository](https://github.com/devkyber/PCB/blob/main/projects/rover-pdb/README.md) |
| V22 Scout | [Test guide and firmware](../scout/README.md), [connection and controls](03_setup.md#v22-scout), [ROS transport](01_architecture.md#v22-scout-transport), [recording](07_data_and_logging.md#scout-data), [client source](../ros2_ws/src/rover_scout/SOURCE.md) |
| Decisions and open questions | [08 Plan](08_plan.md) |

## Relationship to devkyber/rover-contest

The old repository is the field-certified vehicle from October–November
2026: skid steer, BMI088, Clegg hammer, camera pan, B0201 camera. Its runtime
(`rover/rover_main.py`) stays usable as a manual-drive reference. Pieces that
still apply are copied here with their source noted; everything about the
hammer, pan, Clegg, mission map and Scout plots is left behind on purpose.
Results recorded with the old vehicle describe the old vehicle only.
