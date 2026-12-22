# Project handoff

The capstone used a Jetson Orin Nano Super main rover, a V22 jumping Scout
and a laptop Station. The source snapshots below cover the different
runtime layouts used during development and field work.

## Source and setup

| Material | Location and status |
|---|---|
| Capstone integration | [Default branch](https://github.com/devkyber/rover-capstone/tree/main). ROS 2 Humble workspace, Python drive and estimation, Nav2, simulation and V22 Scout integration. See the [architecture](01_architecture.md) and [Jetson setup](03_setup.md). |
| Field long-run workspace | [Field long-run source](https://github.com/devkyber/rover-capstone/tree/codex/field-long-run). Local field source, route plug-in, launch overlay and evaluation tools. The overlay uses the One hardware runtime. Field decisions, deployed trials and test-only profiles are recorded on that branch. |
| Archived field versions | [Field source bundles](https://github.com/devkyber/rover-capstone/releases/download/capstone-handoff/field-source-archives.zip). Ten source TARs from the December 16 staging work and the six-file tyre12b delta, with SHA-256 checksums. |
| One hardware runtime | [One source](https://github.com/devkyber/rover-capstone/tree/codex/field-one). Source for the native drive, LiDAR and D455 components used by the long-run overlay, including the available local edits. |
| Operator Station | [Station launcher](../station/station.py) and [web UI](../station/web/). Use the [setup instructions](03_setup.md#laptop) for ordinary laptop use. |
| Final recording Station | [Windows launcher](../station/OpenFinalStation.cmd), [Station API](../station/final_api.py) and [Jetson capture helper](../jetson/final_capture.py). This field workstation profile expects SSH access and the original staged paths. Parked restart and tyre A/B controls are tied to that field installation. |
| Scout | [Firmware, Jetson client, USB Mac GUI and test instructions](../scout/README.md). Start with the ESP onboard build for Station tests. |
| Simulation and replay | [Simulation guide](09_simulation.md), [launcher and replay tools](../sim/). |
| Electronics and mechanical interface | [Hardware and wiring](02_hardware.md), [PDB schematic and BOM](https://github.com/devkyber/PCB/blob/main/projects/rover-pdb/README.md). |
| Prior contest rover | [devkyber/Rover](https://github.com/devkyber/Rover). Skid-steer predecessor and source reference. |

## Field status

The long-run stack was used in the December field sessions. The Scout
bridge and gateway were later enabled alongside it. The Station received
telemetry from one Scout while parked. See the [field Scout record](08_plan.md#v22-scout-update)
for the difference between loopback and actual LAN observations.
The Jetson was unreachable during closeout, so its live service state and
installed source hashes could not be read back. The published trees
identify the available local source. The recorded flat-lab profile
disabled D455 drop marking and was for enclosed level-floor trials.

## Results and presentation material

| Material | Location |
|---|---|
| December 17 ramp comparison | [Corrected comparison and derived data](evidence/ramp-2026-12-17/README.md). Four observed intervals across three tread designs, with the original misclassification corrected. |
| Technical presentation | [Rover electronics, software and results (PDF)](evidence/rover-technical-presentation.pdf). Extract from the team deck, with the two indoor camera-image slides kept in the team copy. |
| Earlier field and simulation results | [Plan and field notes](08_plan.md), [simulation guide](09_simulation.md), and the field branches above. |
| Recording format and what was collected | [Data and logging](07_data_and_logging.md). |
| Team archive | The editable decks and video exports are in the operator's `logs/presentation/deck/` and Downloads. Raw rosbag/MCAP, RGB/depth and external video are retained with `logs/vehicle_runs/`. The published ramp data contains derived traces without the original media. |

The Station server, drive and main page were adapted from `station/station.py`,
`station/web/drive.js` and `station/web/main.js` in the predecessor's
[3f83e65 snapshot](https://github.com/devkyber/Rover/tree/3f83e65/station).
The [Station relay](../ros2_ws/src/rover_drive/rover_drive/station_link.py)
records the protocol's source commit.

For Scout handoff, send the [Scout test guide](../scout/README.md) and the
repository link. The teammate can run host tests before arranging board
access and a field trial.
