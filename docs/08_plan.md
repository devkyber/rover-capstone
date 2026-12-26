# Plan and decisions

Baseline as of 2026-12-10. See the [V22 Scout update](#v22-scout-update)
for the 2026-12-17 change to manual Scout control.

## Baseline scope

In the baseline:

- Swerve drive with 4 drive + 4 steering DYNAMIXEL servos, teleop from the
  Station.
- Flip detection and inverted driving; wheels always run.
- ESKF fusing MPU-9250 (with magnetometer), D455 IMU, wheel and steering
  encoders, motor current, visual odometry and LiDAR.
- SLAM Toolbox map, Nav2 navigation with obstacle avoidance.
- D455 live video to the Station.
- Scout communication, manual control and raw data recording.
- Battery reading from the Pico.
- `rover_interfaces` contracts, geometry-only world model, simple behaviour
  tree, decision logging.
- One rosbag2 recording per run with a manifest.

Not in the baseline: Clegg hammer, cylinder, camera pan, B0201 camera, Pico
deadman, mission map, Scout plots. The project's main differentiator for
autonomy is on hold and will be chosen later.

## Build order

Each step ends in something that can be run and checked on its own.

| Step | Package / work | Result |
|---|---|---|
| 1 | `rover_core` swerve + flip (done, hardware-free) | Equations and classifier with tests |
| 2 | `rover_drive` drive node (run on the vehicle) | Sync read/write of eight servos, `/rover/wheel_states` |
| 3 | Swerve control, teleop priority, Station link (run on the vehicle) | Manual driving upright and inverted |
| 4 | `rover_imu` (written, not yet run on the sensor) | `/imu/mpu/data_raw`, `/imu/mpu/mag` |
| 5 | `rover_estimation` node: swerve wheel update, flip state, TF (written, simulation-tested only) | `/odometry/local`, `/rover/flip_state` |
| 6 | D455, LiDAR drivers, `pico_battery`, `scout_bridge`, recorder | All sensors recorded in one bag |
| 7 | SLAM Toolbox (configured, simulation-tested); VO not started | Map, relocalization after a flip |
| 8 | Nav2 + `mission_node`: explore and go-to run on the vehicle with LiDAR only (see below); geometry assessor not started | Autonomous go-to-goal, exploration and patrol with avoidance; not yet through a flip |
| 8a | `rover_sim` software-in-the-loop (written) | The vehicle code against simulated servos, IMU, LiDAR and battery, with scored scenarios |

## Decisions taken

| Decision | Choice |
|---|---|
| Repository | New repository; devkyber/rover-contest kept as reference and fallback |
| Middleware | ROS 2 Humble (JetPack 6.2.1 is Ubuntu 22.04) |
| Body IMU | MPU-9250 on the Jetson SPI0 header, CS0 |
| Flip state | Selects frames and signs only; never stops wheels |
| Pico | Battery measurement only; no deadman |
| Camera | D455 only; B0201 removed |
| Scout | [V22 bridge and manual control](#v22-scout-update) |
| Autonomy | Layered, fixed message contracts, pluggable assessors |
| Recording | rosbag2 MCAP + zstd per run, including [Scout data](07_data_and_logging.md#scout-data), and manifest |
| Compute | New Jetson Orin Nano Super board, old vehicle's NVMe SSD moved over ([03](03_setup.md#moving-the-old-ssd-to-the-new-jetson)) |
| DYNAMIXEL IDs | Drive FL 3, FR 4, RL 2, RR 1; steering FL 7, FR 8, RL 6, RR 5 (`rover_drive/config/rover.yaml`) |
| Command loss | drive_node stops the wheels when operator commands stop for `teleop_timeout_s`, as it already did for autonomy ([06](06_autonomy.md)) |

## Open decisions

| Question | Why it matters |
|---|---|
| Flip axis: roll (about x) or pitch (about y)? | Sign table and `base_link` rotation; code supports both |
| Extend our ESKF or use `robot_localization`? | Recommended: extend the ESKF (see [05](05_estimation.md#why-our-own-eskf-and-not-robot_localization)) |
| Steering servo model, gearing, backlash, range | Steering limits, encoder-to-wheel conversion, rail voltage |
| Is the IMU a genuine MPU-9250? (`WHO_AM_I` 0x71) | 0x70 means no magnetometer |
| Breakout supply: 3.3 V direct or 5 V regulator | Which header pin feeds it |
| Visual odometry: Isaac ROS Visual SLAM or RTAB-Map | CPU/GPU load and Humble support on the Orin Nano |
| Autonomy differentiator | On hold |

## V22 Scout update

The operator confirmed that the board firmware is installed and asked for
reliable Station control. The [client](../ros2_ws/src/rover_scout/SOURCE.md)
supersedes the old Rover v12 integration here. Keep one Jetson process
for S1 and one active hold. Restore observation
after a transport failure. Only a new press may start another operation.
The bridge starts by default with the vehicle launch when installed.

The [transport](01_architecture.md#v22-scout-transport), [controls](03_setup.md#v22-scout)
and [raw recording](07_data_and_logging.md#scout-data) are implemented locally.
Humble tests used fake peers. The browser test connected through the real
Station WebSocket and ROS nodes to a signed, loopback TCP peer. It covered
hold and release, a dropped link during a hold, recovery, explicit disconnect,
monitor mode and recording.

In the 2026-12-17 local test, all nine forced interruptions recovered
automatically. The bridge reported 0.525–0.550 s from RETRY to a fresh
status on loopback. The bag contained 462 verified frames and 1,848 fake
IMU samples with no in-session sequence gaps or queue drops. This excludes
time offline and does not measure Wi-Fi range or field recovery time.

On 2026-12-17 the [bridge and gateway](03_setup.md#scout-in-the-existing-station)
were enabled on the Jetson alongside the active long-run stack. The existing
Station dashboard received signed `v22-exec/2` data from one Scout through
the gateway on the Rover LAN. The drive service was restarted once while
parked with E-STOP active to rebind ROS after the network switch. This
split the drive recording. Only the Scout services were updated.

In one 75 s idle trial, Jetson ping loss was 0/300 to the router and
41/300 to S1. The Station relay reported ONLINE for 82.97% of updates,
with four losses and automatic recovery. A separate 110 s observation
without extra ping traffic reported 71.90% ONLINE with six losses.
The ESP32 boot ID stayed the same across observed reconnects. The cause
of the radio interruptions is unresolved. Estimator and control checks
with a simulated peer do not qualify the physical vehicle for motion.

Open on the vehicle: verify wireless stability, calibration, trajectory
accuracy, latency under camera and navigation load, and board stop
behaviour. Check status first. Motion tests require a specific operator
request. Predictions stay out of the map until the origin and frame
conversion are validated.

## Vehicle runs with Ø200 wheels (2026-12-10)

LiDAR only; the D455 was unplugged during these runs. Mission telemetry and
`jetson/calibrate_mounts.py` output, not a repeated trial:

| Run | Result |
|---|---|
| EXPLORE from home | 20.2 m² mapped in 1 min 42 s, 0 failures, then home reached 3 cm from the start |
| GOTO (1.2, 2.2) | Reached |
| HOME from (1.2, 2.2) | First request failed 3 times (controller "collision ahead" beside an obstacle, Nav2 action-server timeouts while the calibration tool loaded the CPU); a second request reached home 9 cm from the start |
| Mount calibration while driving | LiDAR not mirrored, angle offset −1.4° (18 straight segments, within noise); IMU yaw sign agrees with the scan; scan / wheel distance 1.039 (spread 0.96–1.17), not yet applied to `wheel_radius` |

Corridor run after the room was cleared (D455 plugged in, depth costmap off):

| Run | Result |
|---|---|
| EXPLORE, depth layer on (runtime toggle) | 6 cm of motion in 2 min, 4 frontiers unreachable: depth marks did not clear |
| GOTO through a ~0.7 m door to the corridor, then (4.2, 10.0) | Reached, about 11 m from the start; map grew from 22 to 49 m² |
| HOME from the corridor | Back through the door to the start (operator confirmed) |

The door passed only after three runtime changes, not yet written to
`nav2.yaml`: costmap footprint 0.245 × 0.26 m half-size (wheels straight)
instead of the swept 0.302 × 0.283, `footprint_padding` 0, and Regulated Pure
Pursuit `max_allowed_time_to_collision_up_to_carrot` 0.5 s instead of 1.2 s.
With the swept footprint the door gap had no cell below the inscribed cost.
Whether to keep these is open: the swept footprint protects turns in place.
Kept as defaults since (all spaces, not the door alone): footprint 0.26 × 0.27 m
half-size, padding 0, inflation 0.4/0.45 m, collision look-ahead 0.5 s, and
`inf_is_valid` on the scan sources so beams with no return clear people who
walked away. Not yet driven on the vehicle as defaults.

Same run, from the recording (`logs/runs/20261210-140950_boot`):

- Two shoes in the corridor at about (4.1, 8.7) and (4.1, 9.3) were driven over:
  pitch rate up to 125 °/s and an 85 m/s² vertical spike against a 2 °/s, 0.3 m/s²
  driving baseline. Neither sensor saw them: the LiDAR plane is about 0.18 m up,
  and the D455 obstacle cloud showed 30–45 points in the path all the time with no
  rise before either shoe (and the depth layer was off).
- Escape reported "odometry unavailable" 1591 times though `/odometry/local`
  had only 12 gaps over 0.3 s: messages arrive older than its sensor timeout
  under CPU load, so recovery is off when it is most needed.
- LiDAR rate fell to 2 Hz at times with 191 CRC errors; IMU FIFO overflowed 18
  times. Estimator: aligned throughout, position sigma grew to 0.64 m, odometry
  path 33.1 m against 30.6 m from SLAM (includes slip in the door).
- Startup steering alignment now retries a timeout twice before staying released.

Changes after this analysis (2026-12-10, deployed; first exploration in progress):

- Arcs and limited crab instead of separate turn and drive phases (docs/06,
  `axis_motion` row). Commands in 40 s of exploration: 62 % arcs, 19 % turns in
  place, 14 % straight, 5 % stopped. The Ø200 limits allow arcs of 0.65 m
  radius or wider, crab within ±15° of forward and 84–96° sideways, and turns
  about a point inside the body. A 45° diagonal is impossible: the tyres
  would hit the body.
- D455 back in the costmaps: drop marks off (`mark_drops`, mirror images on
  the shiny floor), an obstacle must appear in 2 of 3 frames, and every frame
  clears its view up to the nearest low return (`depth_filter.view_clear`).
  Parked in the cleared lab: 16 % free with depth on, against 2 % before these
  changes and 13 % with the LiDAR alone. Whether a shoe is marked in time is not
  yet tested.
- Escape now takes odometry as fresh by arrival time (stamp may be up to 1 s old).
- The collision monitor's approach polygon is the swept box plus 2 cm, after
  a corner hit a chair leg early in the first run with the smaller footprint.
- Exploration drops a frontier goal that brings the rover no closer by 0.3 m in
  25 s, and counts a frontier as reached within 0.5 m. In the first run the
  rover spent 3 min on an unreachable 0.5 m frontier, wandering and turning in
  place. That run reached 22.9 m from the start (60.4 m driven in 8 min) and
  lost Wi-Fi there; it returned on the operator's HOME once the link came back.
  Recording: `logs/runs/20261210-151147_boot` (copied to `logs/vehicle_runs/`).

Open from these runs: Jetson load average 9–13 on 6 cores with the stack
alone, so Nav2 misses its 10 Hz control rate; the D455 sees almost no floor
from its low, inverted mount (1 % valid depth in the floor band), so its
height and tilt cannot be fitted at rest; steering zero has not been
rechecked after the wheel change.

## Research review and fixes (2026-12-10)

[10_research_review.md](10_research_review.md) compares the whole stack with
published work and fielded robots. It ranks 12 improvements, each with
sources and the code it touches. Ranks 1–5 were implemented on 2026-12-10:

| Rank | Change | Where |
|---|---|---|
| 1 | 12° steering-seam hysteresis at ±90°. The steering critic models the drive's real flip choice, so a seam crossing costs ~180° | `rover_core/swerve.py`, `rover_mppi_critics` |
| 2 | Collision-monitor slow zone 0.55 m / 40 % → 0.40 m / 60 %. Exploration keeps its goal unless the target is gone or the new one is less than half as far | `nav2.yaml`, `mission_node.py` |
| 3 | MPPI noise `vx_std` 0.08 → 0.05, `wz_std` 0.35 → 0.2 | `nav2.yaml` |
| 4 | Lethal start: escape slides to the nearest non-lethal costmap cell (scan-checked), trigger after 1 s | `escape_node.py`, `escape.py` |
| 5 | Depth pixels with no return above the horizon clear to 1.2 m | `depth_filter.py` |

These pass their unit tests; none of this has run on the rover yet. In
simulation (snapshot baccd1dd269f, two scenarios at a time; 7 to 44 Nav2
action-server timeouts per run show the Mac's CPU was saturated):

| Scenario | Before (2026-12-10, earlier) | After |
|---|---|---|
| Lab go-and-return, vehicle profile | 0 / 6 goals, home not reached (lethal start) | Home reached, 6 cm and 2.5° off. Goal missed by 23 cm, no contact |
| Lab explore, vehicle profile | 98 % coverage, home not reached | 97 % coverage, home not reached, no contact |
| Hazards | — | Home reached, no contact with the tray or drop, goal not reached |
| Lab explore, default profile (depth on) | — | 43 % coverage, 2 contact ticks, 44 timeouts: CPU-starved, to rerun alone |

The lethal-start escape found free cells only 3–7 cm away and slid that far,
which was not enough. It now slides at least 15 cm, and 10 cm past the edge
of the lethal band. That change is unit-tested but has not been simulated.

## Autonomy review and roadmap (2026-12-09)

A review of the whole autonomy stack against current practice in mobile
robotics, made after the simulation campaign in [09](09_simulation.md). Every
finding cites the evidence it rests on. Simulation numbers come from our own
code against modelled sensors and do not validate the vehicle.

### Where the stack stands

| Layer | What runs | Evidence | Verdict |
|---|---|---|---|
| Estimation | Own ESKF: MPU-9250 + swerve wheel twist, flip-aware, tipping hold | `odom` drift 6–35 cm mean per run; 4 cm after a flip while driving (was 11) | Sound core. Drift is corrected only by SLAM; nothing measures motion when the wheels slip and SLAM is degraded |
| Localization | slam_toolbox 2-D, serialized maps with a home pose | 1–4 cm mean in the lab and hazard worlds; **38 cm mean, 1.8 m peak** in the warehouse aisles | Good in rooms, fragile where the scan looks the same along a corridor |
| Perception | 2-D LiDAR plane + D455 depth heuristics (noise-scaled bands, missing-floor) in its own costmap layer | Hazard world passes; without depth 21 contacts with a 5 cm tray | Right idea, but it assumes a flat floor and sees only forward. People are anonymous obstacles |
| Planning and control | Smac 2D + MPPI Omni, forward-travel critics, collision monitor "approach" | Goal error 2–14 cm; doorway go-and-return 7–8 / 10 (docs/14 asks 9 / 10) | Reaches goals; final accuracy and narrow passages next to moving people are the weak points |
| Behaviour | `mission_node` state machine over Nav2's behaviour tree | Explore, patrol, battery return, E-STOP, flip all pass | Works, but recovery policy is spread over a Python state machine and an XML tree |
| Safety | E-STOP, teleop priority, collision monitor | E-STOP from 0.14 m/s: 0.13 s, 8 mm | Software checks on one LiDAR plane and the forward depth; not a certified function |
| Vehicle limits | MuJoCo study | 0.178 m/s top speed (motor), cannot climb steps over ~2 cm, flips off drops of ~0.3 m | The vehicle, not the software, limits speed and terrain |
| Verification | Kinematic 2-D simulator, scenario batch in parallel, MuJoCo for tip-over, 3-D replay | 18 scenarios, CPU-limited runs pass | Strong for logic; sensor models are datasheet-based until real bags are measured |

### Roadmap

Ordered by what unlocks the most. Each item names the change, why (the
evidence above), and the check that says it worked.

**A. Ground truth from the real rover (before anything else).**
Measure the placeholders that every result above depends on: wheel radius,
mass and centre of mass, body height, LiDAR and D455 mounts, steering signs.
Record still and driving bags with the D455 depth stream, run
`rover_sim calibrate` on them and replace the datasheet noise in `sim.yaml`.
Then run the same go-and-return on the vehicle and in simulation and compare.
*Check:* simulated and real goal errors within 2× of each other; flip study
re-run with measured mass and body.

**B. Accuracy and robustness (software only).**

1. *Precise final approach.* Within 0.3 m of a goal, hand over from MPPI to a
   holonomic pose controller (the swerve base can correct x, y and yaw
   independently), with the goal checker at 3 cm / 3°. MPPI's sampling noise
   is what leaves 2–14 cm today. *Check:* go-and-return ≥ 9 / 10 at ≤ 5 cm.
2. *LiDAR odometry into the ESKF.* A scan-to-scan matcher (KISS-ICP or
   rf2o) as a velocity update, so drift no longer waits for SLAM and slip is
   caught when the wheels and the scan disagree. It also gives SLAM a good
   prior in corridors. *Check:* `odom_error_m` mean halves; warehouse
   SLAM peak under 0.3 m.
3. *Corridor-safe SLAM.* Stricter loop-closure acceptance
   (`loop_match_minimum_response_fine` 0.45 → 0.6, smaller search distance),
   and a localisation-health monitor (scan-match response, pose-graph
   covariance) that slows exploration and returns to known space when it
   drops. *Check:* warehouse patrol SLAM p95 < 0.2 m over 10 seeds.
4. *Waiting for people.* Predict people with a constant-velocity track
   (cluster LiDAR returns, Kalman filter) and add their swept path to the
   costmap for 2 s; when the only route is blocked by a moving person, wait
   instead of replanning. The two stalled go-and-return seeds were behind a
   person crossing the doorway approach. *Check:* zero "no progress" drops in
   10 seeds with people.
5. *Recover after a flip without moving.* Process one scan immediately after
   landing (slam_toolbox otherwise waits for 0.15 m of travel) and compare it
   with the map before resuming. *Check:* SLAM error after landing < 5 cm
   before the first wheel turn.
6. *Automatic tuning.* The parallel scenario runner is fast enough to tune
   MPPI and costmap weights by search (Bayesian optimisation over a seed
   set) instead of by hand. *Check:* the tuned set beats the hand set on a
   held-out seed set.

**C. Perception beyond a flat floor (uses the Orin's GPU, idle today).**

1. *Ground-plane fit per depth frame* (RANSAC seeded by the IMU's gravity)
   instead of the fixed floor height: ramps stop looking like obstacles or
   drops, and the drop threshold can follow the plane.
2. *3-D traversability map* (nvblox or GPU elevation mapping) feeding the
   existing `TerrainAssessment` contract and a costmap layer: step height,
   slope and roughness per cell, with the limits from the MuJoCo study (2 cm
   step, 0.3 m flip drop) as costs.
3. *People and object detection* on the D455 colour stream (a YOLO-class
   model with TensorRT) published as `Observation`s, so people get the
   prediction in B4 and a wider berth.
4. *Rear and side coverage.* The depth layer only sees forward; a second
   small depth or ToF sensor on the back (both faces work after a flip) closes
   the blind side that sideways and reverse moves rely on.

*Check:* a ramp-and-kerb world in the simulator (needs terrain in
`rover_sim`, see D2) and the real lab floor.

**D. Capabilities.**

1. *Behaviour tree for missions.* Move `mission_node`'s retries and
   recoveries into one BehaviorTree.CPP tree with named, logged decisions, so
   new missions are composed, not coded.
2. *Terrain in the ROS simulator.* Heightfield ramps and steps with the
   chassis attitude from the wheel contacts, and flips triggered by the
   MuJoCo limits instead of by `/sim/flip`.
3. *Docking.* An AprilTag on a charger and the precise approach of B1 for
   autonomous recharging; the battery model already predicts when to go.
4. *Outdoor.* GNSS and a 3-D LiDAR are what docs/14's outdoor goals would
   need; the 2-D SLAM and flat-floor depth are indoor tools.
5. *Hardware.* Top speed is motor-limited (31 rpm). A lower gear ratio or a
   larger wheel buys speed and step height; 2 cm belly clearance is what
   hangs the rover on 10–20 cm steps.

**E. Verification that scales.** Run the scenario batch on every change
(the runner already records the source hash), add randomly generated
worlds for coverage, and replay real bags through the stack to check
perception on recorded data. Measure the stack's CPU and GPU load on the
Jetson itself (`sim/jetson_load_test.sh`) before adding the GPU work in C.
