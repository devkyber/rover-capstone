# Autonomy

Layers 2–4 run as standard ROS 2 components plus one node of our own,
`rover_autonomy/mission_node.py`. They sit on top of Layer 0 (drive) and
Layer 1 (estimation) and never talk to hardware: their only output is a
velocity on `/cmd_vel/nav`. The same launch file runs on the vehicle
(`drive.launch.py`, `use_autonomy` true by default) and in the simulator
([09 Simulation](09_simulation.md)).

## What runs

| Layer | Component | Role | Settings |
|---|---|---|---|
| 1 | `slam_toolbox` (online async) | Builds the occupancy map from `/scan_upright` and publishes `map → odom` | `rover_autonomy/config/slam.yaml` |
| 2 | Nav2 `planner_server`, Smac 2D | Cost-aware A* on the global costmap; plans into unknown space for exploration | `rover_autonomy/config/nav2.yaml` |
| 2 | Nav2 `controller_server` | The limited-steering profile uses Regulated Pure Pursuit to turn toward the path and advance. The Omni MPPI profile scores steering effort through `SwerveSteerCritic`. | `axis_controller.yaml`, `nav2.yaml` |
| 2 | Nav2 `behavior_server`, `bt_navigator` | Recoveries (clear costmaps, wait, back up) in Nav2's replanning tree with this rover's recovery timing ([Recoveries](#recoveries)) | `rover_autonomy/behavior_trees/navigate_rover.xml` |
| 2 | `velocity_smoother` | Limits acceleration so the steering servos can keep up | same |
| 2 | `collision_monitor` | Applies the configured proximity slowdown. The approach polygon has an empty topic in this restoration. Do not rely on predictive braking until a real footprint is verified on Humble. | [Limit and release decision](08_plan.md#evidence-and-limits) |
| 2 | `escape` | Unsticks the rover when Nav2 cannot: wedged, or its own cell lethal ([Recoveries](#recoveries)) | `escape_node.py`, `escape.py` |
| 1 | `scan_upright` | Publishes the navigation scan in `laser_upright` on `/scan_upright` and holds scans while the rover turns over | `rover_autonomy/scan_upright.py` |
| 3 | `depth_obstacles` | D455 depth image → obstacles below the scan plane and drop edges, as point clouds in `base_link` | `rover_autonomy/config/depth.yaml` |
| 3 | Costmaps | LiDAR obstacle layer and separate depth layer with vehicle overrides below | `nav2.yaml` |
| 3 | `people` (off) | YOLO people detector on the colour image, range from the LiDAR → `/people/detections`, `/people/points`. Runs only with `use_people:=true` and a model file on the Jetson | `rover_autonomy/people.py` |
| 4 | `mission_node` | Missions, frontier exploration, battery and E-STOP rules, decision log | `rover_autonomy/mission_node.py` parameters |

Velocity chain:

```text
controller / behaviours → /cmd_vel_nav → velocity_smoother → /cmd_vel_smoothed
                                                           ↓
                                            escape node selects normal or recovery
                                                           ↓
/cmd_vel/autonomy_selected → collision_monitor → /cmd_vel/nav → drive_node
/cmd_vel/teleop ──────────────────────────────────────────────→ drive_node
```

The recovery output is also recorded on `/cmd_vel/escape`. The drive subscribes
to the collision monitor output and teleop. At Layer 0 the last teleop input has
priority for one second. Autonomy must refresh its final command within
`nav_timeout_s`, and the operator within `teleop_timeout_s`, both set in
`rover_drive/config/rover.yaml`; the Station repeats a held input at 20 Hz, so a
dropped Wi-Fi link stops the rover. A timeout requests zero
wheel rates and holds the measured steering angles. A motor-bus read or write
failure closes both command readers, attempts zero velocity and torque-off
on each ID, and retries bus setup. After setup the drive accepts fresh commands. An active mission pauses on a
bus fault or expiry of the 5 Hz drive status and requires RESUME.
A successful group write reports packet transmission. A severed bus can prevent
the servos receiving the stop. The Station sends an E-STOP release only on an
operator request. Latch continuity across power loss remains unverified.

Both costmaps use the swept tyre footprint in the vehicle's
[`rover.yaml`](../ros2_ws/src/rover_drive/config/rover.yaml). With 200 mm tyres the
LiDAR beam intersects the tread. The hardware driver publishes the original measurements
on `/scan` and the external returns on `/scan_external`. The latter feeds the estimator
and `scan_upright`. The filter uses the measured steering angles during each revolution.
It marks tyre echoes as unknown and retains returns when the wheel data is stale.
The optical envelope comes from the four measured clusters in the lab. SLAM
builds its static map from returns beyond the tyre sweep. The obstacle layers
and collision monitor also receive closer returns through `/scan_upright`.

## On the vehicle

`drive.launch.py` starts autonomy with the runtime. Motion begins on a mission command.

| Argument | Vehicle | `nav2.yaml` | Why |
|---|---|---|---|
| `axis_motion` | automatic for limited steering | false in standalone autonomy launch | Regulated Pure Pursuit drives arcs; `escape` passes every command through `limit_twist` (`rover_core/swerve.py`) with the wheel limits from `drive.launch.py`, so an arc tighter than about 0.65 m radius is eased wider and a diagonal outside ±15° of the body axis or of sideways moves to the nearest reachable direction. Past 0.45 rad of heading error it turns in place. The drive applies the same limit to operator commands. Before 2026-12-10 the commands were split into separate turn and drive phases, which stopped the rover between them. |
| `use_depth_costmap` | true by default | true | D455 observations feed both costmaps and the monitor. Saved YAML does not establish the live setting for a past trial. |
| `footprint_padding` | vehicle override | 0.02 | See the launch file below. |
| `local_inflation` / `global_inflation` | vehicle overrides | 0.5 / 0.6 m | Vehicle parameters are set at launch. |

[Vehicle launch](../ros2_ws/src/rover_drive/launch/drive.launch.py) owns
the overrides. The historical `SIM_PROFILE=vehicle` in `sim/run_scenarios.sh`
uses earlier settings. See the [paired trial](09_simulation.md#long-run-comparison).

First autonomous runs, 2026-12-09, lab, 100 mm wheels, LiDAR-only Nav2
(`logs/vehicle_runs/20261209-205043_boot`, `sim/analyze_run.py`): 242 s of
exploration, 7.4 m driven, mean speed 0.052 m/s while moving (p95 0.11) at
0.98 of the commanded speed, 36 % of the motion sideways or diagonal, 37 %
backing up, 17.6 m² mapped, one frontier left blocked. Gyro and odometry yaw
rates agreed (correlation 0.996). The lab simulation with the same settings
measured 0.061 m/s, 0.97 tracking, 36 % sideways and 18 % backing up. The
steering hold ([04](04_kinematics_and_flip.md#command-path)) came after
these runs.

## Driving on either face

The chassis is symmetric and keeps driving after a flip. The estimator
reports the face (`/rover/flip_state`) and turns `base_link → chassis_link`
over; the drive node maps commands to the other contact side. The D800 is
fixed to the chassis, so after a flip its scans arrive upside down.
slam_toolbox decides once, when it first sees a laser frame, whether that
laser is inverted, and would then read every scan mirrored. `scan_upright`
republishes each scan in `laser_upright`, a frame on `base_link` that is
always upright: when the laser's z axis points down the range array is
reversed (a beam at angle a on the flipped laser points along −a in the
upright frame). It also holds scans back while the face is TRANSITION or
ON_SIDE and for 1 s after it settles, because mid-flip the scan plane sweeps
the floor and ceiling. `depth_obstacles` drops depth frames over the same
interval.

## Seeing below the scan plane (D455 depth)

The D800 scans one plane about 8 cm up. A cable tray, a kerb, a toppled bin
or a stairwell opening never crosses it. `depth_obstacles` reads the D455
depth image the RealSense driver already publishes (640×480, every 4th pixel)
and the intrinsics from its `CameraInfo`, turns each pixel into a point in
`base_link`, and sorts it by height above the floor `h`:

| `h` | Meaning | Output |
|---|---|---|
| 0.02–0.25 m | Obstacle the rover cannot drive over. Taller things are the LiDAR's | `/depth/obstacles` |
| below −0.06 m | The floor is lower: a drop. Marked where the ray crossed the floor plane, i.e. at the edge. The rover cannot climb back up more than about 2 cm ([09](09_simulation.md#tip-over-and-flip-physics-mujoco-study)), so a 2–6 cm step down is a one-way trip it does not see; 4 cm was tried and marked phantom drops on open floor from stereo noise | `/depth/obstacles` |
| within ±0.02 m, at most 1.2 m away | Seen floor | `/depth/floor` (clears old marks) |
| any obstacle point | The camera ray up to it is free | `/depth/obstacles` rays clear the depth layer up to the point |
| floor expected within 1.2 m but no return, or a return beyond it | Missing floor: a deep opening returns nothing at all. Needs 3 pixels per 5 cm cell, so scattered depth holes are ignored | `/depth/obstacles` |

Every band widens with the stereo noise of the D455, σ ≈ 0.0027·r² m
(95 mm baseline, 0.1 px subpixel): a band is never narrower than 3σ, so at
3 m a point must stand 7 cm above the floor to count as an obstacle. Floor
seen beyond 1.2 m does not clear cells, because at that range a ray that
reaches the floor may have passed just over a low box that is still there.

Worked example: the camera is 0.08 m above the floor. A pixel whose ray
ends 0.50 m *below* the floor 3.0 m away crossed the floor plane at
0.08 / 0.58 of its length, about 0.41 m ahead, so the drop cell goes 0.41 m
ahead, at the edge, not 3 m away on the lower floor.

The depth points go into a **separate costmap layer**. The LiDAR's clearing
rays pass over a low box, so in the LiDAR layer it would be erased as soon as
it left the camera view and the rover could clip it while turning. In the
depth layer a cell is cleared by seen floor and by the camera's own rays up
to each obstacle point: a ray ends at the object it hit, so it erases only
what has moved out of its way, never the object. Floor alone was not enough
on the rover. With the lens about 6 cm up, the shiny lab floor returned
almost no depth (the bottom half of the image is empty in the 2026-12-09
clips, `sim/depth_replay.py`), so marks never cleared; after a minute every
chair base and foot seen once surrounded the rover, and Nav2 reported its
start "in lethal space". The marks themselves were real: the floor fit put
the camera 5.6–7.1 cm above the floor and within 3° of level, and fixing the
mount to the fit changed the obstacle count by under 30 %. The collision
monitor takes the same points as a second source.

The camera hangs off `chassis_link` level and on the chassis mid-plane: on a
symmetric chassis it then sees the floor ahead the same way on both faces (a
downward tilt would look up after a flip). The floor becomes visible
`base_height / tan(29°)` ahead, and drops are found only when the edge is
within about 1.2 m (missing-floor detection is off on the vehicle; see the
limits below).

## Missions

The Station's MAP panel (or any node) sends JSON on `/rover/mission/command`:

| Mission | What the rover does | Ends |
|---|---|---|
| `explore` | Picks the frontier (free cell next to unknown) with the lowest *distance − length* cost, drives there, repeats while the map grows; unreachable frontiers are blacklisted | No frontier left for 3 s → returns home → `DONE` |
| `goto` x, y | One Nav2 goal in the map frame, facing the direction of travel | Goal reached (`DONE`) or 3 failed tries |
| `patrol` points, loop | Waypoints in order, optionally forever | Last waypoint (no loop) or CANCEL |
| `home` | Back to the pose where the mission manager first saw `map → base_link` (the start) | `DONE` |
| `pause` / `resume` / `cancel` | Cancel the Nav2 goal and keep / continue / forget the mission | |

Station, the mission manager and the recovery selector use the same coordinate checks. GOTO needs finite x, y and an optional finite yaw. PATROL keeps valid coordinate pairs in order. A command without a usable destination leaves a paused or canceled mission on hold.

Rules checked twice a second whatever the mission:

- **E-STOP** (`/rover/estop`) cancels the Nav2 goal and pauses the mission.
  It does not resume by itself: the operator presses RESUME after release.
- **Operator takeover:** any stick input reaches `drive_node` as
  `/cmd_vel/teleop` and wins over Nav2 for 1 s after the last non-zero input.
  The Station publishes only non-zero sticks and the first zero after them,
  so an open but idle Station does not block autonomy.
- **Low battery.** During an active mission, a fresh pack-average voltage below the configured per-cell threshold or a reported low charge requests a return. The manager accounts for sensor age and report silence. It records the return after accepting a known home and ready drive. If home is still unknown, a subsequent fresh low reading is checked again.
- **No progress:** a goal that moves the rover less than 0.15 m in 40 s is
  cancelled. In exploration its frontier is set aside for 90 s (a person or
  a door may have blocked it) and retried; after a second failure it is
  given up, and the completion report counts it as unreachable.
- **End states.** GOTO fails after three unsuccessful attempts. HOME may
  use the bounded retry below. A patrol fails if a whole loop reaches no waypoint.

Every choice is published as `rover_interfaces/Decision` on
`/rover/decision` with the inputs that drove it (frontier length and distance,
battery reading, …), so a run bag shows why the rover did what it did.
`/rover/mission_status` (JSON, 2 Hz) feeds the Station.

### Field v12 terrain and passages

The [field launch](../jetson/long_run_field.launch.py) uses the installed
One depth pipeline and refuses a depth configuration with drop marking
disabled. [FieldDepth](../jetson/long_run_depth.py) consumes the same
timestamped points after the ordinary guard publishes. It adds evidence
without removing marks from that pipeline. The installed TerrainConfig
owns the grade, speed and braking parameters. The
[field history](../jetson/long_run_terrain.py) requires consistent signed
grades before committing. A sparse descent requires a measured plane in
every lateral strip. A visible riser and a blind edge both divert the route.
Only the blind edge expires by time. A persistent drop needs matching native
drop evidence. The selector reprojects edges as the chassis moves, including
during slides. The [planning map](../ros2_ws/src/rover_autonomy/rover_autonomy/planning_map.py)
reprojects them after map corrections for both Nav2 and frontier selection.

Missing depth can hide a staircase entirely. Ambiguous ground away from a
recognized ramp can still permit reduced speed under the installed floor
policy. A known ramp with lost support or an expired terrain stream inhibits
autonomous motion. This does not qualify unguarded stairs for field use.
Test the actual surfaces with physical separation from the stair side.

The [route plugin](../ros2_ws/src/rover_route/src/route.hpp) searches known
free cells for a smoother passage around mapped obstructions. During
EXPLORE, a changing frontier can keep its old approach while distance
decreases. Repeated short excursions can trigger a local exit waypoint.
On a supported grade, heading breaks ties in favour of aligned branches.
Sustained transverse rotation with stationary wheels invalidates the
session pose, HOME and mission. Restart mapping while parked after a
suspected carry. This detector can miss a level translation.

### Long-run retries

The [mission manager](../ros2_ws/src/rover_autonomy/rover_autonomy/mission_node.py)
owns both options. The candidate enables `retry_opening`. The experimental
`retry_home_via_trail` defaults off outside the external vehicle overlay.
The overlay enables a map-checked hint after the first ordinary HOME failure.
The [failed hall trial](08_plan.md#jetson-simbus-trials--16-december) remains a limit on the evidence for this option.
Neither publishes velocity or changes a costmap.

* When an EXPLORE goal fails and the normal shortlist is empty,
  [frontier selection](../ros2_ws/src/rover_autonomy/rover_autonomy/frontier.py)
  can propose a different free cell on a suppressed cluster. It respects
  clearance, exclusions and the existing reach distance. Only one extra
  dispatch follows a normal failure. A failed alternate returns to the
  ordinary retry policy. A connected frontier does not imply a valid path.
* When enabled for outbound missions [ReturnTrail](../ros2_ws/src/rover_autonomy/rover_autonomy/return_trail.py)
  samples map poses in memory. Large position jumps and observation gaps
  start a new segment. After ordinary HOME attempts fail, a non-battery
  return can try one earlier, currently free pose closer to HOME. Nav2
  plans to it and resumes the original HOME within its retry budget.
  Only arrival at HOME counts. There is no persistent trail, map correction
  or proof of free space along the historical route.

### Field departure and low voltage

The [field selector](../jetson/long_run_escape.py) checks for fresh pursuit
requests at rest with no motion request and a nearby occupied boundary.
It checks the local grid again during a slide. A straight departure uses
the straight tyre box only while measured and commanded steering fit the
[verified band](../jetson/long_run_blockage.py). Stale feedback restores
the full steering sweep. A persistent blocked origin pauses the mission
after bounded recovery instead of exhausting unrelated frontiers.
The [local depth layer](../ros2_ws/src/rover_route/src/plugins.cpp) tracks
depth marks separately and requires repeated stamped floor observations
over the full cell for extra clearing. Unobserved space stays unresolved.

The vehicle runs the [battery watchdog](../jetson/battery_shutdown.py)
in an [independent service](../jetson/rover-battery-shutdown.service).
The first fresh valid pack-average cell reading at or below the drive
configuration's critical level latches an emergency stop even during teleop.
A critical drive report also triggers it. The watchdog records the event and
stops the drive service after stop acknowledgement or a bounded wait.
Once the bus owner exits, it disables torque and reads back all eight
servos. A nonresponding servo is logged and does not veto system shutdown.
A rebound does not cancel it. It requires the Jetson vehicle domain and
noninteractive poweroff permission. A denied request retries with the stop
held. This software cannot measure the weakest individual cell or disconnect
the battery electrically. Simulated launches omit the watchdog.

### Frontier choice, worked example

`frontier.py` marks free cells (occupancy 0–25) that touch unknown cells,
drops those within 0.3 m of an obstacle, groups the rest 8-connected and
keeps clusters at least 0.45 m long. The goal is the cluster cell nearest
the cluster centroid, so it is always a free cell. With the rover at (0, 0)
and two frontiers, A 2.0 m away and 1.0 m long, B 5.0 m away and 5.3 m long:

```text
cost = distance − 1.0 × min(length, 3 m)
A: 2.0 − 1.0 = 1.0      B: 5.0 − 3.0 = 2.0      → go to A
```

The current target is kept unless another frontier is better by more than
0.5, so the rover does not oscillate between two similar frontiers. The
choice is re-checked every 8 s (`explore_replan_s`), but the goal changes only
when the target frontier has gone (mapped) or the new one is less than half as
far. Every new goal resets Nav2's progress checker, which runs only once per
`FollowPath` goal (Humble `controller_server.cpp`). Switching every 8 s hid a
wedged rover from it.

## Saved maps: localise instead of mapping again

After a mapping run, the mission command `{"action": "save_map", "name":
"lab"}` writes slam_toolbox's pose graph and the home pose to
`~/rover-capstone/maps/lab.posegraph`, `.data` and `.home.json`. Starting
the stack with `map:=~/rover-capstone/maps/lab` (on `drive.launch.py` with
autonomy, or `sim.launch.py`) runs slam_toolbox in localisation mode on that
graph, starting at the saved home pose, and the mission manager uses the
same pose as home. The rover must therefore be put down at its home spot.
Missions are the same; exploration is pointless on a finished map.

## Station MAP · AUTONOMY panel

The panel appears when the rover sends map or mission data
(`rover_drive/station_autonomy.py`, same WebSocket as driving):

- SLAM map (light free, dark occupied, transparent unknown), the Nav2 path,
  frontiers (green dots), blacklisted frontiers (crosses), waypoints, home,
  and the estimated rover footprint.
- Buttons: EXPLORE, HOME, GO TO (then click the map), PATROL (click
  waypoints, then START PATROL), PAUSE/RESUME, CANCEL. Wheel zooms, drag
  pans, FIT resets. Goal and patrol clicks must fall within the SLAM grid.
- Simulation only: TRUTH overlays the true walls, people and true pose;
  SIM CONTACTS, POSE ERROR (SLAM vs truth) and MIN CLEARANCE are shown.

The map is sent at most once a second, one byte per cell (base64); maps
over 360 000 cells are sent coarser.

The camera panel's **3D DEPTH** view streams sampled D455 points in
`base_link` over a separate WebSocket. Drag rotates the view and scroll
zooms. Orange marks show low-obstacle candidates and red marks show drop
candidates from the depth filter. The view stops displaying stale clouds.

## Component choices against the state of the art

Each choice is the strongest option that fits this sensor set (one 2-D
LiDAR, a D455, an MPU-9250) and the Orin Nano's CPU, with ROS 2 Humble.

| Function | Chosen | Strongest alternatives | Why this one here |
|---|---|---|---|
| Mapping / localisation | slam_toolbox: pose-graph SLAM, Karto scan matching, Ceres optimisation, loop closure | LiDAR-inertial odometry (FAST-LIO2, LIO-SAM), Cartographer | LIO methods need a 3-D LiDAR; the D800 is 2-D. Cartographer is no longer maintained for ROS 2. slam_toolbox is the Nav2 default and supports lifelong mapping and localisation-only mode |
| Path following | Nav2 MPPI, Omni model | Regulated Pure Pursuit, DWB, TEB | MPPI is Nav2's current sampling-based MPC: it optimises vx, vy and yaw together against costmap, path and goal critics, which suits a swerve base. RPP and TEB assume a forward-driving base |
| Global planning | Smac 2D (cost-aware A*) | NavFn, Smac Hybrid-A*, Smac Lattice | Hybrid-A* and Lattice exist for car-like or turning-radius-limited bases; a swerve base can move in any direction, so a 2-D grid search with cost penalties is the right model |
| Safety layer | Nav2 collision monitor on the raw scan | Safety-rated LiDAR fields (industrial AMRs) | Same idea as an industrial protective field, in software; it is not a certified safety function |
| Exploration | Frontier-based, distance − size cost, blacklisting | Information-gain / next-best-view planners | Frontier exploration is the standard for 2-D occupancy maps; information-gain planners pay off with 3-D sensors and volumetric maps |
| Estimation | Own ESKF: IMU prediction, swerve wheel velocity, standstill updates ([05](05_estimation.md)) | `robot_localization` EKF/UKF | The swerve contact model with the 107 mm offset and the flip handling are not in the generic filters |

Where more performance is available on this hardware, in order of payoff:

1. **A 3-D depth map** (spatio-temporal voxel layer, or NVIDIA nvblox on the
   GPU) instead of the per-frame depth classification above: remembers
   overhangs and slopes, not only low obstacles and drops.
2. **Camera perception on the GPU** (a YOLO-class detector exported to
   TensorRT): people and objects as `Observation`s, semantic costs.
3. **Visual-inertial odometry** (Isaac ROS Visual SLAM): a second motion
   source for the ESKF where wheels slip.
4. **Lifelong mapping** (slam_toolbox's map update while localising) for
   spaces that change between missions.

State on 2026-12-10: items 1 and 2 are prepared but not run on the rover.
`launch/nvblox.launch.py` starts Isaac ROS nvblox with the D455 topics when
that package is installed (it is not on the Jetson yet), and `people.py`
(above) needs an exported YOLO ONNX model. In place of item 3 the ESKF now
fuses a LiDAR scan-matching velocity ([05](05_estimation.md#lidar-velocity)).
Item 4 is not implemented. The CPU budget on the Orin Nano comes from
`sim/jetson_load_test.sh`, which runs this whole stack in the simulator on
the Jetson and records per-node load ([09](09_simulation.md)).

### Moving where the camera looks

The swerve base can drive sideways or backwards as easily as forwards, but
only the forward direction has depth. MPPI is therefore tuned to travel
forwards: a `PathAngleCritic` (weight 4, `forward_preference: true`) turns
the nose along the path and a `PreferForwardCritic` (weight 5) penalises
reversing. The hard limits are looser (reverse 0.10 m/s, sideways 0.12 m/s,
forward 0.15 m/s) so the rover can still line up at a goal, back out of a
corner or step aside for a person. With reverse 0.05 and sideways 0.08 it
could not, and stalled in a doorway and behind a cabinet in simulation.
Without the forward critics the hazard scenario hit the cable tray while
sliding sideways past it ([09](09_simulation.md)).

### Steering-aware MPPI

MPPI's Omni model treats the rover as a point that changes `(vx, vy, wz)`
instantly. For a swerve base every change in a wheel's direction is a
steering-servo move, and samples that cost nearly the same can point the
wheels very differently. On 2026-12-09 the rover's wheels turned 1,821° per
metre driven, 55 reversals per wheel per minute. Two changes act on it:

- In the drive (`rover_core/swerve.py`), a wheel keeps its angle below
  0.02 m/s or for a heading change under 6° and drives the projection, and
  holds at a ±90° limit for up to 12° past it instead of flipping
  ([04](04_kinematics_and_flip.md)).
- MPPI samples with less noise: `vx_std` 0.05 (was 0.08), `vy_std` 0.04,
  `wz_std` 0.2 (was 0.35). The old values were half the speed limit or more,
  and the Nav2 MPPI guide recommends lowering the noise when the output
  chatters.
- `SwerveSteerCritic` scores every sample by how far each wheel would turn.
  Wheel *i* at `(x_i, y_i)` moves at `(vx − wz·y_i, vy + wz·x_i)`. Its angle is
  the one the drive would choose: of the heading and heading + 180°, the one
  inside ±90° closest to the previous angle, with the same 12° seam. A sample
  that crosses the seam therefore pays the real swing of about 180°, not the
  2° a folded angle shows. Angles are compared step to step and with the
  wheel angles inferred from the current body twist. For each step the
  speed weight is `min(s, max(s_prev, 0.2))`, with
  `s = min(1, wheel_speed / reference_speed)` and a default reference speed
  of 0.05 m/s. The critic divides by the step count and applies
  `cost_weight` 2.0.

Nav2 can change the seam at runtime through `SwerveSteerCritic.seam_deg`.
The critic retains the degree value for the lifetime of the controller and
converts it once per scoring call. If a geometry update temporarily sets
different numbers of wheel x and y coordinates, or `reference_speed` is zero or
negative, this critic adds no cost until the parameters are consistent.
The other MPPI critics continue to score trajectories.

The critic is C++ because it runs on every sample (1,200 × 50 steps × 4
wheels per cycle). It must be built with the same xtensor/xsimd settings as
`nav2_mppi_controller`, which `rover_mppi_critics/CMakeLists.txt` copies.

### Recoveries

`bt_navigator` runs `behavior_trees/navigate_rover.xml`: Nav2's
replanning-and-recovery tree with three changes for this rover. The recovery
round is clear costmaps away from the rover, wait 5 s, back up 0.30 m.

- Clear only outside a 3 m square around the rover
  (`ClearCostmapExceptRegion`), never the whole costmap. A 5 cm tray is below
  the LiDAR plane and, once the rover is within 0.4 m, inside the D455's
  minimum range: the depth layer's memory is then the only record of it.
  Clearing everything made the rover push into the tray end for four minutes
  in simulation.

- Back up at 0.10 m/s with 20 s allowed. The collision monitor slows
  everything (to 40 % at the time, 60 % now) when something is close, which is exactly
  where recoveries run, so the stock 0.05 m/s backup moved 2 cm/s and always
  hit its 10 s limit.
- No spin. The LiDAR already sees all around, so turning on the spot shows
  nothing new, and right after the costmaps were cleared a spin swung a
  corner into a door jamb in simulation.

Two situations are not covered by Nav2's tree, and the `escape` node handles
them:

- **Wedged.** Nav2 asks for motion for 4 s and the rover does not move. That
  means the odometry is still, or the wheels turn but the scan does not
  change (median range change under 1 cm while the odometry claims more than
  4 cm). The second case is what happened in the lab simulation, where the
  rover pushed into a wall tip for 85 s. Nav2's progress checker never fired,
  because exploration sends a new goal every few seconds and each goal resets
  it.
- **Start in lethal space.** A mission is active and the rover's own cell in
  the global costmap has stayed lethal for 1 s. The planner then refuses
  every plan. This happened on the rover on 2026-12-09, and in the lab
  go-and-return simulation of 2026-12-10, which failed all 6 attempts.

For a lethal start, escape first heads for the nearest costmap cell that is
not lethal, within 0.8 m, if the scan shows that slide is free. Being lethal
is a costmap fact: the centre cell lies within the inscribed radius of a static
wall, a depth mark or a scan point. On 2026-12-10 a scan-only slide of 0.2 m
left the rover still lethal and unable to drive home in simulation. Otherwise,
and when wedged, escape picks a direction from the last LiDAR scan alone. It
tries headings every 15° using the published, padded local-costmap footprint.
Humble collision monitoring reads this same polygon. If that stream expires,
the selector holds autonomy at zero. For each return the continuous sweep preserves the smaller of its
current gap and the configured margin. Adjacent returns along a wall can share
that wall's closest gap when a separating plane guarantees it throughout the
slide. Other objects retain their own margin. A return inside the footprint must move
toward its nearest face as the rover slides away. The best heading trades free
distance against travel away from the nearest return.

During a recovery the selector checks the whole remaining slide every 100 ms.
A new obstacle, an inactive or silent mission, an expired scan or odometry,
teleop, or E-STOP ends the slide. A recovery needs a finite return in each of
twelve surrounding 30° sectors. These returns sample a single plane. Each
recovery velocity also passes the configured Nav2 collision monitor. A stop
can leave the rover wedged. The recovery speed, distance, timeout and cooldown
are parameters in `escape_node.py`.

A moving person and a relocated box both create valid obstacle returns. This
check uses their latest observed position. It does not estimate pedestrian
velocity or predict where an occluded person will emerge. The static map,
current costmap observations and recorded scans have different lifetimes.
Recovery starts, stops and holds are recorded on `/rover/escape_event`.
See [event clips](07_data_and_logging.md#event-clips).

## Limits of the current autonomy

- Geometry only. The LiDAR plane plus a forward depth view: low obstacles and
  drops are seen only inside the D455 field of view (87°, 0.4–4 m), so a
  sideways or backward move relies on what the depth layer remembers. Slopes
  and overhangs are not modelled; the floor is assumed flat.
- Pixels with no return that look at least 2° above the horizon clear the
  costmap up to `floor_clear_range` (1.2 m), following Nav2's convention that
  an out-of-range reading is free space, not a discarded one. On the shiny lab
  floor no floor pixel ever returned depth, so before this nothing cleared
  stale marks. The clearing is 2-D, so a low box within 1.2 m that is already
  marked can be erased along such a ray. That is the same risk floor clearing
  takes within that range.
- Missing-floor detection treats a large patch with no depth as a drop. On
  the vehicle it is off (`expect_floor_range` 0): the lens sits about 5 cm
  above the floor, so the floor 0.4–1.2 m ahead is seen at 2–7° and the
  shiny lab floor returned almost no depth there, which marked about 140
  false drops while standing still. Drops are then found only from depth
  points below the floor, which a camera this low sees only close to an
  edge; a stair or ledge is not reliably detected.
- 2-D indoor-style navigation: SLAM assumes a flat floor and a planar scan.
- People are obstacles to the costmap. The `people` detector exists but is off
  until a model is installed, and `/people/points` is not yet a costmap
  source.
- The collision monitor uses projected-footprint "approach" checking, not a
  stop zone: a stop zone blocked every escape move in simulation. It is a
  software check on one LiDAR plane, not a certified safety function.
- On the vehicle, the LiDAR mount, wheel radius and signs are still
  placeholders ([08](08_plan.md#open-decisions)); simulation results do not
  validate them.

## Contracts for later layers (`rover_interfaces`)

| Message | Producer | Consumer | Purpose |
|---|---|---|---|
| `Observation` | Any sensor or Scout bridge, operator | World model | Something seen somewhere, with a raw-data reference |
| `TerrainAssessment` | Assessor nodes | Decision layer, costmaps | Traversability, confidence, flip risk for a region, with its inputs |
| `Decision` | `mission_node` (now), future behaviour trees | Logging, Station | What was decided, why, and from which inputs |
| `FlipState` | `rover_estimation` | Drive, mission | Face down and mapping in use |
| `WheelStates` | `drive_node` | Estimation, simulator, diagnostics | Encoder, current, errors for all eight servos |

An assessor is a node that subscribes to what it needs (map, depth, Scout
images via `Observation`), publishes `TerrainAssessment` with a named,
versioned `assessor`, and never commands motion. A terrain assessor would
feed a costmap layer; a go/no-go assessor would be read by `mission_node`
before it sends a goal.
