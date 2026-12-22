# Simulation (software-in-the-loop)

## Ø200 terrain and contact trials

The simulator passes the same encoder-quantized steering ranges as the drive
launch. The Ø200 contact profile uses the CAD chassis and steered tyre
envelopes from `rover_sim/config/d200_geometry.yaml`. The fast world models
range returns from ramp planes, low boxes, drop bottoms and riser faces, and
optional separate legs on a moving person. It treats low-box contact and
unsupported wheel centers as hazards. Native PhysX trials measure physical
climbing using the CAD geometry on the articulated model.

Run `python sim/terrain_trials.py --seeds 128 --seed-start 25200 --out terrain.json`
to score labelled depth frames. Add `--height-mm` or `--pitch-down-deg` to
compare a camera mount. Run go-and-return in `terrain_crossing` to test
Nav2 against a shoe-sized obstacle and a walking person. Use
`cad_contacts:=false` when comparing to runs that used a single contact box.

`sim/isaac_terrain.py` takes the existing articulated USD, the CAD mesh USD,
and its geometry JSON. It builds a portable course and measures physical
progress and attitude on rigid steps, ramps, and a shoe proxy.
`--include-depth` applies the production depth pipeline, edge memory and
braking rule to synthetic depth while the production drive controller
drives the PhysX joints. The report includes frame-level terrain decisions
and measured body traces. A pass depends on the specified friction, mass,
motor model and obstacle dimensions. A recorded ROS route can be rendered
using the same CAD art assets for review.

The simulator runs **our own vehicle code unchanged**, drive node, swerve
controller, ESKF, Station link, recorder, SLAM, Nav2 and mission manager,
against a simulated chassis and simulated sensors. Only the hardware edge is
replaced:

| Real vehicle | Simulation | Where |
|---|---|---|
| U2D2 + 8 DYNAMIXEL servos | `SimBus`: same methods as `DxlBus`, one actuator model per servo in raw Protocol 2.0 units | `rover_drive/sim_bus.py`, selected by `port: sim` |
| Chassis on the floor | Wheel readings through `rover_core.swerve.body_twist`, with a **true** wheel radius 1.5 % larger than configured and random slip. The [terrain model](#terrain-and-physical-flips) sets height, roll and pitch and can start a rollover | `rover_sim/world_node.py`, `rover_sim/terrain.py` |
| MPU-9250 | 200 Hz gyro/accelerometer in batches of 4 like the FIFO, in the configured MPU axes. Gravity and angular rates follow chassis attitude, with constant gyro bias, white noise and speed-dependent vibration | `rover_sim/world_node.py` |
| LDROBOT D800 (STL-27L) | 0.2° beams traced in 3-D from the mount, so the scan plane hits the floor and ceiling mid-flip; 1.2 cm + 0.4 % range noise, 2 % dropouts, 25 m | same |
| RealSense D455 depth | Native 16UC1 depth and CameraInfo traced in 3-D from the configured mount. Stereo uncertainty grows with depth squared. The sensor model adds random holes, grazing-angle floor dropout and virtual returns below reflective floor; see the [sensor configuration](../ros2_ws/src/rover_sim/config/sim.yaml). | same |
| Pico battery monitor | 6S pack model, same JSON as `pico_battery` | same |
| Room | World file: walls, boxes, posts (tall), low boxes below the scan plane, floor openings (drops), walking people | `rover_sim/worlds/*.yaml` |

Noise and truth settings: `rover_sim/config/sim.yaml`. Geometry and wheel
radius come from `rover_drive/config/rover.yaml` and the LiDAR mount from
`rover_lidar/config/lidar.yaml`, and the camera mount from
`rover_autonomy/config/depth.yaml`, so a change to the vehicle settings
changes the simulation too.

Where the sensor numbers come from:

| Sensor | Published figure | Simulation |
|---|---|---|
| D800 = LDROBOT STL-27L | 0.03–25 m, ±15 mm at 0.03–2 m, 10 Hz, 21.6 kHz (kit listings, e.g. [OpenELAB](https://openelab.io/products/ldrobot-d800-dtof-lidar-kit); no LDROBOT figure beyond 2 m found) | 12 mm + 0.4 % of range: a little worse than the listing |
| D455 | 95 mm baseline, 87°×58° FOV, 0.6–6 m ideal, < 2 % depth error at 4 m ([Intel](https://intel.com/content/www/us/en/products/sku/205847/intel-realsense-depth-camera-d455/specifications.html)) | Intel tuning-guide formula with 0.1 px subpixel: 3.4 cm (0.9 %) at 4 m |
| MPU-9250 | Gyro offsets up to ±5 °/s before calibration | 0.6/−0.4/0.35 °/s bias left after alignment, 0.12 °/s noise |

These are datasheet and listing values, not measurements of our units.
`ros2 run rover_sim calibrate` replaces them from a vehicle recording.

```mermaid
flowchart LR
    subgraph sim["rover_sim (replaces hardware)"]
      W["world_node<br/>chassis, IMU, LiDAR, D455 depth, battery, people"]
    end
    subgraph real["vehicle code, unchanged"]
      D["drive_node<br/>(SimBus)"] -- "/rover/wheel_states" --> E["estimator_node"]
      E -- "odom → base_link" --> S["slam_toolbox"]
      S -- "/map, map → odom" --> N["Nav2"]
      M["mission_node"] -- "NavigateToPose" --> N
      DO["depth_obstacles"] -- "/depth/low_marks (global), /depth/objects, /depth/clear" --> N
      N -- "/cmd_vel/nav" --> D
      L["station_link :8000"]
    end
    D -- "/rover/wheel_states" --> W
    W -- "/imu/mpu/data_raw" --> E
    W -- "/scan" --> S
    W -- "/scan" --> N
    W -- "/rover/battery" --> M
    W -- "depth image" --> DO
    L <--> P["Station page"]
```

### Why this design

The simulator replaces the bus and sensor drivers so the drive, estimator,
SLAM, Nav2 and mission nodes can run together in real time. Planar wheel
kinematics and a small analytic heightfield keep the physics cost low.
Depth uses synthetic stereo noise. LiDAR reflectivity, scan motion
distortion, tyre compliance and traction forces are outside this model.

### Terrain and physical flips

World YAML `ramps` entries specify position, length, width, yaw, base
height and rise. Adjacent patches can form a slope, landing and descent.
`low` boxes provide step tops and `drops` provide lower floors. IMU
gravity and angular rates, LiDAR and D455 ray origins all use the pose
from the four steered tyre contacts. The solver projects tyre centres
into the level heading frame and fits a support plane. It lifts that
plane clear of the highest residual when the four heights disagree.
Flat worlds skip terrain sampling. The small contact solve runs on CPU.

The step and uphill grade response uses the low-speed
[Isaac envelope](06_autonomy.md#seeing-below-the-scan-plane-d455-depth).
The belly clearance uses the CAD body when available. The historic
[MuJoCo study](#tip-over-and-flip-physics-mujoco-study) supplies the
large-drop and static tip thresholds. A deep opening triggers a rollover
when at least two tyres and the chassis centre have crossed the lip.
A wheel hanging beyond a deep rim can retreat onto the upper surface.
The rollover translates the chassis clear of the lip onto the lower
floor and turns it around the configured vehicle flip axis. Wheel
messages continue throughout, and the wheels regain ground traction on
either face. `/sim/flip` still supports the scripted fault scenario.

This heightfield uses point contacts and sampled belly clearance. It
approximates the fall and landing with a fixed-duration motion and uses
planar travel from the wheel rates. It omits force dynamics, loose
terrain, and variation in the rollover axis or rebound. Overlapping
openings and stacked surfaces are outside the model. `/sim/ground_truth`
adds terrain elevation in `position.z` and retains level-heading yaw for
existing scores. `/sim/status` reports terrain roll, pitch and elevation,
peak supported tilt and elevation, and the latest flip cause and landing.

### The people

People walk their path back and forth and **give way to the rover**: a
person waits while their next step would bring them within 0.25 m of the
rover footprint, and after 4 s of waiting turns back. Without the waiting,
people walked through a rover that had already stopped for them (5 contacts
in the first lab run, each right after a collision-monitor stop); without
the turning back, a worker and the rover blocked each other in a warehouse
aisle until every goal failed. Neither is what pedestrians do. Contacts are still counted and split into `static` (the rover
drove into something) and `person`.

The simulation adapter reads the installed vehicle geometry for drive,
estimation, floor reference and costmap footprints. The world applies the
radius-error model in `sim.yaml` and the contact geometry in
[d200_geometry.yaml](../ros2_ws/src/rover_sim/config/d200_geometry.yaml).
The [source-tree scenario fixture](../ros2_ws/src/rover_sim/test/fixtures/sim_fixture.launch.py)
provides controller, planner, recovery and sensor-loss comparisons.

## Run it

On any computer with Docker Desktop (the Mac used for development has no
ROS install):

```bash
sim/start_sim.sh lab
```

```bash
python3 station/station.py --no-browser --port 8765
```

Open `http://localhost:8765/?rover=localhost`. The MAP · AUTONOMY panel
appears once SLAM publishes its first map (about 10 s); press EXPLORE, or
GO TO and click the map. `sim/start_sim.sh warehouse` loads the other world.
Stop with `docker rm -f rover-sim`.

On the Jetson (ROS 2 Humble, Nav2 and slam_toolbox installed) the same
launch runs natively:

```bash
ros2 launch rover_drive drive.launch.py profile:=sim world:=warehouse
```

Do not run it while `rover-capstone.service` is running: both use port 8000
and the same topic names.

## Offline D455 ground and obstacle trials

The moving-camera suite uses the production odometry-registered obstacle,
elevation, drop and near-field braking code. Each approach renders native
depth rays from a translated and slightly turning camera. The rated input
is either the level 105 mm installation or an 8° downward remount. Mount
error varies independently by up to 0.8°. The 160 × 120 angular samples
approximate a 640 × 480 native image processed at stride four. First-hit
geometry and stereo loss are simulated; the firmware, lighting and physical
wheel response are unmeasured. A target gets credit only when a temporally
confirmed native pixel actually first hit its surveyed surface.

| Depth result | Fixed seeds 0–15 | Held-out seeds 4096–4127 |
| --- | ---: | ---: |
| 8° uphill / downhill terrain with zero depth holds | 16/16 each | 32/32 each |
| 10, 20 and 25 mm boards with zero depth holds | 16/16 each | 32/32 each |
| 30 mm boards with a confirmed board return | 13/16 | 18/32 |
| 40, 50 and 60 mm boards with a confirmed board return | 16/16 each | 32/32 each |
| Both 8 × 9.5 cm boards, 40 mm tall, separately marked | 32/32 targets | 64/64 targets |
| One such board moved 28 cm mid-approach, both positions separately marked | 32/32 positions | 64/64 positions |
| 65 mm rounded shoe proxy / 30 mm diameter post marked | 16/16 each | 32/32 each |
| Completely missing floor / mirror-only floor / one reflective wheel strip, erroneous drop marks | 0/16 each | 0/32 each |

The 65 mm shoe is the upper half of a 26 × 10 cm ellipsoid. This uses a
rigid loaded-shoe approximation. The toe profile, material and shape of the
operator's two field shoes are unknown. The short object trials cover 12
captures at 180 ms intervals and stop the scripted approach before most
objects enter the bumper envelope. A mark at distance and a physical stop
are different measurements.

The extended wheel-track trials move the camera for up to 20 captures. A
positive case requires a near lip, recessed face and lower support observed
over time. In seeds 4096–4143, both tracks had 48/48 localized marks and
48/48 zero-speed requests before the surveyed leading body corner reached
the edge. Minimum lead was 4.83 cm left and 4.44 cm right. On another 24
held-out poses (12032–12055) the left resolved 23/24 and the right 24/24.
The left miss at seed 12033 produced only two proposal exposures. The short
deep hole, where the lower support is hidden, produced zero confirmed lips
in 48/48 poses. Unseen drops remain an unsolved case.

A longitudinal response test applies a fixed 0.25 m/s demand, delays each
depth-selected command by 0.25 s, and limits acceleration and deceleration
to 0.35 m/s², using the configured terrain model. In seeds 6144–6155, an
initial braking guard crossed the surveyed object extent in 6/12 trials on
40 mm boards, 12/12 on rounded shoes and 9/12 on 30 mm posts. Using the
nearer measured obstacle surface and the directional extent of its occupied
cell allowed all 12 boards and posts to stop clear. Six of 12 shoe trials
still overlapped the rounded toe, by up to 1.02 cm. An independent run
(8192–8203) repeated 12/12 clear stops on boards and posts, while five shoe
trials reached the toe, by up to 1.38 cm. In total, **11/24 shoe trials**
crossed the footprint plane despite detecting the target. The modeled rover
reached the passable 25 mm board in all 24 trials as intended, and stopped
at least 3.25 cm short in all 48 visible left/right drop trials. This test omits
LiDAR, Nav2 replanning, foot contact geometry, slip and motor dynamics. A
body rectangle overlapping a low rounded toe is a geometric margin failure;
the fixture does not model the contact force. Vehicle stopping distance and
latency still need direct measurement under the loaded rover.

The selector budgets time for the current command to remain active before it
decelerates. `TerrainConfig.terrain_command_period_s` sets this allowance.
It lowers the positive speed allowed toward a confirmed surface and preserves
the terminal stop distance. The paired trials below used a fixed 0.18 s
exposure interval, the same physical delay and the same deceleration.

| Scene | Paired response trials after the change | Smallest final clearance |
|---|---|---:|
| Rounded 65 mm shoe | 0/24 toe overlaps, previously 11/24 | 1.91 cm |
| 40 mm board | 24/24 stopped clear | 4.16 cm |
| 30 mm post | 24/24 stopped clear | 4.89 cm |
| Visible one-track drop, either side | 48/48 stopped clear | 7.08 cm |
| Passable 25 mm board | 24/24 reached it at full command | — |

Two separate shoe cohorts stopped clear in 64/64 and 128/128 trials. Their
smallest gaps were 1.77 cm and 1.51 cm, respectively.
Control runs kept full demand in 1,764/1,764 frames with over 0.50 m to the
terminal wall, including blank, glossy and mirror floor. The whole footprint
crossed onto the 8° uphill and downhill ramps in all 12 ramp runs.

The timing stress test drove the synthetic D455 from actual image header
timestamps in `151956_escape` and `152110_escape`. Both median exposure gaps
were 0.200 s. Their 95th percentiles were 0.233 s and 0.267 s, and their
maxima were 0.367 s and 0.400 s. In the stress case each exposure immediately
produced one speed command, which remained in effect until superseded. Each
command took 0.25 s to reach the modeled drive. On this schedule, a 0.18 s
allowance produced 7 toe overlaps in 48 approaches, with up to 1.44 cm of
overlap. A 0.27 s allowance produced one. The selected 0.32 s allowance
produced zero, with a minimum gap of 0.35 cm. Eight new geometry and noise
seeds per clip started at exposure offsets excluded from that comparison.
All 16 stopped clear, with a minimum gap of 0.72 cm.

Recorded selector messages arrived more often than images, with median
intervals of 50.1 ms and 50.4 ms. A separate 20 Hz control reused the last
capture, advanced its age and transformed the remembered guard using ideal
odometry. Guard and patch data expired after 0.35 s. Across the same 16
held-out approaches, each allowance stopped clear. The minimum gap increased
from 2.68 cm at 0.18 s to 3.10 cm at 0.32 s. Both timing models assume zero
image transport delay. Only the exposure schedule came from the vehicle.
The 0.35 cm margin in the slower stress case still calls for loaded-vehicle
measurements of command latency, braking distance and toe clearance.

```sh
python sim/d455_trials.py --approaches --seeds 16
python sim/d455_trials.py --approaches --seeds 32 --first-seed 4096
python sim/d455_trials.py --approaches --cases drop_left drop_right narrow_unresolved_drop --seeds 48 --first-seed 4096
python sim/d455_trials.py --approaches --brake-response --cases board_25 board_40 shoe_65 post_30 drop_left drop_right --seeds 12 --first-seed 6144
python sim/d455_trials.py --approaches --brake-response --cases board_25 board_40 shoe_65 post_30 drop_left drop_right --seeds 12 --first-seed 8192
python sim/d455_trials.py --approaches --brake-response --cases shoe_65 --seeds 64 --first-seed 10240
python sim/d455_trials.py --approaches --brake-response --cases shoe_65 --seeds 128 --first-seed 26400
python sim/d455_trials.py --approaches --brake-response --cases flat_gloss unreturned_floor mirror_full mirror_strip ramp_up_8 ramp_down_8 --seeds 6 --first-seed 20480
python sim/d455_trials.py --approaches --brake-response --cases shoe_65 --capture-clip path/to/clip_0.mcap --first-seed 6144 --seeds 12
python sim/d455_trials.py --approaches --brake-response --cases shoe_65 --capture-clip path/to/clip_0.mcap --first-seed 42012 --seeds 8 --selector-hz 20 --command-budget .32
```

### Earlier stationary comparison

`python sim/d455_trials.py --seeds 128` uses the production geometry and
persistence code on ray-cast depth. It alternates level and 8° down, adds
independent ±2° pitch errors, and tests eleven scenes with three captures per
pose. It needs Python, NumPy and PyYAML. The range model, including virtual
returns below glossy floors, also runs inside the ROS world node. This
experiment measures perception at stationary poses. It does not run Nav2,
vehicle contact dynamics, the firmware preset or the SDK filters.

Before the odometry and elevation redesign, at 128 seeds (4,224 frames), a simulated straight 0.20 m/s request had the
following outcomes. Each row covers 384 frames. The camera processor and
selector use the D200 simulation envelope with the vehicle profile's zero
footprint padding. The trial omits planning, LiDAR
and collision monitoring, any of which can further change the command.

| Scene | Full speed | Capped at 0.12 m/s | Stopped for depth hazard |
|---|---:|---:|---:|
| Matte ground | 384 | 0 | 0 |
| Glossy ground with dropout and reflections | 0 | 384 | 0 |
| No floor returns | 0 | 384 | 0 |
| Mirror-only floor | 0 | 384 | 0 |
| One reflective strip surrounded by measured floor | 0 | 384 | 0 |
| One-wheel opening at the near viewing limit | 0 | 384 | 0 |
| Visible drop under the left wheel | 0 | 0 | 384 |
| Visible drop under the right wheel | 0 | 0 | 384 |
| 1 cm board | 0 | 273 | 111 |
| 4 cm board | 0 | 265 | 119 |
| 3 cm diameter post | 258 | 48 | 78 |

The near-limit opening is a real geometric hole in the simulated world. It
yielded insufficient evidence of a drop, so the default policy allowed a crawl
toward it. The two longer openings expose both an upper lip and a recessed
face. Each marked its own wheel track. The mirror-only and missing-floor
scenes produced zero clearing rays. The glossy scene still had local evidence
to clear a viewing direction in 193 frames. The 1 cm board acquired a
target-region mark within three frames at 127/128 poses. The 4 cm board and
post acquired a mark at all 128 poses. A target outside
the near ground patch can already appear in Nav2's obstacle cloud while the
selector passes a command. See the [field replay](d455_replay.md) for
recorded commands and chair-leg measurements.

A disjoint repeat with `--first-seed 4096 --seeds 128` added 4,224 frames.
Across both runs, missing and mirror-only floor produced zero hard stops,
and the visible left- and right-wheel drops stopped all 1,536 requests.
The 1 cm board acquired a target-region mark at 128/128 repeat poses, bringing
the combined result to 255/256. The 4 cm board and 3 cm post reached 256/256.
A physical climb limit still needs a board trial with the loaded rover.

A local ROS 2 Humble check also sent blank and mirror-only images with matching
native and aligned CameraInfo, clear LiDAR, odometry and a current footprint
through the production depth and selector nodes. Both inputs yielded all-unknown
grids, empty marking and clearing clouds, and a selected 0.12 m/s command from
a 0.20 m/s request. The check ended at `/cmd_vel/autonomy_selected`.

### Moving approaches to a drop under one wheel

The following command exercises the current depth processor and braking policy at
0.25 m/s. The fixture imposes the next camera pose even after a stop command,
so clearance measures where the **command** first reached zero. It does not
measure deceleration, wheel slip or the physical stopping distance.

```sh
python sim/d455_trials.py --approaches --first-seed 48 --seeds 12 --cases drop_left drop_right narrow_unresolved_drop mirror_full mirror_strip
```

| Ray-cast scene | Captures | Approaches with a confirmed lip at its surveyed position | Approaches with a zero command before the lip | Smallest clearance at first zero |
|---|---:|---:|---:|---:|
| 12 cm recess under the left wheel track | 240 | 12/12 | 12/12 | 4.50 cm |
| 12 cm recess under the right wheel track | 240 | 12/12 | 12/12 | 4.78 cm |
| Narrow recessed opening without a resolved bottom | 240 | 0/12 | 0/12 | — |
| Full-floor mirror and one-wheel mirror strip | 288 | 0/24 | 0/24 | — |

Clearance uses the foremost corner of the yawed D200 footprint and the true
upper lip. Before the guard used native lip coordinates, rounding through
two grids put the stop command past the edge on three right-side approaches
among seeds 4096–4143, by up to 1.88 cm. Rerunning both tracks after the
guard correction gave 96/96 pre-edge commands, with minimum leads of 4.83 cm
on the left and 4.44 cm on the right. A separate repeat using seeds 12032–12055
gave 23/24 on the left and 24/24 on the right, with minimum leads among detected
lips of 5.16 cm and 3.74 cm, respectively. Left-side seed 12033 had only two
exposures with positive edge geometry, below the three required for
confirmation. The narrow opening also remained unconfirmed.

## Scored scenarios

`ros2 run rover_sim scenario` drives a scenario the way an operator would
(mission commands, E-STOP, stick input), samples truth and estimates at
5 Hz and writes a JSON report and a PNG (map, true walls in orange, true
track in green, SLAM track in blue). `sim/run_scenarios.sh` runs a list of
them, each in a fresh launch, inside the container. An explicit starting
charge adds `_soc<value>` to the output names. If readiness times out before
the mission, the harness reports the last incomplete Nav2 lifecycle stage
when available, keeps the first attempt's artifacts, and starts the stack
again once. The restarted attempt must pass the same readiness checks.

```bash
docker cp sim/run_scenarios.sh rover-sim:/ws/run_scenarios.sh
```

```bash
docker exec rover-sim bash /ws/run_scenarios.sh lab:explore warehouse:patrol lab:battery:0.205:41 lab:safety
```

To use more of the laptop, `sim/run_parallel.sh` starts one container per
scenario from the same built workspace, each on its own `ROS_DOMAIN_ID`
(containers share the Docker network, so without that the stacks hear each
other: one run's low-battery return showed up in another). It runs two at a
time by default. One stack under load takes about two cores, and four at once
on an 8-core Mac starved Nav2 (behaviour-tree ticks missed, action servers
timing out) and made home goals fail. A failure in a parallel run therefore
needs the launch log checked for `tick rate was exceeded` before it counts as
an autonomy failure.

```bash
JOBS=2 sim/run_parallel.sh warehouse:patrol lab:explore lab:battery:0.205:41 lab:safety
```

| Scenario | What it checks |
|---|---|
| `explore` | Frontier exploration closes the map and returns home with no contact |
| `patrol` | Explore, then two loops of four waypoints across the aisle a person walks |
| `battery` | Explore with 20.5 % charge and check for automatic low-battery return and home arrival. An immediate return decision at home qualifies when the battery budget rules out all frontier trips. A terminal mission without the battery return flag ends the trigger wait and fails the battery check. |
| `safety` | E-STOP during a goal stops the rover within 1 s and pauses the mission; RESUME continues; 3 s of sideways stick overrides Nav2; the goal is still reached |
| `hazard` | `hazards` world: drive past a 5 cm cable tray and a toppled bin (below the LiDAR plane) to a goal beside a stairwell opening and back, touching none of them. `:::nodepth` runs it with the D455 off |
| `flip` | Turn the chassis over while driving to a goal, reach it inverted, turn back over, reach home |
| `drop_explore` | Start exploration in `drop_edge`. Score a physics-triggered flip during exploration, inversion detected by the estimator, at least 0.30 m of autonomous travel after landing and only the expected drop contact |
| `rough_ramp` | Drive over the approach sill, ramp, uneven landing and descent in `rough_ramp`. Score a peak supported tilt of at least 5° and a rise of at least 0.12 m, arrival within the existing position and heading tolerances, zero flips and zero contacts |
| `goreturn` | docs/14 acceptance: goal pose in the doorway between the two right rooms, then home; both within 0.15 m and 10°. Seeds 1–10 change sensor noise and people timing |
| `localize` | Explore and `save_map`, then a fresh launch with `map:=` localises in the saved map and runs `goreturn` |

The terrain cases use the default enabled stack. In a sourced Humble
workspace, launch each world in one terminal and run its scorer in another.

```bash
ros2 launch rover_sim sim.launch.py world:=drop_edge
ros2 run rover_sim scenario --scenario drop_explore --timeout 180

ros2 launch rover_sim sim.launch.py world:=rough_ramp
ros2 run rover_sim scenario --scenario rough_ramp --timeout 180
```

The drop case starts with the lip inside the D455 near blind range.
These two cases still need closed-loop Humble runs with the full stack.

Metrics in each report:

| Metric | Meaning |
|---|---|
| `odom_error_m` | `/odometry/local` vs truth: ESKF dead-reckoning drift without SLAM |
| `slam_error_m`, `slam_yaw_error_deg` | `map → base_link` vs truth |
| `coverage` | Share of the reachable free floor (0.1 m from walls) that the SLAM map marks free |
| `map_error_m` | Distance from SLAM occupied cells to the nearest true wall |
| `contacts`, `contact_kinds` | Distinct contact episodes by kind. Repeated rejected steps against the same surface remain one episode until the footprint moves clear by the distance in the terrain model. |
| `contact_steps` | Physics steps reporting contact, including repeated attempts in the same episode |
| `min_clearance_m` | Closest approach of the rover centre to any obstacle |

The route scorer requires an active stack, fresh independent truth and a cumulative contact count at startup. It measures home from the physical start frame and compares full-precision position and heading errors at both arrivals. A fresh cumulative counter from the same world process can cover delayed intermediate snapshots. A zero-contact verdict requires a counter sample through the trial endpoint. The result JSON records late delivery, source changes and unresolved gaps. Each new leg requires its own mission acknowledgement. [Startup, motion scoring and verdicts](06_autonomy.md#integrated-motion-evidence), [contact episode model](../ros2_ws/src/rover_sim/rover_sim/terrain.py)

### Results

All rows below come from source snapshot `5b6d3b76f2c6` (the `source_sha`
field in each report in `logs/sim_results/`), two jobs at a time on an
M-series Mac, no CPU limit. They are simulation results: they exercise the
software against the modelled sensors and do not validate the vehicle.

| Run | Result | SLAM error mean / p95 | Notes |
|---|---|---|---|
| `lab:explore` | pass | 2.2 / 4.9 cm | 99.9 % coverage, 54.5 m in 822 s, closest 0.42 m, no contact |
| `lab:battery:0.205` | pass | 2.1 / 4.4 cm | Low-battery return started by itself and reached home |
| `warehouse:patrol` | pass | 37.8 cm / 1.67 m | Two loops, 8 waypoints reached, 5 retries around the walking worker. SLAM drifted up to 1.8 m in the repetitive shelf rows and recovered to 15 cm by the end |
| `lab:safety` | pass | 3.1 / 6.8 cm | E-STOP at 0.14 m/s: stopped in 0.13 s over 8 mm; resume, stick takeover and goal all pass |
| `hazards:hazard` | pass | 1.3 / 2.8 cm | Goal error 8.5 cm, home reached, no contact with tray, bin or drop |
| `hazards:hazard:::nodepth` | **fail** (expected) | 2.7 / 4.5 m | LiDAR only: drove into the 5 cm cable tray it cannot see and stayed pushing against it (21 contacts, goal 4.8 m away after 12 min). This is the A/B for the depth layer |
| `lab:flip` | pass | 2.1 / 3.9 cm | Flipped while driving, reached the goal inverted (5.9 cm), flipped back, reached home |
| `lab:localize` | pass | 1.5 / 3.6 cm | Map saved after exploration; second launch localised in it: goal 10 cm / 1.0°, home 1.7 cm / 5.3° |
| `lab:goreturn` seeds 1–10 | **7 / 10** within 0.15 m and 10° | 3–7 cm | docs/14 asks for 9 / 10. Seeds 2 and 7 stalled behind the person who walks across the doorway approach; seed 5 reached the goal but clipped the door jamb while turning round in the doorway to go home |

The doorway goal is the hardest place in the lab: 1.1 m of door for a
0.52 m wide rover, with a person crossing in front of it. An earlier batch
(`a49c6462dc57`, before the recovery tree) scored 8 / 10 with different
failing seeds, so the pass rate here is about 75 % and not yet the 90 %
docs/14 asks for. Successful runs end 2–14 cm from the goal and 0–6° off.

**Jetson-sized CPU budget.** `CPUS=3` limits each container to three Mac
cores, roughly the six 1.7 GHz Cortex-A78AE cores of the Orin Nano Super
(an estimate, not a measurement; `sim/jetson_load_test.sh` measures the real
board). Results get a `_cpu3` suffix. `lab:flip` passed (goal 9.2 cm while
inverted, source `5b6d3b76f2c6`) and `hazards:hazard` passed (goal 7.8 cm,
no contact, source `c8c8d5a2b3c2`, which adds only log lines to
`scan_upright`), with no behaviour-tree overruns in either log.

The updated `lab:flip` acceptance check pauses each drive leg before the
artificial flip, requests mission resume as soon as the estimator reports
the new face, and compares timestamped `map → base_link` with simulator
truth after the landing correction and before the first measured drive-wheel
rotation. Both landings must be under 5 cm and both goals must complete with
zero contacts. The historical results above used a flip while driving and
predate this check. The updated trial is awaiting a Humble run.

### Inverted LiDAR occlusion

`lab:flip_degraded` starts exploration and flips the rover after it has driven
away from home. The scenario harness enables `degrade_inverted_lidar`, which
simulates sparse returns after an inverted landing while preserving nearby
obstacle returns. Occluded bearings are unknown to the costmap. Scripted flip
checks require a fresh simulator landing from the current command as well as
the estimator's new face. The nominal flip also checks truth distance at each
endpoint. A route return to home can otherwise be mistaken for completion of
the outbound goal.

For contact runs, the simulator records the world pose, the terrain patch
centre when available, the wheel-derived attempted twist, and the latest
collision-monitored navigation command with its age. The scorecard keeps the
first contact and the launch log records each contact episode.

The scored checks require an inverted scan quality failure, a breadcrumb
`FollowPath` decision, and a mission report of arrival via retrace. Fresh
simulator truth must place the rover within 0.15 m of home, still inverted,
with zero contacts. The scenario is awaiting a Humble run.

**Startup hang.** In 2 of about 40 launches the Nav2 planner never
activated: SLAM never registered the scan, so there was no `map` frame, and
the run ended with "stack did not become ready". Both happened when two
stacks started within a second of each other; the same case passed when run
again. `scan_upright` now logs when it holds scans for the flip state and
when it relays the first one, so the next occurrence shows which link
stalled.

What the tests changed on the way (each found by a failing run):

- Wheel odometry is ignored, and velocity held near zero, while the chassis
  tips ([05](05_estimation.md#through-a-flip)): before, the speed from before a
  flip kept integrating and the rover landed 0.1 m from where it thought.
- MPPI travels facing forward, where the D455 looks, but keeps enough reverse
  and sideways speed to recover ([06](06_autonomy.md#moving-where-the-camera-looks)).
- Recoveries back up faster and get 20 s, because the collision monitor's
  slow zone made the stock backup time out ([06](06_autonomy.md#recoveries)).
- Depth floor beyond 1.2 m no longer clears low-obstacle marks, and the
  missing-floor test uses optical depth, not slant range
  ([06](06_autonomy.md#seeing-below-the-scan-plane-d455-depth)).

## Tip-over and flip physics (MuJoCo study)

The ROS simulator uses the study thresholds in its
[heightfield contact model](#terrain-and-physical-flips). The rigid-body
study runs separately in MuJoCo via `sim/physics/flip_study.py`
(`pip install mujoco numpy`, tested with 4.1.0, about 45 s on 8 cores):

```bash
python sim/physics/flip_study.py
```

The historical flip study used steering axes 279.5 × 242 mm, a 107 mm
outboard contact offset and 0.055 m wheels. The current Ø200 vehicle uses
the 102.5 mm CAD offset in [the drive geometry](../ros2_ws/src/rover_drive/config/rover.yaml).
The study modeled each wheel with the XH430-V350-R
torque–speed line (31 rpm no load, 3.3 N·m stall at 24 V,
[ROBOTIS](https://emanual.robotis.com/docs/en/dxl/x/xh430-v350/)), a
symmetric 0.34 × 0.30 × 0.07 m body centred on the axles (inside the wheel
envelope, so the wheels touch first on either face). Mass (4.5 kg),
body size and friction (0.8) are **placeholders**; mass is swept 3–6 kg,
centre of mass ±15 mm and friction 0.5–1.0. Results:
`logs/sim_results/flip_study.json`.

| Question | Answer |
|---|---|
| Static tip angle | 76° sideways, 68° fore–aft (`atan(support half-width / centre-of-mass height)`; the centre of mass is only 5.5 cm up) |
| Parked on a slope | Slides first: sideways at 28°/40°/47° for μ 0.5/0.8/1.0, fore–aft at 22–37° where the servo hold gives way. It never tips on a slope it can stand on |
| Top speed | 0.178 m/s flat (motor no-load speed), 0.175 at 10°, 0.165 at 20°, 0.096 at 30° (0.063 at 6 kg). Nav2 cruises at 0.15 m/s, 85 % of what the motors can do |
| Bump under one side | 2 cm crossed (4° roll); 3 cm and more stops the wheel. The rover cannot climb back up a step over about 2 cm |
| Driving off a step | 3–5 cm: upright, 4–12° pitch. 10–20 cm: upright but pitches 18–68°, and up to half the runs hang on the 2 cm belly clearance. 25 cm: mostly upright. **30 cm head-on: always lands inverted**; 45° approach mostly upright. 50 cm and more: inverted, sometimes on a side |

What it means for the software:

- The model flipped at drop edges and struggled to climb steps over 3 cm under
  the conditions above. Its contact results do not qualify a climb height for
  the current tyres. The vehicle's configurable limit and measurement procedure
  are in [the depth configuration](../ros2_ws/src/rover_autonomy/config/depth.yaml)
  and [the camera setup](03_setup.md#d455-depth-and-mount).
- Speed is motor-limited. Going faster needs a different gear ratio or a
  larger wheel, not tuning.
- The belly clearance (wheel radius minus half the body thickness) decides
  how often it hangs on a step edge. It is 2 cm with the placeholder body.

Limits: rigid wheels and a box body; no tyre compliance, no steering during
the descent, a single step edge. The numbers move with the real mass,
centre of mass and body shape, so re-run it when those are measured.

## 3-D replay

`sim/replay/` turns a recorded run into a 3-D replay in the browser: the
rover model with its swerve modules steering and spinning, the world with
walls cut away at 0.9 m, LiDAR hits, the SLAM map building up on the floor,
Nav2's plan, the true and SLAM tracks, people, and the mission events on a
timeline. The same page plays the MuJoCo ledge runs.

```bash
python sim/replay/export_replay.py logs/sim_runs/<run>/bag/bag_0.mcap --result logs/sim_results/lab_flip.json --out sim/replay/data/lab_flip.json
```

```bash
python sim/physics/flip_study.py --replay sim/replay/data/physics_ledges.json
```

```bash
python3 -m http.server 8770 --directory sim/replay
```

List the exported files in `sim/replay/data/scenes.json` and open
`http://localhost:8770`. The exporter needs `pip install mcap
mcap-ros2-support pyyaml numpy`, not ROS. It reads the world file for heights
and rebuilds scripted flip angles from `/sim/flip` messages. The exporter
still needs terrain attitude and automatic rollover support. For long runs
use `--scan-every 0.5 --beams 180`.

## Calibrating the simulator from vehicle recordings

`ros2 run rover_sim calibrate <run>/bag` measures sensor noise in the parts
of a run where the rover stands still (all drive servos below 0.05 rad/s,
or the whole bag when no wheel data was recorded) and reports what
`sim.yaml` needs: gyro bias and noise, accelerometer noise, LiDAR range
noise as *a + b × range*, dropout rate, scan rate and beams. LiDAR
statistics are taken per standstill, because the scene differs between stops.

The method is checked on a simulation bag, where the answer is known
(`logs/sim_results/calibration_check_lab_sim_bag.json`, lab exploration run,
10 standstills, 1,207 scans):

| | `sim.yaml` | Measured from the bag |
|---|---|---|
| Gyro bias | 0.60, −0.40, 0.35 °/s | 0.602, −0.400, 0.350 °/s |
| Gyro noise | 0.12 °/s | 0.120, 0.120, 0.153 °/s (z includes turning on the spot) |
| Accelerometer noise | 0.030 m/s² | 0.030 m/s² |
| LiDAR range noise | 0.012 m + 0.4 % | 0.0121 m + 0.39 % |
| LiDAR dropouts | 2.0 % | 2.0 % |

The vehicle recordings that hold real D800 scans and MPU-9250 samples are
the run bags of 2026-12-09 on the Jetson SSD (`logs/runs/`, rover standing
still, drive servos absent). `sim.yaml` still carries the values chosen
from datasheets until those bags are measured. The D455 depth stream was
not recorded (only colour video), so the simulated D455 depth noise comes
from Intel's datasheet, not from this camera.

## Comparing the rover with the simulator

Three scripts read vehicle and simulation bags the same way:

| Script | Reads | Gives |
|---|---|---|
| `sim/analyze_run.py <bag>` | odometry, Nav2 commands, wheel states, mission status, map, IMU | autonomy time, distance, speed and tracking, sideways and backing-up share, steering degrees per metre, mapped area, gyro/odometry agreement |
| `sim/depth_replay.py <depth clip>` | depth images | camera height and tilt from a floor fit, and the production `depth_filter` output with the configured and the fitted mount |
| `sim/depth_map3d.py <depth clip>` | depth images, `/tf`, odometry | a 3-D point map (PLY, colour = height) and a top/oblique PNG |

Run them with ROS sourced (in the `rover-sim:humble` image on the Mac). The
vehicle data are in `logs/vehicle_runs/` ([07](07_data_and_logging.md)).
`SIM_PROFILE=vehicle sim/run_parallel.sh ...` applies the vehicle clearance
and tyre-filter settings to the scenario fixture ([06](06_autonomy.md#on-the-vehicle)).

Run batches with nothing else heavy on the Mac. A depth replay running next
to a two-job batch left Nav2's action servers timing out (`Timed out while
waiting for action server` in the launch log), and that go-and-return result
was discarded.

Simulated results do not count toward the vehicle regression gates. Those
read only recorded vehicle runs ([07](07_data_and_logging.md#regression-gates)).
A simulated shoe or flip case can rehearse a gate but cannot pass it.

## Offline controller trials

For an end-to-end comparison in a sourced Humble simulation workspace, run
the three studies in separate output directories. Each case starts a new map
and checks the loaded plugins before accepting the scorecard. The recovery
study uses the same planner and controller on both sides. The exploration
study tests the battery and low-gain rules individually and together at two
initial charge levels.

```bash
python3 sim/navigation_matrix.py --study navigation --seeds 23 53 --out logs/nav-ab
python3 sim/navigation_matrix.py --study recovery --cases mixed --seeds 23 53 --out logs/recovery-ab
python3 sim/navigation_matrix.py --study exploration --seeds 41 --out logs/explore-ab
```

`sim/replay_backup.py` compares the first recorded failure and first native
backup with eligibility for the optional earlier recovery. The replay checks
the measured rear scan and projects the bounded reverse against the recorded
moving person. A replay cannot determine where the next replan would lead.

`sim/recovery_trials.py` resumes at the recorded first controller failure
with the recorded obstacle memory, simulates wheel and body motion, and
raycasts depth again after the rover moves. Run the same seeds twice to
measure the interaction between backup timing and sharing retained obstacles
with the geometric planner.

```bash
python3 sim/recovery_trials.py run/bag_0.mcap run.launch.log --seeds 23 53 71 --out recovery.json
python3 sim/recovery_trials.py run/bag_0.mcap run.launch.log --seeds 23 53 71 --planner-marks --out recovery-marks.json
```

The following commands test the mission manager separately from Nav2.
The first runs the real Humble mission callbacks on a planar lab with
synthetic lidar, an ideal grid follower and a specified starting SoC.
The second applies the battery and gain calculations to recorded SLAM,
pose and battery. Times after the first changed decision describe the
recorded trajectory. The third stresses the return reserve at different
synthetic pack ranges. Field coverage needs an independently surveyed floor.

```bash
python3 sim/mission_policy_trials.py --seeds 7 11 23 41 53 --initial-soc .245 --output lab-policy.json
python3 sim/replay_explore.py /path/to/bag_0.mcap
python3 sim/explore_range_trials.py --seeds 7 11 23 41 53
```

Three targeted studies exercise different failure modes. The first times
actual mission callbacks on small residual patches and a larger doorway
behind a barrier that later opens. The second replays each recorded deadline
against the matching Nav2 plan and local odometry. The third models driving
to a different viewpoint for each of the two remaining frontiers.

```bash
python3 sim/gain_finish_trials.py --seeds 7 23 41 --output gain-finish.json
python3 sim/replay_frontier_progress.py run/bag_0.mcap --out progress.json
python3 sim/replay_viewpoints.py run/bag_0.mcap --at 194.01
python3 sim/replay_viewpoints.py run/bag_0.mcap --at 194.01 --wall-weight 8 --simplify-m .10 --people interactive
```

The viewpoint study can replay the recorded people's positions or initialise
the simulator's pedestrians on the same routes, positions and directions.
Count contacts in both modes, including when a person enters the stopped
rover's footprint. `--anticipate` estimates crossing velocity from prior
positions. All of these variations share one archived scene.

For a local controller comparison with perfect pose and obstacle geometry,
export the first outbound planning request from a recorded `terrain_crossing`
run. The first command uses NumPy, SciPy, PyYAML, `mcap` and
`mcap-ros2-support`. The second also needs `pyserial` to import the simulated
servo alongside the drive bus.

```bash
python sim/planner_geometry.py /path/to/bag_0.mcap --out geometry.json --first-routes routes.json
python sim/oriented_planner_trials.py /path/to/bag_0.mcap --out oriented.json
python sim/controller_trials.py routes.json --output controller-trials.json
```

The trial follows each exported path with both controller models at five
fixed seeds. The person moves and yields using the simulator's normal world
model. The outputs include stop time and entry speed, time turning in place,
mean travel speed, contacts and endpoint error. A separate equal-speed
motor stop passes a zero velocity goal directly to the existing simulated
servo. The controller models approximate the pursuit and MPPI cost functions.
They omit SLAM, depth latency and replanning. A comparison of the Nav2 plugins
requires the full ROS simulation.

## Round 3 exploration and recovery

Use the Round 3 checkout mounted at its repository root in a Humble SIL container.
Build its ROS workspace with the project Docker image and source the resulting
install before running these commands from that root.

```bash
python3 sim/navigation_matrix.py --list-trials
python3 sim/navigation_matrix.py --study round3 --out logs/round3-nav2
```

For parallel execution, give each isolated container one key with
`--trial world:scenario:seed` and a fresh output directory. Every launch starts
with a fresh map, records an MCAP and checks the live Nav2 configuration.
Each run writes `settings.json`, `trial.json` and `score.json`.
Round 3 also records the full local and global costmaps and the RPP collision
arc so a rejected route can be inspected alongside current and retained depth.
The timed leg continues through a drive-only pause eligible for automatic
resume, including the time spent stationary. An operator pause, E-stop or
exhausted automatic-resume allowance ends the leg.
The [depth-memory audit](../tools/score_phantoms.py) checks every recorded
collision-cloud exposure in the scenario measurement window. It places each
XY return in the simulator start frame using the pose and people at that
exposure (`/sim/depth_truth`). The latched `/sim/world` contains wall and
post segments, low-object tops, drop rims, person or leg cross sections and
the active navigation footprint. Older bags use bracketed ground truth,
interpolated people and a matched world definition. The audit reports its
pose source and any unscored frames.

A phantom is a point farther than 0.15 m from all of these projected
surfaces. The fraction uses the total number of finite points, so it measures
repeated occupancy for as long as a cloud persists. The scorecard also
reports the mean frame fraction, the maximum phantom count within 1 m,
and the count inside the active footprint expanded by the depth selector's
clearance allowance. The gate requires under 5% phantoms in
`/depth/collision` and zero inside that expanded footprint on every frame.
An all-empty stream or missing truth cannot certify a pass. The same
statistics for `/depth/obstacles` distinguish current-frame errors from
memory drift. These are XY registration metrics. A real surface inside the
tolerance band can still be misclassified as traversable or hazardous.
An official Round 3 trial requires its recorded world survey and an exact
exposure match for every nonempty cloud on both depth topics in its measured
interval. A partial bag or a missing match makes the trial inconclusive.
The raw phantom and contact counts remain in the scorecard. Certifying zero
contacts also requires the scenario's continuous contact evidence.
On the merged D455 profile the receipt also checks the retained obstacle plugin,
its input topic and the clearing layer in both child costmaps, the collision
monitor's scan and depth sources, and the selector's depth and floor settings.
Trials launched at `1ce60d9` used the default `require_floor_support=false`.
Their earlier receipts lack the added live checks.
If the source is mounted without Git metadata, pass the tested checkout's
commit to the container in `SIM_SOURCE_SHA`.

| World | Scenario | Seeds | Paired comparison |
|---|---|---|---|
| lab | explore | 7, 41 | Legacy and cluster-tour selection |
| warehouse | explore | 7, 53 | Legacy and cluster-tour selection |
| terrain_crossing (mixed) | explore | 23, 53 | Legacy and cluster-tour selection |
| terrain_crossing | goreturn | 23, 53 | Standard and early backup |
| lab | safety | 7 | Default profile E-STOP drill |
| lab | battery | 41 | Default profile, initial charge 20.5% |

The 18 launches use the Ø200 geometry, grid planner and RPP.
An exploration pass requires an autonomous return decision, a completed home
mission, at least 95% of the independently sampled reachable floor marked free,
terminal ground truth within 0.30 m of the physical start, and zero contacts.
When the mission's own return decision cites battery range (for example the
25 % warehouse case), the 95 % coverage target is replaced by that battery
return; home within 0.30 m and zero contacts still apply
([`battery_limited_coverage`](../ros2_ws/src/rover_sim/rover_sim/scenario.py)).
Map cell counts and home distance are checked before rounding. Missing evidence
leaves the run inconclusive. The lightweight mission-policy trials measure
selection and battery decisions with ideal navigation. The full matrix measures
what the controller, SLAM and simulated vehicle do with those decisions.

## Compute load on the Jetson

`sim/jetson_load_test.sh [seconds] [world]` runs this whole stack (sim
world, drive node on the simulated bus, estimator, Station link, SLAM,
Nav2, mission manager exploring) on the Jetson and writes per-process CPU
and memory plus `tegrastats` to `logs/sim_results/jetson_load_<date>.json`.
No actuator moves. Stop `rover-capstone.service` first and start it again
afterwards. The world simulator itself adds load that the vehicle does not
have (its ray casting replaces the LiDAR driver), so the result is an upper
bound for the real stack minus the D455 and video encoder.
