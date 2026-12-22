# Simulation (software-in-the-loop)

The simulator runs **our own vehicle code unchanged**, drive node, swerve
controller, ESKF, Station link, recorder, SLAM, Nav2 and mission manager,
against a simulated chassis and simulated sensors. Only the hardware edge is
replaced:

| Real vehicle | Simulation | Where |
|---|---|---|
| U2D2 + 8 DYNAMIXEL servos | `SimBus`: same methods as `DxlBus`, one actuator model per servo in raw Protocol 2.0 units | `rover_drive/sim_bus.py`, selected by `port: sim` |
| Chassis on the floor | Rigid body moved by the wheel readings through `rover_core.swerve.body_twist`, with a **true** wheel radius 1.5 % larger than configured and random slip; stops at walls. Full 3-D orientation: yaw times a turn about the flip axis, so `/sim/flip` turns it over (2 s, wheels off the floor) | `rover_sim/world_node.py` |
| MPU-9250 | 200 Hz gyro/accelerometer in batches of 4 like the FIFO, in sensor axes using the inverse [configured mount](../ros2_ws/src/rover_estimation/config/estimation.yaml), constant gyro bias, white noise, speed-dependent vibration | same |
| LDROBOT D800 (STL-27L) | 0.2° beams traced in 3-D from the mount, so the scan plane hits the floor and ceiling mid-flip; 1.2 cm + 0.4 % range noise, 2 % dropouts, 25 m | same |
| RealSense D455 depth | 128×96 16UC1 image + `CameraInfo` on the `realsense2_camera` topics, traced in 3-D from the mount in `depth.yaml`; stereo error z²·0.1 px/(390 px·0.095 m), 5 % fill dropouts, 0.4–10 m | same |
| Pico battery monitor | 6S pack model, same JSON as `pico_battery` | same |
| Room | World file: walls, boxes, posts (tall), low boxes below the scan plane, floor openings (drops), walking people | `rover_sim/worlds/*.yaml` |

Noise and truth settings: `rover_sim/config/sim.yaml`. Geometry and wheel
radius come from `rover_drive/config/rover.yaml` and the LiDAR mount from
`rover_lidar/config/lidar.yaml`, and the camera mount from
`rover_autonomy/config/depth.yaml`, so a change to the vehicle settings
changes the simulation too.

### Long-run comparison

The limited-steering simulation now passes the same quantized wheel limits
as the vehicle to the recovery selector. Earlier tests without this argument
could hold a blended twist with `changing motion axis` during a turn.
These tests model a chassis without measured tyre-edge returns. They cannot
validate whether a real short return came from the rover.

Use a separate unused ROS domain with localhost discovery, a clean simulator
graph and the same built workspace in both terminals. For the paired
experiment the following launch overrides reproduce the 2998556 vehicle
costmap settings. Do not use the hardware launch.

```bash
export ROS_DOMAIN_ID=179 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ros2 launch rover_sim sim.launch.py station:=false record:=false seed:=18 \
  footprint_padding:=0.0 local_inflation:=0.4 global_inflation:=0.45
```

With the same environment, run
`python3 sim/long_run_trial.py --distance 3.2 --outbound 78` in the second
terminal. End the isolated launch after the score, including on failure.
The [trial](../sim/long_run_trial.py) requests HOME after the range target
or the outbound deadline. It checks the independent contact counter,
truth freshness, position error, route output and completion. A return
after an outbound timeout fails the trial. These short checks do not
establish long-distance endurance or completion of autonomous exploration.

For a synthetic endurance run change the launch to `world:=long_hall seed:=7`
and use `--world long_hall --distance 22.87 --outbound 205 --inbound 215`.
The [hall](../ros2_ws/src/rover_sim/worlds/long_hall.yaml) is an invented
30 m corridor with side recesses and posts. Its range target is measured
in the simulator start frame. It is not the historical lab or a replay.
The rover can see the end of this hall and finish exploring before it
has travelled the target range. For a separate distance challenge use
[`range_hall`](../ros2_ws/src/rover_sim/worlds/range_hall.yaml) for both
world arguments. Only the end wall moves, extending the hall to 40 m.
Keep the seed, pillars, range threshold and deadlines unchanged.
The score reports whether HOME was requested by the runner or started
automatically. Verified return and reaching range are separate outcomes.
Both are required for a passing trial. The original position-only result
is now `home_position_verified`. Full HOME success also requires independent
heading alignment using the [scenario tolerance](../ros2_ws/src/rover_sim/rover_sim/scenario.py).
This affects the offline result only. See the [heading limitation](08_plan.md#jetson-simbus-trials--16-december).

With `--trace range7.trace.json`, inspect motion after the run using
[`python3 tools/trial_motion.py range7.trace.json`](../tools/trial_motion.py).
It separates outbound and return, reporting total and longest continuous
spans for each motion class. The [classifier](../tools/trial_motion.py)
uses translation first, then absolute wrapped yaw rate. Small residual
motions below both thresholds count as stationary. Missing samples are
gaps and contribute no distance. A gap in the independent trial monitor
still disqualifies the run even if the sampled trace looks continuous.
The trace also records estimator status when available. For each sustained
turn the tool unwraps incremental yaw separately for truth, odometry and
SLAM, then measures IMU callbacks and estimator-reported gaps over the
overlapping status interval. These are receive-time comparisons, including
transport lag. A low callback rate alone does not quantify lost rotation.

### Sensor references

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
      DO["depth_obstacles"] -- "/depth/obstacles, /depth/floor" --> N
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

A physics engine such as Gazebo would add 3-D contact and rendering, but
the questions this project needs answered are about our code: does the
swerve controller, the estimator, SLAM tuning, the Nav2 configuration and
the mission logic work together, and fail safely? A 2-D world with the
servo, IMU and LiDAR error models answers those, starts in seconds, runs in
real time on a laptop or on the Jetson, and keeps the vehicle code
identical: the simulator only replaces the bus and the sensor drivers.

What it does not model: 3-D terrain, tipping and flips, wheel–ground force
limits (a wheel never stalls), LiDAR motion distortion and reflectivity,
camera and depth. Results describe the software, not the hardware.

### The people

People walk their path back and forth and **give way to the rover**: a
person waits while their next step would bring them within 0.25 m of the
rover footprint, and after 4 s of waiting turns back. Without the waiting,
people walked through a rover that had already stopped for them (5 contacts
in the first lab run, each right after a collision-monitor stop); without
the turning back, a worker and the rover blocked each other in a warehouse
aisle until every goal failed. Neither is what pedestrians do. Contacts are still counted and split into `static` (the rover
drove into something) and `person`.

For a nominal 200 mm wheel, run `ros2 launch rover_sim sim.launch.py world:=lab vehicle:=d200`. The simulation profile sets the same wheel radius for drive and estimation, the axle and depth-reference height, and the two costmap footprints. The world still applies the radius-error model in `sim.yaml`. The rectangular sweep estimate lives in [d200_geometry.yaml](../ros2_ws/src/rover_sim/config/d200_geometry.yaml) pending CAD. The default `vehicle:=configured` reads the installed vehicle configuration.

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
ros2 launch rover_sim sim.launch.py world:=warehouse
```

Do not run it while `rover-capstone.service` is running: both use port 8000
and the same topic names.

## Scored scenarios

`ros2 run rover_sim scenario` drives a scenario the way an operator would
(mission commands, E-STOP, stick input), samples truth and estimates at
5 Hz and writes a JSON report and a PNG (map, true walls in orange, true
track in green, SLAM track in blue). `sim/run_scenarios.sh` runs a list of
them, each in a fresh launch, inside the container:

```bash
docker cp sim/run_scenarios.sh rover-sim:/ws/run_scenarios.sh
```

```bash
docker exec rover-sim bash /ws/run_scenarios.sh lab:explore warehouse:patrol lab:battery:0.205 lab:safety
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
JOBS=2 sim/run_parallel.sh warehouse:patrol lab:explore lab:battery:0.205 lab:safety
```

| Scenario | What it checks |
|---|---|
| `explore` | Frontier exploration closes the map and returns home with no contact |
| `patrol` | Explore, then two loops of four waypoints across the aisle a person walks |
| `battery` | Explore with 20.5 % charge: low-battery return starts by itself and reaches home |
| `safety` | E-STOP during a goal stops the rover within 1 s and pauses the mission; RESUME continues; 3 s of sideways stick overrides Nav2; the goal is still reached |
| `hazard` | `hazards` world: drive past a 5 cm cable tray and a toppled bin (below the LiDAR plane) to a goal beside a stairwell opening and back, touching none of them. `:::nodepth` runs it with the D455 off |
| `flip` | Turn the chassis over while driving to a goal, reach it inverted, turn back over, reach home |
| `goreturn` | docs/14 acceptance: goal pose in the doorway between the two right rooms, then home; both within 0.15 m and 10°. Seeds 1–10 change sensor noise and people timing |
| `localize` | Explore and `save_map`, then a fresh launch with `map:=` localises in the saved map and runs `goreturn` |

Metrics in each report:

| Metric | Meaning |
|---|---|
| `odom_error_m` | `/odometry/local` vs truth: ESKF dead-reckoning drift without SLAM |
| `slam_error_m`, `slam_yaw_error_deg` | `map → base_link` vs truth |
| `coverage` | Share of the reachable free floor (0.1 m from walls) that the SLAM map marks free |
| `map_error_m` | Distance from SLAM occupied cells to the nearest true wall |
| `contacts`, `contact_kinds` | Footprint touched a wall/object (`static`) or a person |
| `min_clearance_m` | Closest approach of the rover centre to any obstacle |

The route scorer requires fresh independent ground truth and a cumulative contact count at startup. It measures home from the physical start frame and compares full-precision position and heading errors at both arrivals. Missing, stale or out-of-order observations and a restarted counter make the result `inconclusive`. The result JSON records each gap. Each new leg requires its own mission acknowledgement.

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

The ROS simulator moves a flat 2-D pose and turns the chassis over only when
`/sim/flip` tells it to. When the chassis actually tips is a rigid-body
question, so `sim/physics/flip_study.py` answers it separately in MuJoCo
(`pip install mujoco numpy`, tested with 4.1.0, about 45 s on 8 cores):

```bash
python sim/physics/flip_study.py
```

Model: steering axes 279.5 × 242 mm with tyre contact 107 mm outboard
(`rover.yaml`), 0.055 m wheels, each driven through the XH430-V350-R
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

- Flips come from drop edges, not slopes: any opening deeper than about
  0.3 m turns the rover over, and anything over 3 cm is a step it cannot
  come back up. The depth filter therefore calls a drop from 4 cm
  (`drop_min`), and the D455 obstacle threshold of 2 cm matches the largest
  bump it can cross.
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
and rebuilds the flip angle from the `/sim/flip` time, because `/sim/ground_truth`
carries only the yaw. For long runs use `--scan-every 0.5 --beams 180`.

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
`SIM_PROFILE=vehicle sim/run_parallel.sh ...` runs scenarios with the Nav2
arguments `drive.launch.py` uses on the rover ([06](06_autonomy.md#on-the-vehicle)).

Run batches with nothing else heavy on the Mac. A depth replay running next
to a two-job batch left Nav2's action servers timing out (`Timed out while
waiting for action server` in the launch log), and that go-and-return result
was discarded.

## Compute load on the Jetson

`sim/jetson_load_test.sh [seconds] [world]` runs this whole stack (sim
world, drive node on the simulated bus, estimator, Station link, SLAM,
Nav2, mission manager exploring) on the Jetson and writes per-process CPU
and memory plus `tegrastats` to `logs/sim_results/jetson_load_<date>.json`.
No actuator moves. Stop `rover-capstone.service` first and start it again
afterwards. The world simulator itself adds load that the vehicle does not
have (its ray casting replaces the LiDAR driver), so the result is an upper
bound for the real stack minus the D455 and video encoder.
