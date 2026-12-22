# Plan and decisions

## V12 field candidate · 2026-12-16

Stage separately from the running flat-lab build. Use the parked launcher
with [terrain observation](06_autonomy.md#field-v12-terrain-and-passages)
for the next controlled trial. Map coordinates cannot identify a ramp
across a manual relocation. Keep an advancing approach to a junction
instead of encoding the recorded left turn as a permanent world position.

[Camera-input regressions](../jetson/test_field_capture.py) use synthetic
depth with isolated ROS and no motor driver. The corridor recording did
not show a reliable grade across the entrance. Actual traction, crest
visibility, stopping distance, route choice after a remap and timing under
full Jetson load remain open field checks.

## Long-run integration · 2026-12-16

The baseline on `codex/long-run-151147` is `2998556`. Its seven archived
configuration files match the 10 December capture after newline normalization.
It includes changes made after the drive. The bag does not identify a running
binary. One refers to `codex/one-explore-field` at `c293a88` with additional
local edits. Port individual behaviours and test against the baseline.
Keep SLAM Toolbox, SmacPlanner2D, the limited-steering controller, Nav2
recoveries, the existing command chain and independent Layer 0.

**Decision.** A new mission feature may suggest a goal, never require
permission to move. No new dependency on fresh camera floor, a preliminary
turn, a health score, a retained object or an additional command arbiter.
No wholesale One pilot, mission tree or steering-envelope veto. Preserve
E-STOP, manual takeover, battery handling, command expiry and physical
protection. No release to the vehicle on the evidence below.

| Order | Deliverable | Evidence needed to move forward |
|---|---|---|
| 1 · implemented | [Offline comparison](../tools/long_run_review.py) of recorded plans, translation, rotation, zero commands, gaps and frontier choices | Reproduce the historical shortlist whenever nonempty. Distinguish missing records from commanded stops. |
| 2 · implemented in candidate | [One extra observation point and an opt-in HOME experiment](06_autonomy.md#long-run-retries) | Preserve the original first choice and normal return. Reject repeated fallback cycles and false HOME completion. Exercise failure, cancellation, low battery, stale history and map discontinuity. |
| 3 · in progress | [Near-return audit](../tools/near_returns.py) counts raw and tyre-filtered points. Next correlate mapped and command-relevant LiDAR hits with D455 marks and plan failures. | Replay 151147 and 16 December stuck cases. Add positive controls with a thin post, shoe and moving person beside the tyre. Known self rays remain unobserved. Never clear space behind a tyre or discard a radial band. Ambiguous returns are not labelled ground truth. |
| 4 · planned | Compare native IMU/LiDAR transport, time synchronization, vibration alignment and optional LiDAR odometry one at a time. Port recorder finalization and Station diagnostics independently. | Paired CPU, p95 sensor-to-command latency, data gaps, drift and false stationary alignment. Keep the existing estimator when a correction is absent. Check idle recording and link loss. |
| 5 · planned | Preserve distant GOTO coordinates through connected intermediate goals. Add doorway centreline and visit-history suggestions only on failure. | Narrow and blocked doors, reopening, map growth, unreachable goals, GOTO replacement and cancel. Intermediate arrival never completes GOTO. Exhausted alternatives give a bounded result. |
| 6 · planned | Compare terrain, depth memory and moving-track costs in offline path ranking. Add battery range and localizer quality displays. | Report changed choices, wall clearance, contacts, coverage, return error and latency. No unconfirmed persistent lethal cells or new motion prerequisites. |
| 7 · pending | Paired full-stack validation, then a bounded field trial with an independent stop available | Reproduce the same launch profile, start pose, world, seeds and mission. Confirm drive readiness, motor link, physical clearance and actual monitor footprint before motion. Preserve the last known release and logs. |

For every stage compare time to first 10 cm, complete plans, longest
stationary and rotation-only spans, time to the same range, mapped area,
distance, independent contacts, intervention count and HOME error. Include
an open route, narrow door, disappearing obstacle, reflective floor, turn in
place, person crossing, restart, inverted mapping and recovery. A lost valid
goal, new contact, false arrival, longer unresolved stall or failed return
blocks promotion. Investigate slower paired runs with repeats. Do not
average a failed mission away. A time limit is an incomplete trial.
These are development decisions, not additional runtime interlocks.

### Evidence and limits

The 151147 EXPLORE status window had 443 recorded paths with at least two
poses and 7,004 translation commands. Comparing 245 map updates at the last
reported poses against the baseline produced identical nonempty frontier
lists and choices on all 245. That covers the default shortlist only.
The status omits transient reached cells. Recorded paths do not establish
that new code would follow the same trajectory. The final archived state
was RETURN. The earlier field note below reports operator experience.

On stock Humble, the baseline's empty approach footprint topic does not
load the configured points. Verify a live published polygon and measured
stopping behaviour separately before treating it as protection. See
[Humble polygon setup](https://github.com/ros-navigation/navigation2/blob/humble/nav2_collision_monitor/src/polygon.cpp#L291-L301).
No blanket near-range masking or further removal of collision protection
is part of this port.

The [near-return audit](../tools/near_returns.py) checks a steering-dependent
diagnostic band between the straight body and the configured outer shape.
It reads raw and transmitted scans when both exist. On 151147 only the raw
scan exists, so the archived mask is reconstructed using wheel stamps.
Of 1,200 scans with a wheel steered at least 45 degrees, 326 retained a
point in the band. For 012549 the recorded external scan retained points in
131 of 3,372 such scans using the 15 December 223347 rectangular outline
(125 with the 16 December 040135 chamfered outline). The exact 012549
outline was not archived with that clip. These are full recordings with different geometry,
missions and surfaces. They cannot label a hit as an echo or attribute a stop.

**Why the long run could keep moving.** The long-run manager sends a
frontier to Nav2 and reconsiders it on arrival, failure or lack of progress.
In the local One snapshot, `one/front.py` can return zero for missing
forward floor support or a blocked turn. Turning also clears accumulated
floor frames. `one/pilot.py` can report no route while waiting for another
approach. These are separate reasons to stop even with a clear tyre band.
In the 012549 EXPLORE window, 39 of 176 status messages reported waiting
for D455 floor, 26 no route, 8 a blocked turn and 3 footprint. The status
window had 59 multi-pose path messages and 11 shorter ones.

Pairing each external scan with the latest EXPLORE status within 750 ms
and the first subsequent navigation command within 200 ms gives the
following counts for 012549 with the rectangular outline.

| Band | Translation | Rotation | Zero | No matched command |
|---|---:|---:|---:|---:|
| Hit | 79 | 2 | 31 | 2 |
| Clear | 81 | 24 | 44 | 84 |

All 51 scans paired with a no-route status had a clear band over the
preceding second with no scan gap over 200 ms, for both outlines.
Five of the six scans paired with a footprint status did have a hit.
These are scan counts, including repeated statuses. Timing, obstacles
outside the band, retained marks and camera input remain possible causes.
Missing commands do not imply a commanded stop. The evidence supports
isolating the footprint cases for replay. A blanket exclusion cannot
explain all the observed no-route cases.

### Jetson SimBus trials · 16 December

The installed vehicle service stayed in E-STOP. Staged Humble trials used
localhost and a separate DDS domain. A preliminary launch omitted steering
geometry and produced one-axis waits. Exclude those trials from motion
comparisons. The [corrected simulator](09_simulation.md#long-run-comparison)
uses the vehicle steering intervals. Reference and candidate below share
the corrected launch and differ in the mission package. These are single
samples, with simulated sensors sharing CPU with the parked runtime.

| Lab seed / requested range | Package | Time to request HOME (s) | Maximum truth range (m) | HOME error (m) | Plan messages | Contacts |
|---|---|---:|---:|---:|---:|---:|
| 7 / 1.6 m | reference | 10.05 | 1.65 | 0.051 | 29 | 0 |
| 7 / 1.6 m | candidate | 13.49 | 1.65 | 0.062 | 32 | 0 |
| 18 / 3.2 m | reference | 18.36 | 3.25 | 0.065 | 46 | 0 |
| 18 / 3.2 m | candidate | 18.70 | 3.22 | 0.038 | 46 | 0 |

All four completed requested HOME with no empty plans or missing truth
intervals. The candidate took longer on both outbound legs. It did not
need either fallback. The alternate opening has unit-test evidence only.
Both seed 7 runs logged an action halt error on goal replacement.
An escape node exited with an error during reference teardown on seed 18.
Earlier trials also saw shutdown-time context errors. Check callback and
shutdown timing before release.

Subsequently, the frontier clearance calculation was reduced to a linear
number of whole-grid passes in the clearance radius. Across 245 archived
maps the masks and ordered candidates matched exactly. One paired Windows
run measured median selection time 2.71 to 1.89 ms and p95 27.33 to
23.74 ms. The Jetson trials above predate that optimization. This says
nothing about vehicle command latency.

**Long hall, seed 7, first candidate.** The synthetic trial missed 22.87 m
at the 205 s deadline. Maximum observed range over the run was 12.48 m.
After three rejected HOME attempts the intermediate goal failed too.
The final extra HOME attempt recorded one static contact and ended FAILED
9.86 m from the start. There were 136 plan messages and a gap in truth.
This is a failed run regardless of the plan count. There is no paired
long reference for attributing the failure to a particular change.

The straight corridor appeared folded on the SLAM map during RETURN.
An eight-neighbour flood fill allowing unknowns and excluding values
at least 99 separated the estimated rover and HOME on one global costmap
sample. This diagnostic is not a replay of the Nav2 planner. The synthetic
world does not model tyre reflections. Check pose, scan and transform
timing against truth before changing obstacle costs. Keep the experimental
trail retry off by default. Merely testing that a past pose is free
does not demonstrate that the approach is connected.

All the runs above preceded a simulator correction. The simulator sent
chassis-frame IMU values as raw data and the estimator applied the sensor
mount again. The simulator now applies the inverse mount before adding
sensor noise. This fixes an acceleration and flip-axis mismatch. It does
not establish the cause of map distortion.

With the corrected IMU, optimized frontier calculation and the trail
disabled, lab seed 18 reached 3.23 m in 18.26 s and returned with 0.053 m
error, 45 plan messages, no contact and no truth gap. Do not compare timing
across the different sensor models as a measure of a software speedup.

**Long hall, corrected simulator.** At 134.36 s the candidate had mapped
the accessible area and entered automatic RETURN at 20.66 m. It reported
DONE after 268.4 s with a 42.96 m travelled distance, 99.6% simulated
free-area coverage, zero contacts and a final truth distance of 0.047 m.
The trial still failed the distance objective and recorded a truth gap.
Final odometry position error was 9.57 m, compared with 0.036 m for SLAM.
These are last received observations, including transport lag. Do not
substitute integrated odometry for a verified return route.

For the [separate range test](09_simulation.md#long-run-comparison),
add `--trace range7.trace.json` to the trial command to keep the truth,
odom and map poses sampled during the mission. Inspect activity in the
launch log as well as the trial result. Do not treat a clean mission
status as proof that all trial criteria passed.

**Range hall, seed 7, corrected simulator.** The independent range first
met the objective at 22.88 m after 143.35 s. The trial requested HOME
and the candidate returned in one attempt. The distance and position
trial passed with 47.56 m travelled in 290.7 s, 279 plans, no empty plan,
no contact, no gap in truth and 0.0235 m final position error.
[Sampled motion](../tools/trial_motion.py) showed longest stationary
spans of 0.46 s outbound and 0.41 s returning. The longest rotation-only
span on return was 7.19 s. See the follow-up for the reference run.
Single trials do not establish the absence of deadlocks.

**Heading remains unresolved.** The last independent heading was −58.0°
relative to the initial heading. SLAM reported −9.9°, a 48.1° difference.
The original position trial did not require yaw alignment. Odometry position
error ended at 7.66 m. The controller also logged a transform lookup
about 21 ms ahead of the available transform during RETURN. Next compare
sensor timestamps and angular error during turns, then repeat both
packages in the same corrected simulation. Keep this candidate off the
vehicle pending that comparison and the physical checks above.

### Rotation and simulator timing follow-up

The [trial scorer](../sim/long_run_trial.py) now distinguishes position-only
arrival from full HOME success using the existing scenario heading limit.
This is a post-run check. It has no effect on the controller, mission
commands, retries or completion rules. The original range trial fails the
full heading check. During the last continuous turn, the [trace analysis](../tools/trial_motion.py)
measured −218.69° in simulation truth, −168.36° in odometry and −168.36°
in SLAM. The error accumulated in odometry as well as the map frame.

Repeating the 3.2 m lab case on seed 18 with estimator status logging
gave 4.6 cm final position error and 11.46° heading error. HOME was
reported by the mission, but the score failed. IMU callback throughput
averaged 90.6 and 73.8 Hz during the two large turns, with zero and one
estimator gap respectively. These figures include simulated sensor
scheduling, ROS transport and executor load. They are not physical IMU
measurements.

**Reference comparison before ray optimization.** Using the 2998556
mission package in the corrected range hall on seed 7 reproduced the
large heading error. Reference and candidate used the same steering,
world, sensor model and deadlines. The reference also logged estimator
status, so executor loads may differ. The original candidate trace
provides sampled yaw only.

| Package | Outbound s | Total m | Longest stationary s | Contacts | Empty / all plans | HOME position m | Absolute HOME yaw error |
|---|---:|---:|---:|---:|---:|---:|---:|
| 2998556 | 148.24 | 47.89 | 0.84 | 0 | 0 / 284 | 0.039 | 43.34° |
| candidate | 143.35 | 47.56 | 0.46 | 0 | 0 / 279 | 0.0235 | ~58° |

Both reached 22.87 m and reported HOME. Neither meets the full heading
criterion. In the reference's last 6.18 s turn, truth changed −185.79°
while odometry changed −149.15°. Estimator status indicated 38.4 IMU
callbacks/s and 14 gaps during this turn. The [estimator](../ros2_ws/src/rover_estimation/rover_estimation/estimator.py)
skips prediction on long IMU gaps. This is a plausible contributor to
rotation loss. It does not isolate simulation load from other causes.

To reduce simulator load, [world.py](../ros2_ws/src/rover_sim/rover_sim/world.py)
uses the enclosing disk of each post to skip impossible ray intersections,
then tests the same polygon edges. The contact geometry is unchanged.
In a desktop comparison with 2998556, all 72,000 synthetic 3-D beam
distances matched over five worlds including vertical rays. For a
12,288-ray horizontal batch in the range hall the median static intersection
time went from 37.8 to 6.5 ms over 18 origins. This microbenchmark does not
measure end-to-end depth timing.

With the ray optimization, the staged Jetson lab repeat (seed 18)
reached 3.20 m after 19.50 s and returned within 5.37 cm and 8.10°.
There were 51 nonempty plans, no contacts and no truth gap. The two
large turns showed 111.2 and 95.4 IMU callbacks/s and zero estimator
gaps in both windows. The initial turn on RETURN took the opposite
direction from the earlier trial. This is not a controlled estimate of
the speed or heading benefit.

**Range hall after simulator optimization.** Seed 7 passed the new
position and heading score. The candidate reached 22.87 m in 124.95 s
and travelled 46.12 m in 251.4 s. Final position error was 7.81 cm,
heading error 4.79°, with no contacts, no truth gaps and 242 nonempty
plans. Longest observed stationary span was 0.66 s and longest turn
in place 5.08 s. The two sustained turns recorded 131.4 and 116.0 IMU
callbacks/s with zero estimator gaps. During the last turn truth changed
−143.54° and odometry changed −144.32°. Position error increased from
the earlier run. Nav2 logged an action halt error on the HOME command
and a transform lookup 48 ms ahead of the available transform on return.
Repeat with multiple seeds before judging regressions. This single pass
establishes neither real-world performance nor the cause of any field error.

The optimized simulator with the reference mission (2998556, same seed 7)
reached range in 123.43 s and covered 46.56 m in 251.2 s. Return errors
were 1.47 cm and 7.87°. It generated 242 nonempty plans, no contacts
or truth gaps, and a longest stationary interval of 0.85 s. The candidate
took 1.52 s longer outbound and ended further from the origin. Heading
error was smaller. Neither improvement nor parity is established.

### Vehicle integration · 16 December

The [evaluation launcher](../jetson/long_run_field.launch.py) keeps the
installed c293a88 One release for hardware, geometry, speed cap, battery
handling, operator control, perception, velocity selection, smoothing and
collision monitoring. Only the One pilot is replaced. The separate
long-run process owns SLAM, Nav2 planning and control, and missions. Its
request topic is `/cmd_vel_nav`. The installed collision monitor is the
only publisher of `/cmd_vel/nav`. Its swept polygon comes from the
installed selector. The selector now reads the oriented local costmap
footprint. This evaluation still has the installed selector's movement
restrictions. Prior standalone trials cannot establish its performance.

With the installed simulated adapters, the integrated graph completed
an EXPLORE and requested HOME trial at 1.1 m, returning within 6.7 cm
and 3.38° without a contact or missing truth interval. It took 20.49 s
to reach range. The physical evaluation started parked on the Jetson
with drive power isolated and an operator present. The existing system
service was stopped, with the verified release and boot configuration
unchanged. The temporary user unit `rover-long-run.service` owns the
hardware exclusively. Stop it and verify exit before starting the
original service. Never launch the two concurrently. Reboot returns
to the installed service. Live readback confirmed both lifecycle
managers, navigation readiness, camera, battery, SLAM, LiDAR, local
footprint and the eight-vertex monitor polygon. An asserted E-STOP
defers servo bring-up. Parked readback alone cannot verify the bus.

In run `20261216-130920_boot`, the raised-wheel test ended with zero
speed feedback from all four wheels. The attended ground EXPLORE at
13:16:40 KST produced one plan and wheel motion. The test client requested
E-STOP and cancellation at a 2.3 cm odometry threshold. That threshold
was local to this test. The final estimated displacement was 4.9 cm
(5.8 cm accumulated odometry). Neither measures physical stopping distance.

The stop check failed. Front-right steering feedback was two encoder
counts past the inward limit. The installed driver entered its release
path, which requests zero velocity and torque off and closes the bus.
No release error was reported. The last normal wheel write still showed
motion and wheel feedback ended. The mission returned to IDLE with
E-STOP asserted. The camera view settled in the recorded clip, but wheel
standstill was unverified. Keep propulsion isolated pending inspection
of steering tracking at the limit and independent stop verification.
This run establishes neither mission completion nor long-range performance.

**Second deployment, field-1334.** The earlier service subsequently
reported all four wheel rates zero before shutdown. At the later stuck
pose the global cost was 253 and the local cost was zero. A single SLAM
cell 5.8 cm forward and 24.9 cm left of the centre was occupied. Both
EXPLORE and GOTO failed to plan from there. The December 10 bag also
contains a lethal-start event in EXPLORE and three recovery slide
requests during RETURN. Those records do not establish successful slides.

The [field adapter](../jetson/long_run_escape.py) now runs the 2998556
recovery tick in place of One's compiled selector, using the installed
Python I/O, depth, drop, remaining-slide and collision checks. Its monitor
rectangle encloses the previous chamfered corners. A command-only steering
inset allows for tracking error without changing servo limits. The
[planner map](../ros2_ws/src/rover_autonomy/rover_autonomy/planning_map.py)
feeds only the global static layer. A lone occupied cell inside the
outline needs a free neighbourhood and repeated measured rays through
it before correction. Missing evidence restores the original map. This
does not classify all reflections or clear adjacent live sensor hits.

All 48 overlapping three-scan windows from 50 parked scans selected
the same cell at the recorded pose. The first integrated attempt used
the wrong map topic and had simulation truth gaps. After correcting the
topic the final build passed 79 package tests and simulated EXPLORE
to 1.1 m followed by requested HOME with 39 plans, no truth gaps, no
contacts and 8.4 cm return error. The new vehicle service started a
fresh map and HOME. Initial readback showed zero global start cost.
That readback alone does not prove recovery on the original live map.
The operator owns the next mission start.

**Global planner without inflation, 16 December.** With the vehicle
parked and E-STOP asserted, three plan-only requests from the same
pose failed for goals (2.51, -0.88), (0.52, 1.86) and (2.27, -0.74).
Disabling only global inflation reduced intermediate cost cells from
7,665 to zero. The same goals produced 45, 42 and 40 poses. The closest
path centre was only 2.6 cm from a marked cell centre. Path existence
cannot establish physical clearance. Keep measured occupancy, the
local footprint, local inflation, controller checks and collision monitor.
The [field launch](../jetson/long_run_field.launch.py) now requests zero
global inflation. Zero omits the plugin to avoid its radius warning.
The default standalone launch is unchanged.

When the operator sent a later GOTO, three consecutive recovery proposals
selected left and were cancelled on the first map check. The field adapter
now evaluates each option against the same map, depth, drop and monitor
constraints before ranking. It still rechecks the remaining slide at
dispatch. The test with a blocked left exit selected forward and stopped
on E-STOP. With all exits blocked the test returned no direction.
The earlier simulation alongside the vehicle missed the HOME deadline
and had truth gaps. Do not use that run as evidence of normal throughput.

With the physical service stopped, field-1346 passed 81 package tests
and the isolated simulated trial reached 1.11 m in 17.0 s. Requested
HOME ended 3.6 cm and 7.9° from the origin with 36 nonempty plans, no
contacts and no truth gaps. The temporary vehicle deployment started a
new map and HOME. Initial readback showed 433 occupied global cells,
zero inflated global cells and zero start cost. The operator controls
mission start. This is not a long-distance field qualification.

**Field-1404, 16 December.** Keep the Smac endpoint and the uninflated
global map. The [field profile](../ros2_ws/src/rover_autonomy/launch/autonomy.launch.py)
updates the global costmap and requests replans at 3 Hz. For short direct
approaches the [planner](../ros2_ws/src/rover_route/src/route.hpp) compares
curves through known free cells, preferring clearance and the previous
side. Keep Smac if no candidate improves the score. The local
[laser layer](../ros2_ws/src/rover_route/src/plugins.cpp) adds a three-scan
test for measured rays through a remaining mark, confined to the laser
buffer. Standard Nav2 ray clearing and independent depth marks remain.

The isolated Jetson planner replayed the 13:49:25 and 13:49:48 global
costmap snapshots three times each. Minimum sampled centreline to occupied
cell centre increased from 2.9 to 30.9 cm and 5.0 to 29.6 cm with unchanged
endpoints. This measures neither swept clearance nor mission success.
With ordinary clearing disabled in a synthetic laser test, the additional
test cleared a stale hit. With ordinary clearing enabled, both layers left
the same one of four seeded cells after replaying three seconds of scans at
a fixed pose. The source of the remaining marks in the combined vehicle
map is unresolved. Field-1404 passed 81 autonomy tests and the route test.
The parked switch reset the map and HOME. No motion was requested at startup.

**Field-1419 and flat-lab session, 16 December.** In the 14:06:09
recording three retained D455 lips appeared at 14:07:11–12 and two more
at 14:11:56. At 14:10:48 and 14:12:30 the controller requested 0.20 m/s,
while the selected command was zero. Replaying the closest lip against
the installed braking calculation reproduced zero forward speed. The
reported level floor is consistent with a false detection. The original
optical cause remains unknown. Near the wheel mask, intermittent LiDAR
returns at 111 degrees are a separate observation.

- [Mission](../ros2_ws/src/rover_autonomy/rover_autonomy/mission_node.py)
  can choose a different eligible opening in the same tick. The archived
  four-candidate case selected a goal immediately. A stationary rover can
  move on after nine seconds. Heading changes and lateral motion count.
- [Recovery](../jetson/long_run_escape.py) prefers a different checked
  direction upon returning to the same spot and can trim a slide to a
  smaller remeasured bound. The original exit remains available when
  there is no alternative.
- The [planner](../ros2_ws/src/rover_route/src/plugins.cpp) scores retained
  lips in the current map frame. A curve is optional and cannot guarantee
  enough separation in a narrow opening. A short isolated check reached
  1.10 m, returned 7.2 cm from HOME and recorded zero contacts. An rclpy
  subscription error appeared during simulator shutdown after completion.
- [Field launch](../jetson/long_run_field.launch.py) defaults to normal
  drop detection. Explicit flat_lab:=true disables D455 lip generation
  at the source for the operator's level-floor experiment. It provides
  no D455 edge protection. Restrict this profile to a verified level,
  enclosed area without stairs, pits or other drops. Restart in normal
  mode before leaving it. This option neither filters wheel reflections
  nor disables positive obstacle detection. It leaves the installed One
  release unchanged.

**Field-1428, flat lab.** Earlier simulations included a 0.77 s truth gap
and separate HOME heading misses of 10.99° and 10.25° against 10°. The
[adapter](../jetson/long_run_escape.py) now slows pure rotation near HOME
on RETURN only. It propagates runtime errors while ROS is live. In the
final isolated short trial EXPLORE reached 1.10 m in 29.5 s, followed by
requested HOME with 7.9 cm and 0.49° error, no truth gaps and zero contacts.
Nav2 logged a path cancellation error during goal switching. The trial
completed. At parked vehicle startup the station reconnected, mark_drops
read false and the lip snapshot was empty. This does not establish field
throughput, long-distance reliability or elimination of optical artefacts.

The remainder records the original capstone decisions as of 10 December.

## Baseline scope

In the baseline:

- Swerve drive with 4 drive + 4 steering DYNAMIXEL servos, teleop from the
  Station.
- Flip detection and inverted driving; wheels always run.
- ESKF fusing MPU-9250 (with magnetometer), D455 IMU, wheel and steering
  encoders, motor current, visual odometry and LiDAR.
- SLAM Toolbox map, Nav2 navigation with obstacle avoidance.
- D455 live video to the Station.
- Scout communication with raw data recording.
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
| Repository | New repository; devkyber/Rover kept as reference and fallback |
| Middleware | ROS 2 Humble (JetPack 6.2.1 is Ubuntu 22.04) |
| Body IMU | MPU-9250 on the Jetson SPI0 header, CS0 |
| Flip state | Selects frames and signs only; never stops wheels |
| Pico | Battery measurement only; no deadman |
| Camera | D455 only; B0201 removed |
| Scout | Communication and raw data only |
| Autonomy | Layered, fixed message contracts, pluggable assessors |
| Recording | rosbag2 MCAP + zstd per run, Scout raw files, manifest |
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
