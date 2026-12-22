# D455 moving-object retention

The native [producer](../ros2_ws/src/rover_autonomy/cpp/depth_node.cpp)
uses the capture-time estimator pose and measured steering. Tyre and module
geometry comes from the drive configuration through generated defaults.
Missing, stale or faulted steering covers the legal steering sweep. A ray
intersecting that geometry supplies neither an obstacle nor a vacancy vote.
The mask runs in chassis coordinates on both faces.

The [memory](../ros2_ws/src/rover_autonomy/cpp/depth_memory.cpp) owns the
occupancy decision. Both costmaps replace their `/depth/objects` overlay
from that same snapshot. There is no separate global low-mark accumulator.
A withdrawn mark touches its former bounds, so Nav2 recomposes those cells
from the remaining layers. A LiDAR hit remains owned by the scan layer.

`/depth/collision` contains current confirmed surface measurements and
current confirmed lips only. A new exposure never republishes a hidden
shoe as a new monitor measurement. `/depth/guard` retains registered hidden
shoes and drop lips for the selector's swept checks. An intersecting sweep
is blocked; a separating motion remains available. During a camera gap the
producer reprojects the guard using fresh odometry, without refreshing the
collision cloud.

## Vacancy and registration

Three compatible native captures confirm an obstacle. Two consecutive
unobstructed native floor views at its measured witness positions are
required to withdraw a remembered shoe. Current raw elevated evidence and
same-cell LiDAR endpoints veto and reset vacancy votes. A missing pixel,
expiry, footprint passage, motion label or overhead scan does not prove
vacancy. A shoe cannot inherit a departed person's measured height. A
LiDAR vacancy vote requires a measured interval straddling the scan plane,
a crossing finite beam, and a second consecutive scan. Below-plane shoes
therefore need floor evidence. Drop lips remain protected until two native
captures measure a traversable bridge on the recessed side.

The registration model and its base tolerance remain owned by
[DepthConfig](../ros2_ws/src/rover_autonomy/rover_autonomy/depth_filter.py).
When that budget is exceeded, the last confirmed position stays in both
planning snapshots and guides moving inspection. The short-range swept guard
still requires registration; treating every uncertain position as an exact
near-field constraint added false stops in E. The inspection route checks
unresolved positions directly and stops only when it finds no moving route.
A new confirmed depth measurement can establish a new obstacle registration.
Unconfirmed returns can veto vacancy but cannot renew the registration
budget. Paired loaded-rover odometry and independent reference poses are
still needed to calibrate this model.

The native selector blends inspection with the latest navigation demand.
It receives the same latched `/depth/objects` snapshot as the costmaps, so
missing live pairs and selector restarts cannot withdraw unresolved occupancy.
Before that snapshot arrives, unmatched confirmed measurements establish
occupancy; only the complete retained snapshot can withdraw it. A corridor
that clears the body separation margin passes without starting an inspection;
voxel and handover slack guide an established detour, not passage eligibility.
It commits to the shorter complete side-then-forward passage when one is
available, and otherwise searches reachable translating curves. Side choice,
continuation and handover use the same route clearance. A shorter step on the
committed side takes precedence over a longer step back. A nearby post cannot
draw it into the longer route merely because that side opens first.
A clear new demand hands over immediately and releases the old side commitment.
The admission and route-clearance thresholds avoid heading chatter. Occupancy remains until positive vacancy;
a viewpoint, timeout or cooldown cannot release it. Floor, wheel-sweep and
drop checks still apply. An enclosed scene can require the last-resort stop.
Each retained blocker is selected independently; a separate LiDAR or depth
return cannot cancel its detour. Pair expiry removes stale current returns
from the inspection scene, while unresolved candidates remain until a newer
joined snapshot replaces them. If the preferred long detour does not fit,
the selector searches shorter reachable translations, preferring alignment with
the demand before distance. Stand-off remains a route preference: before a
retreat, a forward step may use the clear swept body envelope, with floor,
wheel-sweep and drop checks still active. A scan grazing the stand-off cannot
alone force a reversal. Tangential escape from an existing map overlap may preserve its
initial clearance; it cannot deepen that overlap. These steps retain speed
and replan at command cadence rather than waiting for the entire inspection
distance to become free.
ROS timing, actuator dynamics and closed-loop Nav2 behavior remain separate
qualifications from the deterministic native inspection probes.

Memory belongs to the producer's odometry session. A producer restart
begins with an empty snapshot; persistent obstacle memory across restart
is not implemented. The Python pipeline is the historical measurement
reference; native vacancy and motion tests check the revised memory policy.

## Rebuild replay, 2026-12-12

S4t replays from boot against the `461aead` depth core qualify 162/127/716
E/B/R command pairs, up from 42/59/336 after matching raw-clip receipts as
well as recorder previews. Strict and full histories each add zero stops
and zero slowdowns in the depth selector predicates and monitor model.
R's target at `(0.698, 0.332)` is absent from all 857 snapshots. The 265
additional image-receipt geometry pairs also add zero stops/slows, but do
not prove collision-cloud delivery.

Of 2,428 moving commands, 1,423 remain outside the delivery-qualified pairs:

| Exclusion class | E | B | R |
|---|---:|---:|---:|
| No accepted fresh capture before command | 451 | 194 | 407 |
| Missing recorded collision receipt, poses available | 69 | 63 | 84 |
| Collision recorded after command, poses available | 29 | 9 | 11 |
| Capture missing from bounded native pose history | 39 | 17 | 0 |
| Command pose bracket unavailable or over 100 ms | 33 | 17 | 0 |

[The replay](../ros2_ws/src/rover_autonomy/test/paired_depth_replay.py)
records every excluded command and its reason. No camera pixels, collision
receipts or poses are invented. These comparisons score fixed recorded
commands; they do not execute selector rerouting, DDS arbitration or Nav2.

[Native inspection regressions](../ros2_ws/src/rover_autonomy/test/depth_inspection.cpp.in)
compile the production selector methods against Astra 16's turn/return,
blackout, partial-floor and lateral-handover fixtures. On both faces all ten
pass with no unverified crossing, contact, reversal or idle and immediate
lateral handover. Translational jerk p95 is zero in these deterministic
fixtures; actuator dynamics and full-stack smoothness remain unqualified.
The [vacancy test](../ros2_ws/src/rover_autonomy/test/depth_vacancy.cpp)
requires two clear floor captures after the turn before planning withdrawal.

S4u also executes the actual `on_smoothed` callback against Astra 20's
recorded selector inputs. Relative to `265851a`, it adds zero zero-velocity
commands among 71/46/716 active-mission E/B/R samples in both histories.
E/B relay transforms are reconstructed; R uses the recorded relay transform.
This tests command arbitration with fixed recorded inputs, without DDS or
changed-trajectory feedback. The depth predicates above remain a separate
comparison against `461aead`.

The seeded [selector property test](../ros2_ws/src/rover_autonomy/test/recovery_properties.cpp.in)
executes production callbacks for 512 cases across both faces: randomized
shoe geometry, on-path and off-path measured returns, turns, occlusion and
pair expiry. It requires zero contacts, added stops and idle over one second.
The fixture supplies synthetic confirmed observations and ideal odometry;
its measured-obstacle controller knows the visible posts but not the hidden
shoe. It does not qualify native perception on randomized pixels, actuator
response or Nav2. The ten native perception/inspection cases above cover
the recorded-review geometries separately.

The following sections describe older implementations and their recorded
results. They do not qualify the revised retention policy.

## Recorded reflective-floor turn replay

The D455 replay of `20261210-151147_boot` uses the same captured depth,
odometry, registered LiDAR and selected commands across revisions. In
`151956_escape`, the floor fitter succeeded on 0 of 192 captures, 91 had
`/depth/clear` endpoints, and 185 had current obstacle marks before and
after the change.

| Clip | Translating frame-command pairs | No hold (`b9ad861`) stops / slows | Original hold (`22c6496`) stops / slows | Geometry-qualified hold stops / slows |
| --- | ---: | ---: | ---: | ---: |
| `151956_escape` | 165 | 0 / 0 | 8 / 12 | 0 / 0 |
| `152110_escape` | 53 | 0 / 0 | 0 / 0 | 0 / 0 |

Stops count patch or guard stops. There were zero patch stops in these pairs.
The independent command-cadence pass for `151956_escape` scored 681
translating commands and went from 44 stops and 57 slows to zero of each.
The revised hold still reached 25 simultaneous cells in this clip, down
from 37. Across both clips, the turn hold was active in 253 of 379 eligible
captures before the change and 246 after it.

For each affected frame-command pair, scoring the same cloud with its held
cells filtered out restored full guard speed. Scoring each held cell on its
own identified seven odometry voxels that could constrain at least one
command.

| Evidence for the seven voxels | Observed |
| --- | --- |
| Confirmed observations in the stored voxel | Four had one, two had two, and one had three. Each confirmation already required three compatible native captures in the staggered 3-D bins. |
| Separated camera views | 0 of 7 corroborated. The largest baseline between confirmed views of one cell was 4.0 cm. |
| Last confirmed geometry | 0–9.2 mm vertical span, with points 29.7–51.2 mm above nominal wheel contact and no fitted floor. |
| Range from the chassis centre | 1.14–1.24 m at last confirmation and 0.19–0.56 m when constraining commands, 5.2–12.1 s later. |
| Registered LiDAR endpoints | Zero within 5 cm of the stored witness in the ±1 s windows around confirmation or affected commands. Nearest endpoints were 0.99–1.13 m away at confirmation and at least 0.24 m away during the affected commands. |

The thin, single-view returns on the reflective floor are consistent with
stereo artefacts. The LiDAR comparison gives no association with a wall or
other scan-height structure. Its scan plane was around 18 cm above nominal
wheel contact, so it cannot resolve a tray that stays below the beam.
The fixture and drop tests exercise the hold in controlled geometry.
This replay measures command scoring on recorded inputs and has no physical
ground truth for the remaining held cells or for a real tray/drop turn.
The standard replay does not pass the recorded footprint to the depth
memory. A supplementary run with it passed to the memory produced 8 stops
and 9 slows before the change and zero of each after it in `151956_escape`.

```sh
uv run --offline tools/replay_d455.py <vehicle_runs> --run 20261210-151147_boot --frame-trace --output report.json
```

## Costmap composition

The [plugin](../ros2_ws/src/rover_depth_layer/src/retained_layer.cpp) touches
both changed and withdrawn cell bounds. Humble resets that window and applies
all layers again. The plugin writes lethal values for its present cells only.
A reset therefore leaves the pre-existing LiDAR or map cost in place or the
cell unknown where no source supplied a cost. Floor ray clearing and ground
support still have their own evidence requirements. The local rolling grid
uses odometry. The global grid transforms the same snapshot through the
current map-to-odometry transform, including SLAM corrections. The optional
ESS layer has its own short-lived snapshot and writes occupancy only.
[Humble layer composition](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/src/layered_costmap.cpp)

## Surveyed lab route

[D455 cost audit](../sim/d455_lab_costs.py) uses the production depth pipeline
at the simulator's 128×96 resolution and 10 Hz. Its two prescribed routes
traverse both doorways in `lab.yaml`. Every pose passes an oriented body
footprint check against walls, furniture and two moving people. A fixed floor
strip cycles through clean, missing and reflected returns. Simulated D800
rays also run through the production clearing path.

Each count below is a camera frame with at least one false marked cell more
than 15 cm from all actual obstacles and overlapping the rover's swept
footprint during the next three seconds. The original comparison used the
same geometry and noise, before restricting upward faces to physical returns
and permitting partially sampled positive vacancy for far single-view marks. The independent
archived `dfec08d` detector produced zero current-frame intersections on all
four views. Its historical Nav2 retention was not reconstructed.

| Route, attitude error, scan rate | Captures | Original current → final | Original retained → final | Distinct final false cells anywhere with >15 cm clearance |
| --- | ---: | ---: | ---: | ---: |
| 25.93 m, level, 2 Hz | 771 | 0 → 0 | 256 → 161 | 592 |
| Same, −4° pitch, 2 Hz | 771 | 15 → 0 | 381 → 240 | 648 |
| Alternate 25.12 m, level, 2 Hz | 782 | 0 → 0 | 228 → 211 | 629 |
| Alternate, fresh seed, +3.5° pitch, 5 Hz | 782 | final 0 | final 227 | 681 |

Origin attribution follows the native pixel rays at the time each odometry
cell was created. Before the face correction, 31 distinct false cells on the
−4° run originated from floor rays; the correction eliminated all 31.
Every remaining false intersection with the impending route originated from
an actual person who later moved. On the nominal route, all 656 intersecting
false cell-exposures came from single-view occupied cells with insufficient
vacancy evidence. Of those, 384 had last been seen at least five seconds earlier. Persistent
false cells away from the route lasted as long as 44.6 s. This audit measures
map interference along a scripted path. Closed-loop Nav2 success, contact-free
real driving and person tracking on the physical rover require separate tests.

On a Windows desktop, a separate repeat of the nominal 771-capture route took
25.30 ms per exposure at median and 40.31 ms at p95 for the production Python
pipeline and generation of the retained snapshot. This includes odometry
registration, rolling elevation, and both output clouds at the simulated resolution.
Raycasting, scan handling, ROS transport and Nav2 updates are additional.
Jetson timing at the selected native D455 profile still requires measurement.

```sh
python sim/d455_lab_costs.py
python sim/d455_lab_costs.py --imu-bias-deg -4
python sim/d455_lab_costs.py --alternate --seed 137
python sim/d455_lab_costs.py --alternate --seed 413 --imu-bias-deg 3.5 --scan-hz 5
```

Five [current blackout regressions](../sim/test_d455_vacancy_trials.py) use
the same production pipeline with a translating, turning camera and native
depth. Two stationary-then-walking crossings, two newly revealed fixtures
and one extra lateral-baseline control retained all 35 stationary fixture
cells present at blackout. All 32 already-identified moving cells expired.
Two of 164 ground-truth person cells remained because their motion or
subsequent vacancy could not be confirmed. The low fixture with a separated
view retained all four of its corroborated cells and three single-view cells.

## Historical round-three walking trials

These measurements precede wheel-plane and world-registered confirmation changes. Use the current field and lab occupancy audits to assess the merged pipeline.

Run these cases from the repository root. Each uses a ten-hertz ray-cast
camera, production depth classification and persistence, a translating and
turning chassis, a walking cylinder and a stationary 9 cm box. The second
case holds the person still for 1.5 s, then walks them in front of the box.
The reveal controls initially hide a 5 cm or 25 cm fixture behind the person
and start the blackout 0.8 s after walking begins. All scenarios end with
4.5 s of blank depth. Counted cells are repeated across seeds.
Each seed varies person speed, start, range, pitch and scheduler phase.

```sh
python sim/d455_vacancy_trials.py --seeds 32
python sim/d455_vacancy_trials.py --seeds 32 --delayed-walk
python sim/d455_vacancy_trials.py --seeds 32 --first-seed 128 --delayed-walk
python sim/d455_vacancy_trials.py --seeds 32 --first-seed 256 --delayed-walk
python sim/d455_vacancy_trials.py --seeds 32 --first-seed 512 --delayed-walk
python sim/d455_vacancy_trials.py --seeds 32 --first-seed 768 --delayed-walk
python sim/d455_vacancy_trials.py --seeds 32 --first-seed 768 --reveal low
python sim/d455_vacancy_trials.py --seeds 32 --first-seed 768 --reveal tall
```

| Scenario and seeds | Person cells retired / observed | Moving cells retired during blackout / eligible | Static box cells retained during blackout / present | Max tracker removal after departure | Modeled local / global planner latency |
|---|---:|---:|---:|---:|---:|
| Immediate walk, 0–31 | 2,087 / 2,140 | 664 / 664 | 217 / 217 | 1.6 s | 1.714 / 2.370 s |
| Delayed walk, 0–31 | 2,205 / 2,312 | 646 / 646 | 126 / 126 | 2.2 s | 2.275 / 2.753 s |
| Delayed walk, 128–159 | 2,333 / 2,461 | 675 / 675 | 132 / 132 | 2.2 s | 2.359 / 2.993 s |
| Delayed walk, 256–287 | 2,332 / 2,484 | 679 / 679 | 144 / 144 | 2.1 s | 2.343 / 2.915 s |
| Delayed walk, 512–543 | 2,314 / 2,434 | 667 / 667 | 159 / 159 | 2.2 s | 2.348 / 2.955 s |
| Delayed walk, 768–799, held out | 2,285 / 2,430 | 654 / 654 | 164 / 164 | 2.2 s | 2.367 / 3.033 s |
| Reveal low fixture, 768–799, held out | 888 / 976 | 656 / 656 | 159 / 159 | 0.7 s | 0.931 / 1.713 s |
| Reveal tall fixture, 768–799, held out | 917 / 976 | 685 / 685 | 115 / 115 | 0.7 s | 0.931 / 1.713 s |

Person attribution requires a current native surface sample within 0.1 mm of
the simulated cylinder. Physical departure is the first 100 ms tick after
the cylinder leaves the cell square. Time metrics describe removed cells.
Separate source, map-update and display periods use a randomized phase per
run. An independent display phase budgets an additional publication delay.
The actual Humble publisher checks its deadline immediately after the map
update on the same thread. Missing transforms or scheduling overload can
delay either path. The latency columns are CPU simulations of nominal planner
updates. [Humble map update loop](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/src/costmap_2d_ros.cpp#L425-L465)

Across the 256 runs, all 638 box cells observed before a crossing stayed
occupied through occlusion. Of the 16,213 measured pedestrian cells, 852
stayed occupied at the end of the experiment. None intersected the static
box or walls. A split track, an unfamiliar surface within a component and
the final blank frames can leave insufficient evidence to remove it. The
conservative display-phase model reached 3.938 s. The held-out global
planner estimate reached 3.033 s against the 3 s target. The model budgets
up to one 50 ms timer tick for a withdrawal, though the capture callback can
publish it immediately. Seeds 142 and 285 are
regressions for timestamp roundoff at one second of static confirmation and
a box top first observed within the walking person's XY component. The final
96 scenarios were first run after the logic was frozen. The reveal controls
had zero box cells established before walking, which tests transfer of motion
status to a newly exposed obstacle without prior static ownership.

On a Windows CPU, replaying 192 pose-matched atrium captures cost the
retainer 5.24 ms median and 9.38 ms p95, with 2,307 cells at peak. For 166
corridor captures the corresponding numbers were 8.23 ms, 11.01 ms and
2,204 cells. These include generating changed snapshots. Depth classification,
ROS transport and Nav2 updates are additional costs.

The camera-to-topic test exercises real Humble message transport between two
local nodes and the production depth callback with known transforms. It
checks that a blank frame releases the current collision input, preserves the
retained Nav2 object and publishes unknown ground. Measured background
withdraws the retained object while ground stays unknown. The portable C++
snapshot core also runs on Windows. The pluginlib integration test loads
the shared library on a Humble Nav2 system and tests overlapping native and
expiring ESS sources on an unknown map. That Linux integration test and loaded
Jetson timing still need a host with Nav2 development packages.

```sh
cd ros2_ws
colcon build --packages-up-to rover_depth_layer rover_autonomy
colcon test --packages-select rover_depth_layer rover_autonomy
colcon test-result --verbose
```
