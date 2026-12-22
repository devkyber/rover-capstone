# Autonomy

The autonomy launch runs standard ROS 2 components and rover-specific nodes
above Layer 0 (drive) and the local estimator. Drive receives autonomy
velocity on `/cmd_vel/nav`. Both `drive.launch.py` profiles run this graph
([09 Simulation](09_simulation.md)).

## What runs

| Layer | Component | Role | Settings |
|---|---|---|---|
| 1 | `slam_toolbox` (online async) | Builds the occupancy map from `/scan_upright` and publishes fitted poses on `/pose` | `rover_autonomy/config/slam.yaml` |
| 1 | `flip_localization` | Publishes `map → odom` from the fitted SLAM poses and can correct it from one scan after landing | [Driving on either face](#driving-on-either-face) |
| 2 | `localization_health` | Reports global localization quality for exploration | [Estimation and field replay](05_estimation.md#global-localization-health) |
| 2 | Nav2 `planner_server` | Smac 2D with a known-space planner for retreat | `nav2.yaml`, [autonomy graph](../ros2_ws/src/rover_autonomy/rover_autonomy/bringup.py) |
| 2 | Nav2 `controller_server` | Omni MPPI scores forward, lateral and turning rollouts for [moving people](#passing-moving-people). With calibrated steering it also scores wheel feasibility. | `limited_mppi.yaml`, `nav2.yaml`, `rover_mppi_critics` |
| 2 | Nav2 `behavior_server`, `bt_navigator` | Recoveries clear remote costmap cells and try a checked backup ([Recoveries](#recoveries)) | `rover_autonomy/behavior_trees/navigate_rover.xml` |
| 2 | `velocity_smoother` | Limits acceleration so the steering servos can keep up | same |
| 2 | `collision_monitor` | Last check on the scan and depth obstacles. Scales the command by predicted time to intersection of the swept footprint. | same |
| 2 | `escape` | Selects navigation or [recovery](#recoveries) velocity, checks fresh observations and publishes the capture-time [moving tracks](#passing-moving-people). | [C++ selector](../ros2_ws/src/rover_autonomy/cpp/recovery_node.cpp) |
| 1 | `scan_upright` | Publishes the scan shared by estimation and navigation in `laser_upright` on `/scan_upright` and holds scans while the rover turns over | `rover_lidar/cpp/scan_upright.cpp` |
| 3 | `depth_obstacles` | D455 depth image → obstacles below the scan plane and drop edges, as point clouds in `base_link` | `rover_autonomy/config/depth.yaml` |
| 3 | Costmaps | Independent LiDAR, D455 observed-floor and retained-object layers | `nav2.yaml` |
| 3 | `people` | Matches NanoDet person boxes to fresh LiDAR returns and publishes `/people/confirmed` in `odom`. See [setup](03_setup.md#packaged-people-detector). | `rover_autonomy/people.py` |
| 4 | `mission_node` | Runs the mission tree and connects it to ROS actions, topics and decision logs | [Mission tree](../ros2_ws/src/rover_autonomy/behavior_trees/mission.xml) |

Velocity chain:

```text
controller / behaviours → /cmd_vel_nav ──────────┐
mission pose controller → /cmd_vel/final_approach ┤
                                                 ↓
escape input selection → velocity_smoother → /cmd_vel_smoothed
                                                 ↓
                                 escape selects tracking or recovery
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
bus fault or expiry of the 5 Hz drive status. It resumes by itself once the
drive has reported ready for `auto_resume_s` (3 s), because with the Station
out of Wi-Fi range nobody may be there to press RESUME. After `auto_resume_max`
(5) automatic resumes in 10 min, or when the pause saw an E-STOP, it waits for
RESUME (`rover_autonomy/mission_recovery.py`).
The command selector outputs zero while its drive status is unavailable and
uses fresh drive and active mission status to forward motion again.
A successful group write reports packet transmission. A severed bus can prevent
the servos receiving the stop. The Station sends an E-STOP release only on an
operator request. Latch continuity across power loss remains unverified.

Both costmaps use the swept tyre footprint in the vehicle's
[`rover.yaml`](../ros2_ws/src/rover_drive/config/rover.yaml). With 200 mm tyres the
LiDAR beam intersects the tread. The hardware driver publishes the original measurements
on `/scan` and the external returns on `/scan_external`. The latter feeds the estimator
and `scan_upright`. The filter uses measured steering during each clockwise
revolution and publishes a masked beam as unknown (NaN). SLAM
builds its static map from returns beyond the tyre sweep. The obstacle layers
and collision monitor also receive closer returns through `/scan_upright`.

### Sensor freshness in the command chain

The selector joins an upright LiDAR sweep to its capture-time transform.
TF and the scan can arrive in either order. The selector retries one
pending sweep without blocking and uses the previous registered sweep
until its capture deadline. Duplicate and reordered scans cannot extend
that deadline. Navigation stops if the registered sweep expires.
Recovery slides, camera re-observation and Nav2 backups require a tighter
age bound and returns around the chassis. Both faces use the same policy.
[Selector timing](../ros2_ws/src/rover_autonomy/cpp/recovery_node.cpp)

The live D455 cloud and floor patch carry the exposure stamp. Depth
publishes those safety products before costmap and diagnostic products
and drops live results that exceed the publish-age budget. A timely
exposure with no obstacle points still publishes an empty cloud. Pose-only
updates can refresh the retained braking guard while the live camera
deadline continues to expire. If the floor stream expires with LiDAR still
fresh, the selector caps the estimated speed at the fastest corner,
including in-place turns. A fresh patch with unknown cells still uses
the normal terrain policy.
[Depth publication](../ros2_ws/src/rover_autonomy/cpp/depth_node.cpp)

Humble's collision monitor discards expired clouds or scans at its
configured `source_timeout`. Its approach polygon brakes for points it can
transform and project. It can issue zero for an intersection at time zero.
The selector enforces the missing-sensor response upstream and the drive
applies its own final-command timeout.
[Monitor settings](../ros2_ws/src/rover_autonomy/config/nav2.yaml),
[Humble source handling](https://github.com/ros-navigation/navigation2/blob/humble/nav2_collision_monitor/src/collision_monitor_node.cpp#L315-L365)

### LiDAR tyre returns

The vehicle uses `calibrated_echo`. `/rover/lidar_status` reports the active
mode and masked beam count. The other modes are used for comparisons.

| Mode | Which measured endpoints are masked |
|---|---|
| `calibrated_echo` (vehicle default) | An endpoint in the optical envelope measured in 64 stationary scans. This reproduces the accepted vehicle behavior. It can also remove an adjacent obstacle inside this envelope. |
| `cad_solid` (experimental) | Only an endpoint inside the steered CAD tyre cylinder, including the lug envelope. No external range margin. |
| `cad_echo` (experimental) | An endpoint inside the calibrated optical envelope whose beam first reaches the physical tyre outline. A measured foreground return or a beam passing alongside the tyre stays visible. |
| `off` | Every measured return is forwarded. |

The CAD modes use each packet's nearest-return bearing and the steering
encoder for that beam time. A missing, faulted or unbracketed wheel angle
preserves the return from that wheel. Both bracketing samples must be within
45 ms, or one sample must match the beam time. Older bags lack the native
bearing within a scan bin. Replay conservatively bounds it by both bin edges
and skips the bin that crosses the revolution boundary. The lug cylinder
represents the tread envelope. Housing shapes, scanner x/y displacement,
tread compression, range bias and angular misalignment still need a vehicle
calibration. See the [wheel dimensions](../ros2_ws/src/rover_drive/config/rover.yaml)
and [scanner settings](../ros2_ws/src/rover_lidar/config/lidar.yaml).

To record the winning packet bearings for a calibration run, start this on
a sourced Humble workstation with access to the rover's ROS topics. Stop
with Ctrl+C. The command creates a timestamped bag in the current directory.

```bash
ros2 bag record -s mcap --storage-preset-profile zstd_fast \
  /scan /rover/lidar_beam_bearings /rover/wheel_states /rover/lidar_status \
  /scan_external /scan_upright /tf /tf_static /odometry/local
```

The driver publishes `/rover/lidar_beam_bearings` only while subscribed,
starting with a complete revolution. Match the raw scan by exact header
stamp, frame and bin index. Its one-row `PointCloud2` has one little-endian
float32 field, `bearing`, in counterclockwise laser-frame radians. Empty
bins contain NaN. Recordings use the same winning bearing as the live CAD
filter. The native clockwise acquisition fraction is
`((angle_offset - bearing) mod 2π) / (2π)`, relative to the scan stamp.
At 1,800 bins and 10 Hz the payload adds 72 kB/s before compression.

The two recorded clips held all 886 translating commands in the experimental
CAD replay. They do not qualify either CAD mode as a default. The accepted
mode's wider envelope has a different failure: in 24 synthetic scans it
removed 6,933 of 8,066 visible post returns. With native packet bearings and
zero injected range error, both CAD modes removed all 10,145 visible tyre
returns and retained all 8,066 post returns. A +15 mm range bias put 102 post
returns and 12,908 of 13,694 foreground challenge returns (1 mm in front of
the tyre) inside the strict CAD cylinder. With −15 mm bias all 10,145 tyre
returns stayed visible. The 15 mm perturbation is on the scale of the
manufacturer's published accuracy at 0.03–2 m. The error distribution on this
mounted sensor is unmeasured. [LDROBOT sensor specification](https://www.ldrobot.com/technology)
and [field replay](d455_replay.md).

Run `python sim/lidar_tyre_trials.py` for the labelled beam comparison.
With the configured Ø200 chassis the sim adapter injects tyre returns and
uses the calibrated filter, feeding `/scan_external` to estimation and
navigation. In the [range model](../ros2_ws/src/rover_sim/rover_sim/tyre_scan.py),
the nearest surface determines each beam's noise. For simulated tyre echoes,
the range error is bounded by the tighter radial or axial allowance between
the CAD tyre and the measured echo envelope. World returns keep their own
noise. With stale steering, generated tyre echoes can remain visible to
navigation. The bound models the stationary echo calibration. The mounted
sensor's error distribution during steering is still unmeasured. The
[scenario fixture](../ros2_ws/src/rover_sim/test/fixtures/sim_fixture.launch.py)
provides the unfiltered and CAD comparisons.

#### Collision-monitor replay on 10 December

The LiDAR driver applies the calibrated cylinder in `chassis_link` using
each beam's measured steering angle. The upright relay then expresses the
surviving beams in the monitor frame on either face. For the recorded Ø200
rig the envelope is 124 mm radially from each axle and 48 mm axially from
the tyre centreline. The stationary calibration used 64 scans. The
parameters and wheel pivots live with the [LiDAR settings](../ros2_ws/src/rover_lidar/config/lidar.yaml)
and [drive geometry](../ros2_ws/src/rover_drive/config/rover.yaml).

The [LiDAR monitor replay](../tools/replay_lidar_monitor.py) pairs raw scan
bins to encoder history available when the scan was assembled. It compares
unfiltered and calibrated scans at the same recorded translation commands,
using the current [Humble approach settings](../ros2_ws/src/rover_autonomy/config/nav2.yaml).

| Clip | Scans / translations | Masked beams | Raw stops | Masked stops / slows | Stop beams outside the envelope | Gap to nearest envelope, min / median / max |
|---|---:|---:|---:|---:|---:|---:|
| `151956_escape` | 397 / 681 | 190,206 | 681 | 13 / 0 | 24 of 24 | 0.59 / 3.39 / 15.21 mm |
| `152110_escape` | 347 / 205 | 171,474 | 205 | 38 / 6 | 3,992 of 3,992 | 0.05 / 121.71 / 190.41 mm |

All 361,680 deleted bins were inside an encoder-supported envelope. Beams
outside the envelope alone reproduced all 51 remaining stops and all six
slowdowns. Of those stops, 49 met the point threshold at the current pose.
The other two reached it on the first predicted step. The six slowdowns
occurred during the corridor backing approach at 0.10 m/s. On three scans,
points 34–39 cm behind the base and on its left intersected the predicted
path. The monitor model reduced speed to 0.050, 0.033 and 0.017 m/s as the
predicted time to contact fell. Counts are monitor decisions on recorded
commands, and stop beams are distinct scan/bin pairs.

As a check on the stationary calibration, the replay samples rays inside the
predicted CAD tyre silhouette before testing the range. Across the four
wheels, the median range beyond the first CAD surface was 0.4–17.1 mm in
one stationary atrium scan and 3.5–17.9 mm in 396 moving scans. In the
corridor it was 2.9–24.0 mm in 123 stationary scans and 2.8–22.6 mm in
222 moving scans. Stationary here means odometry below 0.01 m/s and
0.03 rad/s during the revolution. These residuals measure agreement with CAD.
The stop beams lack a surveyed near-wheel target or a synchronized view that
identifies their source. Zero residual stops therefore remains unverified, as
does discrimination between a real close obstacle and a return inside the
optical envelope. Both clips are upright. See the [source audit](d455_replay.md#repeat-views-of-the-51-lidar-only-holds).

```bash
uv run --offline tools/replay_lidar_monitor.py "$RUN" --output lidar-monitor.json
```

## On the vehicle

`drive.launch.py` starts autonomy with the runtime. Motion begins on a mission command.

The drive's steering calibration supplies the wheel limits for MPPI scoring
and selector projection through `limit_twist`. The collision monitor uses
LiDAR and native D455 obstacle evidence. The [floor policy](#seeing-below-the-scan-plane-d455-depth)
limits translation at measured crests. The [Nav2 configuration](../ros2_ws/src/rover_autonomy/config/nav2.yaml)
owns shared clearances. The recorded 15:11 run's local costmap used the
straight-tyre footprint. The shared clearance settings still need a field trial.
Controller and clearance comparisons use the [scenario fixture](../ros2_ws/src/rover_sim/test/fixtures/sim_fixture.launch.py).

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
In the lab flip runs, the simulator emitted IMU readings in chassis axes.
Applying the real MPU mounting correction to those readings turned the
simulated roll into a pitch in the estimator. The estimator then applied
the configured roll flip, producing a 180° heading error. The simulator
now expresses readings in the configured MPU axes before publishing them.

`scan_upright` uses TF at the scan's capture time to check that the laser
plane is nearly horizontal in odometry and to express its bearings in
`base_link`. It reorders the D800's full sweep and intensities onto the
same grid on both faces, with bearings rounded to the nearest bin.
slam_toolbox caches that grid and the laser's planar offset on first use,
so the mount must keep its planar offset through a flip. The relay holds
scans during TRANSITION or ON_SIDE and through the configured settling
interval, because the scan plane sweeps the floor and ceiling mid-flip.
[Scan relay](../ros2_ws/src/rover_lidar/cpp/scan_upright.cpp)

The local estimator uses the shared upright scan and falls back to wheel and
IMU updates when a scan pair is unavailable or rejected.
[LiDAR velocity](05_estimation.md#lidar-velocity)

On landing, `flip_localization` matches the first timely scan from that relay
against the latest map available at landing. It uses capture-time TF and
a bounded CPU search of occupied cells near the odometry-seeded pose.
Inside a unique, supported basin, it can prefer a smaller correction when
the difference in fit falls within the map's cell quantization uncertainty.
A scan that expires waiting for TF can be replaced within the landing
deadline. The match runs independently of slam_toolbox's travel threshold.
Missing TF or map data, too few returns, a weak fit, or competing poses
leave the previous SLAM solution in use. The node publishes accepted
corrections on `map → odom` and logs the fitted pose or skip reason on
`/rover/decision` with `decider=flip_localization`. The decision counts
received scans, expired scans, scans that waited for capture-time TF and
unsupported fits. A fresh scan with an unsupported fit leaves the window
open for another scan.

With bundled SLAM, `flip_localization` is the sole `map → odom` broadcaster.
It derives the normal correction from slam_toolbox's fitted pose and local
odometry at the same timestamp. After a turnover, the adapter retains the
carried correction through the landing window. A native pose captured after
landing can take over once it agrees with that carried pose at capture time.
The independent scan fit can correct the carried pose within its own search
window. The mission treats native-derived inverted health as poor for that
landing after a rejected handoff, until the adapter accepts a native pose.
Independent landing or map verification evidence still qualifies.
Both production profiles use this adapter. Humble's online mapper applies
the travel filter before accepting the scan and its deserialize service loads a
pose graph from disk. [Humble slam_toolbox source](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp)

The mission waits at most 2.5 s after observing the landing before dispatching
its next map-frame Nav2 goal or using the map pose for precise final approach.
It can proceed sooner once the corrected pose is in TF or the match reports
a skip. An active Nav2 action or an operator can turn the wheels before the
match finishes.
[Matcher](../ros2_ws/src/rover_autonomy/rover_autonomy/flip_match.py) ·
[Mission wait](../ros2_ws/src/rover_autonomy/rover_autonomy/flip_recovery.py)

Once settled inverted, the mission uses
[scan quality and fit evidence](05_estimation.md#inverted-scan-health).
Good localization lets it continue its mission. If localization is poor at
the end of B5's existing wait window, or becomes poor later, it switches to
[RETRACE HOME](#retrace-home).

During a Nav2 leg, brief map-edge lag keeps the current action if scans
are fresh, the correction agrees with the last healthy one, and the base
pose is fresh or its timestamp is limited by that map edge. The grace ends
at the default localization-health loss age. An independently stale base
pose and a scan gap use the shorter mission freshness limit. Precision
approach also uses that shorter limit. For an interruption, the mission
requires two advancing scan and TF observations with a correction
consistent with the pre-gap correction or a confirmed landing match. Each
needs fresh scans and a base pose that is fresh or limited by the map edge.
The map edge may lag up to the same loss age, as under load near 1 Hz map
TF. A lagging edge no longer holds the leg until two edges arrive inside
the shorter freshness limit. The mission then reissues the same goal after
the previous action finishes, without spending a waypoint retry. This has
unit tests only; no vehicle run has measured its effect on the localization
waits in [the stop-cause table](08_plan.md#what-causes-the-stop-and-go-driving). The drive uses the settled face for frame and
sign selection.
[Mission recovery](../ros2_ws/src/rover_autonomy/rover_autonomy/mission_recovery.py)

The D455 registers each current frame using the
capture-time estimator pose, using brackets no longer than 100 ms. A change in
camera orientation clears obstacle persistence. The depth guard evaluates
the measured ground on either face.

## Seeing below the scan plane (D455 depth)

The D800 sees one horizontal slice of the room, roughly 18 cm above the floor
on the 200 mm wheels. The D455 provides metric evidence between the floor and
the top of the vehicle. The [mount and driver setup](03_setup.md#d455-depth-and-mount)
describes the original stereo and RGB-aligned filtered streams.

The native producer uses CUDA for deprojection when available and uses a
shared host path for floor fitting, terrain classification and obstacle
marking. The depth status reports the projection backend, pipeline time
through geometry processing, capture age at the live publish check and
callback time through publication.
[Vehicle timing checks](#vehicle-cpu-budget)

The [D455 replay tool](../tools/replay_d455.py) accepts `--pose map` for
footprint coverage at traced obstacle locations. It composes the recorded
`map → odom → base_link` TF chain using the map correction available at
receipt. Coverage requires an implicated obstacle location and later poses.
Depth memory, obstacle registration and command decisions use odom in
either mode, as they do on the rover.

The stamped native calibration places each return in `base_link`. Axle height
and the capture-time IMU-fused attitude supply a ground reference even when
the D455 sees only an obstacle face. A supported local plane may refine that
reference within the configured height and angle bounds. If that fit fails,
the same bounds apply around the calibrated axle plane. Sparse native returns
close to the axle plane can support individual floor cells even when there is
too little spatial spread to estimate tilt. The floor band combines mounting
and stereo uncertainty. Obstacle relief uses the projected stereo uncertainty
and the configured climb limit.
The chassis can follow a grade and the recorded attitude can carry a static
offset. A return that lies above only one of the gravity and wheel-tangent
reference planes needs a measured vertical span within a small XY column.
Only returns at or above the wheel-tangent floor band can supply that span.
This prevents a reflected return underneath a floor point from manufacturing
an upward step when the IMU carries a pitch offset.
Depth marks then require native observations at matching positions in odometry.

The 4 m × 4 m odometry grid keeps height, count, vertical spread, step to
adjacent cells, grade and roughness at 5 cm resolution. The lower fifth of
the measured returns estimates the surface height. Grade uses the measured
horizontal locations of those returns. Placing sparse grazing rows at voxel
centres would bias the slope. The map follows the rover without moving its
evidence in odometry. An exposure can describe its own shape. To inform a later
view after a cell goes out of sight, its measured height must first agree across
the configured consecutive exposures at the same odometry location.
A coherent measured grade can explain a rise when it
joins the calibrated wheel-height band. A missing ground return supplies no
surface cell and no obstacle. [Elevation grid](../ros2_ws/src/rover_autonomy/cpp/depth_elevation.cpp)

| Product | How autonomy uses it |
|---|---|
| `/depth/obstacles` | Native protrusions and drop lips confirmed on this exposure by repeated observations at compatible odom positions. Used to inspect the full set of current depth marks. |
| `/depth/low_marks` | Diagnostic current below-scan protrusions and confirmed lips. No production costmap accumulates this stream. |
| `/depth/guard` | Current marks and remembered near-field surfaces in the capture-time base frame. The selector uses their near extent to allow for measurement uncertainty along the requested braking trajectory. |
| `/depth/collision` | Current confirmed measurements only, one measured horizontal surface or lip per current cell. Hidden memory never supplies fresh monitor votes. Synthetic `mark_height` remains the monitor cloud coordinate; physical height is evaluated by the classifier. |
| `/depth/objects` | One replaceable odometry snapshot for both grids. Hidden shoes remain obstacles after registration loss and also guide moving inspection. Two unobstructed floor views withdraw shoes. Overhead LiDAR, timeout and footprint passage never prove shoe vacancy. See [retention rules and limits](d455_retained_objects.md). |
| `/depth/drop_lips` | Retained, confirmed lips in odometry with a half-bin allowance toward the upper side. Both costmaps and the velocity selector use this snapshot for wheel clearance. The producer publishes removals with the same snapshot semantics as occupied cells. |
| `/depth/terrain_caution` | Odometry cells of confirmed, crossable ground that is stepped, sloped or rough: neighbouring 5 cm cells more than `caution_step_height` (12 mm) apart, a fitted grade over `caution_grade_deg` (6°) or roughness over `caution_roughness` (8 mm rms). Both costmaps paint them at cost 100 (`terrain_caution` layer), so planners prefer smoother ground but can still cross them. Cells above the hard limits are obstacles or steep instead. |
| `/depth/floor` | Diagnostic points on the measured floor. |
| `/depth/clear` | Diagnostic contiguous native-floor endpoints. Both costmaps use the shared object snapshot instead of ray-clearing a separate depth history. |
| `/depth/floor_support` | Stamped 10 cm ground cells just beyond Min-Z. Several native floor samples establish measured ground (0). Missing data, below-floor crossings that outnumber the floor votes with at least three returns, and unconfirmed protrusions leave a cell unknown (−1). Confirmed protrusions and drop edges mark a hazard (100). A positively observed crest identifies an approach to slow down (50). |

The [configured LiDAR mount](../ros2_ws/src/rover_lidar/config/lidar.yaml)
puts the upright scan plane about 17.7 cm above level ground with the 200 mm
wheels. The producer uses the physical `laser` transform at capture time so
the plane follows the mount on either face. `low_mark_margin` in
[depth.yaml](../ros2_ws/src/rover_autonomy/config/depth.yaml) leaves 2 cm for
depth height and mounting uncertainty. That gives an upright cutoff of about
15.7 cm above level ground. When the scan plane is unavailable, confirmed
drop lips still qualify.

People and furniture visible at scan height are covered by the LiDAR's
self-clearing `obstacle_layer`. The odometry snapshot still carries depth
hazards for both costmaps until observed vacancy. A low
static false positive can block a doorway until contiguous floor rays clear
it. A mark published before motion is recognized can also persist until that
floor is observed.

`climbable_height` is 25 mm and the maximum grade 14°, from the Isaac PhysX
tolerance sweep of 2026-12-11 (`sim/isaac_terrain.py --sweep tolerance`, CAD
rover, production SwerveDrive, friction 0.45 and 0.8):

| Terrain | Crosses | Fails |
|---|---|---|
| Square step, 0.16 m/s | 30 mm on both grips; 35–40 mm on high grip only | 45 mm and above |
| Square step, 0.08 m/s, low grip | — | 30 mm and above |
| Ramp (pitch) | 26° on both grips (18° with margin) | 30° slides back on low grip |
| Side slope (roll) | 25°, sideways drift ≤ 0.12 m | not reached |
| Step under one side | 40 mm | 55 mm |
| Scattered box rocks | 25 mm fields; one of two 40 mm fields | 55 mm fields |

The rover slows near obstacles, so the slow-approach result sets the step
limit at 25 mm, and 14° leaves margin below the 18° climbed on both grips
for depth fitting error. Rigid contact, approximate mass, tyre friction and
motor effort: these numbers are a simulation envelope, not a qualification
of the real vehicle. Between the caution thresholds and these
limits the cost is graded rather than blocking: the rover may drive over a
low board or up a gentle ramp when that is the better route. The layer is
held outside the production costmap pending qualification. In real D455 floor
captures, the roughness test flagged 57 % of flat-floor cells, and no single
threshold set both stayed under 1 % on that floor and caught an 18 mm board
edge and an 8° ramp. Cleaner returns into the height fit come before tuning. Confirm both on 1–6 cm boards and ramps
with the actual load, wheel traction and approach angle. The stereo noise band
still limits detection of thin cables and shallow sills. A drop can be found
where measured upper ground ends across adjacent bearings and a recessed face
has lower-floor support or reaches twice the configured minimum drop depth
across three adjoining bearings. When upper ground along the bearing is hidden,
a fitted upper plane and dense ray crossings from a measured deep face also
qualify. The nearest supported crossings estimate the lip on that plane.
These cues can fit within one wheel track. The same
upper lip must recur at a consistent 3-D position in odometry within the recent
capture window. Intervening exposures with missing lip
returns add no evidence. A camera stream gap resets confirmation. A measured
descending shoulder ending in occlusion, or an edge with a visible face but no established bottom, can
slow a command crossing the measured upper edge. Missing returns, an isolated
below-plane reflection or a hidden edge without a visible deep face can leave
the track unknown. A complex reflection can imitate three-dimensional structure;
the archived clips contain no surveyed drop to measure that false-alarm rate.
To withdraw a retained lip, two consecutive captures must each measure a
continuous traversable surface at the lip and across its originally recessed
side. Repeated observations of the upper surface alone preserve the mark.
The global costmap paints a lethal band around retained lips for the whole
swept-tyre radius. The local costmap adds just the excess tyre sweep beyond
its checked footprint. Both layers run after ordinary inflation. This clearance
ends when the lip leaves odometry memory. The selector brakes translation
into the tyre sweep and holds in-place turns within it. Translating away is
allowed by the lip check.
Rigidity, grip and load capacity require physical trials.
The [depth configuration](../ros2_ws/src/rover_autonomy/config/depth.yaml) owns
the mount, tolerances and measurement limits.

The selector allows motion over an unobserved or glossy floor. A native crest
in the commanded path limits translation until its hidden side becomes visible.
The scenario fixture's `require_floor_support` setting applies the same crawl speed
to other unknown ground. Confirmed objects in Nav2 guide route selection from
a distance. In the near field the guard scales the requested twist using measured
clearance, observation age and the configured braking deceleration. The
guard uses the collision monitor's swept tyre footprint even for zero-yaw
commands, since tyre steering can lag the command. With the
steering geometry available, the selector also checks each wheel's stopping
arc against confirmed guard points and current hazard cells during navigation
and recovery. The check encloses the steering offset at any angle. A current
hazard patch also checks braking distance if the guard message arrives late.
During a camera gap, fresh local odometry reprojects registered near-field
marks for the braking guard. Registration loss keeps the last confirmed
position in both planning snapshots and moving inspection. It supplies no
fresh collision-monitor measurement. Floor support and collision-monitor
measurements still require a camera capture. See the
[registration policy and its limits](d455_retained_objects.md#vacancy-and-registration).
The depth selector permits a command that increases clearance. The downstream
Humble collision monitor can still hold a reverse command when enough returns
already lie inside its approach polygon.

Humble's collision monitor reads the approach polygon from
`/rover/collision_footprint`. The selector publishes the rectangle enclosing
both the configured swept tyres and the padded local-costmap footprint in
`base_link`. Escape uses that same rectangle.
[Humble polygon setup](https://github.com/ros-navigation/navigation2/blob/humble/nav2_collision_monitor/src/polygon.cpp#L291-L301).

Both Nav2 costmaps track unknown space. Their depth floor-ray layer keeps
footprint clearing off. A separate occupancy-only plugin withdraws its own
obstacle cost when the object leaves. Nav2 recomposes that cell using the
other layers. LiDAR can supply free space at scan height. Check
`/depth/floor_support` for current camera evidence about the ground.
See [motion evidence, retention limits and walking-person trials](d455_retained_objects.md).

### Native depth producer

Vehicle and simulation bringup run the C++ `depth_obstacles` executable.
The D455 publishes native Z16 and its CameraInfo on the depth stream. RGB
has its own exposure stamps and feeds Station video, person detection and
recording. Station's 3-D view uses the native producer's sampled points.
The production camera profile omits the aligned depth stream and the
spatial, temporal and hole-filling filters. The RealSense driver applies
those filters and does alignment before publishing the original depth
image when alignment is enabled. [Drive launch](../ros2_ws/src/rover_drive/launch/drive.launch.py),
[RealSense 4.59.2 frame callback](https://github.com/realsenseai/realsense-ros/blob/4.59.2/realsense2_camera/src/base_realsense_node.cpp#L512-L631)

The producer takes images with best-effort, keep-last-one QoS. It selects
the newest exposure with matching native CameraInfo and exact capture-time
TF, keeping up to two candidates so a late transform can make the previous
exposure usable. The TF listener runs on its own executor. Lookups return
immediately and the 20 Hz maintenance timer retries pending exposures.
The producer preserves the exposure stamp and rejects duplicates, stale
input and results that expire before publication. A flip changes the
capture-time transforms while Layer 0 continues to own wheel motion.

CUDA builds include the Orin `sm_87` projection kernel. If CUDA is unavailable
or projection fails, the producer projects that capture and later captures on
the CPU. The floor fit and elevation mask already reside on the host, so the
shared host classifier also avoids uploading every projected point and its
mask again. Confirmation and retention run on the host. The selector's braking
cloud includes cell extent, while the collision monitor uses the closest
measured witness for each registered cell.
[C++ node](../ros2_ws/src/rover_autonomy/cpp/depth_node.cpp),
[native pipeline](../ros2_ws/src/rover_autonomy/cpp/depth_pipeline.cpp),
[measurement settings](../ros2_ws/src/rover_autonomy/config/depth.yaml)

The Python implementation is installed as `depth_obstacles_reference` and
continues to supply the offline reference. The native test takes a built
`depth_equivalence` executable and raw clips with their run's pose recordings.
Use `--backend cuda` to require GPU execution on a supported build. The
command gate scores the native floor patch, guard, lip and collision clouds
on the same recorded commands as the Python replay.

```bash
uv run --offline ros2_ws/src/rover_autonomy/test/check_depth_equivalence.py \
  --cpp ros2_ws/build/rover_autonomy/depth_equivalence \
  --run /path/to/vehicle_runs/20261210-151147_boot --command-gate
```

[Recorded comparisons and target checks](08_plan.md#native-d455-verification)

## Passing moving people

`escape` publishes [capture-time LiDAR tracks](05_estimation.md#moving-lidar-clusters)
on `/people/tracks`. `PeopleCritic` advances each fresh track to controller time,
then compares its forecast with each Omni rollout at matching future steps.
Planning and trajectory following continue during an encounter. The controller
can ease its forward speed and sidestep while maintaining progress. It favors
passing behind crossing people and keeping right in parallel and head-on passes.
The steering and obstacle critics still score the same rollouts.

The [critic settings](../ros2_ws/src/rover_mppi_critics/src/people_cost.hpp)
set the nominal comfort margin and a steeper penalty inside the minimum margin.
These soft costs measure clearance from a circle enclosing the padded costmap
footprint to the observed cluster radius. Capture-time RGB and LiDAR agreement
widens the comfort margin and increases the cost of a matched moving track.
The people node queues recent serialized images and checks capture stamps before
decoding pixels. It waits for nearby LiDAR and capture-time transforms, runs at
the lower of the node's rate and its selected backend's cap. It cancels the
timer when the queue empties. DDS still delivers the camera stream. For an
image with no person boxes it publishes empty evidence and skips projecting the
scan. [Backend selection](03_setup.md#packaged-people-detector)
Parked people and untracked or occluded walkers are handled by measured LiDAR
and depth occupancy. If the available space cannot fit a sidestep or
the forecast is wrong, measured obstacle costs and the collision monitor can
still slow or stop the rover. The selector continues to hold on stale scans.
Layer 0 and teleop operate independently.

The CPU critic ranks movers by their closest predicted approach and scores up to
three within the [tracker's horizon](05_estimation.md#moving-lidar-clusters).
It skips an empty or expired snapshot and returns zero for samples beyond the
comfort range. `/controller_server/people_critic_stats` gives per-evaluation
elapsed time, track count and mean and maximum cost when subscribed. At the
default single optimizer iteration this is one sample per controller cycle,
with extra samples if Humble retries a failed optimization. Humble bringup,
Jetson timing and walking-actor behavior remain to be verified.

### Integrated motion evidence

The before-change `pkg2/kA` Lab 7 run reached `DONE` with 99.0% coverage,
1.7 cm home error and zero reported contacts. Its contact-free verdict was
inconclusive under the old `ground truth gap` check. The simulator measured
19.4% stationary time during scored motion and reported 3,633 hard-deceleration
events. Its world loaded two walking people, consistent with the scorecard's
7.9 cm minimum footprint-to-person gap. The launch trace covers 933 s.

| Stage | Observed in the Lab 7 launch trace |
|---|---|
| MPPI and smoother | 10 missed 10 Hz controller deadlines. The trace has no raw or smoothed velocity samples. The smoother allowed high routine deceleration and zeroed small components independently. |
| Escape selector | 38 wedged slide attempts spanned 146.7 s (15.7%). It reported eight scan holds and two footprint holds. The old timer accumulated demand while the base was moving, so a transient dip could trigger a slide. |
| Collision monitor | 169 fixed-square slowdown entries accounted for 98.3% of its 172 logged intervention entries and 126.3 s (13.5%). Three approach entries spanned 3.0 s (0.3%). The configured slowdown could apply while travelling parallel to an obstacle. |
| People critic and localization | No per-iteration people scores or speed-limit messages survive in these results. Two localization-loss suspensions were followed by new Nav2 goals about 3.1 s later in each case. |
| Mission and recovery trees | 31 controller goal cancellations, seven of them following recorded frontier drops. Five controller progress failures, four backups totalling 13.2 s (1.4%) and zero generic waits. Other lab and warehouse runs logged the generic wait. |
| Final approach | 6.8 s from entry to tolerance confirmation (0.7%). That bounds the phase, including motion and settling. |

The percentages use elapsed trial time or the specified log-event denominator.
Stages can overlap. The archived files contain scorecards and launch logs, so
per-stage shares of physical stopped time and braking remain unknown. Future
bags record the command stages, `/speed_limit` and the people critic statistics.
[Recorder topics](../ros2_ws/src/rover_drive/rover_drive/recording_topics.py)

Simulator braking uses a 200 ms source-timestamp window. The metric counts one
episode when planar speed drops at more than 0.3 m/s² across that window for at
least 60 ms. It rearms at or below 0.15 m/s². This requires over 0.06 m/s of net loss, compared with
0.006 m/s between old nominal 50 Hz samples. Short command ripple, tyre-angle
transients and scheduling jitter can inflate the old single-step count. The
new count and the old count use different definitions. The scorer reports
observed motion coverage and missed interval duration, and reports stop time
both inclusive of and outside observed goal settling. In-place rotation counts
as movement. Ground truth measures the smallest footprint-to-person gap at
physics ticks and reports the interval minimum through `/sim/status`. Worlds
without actors yield a null clearance. Clearance is sampled and can miss a
closer pass between physics ticks.
[Scoring constants](../ros2_ws/src/rover_sim/rover_sim/trial_evidence.py)

At startup the runner checks that Nav2 has activated all managed nodes, the
drive and mission are ready, and the map, home and independent observations
are available. Warehouse 41 twice had a valid SLAM grid and no `map` TF in
planner activation. The flip-localization adapter can now initialize from
SLAM's repeated native transform after it has received a real occupancy grid,
covering the race where DDS discovery misses the one-shot pose at standstill.
The native transform travels on a private topic. The adapter still owns public
`map → odom`, with timestamped SLAM poses and the landing match providing later
corrections. The runner reports which startup prerequisites are missing and
keeps the one bounded restart. Truth uses one second of reliable history, tracks
published timestamps separately from delivery delay, and requires fresh endpoint
truth and the same independent contact counter. A genuine source gap or missing
endpoint evidence still gives an inconclusive verdict.
[SLAM adapter](../ros2_ws/src/rover_autonomy/rover_autonomy/flip_localization_node.py),
[scenario harness](../ros2_ws/src/rover_sim/rover_sim/scenario.py)

### Stops at uncertain static obstacles

Unobserved floor can already be crawled under the [depth policy](#seeing-below-the-scan-plane-d455-depth).
A retained D455 mark still blocks a path until Nav2 finds a way around it or
the existing re-observation recovery can get a clear view. That recovery waits
for a stalled rover and can stand still to collect fresh frames. A drop lip,
confirmed obstacle or failed clearance check can still stop motion. The Nav2
recovery tree follows a failed path with clearing or a checked backup.

## Missions

### Goal and path integrity

The [mission dispatch guard](../ros2_ws/src/rover_autonomy/rover_autonomy/goal_integrity.py)
requires a fresh global costmap in the mission frame. A distant destination
uses a connected in-map intermediate with the standing radius inside the
grid. Reaching it continues the original waypoint; it does not count as
arrival. Without an eligible intermediate, dispatch immediately seeks a
reachable reobservation pose on fresh observed floor, including after the
first leg. If fresh geometry exhausts both choices, GOTO fails immediately
and HOME starts breadcrumb retrace immediately. Missing data or an unavailable
action server still uses the existing bounded dispatch recovery.
This does not establish that a route beyond the current map exists.

The [checked Smac plugin](../ros2_ws/src/rover_autonomy/cpp/checked_smac_planner.cpp)
checks start and goal bounds under the costmap mutex across planning, then
checks the returned frame, every path point and endpoint. Both Nav2 trees
retain the exact requested goal through each asynchronous replan. Their
[path guard](../ros2_ws/src/rover_autonomy/cpp/goal_integrity_bt.cpp)
checks that identity and live bounds before each FollowPath tick. The planner's
`GridBased/get_goal_bounds` service returns bounds under its costmap mutex;
the guard requests them at 10 Hz and accepts a response only within 0.5 s of
its request. This bounds resize detection latency; it does not lock a remote
controller against concurrent resizing. Missing bounds halt the entire Nav2
subtree outside recovery, without clearing or backing up. An invalid path
explicitly halts its controller child while replanning continues. An old grid
publication alone does not cancel the mission; only usable geometry confirming
the goal is outside does. Endpoint allowance uses the planner tolerance plus
half a cell diagonal for quantization. Settings live in
[nav2.yaml](../ros2_ws/src/rover_autonomy/config/nav2.yaml).

Nav2 success alone cannot credit GOTO or HOME. The mission checks
fresh, advancing pose samples settled at the original waypoint, including its
heading when requested. It refines within the final approach region or replans
and counts failures outside it. Retrace HOME checks the original odometry
breadcrumb with fresh odometry samples. Within the final approach region it
refines that original pose using odometry and fresh scans; a heading-only
error turns in place. Outside that region it retries a driven-path alternative.
Every alternative retains the original HOME endpoint. Arrival tolerances and
settle duration belong to
[ApproachConfig](../ros2_ws/src/rover_autonomy/rover_autonomy/final_approach.py).

Cancel invalidates the mission sequence and retry timer and addresses pending
actions by UUID before their acceptance callback arrives. A late acceptance
is cancelled again and its result cannot finish or restart the mission.
Already transmitted DDS requests cannot be retracted. Action UUIDs,
dispatch bounds, cancellation acknowledgements and terminal results are
recorded in mission decisions. Missing results are queried by their original
UUID before a replacement is allowed. Stranded GetResult requests are renewed
so a restarted server can answer. An explicit UNKNOWN reply releases the dead
UUID as an aborted action, while late callbacks remain invalidated. A transport
error does not establish that the UUID is unknown. If cancellation has no
conclusive reply by the
[action deadline](../ros2_ws/src/rover_autonomy/rover_autonomy/mission_node.py),
the mission explicitly fails and retains the unresolved UUID; a timeout never
authorizes a replacement of a possibly live action. The
[Humble regression](../ros2_ws/src/rover_autonomy/test/goal_integrity_humble.cpp)
covers the recorded 12 December index alias, four grid edges, replans and
resizes. The [S3 qualification runner](../ros2_ws/src/rover_autonomy/qualification/README.md)
also runs Astra's linked acceptance file and earlier mission reviews in the
Humble package tests. Host checks do not qualify vehicle motion.

The Station's MAP panel (or any node) sends JSON on `/rover/mission/command`:

| Mission | What the rover does | Ends |
|---|---|---|
| `explore` | Selects a reachable observation pose using visible unknown area, travel cost and a short tour of frontier clusters | Returns home when frontiers are exhausted, repeated visits yield little new map area, or the battery budget is needed for the return |
| `goto` x, y | One Nav2 goal in the map frame, facing the direction of travel | Goal reached (`DONE`) or 3 failed tries |
| `patrol` points, loop | Waypoints in order, optionally forever | Last waypoint (no loop) or CANCEL |
| `home` | Back to the pose where the mission manager first saw `map → base_link` (the start) | `DONE` |
| `pause` / `resume` / `cancel` | Cancel the Nav2 goal and keep / continue / forget the mission | |

Station, the mission manager and the recovery selector use the same coordinate checks. GOTO needs finite x, y and an optional finite yaw. PATROL keeps valid coordinate pairs in order. A command without a usable destination leaves a paused or canceled mission on hold.

The [mission tree](../ros2_ws/src/rover_autonomy/behavior_trees/mission.xml) runs
in-process on BehaviorTree.CPP v3, the version used by Nav2 Humble. It checks
drive readiness and battery return before choosing retrace, the B3 localization
retreat, navigation recovery with B5 landing evidence, B1 precision handoff,
or the active mission leg. Its named leaves call
the [mission policy](../ros2_ws/src/rover_autonomy/rover_autonomy/mission_policy.py)
for pose and budget checks, retries and goal selection. Nav2's navigation tree
still plans and controls each map-frame leg. The mission ticks at 2 Hz.
Operator commands, drive reports, E-STOP and the precision timer tick their
own branches in their existing callbacks. Action results arrive asynchronously.

- **E-STOP** (`/rover/estop`) cancels the Nav2 goal and pauses the mission.
  It does not resume by itself: the operator presses RESUME after release.
- **Drive dropout** (bus fault, steering feedback fault, the 5 Hz drive
  status late by more than 1 s) pauses the mission like an E-STOP, but
  resumes it after the drive has been ready for 3 s; see the drive paragraph
  above for the limits. An operator PAUSE also stays paused.
- **Node crash:** the autonomy launch respawns every node except
  `slam_toolbox` after 2 s. The Nav2 lifecycle manager waits up to 20 s for a
  respawned server and starts the stack again (the goal in progress is
  aborted, and the mission sends it again). A goal Nav2 aborts within 3 s
  of being sent is not counted as a try or a failed frontier; the next goal
  waits 1, 2, 4, then 8 s. After 30 s of such failures they count again, so
  a goal Nav2 can never accept still fails. Without this the mission used
  its three tries for home within 1 s while the controller restarted. The mission manager writes
  `~/.ros/rover_mission_checkpoint.json` when its mission changes and every
  30 s; a respawned mission manager of the same launch (`launch_id`) reloads
  home, the mission, its progress, the frontier blacklist and the counters,
  and continues once the drive is ready. A checkpoint from an earlier launch
  or older than 10 min is ignored. A full stack restart on the same host boot
  uses a separate HOME session below. An isolated `slam_toolbox` crash still
  ends the live mission; its new map frame needs that restoration handshake.
  Drive and safety (Layer 0) are in their own launch and need none of this.
- **Operator takeover:** any stick input reaches `drive_node` as
  `/cmd_vel/teleop` and wins over Nav2 for 1 s after the last non-zero input.
  The Station publishes only non-zero sticks and the first zero after them,
  so an open but idle Station does not block autonomy.
- **Low battery.** During an active mission, a fresh pack-average voltage below the configured per-cell threshold or a reported low charge requests a return. The manager accounts for sensor age and report silence. It records the return after accepting a known home and ready drive. If home is still unknown, a subsequent fresh low reading is checked again.
- **Critical battery.** If the loaded cell voltage still falls below 3.3 V
  for 5 s, the drive node (Layer 0, `rover_drive/battery_guard.py`) ignores
  autonomy commands and reports `battery_critical`. The mission pauses and
  does not resume by itself, so the operator drives the rover to a charger
  by teleop. The cut-off clears after 10 s at 3.5 V per cell or more (charged
  or swapped pack). Both holds need an unbroken series of fresh readings: a gap
  over 1 s or a stale INA226 reading restarts them. A missing battery report never trips it.
  The Station shows BATTERY CUT-OFF while the latch holds, whatever the latest voltage. The 3.3 V level
  protects the LiPo; the pack's own BMS or ESC protection, below it, is not
  characterised.
- **No progress:** a goal that moves the rover less than 0.15 m in 40 s is
  cancelled. In exploration its frontier is set aside for 90 s (a person or
  a door may have blocked it) and retried; after a second failure it is
  given up, and the completion report counts it as unreachable.
- **Point retries:** after a counted waypoint failure, GOTO, HOME and PATROL
  can make one short move to face the target from a different position on
  observed floor before retrying the original pose. The viewpoint must fit
  the swept footprint and be reachable in a fresh global costmap aligned
  with SLAM. The move uses the KnownSpace tree with no Nav2 backup and goes
  through normal command safety. If the map cannot support a move, retry
  the requested pose directly. A viewpoint arrival never advances the
  mission waypoint. The point retry limit still applies to the requested pose.
- **Honest endings:** GOTO and HOME end in FAILED, not DONE, after three
  failed tries; a patrol fails when a whole loop reaches no waypoint.

Mission decisions on `/rover/decision` retain the
`rover_interfaces/Decision` contract. The JSON inputs carry `bt_node` with the
leaf's name alongside its evidence, such as a low battery reading or a
waypoint's terminal status. The Station's mode-based decider IDs stay stable.
`/rover/mission_status` (JSON, 2 Hz) feeds the Station.

### Localization during exploration

During upright exploration with bundled SLAM, the mission reads the
[health report](05_estimation.md#global-localization-health). In **degraded**, it sends a positive Nav2
controller speed limit and prefers eligible frontiers with more observed
free space around the standing pose. This covers brief map lag while the
Nav2 leg stays active. The grace also applies to return legs. The B3 speed
limit is scoped to upright exploration, and Nav2 and command safety still
apply their own input freshness limits on all legs. Budget, costmap and goal
hysteresis checks still apply. The limit affects translation on RPP, and
MPPI also scales its angular bound. Recovery and pure heading turns have
their existing controller-specific limits.

In **lost**, including a missing or stale health report, the mission drains
the active frontier action and stops issuing frontiers. It remembers one
recent healthy standing pose with observed ground around it. Once the inputs
report healthy evidence and the current pose is fresh, it can attempt one
short, slow retreat to that pose. Both endpoint neighborhoods must still be
observed free. The retreat tree uses the live Nav2 costmap and a planner
configured to reject unknown cells. A planner or controller failure ends
the attempt. The mission cancels the retreat if healthy evidence disappears
or the attempt times out. With no eligible anchor or route, the mission waits
for the health state to clear. The retreat is a navigation attempt in the
current map frame, so an incorrect global pose can still prevent reaching
the physical area. The [exploration localization policy](../ros2_ws/src/rover_autonomy/rover_autonomy/exploration_localization.py)
owns the mission speed and retreat bounds.

The speed limit clears when exploration returns to normal or another
mission takes over. The mission responds to the health signal through Nav2.
The monitor runs on the CPU. The inverted scan statistics use capture-time
TF without waiting for missing transforms.
The second planner shares the global costmap and plans only during retreat.
Controller response, planner cancellation and added CPU load are unmeasured on the Jetson.

### Retrace home

The mission records timestamped positions from home and thins them into a
polyline that preserves corners. Wheel-write reports, E-STOP and the
turnover state keep stationary odometry drift out of the driven trail.
The mission stores map poses when localization is healthy and keeps the
corresponding continuous odometry. During degraded localization it records
the route in odometry. A later map fit anchors the odometry-only suffix.

After the landing evidence window, the `BeginRetraceHome` leaf selects retrace
if inverted localization is still poor. The monitor compares expected floor
intersections with measured ranges when the inverted scan is nearly level.
Height agreement alone is weak evidence at that angle. An accepted landing
match or a recent native SLAM fit with usable covariance can establish
localization. Between native keyframes the SLAM adapter runs the bounded
scan-to-map matcher on fresh inverted scans at most once per second. A
distinct match close to the current estimate refreshes health and the travel
anchor without publishing a second correction. Poor scan geometry, an
ambiguous fit, stale TF or a map jump can still send the mission to retrace.
HOME can also fall back to the driven trail on either face after map-based
waypoint retries are exhausted. The tree ends any precise final approach
and drains the current Nav2 action before sending a continuous `FollowPath`
goal in `odom`, newest breadcrumbs first. The path starts at the driven
trail within its rejoin bound. Nav2's local costmap and the collision
monitor still check the approach to the trail and the return itself.
The mission tracks progress against recent breadcrumbs for retries and
re-anchoring. Sustained recovery during a retrace from exploration, GOTO or
patrol drains the path action, re-anchors the travelled suffix and resumes
the interrupted mission. Explicit HOME and battery return stay on the
retrace through arrival. Operator cancellation and E-STOP retain priority.

A failed breadcrumb path is not sent again from the same place. The next
attempt steps off the blocked start 0.30 m to the left, then to the right.
Each lateral route rejoins the driven path within 1 m. Then the mission backs
off 0.30 m against the path's first direction before following it, and then
joins the next older breadcrumb. A variant that failed becomes available again
once the rover has moved 0.10 m or turned 15 degrees from where it failed.
The return fails when no variant is left at the current pose, or after 10
attempts. The Nav2 controller and collision monitor still check every route.
These alternatives have only unit tests and have not yet run on the vehicle.

Odometry drift still accumulates over long returns and proximity to home is
judged in odometry while localization is poor. Missing route history, a
position gap, or every retrace alternative failing at one place can end a
retrace. The mission checkpoint preserves the committed breadcrumbs, the latest
driven suffix and retrace retry history across mission-node restarts within
the same launch. Restored action UUIDs are reconciled before another path is
sent. An older checkpoint without a restorable trail retains its original
HOME as a map-navigation target; this requires usable map localization and
does not reconstruct an odometry route. An odometry position gap cannot reuse
that route without the session restoration below. A manually loaded saved-map
home must have been visited in the current launch before retracing. The
[breadcrumb implementation](../ros2_ws/src/rover_autonomy/rover_autonomy/breadcrumbs.py)
owns the distance and recovery bounds.

Retrace bypasses global planning. Inscribed costs on the local path or
returns inside the collision polygon can still prevent progress.
`inverted_short_range` indicates weak localization evidence and selects
the odometry route. It does not represent a collision or a controller
failure. The [run G evidence](08_plan.md#vehicle-step-g-flip-and-retrace)
shows both local occupancy and a collision-monitor intervention.

### HOME across a stack restart

[mission_home.py](../ros2_ws/src/rover_autonomy/rover_autonomy/mission_home.py)
owns a separate, per-domain session under `maps_dir`. It serializes the SLAM
graph and a bounded occupancy crop asynchronously during normal operation;
an atomic trail record advances between graph saves. An ambiguous first scan
fit does not prevent saving HOME and its graph; registration is retried on
restore. Restoring on the same
host boot retains the original HOME, matches a live scan near the last saved
pose, loads the graph, then confirms fresh SLAM and odometry observations.
The saved trail is transformed into the restarted estimator's odom frame.
A HOME command received during loading is retained until restoration finishes.

If the saved state and current wheel reports show the rover parked, the graph
loads immediately at its saved pose for odometry retrace, without waiting for
a scan fit. E-STOP retains parked state even though drive readiness expires;
an explicit moving-wheel report takes precedence.
This assumes the rover was not moved while the stack was down. It does not
establish map localization: independent scan confirmation continues while
retracing, and normal localization policy resumes once the fit agrees with
the live map pose. Every return still passes through the local costmap and
collision monitor. Missing, corrupt or unconfirmed state never silently
changes HOME to the restart location. An absent valid trail can prevent a
degraded return; motion since the last completed write is not recoverable.
A hardware reboot expires this session record without blocking new missions.
Physical displacement during
shutdown, G2's 10 cm and G4's 30 cm arrival bounds still require qualification;
these are not vehicle results.
HOME uses `ApproachConfig.home_xy_tolerance_m` for its final controller and
settled arrival check, including odometry retrace. Point missions retain
their own configured tolerance. This enforces G2's software arrival threshold;
it does not bound localization error or establish the physical arrival error.

### Frontier viewpoints and visit order

The default `frontier_selection:=cluster_tour` groups adjoining frontier cells.
For a long frontier it tries several separated locations, choosing observation poses on
connected, already mapped free ground. The circumscribed footprint must fit at the
viewpoint through the turn to face the unknown patch. Launch derives this radius
from the configured footprint, padding and approach guard. Nav2 plans to the
pose with the known-space planner and reports arrival after meeting its position
and heading tolerances. This avoids planning a shorter route through unknown
cells to reach an already mapped viewpoint. The Nav2 recovery tree still applies.

Each cluster proposes its best view by visible unknown area per metre of approach
on the observed grid. An exact open travelling-salesperson search orders up to six
clusters. Starting at a particular view can lengthen the tour. The selector charges
those extra metres to that view when ranking the first stop. Only the first goal
is dispatched, so the next choice can use what was just observed. Its decision
records the predicted area, approach distance, tour distance and ordered poses.
The [selector](../ros2_ws/src/rover_autonomy/rover_autonomy/frontier_tour.py) owns
the shortlist and scoring parameters.

SLAM defines which floor has been observed and how much new area a view might
reveal. For the cluster tour, a fresh full global costmap on the same grid can
also mark a previously free cell lethal. The mission uses this positive obstacle
evidence to check turning space at the viewpoint and to reprice routes. A
cell in Nav2's inscribed inflation band is also ineligible as an exact
viewpoint. The route graph inflates the physical obstacle cells once.
KnownSpace keeps its bounded planning time and can explore more of the
known grid before reaching its iteration limit
([launch settings](../ros2_ws/src/rover_autonomy/rover_autonomy/bringup.py)).
A temporary obstruction releases an affected goal without consuming a retry.
With unresolved views, the mission tries a bounded sequence of reachable
standing poses on observed floor while new observations arrive. These moves
do not count as frontier visits. Exhausted poses permit return only after
fresh costmaps establish persistent route loss; transient blockage remains
part of EXPLORE even without an active goal. It reports unresolved views
when returning. Stale
or differently aligned costmaps leave viewpoint selection on the SLAM grid.
Nav2 and Collision Monitor continue checking commanded motion. [Map compatibility
and route checks](../ros2_ws/src/rover_autonomy/rover_autonomy/frontier_costmap.py)

Each candidate needs enough range for the approach and return. The mission
manager measures four-connected paths across observed free space with clearance
from mapped walls. A goal joins those paths only within 0.25 m, but the
rover's own position and home, where the rover once stood, may join across
the wall clearance plus two cells, along known free cells (exact grid
traversal; a corner crossing needs both side cells), because a rover beside a
wall stands inside that clearance band. If SLAM leaves unknown cells under
either of those physically occupied poses, the budget can also join to
observed ground within 0.25 m. That connector rejects occupied cells and
any second unknown patch. Staging a frontier requires the full observed
footprint and a cell on the rover's clearance-connected route graph. A fresh
Nav2 path with matching endpoints can supply a
missing approach distance. When SLAM temporarily disconnects an area the
rover has already traversed, the estimated return length grows by the distance
driven since the last mapped connection. A pose discontinuity invalidates
that estimate. Nav2 still plans the actual return. A missing battery report
leaves the range estimate unavailable.

The range model uses fresh SoC when reported, or loaded cell voltage above
the existing low-voltage threshold. The December vehicle bag contains voltage
and cumulative mAh. It does not establish a full-pack discharge curve. The
range coefficients are provisional and the route margin allows for detours.
The `return_budget` status field records the source, available metres, and
home-path estimate. The mission checks its active goal as the pack discharges.
If the active approach loses its route estimate, the mission considers another
viewpoint while the home reserve is known. It records whether the frontier was
released for clearance, connectivity or budget.
The current rover pose and recorded home can join observed free ground across
an initial blind patch within the swept footprint radius. This allowance
accounts for the masked LiDAR returns around the chassis. The connector still
rejects occupied cells and an unknown gap after reaching observed ground.
The default coefficients and the map-gain window are in
[the exploration policy](../ros2_ws/src/rover_autonomy/rover_autonomy/explore_budget.py).

Low gain requires an updated map, a plateau in reachable mapped area and a
completed or failed visit near every remaining candidate. The mission also
estimates the union of unknown cells visible from those viewpoints within
2 m. Observed walls occlude the view. Space outside the current map counts
as unknown, and overlapping views count once. Over 1 m² of possible new area
keeps the normal retries available. Unknown cells may hide further walls, so
the estimate is potential visible area. A newly discovered doorway still gets
an attempt. The [visibility calculation](../ros2_ws/src/rover_autonomy/rover_autonomy/frontier_gain.py)
defines the defaults. The decision log distinguishes low gain,
unreachable frontiers and insufficient battery range. None certifies 100%
coverage of the physical site.

During exploration the progress watchdog accepts a reduction in remaining
path length around a corner when local odometry confirms movement. It checks
the path stamp, frame and goal endpoints. A new path for a stationary rover
does not extend the deadline. Straight-line progress can still be used when
the planner has no matching path. The cluster tour keeps a dispatched viewpoint
while its standing footprint, connected approach, progress and range remain
valid. Nav2 can replan to that pose as the map updates. The next tour choice
uses the observations from the completed leg, without resetting a viable leg
as its cluster moves on the grid. A retry cooldown applies if another goal
provides useful work in the meantime. With no eligible next goal, exploration
reobserves while moving, then returns when those approaches are exhausted
and route loss persists through the policy's blockage grace. The policy
compares SLAM routes with the live costmap before consuming results; this
evidence survives startup, resume, cancellation and exhausted viewpoints.
When no other viewpoint remains, it continues or immediately replans the
checked approach while fresh costmaps confirm persistence or vacancy.
Repeated ticks on one old sample cannot establish persistence. Planner,
collision, battery and progress checks still apply. This preserves navigation
requests without guaranteeing physical motion through an obstructed passage.
The
[mission policy](../ros2_ws/src/rover_autonomy/rover_autonomy/mission_policy.py)
owns the observation limit and blockage grace. Terminal callbacks run the next tree selection
immediately for intermediate and retrace legs. Retrace progress uses odometry
and the mission stall deadline even when map localization is unavailable;
unresolved cancellation reaches FAILED while retaining UUID ownership. These
retrace checkpoints retain the return cursor and rejoin its recent trail
using fresh odometry, subject to the existing breadcrumb gap limit. The
timelines have host coverage; Humble scheduling and vehicle motion remain
unqualified.

Home arrival uses the SLAM map pose. Repeated shelves can make another aisle
look like the same place, so the [SLAM configuration](../ros2_ws/src/rover_autonomy/config/slam.yaml)
limits the distance and correlation window for loop closure. A smaller window
also limits how much accumulated drift a single closure can correct.

In the scenario fixture, `explore_alt_viewpoints:=true` tries one different
observation pose for a failed frontier after the ordinary candidates are
exhausted. The pose needs observed footprint clearance, a connected approach
and a view of at least half the original unknown patch. It faces the patch
and uses the same battery budget. Moving-person clearance needs qualification.

Production exploration uses both return criteria. The scenario fixture's
`explore_policy:=budget` keeps frontier retries available for small patches
while preserving the battery reserve. A small patch behind a temporarily
blocked doorway can become reachable after the low-gain policy has finished.
When all approaches exhaust their retries, the return decision reports the
current unresolved frontier count and their potential area. An ordinary
return with zero remaining frontiers records a separate reason.

The scenario fixture's `frontier_selection:=legacy` reproduces the earlier distance-minus-size selector.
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
the stack with `map:=~/rover-capstone/maps/lab` on `drive.launch.py`
runs slam_toolbox in localisation mode on that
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
| Path following | Omni MPPI with predictive people scoring | Regulated Pure Pursuit, DWB, TEB | MPPI scores steering feasibility, track prediction, path, footprint and goal costs. Its deadline headroom on the Jetson remains unmeasured. |
| Global planning | Smac 2D (cost-aware A*) | NavFn, Smac Hybrid-A*, Smac Lattice | Smac 2D can use paths that require a pivot in confined space. The scenario fixture's Hybrid-A* comparison uses forward curvature-bounded paths. |
| Safety layer | Nav2 collision monitor on filtered LiDAR and measured D455 returns | Safety-rated LiDAR fields (industrial AMRs) | Same idea as an industrial protective field, in software; it is not a certified safety function |
| Exploration | Observed-ground viewpoints, visible-area gain and a short cluster tour | Legacy distance-minus-size ranking, volumetric next-best-view planning | The current map and the return reserve provide measurable area and route costs. Full-stack coverage and contact gates are defined in [simulation](09_simulation.md#round-3-exploration-and-recovery). |
| Estimation | Own ESKF: IMU prediction, swerve wheel velocity, standstill updates ([05](05_estimation.md)) | `robot_localization` EKF/UKF | The swerve contact model with the CAD-derived steering offset and the flip handling are not in the generic filters |

Where more performance is available on this hardware, in order of payoff:

1. **A [3-D depth map](#gpu-depth-map)** fuses native depth in odometry for
   comparison with retained depth memory.
2. **Camera perception on the GPU** has optional YOLO person confirmations
   for [moving-person avoidance](#passing-moving-people). General object
   `Observation`s and semantic costs remain planned.
3. **Visual-inertial odometry** (Isaac ROS Visual SLAM): a second motion
   source for the ESKF where wheels slip.
4. **Lifelong mapping** (slam_toolbox's map update while localising) for
   spaces that change between missions.

GPU depth mapping awaits target verification, and `people.py` (above)
needs an exported YOLO ONNX model. In place of item 3 the ESKF now
fuses a LiDAR scan-matching velocity ([05](05_estimation.md#lidar-velocity)).
Item 4 is not implemented. The [vehicle CPU budget](#vehicle-cpu-budget)
links the launch rates and the procedure for profiling the physical stack.

### GPU depth map

On a Humble host with Isaac ROS nvblox and usable CUDA, autonomy starts a
depth-only 3-D TSDF beside the retained depth memory. At exposure time TF
composes `odom → base_link → chassis_link → camera_depth_optical_frame`.
The same chain applies when the chassis is inverted. Blocks persist across
views within one odometry session. A process restart starts an empty map.

The [mapper configuration](../ros2_ws/src/rover_autonomy/config/nvblox.yaml)
sets the voxel resolution, odometry height band, rolling eviction radius,
and integration and ESDF rates. Eviction runs on blocks, so the boundary
is approximate. Colour, meshing and layer streaming are disabled. It
projects an axle-height-referenced slab to `/nvblox_node/static_map_slice`. The
[independent Nav2 grid](../ros2_ws/src/rover_autonomy/config/nvblox_costmap.yaml)
uses binary costs. Unobserved slice cells remain unknown.

The fixed odometry slab can include tilted floor or miss very low objects.
The TSDF can retain a departed person and needs returns from the scene for a
drop lip to appear. The [costmap decision](08_plan.md#c2-gpu-depth-memory)
uses field evidence. [Install and compare](03_setup.md#nvidia-nvblox-on-jetpack-6)

### Moving where the camera looks

The swerve base can drive sideways or backwards as easily as forwards, but
only the forward direction has depth. MPPI is therefore tuned to travel
forwards. `PathAngleCritic` can point the nose along the path on larger turns,
and `PreferForwardCritic` penalises reversing. Shallow deviations can use
lateral travel with less yaw. The hard limits are looser (reverse 0.10 m/s, sideways 0.12 m/s,
forward 0.15 m/s) so the rover can still line up at a goal, back out of a
corner or step aside for a person. With reverse 0.05 and sideways 0.08 it
could not, and stalled in a doorway and behind a cabinet in simulation.
Without the forward critics the hazard scenario hit the cable tray while
sliding sideways past it ([09](09_simulation.md)).

### Precise final approach

GOTO and HOME, including automatic returns, use the selected Nav2 controller
until the rover is within 0.30 m of the requested map pose. The mission manager
checks the approach region on its precision timer while Nav2 is moving. It
sends a stamped pose command before requesting cancellation. The existing
selector gives fresh pose commands priority over Nav2, including cancellation
zeros; commands continue during the terminal-result handshake. UUID ownership
is retained until Nav2 terminates. The terminal callback immediately refreshes
precision control instead of waiting for the mission tick. The timer interval
is at most 50 ms; DDS delivery, Jetson scheduling and physical speed continuity
still require Humble and vehicle qualification. Retrace uses the same handover
with odometry HOME and fresh odometry/scans, without requiring map localization.
The pose controller applies proportional feedback in
`base_link` to the position error and shortest yaw error. With limited steering,
it corrects reachable body axes one at a time using the drive's configured wheel
intervals and [swerve kinematics](04_kinematics_and_flip.md). It uses the Nav2
smoother's signed limits and the drive's steering hold threshold. Commands use
the usual smoother, terrain guard and collision monitor with its swept footprint
and observation sources. Sideways and reverse correction still have the depth
coverage limit described above.

The mission checker accepts the estimated map pose within 15 cm and 3° for the
configured settle interval on advancing, fresh poses with a fresh scan. When
both tolerances are met, the controller commands zero while it settles.
The settings live in `ApproachConfig` in
[`final_approach.py`](../ros2_ws/src/rover_autonomy/rover_autonomy/final_approach.py).
After 12 s from the handoff request, or if the pose leaves the approach region,
the mission returns the same goal to Nav2. When the pose subsequently meets both
mission tolerances, the mission selects pose commands and asks Nav2 to cancel.
Arrival cannot complete until its UUID is terminal. Stale pose or scan data can consume the attempt while
localization recovery runs. Patrol and frontier legs use Nav2 completion.
[Map pose error](05_estimation.md#pose-used-for-final-approach) affects the
physical arrival error. Field qualification needs a Humble handoff and measured
arrival error on the rover. [Step E2 evidence](08_plan.md#step-e2-shoe-and-mission-arrival)

### Steering-aware MPPI

The Ø200 build loads the [calibrated controller overlay](../ros2_ws/src/rover_autonomy/config/limited_mppi.yaml)
and uses Omni for the full leg, including goal alignment. The drive passes its
steering interval endpoints to the steering critic. Each sampled wheel velocity
contributes an extra cost when neither rolling direction fits. The projection
in `escape` enforces those intervals before and after smoothing. This projection
can change a sampled sidestep. Reachability, goal alignment and CPU cost on the
calibrated profile need a matched Humble trial and onboard validation.

The [controller profile](../ros2_ws/src/rover_autonomy/rover_autonomy/controller_profile.py)
reduces yaw sampling and caps MPPI yaw rate. It increases Humble's
`TwirlingCritic` cost during travel and lets shallow detours pass without a
path-angle cost. The forward and terminal-heading costs remain active where
their critics apply. With calibrated steering limits, the profile also raises
the cost of wheel headings outside those limits. A sampled diagonal in a
steering gap can otherwise alternate between forward and lateral travel
when projected. The rollout count and motion model stay the same. The yaw
cap applies to MPPI. The mission pose controller uses the smoother limits.

The path-follow critic scores the final sample's distance to an eligible
point ahead on the path. As the local path endpoint approaches, the goal critic
takes over with a distance cost across the rollout. Their shared handoff
distance and weights live in [nav2.yaml](../ros2_ws/src/rover_autonomy/config/nav2.yaml).
[Humble yaw cost](https://github.com/ros-navigation/navigation2/blob/humble/nav2_mppi_controller/src/critics/twirling_critic.cpp)
[Humble path-follow cost](https://github.com/ros-navigation/navigation2/blob/humble/nav2_mppi_controller/src/critics/path_follow_critic.cpp)

MPPI's Omni model treats the rover as a point that changes `(vx, vy, wz)`
instantly. For a swerve base every change in a wheel's direction is a
steering-servo move, and samples that cost nearly the same can point the
wheels very differently. On 2026-12-09 the rover's wheels turned 1,821° per
metre driven, 55 reversals per wheel per minute. The command path addresses this
at three points:

- In the drive (`rover_core/swerve.py`), a wheel keeps its angle below
  0.02 m/s or for a heading change under 6° and drives the projection, and
  holds at a ±90° limit for up to 12° past it instead of flipping
  ([04](04_kinematics_and_flip.md)).
- The sampling deviations in `FollowPath` are smaller in all three axes. The
  lighter path-alignment cost leaves room for lateral avoidance while the
  path-follow and people costs still price progress and predicted clearance.
  The Jetson budget reduces the number of sampled rollouts. Each rollout
  keeps the same time step, horizon and critic set. The warm-started control
  sequence, wheel-turn cost, steering projection and velocity smoother still
  shape command continuity. Fewer candidates reduce the chance of finding a
  good sidestep in a tight passage. Compare wheel-angle reversals, path error,
  contacts and stop time on the same routes before qualifying the change.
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

The 20 Hz velocity smoother keeps small crawl components and limits routine
translation braking to 0.20 m/s² per decelerating axis. The collision monitor
can brake immediately downstream of smoothing. Its `FootprintApproach` zone
scales any command whose swept rectangle would intersect the measured points
within its horizon. There is no fixed square cutting speed for parallel travel.
Humble checks the current footprint too, which can stop a retreat if enough
returns already lie inside it. [Controller and monitor settings](../ros2_ws/src/rover_autonomy/config/nav2.yaml),
[Humble projection](https://github.com/ros-navigation/navigation2/blob/humble/nav2_collision_monitor/src/polygon.cpp#L163-L193)

Nav2 can change the seam at runtime through `SwerveSteerCritic.seam_deg`.
The critic retains the degree value for the lifetime of the controller and
converts it once per scoring call. If a geometry update temporarily sets
different numbers of wheel x and y coordinates, or `reference_speed` is zero or
negative, this critic adds no cost until the parameters are consistent.
The other MPPI critics continue to score trajectories.

The critic is C++ because it runs on every wheel and trajectory sample.
It must be built with the same xtensor/xsimd settings as
`nav2_mppi_controller`, which `rover_mppi_critics/CMakeLists.txt` copies.

#### Recorded shoe detour on 12 December

The open main MCAP in `20261212-023321_E_around_shoe_spin` was read
sequentially through its last complete records. The table uses seconds from
GOTO at 02:35:09.398 KST. Command times are bag receipt times. Wheel and
odometry samples use message stamps. Map positions compose the recorded
map-to-odom transform and local odometry.

| Elapsed (s) | Pose or command evidence |
|---|---|
| 0–22.4 | GOTO targeted (1.50, 0.016) m. The first backup requested −0.10 m/s. The rover went back about 0.09 m, with a 14.0 s gap in monitored commands and repeated drive timeouts. |
| 26.7–55 | A −0.08 m/s backup request overlapped a scan/map interruption and mission reissue. Forward-left travel then reached (0.75, 0.24) m in map. |
| 55–70 | The axis projection alternated between reachable forward and near-lateral headings. At 57.13 s the raw twist (0.039, 0.053, 0.052) became (0.006, 0.056, 0), then a nearby nonzero selected command was followed by zero at the monitor. The monitored stream had zero yaw throughout this interval. Local yaw still traveled 1.43 rad in total during repeated steering changes. |
| 71.4–88.0 | A third backup requested −0.08 m/s. GOTO then reached (1.055, 0.347) m before the operator hold. It was still about 0.55 m from the goal. |
| 98.8–137.7 | HOME returned toward the saved pose. Around 118 s, raw yaw was +0.383 rad/s while the projected command was (−0.068, 0.018, 0). Scan and map interruptions prompted three reissues. |
| 138.2–150.2 | The HOME pose controller took over. All 64 recorded axis requests had zero yaw. 92 of 164 monitored samples were zero. The bounded attempt timed out and returned to Nav2. |
| 150.2–169.6 | Nav2 made brief yaw corrections and requested a fourth straight backup. At cancel the estimated map pose was (−0.070, −0.148) m, about 0.16 m from home. |

The outbound odometry quaternion gives +0.285 rad net yaw and 2.33 rad of
total yaw travel. The controller and the backup selector share the raw
command topic. All 219 recorded behaviour requests had zero yaw. The
captured tree had no Spin, and no escape turn or re-observation event was
recorded. The final-pose input and escape output topics have no samples.
The pose-controller phase is visible in the axis requests and mission
handoff. Drive status describes sampled writes and the encoders give
actual steering and wheel rates. The bag does not contain the per-wheel
setpoints or an independent chassis heading reference.

The approach zone scales the whole twist, including yaw. It can discard
expired depth and still project against other usable returns. The outbound
bag has 279 selected zeros in 1,062 samples and 425 monitored zeros in 820
samples, with different sampling and delivery at the two stages. Upright
scan receipt gaps reached 1.39 s and depth collision cloud receipt gaps
reached 13.75 s outbound. The selector separately logged scan holds.
Repeated backup, scan interruptions, monitor braking and wheel-axis
transitions reduced progress. The bag cannot assign every zero to a
specific return or show how the revised rollout weights would behave in
closed loop. [Humble approach implementation](https://github.com/ros-navigation/navigation2/blob/humble/nav2_collision_monitor/src/collision_monitor_node.cpp#L400-L419)

### Recoveries

With the default `recovery:=early_backup`, the first failed `FollowPath` can
request a rear-checked 0.15 m backup before the controller retries. If the
backup cannot run, the tree can clear the local costmap outside the protected
region. The outer recovery sequence clears away from the rover and requests a
longer backup. The selector checks the longest backup distance from the
[active tree](../ros2_ws/src/rover_autonomy/behavior_trees/navigate_rover.xml)
against fresh returns, the swept footprint and retained drop lips. The
velocity message carries no remaining action distance. Low objects behind
the rover remain a blind spot if the depth camera has no retained view of them.
The scenario fixture's `recovery:=standard` omits the early backup for matched trials.

- Clear only outside a 3 m square around the rover
  (`ClearCostmapExceptRegion`), never the whole costmap. A 5 cm tray is below
  the LiDAR plane and, once the rover is within 0.4 m, inside the D455's
  minimum range: the depth layer's memory is then the only record of it.
  Clearing everything made the rover push into the tray end for four minutes
  in simulation.

- Back up at 0.10 m/s with 20 s allowed. The projected footprint also limits
  reverse motion when an obstacle is on the backup trajectory.
- Nav2's generic recovery tree omits spin. Right after a costmap clear, a
  spin swung a corner into a door jamb in simulation. The camera-specific
  maneuver below checks the entire rotation against the latest returns.

The velocity selector handles three recovery conditions during an active mission.

- **Wedged.** Nav2 asks for motion and the rover makes no progress continuously
  for the 4 s configured in the selector. That
  means the odometry is still, or it claims more than 4 cm while
  the scan shows less than 1 cm of coherent change. The selector compares
  signed median range differences across angular sectors and discounts
  sampling noise. It requires enough paired returns across the view
  before treating the scan as stationary. The second case is what happened in the lab simulation, where the
  rover pushed into a wall tip for 85 s. Normal driving resets the timer so
  a short speed dip between commands does not start a slide.
- **Start in lethal space.** A mission is active and the rover's own cell in
  the global costmap has stayed lethal for 1 s. The planner then refuses
  every plan. This happened on the rover on 2026-12-09, and in the lab
  go-and-return simulation of 2026-12-10, which failed all 6 attempts.
- **Remembered obstacle blocking the footprint.** With a pending Nav2 goal,
  measured standstill and a fresh surrounding scan, the selector can inspect
  the obstacle even when the controller rejects its trajectory before sending
  a velocity. It requires 2.5 s of blocking observations. Each contributing
  collision cell must have an eligible odometry key from the **same camera
  exposure**. A current depth obstacle, drop, or LiDAR return in the blocking
  footprint prevents the exception. A fresh translational demand extends the
  tested rectangle along the next 0.30 s of that demand. On the RPP profile,
  a stamped translating collision arc and matching lookahead point can
  identify a blocking footprint farther along a rejected trajectory. The
  terminal footprint edge must touch a lethal cell in the fresh local
  costmap. Every lethal cell in the surrounding swept region must contain a
  memory-only witness in that same costmap cell. Live LiDAR, native depth
  and unaccounted costmap cells there veto inspection. Humble publishes no
  arc for a collision at its starting pose and omits arc headings. For
  rotation-only, stale or unavailable arcs the selector uses the present
  footprint and fresh translational demand. See the [Humble RPP projection
  and arc publication](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp#L437-L511).

  [The native moving inspection](../ros2_ws/src/rover_autonomy/cpp/recovery_view.hpp)
  starts before a hidden target enters the braking sweep. It follows the latest
  navigation demand, preferring reachable translating curves and using a
  committed sidestep when steering limits exclude a diagonal. Every route
  keeps unresolved positions in its clearance search. A clear new demand
  hands over immediately. Missing pixels and reaching a viewpoint cannot
  withdraw occupancy. See the [retention contract and qualifications](d455_retained_objects.md).
  An enclosed scene can still require the last-resort stop. Full Nav2
  smoothness, actuator response and vehicle clearance require qualification.

For a lethal start, escape first heads for the nearest traversable costmap
cell within 0.8 m if the slide is clear. The centre can be in the inscribed
zone of a static wall, depth mark or scan point, or in a drop band.
On 2026-12-10 a scan-only slide of 0.2 m
left the rover still lethal and unable to drive home in simulation. Otherwise,
and when wedged, escape ranks headings using the latest LiDAR and fresh depth
guard points against the padded rectangle published to the collision monitor.
The slide and Nav2 backup also sweep past lethal cells from the fresh global
costmap. The costmap check allows an initial overlap to shrink during a slide
and rejects entry into new lethal cells. It checks the remaining distance
again as the rover moves. The global grid can contain stale or shifted marks,
and the live scan, depth and collision monitor still govern physical clearance.
If the local-costmap footprint stream expires, the selector holds autonomy at
zero. For each return the continuous sweep preserves the smaller of its
current gap and the configured margin. Adjacent returns along a wall can share
that wall's closest gap when a separating plane guarantees it throughout the
slide. Other objects retain their own margin. A return overlapping only the
monitor padding must gain signed clearance throughout the slide, and the
slide must stay clear of the physical footprint. The best heading trades free
distance against travel away from the nearest return. Confirmed retained
lips also bound the full straight slide by swept-tyre clearance, including
when the camera faces away. A slide already inside the lip's clearance can
increase that distance.

During a recovery the selector checks the whole remaining slide every 100 ms.
A new obstacle or drop in the slide, an inactive or silent mission, an expired scan or odometry,
teleop, or E-STOP ends the slide. A recovery needs a finite return in each of
twelve surrounding 30° sectors. These returns sample a single plane. Each
recovery velocity also passes the configured Nav2 collision monitor. Sustained
zero monitor output during a commanded slide ends it. Subsequent retries for
the same goal avoid that heading. If every checked direction is blocked or
vetoed, the rover can stay wedged. The recovery speed, distance, timeout and cooldown
are parameters in the [native selector](../ros2_ws/src/rover_autonomy/cpp/recovery_node.cpp).
Every slide in the complete graph also passes the
[ground-support check](#seeing-below-the-scan-plane-d455-depth).

The vehicle and simulator launch the standalone C++ `backup_selector` as
`/escape`. The standalone `escape` executable provides the base selector
used by the standard-recovery test fixture. BackUp requests in the complete
graph pass through the measured reverse check before the normal smoother and
collision monitor. When the measured straight reverse is blocked, the selector
can drive the same distance at 150, 135 or 90 degrees on either side. It uses
the first of these that the wheels can reach and that is measured clear.
Nav2's BackUp counts distance travelled in any direction. With no steering
model and axis motion only the sideways directions qualify; without either,
only straight reverse. If none is clear the request is still held at zero.
This avoids standing still for the BackUp time allowance. Nav2 still refuses
a reverse at once when its own costmap check fails. The 2026-12 lab seed 7
run logged 37 such refusals among 40 failed backups. With depth active, BackUp requires a fresh registered
guard cloud and an applicable fresh global costmap. A received empty guard
cloud counts as current evidence. A selector slide takes precedence over a
concurrent BackUp request. The selector uses the upright scan and the current
base and odometry transforms on either face. Both executables are checked against
their Python references in the [ROS parity test](../ros2_ws/src/rover_autonomy/test/check_recovery_node_equivalence.py).
The [geometry parity test](../ros2_ws/src/rover_autonomy/test/check_recovery_equivalence.py)
also runs without ROS. Pass the built `recovery_equivalence` executable,
`--replay` and the D455 replay arguments to compare native and Python
decisions on each recorded floor and guard input.

For deployment, build and test `rover_autonomy` and its dependencies on
Humble, then deploy the native executables with the matching launch files
and restart the service. With the rover parked, check that `/escape` is the
single selector, that the drive status, scan, odometry and footprint arrive,
and that selected commands pass through the collision monitor. Compare CPU
and command timing on the complete graph during the separately authorized
upright and inverted trials. [Workspace build](03_setup.md)

A moving person and a relocated box both create valid obstacle returns. This
check uses their latest observed position. It does not estimate pedestrian
velocity or predict where an occluded person will emerge. The static map,
current costmap observations and recorded scans have different lifetimes.
Recovery starts, stops and holds are recorded on `/rover/escape_event`.
See [event clips](07_data_and_logging.md#event-clips).

### RGB floor appearance experiment (offline)

[The replay tool](../tools/replay_floor_appearance.py) samples colour differences,
brightness and local texture at wheel contact positions projected back into
earlier RGB exposures. It uses measured steering, the two optical calibrations
and odometry at each exposure. Each view is scored before its newly traversed
patches can update the model. A native range near the projected floor supplies
a training label. Closer returns reject that projection. Where depth is missing,
two earlier views must agree on the same patch from positions at least 4 cm
apart to supply a weak appearance label. The replay reports these sources separately.
The model keeps up to 128 examples and 16 prior image pairs covering up to 8 s.

Run `uv run tools/replay_floor_appearance.py <D200-boot> --output floor.json`.
In the two December 10 clips the model scored 44/68 atrium views and 0/63
corridor views. The corridor trajectory supplied no eligible training patches.
In the atrium, 15/63 sampled pixels on labelled chair legs resembled floor.
All three labelled pedestrian frames preceded model warm-up. These results
limit an appearance-only veto. The experiment runs outside the vehicle stack
and has no costmap or wheel command output.

## Vehicle CPU budget

The target is **at most 3.5 Orin Nano CPU cores** for the full active drive and
navigation stack at nominal rates, leaving capacity for Wi-Fi, video and the
recorder. Check the target alongside sensor rates and controller deadlines.
The rate table describes the configured Ø200 workload with the hardware
packages installed.
The [10 December field result](08_plan.md#vehicle-runs-with-ø200-wheels-2026-12-10)
records load average 9–13 on six cores and missed 10 Hz control deadlines.
Load average also counts uninterruptible waits, so it cannot attribute CPU
time to a process. In the 591.7 s `151147` main bag, whole-window averages
were 198.5 Hz MPU, 49.4 Hz wheel states, 47.0 Hz odometry, 9.8 Hz raw scans and
8.3 Hz `/cmd_vel_nav`. The last average includes time with no active goal.

| Vehicle node or child process | Configured work rate | Source |
|---|---|---|
| `drive` | 50 Hz servo/command cycle and wheel states, 5 Hz status | [rover.yaml](../ros2_ws/src/rover_drive/config/rover.yaml), [drive_node.py](../ros2_ws/src/rover_drive/rover_drive/drive_node.py) |
| `station_link` | 50 Hz telemetry and a wheel-status subscription while a control client is connected, 1 Hz link status and map, 2 Hz plan. Station sends held teleop at 20 Hz | [rover.yaml](../ros2_ws/src/rover_drive/config/rover.yaml), [station_link.py](../ros2_ws/src/rover_drive/rover_drive/station_link.py), [station_autonomy.py](../ros2_ws/src/rover_drive/rover_drive/station_autonomy.py) |
| `video_link` | Demand-driven RGB subscription and H.264 encode, with 1 Hz status | [Video and RECORD](07_data_and_logging.md#video) |
| `run_recorder` and `rosbag2_recorder` | 1 Hz recorder tick. MCAP/zstd consumes the allowlist at source rates. Local/global recording samples are capped at 0.5/0.2 Hz. The main bag keeps reduced depth samples and the final-approach request. Dedicated depth runs can record full-rate native depth and IR | [run_recorder.py](../ros2_ws/src/rover_drive/rover_drive/run_recorder.py), [recording_topics.py](../ros2_ws/src/rover_drive/rover_drive/recording_topics.py) |
| `clip_recorder` | 5 Hz native depth and 1.5 Hz RGB ring-buffer caps, with a 2 Hz trigger check and zstd-compressed MCAP on a trigger | [rover.yaml](../ros2_ws/src/rover_drive/config/rover.yaml), [clip_recorder.py](../ros2_ws/src/rover_drive/rover_drive/clip_recorder.py) |
| `pico_battery` | Up to 10 Hz publication of the latest reading | [pico_battery.py](../ros2_ws/src/rover_drive/rover_drive/pico_battery.py) |
| `imu_mpu` | 200 Hz hardware sample rate, 50 Hz FIFO drain and magnetometer poll, 1 Hz status | [mpu9250.py](../ros2_ws/src/rover_imu/rover_imu/mpu9250.py), [imu_node.py](../ros2_ws/src/rover_imu/rover_imu/imu_node.py) |
| `estimator` | MPU prediction up to 200 Hz, wheel update up to 50 Hz, LiDAR from scans (~10 Hz). Odometry/TF and pending scan retries share a 50 Hz timer. Flip/status 20 Hz | [estimator_node.cpp](../ros2_ws/src/rover_estimation/cpp/estimator_node.cpp), [estimation](05_estimation.md) |
| `lidar` | 100 Hz serial poll, ~10 Hz raw and tyre-filtered sweeps, 1 Hz status | [lidar_node.py](../ros2_ws/src/rover_lidar/rover_lidar/lidar_node.py), [lidar.yaml](../ros2_ws/src/rover_lidar/config/lidar.yaml) |
| `/camera/camera` | Independent RGB at 640×360 and native Z16 at 640×480, 15 fps each. The profile requests the D455's unified IMU stream for recording | [drive launch](../ros2_ws/src/rover_drive/launch/drive.launch.py), [rover.yaml](../ros2_ws/src/rover_drive/config/rover.yaml) |
| `scan_upright` | On scan arrival (~10 Hz) with a 50 Hz retry timer for TF | [scan_upright.cpp](../ros2_ws/src/rover_lidar/cpp/scan_upright.cpp) |
| `slam_toolbox` and `flip_localization` | Async mapping or saved-map localization with keyframe time and motion gates. The adapter checks at the configured TF period and advances the edge stamp with upright scans | [slam.yaml](../ros2_ws/src/rover_autonomy/config/slam.yaml), [autonomy graph](../ros2_ws/src/rover_autonomy/rover_autonomy/bringup.py) |
| `mission` | 2 Hz mission tick with asynchronous goals, map/frontier work and status | [mission_node.py](../ros2_ws/src/rover_autonomy/rover_autonomy/mission_node.py) |
| `controller_server` and `local_costmap` | Active Omni MPPI control at 8 Hz with a matching model step and a 5 s horizon. The Ø200 overlay samples fewer rollouts. The 3 m square local costmap updates at 8 Hz and publishes full grids at 2 Hz | [nav2.yaml](../ros2_ws/src/rover_autonomy/config/nav2.yaml), [limited_mppi.yaml](../ros2_ws/src/rover_autonomy/config/limited_mppi.yaml) |
| `planner_server` and `global_costmap` | Smac 2D. Action-driven planning with 1 Hz BT replans on an active leg and additional recovery or explicit requests. The 2 Hz expected planner frequency sets a warning threshold. Global costmap updates and publishes at 1 Hz | [nav2.yaml](../ros2_ws/src/rover_autonomy/config/nav2.yaml), [BT](../ros2_ws/src/rover_autonomy/behavior_trees/navigate_rover.xml) |
| `smoother_server` | Path smoothing on action requests | [nav2.yaml](../ros2_ws/src/rover_autonomy/config/nav2.yaml) |
| `behavior_server`, `bt_navigator`, `waypoint_follower` | 10 Hz active behavior cycle, 10 ms BT tick and 20 Hz waypoint action loop. The BT gives action servers two controller periods to acknowledge an action. | [nav2.yaml](../ros2_ws/src/rover_autonomy/config/nav2.yaml) |
| `velocity_smoother`, `escape`, `collision_monitor` | 20 Hz smoother. The C++ selector (default `backup_selector`) handles incoming commands and runs a 10 Hz recovery tick plus 2 Hz footprint refresh. Monitor processes each selected command, normally up to 20 Hz, with a 1.2 s lookahead sampled every 0.1 s | [nav2.yaml](../ros2_ws/src/rover_autonomy/config/nav2.yaml), [native selector](../ros2_ws/src/rover_autonomy/cpp/recovery_node.cpp), [Humble monitor](https://api.nav2.org/nav2-humble/html/collision__monitor__node_8cpp_source.html) |
| `lifecycle_manager_navigation` | Startup/transition services, 5 Hz bond checks and 1 Hz respawn checks after a loss. Managed Nav2 node heartbeat period is 0.1 s | [autonomy launch](../ros2_ws/src/rover_autonomy/launch/autonomy.launch.py), [Humble manager](https://api.nav2.org/nav2-humble/html/lifecycle__manager_8cpp_source.html), [Humble node](https://api.nav2.org/nav2-humble/html/lifecycle__node_8cpp_source.html) |
| `depth_obstacles` | Vehicle processing cap at 15 Hz, external and simulation cap from the depth profile. Automatic CUDA selection with Eigen/OpenMP fallback. The frame retry and retention timer runs at 20 Hz and status at 1 Hz. Subscriber-dependent preview and sample are capped at 4 Hz and 2 Hz. Retained snapshots batch additions up to 5 Hz and publish withdrawals promptly | [Bringup](../ros2_ws/src/rover_autonomy/rover_autonomy/bringup.py), [depth.yaml](../ros2_ws/src/rover_autonomy/config/depth.yaml), [depth_node.cpp](../ros2_ws/src/rover_autonomy/cpp/depth_node.cpp) |
| `ess_container` (`depth/ess/inference`) and `ess_stereo` | Standalone ESS comparison. Inference follows matched IR pairs (15 fps source), relay retries at 20 Hz | [ESS launch](../ros2_ws/src/rover_autonomy/launch/ess.launch.py), [ess_node.py](../ros2_ws/src/rover_autonomy/rover_autonomy/ess_node.py) |

The RGB detector caps GPU inference at 3 Hz and CPU fallback at 1 Hz. The
people tracker continues to use new LiDAR scans between RGB confirmations.
The laptop's Station web server is outside the Jetson budget.
[People detector](../ros2_ws/src/rover_autonomy/rover_autonomy/people.py)

### Latency acceptance on Jetson

Target **200 ms p90 or less** from depth and LiDAR capture to a sampled wheel
write, **at least 8 Hz** of new captures on the collision inputs, and **zero missed
controller deadlines at the configured cadence** on a sustained `FollowPath`
leg. The working allocation is roughly 110 ms for capture through delivery of processed sensor
evidence, 50 ms for the phase to the next 20 Hz command, and 40 ms for monitor
processing and the drive cycle. Check the total directly. A LiDAR stamp marks
the beginning of its sweep, and the two sensor streams run independently.

Run [the probe](../tools/latency_budget.py) on the Jetson with ROS 2 Humble and
the vehicle workspace sourced. It reports a table and JSON and exits with a
failure status when a budget check fails. It takes the controller cadence
from the installed [Nav2 profile](../ros2_ws/src/rover_autonomy/config/nav2.yaml).

```bash
python3 tools/latency_budget.py --seconds 60 --output /tmp/latency-upright.json
```

The probe measures header age at the local take, and uses the middleware's
publish timestamp for the unstamped velocity topics. A future-dated
`map → odom` transform has negative header age. `/cmd_vel/nav` is the monitor
output and Layer 0's navigation input. `/rover/drive_status` samples the last
successful wheel write at status cadence. The estimate matches each sampled
autonomy write to the preceding monitor publication and the most recent
upright scan and collision cloud published before that decision. This measures
the age of available sensor evidence, with no per-command input lineage or
servo acknowledgement. The probe's parallel subscriptions indicate delivery
near the consumer. Consumer callbacks can use older data under load. Compare
the monitor and selector logs for their actual stale-source decisions. `New Hz`
counts distinct source stamps, and `Gap ms` includes the start and end of the
measurement window. Check both because a burst can mask a gap in the mean rate.

For the D455 producer, check at least **7 Hz** of distinct collision
exposures, **capture-to-publish below 150 ms**, and **no gap over 0.5 s**
during motion. The local probe measures capture-to-take, which includes
DDS delivery. `/rover/depth_status` samples the most recent input age,
image-callback-to-processing delay and capture age just before collision
publication. It also counts stale and superseded inputs and unsuccessful
capture-time TF lookups per reporting interval. A low queue delay paired
with high incoming age points to latency upstream of the depth pipeline.
[Step E evidence](08_plan.md#d455-driving-latency-step-e)

1. Take matched before/after runs with the same Jetson power profile, route,
   Station viewer and recorder workload. Save the probe JSON, the service
   journal and the [CPU sample](#cpu-measurements) over the same interval.
   Allow a sustained leg through the sampling window so idle and goal handoff
   time do not affect the controller rate. Cross-check the probe's warning count
   with the journal, which also captures missed-loop warnings if `/rosout`
   delivery drops. [Humble controller loop](https://api.nav2.org/nav2-humble/html/controller__server_8cpp_source.html)
2. Repeat on both faces during steady motion. Check a turn, a pedestrian
   pass, reverse or lateral recovery and final approach. Count stops, hard
   decelerations, wheel reversals and contacts. Compare passing clearance,
   time to goal and return error. In the flip trial, check settling separately
   from steady-state cadence, including whether localization continues or
   retrace starts when scan support degrades.
3. Verify the camera selected both configured profiles and that native
   depth and its CameraInfo pair at each exposure. Check Station video and
   saved clips, people backend and GPU load,
   and replay a fresh event clip alongside its finalized main MCAP. Clips keep
   native depth, intrinsics and sparse RGB. The main bag carries TF, IMU,
   wheels, odometry, raw/external/upright scans, sensor evidence, the command
   chain and people tracks. The dense diagnostic floor cloud is omitted from
   the allowlist. The recorded clearing endpoints and support grid describe
   where floor evidence entered navigation. RGB labels for a new run require
   its own image coordinates and timing.

### Moving SLAM timing

The readable prefix of `20261212-025550_F_explore_latency` spans 715.5 s.
The main MCAP ends with a truncated record. Times in the parked row are
relative to the first scan or odometry sample. The bag and the supplied
`latency_budget_F.json` yield different results even for the same 180 s wall
interval. Header age is signed at receipt. Native health counts negative age
as zero at receipt, then ages the latest transform between reports.
[Run report](../tools/run_report.py) · [Live probe](../tools/latency_budget.py)

| Source and interval | Evidence | Interpretation |
|---|---|---|
| F bag, parked 8–100 s | Upright scan 9.9 Hz, public `map → odom` 9.9 Hz, TF median age −162 ms | The public edge follows scan cadence when the Jetson has headroom |
| F bag, full prefix | Raw scan 6.1 Hz / 148 ms p95, upright scan 5.9 Hz / 176 ms p95, public TF 2.3 Hz / 14.5 s p95. `odom → base_link` TF age p95 4.1 s | Recorder delivery degraded for both TF edges |
| F bag, EXPLORE and RETURN by latest mission status | Public TF 1.13 Hz / 15.0 s p95. Native health reports 226 ms p95 and 623 ms max for the same edge | The long bag tail is consistent with recorder delay and loss. The native consumer saw subsecond lag |
| F latency JSON and matching interval in the main bag | Live upright scan 8.22 Hz / 145 ms p90, live public TF 7.11 Hz with distinct stamps, −98 ms median age and 739 ms max receipt gap. Main bag public TF 1.12 Hz / 15.2 s p95 in that wall interval | Live delivery missed 8 Hz. The probe and recorder report different arrival streams |
| F mission and platform | 86.5% mean and 99.8% peak CPU. Sustained explore/return goals had 7–19 status gaps over 1.5 s. The bag has 25 interrupted statuses, one explicit reissue and a SLAM scan filter queue-full warning. The latency JSON reports 60 controller warnings | Shared CPU and callback pressure. The data lack per-thread scheduling, matcher and map-build timings |

Humble async mapping receives scans through an odometry TF message filter.
The scan callback updates the scan header before checking the time and
translation gates. Keyframe matching also has Karto's heading-or-distance
gate. Reducing the minimum travel or time would allow more work and mostly
affect when a new fit is available. The native TF thread can repeat a stamp,
and its TF topic is private to the adapter. After bootstrap, the adapter
uses fitted `/pose` and capture-time odometry to update the correction.
It emits at most one advancing stamp per observed upright sweep between
fits. A delayed fitted pose, missing odometry at its stamp or an executor
gap can delay correction updates. The bag carries public TF and sparse
fitted poses. It lacks the native TF stream and callback timings needed to
assign individual gaps to SLAM or the adapter.
[Humble async callback](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_async.cpp) ·
[Humble TF and scan filter](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp) ·
[Flip adapter](../ros2_ws/src/rover_autonomy/rover_autonomy/flip_localization_node.py)

The [SLAM profile](../ros2_ws/src/rover_autonomy/config/slam.yaml) reduces the
ordinary scan match from 14,196 to 3,549 coarse XY/yaw candidates at the
initial angular span. Karto uses a two-cell XY stride in this pass and
refines at the correlation grid's resolution. The count estimates search
work, and the coarser lattice can change matches and reported covariance.
The occupancy grid uses its own resolution. A longer map update interval
gives one third fewer scheduled grid rebuilds. The rebuild holds the mapper
mutex that scan insertion needs, and frontiers can see new free space later.
Loop closure stays available with the existing local candidate bounds. Its
search and Ceres solve can add CPU bursts. Humble's Ceres plugin sets its
thread count in code. The Karto matcher and occupancy rebuild run on the CPU
in this package. The launch inherits normal scheduling for SLAM. The run
has insufficient evidence to assign the slowdown to priority or isolate
loop closure from other load. Raising SLAM priority would compete with
the control and sensor paths on the same Jetson.
[Karto matcher](https://github.com/SteveMacenski/slam_toolbox/blob/humble/lib/karto_sdk/src/Mapper.cpp) ·
[Ceres solver](https://github.com/SteveMacenski/slam_toolbox/blob/humble/solvers/ceres_solver.cpp)

Qualify during matched sustained explore and return on both faces. Require
at least 8 Hz of distinct public TF stamps and subsecond receipt gaps in
the live probe, plus a `map_odom_age_s` p95 within 300 ms in the native
health reports. A fast public TF edge can carry an old correction. Check
native fit age against distance traveled, loop closure and return error.
Compare mission reissues and recorder timing over the same interval.

### CPU measurements

On Linux, run the same lab exploration segment, controller profile,
Station connection state and recorder load on each revision. On the Jetson,
run the [sampler](../tools/measure_rover_cpu.py) on the host while
`rover-capstone.service` is running.

```bash
python3 tools/measure_rover_cpu.py --seconds 60 --out rover-cpu.csv
```

`TOTAL` is the kernel CPU usage delta for the entire systemd service cgroup,
including helpers, descendant cgroups and short-lived tasks. Rows with a
PID report each readable process's user and system CPU tick deltas, and rows
with a blank PID group them by ROS launch name, companion arguments or
executable. Composed nodes share one process and CPU 100% means one core.
Processes that exit between snapshots can be missing from the per-PID rows.
Use `--exclude` with an exact group label for an attributed `SUBTOTAL`.
For a standalone stack, run with `--ros-only` inside its PID namespace.
In that mode `TOTAL` sums the sampled ROS rows after exclusions.
The [Jetson profiler](03_setup.md#jetson-compute-measurements) also captures
temperature, GPU utilisation, topic rates and deadline evidence.

The live baseline is the supplied 5 s desktop `top` snapshot during lab
exploration with Omni MPPI. Its listed processes consumed 2.65 desktop cores,
or 2.43 excluding the recorder. The estimate uses a 2.17× host-time factor
based on the nominal clock ratio, giving 5.27 Orin cores for the listed
processes excluding the recorder (4.86–7.29 at 2–3×). Architecture, memory
bandwidth, clock scaling and contention can change that ratio. Post-change
live measurements require a matched running stack.
[NVIDIA Orin specifications](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/)

| Process | Live x86 before, % of one core | Estimated live Orin before, cores | Desktop component before → after, % of nominal interval | Estimated Orin after, component cores |
|---|---:|---:|---:|---:|
| `estimator_node` | 45 | 0.98 | 4.166 → 3.711 | 0.081 |
| `depth_obstacles` | 44 | 0.95 | 12.91 → 11.19 / 21.45 → 17.07 | 0.243 / 0.370 |
| `backup_selector` | 30 | 0.65 | 0.643 → 0.281 | 0.006 |
| `mission_node` | 28 | 0.61 | 1.607 → 0.923 | 0.020 |
| `station_link` (idle) | 25 | 0.54 | 0.815 → 0.001 | <0.001 |
| `ros2 bag record` | 22 | 0.48 | Pending live sample | — |
| `controller_server` | 17 | 0.37 | Pending live sample | — |
| `bt_navigator` | 13 | 0.28 | Pending live sample | — |
| `scan_upright` | 13 | 0.28 | 0.026 → 0.005 | <0.001 |
| `drive_node` | 11 | 0.24 | 0.139 → 0.132 | 0.003 |
| `localization_health` | 9 | 0.20 | 0.004 → 0.004 | <0.001 |
| `planner_server` | 8 | 0.17 | Pending live sample | — |

The component measurements compare `daec48c` with the CPU changes on a
Windows Core Ultra 9 285H with CPython 3.12, NumPy 2.5.5, SciPy 1.18.1 and
one BLAS thread. The [profiler](../tools/profile_rover_cpu.py) takes the median
of five repeats of 20 simulated seconds and prints cProfile hotspots. It
measures estimator updates, people tracking and periodic slide scoring,
frontier routing with republished maps, scan reorder, drive kinematics, and
localization health. Station timing exercises the idle telemetry callback
with ROS imports stubbed. In the live path the timer is cancelled when no
control client remains. These timings exclude ROS transport, executor
dispatch, TF traffic, message serialization, and hardware I/O.

The published Nav2 Orin result used newer optimised MPPI code. Our Omni
configuration has about 36% of the referenced default sample-steps per
second. Critics, costmaps and Humble implementation differences limit a
direct CPU comparison.
[Nav2 performance report](https://discourse.openrobotics.org/t/nav2-speedups-in-mppi-smac-planner/41667/1),
[Nav2 MPPI defaults](https://api.nav2.org/nav2-humble/html/md_nav2_mppi_controller_README.html)

```bash
OPENBLAS_NUM_THREADS=1 python3 tools/profile_rover_cpu.py --seconds 20 --profile
# With Humble and the workspace sourced, add --station for the idle callback.
```

The depth row uses the two `20261210-151147_boot` clips with 192 and 187
replayable captures in recorded order. The recorded poses and causally
available LiDAR and odometry enter the replay, and timing excludes the first
invocation of each stage. The complete depth pipeline's p95 fell from 16.86
to 13.71 ms and from 26.30 to 20.46 ms.

| Archived workload | 151956 before → after mean, ms | 152110 before → after mean, ms |
|---|---:|---:|
| Complete depth pipeline | 12.91 → 11.19 | 21.45 → 17.07 |
| Consecutive-surface confirmation | 1.55 → 0.67 | 4.85 → 1.32 |
| Rolling elevation | 3.04 → 2.49 | 3.54 → 3.07 |
| Retained object update | 2.95 → 2.73 | 5.35 → 4.88 |
| Escape scoring, four headings | 2.13 → 1.38 | 2.30 → 1.55 |

The replay kept zero added translation stops and zero added slows in both
clips. The CPU measurement forces NumPy. The live node probes for CUDA and
uses NumPy when the GPU path is unavailable. The second command checks CUDA
against NumPy on the same captures, including synchronous host copies.
Cell centres, keys, support patches and counts must agree exactly.
Coordinates have a 2 µm absolute tolerance.

```bash
uv run --offline tools/replay_d455.py <vehicle_runs> --run 20261210-151147_boot --depth-backend numpy --benchmark --output numpy.json
uv run --offline --with cupy-cuda12x tools/replay_d455.py <vehicle_runs> --run 20261210-151147_boot --depth-backend cupy --compare-cupy --benchmark --output cupy.json
```

The replay uses Python 3.11 or newer and needs the dependencies in the
`uv` cache for `--offline`. The Humble runtime uses its system Python.
Live desktop before/after process measurements, the 3.5-core Jetson target,
CUDA parity and timing, and the rover's control deadlines remain open.

#### Rate and workload estimates for 12 December

The table projects work from the configured rates and the earlier CPU
samples. The controller estimate assumes that half to all of its **0.37
projected active Orin cores** scale with sample-steps. The people estimate
assumes that half to all of its **0.26 measured cores** scale with inference
frequency. The controller process also owns the local costmap, so its grid
proxy cannot be added to the controller estimate. The two attributed
estimates total roughly **0.10–0.21 core** during GPU-backed autonomous
driving. The other estimates are conditional on measured baseline component
costs. [Parked Jetson samples and receive probe](03_setup.md#jetson-compute-measurements)

| Change | Work proxy | Projected CPU saved |
|---|---|---|
| Omni MPPI | Full travel 192,000 → 128,000 sample-steps/s. Ø200 144,000 → 102,400. Both use one iteration per 8 Hz control cycle, with the same critics and 5 s horizon | 0.05–0.11 core for Ø200 under the active baseline assumption |
| Local costmap | 32,000 → 28,800 grid cells × updates/s and 12,800 → 7,200 cells × full publishes/s. The 1.5 m half-window covers about 1.0 m of maximum forward rollout translation plus 0.44 m swept radius. Inflation can extend beyond the window. The global map follows SLAM's extent and stays at 1 Hz for frontier and escape consumers | 10% of cell-scaled update CPU and 44% of cell-scaled publish CPU. Ray tracing, fixed overhead and subscriber conversion can scale differently |
| RGB capture and Station video | 25% fewer RGB pixels per source frame and 60% fewer pixels/s passed to x264. Native depth capture remains synchronized at the existing rate | Up to 0.07 core if RGB scales the full 0.28-core parked camera process, plus about 0.06 core per 0.10 baseline core of pixel-scaled video work while watched or recording |
| NanoDet confirmations | GPU cap 5 → 3 Hz with the same network input. CPU fallback remains capped at 1 Hz for the tracker's 1.5 s vision lifetime | 0.05–0.10 core with GPU inference under the parked baseline assumption. RGB reception still follows source cadence |
| Run and clip recording | 72% fewer local-grid sample cells/s. No dense diagnostic floor cloud subscriber in the main bag. Clip RGB payload drops from 1.84 to 1.04 MB/s of admitted frames before compression. Native event captures keep their replay cadence | No attributed core count yet. Budget about 0.01 core or less per comparable map reader from the receive probe. Both clip image readers still receive at camera cadence. Savings from less floor-cloud construction, compression and disk I/O need live measurement |

The receive probe measured 0.136 core per 52 Hz TF stream, 0.196 per 200 Hz
IMU stream, 0.085 per 48 Hz odometry or 26 Hz raw depth stream. Keep those
streams available for time alignment and replay. Budget about 0.05 core for
the probe's own 15 Hz depth reader alone by scaling the earlier receive
measurement. Run the same probe on both revisions when comparing totals.
RealSense lists the configured RGB profile over USB 3. The actual profile
selection and paired frame rate must be confirmed with the installed driver.
[D455 stream formats](https://www.intelrealsense.com/wp-content/uploads/2024/10/Intel-RealSense-D400-Series-Datasheet-October-2024.pdf#page=80)

### Estimator and scan transport

The desktop snapshot put the Python estimator at 0.45 of a core, with
about 0.04 of a core attributable to filter computation in the component
benchmark above. The 0.41-core difference includes executor, conversion
and transport work. The C++ branch estimated a saving of 0.20–0.31 core
if composition recovers half to three quarters of that difference at the
same sensor rates. Scan-relay savings and target deadlines need live
measurement.

For a matched before/after run, use the sampler above with the same sensor
and recording rates, middleware, power mode and viewer load. Compare the
`rover_localization` process with the sum of the Python estimator and
standalone scan relay. Compare the run totals to account for work in other
processes. Both components use nonblocking lookups at the scan timestamp.
Their existing queues retry missing transforms on later callbacks, so they
can share an executor with the TF listeners. The integrated relay shares
the estimator's process lifetime.
A container exit removes both, and the standalone autonomy launch retains
its separate relay respawn for externally supplied odometry.

## Limits of the current autonomy

- The D455 provides a forward ground patch at finite resolution. Missing
  returns on glossy floor permit a crawl. A narrow gap or thin wire can fall
  between native samples. The floor fit follows small pose errors. Driving on slopes, stairs
  or board heights still needs measured trials.
- 2-D indoor-style navigation: SLAM assumes a flat floor and a planar scan.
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
| `Decision` | Mission tree via `mission_node` | Logging, Station | Named leaf, decision, reason and inputs |
| `FlipState` | `rover_estimation` | Drive, mission | Face down and mapping in use |
| `WheelStates` | `drive_node` | Estimation, simulator, diagnostics | Encoder, current, errors for all eight servos |

An assessor is a node that subscribes to what it needs (map, depth, Scout
images via `Observation`), publishes `TerrainAssessment` with a named,
versioned `assessor`, and never commands motion. A terrain assessor would
feed a costmap layer; a go/no-go assessor would be read by `mission_node`
before it sends a goal.
