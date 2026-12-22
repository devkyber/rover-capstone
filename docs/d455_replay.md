# D455 field replay, 10 December 2026

The December 10 archive contains two short recovery clips at the measured
105 mm camera height. At the default stride, the current selector stopped
**44/886** translating commands on replay (4.97% of requests, 4.82% of
their commanded time). Adding the Humble collision monitor with registered
LiDAR and measured D455 surfaces produced **97/886** predicted stops
(10.95% of requests, 10.84% of time). The raw shoe-impact sequence is missing.

## Round 5 wheel-return audit and stop attribution

The 51 LiDAR-only stop commands on `1ce60d9` used 27 distinct scans. For
each command the audit reconstructs the exact stopping polygon at receipt,
including the first predicted pose when required. A physical return used by
two commands on the same scan is counted once. The audit matches the raw
beam to its own acquisition time, recorded mount and steering encoders.

| Clip | LiDAR-only commands | Distinct contributing endpoints | Within CAD tyre | Within existing echo envelope | Distance outside CAD, min / median |
|---|---:|---:|---:|---:|---:|
| Atrium | 13 | 24 | 0 | 0 | 31.1 / 34.0 mm |
| Corridor | 38 | 3,992 | 0 | 0 | 30.6 / 152.6 mm |

All 4,016 endpoints had an encoder sample within 45 ms. None intersects
the documented chassis box. Reversing steering sign as a diagnostic placed
only three atrium endpoints inside a tyre. The recording contains neither
a measured outline for the wheel housings at scan height nor a labelled
near-wheel target. It cannot assign these 51 decisions to specific objects.

| Replay on identical 45.384 s of translation requests | Depth guard | LiDAR-only | Combined threshold | Fraction of time stopped |
|---|---:|---:|---:|---:|
| Accepted `1ce60d9` | 45 / 2.244 s | 51 / 2.635 s | 2 / 0.097 s | 10.97% |
| Round 5 vehicle default, calibrated echo | 44 / 2.187 s | 51 / 2.635 s | 2 / 0.097 s | 10.84% |
| Strict CAD solid | 44 / 2.187 s | 842 / 43.197 s | 0 | 100% |
| CAD ray plus measured echo envelope | 44 / 2.187 s | 842 / 43.197 s | 0 | 100% |
| Raw laser, self-filter off | 44 / 2.187 s | 842 / 43.197 s | 0 | 100% |

The new positive-speed braking curve released one of the earlier depth
holds and preserved the other 97 held commands at their original timestamps.
At the 5% full-chain target, the time budget is 2.269 s. The LiDAR-only
holds already consume 2.635 s. The default's measured echo envelope extends
beyond nominal CAD. A nearby obstacle inside that margin can be masked.
The two CAD modes keep additional exterior returns and would paralyse both
recorded clips. The archive does not validate a replacement vehicle setting.
[Driver modes and geometry](../ros2_ws/src/rover_lidar/rover_lidar/wheel_returns.py)

In the CAD-ray comparison, 10,119 newly retained contributing endpoints
lacked two timely encoder samples, 19,148 fell outside the tyres' angular
silhouettes, and 52,697 lay between the scanner and the first modelled tyre
surface. The reported ranges of this last group were short by a median
8.2 mm in the atrium and 6.3 mm in the corridor. A further 1,433 crossed
the CAD centre ray while remaining visible under the driver’s full-bin or
same-wheel tests. The endpoint counts describe unique scan/bin pairs per
clip. They are not counts of independent obstacles.

A separate calibration check selects angular bins inside the predicted tyre
silhouette for **every** translating scan, irrespective of the stop decision
or observed range. A robust local fit estimates laser mount x/y and a common
reported-range offset from one clip. Each wheel contributes at most one
sample per scan. Fitting the atrium's 1,351 scan/wheel samples reduced
held-out corridor median absolute error from 10.67 to 3.46 mm (p90 from
23.78 to 8.13 mm). Fitting the corridor's 421 reduced held-out atrium median
error from 7.50 to 2.74 mm (p90 from 19.76 to 8.94 mm). The two fitted
mount-x shifts had opposite signs. Applying each fit to the CAD echo filter
on the other clip still predicted a stop on every translating command.
No fitted correction was applied to the vehicle configuration.

A surveyed lateral and fore/aft laser position, raw packet bearings,
measured steering, and the range to a stationary target of known position
would distinguish sensor bias from tyre/assembly geometry. A recording
with the area beside each wheel empty, followed by the same steering sweep
with a surveyed post just outside the tread, would establish what can be
removed while preserving that post.

To reproduce the four candidate rows, set `RUN` to the archived boot directory.
The stop audit has an explicit raw-scan override for each filter. Each
output includes its source fingerprint, clip digests, per-command causes
and exposure in nanoseconds. On a new raw capture the CAD modes use the winning
packet bearing when the driver’s companion cloud shares the raw stamp, frame
and bin layout and arrived by the paired scan/relay receipt. Delayed, absent
or malformed companions use the conservative angular-bin calculation. The
JSON counts these reconstruction paths for the full run. The tyre audit
below uses archived bin-only data and its corresponding stop JSON.

```sh
uv run tools/audit_d455_stops.py "$RUN" audit-labels --ref dfec08d
for mode in calibrated_echo cad_solid cad_echo off; do
  uv run tools/audit_d455_stops.py "$RUN" "audit-$mode" --ref working \
    --tyre-filter-mode "$mode" --reference-audit audit-labels/audit.json
done
uv run tools/audit_lidar_tyres.py "$RUN" audit-calibrated_echo/audit.json tyres-default.json
uv run tools/audit_lidar_tyres.py "$RUN" audit-cad_echo/audit.json tyres-cad-echo.json
```

## Accepted 1ce60d9 replay with odometry, empirical scans and braking

Both comparisons use the same command receipts, including turns and zero
commands. The translation denominator is 681 atrium inputs and 205 corridor
inputs. The two clips have 380 native images. Twenty-one are outside the
historical common flip/settling window and one lacks a bracketing pose within
100 ms in both odometry and the chassis transform. The candidate processes
all **379** poses in chronological order, including the 21 transition
exposures. The historical paired comparison contains 358 exposures, and
both selections contain the same 886 translating commands. The stamped
base-to-chassis transform was identity throughout this run. The robot's
attitude in odometry was not level. Interpolation uses the measured
positions and shortest quaternion arc at each exposure. The atrium pitch
range was −5.06° to −3.06°. The corridor range was −5.26° to +61.84°
(+39.88° maximum in the historical window).
The measurement error of those attitude estimates has no independent ground truth.
Each raw clip starts with empty elevation and obstacle memory. The archive
did not keep native depth between clips, so earlier accumulated obstacles
or earlier positive clearing rays cannot be reconstructed.

The native production pipeline confirms surface witnesses over consecutive
poses in odometry, integrates local elevation, confirms a positive lip
temporally and retains measured obstacles. Both its current-depth patch and
its velocity- and age-dependent guard brake contribute to the selector results.
Unseen floor did not slow any of the 886 recorded translations. No command
encountered a localized positive drop. The ten independent RGB appearances
had initial in-region native candidates in 5/7 chairs and 3/3 lower legs.
Temporal confirmation retained **2/7 chairs and 2/3 lower legs** at stride four.
Two chair regions contain no usable native return at full resolution.
No frame had a fully observed forward strip. There was one validated
gravity-constrained floor fit among 379 captures, outside the historical
window. Production retained current protrusions somewhere in view in 185/192
atrium and 147/187 corridor frames. Measured local floor provided clearing
rays in 93/192 and 106/187 frames respectively.

In the historical `dfec08d` selector, 221/886 translations stopped (24.94%).
On the same 45.384 s of command exposure, the stopped fraction changed from
11.146 s (24.56%) to 2.244 s (4.94%). Nine old stops persisted, 212 were
released and 36 newly engaged the distance-aware guard. Three contiguous
groups contain 7, 18 and 20 commands. The 45 depend on six earlier
native frames, indices 102, 109, 110, 114, 137 and 138 of the atrium sequence.
Their steer-path witnesses measured 30–51 mm above the chassis tangent
plane and later entered the blind zone. All six project onto continuous-looking
wood in RGB. The closest colour image was within 100 ms for two of six.
These are plausible false obstacles. No surveyed step or contemporaneous
physical contact measurement is available to classify individual returns.
The standalone precursor regression was much larger: using absolute gravity
height alone promoted apparently level wood to repeated marks on a roughly
4° biased attitude estimate. It held 638/886 requests. Cross-checking wheel
tangent, observed local relief and the distinction between a current mark
and retained odom geometry reduced this to the measured 45/886.

| First stage to stop translation | Atrium commands / time | Corridor commands / time | All commands | Command exposure |
| --- | ---: | ---: | ---: | ---: |
| Current native obstacle or lip patch | 0 / 0 s | 0 / 0 s | 0 | 0% |
| Retained D455 braking guard | 45 / 2.244 s | 0 / 0 s | 5.08% | 4.94% |
| Collision monitor, LiDAR sufficient | 13 / 0.635 s | 38 / 2.000 s | 5.76% | 5.81% |
| Collision monitor, only pooled LiDAR and depth cross its threshold | 2 / 0.097 s | 0 / 0 s | 0.23% | 0.21% |
| Command remained nonzero | 621 / 31.531 s | 167 / 8.877 s | 88.94% | 89.03% |

The 45 selector holds had median input speed 0.20 m/s and recorded odometry
speed 0.169 m/s. For the LiDAR-only rows the respective medians were
0.16/0.043 m/s in the atrium and 0.10/0.033 m/s in the corridor. Odometry
speed is a 40 ms backward difference in horizontal position. These are the
velocities for the historical drive. The vehicle never executed the candidate
brake commands. The atrium LiDAR row comprises seven short groups with a
median three retained points inside the polygon. The corridor row comprises
four groups with a median 352. The source of those close returns is unsurveyed.
All LiDAR-only hold groups had an upright flip state. The scan-time encoder
history had a sample within 45 ms throughout the sweep at the 500 equally
spaced phase checks used for this diagnostic. The corridor event's median
pitch was −3.85°. The larger tilt elsewhere in the clip does not explain it.
The two inputs that crossed the pooled threshold had median commanded and
observed speeds 0.20 and 0.206 m/s. None of the LiDAR-only or combined
events has an independent true-positive or false-positive label. D455-only
monitoring would slow 52 further commands; the fused monitor slowed 62.

The archive has 29,241 wheel messages and 5,815 raw scans. For each paired
scan the replay applies the driver's per-beam steering mask at acquisition
time, using the current D200 CAD offset, measured encoders available by scan
assembly, and the published tyre-echo calibration. The exact-stamp archived
`laser_upright` transform certifies scans accepted by the orientation relay.
The two clips contribute 396/346 registered scans with 189,768/171,001 wheel
echoes masked. Unmasked diagnostic scans would stop every translating request
in this particular replay. That stream is upstream of the navigation filter.

Future bags with an actual `/scan_upright` take precedence over wheel
reconstruction. Only the recorded `laser_upright` frame, exact-stamp relay
transform, fresh receipt and bracketed vehicle pose are accepted in that mode.
The selector brakes against the near face of each registered voxel. The
monitor receives one measured surface per odom cell on `/depth/collision`.
Feeding the selector's padded points to the monitor produced 33 additional
depth-only stops in this replay. Feeding the measured points removed those 33.

The monitor calculation independently reproduces stock Humble's planar motion
steps with the published swept-tyre rectangle, slowdown zone, actual range
and height filters, capture-to-command transforms and nearest prior scan.
Three points inside the static approach box trigger a stop. Future footprint
samples and the slowdown polygon require more than three. Depth alone added
zero downstream stops. The independent calculation omits executor scheduling
and a changed Nav2 plan after the first hypothetical stop. It cannot establish
closed-loop mission performance. The previous empty approach footprint topic
supplied no polygon in stock Humble. [Humble polygon implementation](https://github.com/ros-navigation/navigation2/blob/humble/nav2_collision_monitor/src/polygon.cpp)

The frozen stride-four production camera update, including odom confirmation,
elevation and retention, took 13.88/19.95 ms median/p95 in the atrium and
23.52/37.26 ms in the corridor on a Core Ultra 9 285H with one BLAS thread.
Other host simulations ran concurrently. LiDAR clearance, camera firmware,
DDS, monitor prediction, decoding and odometry interpolation were outside
this timing. The Jetson's per-frame cost and concurrent LiDAR rate remain
unmeasured for this change.

The following A8 tables preserve the earlier body-frame evaluation. Its static
mount model, mark persistence and cap on unknown floor differ from the
production replay above.

## What the recordings cover

The local `logs/vehicle_runs` archive contains 17 boot runs. Its only 10
December full bag runs from 15:11:48 to 15:21:40 KST. It contains 5,076
obstacle clouds and 5,076 floor clouds. Two escape clips from that run
contain 380 native depth images and 131 RGB images. Twenty-one depth frames
fall in the baseline flip/settling exclusion window, leaving 359 common
frames for the paired comparison. The new node can process fresh registered
frames on either face without a flip-state timer.
Two 9 December clips add 593 depth frames from the previous 50 mm mount.
The remaining 299-frame clip lacks the recorded chassis-to-camera transform.

The operator identified shoe impacts at 14:31:03 and 14:31:29 in
`20261210-140950`. The field notes report two shoes driven over, the depth
layer disabled, and 30–45 obstacle points already in the path without a rise
before either impact. This archive contains **zero overlapping RGB/depth
frames for either impact**. Event-specific detection lead time and the
candidate outcome are unmeasurable here. The notes also describe a corner
striking a chair leg without a timestamp. The chair observations below come
from a later clip. See the [field notes](08_plan.md).

## Earlier A8 evaluation of feet and chair legs

Ten hand-marked narrow regions in RGB clip `151956_escape` cover one
lower leg or foot per appearance. Chair legs are visible through a glass
partition. Some samples show the same object from successive viewpoints.
For each label, the nearest native depth exposure is within 9.7 ms.
The test projects native 640 × 480 depth through the recorded depth-to-colour
transform and RGB lens distortion, keeps the nearest sample at each colour
pixel, and selects returns in the region within the body-height envelope.
A hit means at least one matching 5 cm horizontal cell survived obstacle
persistence. It establishes spatial agreement; glass and occlusion limit
what can be inferred about the reflecting surface.

| RGB target | Sampled appearances | Baseline at stride 4 | Candidate at stride 4 | Candidate at stride 3 | Candidate at stride 2 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Chair leg | 7 | 2 | 3 | 4 | 4 |
| Pedestrian's lower leg / footwear | 3 | 3 | 3 | 3 | 3 |

Two chair regions had zero in-envelope returns even at native resolution.
The others contained 24–57 returns each. The trial measures marked cells
in visible regions, including ones to the side. Collision avoidance,
false-positive rate, and independent object-level recall require a separate
labelled driving trial. The archival RGB/depth streams contain zero exact
matching colour/depth exposure stamps, so this comparison scores stereo
geometry and persistence only. It cannot score the new driver's synchronized
RGB corroboration or the Viewer filters.

## Earlier A8 cap and stop measurements

At stride four, **123 of 218 translating frame/command pairs would slow to
0.12 m/s over unknown ground, and 16 would stop for a geometric hazard
in the commanded footprint**. The remaining 79 were already within the
unknown-ground cap. All 16 stops came from the first clip. Its
RGB shows a floor transition, a pedestrian, signs and chairs behind a glass
partition. The second clip includes a corridor and people. These event
clips were selected by recovery triggers, so their frequencies do not
estimate how often the rover would stop over a whole mission.

| Measured at native depth-frame cadence | 151956 escape | 152110 escape |
| --- | ---: | ---: |
| Eligible depth frames / fresh command pairs | 192 / 192 | 167 / 85 |
| Translating / turning only / zero commands | 165 / 25 / 2 | 53 / 15 / 17 |
| Translations eligible for unknown-ground cap / actually reduced | 149 / 123 | 53 / 0 |
| Frames with persisted obstacle / positive drop anywhere in view | 190 / 2 | 163 / 0 |
| Stops on the commanded sweep | 16 | 0 |
| Stops intersecting a persisted obstacle / positive drop | 16 / 0 | 0 / 0 |

All 359 eligible frames contained some below-plane returns. Two frames met
the current positive-drop geometry criterion anywhere in view, down from
31 at revision `dfec08d`. The two scenes have no surveyed drop labels.
An above-ground obstacle or a drop located outside the commanded sweep
contributes to the costmap without forcing a directed stop.

An earlier version promoted near-floor returns on global height and
persistence alone, producing 146 stops on the same 218 translation pairs.
The trace linked 144 of those 146 to native protrusion samples in the
intersected 10 cm support cells and retained 5 cm obstacle voxels. The
median of the per-frame median heights above the selected plane was 6.85 mm.
For 108/144 frames, even the 90th-percentile height was at most 20 mm.
For 100/144, recorded local odometry later placed the footprint over the
median implicated position within five seconds.

Revision `dfec08d` checked uncertain near-floor returns against neighbouring
surface geometry. Its 46 protrusion stops all had matching native samples.
Their median per-frame height was **14.2 mm**, typically 0.87 m ahead of
`base_link`. In 20/46 frames, the 90th-percentile height was at most 20 mm.
The rover's recorded footprint later overlapped the median position in
27/46 within five seconds. Repeated frames can observe the same location.
Its seven additional stops used positive-drop geometry. The current method
also checks local height intervals, the upper surface in mixed cells and
neighbouring angular support for a lip. All 16 current frame-level stops
had native protrusion samples. Their median per-frame height was 16.5 mm.
In 7/16 the 90th-percentile height was at most 20 mm. Local odometry later
placed the footprint over the median location within five seconds for
11/16. These remaining holds could include shallow sills, floor
irregularities or stereo errors. Overlap with the actual trajectory does
not establish a contact-free crossing.

The full bag contains 9,955 unstamped `/cmd_vel/autonomy_selected` messages.
That historical topic carries the steering-limited normal or recovery twist
after arbitration, before collision monitoring. Each eligible image is
paired backwards to the latest recorded command at image arrival. All images
used here arrived within 82 ms of exposure. The first clip's prior-command
age p95 was 51 ms. The second clip included command gaps up to 7.80 s;
82 frames without a command less than 350 ms old were excluded. The published
footprint was 0.52 × 0.54 m in all 2,907 samples.

Counting instead at command cadence, 1,108 commands fall inside the two
raw-depth windows (79.7 s total). Of those, 1,107 had a preceding eligible
depth frame younger than 350 ms. Among 886 translating commands, 811
qualified for the unknown-ground cap, 512 would actually be slower, and 75
intersected a persisted above-floor obstacle. No directed stop in these
clips used the current positive-drop criterion. No counterfactual outcome is assigned to the
remaining 8,847 commands outside the raw-depth windows. These are offline
policy outputs on the original path; the trajectory under the new policy
has not been observed.

## Earlier A8 event review of the December 10 clips

At revision `dfec08d`, **221 of 886 translating commands would stop
(24.94%)**, compared with **75/886 (8.47%)** under the revised geometry.
The atrium clip fell from 221/681 (32.45%) to 75/681 (11.01%). The corridor
clip stayed at 0/205. Seventy-one old stops persisted, 150 cleared,
four new stops appeared, and 661 commands continued in both runs.

Consecutive stop decisions originally formed 27 runs, all in the atrium
clip. The longest spans 30 commands. Together they use 56 distinct depth
exposures. Weighting each decision by its interval to the next command or
clip boundary, capped at the 350 ms command lifetime, gives 11.15 stopped
seconds out of 45.38 s (24.56%). The revision produced nine stop runs
and 3.75 stopped seconds (8.26%). Multiple commands can depend on one frame.
The atrium accounted for 34.51 s of the translation requests. Its stop-time
share fell from 32.30% to 10.87%. The corridor contributed the other 10.88 s
and had zero stops in both versions. The pooled result meets the 10% target
on these recovery-triggered windows; the atrium alone still exceeds it.

Each [annotated group](../tools/d455_stop_labels.csv) has an evidence
sheet showing every implicated depth exposure, the nearest native RGB
image, and the footprint cells swept by the actual commands. The timestamped
RGB overlay uses both camera calibrations and planar odometry to compensate
for rover motion between exposures. The nearest colour exposure was within
100 ms at least once in 17/27 stop runs. Only 7/27 runs met that condition
on every depth exposure. Moving objects can shift independently of the rover.

| Visual review, weighted by commands | Commands | Stops at `dfec08d` | Current stops |
| --- | ---: | ---: | ---: |
| Continuous-looking floor at the implicated location with RGB within 100 ms | 70 | 62 | 21 |
| Continuous-looking material with a larger RGB time offset | 103 | 100 | 36 |
| Floor transition with unsurveyed height | 10 | 9 | 2 |
| Apparent drop without an independently visible lower surface | 22 | 22 | 0 |
| Mixed drop and above-floor geometry | 8 | 8 | 0 |
| Transient slotted object occluding the near view | 16 | 16 | 12 |
| Occupied cell without a matched native point in its swept grid bin | 4 | 4 | 0 |
| Commanded path outside the forward-camera view | 5 | 0 | 0 |
| Newly stopped floor transition reviewed after the change | 4 | 0 | 4 |
| Other continuing commands outside the visual control sample | 644 | 0 | 0 |

The eight time-qualified no-stop controls and 62 stops over visibly
continuous floor support a comparison against **RGB appearance**. The
revision released 41/62 of those stops and retained all eight no-stops.
The only newly stopped commands came from depth exposure 77 at 15:19:42.867.
Its 15 retained native samples project along the stone-to-wood transition.
The nearest RGB exposure was 114 ms later. No measurement establishes
whether stopping there was warranted. In contrast, 12/16 commands still
stopped during the transient near-camera occlusion, including the frame
within 5.3 ms of RGB. Which part of the moving object occupied the path
remains uncertain. These labels were used to diagnose the change and do
not constitute an independent field holdout. The
recordings have no survey of shallow hazards in those cells. Physical
false-positive rate, missed-hazard rate and sensitivity remain unmeasured.
The visible shoe in a hallway control crossed in front of the camera
during a reverse command. No rear camera coverage is available for it.
The 17 no-stop control commands were selected from the original revision
by time coverage or close RGB timing before inspecting their images.

Recreate the timestamped JSON, RGB/depth sheets and local HTML index with
the [event audit](../tools/audit_d455_stops.py). The second command compares
a worktree change against the same timestamps and frozen appearance labels.

```sh
uv run tools/audit_d455_stops.py /path/to/20261210-151147_boot logs/audit-reference --ref dfec08d
uv run tools/audit_d455_stops.py /path/to/20261210-151147_boot logs/audit-current --ref working --reference-audit logs/audit-reference/audit.json
```

## Earlier A8 floor evidence and CPU

At analysis stride four, the 105 mm mount agreed with nominal floor height
within 20 mm on **46,918 of 530,961** sampled rays (8.84%). The denominator
is rays that would hit floor inside the straight swept width, beyond the
configured optical minimum and within 1.2 m ahead of the lens. This measures
height agreement with the recorded mount, not surface reflectivity.
With a 6 mm mount-height tolerance, RANSAC found a plausible local plane in
236/359 frames. The required strip
still contained occupied or unobserved cells in every frame, including when
the candidate sampled at stride two. The baseline emitted clearing rays in
359/359 frames. The candidate emitted at least one supported clearing ray in
96/359. Partial clearance remains useful to the costmap when either wheel
track lacks sufficient evidence to drive forward.

| Native clip | Lens height | Scored frames | Baseline p95 (ms) | Candidate stride 4 p95 (ms) | Candidate stride 3 p95 (ms) | Candidate stride 2 p95 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 203823, 60 s extract | 50 mm | 296 | 14.77 | 7.97 | 6.48 | 11.63 |
| 205043, 60 s extract | 50 mm | 297 | 15.01 | 7.28 | 7.90 | 12.18 |
| 151956, escape | 105 mm | 192 | 8.75 | 4.46 | 6.74 | 10.29 |
| 152110, escape | 105 mm | 167 | 11.37 | 5.29 | 6.74 | 14.20 |

Times are per-frame wall time on a Windows Core Ultra 9 285H with a single
BLAS thread. The timed region includes image scaling, deprojection, marking,
ground/clearing decisions and persistence. Quantiles vary with workstation
load across separate runs. Baseline timings are from the stride-four pair.
These measurements exclude the RealSense firmware/SDK, ROS transport, RGB
confirmation, Nav2, and the Jetson. Profile those together while recording
LiDAR rate, dropped input frames, camera age and CPU before changing the
vehicle's stride or native resolution.

The full 15:11 bag has 592 LiDAR status samples. Its median was 10.00 Hz and
the minimum was 1.91 Hz. The cumulative CRC counter rose from 1 to 101.
Those numbers establish the load-test baseline. They do not identify CPU load
as the cause of the scan-rate drops. A separate workstation microbenchmark of
the optional RGB projection, colour-edge comparison and voxel grouping with
4,096 input points measured 1.99 ms median and 3.67 ms p95 across 240 warmed
iterations. DDS copies, TF lookup and camera filtering were outside this timing.

## Close corridor laser returns

In `152110_escape`, LiDAR alone produced a zero command in the candidate
collision-monitor replay on 38 commands, using 20 distinct scans. Counting
each contributing scan bin once gave 3,992 endpoints. The current footprint
already contained enough points on 36 commands. The first projected footprint
reached the threshold on the other two. The bag contains the raw scan and
upright-frame transform. The filtered scan and the physical source of each
return were unavailable.

The recorded chassis-to-laser transform placed the scan plane 77.2 mm above
the axle, matching the LiDAR configuration. That is 177.2 mm above a level
floor at nominal wheel radius and 40.8 mm above the CAD cover. The recorded
base-to-chassis transform was identity during these scans. The IMU mounting
rotation came from estimator configuration. Its translation was a placeholder
and the bag had no static transform for the IMU frame.

All 3,992 beams had an encoder measurement within 14.7 ms of acquisition.
None intersected the CAD tyres or their enlarged return envelope at those
steering angles, even using the 103.1 mm lug radius plus the 24 mm radial
allowance and a 48 mm axial half-width. The recorded 107 mm steering offset
would mask 17 of them using the same projector. The corrected CAD offset is
102.5 mm. A total of 1,550 endpoints fell inside the chassis outline in plan
view, all above its modeled solid volume. Median return range was 17 cm.

No synchronized RGB or native depth view covered a contributing point. If
each endpoint is held fixed in odometry across all 188 depth images, 2,672
enter the usable depth field of view. None had a native return within 3 cm.
For 2,660, all nine neighboring camera rays measured farther in at least one
exposure. Repeat laser views also failed to establish a unique stationary
or chassis-fixed return. The recording cannot distinguish a transient object,
an unmodeled fitting, or a reflection at these locations.

### Repeat views of the 51 LiDAR-only holds

For each contributing endpoint, the December 10 audit looks for a return at
least 5 cm farther on **all five neighbouring beams on three consecutive
revolutions** within 3 s. It tests the same chassis bearing and the same
position in odometry, accounting for the time of each beam. The room test
limits sensor displacement to 15 cm and scan-plane separation to 1.5 cm.
Missing beams provide no evidence. Counts below are unique scan bins.

| Clip | Commands / scans | Endpoints | Fixed room contradicted | Also within 3.5 cm and 5° of original sensor pose | Rigid chassis contradicted | Chassis contradicted with all steering angles within 2° |
|---|---:|---:|---:|---:|---:|---:|
| Atrium | 13 / 7 | 24 | 24 | 2 | 17 | 1 |
| Corridor | 38 / 20 | 3,992 | 3,992 | 3,632 | 3,987 | 2,333 |

In the corridor, 3,926 endpoints lay within 25° of the front or rear axis.
Both sectors returned at least 30 beams inside 28 cm for 15 consecutive
revolutions spanning 1.41 s. All endpoints in both clips were at least
15.1 cm above the nominal floor using recorded tilt. RGB showed a person
entering view about 3 s after the first corridor stop. The camera did not see
the contributing beams at acquisition. The corridor evidence favours a
transient near the rover. It cannot distinguish clothing, a moving fitting
or an intermittent optical return. The seven atrium scans were too sparse
to attribute to the same event or mechanism.

Docker raycasts replayed the corridor trajectory and scan timing against two
panels. With simulated range noise and dropout, the audit wrongly rejected
12/3,817 fixed-room endpoints and 0/3,817 chassis-mounted endpoints under
their respective models. When the panels disappeared after a 1.4 s window,
3,702/3,817 endpoints contradicted both models. These counts assess the
method on opaque panels. They do not identify material from signal intensity.

Run the [source audit](../tools/audit_lidar_sources.py) with the saved
calibrated-echo command audit. The second command uses the same tool in
the Humble sim image with the checkout and output directory mounted.

```sh
uv run tools/audit_lidar_sources.py field "$RUN" audit-calibrated_echo/audit.json audit-sources
python3 tools/audit_lidar_sources.py controls audit-sources/152110_escape.npz audit-sources/corridor-controls.json
```

## Reproduce

From the worktree containing this change, point the following command at the
read-only vehicle archive. The [replay tool](../tools/replay_d455.py) reads
baseline code and config directly from commit `2998556`. Each pair uses
identical native samples, intrinsics, recorded roll, camera offset and wheel
radius for that capture. Per-frame geometry uses calibrated intrinsics even
when the clip recorder sampled camera metadata less frequently than images.
ROS message scheduling, hardware driver changes, post-processing and vehicle
dynamics lie outside this comparison.

```sh
uv run tools/replay_d455.py /path/to/logs/vehicle_runs --candidate-stride 4 --output stride-4.json
```

Repeat with `--candidate-stride 3` or `2`. Add `--frame-trace` for matched
timestamps, commands and the native heights in swept obstacle cells. The
JSON includes counts at both frame and command cadence, per-label voxel
matches, clock skew, floor rays and latency percentiles. To
resolve the original incidents, a paired recording must cover the approaches
and include native depth, RGB, synchronized calibration and motion timestamps.

To rebuild the timestamped comparison, first run the frozen implementation,
then reconstruct the current selector, monitor inputs and per-source exposures.
The JPEG sheets include the RGB/depth views at the original native capture
that last witnessed a retained mark. The JSON keeps the odom cell, raw clock
values and merged sensor contributions for each affected command.

```sh
uv run tools/audit_d455_stops.py /path/to/20261210-151147_boot baseline --ref dfec08d
uv run tools/audit_d455_stops.py /path/to/20261210-151147_boot candidate --ref working --reference-audit baseline/audit.json
```
