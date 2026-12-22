# Plan and decisions

**14 December · one/drive · HOLD**. The [One plan](../ONE_PLAN.md) selects
a single scan-driven pilot for mapping, GOTO, EXPLORE and session HOME.
The existing drive, sensor, estimation, depth and guarded command path
remain. The [production graph](../ros2_ws/src/rover_autonomy/rover_autonomy/one_launch.py)
owns the active nodes. Earlier Nav2, SLAM, map resume and patrol entries
below describe the capstone reference. The [field register](../PAST_PROBLEMS.md)
records the evidence limits. No vehicle deployment or motion is cleared.

## Supervised field session, 15–16 December 2026

The operator authorized individual field tests and deployment in this
session. General release remains on HOLD. All times below are KST. The
onboard MCAP IDs in this first table start with `20261215-`. Distance and pose come from
the rover estimate unless a row says otherwise.

| Run | Observation and limit |
|---|---|
| `230748_boot` | EXPLORE → RETURN → DONE, about 1.2 m cumulative travel and 1.6 cm estimated HOME error. Short operator-bounded tour. No evidence of reaching the space behind the bin. |
| `232238_boot` | Free map area grew from 11.48 to 18.08 m². RETURN failed. |
| `232650_boot` | Operator reported rear contact during reverse travel. The scan gap interrupted the test. Neither the contact time nor the object was independently measured. |
| `234042_boot` | Median estimated body tilt 5.89° and fitted grade 5.83° across 217 paired samples with steering feedback. The axle fit shares the attitude estimate. Absolute grade needs a surveyed reference. |
| `234455_boot` | Operator rotated the idle rover slightly right. The next seven seconds yielded 71/71 passing local floor samples. No autonomous turn occurred. |
| `235119_boot` | With `3b37ebd`, GOTO 0.32 m advanced about 0.15 m before the trial monitor stopped on sparse floor. Right-front returns in the local x=0.225–0.28 m, y=−0.30–−0.26 m window appeared in 22/196 late scans and 0/1,926 initial scans. A sync read failed while parked. A subsequent torque-off 1,000-read check had no failures. The intermittent fault is unresolved. |

**Decision.** Keep the [physical entry check](../ros2_ws/src/rover_autonomy/rover_autonomy/one/front.py)
and [selector restriction](../ros2_ws/src/rover_autonomy/cpp/recovery_node.cpp)
in the camera-equipped autonomous graph. The operator retains independent
Layer 0 control. Unsupported reverse and sideways recovery remain unavailable
to autonomy. The simulator's ordinary profile does not exercise this
restriction. The single look away from an obstructed outer strip and the
short first leg in `466bc50` have replay and synthetic evidence only.
Two pre-turn excerpts requested a right turn. Other recordings still
selected lateral viewpoints when retained marks obstructed the straight
route. An entry check does not certify the rest of the path.

Before the next supervised drive, identify the right-front returns and
check the drive link under load. Retain the calibrated tyre envelope.
Unresolved items include floor availability during travel, contact-free
return, coverage behind the bin, moving-proxy avoidance and inverted travel.
The [field register](../PAST_PROBLEMS.md) still applies.

### 16 December follow-up · HOLD

#### Steering and occlusion at 02:43 KST

In `20261216-024303_boot`, the deployed `88e9783` started EXPLORE at
02:43:59. Estimated yaw increased by about 13 degrees. Centre displacement
stayed below 16 mm. The initial turn blocker was a right-rear LiDAR return.
After the turn, the D455 marked the left edge of the forward corridor
in all 125 frames between +2.5 and +15 seconds. The operator channel
confirmed cancellation at 02:44:14. The rover did not reach the bin or
complete a return.

The right-rear cluster appeared during steering. A second cluster near the
front left survived the same filter at near-zero steering later in the boot.
Fitting a common scanner translation and range bias on separate sections
gave similar lateral offsets but increased median held-out absolute error
in both directions. Keep the mount unchanged pending independent measurement.

The experimental `1514ebc` removed returns after a rising range profile
behind the projected tyre. A synthetic narrow obstacle closer to the
scanner could produce the same profile. **Do not activate that build.**
In `f50bd5d` the [driver](../ros2_ws/src/rover_lidar/cpp/lidar_node.cpp)
reports unresolved bins separately and keeps those measurements in the
external scan. In an unpublished live EXPLORE run the final candidate
held on every one of 103 decisions. No physical motion test of either
candidate took place. The source of the returns remains unresolved.

The [planner](../ros2_ws/src/rover_autonomy/rover_autonomy/one/route.py)
checks alternative first headings. The [pilot](../ros2_ws/src/rover_autonomy/rover_autonomy/one/pilot.py)
can revisit a side view in ordinary frontier pursuit or face a retained
object behind it for a fresh observation. Both require a clear sweep.
The [session](../ros2_ws/src/rover_autonomy/rover_autonomy/one/session.py)
reports prolonged blocked HOME or GOTO as failure when measured progress
is absent. This does not establish contact-free return or permit
unobserved translation.

#### Earlier field runs

- `20261216-004237_boot` received a GOTO at 00:53:30. A blocked pivot
  was followed by loss of the route. The mission failed after 22.4 s.
  The motor bus reported a sync read retry at 00:56:26 with no wheel
  motion requested. The next status was ready. The intermittent cause
  remains open.
- `20261216-010643_boot` ran `1e30d8a`. Station requested EXPLORE at
  01:07:57. The estimate advanced about 0.21 m and yawed left about
  90 degrees. A right-front scan hit near (0.266, -0.234) m interrupted
  the first leg. After turning, the camera faced a seated person and
  chair wheels. Right-rear returns near (-0.29, -0.18) and
  (-0.27, -0.22) m appeared with steering already near 49 degrees.
  Their origin is unresolved. Do not erase these returns as tyre echoes.
- `accad40` rechecks a sudden detour on the next map update and evaluates
  the [signed tyre sweep](../ros2_ws/src/rover_autonomy/rover_autonomy/one/front.py)
  before considering an [alternate route](../ros2_ws/src/rover_autonomy/rover_autonomy/one/route.py).
  In replay the command stayed zero from +4.72 s through the recheck
  and resumed towards the first target at +5.02 s. Replay cannot predict
  observations after the trajectories diverge. The change also distinguishes
  a temporary hold from a failed mission and keeps duplicate EXPLORE
  commands from resetting the session.
- `20261216-011858_boot` started `accad40` parked. At 01:19:03 the
  drive reported critical battery. The last Pico report before the
  shutdown command was 17.32 V for the pack. No individual cell
  measurements or cause of the voltage decline were established.
  No movement was requested on this release. Verify power, motor link,
  recording closure and a clear supervised course before another run.
  Reaching the space behind the bin and returning without contact
  remain open.

- After the battery swap, `20261216-012549_boot` on `accad40` started
  EXPLORE at 01:26:47. Map free area rose from about 12.9 to 16.0 m².
  No reachable frontier led to RETURN. At the last pose, the nearest
  retained cell was 459 mm from the centre, left of the nose. The same
  odometry cell matched one of 4,206 obstacle output frames, after native
  temporal confirmation. It remained in all 179 subsequent snapshots
  including the first at 01:27:00. The camera could no longer see that
  patch. The return was cancelled at 01:31:56. One more motor bus retry
  occurred at 01:33:07 while parked.
- In 12 recordings a small isolated depth patch near the image edge
  coincided with left-front steering below −45° in 147/682 samples,
  versus 0/4,276 with absolute steering below 10°. Count at least two
  pixels at 350–480 mm and over 55 invalid zeros in columns 151–159,
  rows 66–75 of the 160×120 depth sample. Of those 147 matches, 146 came
  from one run. The association cannot identify a wheel or prove vacancy.
- `93e2aa9` projects retained marks once after scan correction. With
  explicit lip data and no nearby lip, the [pivot check](../ros2_ws/src/rover_autonomy/rover_autonomy/one/front.py)
  checks the requested arc against retained objects. A local drop or
  unavailable classification keeps the circular hold. The [pilot](../ros2_ws/src/rover_autonomy/rover_autonomy/one/pilot.py)
  can take a measured side leg en route to HOME or GOTO. The last parked
  map and scan from `012549_boot` produced a left pivot in offline replay.
  On `20261216-013628_boot` steering aligned after restart. An unpublished
  EXPLORE run using live sensors and the estimated prior mark gave zero
  motion commands across 80 scans, including holds at the right rear.
  Restart reset the local map. Physical departure and return remain open.

- `26bd672` checks both ends of each signed turn and any intervening
  tyre corner bearing. This removes the angular sampling allowance while
  retaining the footprint and radial margin. When an exact object and its
  raster cell coincide, only the original location participates in the
  classified pivot check. Unpaired returns, drops, translation guards
  and the independent collision monitor remain. A blocked leg can try
  shallower connected approaches and reduce yaw rate to finish a short
  arc inside the prediction horizon. A forward staging step checks drops
  over that step plus the monitor horizon and checks destination clearance.
- In `20261216-014842_boot`, a parked startup failed initial alignment.
  The MPU reported a dominant acceleration tone near 10 Hz and x-axis
  standard deviation about 0.196 m/s². The [initial alignment check](05_estimation.md)
  in `3a47e51` aligned on replay after 1.045 s. Python and native results
  agreed for 1,202 IMU inputs. With simulated stationary wheel feedback,
  adding 0.015 rad/s yaw motion for half a second before alignment caused
  about 2° of drift over the next five seconds. The vibration test cannot
  distinguish arbitrary motion from sensor bias.
- `9de0a0c` allows GOTO to use the measured forward exit while another
  side leg is suppressed. Twelve simulated HOME/GOTO runs reached their
  targets with instantaneous odometry and continuously observed flat floor.
  These are six mirrored cases with one or two fixed returns, without
  hardware latency. They do not establish a way out of the current pose.

- `20261216-020055_boot` started the verified `9de0a0c` release with
  E-STOP engaged. Initial alignment completed and upright scans,
  odometry, depth processing and map updates resumed. The estimate
  shifted about 2° from the first parked sample and spanned about 0.19°
  over the final ten seconds of the first 37 samples. A camera check
  gave 0/41 passing floor observations without wheel feedback. A separate
  unpublished EXPLORE calculation with the prior left-front estimate
  and live sensors produced zero motion on 34 scans, including a
  right-rear LiDAR hold. No drive commands or physical tour on this boot.

## Core question and principles (decided 2026-12-11)

**Core question.** Can this small, flip-tolerant rover explore unknown real
space and return home with no human help, and how do we prove it on the
vehicle? Every task is judged by whether it helps answer this; work that
does not is deferred.

**Principles.**

1. *Move like a person.* Predict people and obstacles and adjust speed and
   path early, step aside with the swerve base, keep going. Stopping is the
   last-resort safety layer (collision monitor), not the normal response.
   When uncertain, move to find out (approach slowly, look from another
   viewpoint) rather than wait. Measured by stop-time fraction, hard
   decelerations, minimum distance to people and time to goal.
2. *Inverted driving is the baseline.* After a flip the rover judges
   whether localisation and mapping still work with the LiDAR (centre of
   the lid) now near the floor. If they do, it keeps exploring; if not, it
   retraces the path it already drove back home and resumes if they
   recover. Flip state selects frames and signs only and never gates the
   wheels.
3. *One complete package.* All features run together by default and are
   validated together. A feature that hurts on real data is fixed until it
   helps, not switched off. Hardware differences (GPU, models) are detected
   automatically; only the simulation and vehicle profiles differ.
4. *Real data decides.* Simulation is a tool. Every change keeps the real
   D455 replay at no added stops or slowdowns, and the vehicle test day
   (measured ground truth, interventions per 15 min, people and flips)
   is the evidence that counts.

None of these principles is yet demonstrated on the vehicle; status is
tracked in the roadmap below.

## D455 retention rebuild decision, 2026-12-12

Keep depth for early shoe avoidance. Exclude tyre-occluded rays from marking
and clearing. Both costmaps consume one replaceable object snapshot; remove
the global low-mark accumulator. Current confirmed measurements alone feed
the collision monitor. Registered hidden shoes remain in planning and the
swept guard, allowing separation while preventing intersection. Positions
past the base registration tolerance stay in planning and become inspection targets. Reobserve
while moving and require two unobstructed floor views before withdrawing a
shoe. Timeouts and overhead scans cannot clear it.

[Runtime contracts, replay denominators and qualification gaps](d455_retained_objects.md)

## Jetson CPU budget decision

The parked baseline and the per-subscription probe point to ROS receive
overhead as well as algorithm cost. Move MPU, LiDAR, localization health,
drive and command selection to C++ in reviewable units. Preserve drive as
an independent Layer 0 process. Vehicle and sim companions run in three
role processes, each with a shared TF buffer. Keep the estimator pose and TF at
25 Hz and limit Station pose lookups to 10 Hz. Use the existing automatic
GPU selection for depth and people, with the CPU fallback available.
[Measurements and acceptance targets](03_setup.md#jetson-compute-measurements)

The MPU, LiDAR, localization health, recovery selection, D455 depth and
Layer 0 drive run as native nodes in the launch graph. The Python drive is
the equivalence reference. The single companion hit
1.07 cores on Jetson and delayed mission callbacks. After the split at
`e4f3312`, the vehicle passed step D and used 3.94 parked cores, including
2.15 across the three companions. Companions respawn by role. Layer 0
retains its own command timeout, E-stop and manual flip state. The standalone
selector has an independent executor and TF buffer. It takes scan, TF and
command callbacks out of the mission/flip companion. The extra native TF
subscription and DDS participant have a cost. Measure the net effect with a
matched parked and active run. [Selector runtime](06_autonomy.md#recoveries)

Reduce repeated work in the companions. The selector shares the exact-stamp
depth pose between the guard and reobserver. Depth looks up the laser plane
when there are confirmed obstacle candidates. Station requests a preview when
a depth viewer connects. Throttle estimator diagnostics independently of the
flip stream and keep mission and drive heartbeats at their control cadences.
The changes reduce callback work. Jetson core savings still need measurement.
Verify re-entry into a running mission, recorder finalization, sustained
control and upright and inverted scan health under Humble. The host replay
checks the depth effect on recorded commands. Closed-loop behavior and
CPU use on Jetson still need measurement.

The Layer 0 port preserves the configured rates, command deadlines and
commissioning cap in the existing drive parameters. The host comparison covers
steering limits and alignment, both faces, stale command readers, E-STOP, bus
faults, and battery cut-off and clear with the same inputs and bus feedback.
Humble integration, USB/servo behavior and matched Jetson CPU timings still
require qualification. [Deploy and safety checks](03_setup.md#layer-0-safety-checks)

### Deadline and delivery budget, 2026-12-12

The latest MAXN_SUPER observation reported 77–99% use on six CPU cores and
0% GPU use during the sampled interval. The collision monitor reported
depth 0.3–5.6 s old, the escape selector reported an unavailable scan, and
the controller missed deadlines. The rover owner reported nvblox and Isaac
ROS absent. Qualify the native CUDA depth work with its CPU fallback and
keep TensorRT automatic for people detection. Reduce MPPI rollout count,
local costmap area, video work and diagnostic recording volume. Keep the
prediction horizons, collision inputs, steering critic and people critic.
The merged profile keeps the stall fix's controller cadence and action
acknowledgement window. Sustained 10 Hz remains a qualification goal once
matched runs establish deadline headroom.
[Latency targets, estimates and vehicle procedure](06_autonomy.md#latency-acceptance-on-jetson)

The offline `20261210-151147_boot` replay found zero added depth stops and
zero added slows over 1,108 commands in the two clips. Continue with matched
Jetson runs on both faces. Confirm actual consumer freshness, the full
stack's CPU and GPU headroom, smooth closed-loop paths and a replay from a
new recording before calling the budget met.

### Moving SLAM budget, 2026-12-12

Run F's bag TF timing and live consumer reports diverge under load. The
live probe still missed the moving TF cadence target. Reduce Karto's local
correlation workload and the rate of map rebuilds while retaining loop
closure and the scan-stamped flip adapter. Use the existing health loss
boundary for brief map lag on a running leg when the scan and correction
remain usable. Upright exploration uses its degraded speed limit during
this interval. Moving TF cadence and fit accuracy on the Jetson, coverage
and loop closure in repeated aisles, inverted behavior and closed-loop
mission recovery still require matched runs.
[Evidence and acceptance](06_autonomy.md#moving-slam-timing)
Keep native drive, localization, SLAM and command delivery at the front of
the CPU queue. Run depth, people, video and logging at lower priority and give
each recorder an independent executor. Cap people inference at 2 Hz with the
existing 1 Hz CPU fallback. The scan continues to govern plane coverage when
depth is late or missing. Require a nonzero, age-proportional slowdown when
the scan is current and depth age is the sole reason to slow. Verify that
behavior with the integrated depth and command changes.
[Process priorities and deployment](03_setup.md#deploy-and-run)

The `20261212-025550_F_explore_latency` live capture averaged 5.61 busy cores
over 100 available samples in its 180 s window. It measured map-to-odom at
7.11 Hz, controller output at 7.67 Hz and 60 controller deadline warnings.
The readable prefix of the unfinished main bag reports 2.33 Hz map-to-odom,
59.4% zero monitor-output messages during goals and 53.3% goal stopped time.
The measurements cover different windows and subscribers. Per-process CPU
was absent. TensorRT produced 156 recorded people-detector messages in that live
window (0.87 Hz), with mean inference wall time of 67.6 ms. The 3-to-2 Hz cap
could remove about 68 ms of inference wall time per second at the old cap.
The archive cannot convert that estimate to CPU cores or quantify scheduling
and bag savings. Use a matched process profile for that comparison.

Qualify a closed-bag run with the whole package active. Require map-to-odom
at least 8 Hz, fewer than 10% explicit zero messages on `/cmd_vel/nav` during
goals and less than 20% goal stopped time in `run_report.py`. The LiDAR-only
`20261210-151147_boot` reference covered 62.0 m at 0.105 m/s mean, with 11.6%
goal stopped time. Compare distance, speed and stop fraction on a matched route.
### Companion work admission, 2026-12-12

Keep the TensorRT-first NanoDet path and defer typed RGB deserialization until
an image is due. Keep watched video and MP4 on the shared H.264 encoder, with a
lower target cadence for unattended RECORD. Subscribe to wheel feedback for
connected control pages. Batch Pico serial reads and sample the recorder byte
counter less often. These changes leave the bag allowlist, battery publication
cadence and Station command handling in place.
[People setup](03_setup.md#packaged-people-detector) · [Video and recording](07_data_and_logging.md#video)

The MAXN_SUPER E-STOP snapshot showed 81–98% use per CPU core, 0% GR3D at
306 MHz, and 0.55 core for the Station/video/Pico/recording companion. It
also showed 0.30 core for people. That sample did not identify the active
video demand or the cost of each callback. Isolated results below use the
archived `20261210-151147_boot` capture and a Windows host unless stated.

| Work | Evidence and expected savings |
|---|---|
| People | 68 camera stamps matched the archived CDR payloads. Before and after NanoDet inputs matched on every frame, including when resized to the current vehicle RGB profile. Preprocessing CPU fell from 5.51 to 2.76 ms/frame, about 0.008 core at 3 Hz on the host. One-thread OpenCV processed a frame in about 78 ms and yielded 19 person boxes across the 68 frames. At 15 Hz input and 3 Hz inference, up to 12 full ROS `Image` deserializations per second are avoided. Actual DDS and TensorRT CPU savings on Jetson need measurement. |
| Station | Removes the wheel subscriber between control connections. The earlier isolated Jetson wheel receive probe suggests about 0.07 core with no control viewer. A connected control page still receives wheel feedback. Shared TF, map and other status reception can contribute to the parked total. |
| Video | With neither a viewer nor RECORD, there is no RGB subscription or encode. While watched, excess RGB frames skip typed deserialization. For an unattended recording, the archived RGB FFmpeg/libx264 proxy dropped from 1.99% to 1.07% of a host core at 8 vs 4 fps. GStreamer and Jetson savings need measurement. |
| Pico | A 52-byte serial line took one buffered read with the full line available, down from 52 single-byte reads. The host fake-port saving was about 0.0002 core at 20 lines/s, excluding serial-driver cost. |
| Run recorder | Session and bag bytes use one traversal. After the bag opens, one traversal every five seconds replaces one session and one bag traversal every second. Both versions took about 1.06 ms per sample on the archived tree, or roughly 0.0009 host core saved by the lower polling rate. Platform and status messages keep their existing cadence. |

The archived D455 regression gave **0 added stops and 0 added slows over
1,108 commands** across both clips. A fresh all-features run must report
`map -> odom` at least 8 Hz, command zero under 10%, and goal stopped under 20%.
On the archived LiDAR-only baseline, `run_report.py` measured 61.98 m at
0.105 m/s mean speed, with `map -> odom` at 20 Hz, monitor output zero on
4% of goal commands, and 11.6% goal stopped.
The parked CPU split, live TensorRT selection, Station video and MP4 on Humble,
and the active run targets remain unverified for this change.

## Integrated exploration regression

### Vehicle step G flip and retrace

The open MCAP in `20261212-025550_G_flip_retrace_blocked` has a truncated
tail. Complete records cover the flip, HOME and terminal failure. Align
the journal with capture stamps and wheel-write reports. The approximate
times below are local on 2026-12-12.

| Event | Recorded evidence and inference |
|---|---|
| 03:13:33 to 03:13:38, map jump | A brief upright classification at 03:13:33.769 triggered B5. It applied 4.5 cm with 59.5% inliers. Inversion settled at 03:13:37.269. Native SLAM's first inverted pose `(0.650, 0.413)` at 03:13:38.296 differed from the carried pose at that stamp by 35.3 cm and 28.0°. A second native pose differed by 26.9 cm. The odometry estimate had already moved 11.6 cm by the first native fit and 28.0 cm by retrace, from the pre-flip sample. The flip was reported as in place with E-STOP held. |
| 03:13:39, second landing skip | The old skip reason combined scan, TF and fit failures. Eleven inverted relay scans reached the recorder before the logged deadline, 105–155 ms after capture. The bounded matcher accepted zero using nearest archived odometry on the pre-landing map, with either the carried B5 or the recorded native prior. This supports weak or ambiguous registration. The sparse archived TF stream cannot determine which scans had exact TF in the adapter. |
| 03:14:00 to 03:14:03, map HOME | The bag includes an initial HOME plan, then the journal shows three GridBased no-path results. Both costmaps used the same face-symmetric `base_link` footprint and the `laser_upright` scan. The latest archived global grid before the first abort had inscribed cost at 15 of 31 samples along the direct line to HOME. All 31 samples were free in the SLAM occupancy map. The combined grid and its recording cadence cannot attribute the planner failure to one layer or prove all routes closed. |
| 03:14:04 to 03:14:34, zero-motion return | Three odometry `FollowPath` attempts sent the same 315 poses. MPPI produced commands and the selector forwarded nonzero commands. The collision monitor logged approach mode and repeatedly ignored stale depth samples. The bag had no monitored commands in this window, and zero of 132 drive reports from HOME to failure recorded a moving wheel write. Two attempts ended in optimizer errors and one failed progress. HOME to mission failure took about 34 s. |
| Evidence near the first retrace | The local grid stamped 03:14:04.211 had inscribed cost at 19 of 31 odometry samples toward home. The 03:14:03.976 relayed scan put 474 valid returns inside the recorded approach polygon when projected at capture in `base_link`, enough to account for an immediate scan veto. The scan near the last map planning failure had a 0.375 m median and 0.2% floor agreement by the health model. This establishes short returns and occupancy in the control inputs. The recording cannot identify the surface that produced the short returns, distinguish floor, self-returns and nearby objects for each beam, or exclude a simultaneous depth veto. |

Reject inconsistent native handoffs after landing and keep the pre-flip
driven trail through stationary odometry drift. When map HOME fails with a
usable trail, continue with odometry HOME through the same local controller
and sensor checks. Keep the inverted short-range test as localization
evidence in this change. The monitor has direct evidence of obstructed
motion in G even when the health report briefly recovers. [Landing and
handoff](06_autonomy.md#driving-on-either-face) · [Retrace](06_autonomy.md#retrace-home)

On the next supervised G run, expect the carried pose to exclude the
35 cm native discontinuity and HOME to follow the retained odometry trail
when localization stays poor. Measure pose against a physical mark before
and after turning over. A successful return also requires observed local
clearance. Record synchronized per-layer marks and the collision monitor's
veto source, along with the selected and delivered commands and measured
wheel motion. Scan-source correction, Humble action timing, Jetson load
and physical HOME completion remain open.

### Lab and terrain follow-up at `a2ba492` and `e4c608b`

The chk10 lab seed 7 go-and-return stopped 1.03 m short of the goal after
seven GridBased no-path results and three mission failures. The chk9 run
had two no-path results but reached the goal within 4.6 cm. With the same
chk10 depth code, seed 97 reached the goal within 1.2 cm. Chk10 explore
seed 23 exhausted KnownSpace's iteration budget on 18 requests, returned
with unresolved frontiers at 77.74% coverage, and failed to reach home.
Chk11 explore seed 11 reached 96.68% coverage, logged 11 occupied exact
goals, and also failed to reach home. The chk10 patrol reached five
waypoints and reported eight failures. It is inconclusive because the
ground-truth source had a 0.608 s gap.

A host ray cast over the two lab door approaches used 64 exposures per
revision with the simulator's noise model and the same sampled poses.
The guard slowed three and stopped eight test commands at `a718670`.
On the sampled approach to the pedestrian, w19 turned one slowdown into a
stop. w20 gave the same counts as w19. The launch logs include scan or
odometry gaps, failed plans, and delayed action acknowledgements. They
lack per-layer grids and synchronized depth and command samples. The
probe shows that w19 can change guard timing. It cannot attribute the lab
route failures to w19 or w20. Use the live inscribed costs for exact
frontier endpoints and give KnownSpace more iterations within its
existing time budget. [Frontier routing](06_autonomy.md#frontier-viewpoints-and-visit-order)

### Lab seed 7 point-goal retries

Chk10 first failed at `a2ba492`. The Nav2 planner and controller settings
matched chk9, but chk10 had two FollowPath acknowledgement timeouts before
the first no-path result. The companion split, camera mount and w19 depth
changes are all in that interval. Chk12 and chk13 then logged 20 and 17
GridBased no-path results and both outbound tracks ended at the first
doorway. Chk12 made three contacts during the run and chk13 made none. The
logs and map images can locate the cascade but cannot identify which
costmap layer contributed a blocking cell or isolate one triggering commit.

The mission now changes viewpoint between counted failures when fresh map
evidence supports the move. This addresses repeated point requests from
the same blocked approach. A closure that persists in the observed space
can still exhaust the retries.
[Point retry behavior](06_autonomy.md#missions)

### Landing and terrain follow-up

The lab return landing exceeded the 5 cm limit on chk9, chk10 and chk11.
The errors were 5.28, 5.93 and 7.94 cm respectively, with accepted matches
in each log. The first miss predates w19. Retry inconclusive scans within
the current landing window and record the fitted pose error near exposure
alongside the pre-wheel TF error. These artifacts lack the samples
needed to attribute the accepted return-fit errors.

Both terrain seed 23 runs made two low contacts with the shoe at world
(2.70, 2.18). Chk10 first contacted during MPPI tracking. Chk11 first
contacted during Nav2 backup, after the selector ended a slide on a
mapped obstacle. In a host ray-cast approach to the chk10 contact pose,
grazing footprint overlap retired ageing shoe cells. With the tighter
interior test, nine instead of three guard points remained near the shoe,
and the guard rejected the recorded command at that sampled pose. A
fresh guard and costmap are required for blind Nav2 backup. The real
[D455 replay](d455_replay.md) added zero depth stops and slowdowns across
1,108 recorded commands. The host probe's poses are prescribed.
Contact-free motion, planner timing and the landing threshold still
require closed-loop trials. [Recovery clearance](06_autonomy.md#recoveries)

### Lab flip on `a718670`

In `logs/chk9/A`, Nav2 was active before the mission started and both
landings matched before wheel motion. Scans arrived 1.03 and 1.08 s after
the detected landings, consistent with the scan relay settle interval.
The return landing measured 5.28 cm against the 5 cm limit. The run had
zero contacts and 10.03% stop time. The scorecard and launch log lack the
scan, grid and odometry samples needed to separate the return fit error
from drift between capture and scoring.

On two earlier `diag1` landings, the occupancy fit pulled the estimate away
from a better odometry prior. Use map resolution to limit that correction
inside a supported basin. Recomputing those archived scans against their
recorded maps reduced capture-time error from 3.72 to 0.68 cm and from
4.10 to 2.87 cm. The lab threshold, mission wait and scan settle window
still apply. The `chk9` trial and vehicle landings need a fresh run.
[Landing match](06_autonomy.md#driving-on-either-face)

### Diagnostic bags from `29dfaf5`

In `logs/diag1/bags`, `20261211-121729_boot` recorded lab, `_02` recorded
hazards and `_03` recorded terrain crossing. The world and commands identify
the runs. The times below are UTC.

- **Lab flip.** The chassis landed at 12:17:45.487. The `(5.5, 1.8)` goal
  resumed and MPPI requested `(0.0537, 0.0655, 0.2295)` at 12:17:49.885.
  Monitored commands and encoder feedback show continuing motion. The floor
  return fraction was zero at 12:17:50.094 when health reported
  `inverted_no_fresh_fit`. The mission selected retrace at 12:17:50.354 and
  canceled navigation. The next recorded native fit arrived at 12:18:14.549.
  The bounded map matcher accepted the 12:17:50.036 scan in an offline check
  with 49% inliers and 3 cm of translation from the estimate.
  [Inverted health and retrace](06_autonomy.md#retrace-home)
- **Hazards.** The selector started a 180° escape slide at 12:24:07.183
  after the planner reported a lethal start. It drove into the cable tray at
  world `(3.8524, 4.3104)` at 12:24:08.680, with a monitored reverse command
  of 0.06 m/s and a simulator-reported command age of 71 ms. The local
  snapshot stamped 12:24:08.247 showed free cells behind the rover. The
  nearest earlier global snapshot, stamped 12:24:04.085, showed lethal and
  inscribed cells there. Applying the revised check to that snapshot rejects
  the reverse slide and admits several directions reducing overlap. The
  archived run recorded 66 low contact transitions and failed to reach home.
  [Recovery clearance](06_autonomy.md#recoveries)
- **Load.** The hazards bag's drive writes were at most 0.249 s apart at
  source, with up to 2.021 s between receipt of drive heartbeats. The source
  reported ready during the run. The launch log records 1,273 tick overruns
  in `bt_navigator` and the bag records 32 lethal-start planning failures on
  return. In 3,315 people-critic samples, there were zero tracks and the
  p95 was 10 µs. Diagnosing process CPU requires samples absent from these
  bags. On the host, the simulator depth raycast at 28 hazards poses went
  from about 26 to 5.5 ms per frame with identical ranges. The latest drive
  heartbeat is delivered best effort to autonomy and the bag recorder.
  Process load and heartbeat delivery still need a matched measurement.
- **Terrain crossing.** The bag recorded one world session and a zero contact
  counter throughout. At 12:18:18.370, successive source samples about 0.5 s
  apart arrived in one burst, up to 2.966 s late. The revised counter logic
  accepts that bag's terminal zero and accounts for 23 late snapshots. The
  earlier `chk6/A` launch log counts repeated low hits at the same shoe
  with millimetre-scale changes in position, including contacts while the
  command was zero. These are blocked physics steps, and counting every
  clear-to-hit transition overstates distinct encounters.
  [Contact scoring](09_simulation.md#scored-scenarios)

Closed-loop Humble trials, including hazard return and localization under an
intentionally occluded inverted scan, and Jetson per-process timing are open.

The `aa61e72` vehicle-profile launch logs and scorecards in `logs/pkg1` were
compared with the corresponding `22c6496` RPP runs in `logs/rc5`. Speed here
is scored distance divided by total elapsed time, including holds and recovery.

| World and seed | MPPI / RPP mean travel (m/s) | MPPI coverage | MPPI control overruns / action acknowledgement timeouts |
|---|---:|---:|---:|
| Lab 7 | 0.049 / 0.132 | 95.4% | 64 / 53 |
| Lab 53 | 0.042 / 0.094 | 59.3% | 58 / 41 |
| Warehouse 7 | 0.045 / 0.139 | 99.0% | 87 / 64 |
| Warehouse 41 | 0.054 / 0.102 | 98.8% | 35 / 11 |

In `kA/lab_explore_s7_soc0.9_vehicle.launch.log`, lines 265, 306 and 335
show a missed control period, a progress-check failure and the first frontier
drop. In `kC/warehouse_explore_s7_soc0.9_vehicle.launch.log`, lines 278–279
show a `follow_path` acknowledgement timeout immediately followed by backup.
At lines 2254–2262 the return started and then aborted its first `follow_path`
when `map → odom` lagged the requested stamp by 0.99 s. Selector holds for
stale scans, odometry and mission status corroborate the timing problem. All
four failed runs logged five automatic drive resumes and ended on the sixth
drive-unavailable pause, consistent with the
[auto-resume limit](../ros2_ws/src/rover_autonomy/rover_autonomy/mission_recovery.py).
No failed run logged localization-loss suspension or entry into precise final
approach. The 60% slowdown messages came from the collision monitor. The
launch logs and scores omit actual velocity commands, time under the separate
localization speed cap, and per-track people costs. Warehouse 7 with depth
costs omitted for comparison and terrain 23 both completed the final approach,
with truth home error of 0.025 m and 0.002 m respectively.

Keep Omni MPPI with the predictive people critic. Correct the yaw-penalty
parameter names (the startup log reported Humble's default of 10 at warehouse
7 line 125), increase path-follow weight and move the goal-cost handoff closer
to the endpoint. Allow action acknowledgements one controller period and
reduce the CPU rollout population at the same prediction horizon. That first
revision reduced sample-steps by 25% for the Ø200 overlay and 50% for the
full-travel configuration. The [Jetson rate budget](#deadline-and-delivery-budget-2026-12-12)
reduces the counts further.
[Controller settings and CPU budget](06_autonomy.md#steering-aware-mppi)

The recorded boot-run [D455 replay](d455_replay.md) measured zero added depth
stops and slowdowns across 1,108 recorded commands in two clips. The replay
evaluates depth effects on those commands. The new controller's trajectory and
timing require closed-loop trials.

The four D455-enabled cases still need a matched Humble rerun. Check completion,
coverage, contact evidence, truth home error within 0.30 m, and motion through
corners and around people. Retain the command chain, localization report,
`/speed_limit`, `/people/tracks` and `/controller_server/people_critic_stats`
to measure where any remaining motion is lost. Jetson deadline headroom also
needs an onboard measurement.

### Wave 7 stop-time regression

Lab seed 7 (`logs/pkg3/kA`) spent 52.5% of measured time stopped and covered
59.1% of reachable space. The earlier `6ea289e` run (`logs/pkg2/kA`) measured
19.4% stopped and 99.0% coverage, with a truth gap. In the merged launch log,
lines 706–711 show an approach intervention 0.89 s after EXPLORE and its
release 0.10 s later. There were 1,432 entries into approach mode across
394.5 of 878.0 s. Lines 2533–2539 show the first frontier progress timeout
and resulting cancellation. The monitor logs mode changes. Those messages
do not report the command scale, the triggering sensor, or time at zero.

An open-space sensor test reproduced the stop condition with only synthetic
tyre returns and fresh encoders. Across 1,200 scans at four steering poses,
427 scans met the monitor's immediate-stop threshold with the previous noise
model. With the calibrated bound, zero met it. The 35,215 in-mission TF
errors in the same log came from Humble's timed lookup overload in the C++
scan relay and estimator. It checks for a dedicated listener thread before
doing the immediate lookup. Both components now use the nonblocking overload.
[Tyre echo model](06_autonomy.md#lidar-tyre-returns),
[estimator and scan transport](06_autonomy.md#estimator-and-scan-transport).

In the recorded D455 replay, depth added zero stops and zero slowdowns.
The LiDAR-only monitor model stopped 51 of 886 translating commands. Of
these, 49 already had enough reconstructed scan returns inside the swept
rectangle. The clips do not identify those returns as tyre echoes or external
obstacles.

Retain the calibrated wheel envelope. The [LiDAR monitor replay](06_autonomy.md#collision-monitor-replay-on-10-december)
shows that every remaining LiDAR stop can be reproduced with outside-envelope
returns alone. A wider mask needs a measured separation between self-returns
and surveyed close targets, with stationary and moving steering sweeps on
both faces.

A/B data from `logs/ab7/d1` did not score a `dd0b1b5` lab seed 7 mission.
The planner waited for `map → odom` during startup (line 421 of the retry
log). The stack timed out before dispatch, so this comparison does not
isolate the Wave 7 motion changes.

A matched Humble rerun still needs the raw and filtered scans, wheel stamps,
and selected and monitored velocity streams to attribute the remaining
stopped time. The `hazards:hazard` low contact at launch-log line 14593
requires a separate contact-free rerun. Closed-loop coverage, stop fraction,
and Jetson deadlines after the corrections are unverified.

### Remaining hazards and terrain exploration regressions

In `logs/chk1/A/hazards_hazard_vehicle.launch.log`, both costmaps initialized
`depth_drops` (lines 117–118 and 170–171). Contacts at lines 743, 758 and
779 are all low contacts at the cable tray on the return leg. The run
spent 75.3% of measured time stopped, ended 3.30 m from home and had
47.81 m of final local odometry error. The pre-Wave-6/7 `logs/pkg2/kC`
scorecard counted zero contacts, 10.8% stopped and 0.011 m home error.
Under the simulator's range noise, the old scan comparison treated all
120 stationary pairs at the logged contact position as movement. That can
reset Wave 7's continuous stall timer while the wheels spin. The sector
comparison classified all 120 pairs as stationary and detected the 5 cm
translations along either axis in the host test. Local MPPI also gives
retained depth marks the same steering allowance as retained lips. The
launch log lacks command and point-cloud streams, so which evidence was
available for the first contact remains unresolved.
[Depth products and local clearance](06_autonomy.md#seeing-below-the-scan-plane-d455-depth),
[recovery triggers](06_autonomy.md#recoveries).

In `logs/chk1/C/terrain_crossing_explore_s53_soc0.9_vehicle.launch.log`,
Nav2 accepted the first frontier at line 256, canceled it 4.92 s later
at line 264, and began the return at lines 268–269. The scorecard records
0.53 m traveled, 49.8% stopped and 63.4% coverage. The mission used the
same return reason for missing home geometry and unpriceable frontier
approaches. The route policy now stages reachable standing poses, accounts
for the scan blind patch at physically occupied endpoints and logs why
it releases an active goal. The launch log does not identify which
frontier validity check failed. It records no in-mission collision monitor
intervention or localization suspension. [Frontier viewpoints and visit order](06_autonomy.md#frontier-viewpoints-and-visit-order).

The boot-run D455 replay found zero added depth stops and slowdowns across
1,108 recorded commands. Closed-loop results for both regressions,
Humble launch checks and Jetson load still need measurement.

### Seed set 1 flip, exploration and terrain regressions

The `de1bf0f` scorecards and logs in `logs/chk2` show no simulated flip
trigger in either lab trial. The stationary trial canceled at the operator
pause (launch log lines 262–267). The harness required every encoder count
to be exactly zero in its recent window, while the simulated bus can report a
one-count error at rest. Its flip evidence now tolerates that count and logs
which precondition failed. The degraded trial returned before reaching its
outbound distance threshold. The new [filter equivalence case](05_estimation.md#numerical-equivalence)
compared 2,150 input events through two rolls and inverted travel. Every
flip state agreed and the maximum position difference was 5.4 × 10⁻¹⁶ m.

Lab seed 23 and warehouse seed 7 canceled their first exploration goals
after 4.9 s (launch log lines 266 and 265 respectively), then returned with
the no-mapped-return-route reason. Lab covered 17.0% with 52.6% stopped,
compared with 95.4% coverage and 3.6% stopped in the no-depth comparison.
Warehouse covered 16.9% with 49.5% stopped. A host probe raycast the starting
regions with the launch noise model over 105 frames per seed. It found no
near-field hold or confirmed lip and reproduced 50 lab and 65 warehouse
below-scan marks within 0.10 m of walls. Adjacent native returns near scan
height reduced both totals to zero. Route pricing also uses the swept
footprint radius at the rover and home to handle the masked-scan patch.
The launch logs lack the per-layer and command streams needed to attribute
each cancel to a particular cell or guard.
[Depth products](06_autonomy.md#seeing-below-the-scan-plane-d455-depth) and
[frontier routing](06_autonomy.md#frontier-viewpoints-and-visit-order).

Terrain crossing reached the outbound goal within 0.012 m, then hit the
low shoe on return (lines 578–615). The global costmap had resized before
return (line 473) and after remote clearing (line 446). Humble recreates the
obstacle raster on resize. The host sensor probe confirmed the shoe outbound
and reproduced its expiry from odometry memory before return. The global
depth layer now retains measured low obstacles through either event, with
floor-ray clearing still available. Repeated contacts ended with 26.88 m of
local odometry error, 1.64 m truth home error, 31 low contacts and 69.9%
stopped. The first contact's command and obstacle cells were not recorded
in these artifacts.
[Global depth layer](06_autonomy.md#seeing-below-the-scan-plane-d455-depth).

The boot-run [D455 replay](d455_replay.md) measured zero added depth stops
and slowdowns across 1,108 commands. The two flip outcomes, complete
exploration, contact-free terrain return, ROS plugin integration and Jetson
timing require new runs.

### Closed-loop follow-up at `5a1bdce`

The `logs/chk3` terrain exploration cases finished contact-free with 3.9%
stopped for seed 53 and 3.5% for seed 23.

| Trial | First useful launch-log evidence | Outcome |
|---|---|---|
| `A/lab_flip_vehicle` | Lines 274–288 show an inverted landing, accepted map match, outbound goal dispatch, then cancellation as health selected `inverted_floor_returns`. Lines 378–384 show the same cycle with `inverted_no_fresh_fit`. | 47.3% stopped. The second flip was never triggered. |
| `A/lab_flip_degraded_vehicle` | Lines 387–391 show the scan timer using the removed `flip_t0` field and the world process exiting. | The trial lost both endpoint truth and the contact stream. |
| `B/hazards_hazard_vehicle` | Lines 621–636 show a lethal start while returning, Nav2 backing up, and contact at world (4.27, 4.26) beside the cable tray before the selector's slide. | One low contact and no return, with 20.4% stopped. |
| `C/terrain_crossing_goreturn_s53_soc0.9_vehicle` | Lines 367–390 show contact at world (3.02, 2.38) beside the first low patch (shoe), during outbound path following and before the first lethal-start failure and recovery. | 95 low contact transitions versus 53 in `chk2`. No arrival, with 57.2% stopped. |

The nominal flip resumed motion and repeatedly canceled navigation after
localization health deteriorated. Collision-monitor approach messages around
these transitions lasted about a tenth of a second. The health check now
tests range agreement with a floor intersection and uses recent native fit
evidence when available. The simulator applies the sparse-scan fault after
actual landing and scores fresh truth alongside estimator state.

The backup selector previously checked only the shorter reverse request.
It now checks the longest tree request, including retained lips. A host
depth-guard case also reproduced a missed corner entry while the nearest-side
gap changed by less than the noise allowance. The guard now checks entry into
the unpadded swept envelope. The logs establish the obstacle and active
command stage. In the previous seed 53 run, `chk2/B` launch log line 494
also shows first shoe contact during outbound path following, before the
resize-preservation change. The logs lack velocity samples and costmap layers
for identifying the exact command or the retained marks at contact. The
harness records the command on future contacts.
[Recovery and depth guard](06_autonomy.md#recoveries)

The boot-run [D455 replay](d455_replay.md) still measured zero added depth
stops and slowdowns over 1,108 recorded commands. The closed-loop flip and
contact outcomes, ROS integration, and Jetson timing require measurement.

### Sparse floor and the Step E gap (2026-12-12)

The calibrated Step E bag contains sparse floor returns near the wheel
tangent while recorded pitch put the IMU floor prior 35–81 mm below the
median lane return at sampled instants. The bounded fit rejected that offset.
Without a fit, the old classifier relied on its terrain grid to credit floor.
One below-plane ray crossing could also veto an entire support cell.
Recorded depth status had zero drop proposals in both runs. The guard and
costmap occupancy could outlive the current obstacle cloud because the
retained map needed two clean optical views through the original witnesses.

Try the calibrated axle as a second fit reference. Count direct near-plane
returns with enough local support even when their spread cannot fit a plane.
Retire a retained obstacle after two consecutive captures verify the old
witness footprints with native-resolution floor samples. Preserve the
separate drop confirmation and bridge checks and the stricter geometry
needed to hold a mark through an odometry turn.
[Floor evidence and limits](06_autonomy.md#seeing-below-the-scan-plane-d455-depth)

The full bags contain sampled images and published perception products.
Their event clips contain native depth. Replaying the clips at stride four
with each bag's recorded mount gives the following summed cell counts over
replayed frames in base-frame `0.55–0.80 m, |y| < 0.15 m`. Object snapshots
use the same capture pose to express odometry cells in the lane.

| Run | Frames | Floor | Guard | Collision | Retained objects |
|---|---:|---:|---:|---:|---:|
| `20261212-003303_D_pass_E1_blocked` | 1,637 | 7,865 → 12,076 | 2,761 → 2,579 | 2,555 → 2,296 | 2,059 → 1,912 |
| `20261212-004929_E_shoe_guard_live` | 1,123 | 347 → 5,985 | 448 → 448 | 448 → 448 | 448 → 448 |

In E, floor fits rose from 0 to 1,021 frames. The median unsupported forward
patch fell from 18 to 9 cells. Both runs still had zero fully observed forward
patches. The E clip carrying lane marks lacked floor returns at the stored
witnesses. The fixed pipeline withdrew an injected 38 mm mark in a different
E clip after 5.4 s of recorded captures. The original pipeline held that
mark. Across 1,108 recorded commands in the Dec 10 boot replay, the fixed
depth path added zero stops and zero slowdowns.

On the host, 100 warm updates of one 640 × 480 E frame at stride four
measured 9.00 → 8.09 ms median and 10.02 → 10.53 ms at p95.
Across the E clips, fixed pipeline p95 was 11.88 ms. The old Jetson status
reported 188 ms median and 339 ms p95 across the E run. Host timing covers
the NumPy pipeline. Instrument the Jetson callback under recorder load to
measure the remaining ROS and GPU overhead.

In the CPU ray caster, each visible-drop side was localized and braked
before the edge in all eight approach seeds. The 40 mm and 65 mm shoe
were marked in all eight seeds each. The 25 mm shoe and the unresolved
narrow drop still crossed the modeled contact plane in all eight seeds.
Those cases and the 40 mm shoe's three modeled contact crossings bound
the current detection and braking result.

Use the current footprint and inflation for the first rerun. Step E
recorded the collision box at 0.60 m wide. That consumes a 0.60 m straight
gap even before registration or tracking error. The launch costmap
footprint is 0.54 m wide with zero extra padding. The 5 cm grid consumes
much of its remaining clearance. Inflation beyond the inscribed radius
adds a traversal cost and preserves the clearance preference. A geometry
trial can start with the measured straight-tyre footprint plus 10 mm on
each side for the costmaps, and the measured swept rectangle plus 10 mm
on each side for the monitor. Confirm the loaded sweep and the combined
pose and tracking error first. That swept trial leaves only 7 mm per side
in a 0.60 m gap. Keep the drop padding and predictive approach checks.
[Geometry owners](../ros2_ws/src/rover_drive/config/rover.yaml) and
[Nav2 configuration](../ros2_ws/src/rover_autonomy/config/nav2.yaml).

First rerun the depth replay with live callback timing on the Jetson
and inspect registered floor, objects and low marks while parked.
Then repeat the gap with a surveyed width and test visible drop and
shoe approaches under separate motion authorization. Gap traversal,
Jetson callback budget and CUDA parity still need field verification.

### Parked MPU tilt (2026-12-12)

Eight full runs from Dec 10–12 carried MPU, wheel, odometry and TF data.
The two unfinished full bags yielded readable prefixes. Their event clips
carry none of these four streams. The `odom → base_link` rotation exactly
matched odometry at all 75,635 shared timestamps. In `225720` the MPU's
parked sensor +Y force was +0.99 m/s² upright and −0.78 m/s² inverted.
Most of the force reversed with gravity, consistent with mount tilt. The
midpoint estimates the fixed offset. That pair implied a 5.12° sensor-axis
mount correction around X. Later upright captures showed a shifted gravity
direction. Use the paired bias and fit the mount to the three latest
upright captures. Trim the fitted sensor roll by 0.014° to center the
range of parked chassis pitch in replay. The recordings do not identify
what shifted between sessions or calibrate the current setup inverted.
[Calibration method](05_estimation.md#mpu-level-calibration)

Replaying the recorded MPU, wheel and reset inputs with the new settings
gave the following maxima of absolute one-second medians, in degrees from
nominal level. The score starts after two consecutive quiet seconds with
settled flip state and stationary wheel feedback. The replay excludes
scan updates.

| Run | Scored seconds | Recorded roll / pitch | Replay roll / pitch |
|---|---:|---:|---:|
| `20261211-234402` | 355 | 1.55 / 6.70 | 0.060 / 0.485 |
| `20261212-003303` | 466 | 1.88 / 6.84 | 0.212 / 0.436 |
| `20261212-004929` | 471 | 2.41 / 7.13 | 0.238 / 0.492 |
| `20261212-013604` | 249 | 1.40 / 6.48 | 0.230 / 0.492 |

Individual scored pitch samples reached 0.53° in `004929`. The Dec 10
D455 command replay using archived poses
gave zero additional depth stops and slowdowns across 886 translating
commands. Independent level measurements on both faces of the current
vehicle, the immediate post-motion transient and live depth behavior with
the new attitude still need verification.
### Step E command-chain stall (2026-12-12)

In the readable part of `20261212-013604_E_gpu_stuck`, the GOTO-to-CANCEL
window lasted 88.0 s. Using MCAP receipt times, the navigation topic carried
523 moving commands, steering projection 473, the smoother 1,033, the
selector 24 and the monitor output eight. The replay scorer paired 610
moving smoother inputs with explicit selector zeros and 12 moving selector
inputs with explicit monitor zeros across the bag. Those are time-window
pairs on unstamped topics. The selector reported 16 scan-unavailable
transitions and emitted no recovery slide. Both Nav2 backups reported
`Collision Ahead` and the recorded behavior requests were zero. Drive
status stayed ready with E-STOP released and reported 269 navigation
timeouts in the GOTO window. Only 47 of 4,018 wheel samples exceeded
0.05 rad/s on any wheel. Odometry moved 1.4 cm. HOME reported reached with
no moving monitor output in its window, from inside the position tolerance.

The selector was the main source of zeros. The old scan callback cleared
its current validity before checking the new sweep and the latest TF, then
discarded the sweep if TF was unavailable or too old. Upright scan headers
were 133 ms old at median bag receipt and 166 ms at p90. The preceding
sweep's age by the next receipt reached 490 ms at p90. The bag's TF
subscriber lagged well behind the scan subscriber during the mission,
so these receipts cannot establish exact arrival order inside the selector
or collision monitor. Of 1,033 moving smoother samples, 834 had a scan
header younger than 350 ms at bag receipt and 986 younger than 550 ms.
These counts exclude transform availability.

Depth collision messages arrived at 0.76 s median capture age and 3.23 s
at p90 during GOTO. CuPy depth status reported 280 ms median and 433 ms p90
pipeline wall time. The readable log contains 343 depth-age warnings and
32 controller overruns. Humble dropped the late depth observations and
continued projecting the valid sources. Its approach transitions and
additional command loss are downstream of the selector. The bag does
not attribute each monitor zero to an individual return or establish
where depth time was spent between compute, scheduling and delivery.

Join LiDAR and TF at capture time, retain the last eligible sweep during
transport jitter, and reserve the shorter window for recovery clearance.
Drop over-budget live depth products before publication and crawl when
camera evidence expires. Give MPPI a longer period with a matching model
step, and give BT action acknowledgements two periods. Verify those timings
under recorder load and rerun the surveyed shoe approach on both faces.
The recorded chain establishes the original stall. It cannot qualify the
revised loop or establish that MPPI will choose the clear side.
[Freshness rules](06_autonomy.md#sensor-freshness-in-the-command-chain)

## Production bring-up and sensor acceptance

The vehicle and simulator profiles share the autonomy graph. Omni MPPI
uses the predictive people critic and reads the configured steering limits.
The historical Pure Pursuit and Hybrid-A* comparisons use the source-tree
scenario fixture. Native stereo, LiDAR odometry, localization health,
final approach and bounded recording start with production bring-up. Layer 0
has its own entry point. The shared graph also runs the landing match,
inverted scan health and breadcrumb retrace. The nvblox shadow map starts
automatically when its runtime and CUDA are available.

The RGB confirmation node needs a working model and synchronized inputs.
Native depth probes CUDA and uses NumPy when needed. Before promoting
terrain caution, require held-out flat-floor and board/ramp qualification.
ESS requires paired field data, sustained Jetson throughput and confirmation
that native floor and drop evidence still work. Alternate frontier viewpoints
require contact-free moving-person trials.

Both auxiliary IMU observations require valid rover-local evidence.
The D455 IMU records whenever it is published. The remaining acceptance
work is the [TEST_DAY procedure](07_data_and_logging.md#test_day-imu-calibration),
including held-out loaded heading checks, D455 timing through landing and
Jetson control-loop measurements under concurrent recording.

## Localisation transport

Run the ESKF and upright scan relay together in C++ on the default launch.
Keep Python as the bag-replay reference. The [numerical checks](05_estimation.md#numerical-equivalence)
compare the same filter inputs on both implementations. The
[CPU comparison](06_autonomy.md#estimator-and-scan-transport) still needs
matched live runs on Orin to establish the savings and control deadlines.

## Ø200 terrain checkpoint

The terrain branch recorded an 8-degree CAD-based PhysX incline traversal and an
earlier lab exploration result. On the D455 baseline `dfec08d` the supervisor's
vehicle-profile suite failed all seven scenarios. Lab exploration reached 0/25
goals and 59.5% coverage with zero contacts. The planner logged 1,211 predicted
collisions. The wheel-plane, elevation and confirmed-geometry changes must repeat
that exact mission on the merged tree. The review integrates navigation source
`2059f53` with the D455 perception changes on base `dfec08d`.
The acceptance run uses an isolated Humble container built from the reviewed
tree. From its repository root run the vehicle profile with the scenario
script converted to Unix line endings:

```bash
sed 's/\r$//' sim/run_scenarios.sh | SIM_PROFILE=vehicle bash -s -- lab:explore
```

Record goals, reachable-area coverage, contacts and final distance to home.
The [sensor replay](d455_replay.md), [scripted lab cost audit](d455_retained_objects.md)
and [terrain trials](09_simulation.md) each report their own acceptance measures.

The later RGB experiment will project calibrated, timestamped recent wheel
footprints into earlier RGB frames. Fit a small colour and gradient histogram
from visible footprint pixels and evaluate it on unseen tiles, shadows and shoes.
Compare its proposed vetoes with native step and lip evidence in shadow replay.
Record both additional true edges and real objects mistakenly proposed for
suppression before connecting any RGB output to motion.


## Ø200 navigation and return reserve

**Deploy review of merge `1ce60d9`.** An archived 327×142 grid contained 162
Nav2 lethal cells on SLAM-free ground. One of eight proposed observation
poses overlapped those cells when turning, and the former selector chose it.
With the matched costmap, it chose a pose with a clear turning envelope and
a 2.48 m approach (previously 3.93 m). This comparison used a single frozen
pair of grids and an assigned fresh timestamp. It measures a planning decision.
Vehicle motion, contact and Jetson timing remain open. Early reverse and the
frontier turning radius now use the larger active and swept dimension on
each axis. The [deploy checklist](03_setup.md#deploy-and-run) covers the
first parked checks and authorised motion.

**Round 3 decision.** The round selected Smac 2D and Regulated Pure Pursuit
for the Ø200 trial, with rear-checked early backup and retention of a
frontier goal when its fresh route shortens and odometry confirms motion.
The production controller now follows the decision above. Use observed-ground viewpoints and a short cluster
tour for exploration, with the existing return reserve. Compare both
selectors and recovery timings in the [fixed-seed matrix](09_simulation.md#round-3-exploration-and-recovery).
Full Humble coverage, mixed-course outbound success and physical Jetson
deadline headroom remain open. The table records the earlier evidence
behind these choices.

On nine fixed seeds in each of the three worlds, the production mission
manager with an ideal grid navigator returned within the trial horizon in
27/27 cluster-tour runs and 25/27 legacy runs. Mean travel fell from 48.77
to 42.38 m including timed-out runs. The largest improvement came in the
warehouse (77.94 to 60.77 m). The static mixed-course slice used 0.26 m
more travel on average. The new selector's worst coverage was 99.96% and
its largest terminal home error was 0.071 m. At 24.5% starting charge,
all nine additional candidate runs returned with at least 22.26% remaining.
These models use synthetic scans and ideal vehicle motion. The independently
scored dynamic-contact trials are in the [full matrix](09_simulation.md#round-3-exploration-and-recovery).

| Fixed input | Comparison | Engineering consequence |
|---|---|---|
| Mixed course, seed 23, 11 frozen outbound requests | The grid and forward Hybrid search models each found 5 paths. Curvature exceeded the 0.645 m radius bound by over 5% on 35/138 grid samples and 0/119 Hybrid samples | Hybrid improved path shape. The blocked goal remained blocked in several scenes |
| Same 11 requests, oriented footprint sensitivity | With equal sampling clearance, grid plus explicit pivots and 0.645 m Dubins search each found 5/11 using a circumscribed disk and 11/11 with the swept rectangular footprint. Across three rectangular-footprint policies, an independent check found zero wheel-infeasible edges and zero overlaps at 9,287 poses. Mean path length was 2.415 m with grid and pivots, 2.362 m with forward curves | Vehicle orientation accounts for much of the apparent loss of space. A geometric path still needs a controller that can follow it around a moving person |
| Two mixed-course paths, five controller seeds | The pursuit and MPPI models reached 10/10 and 8/10 goals respectively, with zero contacts for both. Mean speed was 0.154 and 0.112 m/s, stopped time 14.13% and 15.97%, and in-place turning 1.79% and 4.62% | Keep the controller experiment selectable. In earlier native runs, a comparable low-speed ordinary stop took 0.068 s with RPP and 0.070 s with MPPI. This single pair came from different stack configurations |
| Mixed course, seed 23, recorded command chain | During 72 s, 1,339 smoothed commands requested forward motion and all 1,359 selected outputs were zero. The first standard backup started at 104.18 s. A rear-checked 0.15 m backup was eligible at 37.62 s in replay | Start a closed-loop recovery test at this recorded failure with the existing depth marks still in memory |
| Moving-body recovery model at that failure, seeds 23, 53, 71 | When the planner included the retained marks, standard recovery reached the outbound goal 0/3 within 115 s and early backup reached it 3/3 in 14.2 s, with 7.6–7.7 cm error. Without these marks in the planner both policies reached 0/3. All 12 trials had zero contacts | Test the full outbound and return with native Nav2. This component model starts partway through the mission and uses perfect localisation |
| Lab exploration, recorded Humble seed 41 | At 194.00 s the two attempted frontiers still offered 2.43 m² of potentially observable unknown area after accounting for overlap. The revised gain rule kept the retries. The recorded manager requested home at 298.01 s with 95.9 m² mapped | A plateau alone would have given up 104 s early. Use a visibility estimate and distinguish low gain from exhausted retries |
| Same archived run, 21 goal windows | Both recorded no-progress timeouts were avoidable. At 179.49 s and 294.99 s there had been verified progress on the planned route just 1.48 s and 2.50 s earlier. On the second approach, the remaining path shortened from 11.44 to 8.43 m as straight-line range increased | Retain the active goal through a measured detour. Motion after a changed decision is unobserved |
| Same recorded map and two frontiers, four possible endpoints | Two alternate observation poses cut known approach length from 13.71 to 12.91 m and 12.91 to 11.81 m while retaining 99% and 97% of the original view. The shortest grid paths to all four stopped at the same doorway. With wall clearance costs and 0.10 m path simplification, all four reached without contact when pedestrians yielded in the simulator. Replaying their recorded motions produced contacts at all four endpoints' approaches | Keep the alternative viewpoints optional. A contact-free approach must also work with a person who keeps walking |
| Temporary barrier, three map shapes and three seeds, 27 mission trials | With 0.48–0.84 m² left, early finish reached home at 52.5–56 s with 96.75–98.12% of the floor observed. Retrying reached 100% when the barrier cleared, finishing at 136.5–167.5 s. With 1.80–2.09 m² left, all policies retried and reached 100% | The low-gain rule trades the last few percent for time. The budget-only profile is available when those cells matter |
| Production mission callbacks, 12 planar lab seeds, 90% initial SoC | Both policies returned 12/12. Mean coverage of independently defined reachable cells was 99.975%. Five seeds reached 100% for each policy | These trials use an ideal grid navigator, static furniture and synthetic scans |
| Same 12 mission trials at 24.5% initial SoC | The cutoff-only policy averaged 87.86% coverage and returned with 17.49% charge. The route budget averaged 35.97% coverage and returned with 22.54%. The number of runs preserving the 20% reserve rose from 0 to 12 | Low initial charge restricts exploration considerably. Calibrate the model over the usable range of a physical pack |

**Field evidence.** The 10 December boot bag ends during RETURN, at a
straight-line distance of 22.72 m from home in the SLAM frame. The scorecard measures 0.1053 m/s mean
speed, 19.12% stationary time, 12.03% turning in place and five IMU shock
episodes over the available odometry window. One operator home request
interrupted exploration. Wheel takeovers and E-stops were both zero. Physical contacts, process
restarts and the percentage of the site's reachable floor require separate
evidence. See the [scorecard definition](07_data_and_logging.md).

All 17 field bags contained battery telemetry. Across 3,196.6 s with
matching odometry they cover 96.48 m and 1,459.68 mAh. The latest run alone
covers 61.98 m and 298.2 mAh. No run reported SoC or reached the return
voltage. The distance-per-charge and distance-per-volt coefficients in the
budget remain provisional. Measuring available range down to the return
threshold under representative loads is still needed to qualify a physical range estimate.

**D455 integration request.** Carry the sibling branch's unknown-floor policy
through the combined command selector. Check the legacy `unobserved_edge`
braking path using missing returns and a separate measured drop. The mixed
run reported an obstacle at 0.64 m with a 0.61 m blind range. Both native
costmaps subscribed to the retained depth marks. At the first timeout, three
near marks lay 0.79–0.83 m from any current simulated obstacle boundary,
along the earlier pedestrian crossing. Test whether motion-aware clearing
can remove departed pedestrians while preserving static hazards in the blind
zone. Record the costmap cells to verify the controller and planner see the
same evidence in the same frame. Repeat the paired mixed
missions after integration. [Simulation studies](09_simulation.md#offline-controller-trials)

## Baseline scope

In the baseline:

- Swerve drive with 4 drive + 4 steering DYNAMIXEL servos, teleop from the
  Station.
- Flip detection and inverted driving; wheels always run.
- ESKF fusing MPU-9250, characterized D455 gyro, calibrated magnetic heading, wheel and steering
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
| Unattended recovery | A drive dropout resumes the mission after 3 s of a ready drive (5 times in 10 min at most); E-STOP and operator pauses still need RESUME. Upper-layer nodes respawn; the mission manager continues from a per-launch checkpoint; `slam_toolbox` is not respawned. Reason: a lost Wi-Fi link leaves nobody to press RESUME, and at load average 9–13 the drive status can lapse ([06](06_autonomy.md)). Not yet run on the vehicle |

## Open decisions

| Question | Why it matters |
|---|---|
| Flip axis: roll (about x) or pitch (about y)? | Sign table and `base_link` rotation; code supports both |
| Extend our ESKF or use `robot_localization`? | Recommended: extend the ESKF (see [05](05_estimation.md#why-our-own-eskf-and-not-robot_localization)) |
| Steering servo model, gearing, backlash, range | Steering limits, encoder-to-wheel conversion, rail voltage |
| Loaded rolling radius and LiDAR range bias | Keep the current [drive configuration](../ros2_ws/src/rover_drive/config/rover.yaml) and use uncorrected LiDAR ranges pending a surveyed repeat. [Step C evidence and calibration procedure](05_estimation.md#wheel-radius-and-lidar-range-check) |
| Is the IMU a genuine MPU-9250? (`WHO_AM_I` 0x71) | 0x70 means no magnetometer |
| Breakout supply: 3.3 V direct or 5 V regulator | Which header pin feeds it |
| Visual odometry: Isaac ROS Visual SLAM or RTAB-Map | CPU/GPU load and Humble support on the Orin Nano |
| Autonomy differentiator | On hold |

### What causes the stop-and-go driving?

The archive shows two recurring mechanisms. High CPU load coincides with
localization waits and command expiry. Planning, recovery and collision
handling also leave the rover stationary, including on desktop simulations.
The recordings do not establish which mechanism explains most stop time
across the current stack. Many seconds lack a decisive diagnostic, and the
desktop runs lack matched per-process CPU and consumer timing measurements.
[Attribution method](07_data_and_logging.md#stop-cause-attribution)

The report read 28 vehicle and 68 simulation bags. Six vehicle and ten sim
bags ended at a readable prefix. Thirteen vehicle and 62 sim bags had
measurable motion during a known target.

Seconds and percentages below are for translation under 0.02 m/s during a
known target. They include turns in place. E CUDA, F and G are byte-identical
cumulative prefixes of the same recording. The F and G rows below use only
newly readable data following the preceding capture. The report also includes
the full captures.

| Recording | Low-speed s | Leading primary causes, s (% of low-speed time) |
|---|---:|---|
| Vehicle 12-10 15:11 LiDAR-only | 133.0 | Unknown 93.3 (70.1%), drive command timeout 34.5 (25.9%), shared Nav2 zero 4.6 (3.4%) |
| Vehicle D pass / E1 blocked | 51.9 | Planner no path 39.0 (75.1%), unknown 7.3 (14.1%), final approach 5.0 (9.6%) |
| Vehicle E shoe guard live | 48.6 | Localization wait 34.2 (70.3%), drive command timeout 5.1 (10.5%), unknown 4.0 (8.3%) |
| Vehicle E GPU stuck | 51.3 | Localization wait 39.9 (77.9%), unknown 5.5 (10.7%), drive command timeout 2.9 (5.7%) |
| Vehicle E around shoe | 40.5 | Unknown 17.1 (42.2%), monitor stop with unassigned source 9.3 (23.0%), recovery 8.8 (21.8%) |
| Vehicle E CUDA | 45.4 | Unknown 16.5 (36.4%), monitor stop with unassigned source 13.9 (30.7%), recovery 9.6 (21.2%) |
| Vehicle F added interval | 64.3 | Unknown 29.4 (45.7%), monitor stop with unassigned source 14.8 (23.0%), recovery 12.8 (20.0%) |
| Vehicle G added interval | 67.9 | Unknown 30.2 (44.5%), recovery 24.3 (35.8%), monitor stop with unassigned source 9.4 (13.9%) |
| Sim merged lab explore, seed 7, clustered tour | 150.6 | Recovery 93.5 (62.1%), planner no path 44.5 (29.5%), unknown 10.4 (6.9%) |
| Sim merged terrain go-and-return, seed 23, early backup | 77.0 | Recovery 38.2 (49.5%), unknown 23.9 (31.1%), controller failure 10.0 (13.0%) |
| Sim diag1 hazards | 69.1 | Unknown 37.5 (54.3%), recovery 17.5 (25.4%), mission pause 3.9 (5.7%), planner no path 3.1 (4.4%) |

On the 12-10 control, 70.8 of the 133.0 low-translation seconds were turns.
The scorecard's active-goal stopped fraction was 11.6%, with 62.0 m at
0.105 m/s for the whole recording. F's full capture reproduced 18.1% zero
messages at the shared Nav2 topic and 59.4% at the monitor output. Its
active-goal stopped fraction was 53.3%. The goal-active CPU average was
92.9% across cores. The bag-wide recorded map-to-odom rate was 2.33 Hz and
the added interval measured 1.11 Hz. These recorded rates and the separate
[live consumer probe](06_autonomy.md#moving-slam-timing) use different
measurement windows.

Of F's 109.7 low-speed seconds, 33.3 were attributed to a monitor reduction,
24.4 to observed logic decisions, 5.1 to timing symptoms, 3.1 to mixed
causes and 43.8 remained unresolved. There were 629 active-goal depth age
rejections and two scan age rejections. F had 1.8 seconds of monitor
reductions consistent with scan returns as the sole source in the matching
samples. The bulk of the reductions had no attributable sensor. No stale
source veto was established. In the Humble monitor the rejection removes
that source's points from the calculation, so those warnings alone cannot
explain a zero. The 60% localization limit overlapped 3.5 low-speed seconds
and was not established as a primary cause. E shoe guard live and E GPU
stuck had about 93% and 94% goal-active CPU use with 1.22 and 4.08 Hz
bag-wide map-to-odom, respectively. Those two runs have the clearest
localization-wait evidence.

The `chk14` terrain seed 23 and `chk15` lab seed 7 go-and-return scorecards
failed home by 2.84 m and 4.28 m with 45.7% and 43.5% stopped, respectively.
The terrain log reported 22 lethal-start plans. The lab reported 42
optimizer failures and 40 failed backups out of 41 starts. The runs also
logged 30 and 386 behavior-tree overruns, respectively. The `chk14` through
`chk16` artifacts do not contain matching bags for second-by-second
attribution. Their logs corroborate specific failure loops, alongside the
separately bagged simulations above. CPU headroom was not measured in those
scorecards.

Ranked logic changes to qualify with the complete package:

1. Change the plan or viewpoint after a lethal start, no path or failed
   backup. Suppress another retry against the same blocked approach until
   pose or traversability changes. Give inverted retrace the same checked
   lateral or reverse alternatives along reachable breadcrumbs. G's added
   interval spent 24.3 s in recovery and ended with a blocked retrace.
2. Have the local planner slow or steer around the predicted swept-footprint
   conflict before the monitor intervenes. Keep the monitor's hard stop for
   observed collision risk. As depth ages, reduce speed proportionally
   while a fresh scan covers its plane, and preserve braking for observed
   low obstacles and drop edges. F's monitor caused 33.3 low-speed seconds
   across the full capture. Log the winning source, input age and scale at
   the decision so the next run can distinguish a real obstacle from an echo
   or a late frame.
3. Keep bounded progress through transient map lag when the scan and
   odometry support it. Reissue once after confirmed inconsistency clears,
   then keep ownership through the final-approach handoff. E's 34.2 and
   39.9 s localization waits make this more urgent than tuning the final
   tolerance alone.

Progress on items 1 and 3 is in code with unit tests only. No sim or vehicle
run has measured it yet:

- In `chk15` lab seed 7, Nav2 refused 37 of the 40 failed backups at once
  with its own costmap check. The other three waited out the BackUp time
  allowance, 48 s in total, while the selector held a blocked reverse at
  zero. `chk14` terrain seed 23 had three such 20 s waits. The selector now
  drives the request diagonally backwards or sideways when that direction is
  measured clear
  ([Recoveries](06_autonomy.md#recoveries)). The 37 instant refusals come
  from the navigation tree and are still open.
- A failed retrace path is no longer repeated from the same place. Lateral,
  back-off and older-breadcrumb routes follow
  ([retrace](06_autonomy.md#retrace-home)).
- After a scan or TF gap, a map edge that lags up to the loss age now
  confirms recovery when scans, the base pose and the correction agree
  ([either face](06_autonomy.md#driving-on-either-face)). Before, two edges
  had to arrive inside 0.75 s.
- Open: in `chk14`, 16 of 17 lethal-start slides ended within 0.1 s with
  "mapped obstacle in remaining slide", always toward the same heading
  every 8 s cooldown. A likely cause is in the escape selector. It checks the
  lethal-overlap exit over the chosen heading's full reach, up to 0.4 m, but
  then commands the shorter 0.20 m default slide. The remaining-slide check
  then fails at once. Rejecting a heading at a pose where it failed, and
  sliding far enough to leave the overlap, needs a change in the selector's
  Python reference and native node. That change was outside this task.

A matched priority and executor trial on Jetson is still needed to estimate
the CPU contribution. Keep depth, people, recording and the native nodes
running. Compare against the 12-10 control and check at least 8 Hz
map-to-odom, under 10% zero commands and under 20% active-goal stopped time
on both faces.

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

**Status after the 2026-12-11 overnight work.** Done or partly done:
B3 (narrower loop-closure search after a false closure between identical
warehouse aisles), B5 (the 180° heading error after a simulated flip came
from the simulator's IMU axes; capture-time scan TF and a re-issued Nav2 leg
after the outage), C2 (graded terrain cost built but off: real D455 floor
reads 57 % rough), terrain hard limits from an Isaac PhysX sweep (25 mm,
14°, docs/06). The low-SoC battery case returns from home without exercising
the drive back. B4 and the C3 package integration await closed-loop
qualification. The release bar for
"fully autonomous" on this vehicle is all of: the 20-case simulation matrix
passing with zero contacts on two seeds per case; the Isaac go-and-return
passing on the release source; and the TEST_DAY steps 1–15 passing on the
vehicle with one or fewer interventions per 15 minutes. A supervised field
test is the only evidence that counts for the last one.

**A. Ground truth from the real rover (before anything else).**
Measure the placeholders that every result above depends on: wheel radius,
mass and centre of mass, body height, LiDAR and D455 mounts, steering signs.
Record still and driving bags with the D455 depth stream, run
`rover_sim calibrate` on them and replace the datasheet noise in `sim.yaml`.
Then run the same go-and-return on the vehicle and in simulation and compare.
*Check:* simulated and real goal errors within 2× of each other; flip study
re-run with measured mass and body.

**B. Accuracy and robustness (software only).**

1. *Precise final approach.* The [mission handoff and pose controller](06_autonomy.md#precise-final-approach)
   are implemented for GOTO and HOME, with a bounded attempt and normal Nav2
   completion as fallback. Full-stack validation is pending. *Check:* at least
   9 of 10 `goreturn` seeds with both truth arrivals within 5 cm, then confirm
   Humble timing on the Jetson and measure physical error on the rover.
2. *LiDAR odometry into the ESKF.* The [scan-pair update](05_estimation.md#lidar-velocity)
   is enabled by default. See [B2 results and remaining checks](#b2-lidar-odometry-into-the-eskf).
3. *Corridor-safe SLAM.* The narrower loop search is in `slam.yaml`.
   The localization-health monitor and exploration policy are implemented.
   [Real boot-bag replay](05_estimation.md#field-bag-threshold-replay) covers scan
   cadence and map corrections. Live covariance tuning, the Humble/Jetson
   mission response and CPU budget, and supervised vehicle validation are open.
   The proposed finer loop-closure acceptance threshold still needs evaluation.
   *Check:* warehouse patrol SLAM p95 < 0.2 m over 10 seeds.
4. *Keep moving around people.* The controller should anticipate crossings,
   slow early and leave space by passing behind or sidestepping. Treat a
   collision-monitor stop as a last resort. The [Omni MPPI critic and simulation
   metrics](06_autonomy.md#passing-moving-people) are implemented in source.
   Check controller cadence and critic time on Jetson, and compare stop-time
   fraction, sharp decelerations, minimum clearance and time to goal in walking-
   actor trials. The acceptance target is zero progress-check failures and zero
   collision-monitor stops in 10 feasible walking-actor seeds. Humble and Isaac
   runs and supervised validation on this rover are pending.
5. *Recover after a flip without moving.* Implemented and unit-tested the
   [one-scan map match and bounded goal wait](06_autonomy.md#driving-on-either-face).
   Synthetic rooms exercise rotation and translation, and a featureless
   corridor exercises rejection. *Open check:* Run `lab:flip` on Humble to
   show SLAM error < 5 cm for both landings before the first wheel turn.
   [Inverted scan health](05_estimation.md#inverted-scan-health) and
   [breadcrumb return](06_autonomy.md#retrace-home) have unit coverage.
   The new `lab:flip_degraded` score requires an autonomous retrace home
   with zero contacts. Both scenarios still need a Humble run. Jetson
   timing, odometry drift on long returns and vehicle behavior remain open.
6. *Automatic tuning.* The parallel scenario runner is fast enough to tune
   MPPI and costmap weights by search (Bayesian optimisation over a seed
   set) instead of by hand. *Check:* the tuned set beats the hand set on a
   held-out seed set.

**C. Perception beyond a flat floor.**

**2026-12-12 status.** Vehicle and simulation launch select the C++ D455
producer. It uses the same native stereo measurements and automatically
selects the CUDA or CPU path. The Python CuPy and NumPy paths serve as
reference implementations. [Native D455 verification](#native-d455-verification)

1. *Qualify the per-frame ground fit.* The D455 branch fits a plane to
   measured stereo with a bounded RANSAC search around the mount geometry.
   Measure its error on pitched floors and rigid 1–6 cm boards, including
   both wheel tracks and reflective flooring. The fitted plane alone does
   not establish that the rover can climb a slope or a step.
2. *3-D traversability map.* Partly built: the rolling 5 cm height grid
   already measures step, grade and roughness, and a graded
   `terrain_caution` costmap layer now prices crossable rough ground
   (docs/06). Still planned: hard limits taken from an Isaac PhysX tolerance
   sweep instead of the single 25 mm / 10° values, a map that persists
   beyond the 4 m rolling window (nvblox or GPU elevation mapping), and a
   real board and ramp check.
3. *People and object detection.* The default D455 person node adds camera
   confirmations to B4's predictive cost. The [NanoDet package export](03_setup.md#packaged-people-detector)
   uses Apache-2.0 weights. This worktree provides the offline exporter;
   the weight file was unavailable during verification. Score false detections
   on person-free frames and recall on labelled people in the `151147` clips.
   Jetson inference, controller cadence, and passing clearance in motion still
   require measurement. General object detection and `Observation` publishing remain planned.
4. *Rear and side coverage.* The depth layer only sees forward; a second
   small depth or ToF sensor on the back (both faces work after a flip) closes
   the blind side that sideways and reverse moves rely on.

*Check:* a ramp-and-kerb world in the simulator (needs terrain in
`rover_sim`, see D2) and the real lab floor.

**D. Capabilities.**

1. *Behaviour tree for missions.* Move `mission_node`'s retries and
   recoveries into one BehaviorTree.CPP tree with named, logged decisions, so
   new missions are composed, not coded.
2. *Terrain in the ROS simulator.* The
   [heightfield model](09_simulation.md#terrain-and-physical-flips)
   derives attitude from wheel contacts and initiates rollovers from
   study thresholds. The scored exploration drop and rough-ramp crossing
   still need closed-loop Humble qualification.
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
perception on recorded data. Compare the native CPU and CUDA paths on the
same frames, then profile the vehicle stack with the same Station and
recorder workload. Measure controller deadline misses, sensor gaps,
per-process CPU, RAM and GPU load.
[Vehicle CPU budget](06_autonomy.md#vehicle-cpu-budget)
[Jetson profiling](03_setup.md#jetson-compute-measurements)

### Native D455 verification

The Python CuPy vehicle run reported 82–115 ms/frame at 5.8 Hz with a
saturated CPU core. The C++ producer runs marking and retention on the host and
uses CUDA for projection when available. The Jetson target is under
20 ms/frame at 15 Hz. [Producer and test command](06_autonomy.md#native-depth-producer)

The standalone Windows CPU comparison matched 379 registered captures
from the two `20261210-151147_boot` clips. The test checks floor and obstacle
points, floor patches, confirmed lips, clearing endpoints, retained occupancy,
and the braking and collision products. Synthetic sequences also exercised
object withdrawal and an inverted camera observing and then clearing a lip.
The native command gate paired 1,107 of 1,108 recorded commands. The 886 paired
translating commands added zero depth stops and zero depth slowdowns.

| Recorded clip | Compared frames | C++ CPU p50 / p95 (ms) | Python NumPy p50 / p95 (ms) |
|---|---:|---:|---:|
| `151956_escape` | 192 | 2.35 / 4.46 | 9.07 / 14.87 |
| `152110_escape` | 187 | 5.05 / 8.50 | 15.12 / 20.96 |
| `013713_estop` | 150 | 7.37 / 11.38 | 16.59 / 23.20 |

The latest run, `20261212-013604_E_gpu_stuck`, had a truncated main MCAP.
The comparison used a copy of its complete records. The 162 raw captures in
`014015_estop` had no fresh matched pose in the recovered data.

Humble transport and launch, CUDA equivalence, full-stack Jetson timings and
closed-loop behaviour remain open. The Windows core timings omit ROS
serialization, capture-time TF wait and concurrent Nav2 and recorder load.

#### D455 driving latency, Step E

`20261212-025550_E_cuda_latency` at `485b11c` used the native CUDA producer.
The parked probe and the 75 s Step E probe track different load conditions.
The MCAP has an incomplete footer and recorder stalls. The table uses the
live probe for delivery and wheel timing, and complete MCAP records for
node diagnostics.

| Stage or signal | Parked | Driving Step E |
|---|---:|---:|
| Depth image at local take | 15 Hz, 91 ms p50 | 14.39 Hz distinct stamps, 445 / 699 ms p50 / p90, 254 ms maximum receipt gap |
| Aligned CameraInfo at recorder | 13.73 Hz in the preceding minute | 4.33 Hz, 15.12 s maximum recorded receipt gap |
| Collision cloud at local take | 7.8 Hz, 99 ms p50 | 2.71 Hz, 185 / 330 ms p50 / p90, 14.69 s maximum receipt gap |
| Native pipeline wall time, sampled in seconds with publication | 4.68 / 7.09 ms p50 / p90 in the preceding minute | 8.88 / 18.37 ms p50 / p90, 27.06 ms maximum sampled |
| Native paired-frame queue, sampled in seconds with publication | 0.03 ms p90 in the preceding minute | 0.05 ms p90 |
| Local odometry at local take | — | 24.60 Hz, 5.69 ms age p90 |
| Depth and scan evidence age at sampled wheel write | — | 9.22 s and 316 ms p90, respectively |
| Sampled wheel writes and controller warnings | — | 5.00 Hz, 36 missed-loop warnings |

Of 68 Step E depth status records, 51 ended with `stale camera capture`.
The image take median exceeded the producer's 350 ms admission limit. The
old pipeline also required an aligned CameraInfo stamp and so depended on
the much sparser aligned stream. The RealSense 4.59.2 callback could publish
depth twice with one frameset stamp when the aligned frameset lacked RGB
and IR2, consistent with the excess of receipts over distinct stamps.
The journal contains 969 collision-monitor timestamp warnings and one
backup in the probe window, and 2,071 timestamp warnings and ten backups
across the whole journal. Most warnings name depth.
The wheel age estimates use the latest available evidence at the sampled
write. A collision-cloud gap increases this age even when the write succeeds.

The RealSense node reported USB 3.2 at bringup. The journal has no camera
reset or transport error in the probe window. CPU scheduling, USB service
time, camera clock mapping and DDS latency were not instrumented separately.
Capture-time TF was an observed wait in the preceding minute. Step E
lookups already returned immediately and the sampled queue was short.
CUDA synchronization and per-frame geometry work are included in the
pipeline time. The successful samples showed zero raw obstacle marks and
zero braking points. They leave compute time on unprocessed frames unknown.

Publish native depth independently of RGB in the vehicle profile and
admit the latest image with its exact native calibration and TF. Keep the
normal Linux scheduler while measuring the lower-workload profile. Check
matched upright and inverted driving runs for the producer targets and
the full control budget. Include per-process CPU, camera publish and DDS
receive ages, Station/people delivery, and replay of new clips with their
own timestamps. The archived command replay qualifies recorded geometry.
Camera delivery, CUDA timing and closed-loop performance with this profile
require a new vehicle measurement. [Producer and acceptance procedure](06_autonomy.md#latency-acceptance-on-jetson)

#### Step E2 shoe and mission arrival

`20261212-032724_E2_cap70_over_shoe` ran at `84b1a15` with speed cap 70 and
native unfiltered Z16. The main MCAP has a truncated tail. Times for GOTO
below are relative to the recorded command. The reported shoe location
near map `(0.94, 0.18)` is approximate.

| Stage | Evidence from the readable archive |
| --- | --- |
| Raw depth | The main bag has native Z16 pixel samples at 160 × 120 with matched intrinsics. The full-resolution clips miss the outbound leg. The native CPU core classified elevated returns in the approximate shoe region in 14 sampled captures during the first 7.2 s. In the first sample the nearest qualifying return was 1.09 m ahead of the base, and the qualifying points reached 8.4 cm above the fitted floor. The sample cadence cannot establish consecutive exposure confirmation. |
| Marking and clearing | The first 14.9 s contain 162 empty collision clouds, 174 empty guard clouds and 162 empty low-mark clouds. Across the readable bag all 3,357 collision clouds and 4,109 guard clouds were empty. The only retained-object snapshot was empty. A 3 × 3 cell window around the reported crossing position was free in the seven local and three global grids sampled in that interval. The earlier native CUDA Step E run also reported zero elevated samples, before unfiltered Z16. These observations put the first visible failure at marking, before temporal confirmation, clearing or monitor filtering. The capture does not isolate the underlying CUDA or on-target execution fault. |
| Command path | In the same 14.9 s, all 116 controller, 289 selected and 288 monitor output commands were nonzero. Peak monitored translation was 0.14 m/s. The drive reported motion on 71 of 75 writes. The first of 113 monitor approach events arrived at +16.5 s without recorded depth points. The 85 s probe measured depth-to-wheel age at 359 ms p90, about 5 cm of travel at 0.14 m/s. This delay matters once marks exist. |
| GOTO | The rover entered final approach at +15.9 s. At map pose `(1.421, 0.198)` the estimated error was 13.1 cm and 1.1° from the goal. During that pose attempt 231 of 232 selected commands and 48 of 222 monitor output commands were nonzero. Precision timed out at +27.4 s, then the ordinary Nav2 leg stalled and retried. The first requested waypoint ended its observed leg at 11.3 cm error. |
| HOME | The pose controller handed the goal back after the pose left its region. The Nav2 fallback was manually cancelled after 78 s at 13.1 cm error. A later HOME finished at 0.9 cm. |

Use the host classifier for both projection backends and keep native view
confirmation and retention. Keep GOTO and HOME tolerance acceptance active
through Nav2 fallback. The native CPU comparison and the reference replay
both paired 1,107 commands from `20261210-151147_boot`, including 886
translating commands, with zero added depth stops and slowdowns. The native
fixture also produced and retained marks for a 5 cm obstacle in inverted Z16
with missing pixels. [Depth producer](06_autonomy.md#native-depth-producer)
[Mission arrival](06_autonomy.md#precise-final-approach)

With cap 70 and the full package active, qualify a 5 cm board and the shoe
on both faces. Check for confirmed guard and costmap marks before the tyre
envelope reaches each obstacle, then measure clearance and goal completion.
The E2 partial-bag baseline was 9.8 Hz map-to-odom, 40.3% explicit zero
monitor outputs during goals and 61.8% goal stopped time. Use the
[whole-package targets](#moving-slam-budget-2026-12-12) on the new run.
Jetson CUDA projection, native scheduling, the Humble action handoff and
closed-loop contact-free performance require vehicle evidence.

### B2 LiDAR odometry into the ESKF

Enabled by default in the estimator. The archived bag comparison passed the
per-run start-aligned criterion on all seven scorable runs. A Humble launch
and the Jetson load check are still pending.
[Estimator and limits](05_estimation.md#lidar-velocity)

[Replay tool](../tools/replay_lidar_odometry.py)

```text
uv run --offline tools/replay_lidar_odometry.py /path/to/vehicle_runs --output lio.json
```

Both replay arms run the same ESKF on the recorded IMU and wheel states.
The replay reconstructs wheel-filtered upright scans for these bags using
the capture-stamped relay TF. It compares both arms with recorded
`/odometry/local` composed with the available SLAM `map → odom` correction.
Start alignment is once per reset. The relative metric compares translation
in the starting body frame of each window. The stable subset keeps windows
where the recorded map correction stays within 2 cm and 1° of its value
at the start. This reference shares sensor and odometry inputs with replay.
The numbers measure trajectory agreement.

| Run | Start-aligned mean (m) | 1 s relative mean (mm) | Stable 1 s relative mean (mm) |
|---|---:|---:|---:|
| 20261209-202814 | 0.04805 → 0.03826 | 1.41 → 1.42 | 0.74 → 0.74 |
| 20261209-203202 | 0.00041 → 0.00041 | 0.05 → 0.05 | 0.05 → 0.05 |
| 20261209-203402 | 0.00032 → 0.00032 | 0.04 → 0.04 | 0.04 → 0.04 |
| 20261209-203823 | 0.10362 → 0.10178 | 0.71 → 0.71 | 0.16 → 0.16 |
| 20261209-204639 | 0.25163 → 0.24702 | 3.23 → 3.40 | 1.28 → 1.45 |
| 20261209-205043 | 0.05851 → 0.05760 | 1.44 → 1.49 | 0.53 → 0.59 |
| 20261210-151147 | 0.70967 → 0.65059 | 19.48 → 19.45 | 10.41 → 10.44 |

The table goes from wheel and IMU to wheel, IMU and LiDAR. The unweighted
mean start-aligned error fell from 0.16746 m to 0.15657 m. The 1 s metrics
were mixed, with changes below 0.2 mm per bag at the shown precision.
Ten earlier bags had neither a scorable SLAM trajectory nor matched
upright scans. Runs 203202 and 203402 had no recorded translation above
0.02 m/s and gave identical estimates in both arms.

On the Dec 10 run the previous fusion gave 0.86191 m. Disabling its wheel
downweighting and suppressing fusion at standstill still gave 0.85483 m.
Correcting the interval-to-present translation in an ablation brought the
error near the wheel/IMU result. The final version limits fusion to steady
motion and applies the scan residual along measured travel. That run had
9.83 Hz scan capture, a longest gap of 828 ms at capture and 865 ms at
bag receipt, and 1,358 accepted updates. The single-threaded Windows
replay spent 0.43 ms per input scan on average and 1.94 ms at the 95th
percentile per attempted pair. ROS transport, TF handling and Jetson
scheduling need on-target measurements.

The [D455 command replay](../tools/replay_d455.py) for `20261210-151147_boot`
returned 0 additional translation patch/guard stops and 0 extra guard
slows on both clips with either evaluation pose. It uses recorded odometry
and commands. Live interaction with Nav2 still needs testing.

*Pending checks.* Verify Humble launch and capture-time TF in both faces.
Measure scan age and Nav2's 10 Hz deadline on the Jetson with the full
stack. Check slip telemetry and trajectory agreement against an independent
pose reference on a supervised rover run. The simulation targets are to
halve mean `odom_error_m` and keep peak warehouse SLAM error below 0.3 m.

### D455 GPU experiments on the Orin Nano

The optional Light ESS launch and paired-replay procedure are available in
[D455 setup](03_setup.md#optional-light-ess-stereo-on-orin-nano). The current
recordings contain no synchronized IR-pair/ESS outputs for a field comparison.

Keep the current JetPack 6.2.1 / Humble installation. Use the Isaac ROS
**release-3.2** container for offline replay first. NVIDIA lists Orin with
JetPack 6.1/6.2 for this branch. Its D455 example pins firmware 5.13.0.50,
SDK 2.55.1 and wrapper 4.51.1-isaac. Record the vehicle's installed versions
before a comparison. Replaying topics avoids changing its firmware and allows
the existing driver to retain ownership of the USB device.
[Supported platforms](https://nvidia-isaac-ros.github.io/v/release-3.2/repositories_and_packages/isaac_ros_nvblox/index.html)
and [RealSense setup](https://nvidia-isaac-ros.github.io/v/release-3.2/getting_started/hardware_setup/sensors/realsense_setup.html).

| Order | Offline experiment | Decision measure |
|---|---|---|
| 1. ESS Light stereo | Record synchronized native left/right IR and both calibrated CameraInfo streams. Replicate rectified mono into RGB8 for ESS and preserve identical capture stamps. Start with the 480×288 Light model, retain its confidence rejection and convert disparity using the calibrated focal length at the output resolution and stereo baseline. | Compare board-height error, floor coverage by distance, false support at a lip, shoe/leg marks, and image-to-decision p95 against native stereo on the same frames. [ESS 3.2 input and model contracts](https://nvidia-isaac-ros.github.io/v/release-3.2/repositories_and_packages/isaac_ros_dnn_stereo_depth/isaac_ros_ess/index.html) |
| 2. nvblox | The default autonomy launch starts a bounded local TSDF and shadow costmap when nvblox and CUDA are detected. Replay uses recorded depth, intrinsics and timestamped odometry. | Measure blind-zone retention, clearing of moved surfaces, false marks on reflective floors and stack headroom. [C2 decision and measurements](#c2-gpu-depth-memory) |
| 3. Depth Anything V2-Small | Try the indoor metric Small checkpoint on synchronized RGB in shadow. Check scale and positive-depth residuals against nearby *native* stereo in each frame. Bound inference rate and keep a separate validity/provenance channel for the estimates. | Count additional obstruction warnings and false warnings on glare, glass, smooth boards and stair lips. Predicted depth alone cannot authorize clearing or travel. This is a model integration with TensorRT on the installed JetPack, with no upstream Humble/JetPack qualification. [Model and metric variants](https://github.com/DepthAnything/Depth-Anything-V2) |

Measure one addition at a time with SLAM, LiDAR, recorder and Station running.
Compare p95 sensor age, worst one-second scan rate, frame drops, RAM and
power against a CPU-only reference from the same replay. A denser image
is worthwhile only if more traversable floor is correctly recovered without
additional false clearance at annotated hazards or worse scan freshness.

### C2 GPU depth memory

The retained D455 memory still supplies the production costmaps. The nvblox
ESDF feeds a shadow costmap on supported hardware. Select the production
source after paired measurements show whether the GPU slice retains more
surveyed low obstacles and drop lips through blind-zone passes, with no
increase in false floor marks or persistence after a target moves. Check
upright and inverted passes, sensor age, controller deadlines and memory
on the Orin Nano before qualifying a change. Keep the native positive lip
layer until a replacement demonstrates surveyed drop coverage.

The `20261210-151147_boot` CPU replay registered 379 of 380 depth frames
across two clips. The atrium chair labels matched 8 of 21 occupied cell
observations at exposure, 45 of 206 at 0.5–3 s after an observation, and
5 of 6 after leaving the usable field of view. These denominators count
repeated cell observations. Across both clips, 216 of 13,382 cells with
native floor evidence also had a retained mark. The two stereo measures
can disagree on a real surface, so that count is a false-mark candidate
count. The run supplied no confirmed retained lips or independent lip
survey. The command-cadence replay recorded zero additional depth stops
and slowdowns across 886 translating commands.

The GPU replay, shadow layer startup, voxel eviction, inversion and
target timing await verification on a supported Humble/CUDA host.
[Offline comparison procedure](03_setup.md#nvidia-nvblox-on-jetpack-6)
