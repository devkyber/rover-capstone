# Field failure register · One · HOLD

Use the [operator card](OPERATOR.md). **P** means the read-only
[One preflight](tools/one/one_preflight.py), sampled parked with Station
released, at the correct face. **Visual** and **trial** checks need an
operator. A parked rate check cannot certify perception or motion. At the
first issue the operator stops, cancels and verifies standstill. Never
rely on Wi-Fi loss, a process exit, or a service restart to stop motion.
**Manual** means supervised Station takeover on healthy Layer 0 only.
**Park** means no further driving. **Previous** means a verified parked
rollback to the sealed cap-70 release, still under HOLD. No field rebuilds.

## Scope and evidence

Reviewed the 32 archived run directories from 9–12 December, their config,
run manifests, recorder logs, six journals, three latency reports and
the available MCAP streams. Of 97 files, 88 streamed to completion and
nine ended with a decode error. Of 32 manifests, 17 have no close field,
three say closed and 12 say open. The E/F/G 025550 snapshots overlap.
Count them once when measuring elapsed time. The 12 December S2 timeline
also flags eight missing boots and a missing first F trial. No claim of
exhaustiveness beyond the records available. A recorded DONE alone gives
no contact evidence.

Sources include [08](docs/08_plan.md), the capstone private team BOARD,
BRIEF, S2 timeline, Sol/Astra/Claude field reports, Codex w47 and w49–54,
S7c/S11b/S27/S30, test-day and supervisor notes, and the final ruling.
The archived build fields are often null. E4 and batch labels below use
the field notes. Timing counters from overlapping journals are symptoms,
not independent incidents. Proposed checks are not evidence of a field pass.

## Setup, power and control

| Failure and cause or remaining uncertainty | Prevention in One | Check in minutes | Immediate fallback |
|---|---|---|---|
| Long native builds, wrong image, missing Humble packages, QEMU/Docker EOF and interrupted deployment | Build externally, S27 verify source, separate pins, ELF machine and installed imports. Client EOF may leave a running container | Before travel verify digest, unpack into fresh ARM64 image, verify both slots. P checks installed overlay | Keep existing release parked if artifact absent or wrong |
| Wrong branch, partial overlay, stale symlinks, mixed Python modules. Journal shows 172 missing RetraceAlternatives imports, NumPy/SciPy mismatch warnings and a datetime import failure | Full commit archives, clean merged install, no user site, installed companion import probe, fixed prefix | P checks release hashes, service ExecStart, recorder build ID, live topics and restarts. Check startup journal for import errors | Previous if healthy, otherwise restore original service configuration stopped |
| Strict shell sourcing with unset Humble variables, build flags or scripts differing between PC and service | S27 setup without nounset, archive executable modes and flags pinned | Offline launch and install rehearsal, P active service/overlay | Previous. Do not patch live files |
| Boot waits on networking, stale service, competing ROS publishers, wrong device/process after restart | Keep one service and one driver. Verify service points at current | P service state, dependencies, restarts and TF. Visual single Station and one driver in graph | Park. Stop duplicate stack only with authorization |
| Wi-Fi lost in corridor, SSH/mDNS unreachable, clock skew, delayed browser/video | Use local Station, known address and local capture. No SSH in the hour script. Commands can persist after link loss | Visual telemetry and low-latency controls across course, P synchronized clock, fresh stamps. Check laptop network before motion | Local spotter intervention and park. Stay in covered area. Never use link loss as a brake |
| USB power/reset, U2D2 permissions or busy port, three sync read disconnects, possible brownout or PID restart | Keep native bus, independent timeout and E-STOP. Cancel active pilot on drive loss | P kernel, drive readiness, bus errors, all four hardware masks, steering feedback. Check power and connectors visually | Park and isolate. No bypass of a failed bus or uncertain stop |
| Wrong speed after a reset. Historical caps 30, 70 and 135. de07da6 source default differs from E4 vehicle setting | Use installed cap-70 config in both slots and derive pilot speed from it | P exact live integer and speed/radius consistency, repeat after each switch | Park on any discrepancy. Never launch raw de07da6 |
| Steering zero or wrap, blocked startup alignment, wrong signs, alignment hunting on small commands | Existing per-wheel offsets, nearest-turn alignment, travel limits, deadband and feedback | P commanded vs measured angle, fresh four-wheel sample, alignment flags. Visual straight-ahead reference. First authorized manual sign check | Park for mechanical mismatch. Manual only after verified steering |
| Drive timeout, sticky last manual input, old automatic resume after fault, E-STOP state lost across service restart | Keep independent drive. Pilot cancels on E-STOP or drive loss, pauses on teleop. No auto-resume after restart | P readable released latch and fresh drive state. Separately authorized operator stop and release check before GOTO | Physical intervention, park, isolate before switching. No assumption of a motor-side watchdog |
| Pico absent, weak cell, stale battery or critical cut-off | Keep battery guard and low-charge HOME request | P Pico sample age, rate, cell voltage and drive cut-off state | Park, replace or charge pack. Do not treat HOME as guaranteed |
| Wrong radius, slip at door, calibration load while driving, direction reversal | Keep measured configuration and ESKF. No calibration jobs alongside autonomy | Visual tape check against measured displacement and heading. 2.45 m vs 2.535 m wheel travel remains unresolved | Stop autonomous test on excessive discrepancy. Manual in clear area |

## Perception, timing and navigation

| Failure and cause or remaining uncertainty | Prevention in One | Check in minutes | Immediate fallback |
|---|---|---|---|
| Jetson load 9–13 on six cores, parked saturation and thermal/memory pressure. MPPI, map rebuilds, Python callbacks, recording and video competed | One scan-driven pilot, native grid, single-thread BLAS, remove planner/controller, behavior servers, SLAM and separate image inference from production | P CPU, temperature, RAM, TF, pilot age and throughput with logging. Repeat under representative load. Exact board margin unmeasured | Disconnect preview, cancel, manual. Do not return to heavy autonomy under overload |
| E/F deadline misses, GOTO moved 1.4 cm despite moving requests, recovery reported stale odometry 1,591 times in earlier run | Latest scan only, retry exact TF without blocking, no renewed stale pilot requests, bounded smoother, existing selector deadlines | P scan and TF age, pilot count, callbacks and both footprints. Compare requests, selected, monitored and wheel writes in active log | Cancel, manual. Do not extend deadlines |
| Partial first LiDAR turn seeded half map, rate fell to 2 Hz with 191 CRC errors, inverted tyre echoes vetoed travel | Keep driver filtering, external scan path and capture-time upright relay. No second mirroring | P raw and upright rates, CRC deltas, face and TF. Visual complete stable room and no stationary wheel arcs in both orientations | Park if blind. Manual only on surveyed ground with direct visibility |
| MPU FIFO overflow 18 times, SPI/data gaps, bias and mount tilt shifted, no odom at startup | Native IMU and estimator, existing alignment and calibration. S29 fixes overlapping simulator batches only | P IMU rate/age, FIFO counter and odom TF. Still check for drift, gravity and heading on both faces | Park on invalid alignment or face. Do not recalibrate from a moving sample |
| D455 missing HID/profile, stream restart, old timestamps ignored, unqualified GPU kernels, unavailable optional accelerators | Keep native depth, CPU path, calibrated mount, current collision points and retained marks. No dependency on nvblox | P depth image and collision rates, ages and per-interval misses. Visual depth preview and a stationary low proxy | Park autonomy. Manual clear course only, no glass, shoes, drops or people |
| Reflective floor about 1% valid, false roughness, blind zone and low objects missed by scan. E2 guard and collision stayed empty. Cause before confirmation unresolved | Floor absence cannot certify clearance. Use depth-owned object/drop snapshots and collision monitor. Require visible positive evidence | Parked proxy at measured location. Confirm actual points and retained mark, then withdrawal after removal. Message rate alone is insufficient | Remove hazard and park that test. No claim of stair or glass protection |
| Own tyres obscure D455 when turned, false marks or old objects block door, tray and chair-leg corner sweep, drop contact | Preserve calibrated geometry, measured steering and native guard. Keep swept monitor box separate from straight footprint. Source of some false cells remains unknown | P fresh steer and both polygons. Visual proxy with wheels straight and after authorized steering. Inspect doorway and corner margin | Cancel, manual back to clear area. Never shrink guard on site |
| E4 outbound succeeded once but HOME stalled, later batch goal outside reachable set, alternating sideways backups and drift, rollback also strange | One grid and direct pursuit, no Smac/MPPI or Nav2 backup action. Native selector can still intervene | Short clear GOTO then surveyed proxy detour. Watch pose, route, repeated retreats, lateral drift and progress. Check cap after switch | Cancel at first repeated recovery, manual. Previous is no guarantee of E4 behavior |
| Final-approach handoff timed out or oscillated near target, classroom S14f stall, premature HOME success at start | One goal owner through arrival. Use independent measured endpoint and evidence of outbound travel | Trial 0.5 m then longer GOTO and HOME, log true error, yaw and DONE. Never count idle or reset-origin HOME | Cancel and manual if stuck. Do not retry into an obstacle |
| EXPLORE gave up after 11–19 m², unreachable or exhausted frontiers, door stalls and stop-go | S11 reachable frontier search, recent progress, continuous pursuit and session return | Trial observe coverage beyond initial scan, doorway passage, stop fraction and HOME error. Empty route can still end early | Cancel, short clear GOTO only if qualified, else manual |
| Walker contacts and zero-motion invalid walker scores. Outages defeated predictive timing | LiDAR cluster motion, crossing prediction, guard and collision monitor. No live pedestrian qualification | Matched 16 cases including sensor-only. Require actual movement, clearance and zero contact. Parked check cannot prove it | Exclude people, manual stop and park. No human obstacle trial |
| Map jumps, repeated aisles, inverted retrace blocked, lost HOME across restarts | Upright scan, odometry and bounded scan corrections. One has a finite session map, no prior-boot restoration or global loop closure | Visual marked start and map alignment, both faces, measured HOME. Check map origin again after every restart | Cancel on drift. Manual return to marked start. Never rely on HOME after restart |

## Recording and evidence

| Failure and cause or remaining uncertainty | Prevention in One | Check in minutes | Immediate fallback |
|---|---|---|---|
| Missing boot IDs, null build fields, inconsistent config, premature parameter snapshot | Release exports identity, dedicated log root, preserve manifest/config | P checks live release and active run ID. Inspect run.json and exact settings before moving | Stop trial, retain failed folder, use a new run only after identity matches |
| Disk full, recorder subscribed but not writing, compressed or missing camera evidence, clips missed obstacle approach | Check byte growth, free space, explicit run, default sampled depth plus event clips. Full-rate colour and depth are not continuous | P recorder, disk and status. Check test recording before first motion. Check clip and sample timestamps | Park and preserve source. No raw-video load added during timing tests |
| Interrupted copy, SIGINT during finalization, invalid handles, unclosed MCAP, live copy mistaken for complete | Stop recording, allow post-event interval, validate close state and footer, hash copy to mounted storage before rename | P prior closure. Hour script checks destination and records hashes. Confirm copied folders and logs | Keep onboard original and partial copy separate. Retry to fresh storage after park |
| Sparse TF, missing mount, stale recorder timestamps, duplicate snapshots and invalid IDLE scores | Track denominator and age for every shadow run, retain raw evidence, score same simulator and seed | Verify movement, complete pairs, launch identity and stationary share before using comparisons | Mark inconclusive. Never promote a timing-only run to a driving pass |
