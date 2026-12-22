# Rover One · 14 December KST · HOLD

One production graph for vehicle and simulation. Start at c6ae6ff. Leave
rover_drive, independent Layer 0, cap 70, serial, Station, D800 filtering,
MPU, ESKF, upright scan and flip frame/sign handling intact. Preserve the
native depth guard, command selection, velocity smoothing, collision monitor
and recording. Floor depth cannot establish clear ground. Use measured
obstacles, keep drop protection and qualify on a surveyed level course.

Replace the overloaded navigation servers, SLAM and mission handovers with
one scan-driven S11 pilot from 5d26b96. Integrate estimator motion between
scan corrections, publish map and TF, feed the existing guarded command
path. Use its native grid search, continuous frontier pursuit, predictive
crossings and direct goal approach. One planner owns the path through
arrival. No second steering mixer, raw driver, rolling scans or shipping
experiment switches. Manual takeover stays available independently.
Session HOME only. No saved-map resume, patrol or unsupervised trials.

| By | Deliverable and decision |
|---|---|
| 00:45 | Integrate and host-test. Prepare ARM64 dependencies in parallel. |
| 02:30 | Humble build and smoke, real recording replay, same hallway/classroom and 16 walker cases against sealed reference and P. Reject invalid idle runs. |
| 04:30 | Fix observed failures, repeat affected cases, freeze source and start S27 ARM64 rehearsal with prebuilt rollback. |
| 06:30 | Verify hashes, install, rollback, live-graph preflight fixtures, data transfer and one-hour operator sequence. |
| 07:00 | Report measured comparison, artifacts and unresolved gates. Hard close 07:10. |

Require completed goals, exploration progress, zero contacts, under 10%
stopped outside arrival, no new replay stops, fresh inputs and sustainable
control with logging. Record misses, long stops, jerk, clearance and CPU.
Desktop timing and ARM emulation cannot certify Jetson headroom. Measure
on board only after clearance. No SSH, deploy or motion during HOLD.
