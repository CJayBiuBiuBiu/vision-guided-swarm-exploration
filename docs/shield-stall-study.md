# Shield-stall continuity across WAIT decisions

In the [near-goal comparison](near-goal-swarm-study.md),
seed 71426 produced 19 early WAIT closures for robot 1.
Each closure followed a low-clearance check. From 57 s
onward, that robot's first and last navigation positions
were 0.013 m apart. The forward shield stopped 292 of its
310 navigation commands in this interval. No recovery
report came from robot 1. The low-level timer reset each
time the coordinator retired the waypoint. Replaying the archived
navigation samples through the new timer first raises the signal at
63.378 s. At that point it has counted 3 s of shield-stopped navigation
across one idle gap, with 2.2 mm of displacement. This replay checks
detection timing on the original trajectory.

The new mode preserves evidence of shield-stopped forward
requests across a policy idle gap of at most 2.25 s. This
window covers the 1.60–2.10 s gaps in the archived episode.
Only fresh scans and forward requests of at least 0.05 m/s
contribute blocked time. A gap adds zero blocked time.
Movement of 0.15 m, a clear navigation sample, a long gap,
inspection and explicit navigation holds clear the evidence.
After 3 s of blocked active navigation across at least one
idle interruption, the explorer requests the existing
guarded recovery. The clearance checks, motor limits and
high-level WAIT behavior are shared by both test arms.

Each run uses three robots and a 120 s horizon. Both arms
use the fixed MAPPO, RGB and DDPG checkpoints, near-goal
tracking, scan-visible waypoints and guarded recovery.
The controller setting changes from
`stuck_continuity_mode:=reset` to `:=shielded`. The two
previous-layout seeds are 71424 and 71426. The new offset
switchback layout has seeds 71901 and 71902. Seed 71322
checks the setup. Each arm runs once per seed.

Shield-stopped robot-seconds sum adjacent navigation
samples with fresh scans, a forward request and a front
reading at or below 0.20 m. This metric excludes gaps and
sums over the three robots. Early WAIT endings refer to
the first 3 s after assignment. Laser threshold events
and stuck reports are also reported. The latter include
the new detections in the shielded arm.

Use project revision `83dd2a3` for the archived study
fingerprints. Prepare and source the ROS workspace
through patch 26.

```sh
python3 scripts/run_shield_stall_study.py smoke "$ROS_PROJECT" "$ACTOR" "$RGB" "$SMOKE_OUT"
python3 scripts/run_shield_stall_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT"
python3 scripts/run_shield_stall_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT" --audit-only
python3 scripts/report_shield_stall_study.py "$FORMAL_OUT" "$ANALYSIS_OUT"
python3 scripts/replay_shield_stall_gates.py "$ROS_PROJECT/turtlebot_ddpg" "$STUDY_OUT" "$GATES_CSV"
```

Use `smoke/` and `formal/` under `STUDY_OUT` for the
diagnostic replay. It aligns waypoint retirements with
navigation samples and tests the timer on the recorded
commands. The replay estimates trigger opportunities.
The runtime recovery logs determine actual activations.

The two smoke runs passed the launch, telemetry and
checkpoint audits. Coverage was 86.23% with reset and
97.62% with continuity. Both logged zero laser threshold
events. Neither recorded an interrupted shield stall, so
the observed coverage difference cannot establish an
effect of the new trigger. The minimum recorded front
clearance was 0.350 m over 4,491 navigation samples.
Each run had one early WAIT ending, both with a blocked
or disconnected map route and front clearance above the
laser stop threshold.

## Formal results

All eight runs completed the 120 s horizon and passed
the second audit. The archive records the common model
fingerprints and the map fingerprint for each pair.

| Measure | Reset | Shielded continuity |
| --- | ---: | ---: |
| Mean final coverage | 74.14% | 62.12% |
| Mean team path length | 42.03 m | 38.18 m |
| Stuck reports | 22 | 23 |
| Laser threshold events | 6 | 4 |
| Shield-stopped robot-seconds | 51.30 | 15.30 |
| Early WAIT endings | 41 | 22 |
| Interrupted shield stall triggers | 0 | 0 |

Coverage in the enabled runs was lower in all four
pairs. The mean paired difference was −12.01 percentage
points. No run reached 90% coverage. The extra trigger
never activated, so the coverage and motion differences
do not measure the effect of an interrupted-stall
recovery. The study uses one run per arm and seed and
one new layout. The new mode remains opt-in.

### Why the detector stayed inactive

In the enabled 71426 run, robot 1 had eight early WAIT
endings due to low clearance. Of 715 navigation samples,
36 met the fresh-scan, forward-request and shield-stop
conditions. Samples with front readings above 0.20 m
repeatedly broke the sequence. Replay estimated at most
1.099 s of eligible time across a brief WAIT. In the
enabled 71901 run, robot 3 reached 3.800 s of eligible
time in continuous navigation, but only 0.100 s in a
sequence with a short WAIT. The regular stuck detector
reported recovery for that robot. Seed 71902 recorded
no navigation sample at or below the stop threshold in
the enabled arm.

Replay of the reset runs found candidate trigger times
of 60.799 s for robot 1 in seed 71426 and 58.701 s for
robot 3 in seed 71901. These replay results depend on
the recorded trajectories, which differed across paired
runs. They estimate when the detector could raise a
signal. Neither replay measures the motion that would
follow a recovery. This leaves its closed-loop effect
unmeasured.

[Experiment records](../ros_gazebo/experiments/2026-11-29-shield-stall/)
include the run manifests, per-robot trigger diagnostics,
paired deltas, plots and artifact checksums.
