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

Prepare and source the ROS workspace through patch 26.

```sh
python3 scripts/run_shield_stall_study.py smoke "$ROS_PROJECT" "$ACTOR" "$RGB" "$SMOKE_OUT"
python3 scripts/run_shield_stall_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT"
python3 scripts/run_shield_stall_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT" --audit-only
python3 scripts/report_shield_stall_study.py "$FORMAL_OUT" "$ANALYSIS_OUT"
```

The two smoke runs passed the launch, telemetry and
checkpoint audits. Coverage was 86.23% with reset and
97.62% with continuity. Both logged zero laser threshold
events. Neither recorded an interrupted shield stall, so
the observed coverage difference cannot establish an
effect of the new trigger.
