# Three-robot retest of the recovery progress window

The [fixed-pose test](attenuated-stall-study.md) found
0.691 m of displacement when the robot waited for a clear
front sector and measured progress after it began moving.
This study tests the same recovery in autonomous exploration.

The paired arms differ only in `recovery_entry_mode`.
The original arm allows forward recovery as soon as its
front sector clears the 0.20 m stop threshold, following
the normal heading check. The refined arm turns until
the sector reaches 0.35 m and starts the early progress
window at its first forward recovery command. Both arms
share the 6.25 s recovery cap, the 0.65 m displacement
criterion and the existing speed shield. Both use the
applied-speed stall detector.

The schedule runs both arms for 120 s using seeds 84011,
84000 and 84021. The cases share frozen LiDAR MAPPO and
DDPG checkpoints within each pair. They use the same
0.85 m opening probe and robot-local retry cooldown.
Arm order alternates. The audit checks the commanded
rotation and forward clearance, links recovery outcomes
to their displacement, and verifies the progress timer
when the refined recovery stops early. The analysis
reports first crossing, coverage at 120 s, and coverage
gain in the first 30 s after a completed escape when
the full observation window is available.

[Frozen schedule and input hashes](../ros_gazebo/experiments/2026-12-03-recovery-window-retest/experiment_manifest.json).

## Reproduce

Prepare through patch 39 and source the built workspace.
Use the audited 64-update training root as `ALIGNED_RUNS`.

```sh
python3 scripts/run_wait_aligned_training.py opening_recovery_window "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_recovery_window "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_opening_probe.py "$RUNS" "$ANALYSIS"
python3 scripts/plot_opening_probe.py "$RUNS" "$ANALYSIS/coverage.pdf"
```

Append `--recover-probe-audit` to the runner commands for
the archived experiment. Its first recovery exposed a
timestamp difference between the per-node and combined
logs. The [audit revision](../ros_gazebo/experiments/2026-12-03-recovery-window-retest/audit_revision_manifest.json)
records the use of the simulation-stamped combined log.
The runner revalidated the completed simulation in place
and resumed from the next scheduled case.
