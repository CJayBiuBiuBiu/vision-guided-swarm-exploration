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

## Results

All six simulations passed the second audit.

| Seed | Original coverage | Refined coverage | Original first crossing | Refined first crossing | Original recoveries clearing the radius | Refined recoveries clearing the radius |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 84011 | 62.11% | 60.90% | 76.75 s | 94.50 s | No recovery | 1/1 |
| 84000 | 95.37% | 78.09% | 37.25 s | 64.25 s | 3/6 | 5/5 |
| 84021 | 50.66% | 57.71% | No crossing | 56.75 s | 4/4 | 6/7 |

The original arm cleared the 0.65 m radius in 7 of 10
completed recoveries. The refined arm cleared it in 12 of
13. Its remaining recovery reached the time limit. These
are event counts from the three runs per arm. Several
events come from the same robot. The arms logged one and
two LiDAR near-collision threshold events, respectively.

Mean coverage was 69.38% in the original arm and 65.57%
in the refined arm. The sole 90% attainment was in the
original 84000 run at 97.504 s. Both arms crossed in that
pair. The refined run crossed about 27 s later. Before
the first crossing, the original run logged 5.2
robot-seconds of recovery and the refined run logged
10.6. Over the first 30 s after crossing, coverage grew by
23.25 and 4.12 points, respectively. The timing and
coverage traces describe these trajectories. Each arm has
one launch per seed.

On seed 84011, the refined arm also cleared the radius
after an applied-speed stall. The robot moved 0.655 m in
5.40 s. The team added 9.03 coverage points during the
30 s after that escape. The event occurred before the
team crossed the divider. After crossing, the refined
run had less than 30 s left on the experiment clock.

The refined mode remains an experimental option. This
retest supports its ability to move beyond the failure
radius in these runs. It leaves the 120 s coverage
objective unresolved.

[Coverage figure and diagnostics](../ros_gazebo/experiments/2026-12-03-recovery-window-retest/analysis/).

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
