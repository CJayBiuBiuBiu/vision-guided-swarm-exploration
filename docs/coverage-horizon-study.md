# Coverage efficiency and time to the 90% target

A fixed 120-second observation measures how quickly the team explores. The time to 90% addresses whether and when it reaches a map coverage target. This diagnostic uses a 300-second hard limit and reports both quantities from the same trajectory. The three evaluation seeds are 84011, 84000 and 84021 across two held-out layouts. Each uses its frozen 64-update LiDAR MAPPO checkpoint, the same DDPG actor, reference coverage mask and spawn configuration as the [region comparison](region-followup-study.md). The controller uses the baseline arm of that comparison with the [blocked-map recorder](opening-block-snapshots.md).

The [frozen plan](../ros_gazebo/experiments/2026-12-07-coverage-horizon/experiment_manifest.json) gives every run a 300-second simulation budget. The analysis takes the last sample at or before 120, 180, 240 and 300 seconds. It records the first samples at 90% and 97%, the first confirmed divider crossing and coverage gained after it. Runs below a threshold at the deadline are right-censored. For a descriptive diagnosis, coverage gained below one percentage point between 240 and 300 seconds counts as a late plateau. This screen uses one run per seed. The measurements can justify a larger, matched comparison of the existing algorithms under two time budgets.

## Reproduce

Prepare through patch 42. Set `ALIGNED_RUNS` to the audited 64-update training root.

```sh
python3 scripts/run_wait_aligned_training.py opening_coverage_horizon "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_coverage_horizon "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/report_coverage_horizon.py "$RUNS" "$ANALYSIS"
```
