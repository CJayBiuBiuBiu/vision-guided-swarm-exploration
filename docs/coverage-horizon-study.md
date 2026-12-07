# Coverage efficiency and time to the 90% target

A fixed 120-second observation measures how quickly the team explores. The time to 90% addresses whether and when it reaches a map coverage target. This diagnostic uses a 300-second hard limit and reports both quantities from the same trajectory. The three evaluation seeds are 84011, 84000 and 84021 across two held-out layouts. Each uses its frozen 64-update LiDAR MAPPO checkpoint, the same DDPG actor, reference coverage mask and spawn configuration as the [region comparison](region-followup-study.md). The controller uses the baseline arm of that comparison with the [blocked-map recorder](opening-block-snapshots.md).

The [frozen plan](../ros_gazebo/experiments/2026-12-07-coverage-horizon/experiment_manifest.json) gives every run a 300-second simulation budget. The analysis takes the last sample at or before 120, 180, 240 and 300 seconds. It records the first samples at 90% and 97%, the first confirmed divider crossing and coverage gained after it. Runs below a threshold at the deadline are right-censored. For a descriptive diagnosis, coverage gained below one percentage point between 240 and 300 seconds counts as a late plateau. This screen uses one run per seed. The measurements can justify a larger, matched comparison of the existing algorithms under two time budgets.

## Results

Three audited trajectories covered the full 300-second budget. Coverage at 120 and 300 seconds is measured from the same trajectory for each seed.

| Environment seed | Coverage at 120 s | Coverage at 240 s | Coverage at 300 s | First confirmed crossing | First reaches 90% |
| --- | ---: | ---: | ---: | ---: | ---: |
| 84000 | 51.44% | 97.33% | 100.00% | 132.50 s | 220.25 s |
| 84011 | 40.86% | 82.93% | 84.69% | 167.00 s | Censored at 300 s |
| 84021 | 46.70% | 51.65% | 51.65% | No crossing | Censored at 300 s |
| Mean | 46.33% | 77.30% | 78.78% | | |

Two robots first crossed their layout's divider after the shorter deadline, in separate runs. Their teams continued to collect substantial coverage during the longer evaluation. Seed 84000 reached 97% at 227.51 s and finished with all reference free cells observed. Extending the observation increased the observed 90% success count from zero to one. It did not resolve the flat trajectory on seed 84021.

Seed 84011 selected WAIT on all 221 recorded decisions with an active goal and both WAIT and CONTINUE available. Every score difference exceeded the earlier weak-WAIT threshold of 0.10. During the final minute the trace recorded 34 WAIT cancellations, 8.78 m of team travel and a 1.76-point coverage gain. Seed 84021 showed a different failure. The final 60 seconds contained 74 assigned goals with 74 blocked outcomes and no valid issued navigation waypoint. The team travelled less than 1 cm and made no additional coverage. These cases motivate testing calibrated goal retention and avoiding repeated assignments without A* routes as separate interventions.

A 120-second score remains a measure of initial exploration efficiency. Report it alongside the fraction reaching 90% within the common 300-second cap, the observed time to 90%, and final coverage. This three-trajectory screen supports studying the longer budget. A larger matched comparison is needed for a reliable completion rate.

[Coverage curves](../ros_gazebo/experiments/2026-12-07-coverage-horizon/analysis/coverage.pdf) and [phase diagnostics](../ros_gazebo/experiments/2026-12-07-coverage-horizon/analysis/phase_diagnostics.csv).

## Reproduce

Prepare through patch 42 and use launch runner revision `27eb626` to revalidate the original manifest. Set `ALIGNED_RUNS` to the audited 64-update training root.

```sh
python3 scripts/run_wait_aligned_training.py opening_coverage_horizon "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_coverage_horizon "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/report_coverage_horizon.py "$RUNS" "$ANALYSIS"
```
