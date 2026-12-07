# Retest of unreachable frontiers on the 300-second plateau

The [coverage horizon study](coverage-horizon-study.md) found that seed 84021 stayed near 51.65% and attempted 74 pathless targets in the final minute. This diagnostic selects that seed and enables the existing eight-second, robot-local cooldown for unreachable frontier cells. The runner reuses the same scene, reference mask, spawn settings, MAPPO policy and DDPG controller. The cooldown allows a different robot to pursue the goal if it remains eligible.

| Measure | Archived control | Cooldown pilot |
| --- | ---: | ---: |
| Coverage at 120 s | 46.70% | 58.15% |
| Coverage at 300 s | 51.65% | 96.81% |
| First confirmed crossing | None | 107.25 s |
| Time to 90% | Censored at 300 s | 242.25 s |
| Pathless waypoint checks | 161 | 0 |
| Stuck reports | 9 | 19 |
| LiDAR near-collision threshold entries | 1 | 2 |

The pilot recorded 11 route replanning rejections. Its audit verified cooldown timing, waypoint visibility and the laser speed guard. The end-to-end coverage gap is descriptive because the seed was selected after seeing the plateau, and the two runs occurred separately. The planner result shows that the cooldown suppressed pathless waypoint attempts in this rollout. The higher stuck and near-collision counts warrant checking the trade-off across repeated runs and unseen layouts.

[Experiment manifest](../ros_gazebo/experiments/2026-12-07-pathless-retry-pilot/experiment_manifest.json) and [paired diagnostics](../ros_gazebo/experiments/2026-12-07-pathless-retry-pilot/analysis/pilot_diagnostics.csv).

## Reproduce

Prepare through patch 42. Supply the audited 64-update training root as `ALIGNED_RUNS` and the archived three-run 300-second study as `CONTROL`.

```sh
python3 scripts/run_wait_aligned_training.py opening_pathless_retry_pilot "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_pathless_retry_pilot "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/report_pathless_retry_pilot.py "$CONTROL" "$RUNS" "$ANALYSIS"
```
