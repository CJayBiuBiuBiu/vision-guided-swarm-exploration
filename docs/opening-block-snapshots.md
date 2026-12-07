# Why an opening probe lost its route

The [matched post-crossing start](post-crossing-fixture.md) found an early coverage gain once a robot had a position beyond the divider. The earlier end-to-end trials reported three cancellations classified as blocked. Their last recorded navigation maps still contained a route. Patch 42 records the exact scan map and start cell used by the planner when a probe ends as blocked.

The [frozen plan](../ros_gazebo/experiments/2026-12-07-opening-block-snapshot/experiment_manifest.json) repeats the three-robot 120-second Offset switchback diagnostic twice with environment seed 84011. Both runs use the same LiDAR MAPPO and DDPG checkpoints. The region follow-up option uses its default setting. The audit independently replays the blocked decisions. The report checks whether another detectable opening offered a feasible route at that moment and whether the original route reappeared in subsequent maps within four seconds. It fixes the start cell to the robot pose at cancellation in these comparisons.

| Repeat | Final coverage | First confirmed crossing | Probe outcomes |
| --- | ---: | ---: | --- |
| 1 | 64.54% | 53.26 s by robot 2 | Two blocked |
| 2 | 54.85% | None | One timeout and one invalidation |

Both cancelled routes were still feasible on the preceding archived map. The first gained one occupied cell on the straight continuation beyond an inferred opening. The second kept a free gate and a clear continuation, but the robot lost its known-free approach to the gate. The terminating maps offered no alternative detected and feasible probe. Replaying the next 18 and 11 recorded map ticks from the cancellation pose found no restoration within the four-second observation window. Those maps came from the actual team trajectories after cancellation. A stationary rescan would produce its own map sequence.

The two cases came from one trial on one layout. They establish two distinct failure modes. An occupied continuation calls for a different opening candidate. A disconnected approach with a clear continuation calls for estimating a safe alternative approach. Any new navigation rule should quantify these cases separately before evaluating 120-second coverage on unseen layouts.

[Blocked-route evidence](../ros_gazebo/experiments/2026-12-07-opening-block-snapshot/analysis/blocked_routes.csv).

## Reproduce

Prepare through patch 42. Use the audited 64-update training root as `ALIGNED_RUNS`.

```sh
python3 scripts/run_wait_aligned_training.py opening_block_snapshot "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_block_snapshot "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/report_blocked_probe_snapshots.py "$ROS_PROJECT" "$RUNS" "$ANALYSIS"
```
