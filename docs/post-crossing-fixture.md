# Coverage after a matched post-crossing start

The previous [team comparison](region-followup-study.md) exercised regional guidance after recovery. Its opening probes did not finish. This fixture isolates the exploration task beyond a partition. Robot 1 starts 0.90 m beyond one selected gap while the two teammates start on the near side. Both conditions start assigning targets after all three observed maps become available. The enabled condition arms one region window at this point. It uses the fixture partition plane to restrict the region to the far side. Autonomous opening probes are disabled during these trials. This stage evaluates the original region rule in a deliberately controlled configuration. Its results describe continuation once a robot is beyond the divider.

The [frozen plan](../ros_gazebo/experiments/2026-12-03-post-crossing-fixture/experiment_manifest.json) compares three 45-second pairs across two layouts. It holds the LiDAR MAPPO and DDPG checkpoints, world files and spawn poses fixed within each pair. The primary outcome is team coverage added in the first 30 simulation seconds after the initial scan gate. Final coverage, path length, reached targets and LiDAR near-collision threshold events provide secondary outcomes.

## Archived approach replay

The previous six-run comparison recorded three blocked opening probes, all on seed 84011. Replanning from the recorded exit pose using the last archived map found a route in all three cases. The archived snapshots preceded the probe termination by approximately a quarter second. Two inferred openings aligned with the designated divider. The third opened along an interior corridor. The trace establishes that the last captured map still supported the approach. An exact failure classification requires the map passed to the planner on the terminating tick.

[Replayed routes and map timestamps](../ros_gazebo/experiments/2026-12-03-post-crossing-fixture/blocked_probe_replay.csv).

## Results

All six runs passed the paired input, initial-pose, waypoint and speed-guard audits. Initial coverage matched within each pair. The enabled condition activated the initial region in all three runs. Six of seven region goals were reached.

| Environment seed | Additional 30 s coverage, enabled minus control | Control at 45 s | Enabled at 45 s |
| --- | ---: | ---: | ---: |
| 84000 | +7.72 pp | 63.27% | 65.23% |
| 84011 | +2.31 pp | 54.30% | 53.30% |
| 84021 | +1.65 pp | 59.80% | 60.57% |
| Mean | +3.89 pp | 59.12% | 59.70% |

Mean team coverage added in the first 30 seconds was 37.53 percentage points with MAPPO and 41.42 with region follow-up. The mean advantage was 0.58 points at the 45-second horizon. The experiment recorded one LiDAR near-collision entry in the control arm and none in the enabled arm. The sample size supports a diagnostic comparison. The launch starts from beyond the gate and gives both arms its approximate plane. Autonomous gate finding and long-horizon coverage remain separate questions.

[Coverage curves](../ros_gazebo/experiments/2026-12-03-post-crossing-fixture/analysis/coverage.pdf) and [paired differences](../ros_gazebo/experiments/2026-12-03-post-crossing-fixture/analysis/paired_differences.csv).

## Reproduce

Prepare through patch 41 and use the frozen 64-update training root as `ALIGNED_RUNS`. Set `REGION_RUNS` to the archived six-run region follow-up directory.

```sh
python3 scripts/replay_blocked_opening_probes.py "$ROS_PROJECT" "$REGION_RUNS" "$REPLAY_CSV"
python3 scripts/run_wait_aligned_training.py opening_post_crossing_fixture "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_post_crossing_fixture "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
```
