# Unseen-layout evaluation of unreachable-frontier cooldown

The [single-seed pilot](pathless-retry-pilot.md) improved 300-second coverage after enabling the existing robot-local cooldown. It also reported more stuck events and LiDAR near-collision threshold entries. This evaluation tests how the coverage and safety trade-off changes across new topologies.

The four new scan-map layouts have a long corridor, linked rooms, a narrow offset turn and a loop with a dead end. All three robot spawns and both sides of the main divider belong to a connected free component in a 0.05 m reference-grid check with 0.17 m obstacle inflation. The world geometry supplies the coverage scoring mask and the offline crossing audit. Online control uses the scan map. Pose input comes from Gazebo.

| Study | Matched environment seeds | Layouts | Frozen MAPPO training lineages | Gazebo runs |
| --- | ---: | ---: | ---: | ---: |
| Fixed 300 s budget | 12 | 4 | 3 | 24 |
| Extended 900 s budget | 5 | 4 | 3 | 10 |

Within each pair, both runs use the same model checkpoint, DDPG actor, spawn poses, map and seed. The single new factor is the eight-second cooldown after an unreachable-frontier event. Run order alternates by seed. The 300-second schedule crosses each layout with all three independent training lineages. The separate 900-second exploratory schedule uses new environment seeds, with one pair on every layout and a second pair on the loop and dead-end map. The shared Gazebo lock serializes all runs. The manifest hashes the world, scoring mask input, checkpoints and relevant launch and audit scripts.

The primary endpoint is coverage at the specified terminal budget. The fixed 120-second checkpoint describes early efficiency. The report includes the proportions reaching 90% and 97%, first observed attainment times, elapsed time capped at the budget, first confirmed crossing, path length, stuck reports, and LiDAR threshold entries and duration. A run that fails to reach a threshold retains its final coverage and has a censored attainment time. Conditions are summarized across matched pairs and each layout. Raw and path-normalized near-collision counts describe the safety exposure. These events use LiDAR clearance thresholds.

The paired report gives mean differences, 95% Student-t intervals and Cohen's paired effect size. Exact sign-flip p-values receive Holm adjustment across the four coverage and attainment outcomes within each budget. The intervals and tests describe differences for these tested layouts and fixed training lineages. The five-pair extension is exploratory. Testing five independent training lineages, communication and wheel-odometry robustness, recent external baselines, and physical robots requires separate experiments. This study isolates the navigation mechanism that produced the recent coverage plateau.

[Unseen layout diagram](../ros_gazebo/experiments/2026-12-07-cooldown-holdout/unseen_layouts.pdf) · [300-second protocol](../ros_gazebo/experiments/2026-12-07-cooldown-holdout/300s/experiment_manifest.json) · [900-second protocol](../ros_gazebo/experiments/2026-12-07-cooldown-holdout/900s/experiment_manifest.json)

## Results

All 34 planned runs passed the replay audit. The table reports off → cooldown
for each budget. Near-collision events count entries below the LiDAR
clearance threshold. Duration records exposure below that threshold.

| Budget | Mean terminal coverage | Reached 90% | Reached 97% | Near-collision events | Mean near-collision exposure |
| --- | ---: | ---: | ---: | ---: | ---: |
| 300 s | 92.21% → 94.18% | 9/12 → 9/12 | 7/12 → 7/12 | 32 → 21 | 15.19 s → 8.52 s |
| 900 s | 89.04% → 95.54% | 4/5 → 4/5 | 4/5 → 4/5 | 13 → 19 | 11.86 s → 79.39 s |

The paired terminal coverage differences were +1.97 percentage points at
300 s (95% CI −6.86 to +10.80) and +6.51 at 900 s (95% CI −29.10 to +42.11).
At 300 s, the difference averaged +16.39 points in the long corridor and
−9.30 in the loop with a dead end. The five-pair extension contained a
54.81-point improvement on the narrow turn and a 22.28-point drop in linked
rooms. A few layouts therefore account for much of the aggregate change.
The cooldown reduced pathless waypoint issuance in both batches. Its effect
on clearance exposure varied by budget. The results leave the coverage gain
uncertain and show no increase in the number of runs reaching 90%.

[300-second full summary](../ros_gazebo/experiments/2026-12-07-cooldown-holdout/300s/summary.json) · [900-second full summary](../ros_gazebo/experiments/2026-12-07-cooldown-holdout/900s/summary.json)

## Reproduce

Build and source the ROS workspace through patch 42. Supply the completed 64-update training root as `ALIGNED_RUNS`. Use separate output directories for the 300- and 900-second studies. The runner revalidates completed attempts and resumes at the next missing run.

```sh
python3 scripts/run_wait_aligned_training.py opening_cooldown_holdout_300s "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS_300"
python3 scripts/run_wait_aligned_training.py opening_cooldown_holdout_300s "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS_300" --audit-only
python3 scripts/report_cooldown_holdout.py "$RUNS_300" "$ANALYSIS_300"
python3 scripts/run_wait_aligned_training.py opening_cooldown_holdout_900s "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS_900"
python3 scripts/run_wait_aligned_training.py opening_cooldown_holdout_900s "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS_900" --audit-only
python3 scripts/report_cooldown_holdout.py "$RUNS_900" "$ANALYSIS_900"
```
