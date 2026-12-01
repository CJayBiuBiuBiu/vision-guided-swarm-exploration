# Repeatability of the frozen 64-update MAPPO policy

The [mixed-start continuation study](wait-curriculum-training.md)
found large coverage differences when it repeated the same
checkpoint, map and environment seed. This experiment holds the
three 64-update checkpoints fixed and repeats each of the six
seed and layout combinations twice. Each simulation lasts 120 s.
The second pass reverses block order. The runner checks the ROS
source, model weights, map files and seed against the audited
aligned study. It uses the same navigation settings and serializes
all launches on the shared Gazebo lock. The report verifies the
coverage mask across all runs in each block.

The two new runs per block estimate repeatability without mixing
training versions. The original evaluation and earlier retest
give two additional observations per block. The report labels
these historical runs separately. Neither evaluation layout is
used for training.

The analysis records the first observed opening approach, first
confirmed crossing, final coverage, and the coverage added after
crossing. An approach is a recorded pose on the starting side
within 0.8 m of the divider and within 0.15 m of an opening's
horizontal span. The previous crossing rule confirms departure
through the opening and penetration at least 0.55 m into the far
side. The 60 s split is the midpoint of the evaluation budget.
A missing approach means that the telemetry contains no pose
meeting this criterion. The report also counts assigned far-side
targets, their cancellations and early WAITs above the 0.25 m
clearance threshold. These events locate where runs diverge.
They do not establish the counterfactual path after a cancellation.

## Reproduce

Use the audited workspace through patch 32 and the original
aligned study directory as `ALIGNED_RUNS`.

```sh
python3 scripts/run_wait_aligned_training.py repeat64 "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py repeat64 "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_repeat64.py "$RUNS" "$ALIGNED_RUNS" "$CURRICULUM_RUNS" "$ANALYSIS"
```

The [frozen manifest](../ros_gazebo/experiments/2026-12-01-repeat64/experiment_manifest.json)
records each launch and input fingerprint.

## Results

All 12 new simulations passed the second audit. Mean final coverage
was 57.97%. The two new runs per block differed by 9.59 percentage
points on average. The largest difference was 22.25 points. Across
all four launches per block, including the earlier data, the mean
within-block range was 26.33 points. Five of the six new pairs
also differed in at least one robot's first assigned frontier
position. The records do not isolate which input or scheduling
difference produced this change.

| Furthest recorded stage | New runs | Mean final coverage |
| --- | ---: | ---: |
| No recorded approach | 4 | 50.02% |
| Approach without crossing | 1 | 51.44% |
| Crossing after 60 s | 4 | 54.86% |
| Crossing by 60 s | 3 | 74.90% |

All four runs without a recorded approach also lacked an assigned
far-side goal. The two new seed-62602 blocks each had one late
crossing and one run without an approach. Neither block recorded a
WAIT goal cancellation in either repeat. These cases support
checking target selection and travel to the opening separately
from the WAIT policy.

On Offset switchback, environment seed 84001 crossed at 37.259
and 34.002 s in its new repeats. The runs added 24.23 and 35.46
coverage points after crossing. Final coverage was 67.84% and
90.09%, respectively. This pair shows divergence after comparable
crossing times as well as before them. Coverage also differed
at the crossing.

The first 90% sample in the 90.09% run was the terminal measurement
at 120.002 s. Its last sample before 120 s was 88.33% at 119.001 s.
Thus one new run recorded 90% at the horizon sample, and none
confirmed 90% in a sample at or before 120.000 s. Across all 24
historical and new runs, the earlier 91.77% retest is the sole
confirmed within-budget attainment. No run reached 97%.

[Coverage trajectories and per-run diagnostics](../ros_gazebo/experiments/2026-12-01-repeat64/analysis/).
