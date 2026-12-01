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
