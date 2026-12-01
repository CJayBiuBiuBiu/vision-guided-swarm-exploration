# Scan-map opening probe

The [frozen-policy repeatability study](repeat64-study.md) recorded
four runs in which no robot approached a divider opening. The
live scan maps for all four contained candidate openings during
the run. Two had both a known-free approach and a short clear
extension towards unseen cells at a divider opening. An
evaluation-only probe lets the coordinator act on this evidence
when the team's observed free area stalls and a robot has no goal.
It uses the live scan map. The scoring geometry enters the offline
analysis only.

The probe looks for a known-free gap between occupied wall cells.
A corner-aware path must connect the robot to the gap through
known free space. The route may then extend up to 1.4 m through the
gap towards unseen cells. Current scan clearance gates the start
and continuation of the probe. The coordinator also ends a probe
when progress stops or the attempt reaches 18 s. The existing
waypoint visibility check and DDPG safety shield still run. Only
one robot probes at a time. The default launch mode is
`opening_probe_mode:=off`.

## Protocol

The rollout compares `off` and `stalled` for four previously
observed difficulty cases, using the same two evaluation layouts
and four environment seeds. Each run uses its existing 64-update
LiDAR MAPPO checkpoint, the same low-level DDPG policy and the same
120 s simulation horizon. The order reverses between successive
pairs. The common Gazebo lock keeps the trials serial. The prior
failure cases guided this intervention, so the comparison
estimates its behaviour on those cases. A further test on
independent maps and seeds would be needed to assess
generalisation.

The [frozen manifest](../ros_gazebo/experiments/2026-12-01-opening-probe/experiment_manifest.json)
records the execution order and the model, source and map fingerprints.

The audit replays the scan map and route at every probe start.
It verifies that probes never overlap and replays the issued
waypoints against their recorded scan maps. The summary uses the
[repeatability study's definitions](repeat64-study.md) for approach
and crossing. Post-crossing growth is reported at 30 s when the
simulation contains the full window. A pairwise time difference
requires the event in both arms.

## Reproduce

Use the experiment runner from commit `3965ae2`. Prepare the
workspace through patch 33. Build and source that ROS workspace
and set `ALIGNED_RUNS` to the audited 64-update parent directory.

```sh
python3 scripts/run_wait_aligned_training.py opening_probe "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_probe "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_opening_probe.py "$RUNS" "$ANALYSIS"
```

For earlier studies, prepare a new workspace using
`scripts/prepare_ros_gazebo.py DESTINATION --through-patch 32`
or the patch number specified by the study.

## Results

All eight runs passed the second audit. The probe started zero
times in four enabled runs. Final coverage averaged 56.85% with
the probe off and 54.55% with it enabled. The corresponding
first-crossing counts were two and one. The enabled runs never
used the probe, so the observed differences give no evidence
about the effect of an executed probe. No run reached 90%.

Replay found that the 4 m total route limit excluded some
known-free approaches. The team stall and route criteria could
also occur at different times. For two enabled runs, the
available replay snapshots had no eligible route even with a
6 m limit. The first study therefore identifies both triggering
and route availability as constraints.

[Paired metrics and coverage trajectories](../ros_gazebo/experiments/2026-12-01-opening-probe/analysis/).
