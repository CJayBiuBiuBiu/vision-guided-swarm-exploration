# Opening probes after repeated goal cancellation

The [initial opening probe](opening-probe-study.md) never started
in four enabled evaluations. Replaying the recorded maps with
a 6 m instead of 4 m route limit recovered additional known-free
approaches for seeds 84000 and 84011. The replay still found
no eligible routes for the other two enabled runs. This
follow-up focuses on the two cases where that change can affect
route availability.

The `wait_retry` mode preserves the team stall trigger and adds
a robot-specific trigger. It can start a probe after the same
robot has cancelled an active goal on WAIT three times in 8 s.
Other robots may still make progress. The limit rises to 6 m for
the complete route, and the timeout rises to 26 s. The map must
still contain a known-free approach and a clear axial extension.
The distance cut-off for lack of motion and the clearance,
waypoint and local safety checks still apply. A separate trace
records probe checks that fail on clearance, opening detection
or route availability.

The control and follow-up each run once on each selected seed,
with the order reversed between the two pairs. They share the
frozen 64-update LiDAR MAPPO weights within each pair. Maps,
DDPG, robot starts and the 120 s simulation budget match the
first study. The follow-up combines a change to the trigger and
the route budget, so the comparison cannot isolate either
change. The cases were chosen from the previous replay and
support a diagnostic comparison. The launch default is off.

## Reproduce

Prepare through patch 34. Build and source the resulting ROS
workspace. Use the audited 64-update parent for
`ALIGNED_RUNS`.

```sh
python3 scripts/run_wait_aligned_training.py opening_probe_followup "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_probe_followup "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_opening_probe.py "$RUNS" "$ANALYSIS"
python3 scripts/plot_opening_probe.py "$RUNS" "$ANALYSIS/coverage.pdf"
```

[Frozen follow-up manifest](../ros_gazebo/experiments/2026-12-01-opening-probe-retry/experiment_manifest.json).
