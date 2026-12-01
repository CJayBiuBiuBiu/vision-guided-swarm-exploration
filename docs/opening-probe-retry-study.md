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

Use experiment runner revision `bf6d1fd`. Prepare through patch
34. Build and source the resulting ROS
workspace. Use the audited 64-update parent for
`ALIGNED_RUNS`.

```sh
python3 scripts/run_wait_aligned_training.py opening_probe_followup "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_probe_followup "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_opening_probe.py "$RUNS" "$ANALYSIS"
python3 scripts/plot_opening_probe.py "$RUNS" "$ANALYSIS/coverage.pdf"
```

[Frozen follow-up manifest](../ros_gazebo/experiments/2026-12-01-opening-probe-retry/experiment_manifest.json).

For the archived run, append `--recover-probe-audit` to the runner
commands. The first probe start exposed a read-only array in the
offline replay. The [audit revision](../ros_gazebo/experiments/2026-12-01-opening-probe-retry/audit_revision_manifest.json)
records the corrected audit scripts. The runner revalidated the
existing simulation in place and resumed at the next scheduled
case. The original experiment manifest and runtime inputs
retain their fingerprints.

## Results

All four simulations passed the second audit. The audit checked
3,413 issued waypoints. Each passed the recorded scan-map check.

| Environment seed | Coverage off | Coverage with retry | First crossing off | First crossing with retry | Probe starts |
| --- | ---: | ---: | ---: | ---: | ---: |
| 84000 | 77.57% | 74.18% | 42.50 s | 42.00 s | 0 |
| 84011 | 40.86% | 50.22% | No crossing | No crossing | 2 |

For 84000, the control added 11.42 coverage points in the
30 s after crossing. The retry arm added 12.86 points. Neither
run started a probe, so those differences describe rollout
variation. This pair also accounted for the two LiDAR
near-collision events in the retry arm. The metric registers
episodes of low scan clearance.

For 84011, robot 2 reached a local probe target on the starting
side at 37.51 s after starting at 18.76 s. Robot 1 began
the second probe at 109.75 s near the divider opening. Its
forward progress slowed and the existing stuck recovery
retired the goal at 117.75 s. The control also approached a
divider opening late in the run. Neither arm crossed the
divider. The 9.36-point difference in final coverage comes
from one matched pair. It provides no estimate of stability
across layouts or repeated runs. No run reached 90% coverage.

[Paired metrics and coverage trajectories](../ros_gazebo/experiments/2026-12-01-opening-probe-retry/analysis/).
