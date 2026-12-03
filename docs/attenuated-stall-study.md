# Recovery when the speed shield leaves almost no forward motion

In the [post-probe retry study](post-probe-retry-study.md),
the robot received different exploration targets and stayed
near the same position. The hard-stop detector requires
front clearance at or below 0.20 m. Samples just above that
boundary can still carry very small forward speeds.

The new `attenuated` mode qualifies a sample when a fresh
laser scan reports an obstacle in the lower third of the
shield's slowdown range or closer, the controller requests at
least 0.05 m/s, and the published forward speed is at most 10%
of that request. It preserves the existing displacement and
active-time checks across short WAIT gaps. Idle time contributes
no blocked navigation time. The existing forward speed shield,
side-scan turn check and scan freshness limits remain in place.

The original 84011 trace reached 1.700 s of blocked active
navigation across WAIT under the hard-stop condition.
The applied-speed condition reached 4.699 s and first crossed
the detection threshold at 105.980 s on that trace.
Replay does not predict the subsequent trajectory.

## Paired protocol

The two arms use `shielded` or `attenuated` stall detection.
They share the 64-update LiDAR MAPPO checkpoints, DDPG, the
0.85 m probe, post-probe cooldown and motion-measured guarded
recovery. Seeds 84011 and 84000 each run both arms for 120 s.
The order alternates. The audit links tagged detections to
the coordinator's recovery reports and logged displacement.

The separate fixed-pose fixture uses two positions from the
original 84011 failure. Starting headings are reconstructed
from the recorded goal bearings and matching issued waypoints.
The fixture compares continuing the assigned target with
starting the existing guarded recovery immediately. It uses
the production local command functions and live scans. This
isolates movement away from the blocked pose from the
detector and team assignment logic.

[Replay and paired manifest](../ros_gazebo/experiments/2026-12-03-attenuated-stall/).

## Reproduce

Prepare through patch 37 and source the built workspace.
`ARCHIVED_RUN` is the enabled seed 84011 run from the post-probe
cooldown study.

```sh
python3 scripts/replay_attenuated_stall.py "$ROS_PROJECT" "$ARCHIVED_RUN" "$REPLAY_JSON"
python3 scripts/run_attenuated_escape_fixture.py "$ROS_PROJECT" "$ARCHIVED_RUN" "$FIXTURE"
python3 scripts/run_attenuated_escape_fixture.py "$ROS_PROJECT" "$ARCHIVED_RUN" "$FIXTURE" --audit-only
python3 scripts/run_wait_aligned_training.py opening_escape "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_escape "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_opening_probe.py "$RUNS" "$ANALYSIS"
python3 scripts/plot_opening_probe.py "$RUNS" "$ANALYSIS/coverage.pdf"
```
