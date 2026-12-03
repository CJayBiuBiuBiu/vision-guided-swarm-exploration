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

## Paired results

All four simulations passed the second audit. No run reached 90%.

| Seed | Hard-stop coverage | Applied-speed coverage | Added recovery triggers | Added recoveries clearing the region |
| --- | ---: | ---: | ---: | ---: |
| 84011 | 59.14% | 62.44% | 1 | 0 |
| 84000 | 80.45% | 86.11% | 0 | 0 |

On seed 84011 the new detector triggered at ROS simulation
time 76.471 s. The existing recovery turned towards a side
with available clearance. It switched to forward motion
as soon as the front sector was just above the 0.20 m stop
threshold. The shield permitted little forward motion.
The recovery stopped after 2.50 s and 0.014 m displacement.
On seed 84000 the detector never triggered. Both pairs
therefore give limited evidence on coverage. The applied-speed
arm logged three LiDAR near-collision threshold events across
the two runs, compared with one in the hard-stop arm.

In the four fixed-pose checks from the earlier robot 2
stall, immediate use of the same guarded recovery moved
the robot 1.5 mm and 3.5 mm. Neither approach cleared the
0.65 m failure region. These checks support examining the
recovery motion separately from the trigger.

[Coverage curves and fixed-pose evidence](../ros_gazebo/experiments/2026-12-03-attenuated-stall/).

## Turn before advancing

Patch 38 adds an optional recovery entry condition. It
continues the scan-guarded turn until the front sector
reaches the existing full-speed clearance threshold of
0.35 m. At the recorded robot 1 stall, the original recovery
moved 0.008 m in the fixed-pose fixture. Waiting for the
clear front sector moved 0.142 m, but the old progress timer
ended recovery at 2.50 s. The position at that check showed
only 0.118 m of displacement because the turn had taken
part of the window.

Patch 39 starts the early progress check after the first
forward recovery command in clear-entry mode. It keeps the
6.25 s limit measured from the start of recovery. At the
same recorded pose, the refined arm crossed the 0.65 m
recovery radius at 6.10 s and stopped with 0.691 m final
displacement. Its paired original recovery moved 0.036 m.
Each arm recorded one LiDAR near-collision threshold entry.
The 0.65 m result is one fixed-pose case. The earlier team
comparison used the original recovery, so the effect of
the refined recovery on coverage has yet to be measured.

For an experimental launch, use `recovery_entry_mode:=clear`
with `route_recovery_mode:=guarded`,
`recovery_motion_mode:=displacement` and
`safety_shield_enabled:=true`. Use
`stuck_continuity_mode:=attenuated` to enable the new detector.

[Turn-entry fixture](../ros_gazebo/experiments/2026-12-03-attenuated-stall/turn_fixture/)
· [Translation-window fixture](../ros_gazebo/experiments/2026-12-03-attenuated-stall/translation_window_fixture/).

## Reproduce

For the archived comparison and original fixture, use
experiment runner revision `0a195ce`. Prepare through patch 37
and source the built workspace.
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

Use the current runner for the turn-entry fixtures. They use
the enabled 84011 run from the paired comparison. To test the clear-entry condition
alone, prepare through patch 38 and pass `--turn-entry 76.471`.
For the refined progress window, prepare through patch 39.

```sh
python3 scripts/run_attenuated_escape_fixture.py "$ROS_PROJECT" "$ENABLED_84011_RUN" "$FIXTURE" --turn-entry 76.471 --translation-window
python3 scripts/run_attenuated_escape_fixture.py "$ROS_PROJECT" "$ENABLED_84011_RUN" "$FIXTURE" --turn-entry 76.471 --translation-window --audit-only
```
