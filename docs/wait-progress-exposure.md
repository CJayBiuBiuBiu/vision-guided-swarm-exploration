# Route progress evidence before WAIT cancellation

The [300-second screen](coverage-horizon-study.md) found a lineage that repeatedly preferred WAIT. This replay asks whether the controller had accumulated a motion history when it consumed the cancellation. It uses unchanged decision and waypoint logs. A fresh visible route means the latest issued waypoint had a recorded path at most 0.35 s earlier and the cancellation reported clearance above 0.25 m. The existing progress check uses at least two seconds of history and measures physical movement and remaining route length. A sensitivity check uses 0.65 to 1.25 s of history, 0.08 m of movement and 0.10 m of route reduction.

| Seed | Active WAIT cancellations | Before 2 s | Fresh waypoint and clearance | Existing progress evidence | Short-window candidate |
| --- | ---: | ---: | ---: | ---: | ---: |
| 84000 | 27 | 13 | 27 | 10 | 10 |
| 84011 | 189 | 189 | 189 | 0 | 0 |
| 84021 | 0 | 0 | 0 | 0 | 0 |

These counts describe coordinator events. Actor decisions form a separate stream and can include actions that the coordinator did not consume for an active target. On seed 84011, shortening the progress window alone would still fail to identify a qualifying target. The observations motivate testing a short initial action commitment with fresh clearance, valid waypointing and a safety override. A learning comparison should apply the same rule during training and evaluation and use a matched training budget on layouts distinct from the held-out set. The replay cannot determine the trajectory a robot would take under that rule.

[Per-cancellation data](../ros_gazebo/experiments/2026-12-08-wait-progress-replay/wait_progress_events.csv).

```sh
python3 scripts/report_wait_progress_exposure.py "$ROS_PROJECT" "$RUNS_300" "$WAIT_ANALYSIS"
```
