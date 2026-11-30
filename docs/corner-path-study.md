# Occupied-corner checks in frontier navigation

The [120-second validation](frontier-coverage-target.md)
ended at 40.95% on seed 72101. All robots stayed on
the spawn side of the divider. The archived planner
issued 162 path snapshots toward three goals in and
beyond the left opening. Each path had a diagonal
step with an occupied cell on one of its orthogonal
sides. The scan-map check sampled the grid ray through
the diagonal cells and missed the adjacent occupancy.

The corner-aware setting applies the same occupied
corner rule to A* and waypoint visibility. A diagonal
step requires both orthogonal side cells to be free
of observed obstacles. The waypoint ray uses this
criterion at each rasterised step. If the requested
waypoint crosses a corner, the coordinator looks for a
visible predecessor on the current path. The system
still checks LiDAR clearance during motion.

We compare this setting with the standard shortening
rule at the same 120 s horizon. The runs cover three
seeds on the staggered-pocket layout, 72101, 72102 and
72103. The last seed is new to this layout's tests.
The arms alternate launch order. Both arms use the same
policy, local tracker, recovery parameters and adaptive
frontier radius.

The audit reconstructs each waypoint using the scan map
recorded at publication. It counts commands whose
rasterised ray follows a diagonal beside an occupied
cell. Path snapshots can contain a newly observed
obstacle because the map can update after a route
is calculated. The issued waypoint uses the latest
snapshot recorded in the trace.

Build the ROS workspace through patch 29 and source its
environment.

```sh
python3 scripts/run_corner_path_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT"
python3 scripts/run_corner_path_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT" --audit-only
python3 scripts/report_corner_path_study.py "$FORMAL_OUT" "$ANALYSIS_OUT"
```

## Audited results

| Seed | Standard coverage | Corner-aware coverage | Difference |
| --- | ---: | ---: | ---: |
| 72101 | 64.81% | 75.21% | +10.39 pp |
| 72102 | 66.36% | 65.12% | −1.23 pp |
| 72103 | 71.40% | 86.01% | +14.61 pp |
| Mean | 67.52% | 75.45% | +7.92 pp |

All six runs passed the replay audit. The standard
arm issued 391 commands whose rays crossed a diagonal
beside an occupied cell. The corner-aware arm issued
zero. Stuck reports fell from 21 to 16 and LiDAR
near-collision threshold events fell from four to two.
At least one robot crossed the divider in every run.
Each run finished below the 90% coverage target.

On seed 72102 the first crossing moved from 88.252 s
to 37.002 s. In the remaining second half of the
corner-aware run, the coordinator stopped 38 newly
assigned goals after failing to produce a waypoint.
The associated waypoint records contained no A* path.
Twenty-six of those assignments targeted the same
frontier near the divider. The other twelve targeted
a frontier in the far room. This repeated assignment
pattern explains how the planner could reject corner
cuts while exploration still stalled.

The corner-aware setting remains opt-in. This
comparison uses three seeds on one simulated layout.
[Experiment records](../ros_gazebo/experiments/2026-11-30-corner-path/)
contain the paired data, coverage plot and audit logs.
