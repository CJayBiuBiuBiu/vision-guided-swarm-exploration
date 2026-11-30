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
