# Progress-based extension of weak WAIT rechecks

The [frontier retry study](unreachable-frontier-study.md) identified
far-side goals that the actor cancelled after the fixed recheck window
expired. The waypoints still showed motion and decreasing path length.
The coordinator now has an optional extension for weak WAIT actions
that already qualify for a route recheck.

The existing 12 s window remains the first check. The extension can
continue for at most another 6 s. It requires fresh position and path
samples from the same assignment, at least 0.20 m of physical movement
and at least 0.25 m of reduction in remaining route length over 2.0 to
3.5 s. The coordinator also requires fresh LiDAR clearance above the
existing threshold and a successful A* replan. Strong WAIT decisions,
the occupied-corner checks and the speed shield follow their existing
rules.

Each arm runs three matched seeds on the staggered-pocket layout for
120 simulation seconds. Both arms use the same map, checkpoints,
controller, camera settings and safety checks. The separate
unreachable-frontier retry delay is disabled in both arms. Run order
alternates. Build and source the ROS workspace through patch 31.

```sh
python3 scripts/run_recheck_progress_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$RUNS"
python3 scripts/run_recheck_progress_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$RUNS" --audit-only
python3 scripts/report_unreachable_frontier_study.py "$RUNS" "$ANALYSIS" --study progress
```

## Results

| Seed | Fixed window | Progress extension | Difference |
| --- | ---: | ---: | ---: |
| 72101 | 41.67% | 51.65% | +9.98 pp |
| 72102 | 58.23% | 88.17% | +29.94 pp |
| 72103 | 65.95% | 41.67% | −24.28 pp |
| Mean | 55.28% | 60.49% | +5.21 pp |

All six runs reached the horizon and passed both audits. The
coordinator extended 10 distinct assignments across 18 weak WAIT
decisions. Six of these assignments ended at the goal. Each arm
recorded 11 stuck reports. Laser threshold events totalled one with
the fixed window and two with the extension. Both arms ended below
90% in every trial. The extension remains opt-in.

The earlier retry-delay study and this study used the same world,
reference-mask input, MAPPO, RGB and DDPG fingerprints. With both
new mechanisms disabled, the 72101 control reached 86.42% in the
earlier study and 41.67% here. This spread limits interpretation of
three pairs. The fixed-budget evaluation therefore needs repeated
launches per seed and additional layouts before estimating a
general coverage benefit. The two ablations changed one mechanism
at a time, so their mean differences do not estimate the effect of
combining the two features.

The [experiment records](../ros_gazebo/experiments/2026-11-30-recheck-progress/)
contain the frozen input manifest, paired results and coverage curves.
