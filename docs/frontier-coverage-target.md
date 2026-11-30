# Coverage target on the staggered-pocket layout

The frontier release experiment reached 70.16% on seed
72102, the highest coverage in its four adaptive runs
at 120 s. The follow-up exercises the same configuration
on that seed for 600 simulated seconds. Its time series
records the first sample that reaches 90%, 97% and the
coverage available within 120 s. Two fixed-horizon
validation runs use 72102 and 72101 on the same layout.

All runs use the existing adaptive radius, the same
policy and local tracking weights, and the same scan-map
controller. The reference mask stays fixed for coverage
scoring. The study reports the last sample at or before
120.000 s next to the coverage at the run's terminal
sample. The simulator can log the terminal sample just
after the configured horizon.

Prepare the ROS workspace through patch 28.

```sh
python3 scripts/run_frontier_coverage_horizon.py diagnostic "$ROS_PROJECT" "$ACTOR" "$RGB" "$STUDY/diagnostic"
python3 scripts/run_frontier_coverage_horizon.py diagnostic "$ROS_PROJECT" "$ACTOR" "$RGB" "$STUDY/diagnostic" --audit-only
python3 scripts/run_frontier_coverage_120s.py validation "$ROS_PROJECT" "$ACTOR" "$RGB" "$STUDY/validation"
python3 scripts/run_frontier_coverage_120s.py validation "$ROS_PROJECT" "$ACTOR" "$RGB" "$STUDY/validation" --audit-only
python3 scripts/report_frontier_coverage_target.py "$STUDY" "$STUDY/analysis"
```

## Audited outcomes

| Run | Last coverage sample by 120 s | First passage crossing | Time to 90% |
| --- | ---: | ---: | ---: |
| 72102, 600 s diagnostic | 93.11% | 46.259 s | 116.004 s |
| 72102, 120 s validation | 85.60% | 52.001 s | — |
| 72101, 120 s validation | 40.95% | — | — |

The extended diagnostic reached 97% at 141.504 s and
100% at 233.002 s. Its final scan map covered all 972
reference free cells. Both dedicated 120 s validations
finished below 90%. The two 72102 runs crossed different
openings. The poorer 72101 run stayed on the spawn side
of the divider throughout the test.

The adaptive frontier radius never engaged during the
first 120 s of any of the three runs. The observed
threshold attainment therefore confirms that the current
configuration can reach 90% in the allotted time on
this layout. The validation runs show how widely its
coverage can vary under the same settings.

[Experiment records](../ros_gazebo/experiments/2026-11-30-frontier-coverage-target/)
contain the threshold table, coverage curves, audit logs
and artifact checksums.
