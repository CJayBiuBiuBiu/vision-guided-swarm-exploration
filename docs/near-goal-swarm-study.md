# Near-goal tracking in three-robot exploration

The [fixed-waypoint benchmark](ddpg-waypoint-benchmark.md)
found that adding geometric tracking helped the local
controller reach nearby targets. This comparison measures
how the same option affects the complete exploration loop.
The two arms share the MAPPO actor, calibrated RGB encoder,
DDPG checkpoint, scan-map waypoint visibility check,
laser speed shield, and fixed-duration guarded recovery
with shared frontier exclusion. The only controller setting
that differs is `local_tracking_mode`, set to `ddpg` or
`near_goal`.

Each navigation step records the target distance and
bearing, filtered scan timestamp and clearance, active
controller, requested speed and published command. The audit
replays eligibility, checks the geometric command and repeats
the shared laser scaling. Both arms emit the same trace
fields. Diagnostic traces cover navigation steps. They
exclude recovery and camera inspection commands.

Each run uses three robots and a 120 s simulation horizon.
The formal schedule pairs the controllers on six seeds
across three previously used layouts. A fourth layout,
offset chicane, uses new seeds 71801 and 71802. The
order alternates within the schedule. The diagnostic pair
uses seed 71322. All interiors are mapped online with
the evaluation mask reserved for measuring coverage.

The summary reports final coverage, crossings, path length,
stuck reports and laser near-collision threshold events.
It also tracks how often the geometric controller takes
over and counts WAIT endings within 3 s of assignment.
Command counts can include repeated updates of one target.
The geometric tracker is eligible only with a short target,
a fresh scan and sufficient filtered laser clearance.

Use repository revision `00ef61d` and prepare the ROS workspace
through patch 25 to match the archived study and script hashes.

```sh
python3 scripts/run_near_goal_swarm_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT" --plan-only
python3 scripts/run_near_goal_swarm_study.py smoke "$ROS_PROJECT" "$ACTOR" "$RGB" "$SMOKE_OUT"
python3 scripts/run_near_goal_swarm_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT"
python3 scripts/run_near_goal_swarm_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT" --audit-only
python3 scripts/report_near_goal_swarm_study.py "$FORMAL_OUT" "$ANALYSIS_OUT"
```

## Diagnostic pair

Both runs on seed 71322 reached the 120 s horizon and
passed the command audit. The near-goal controller was
active in 1,048 of 2,521 navigation steps in its arm.
Final coverage was 65.57% with DDPG and 88.03% with
near-goal tracking. Stuck reports fell from eight to
five. The laser threshold triggered once with DDPG
and zero times in the near-goal arm. The diagnostic
pair checks integration. The formal schedule measures
behavior across layouts and seeds.

## Formal results

All 16 runs reached 120 s and passed a second audit. The
manifest records matching model checkpoints and maps across
each pair. The table pools eight runs per arm.

| Metric | DDPG | DDPG with near-goal tracking |
| --- | ---: | ---: |
| Mean final coverage | 70.14% | 73.93% |
| Mean final coverage on the new layout | 69.40% | 78.30% |
| Runs reaching 90% coverage | 0/8 | 2/8 |
| Runs with at least one passage crossing | 6/8 | 5/8 |
| Robots crossing, summed across runs | 6 | 9 |
| Mean team distance | 41.46 m | 41.04 m |
| Stuck reports | 49 | 32 |
| Stuck reports per 10 m | 1.48 | 0.97 |
| Laser near-collision threshold events | 14 | 3 |
| Goals ending with WAIT within 3 s | 78 | 48 |

Coverage improved in six of eight pairs. It rose by 3.79
percentage points overall. Both seeds on the new offset
chicane layout improved, by 12.66 and 5.13 points. The
near-goal arm reached 90% at 112.006 s on seed 71423 and
104.001 s on seed 71801. All runs finished below 97%.

The near-goal tracker handled 5,964 of 17,450 navigation
steps in its arm. Seven of eight pairs recorded fewer
stuck reports. Seed 71425 recorded eight with near-goal
tracking and four with DDPG. In seed 71426, coverage fell
from 68.50% to 55.27%. The DDPG run crossed a passage
at 68.502 s. The near-goal run had no crossing and
recorded 19 early WAIT endings, up from seven. These
observations identify where the combined system regressed.
The matched experiment varies the local tracker and measures
the resulting closed-loop behavior, including the high-level
policy's responses.

The results support the near-goal option for the tested
three-robot configuration with scan-visible waypoints.
The scope is four simulated layouts, two seeds per layout,
and a 120 s budget.

[Formal manifest](../ros_gazebo/experiments/2026-11-27-near-goal-swarm/formal/experiment_manifest.json)
· [Paired results](../ros_gazebo/experiments/2026-11-27-near-goal-swarm/analysis/paired_deltas.csv)
· [Comparison figure](../ros_gazebo/experiments/2026-11-27-near-goal-swarm/analysis/near_goal_swarm_comparison.pdf).
