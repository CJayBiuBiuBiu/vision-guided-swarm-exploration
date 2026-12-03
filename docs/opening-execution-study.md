# Shorter waypoints during opening probes

In the [opening probe follow-up](opening-probe-retry-study.md),
robot 1 approached the divider opening on seed 84011. The map
allowed it to keep a waypoint beyond the opening. All 32 issued
waypoints during the recorded approach were 1.45 to 2.25 m
from its pose. The near-goal controller only handles targets
within 1 m, so DDPG handled this approach.

Patch 35 adds the launch setting `opening_probe_lookahead_m`.
It applies to the route geometry during active probes. A
0.85 m path lookahead kept all 32 replayed commands within 1 m
of the recorded pose. The control arm uses the existing 2.5 m
lookahead. Both use the same A* and occupied-corner checks.
The near-goal controller still requires fresh filtered scans
with sufficient clearance. The forward speed shield and
recovery logic use their existing settings.

## Controlled door approach

The fixture replays two poses and scan maps from the same
archived approach in Offset switchback. Start headings come
from the direction of observed motion. The robot uses the
production local controller and live filtered laser. The
occupancy snapshot stays fixed for route planning. The other
robots remain parked. This isolates waypoint execution with
a 17 s budget and excludes the team allocator and recovery.
It tests two starting poses from one failure trajectory.

| Start | 2.5 m lookahead | 0.85 m lookahead |
| --- | --- | --- |
| Earlier approach pose | No crossing by 17 s | Crossed at 10.0 s |
| Later approach pose | No crossing by 17 s | Crossed at 8.5 s |

All four runs passed the fixture audit. No run logged a LiDAR
near-collision threshold entry. The near-goal tracker handled
133 and 105 commands in the shorter arm. In the second short
trial, DDPG handled a further 12 commands.

[Fixture manifest and summary](../ros_gazebo/experiments/2026-12-01-opening-execution/fixture/).

## Three-robot comparison

The follow-up runs use environment seeds 84011 and 84000.
They share the same frozen 64-update MAPPO checkpoints,
DDPG weights, wait-retry trigger, maps and 120 s budget.
Only the probe lookahead differs. Trial order reverses
between pairs. The audit replays waypoint visibility and
verifies local controller activation and the published
laser-scaled command from the recorded inputs. The two cases
provide a diagnostic comparison.

| Environment seed | Coverage at 2.5 m | Coverage at 0.85 m | First crossing at 2.5 m | First crossing at 0.85 m |
| --- | ---: | ---: | ---: | ---: |
| 84011 | 39.87% | 56.61% | No crossing | 63.50 s |
| 84000 | 58.64% | 74.07% | 56.75 s | 81.50 s |

All four trials passed the second audit. Each of the 3,214
issued waypoints passed its recorded scan-map check. On seed
84011, 72 of 72 issued probe waypoints were within the 1 m
geometric tracking range in the short arm, compared with 10
of 15 in the long arm. On seed 84000 neither arm activated a
probe. Differences in that pair reflect variation in the
common controller. No run reached 90% coverage.

[Coverage curves and paired diagnostics](../ros_gazebo/experiments/2026-12-01-opening-execution/analysis/).

### After the crossing on seed 84011

Robot 2 started the short probe at 51.503 s, crossed at
63.502 s, and reached its temporary goal at 64.756 s.
The near-goal tracker handled all 132 navigation commands
in that probe. Team coverage grew by 1.98 percentage points
in the first 30 s after crossing.

After the probe, MAPPO gave robot 2 another 17 assignments.
All ended on WAIT. Fourteen selected the same point. In a
37 s window of this repeated-selection period, the median
front clearance was 0.202 m. The median requested forward
speed was 0.0485 m/s, and the speed shield reduced the
median published forward speed to 0.00062 m/s. The clearance
and command traces explain the late motion plateau in this
rollout. The WAIT outcomes identify repeated target
selection under those conditions.

## Reproduce

Use experiment runner revision `fdd7189`. Prepare the workspace
through patch 35, then build and source
it. Set `ARCHIVED_TRACE` to the preserved decisions trace for
seed 84011 in the enabled arm of the opening-probe retry study.

```sh
python3 scripts/run_door_tracking_fixture.py "$ROS_PROJECT" "$ARCHIVED_TRACE" "$FIXTURE"
python3 scripts/run_door_tracking_fixture.py "$ROS_PROJECT" "$ARCHIVED_TRACE" "$FIXTURE" --audit-only
python3 scripts/run_wait_aligned_training.py opening_execution "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_execution "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_opening_probe.py "$RUNS" "$ANALYSIS"
python3 scripts/plot_opening_probe.py "$RUNS" "$ANALYSIS/coverage.pdf"
```
