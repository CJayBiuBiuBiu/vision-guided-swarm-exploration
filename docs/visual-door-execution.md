# Execution of the camera-selected doorway approach

The registered RGB arm in the [visual diagnostic](p0-experimental-validation.md)
redirected robot 3 to frontier 1 at 27.014 s in seed 71323. The position
at assignment was approximately (1.30, 1.62) m, and the target was
(1.90, 0.30) m. The right jamb starts at x = 2.28 m. Before the
cancellation, the robot moved to approximately (2.17, 0.73) m, close to
the right jamb and still before the divider.

All four MAPPO decisions on this assignment preferred WAIT by less
than the 0.10 action-score margin. The deployed actor issued
RECHECK_CONTINUE on each tick. The coordinator retained the route on
the first three checks. The fourth check measured 0.170 m of clearance,
below the 0.25 m requirement, and retired the waypoint at 33.018 s.
The trace connects the cancellation to a live clearance limit during
execution of an accepted visual choice.

[Cancellation replay and original actor decisions](../ros_gazebo/experiments/2026-12-14-visual-door-execution/cancellation_replay.json).

## Short clearance-checked approach

Patch 47 adds an opt-in approach for the first segment of a visual
redirect. It plans on a temporary copy of the scan grid with a one-cell
obstacle margin and checks the short waypoint ray against that grid.
The original occupancy grid and coverage mask keep their existing
semantics. The approach uses the geometric point tracker with the
existing scan-freshness, clearance and final forward-speed shield.
It holds still if those inputs cannot support the point tracker. If
the planner finds no eligible waypoint, it retires the original
attempt. The approach requires the robot to come within 0.22 m of the
selected target before considering a visual continuation. The existing
WAIT recheck clearance requirement remains 0.25 m.

Replaying the original assignment map moves the first waypoint from
(1.90, 0.30) m, 1.45 m from the robot, to (1.70, 1.07) m, 0.68 m
from the robot. The second command passes the padded scan-map ray test.
The replay uses the logged scan map to calculate the commands. It
cannot establish that the revised robot crosses the opening.

## Matched Gazebo retest

The retest uses the exact worlds and environment seeds for the original
failure (71323) and the first complete held-out doorway case (89400).
Each pair uses the same MAPPO actor, DDPG checkpoint, camera, spawn poses,
and 120 s horizon. The new approach option is the only treatment
difference. Both arms record the same command telemetry. The audit
reconstructs the padded routes and replays the geometric command
eligibility. Compare camera-directed arrivals, passages crossed during
the changed assignment, time to crossing, clearance-related goal
cancellations, and coverage. These two pairs are diagnostic. Reserved
multi-case performance is still required for a claim of improved visual
exploration.

The previous 78-run schedule retains its frozen source and protocol.
The doorway retest runs after that queue has finished and uses a
separate output directory. Independent policy training and baseline
comparisons follow validation of the visual mechanism.

[Retest schedule and archived input hashes](../ros_gazebo/experiments/2026-12-14-visual-door-execution/experiment_manifest.json).

### Retest results

All four runs passed the execution and route replay audits. Coverage
uses the last sample at or before 120 s. A crossing requires a recorded
trajectory through an opening and at least 0.55 m beyond the divider.

| Environment seed | Approach | Coverage | Robots crossing | First crossing |
| --- | --- | ---: | ---: | ---: |
| 71323 | Original | 47.06% | 0 | |
| 71323 | Short | 75.65% | 2 | 69.25 s |
| 89400 | Original | 58.24% | 0 | |
| 89400 | Short | 87.50% | 1 | 61.25 s |

In the short approach arm, all three goals redirected by the visual
rule reached their targets. The redirect in seed 71323 ended before
the divider and involved a different robot from both crossings. In
seed 89400, the crossing robot received both visual redirects after
it had already crossed. These runs establish physical crossings on
the matched cases. The original cancelled assignment did not recur,
so its execution remains untested in closed loop. The retest leaves
the visual contribution to crossing unresolved.

The first replay of the 71323 short run rejected decimal round-off
in reconstructed coordinates. The audit now uses a 1 nm absolute
tolerance and requires equal coordinate-array shapes. The original
run and manifest remain available and the audit revision records its
script hash separately.

[Verified trajectories and visual assignments](../ros_gazebo/experiments/2026-12-14-visual-door-execution/verified_retest.json)
· [Audit revision](../ros_gazebo/experiments/2026-12-14-visual-door-execution/audit_revision_manifest.json).

Build and source a checkout through patch 47. Use the previous visual
study root, containing `smoke` and `confirmation`, as `VISUAL_STUDY`.

```sh
python3 scripts/run_visual_door_retest.py "$ROS_PROJECT" "$VISUAL_STUDY" "$RETEST"
python3 scripts/run_visual_door_retest.py "$ROS_PROJECT" "$VISUAL_STUDY" "$RETEST" --audit-only
```

Add `--recover-audit` when auditing the archived retest with the
round-off revision. Use a fresh output directory for new retests.

## Live replay of the cancelled assignment

The fixture resets robot 3 to the logged assignment position in the
same world and uses Gazebo seed 71323. It restores the original target
and scan map. The deployed DDPG, LiDAR shield, waypoint planner and
goal retention checks run against live robot motion and LiDAR. The
fixture replays the four recorded recheck times. It infers the initial
yaw from the bearing of the inspected target and holds the other robots
away from the test area. The scan map stays fixed. This exercise isolates
execution after assignment from camera sensing and policy selection.

| Approach | Outcome | Time | End y | Minimum LiDAR clearance | Complete crossing |
| --- | --- | ---: | ---: | ---: | --- |
| Original | Anchor reached | 5.10 s | 0.741 m | 0.222 m | No |
| Short | Anchor reached | 9.50 s | 0.505 m | 0.450 m | No |

The original controller stopped before the divider within its 0.50 m
arrival tolerance. On this reconstructed heading it stopped before the
last recorded recheck, so the archived cancellation did not repeat.
The short approach reached the same target with more clearance and
passed all four rechecks. It stopped inside the opening. The target
itself lies only 0.31 m beyond the divider. The crossing audit requires
0.55 m, so satisfying the assignment alone cannot certify a crossing.
Further movement depends on a separate continuation.

In the 12 registered confirmation runs, the coordinator issued 6 of
24 continuation candidates. Of the 18 checks that issued no target,
4 lacked a suitable fresh visual score and 3 fell below the information
gain threshold. The other 11 failed a later clearance, reachability or
target availability check. Those traces do not identify which later
check rejected each target. The camera score identifies exploration
opportunities. The current assignment and its optional continuation
do not require arrival beyond a passage.

[Fixture manifest](../ros_gazebo/experiments/2026-12-15-visual-door-pairs/cancelled_goal_fixture_manifest.json)
· [Trajectory summary](../ros_gazebo/experiments/2026-12-15-visual-door-pairs/cancelled_goal_fixture.csv).

```sh
python3 scripts/replay_cancelled_visual_goal.py "$ROS_PROJECT" "$VISUAL_STUDY/smoke" "$FIXTURE"
python3 scripts/replay_cancelled_visual_goal.py "$ROS_PROJECT" "$VISUAL_STUDY/smoke" "$FIXTURE" --audit-only
```
