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

Build and source a checkout through patch 47. Use the previous visual
study root, containing `smoke` and `confirmation`, as `VISUAL_STUDY`.

```sh
python3 scripts/run_visual_door_retest.py "$ROS_PROJECT" "$VISUAL_STUDY" "$RETEST"
python3 scripts/run_visual_door_retest.py "$ROS_PROJECT" "$VISUAL_STUDY" "$RETEST" --audit-only
```
