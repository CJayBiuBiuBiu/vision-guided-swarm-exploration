# Robot-local retry delay after A* failure

In the earlier occupied-corner study, seed 72102 repeatedly selected two
frontiers for which A* found no path. The updated coordinator can reject
an unplannable assignment before waypoint generation and pause retries to
the failed grid cell for eight simulation seconds. It also applies the pause
when an active route fails replanning. The filter applies to the failed robot.
Teammates can still pursue the goal when eligible, and the occupancy and
coverage maps keep their original semantics.

The formal study compares the existing corner-aware planner with the same
planner and the retry delay enabled. Both arms use the staggered-pocket
layout, 120 simulation seconds, the same frozen checkpoints and the same
robot and controller settings. Run order alternates across three matched
seeds. Build and source the ROS workspace through patch 30.

```sh
python3 scripts/run_unreachable_frontier_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$RUNS"
python3 scripts/run_unreachable_frontier_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$RUNS" --audit-only
python3 scripts/report_unreachable_frontier_study.py "$RUNS" "$ANALYSIS"
```

## Results

| Seed | Corner-aware | Corner-aware and retry delay | Difference |
| --- | ---: | ---: | ---: |
| 72101 | 86.42% | 78.40% | −8.02 pp |
| 72102 | 53.40% | 84.16% | +30.76 pp |
| 72103 | 69.55% | 55.14% | −14.40 pp |
| Mean | 69.79% | 72.57% | +2.78 pp |

The enabled runs recorded six replanning failures. The audit verified each
expiry and found no assignment to the failed cell by the same robot during
the active window. Neither arm sent any pathless assignment to waypoint
generation, so these runs did not reproduce the earlier failure mode at
initial assignment. Stuck reports totalled 15 in the control and 10 with
the retry delay. All runs reached the evaluation horizon. Coverage stayed
below 90% in all six runs, and the delay remains opt-in.

Crossing time varied markedly. The 72102 control assigned seven goals past
the divider from 27.024 s onward, yet no robot crossed. Three goals ended
after a policy WAIT, three after a stuck report and one at the horizon.
In the 72103 trial with the delay, the first crossing took 102.251 s.
In both runs, five far-side assignments ended as their WAIT hold expired
even though the last seconds of waypoint telemetry showed decreasing
remaining route length. These cases motivate a separate test of goal
retention during verified route progress.

The [experiment records](../ros_gazebo/experiments/2026-11-30-unreachable-frontier/)
contain the frozen input manifest, paired results and coverage curves.
