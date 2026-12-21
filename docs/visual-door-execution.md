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

The assignment audit found 23 of 24 targets on the robot's side of the
divider. It used the last pose sample before assignment to identify
the robot's side. The only target on the opposite side lay 0.12 m
beyond the divider and its assignment ended blocked. None of the 24
assignments included a complete crossing in either direction, including
assignments that ended without reaching the target.

[Fixture manifest](../ros_gazebo/experiments/2026-12-15-visual-door-pairs/cancelled_goal_fixture_manifest.json)
· [Trajectory summary](../ros_gazebo/experiments/2026-12-15-visual-door-pairs/cancelled_goal_fixture.csv)
· [Confirmation assignment audit](../ros_gazebo/experiments/2026-12-15-visual-door-pairs/confirmation_assignment_audit.json).

```sh
python3 scripts/replay_cancelled_visual_goal.py "$ROS_PROJECT" "$VISUAL_STUDY/smoke" "$FIXTURE"
python3 scripts/replay_cancelled_visual_goal.py "$ROS_PROJECT" "$VISUAL_STUDY/smoke" "$FIXTURE" --audit-only
```

## Revised visual approach versus LiDAR control

The protocol repeats both 120 s cases with the same worlds, environment
and Gazebo seeds, spawn poses, MAPPO actor, DDPG weights and LiDAR
shield. It alternates the condition order by seed. Both arms use
LiDAR-derived input for MAPPO. Both keep camera acquisition and shared
timestamp pairing active. Only the registered arm uses RGB image
content to rerank targets and applies short approach tracking to these
redirects. The comparison measures the complete visual intervention.

```sh
python3 scripts/run_revised_visual_lidar_pairs.py "$ROS_PROJECT" "$VISUAL_STUDY" "$PAIRS"
python3 scripts/run_revised_visual_lidar_pairs.py "$ROS_PROJECT" "$VISUAL_STUDY" "$PAIRS" --audit-only
python3 scripts/report_visual_door_pairs.py "$PAIRS" "$PAIR_REPORT" --source "$VISUAL_STUDY"
python3 scripts/report_visual_door_pairs.py "$VISUAL_STUDY/confirmation" "$ASSIGNMENT_REPORT"
```

When auditing the archived comparisons, add `--recover-audit` to
reuse the frozen manifest. The audit revision reconstructs grid centres
with the coordinator's arithmetic before replaying each short waypoint.
It reuses a completed trajectory whose original verification differed
by about one nanometre. Launch parameters and model hashes stay fixed.

### Paired results

All four closed-loop runs passed verification. Coverage and threshold
times only use samples at or before 120 s. The crossing trace requires
passage through the opening and arrival at least 0.55 m beyond the wall.

| Seed | Condition | Coverage | Robots crossing | First crossing | Time to 90% |
| --- | --- | ---: | ---: | ---: | ---: |
| 71323 | LiDAR | 76.96% | 1 | 44.75 s | |
| 71323 | Registered vision | 89.62% | 2 | 51.50 s | |
| 89400 | LiDAR | 93.75% | 1 | 63.00 s | 104.75 s |
| 89400 | Registered vision | 59.49% | 0 | | |

The registered arm increased coverage by 12.66 percentage points on
71323 and decreased it by 34.26 points on 89400. The six visual
redirects in the paired runs all targeted the robot's current side
of the wall. Five reached their targets and one was active at the
horizon. None led to a complete crossing during its assignment.
The observed coverage differences vary by case. This test did not
establish that the revised vision mechanism helps robots cross doors.
Independent training and strong-baseline comparisons remain pending
visual validation.

[Paired trajectories and assignments](../ros_gazebo/experiments/2026-12-15-visual-door-pairs/paired_assignment_report.json)
· [Paired manifest](../ros_gazebo/experiments/2026-12-15-visual-door-pairs/experiment_manifest.json)
· [Audit revision](../ros_gazebo/experiments/2026-12-15-visual-door-pairs/audit_revision.json).

## Two-stage doorway navigation

Patch 48 adds an opt-in traversal under the original frontier
assignment. The coordinator searches its live scan map for a gap
near the assigned target and approaches the gap on a route through
known free cells. At the approach waypoint it checks the entry and
exit rays on a padded scan snapshot. It can stop and turn in place
while it waits for sufficient observations. It issues short crossing
commands only after confirming the exit. Success requires passing
through the selected gate and reaching the far-side target. The
coordinator retains the existing clearance cutoff and local shield
and releases the assignment on blockage or loss of progress.

Both diagnostics used the archived maps, spawns, MAPPO and DDPG
checkpoints, and 120 s budget. Each team recorded one physical
crossing. None of the seven visual redirects activated a two-stage
doorway traversal. The detector also proposed an opening near
`(-0.30, 3.90)` m on 71323, although the divider in that map is at
`y = 0.61` m. A pair of short occupied clusters in the scan map can
look like a wall after padding. The exploratory first version does
not pass the visual mechanism test.

| Seed | Coverage | Door attempts | Approaches completed | Verified visual crossings |
| --- | ---: | ---: | ---: | ---: |
| 71323 | 72.06% | 6 | 3 | 0 |
| 89400 | 84.34% | 6 | 5 | 0 |

[Patch 48 diagnostic results](../ros_gazebo/experiments/2026-12-16-two-stage-doorway/evaluation_runs.csv)
· [Diagnostic manifest](../ros_gazebo/experiments/2026-12-16-two-stage-doorway/experiment_manifest.json).

### Scan-supported visual redirection

Patch 49 requires 0.60 m of contiguous wall evidence on each side of
the opening in the original scan grid. It uses the padded grid for
clearance and planning. Both sensor conditions share the search,
route and tracking rules. The camera arm can use a fresh pair of
RGB observations to select a different candidate, including when the
LiDAR-only rule would keep the existing frontier. The trace records
the LiDAR decision, the visual evidence and the chosen opening.

The 71323 run made one verified visual redirection to the right
opening. Robot 1 reached the approach at 59.25 s with 0.739 m of
LiDAR clearance. It held there and timed out while waiting to verify
the exit. The exit target was about 1.54 m away, outside the 1.30 m
default scan-mapping range at that pose. The other attempts also
ended at exit confirmation. No visual redirection started in
89400. Both runs passed their audits, with zero verified visual
crossings across the pair.

[Patch 49 diagnostic results](../ros_gazebo/experiments/2026-12-16-scan-backed-doorway/evaluation_runs.csv)
· [Diagnostic manifest](../ros_gazebo/experiments/2026-12-16-scan-backed-doorway/experiment_manifest.json).

### Incremental observation of the exit

Patch 50 confirms short visible segments of the fixed doorway axis.
The scanner can discover the next portion of the route after the
robot advances. The tracker stops or turns in place if there is no
confirmed forward segment. The nominal scan-mapping range, the live
clearance cutoff, and the local velocity shield use the prior values.
Each exit command carries its scan map and is replayed in the audit.

The 71323 and 89400 diagnostics reached 96.32% and 97.35%
coverage at the 120 s cutoff. Two robots crossed in each run.
The logs recorded no visual doorway redirections. One two-stage
assignment stopped 0.49 m past the actual wall while satisfying
the estimated-gate arrival rule. Another approached within
0.22 m of the approach waypoint but remained off the gate
centreline. Both cases motivate checking lateral alignment and
adding enough forward travel to tolerate scan-grid quantisation
of the wall position.

[Patch 50 diagnostic results](../ros_gazebo/experiments/2026-12-16-incremental-doorway/evaluation_runs.csv)
· [Diagnostic manifest](../ros_gazebo/experiments/2026-12-16-incremental-doorway/experiment_manifest.json).

The reserved comparison uses six additional door layouts and paired
120 s runs with alternating condition order. Both conditions use
the same scan-backed approach, incremental exit, and shield. The
registered arm can change the doorway selection using paired RGB
evidence. The diagnostic gate requires an observed trajectory
through the opening and at least 0.55 m beyond the divider during
the visual reassignment. On reserved maps, measure crossing time
with 120 s assigned to cases without a crossing. Report paired
differences in that outcome alongside coverage, stalls and
verified visual crossings.

### Aligned entry and the far-side target

Patch 51 requires the approach to finish in the gate's lateral
grid column. It moves the final target 1.20 m along the gate
normal so that arrival has room for grid error. It keeps the
scan confirmation, waypoint limit and local speed shield from
patch 50.

On seed 71323, the RGB cue changed robot 2's route to the right
opening at 97.255 s. The robot reached the approach at
100.752 s, crossed the surveyed divider at approximately 104.816 s,
and recorded a pose 0.55 m beyond the surveyed wall at 108.253 s.
The same task ended at 110.502 s with the robot at
`(1.699, -0.487)` m. The trace records zero LiDAR-selected
doorway alternatives for that assignment. Seed 89400 recorded
two team crossings without a visual doorway redirection.

| Seed | Coverage at 120 s | Robots across | Visual reroutes | Verified visual crossings |
| --- | ---: | ---: | ---: | ---: |
| 71323 | 92.24% | 2 | 1 | 1 |
| 89400 | 96.10% | 2 | 0 | 0 |

The reserved study uses separate seeds 89760–89765. For a
positive verification, look for a lower capped crossing time in
the vision arm with a paired confidence interval that supports
the improvement, plus verified visual crossings in multiple
reserved layouts. Report coverage, path length, stalls and
LiDAR near-clearance entries for context. Independent policy
training and strong-baseline comparisons follow this check.

[Verified crossing trace](../ros_gazebo/experiments/2026-12-16-aligned-doorway/visual_crossing_71323.json)
· [Patch 51 diagnostics](../ros_gazebo/experiments/2026-12-16-aligned-doorway/evaluation_runs.csv)
· [Frozen reserved schedule](../ros_gazebo/experiments/2026-12-16-aligned-doorway/reserved_manifest.json).

### Reserved comparison results

All 12 runs passed auditing. The two conditions used the same
two-stage controller. The LiDAR condition supplied no RGB content
to doorway selection.

| Seed | LiDAR first crossing | Visual first crossing | LiDAR coverage | Visual coverage | Verified visual crossings |
| --- | ---: | ---: | ---: | ---: | ---: |
| 89760 | 95.25 s | 42.01 s | 72.63% | 97.40% | 0 |
| 89761 | 67.50 s | No crossing | 73.16% | 42.56% | 0 |
| 89762 | 116.50 s | 74.25 s | 55.81% | 80.29% | 1 |
| 89763 | 29.50 s | 40.00 s | 94.05% | 95.96% | 1 |
| 89764 | 74.75 s | 54.00 s | 68.97% | 92.50% | 0 |
| 89765 | 72.00 s | 66.00 s | 84.53% | 69.59% | 0 |

The camera arm issued four redirects. Two produced fully verified
crossings. Robot 1 crossed on 89762 and reached the far side at
74.252 s during its assignment. Robot 3 did so on 89763 at
41.002 s. One redirect ended on an invalidated assignment and one
ended blocked.

The vision-minus-LiDAR mean difference was -9.87 s in capped
first-crossing time (95% CI -50.16 to +30.41 s, exact paired
p = 0.5625). Five of six vision runs crossed versus six of six
LiDAR runs. Mean coverage was 79.72% and 74.86%, respectively
(paired difference +4.86 percentage points, 95% CI -19.92 to
+29.64). The repeated physical crossings support the mechanism.
The aggregate comparison leaves its advantage over LiDAR uncertain.
The benefit criterion remains unmet and the next training and baseline
stages stay pending.

[Reserved paired summary](../ros_gazebo/experiments/2026-12-16-aligned-doorway/reserved_summary.json)
· [All 12 audited runs](../ros_gazebo/experiments/2026-12-16-aligned-doorway/reserved_evaluation_runs.csv).

## Replaying the three doorway failures

On 89761 the registered arm issued 26 frontier assignments and
started zero doorway attempts. The LiDAR run crossed the right
opening at 67.502 s. An instrumented repeat of the registered
configuration recorded 79 rejected observations out of 90 candidate
observations near the right opening because the padded gate cell
was unavailable. This count includes repeated observations. The
original run has no candidate-map snapshots. The instrumented
repeat crossed at 102.502 s without a visual redirect, showing
variation across launches with the same declared seed.

On 89762, robot 3's visual assignment entered the crossing stage
with a bearing error of about 95 degrees. The geometric tracker
commanded rotation with zero forward speed while fresh LiDAR
clearance exceeded 0.86 m. The displacement watchdog marked
the goal stuck at 27.645 s. That event invalidated the visual
assignment before the robot could pass the divider.

On 89764, robot 2 lost its approach at 42.754 s. The target cell
remained free in the scan map and fell inside the padding of newly
occupied neighbouring cells. The recorded snapshot yields a
known padded approach at `(-2.30, 0.10)` m when the planner looks
one cell further from the gate.

Patch 52 can move to a confirmed standoff before it confirms the
throat of a candidate opening. It replans the standoff when
updated occupancy invalidates the original one. It aligns the
robot using the existing stationary turn mode before it hands
over to translation. It retains the original clearance thresholds,
map padding, short-waypoint limit and watchdog timeouts. An
uncertain candidate only authorises motion on the approach side.
Exit translation still requires a known-free segment in the
padded scan map.

The retests reuse both Gazebo and environment seeds, world files,
spawn poses and frozen checkpoints from the three original
registered trials. The next reserve uses six further layouts,
seeds 89820–89825, alternating condition order. The same
controller runs in both conditions. RGB only affects doorway
ranking in the registered condition.

[Failure trace summary](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/failure_diagnosis.json)
· [Instrumented replay manifest](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/probe_manifest.json)
· [Frozen new-map schedule](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/reserved_manifest.json).

### Matched repair retests

The first repair reproduced the alignment and standoff corrections
against the archived decision inputs. In the live retests the
specific visual diversions did not recur. On 89761 a robot started
the available right-door approach at 109.255 s and it remained
open at the 120 s horizon. The trace also contains repeated
assignments to the same wall-side frontier during the stalled
portion of that run.

| Seed | Coverage at 120 s | First crossing | Visual doorway crossings |
| --- | ---: | ---: | ---: |
| 89761 | 42.79% | No crossing | 0 |
| 89762 | 50.07% | No crossing | 0 |
| 89764 | 93.01% | 44.50 s | 0 |

The reserve did not run with patch 52.

[Patch 52 retests](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/patch52_retests.csv)
· [Retest manifest](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/patch52_retest_manifest.json).

Patch 53 uses the existing team exploration stall rule to
consider an observed opening when the current frontier no longer
leads toward it. The opening must have useful unknown space to
explore and a known padded approach. The same fallback is
available in both conditions. Before any translation through the
door, the original exit confirmation and motion checks still run.

| Seed | Coverage at 120 s | First crossing | Visual doorway crossings |
| --- | ---: | ---: | ---: |
| 89761 | 78.68% | 33.50 s | 0 |
| 89762 | 96.03% | 56.75 s | 0 |
| 89764 | 78.38% | 73.50 s | 0 |

The stalled-layout retest recovered a physical crossing and
all three maps recorded passage. The original visual assignments
did not recur. The verification reran the targeted repair checks
on the old turn and occupancy records before launching the fresh
comparison. Those mechanical checks and the restored overall
passage establish readiness for the comparison. The new
comparison measures how often RGB genuinely redirects a robot
through a doorway and whether the paired advantage is stable.

[Patch 53 retests](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/patch53_retests.csv)
· [Retest manifest](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/patch53_retest_manifest.json).

### Fresh comparison after the repair

The paired manifest binds the original failure replays and the
matched retest results to six new worlds. Use the patch 53
checkout and the archive containing seeds 89760–89765.

```sh
python3 scripts/run_doorway_failure_comparison.py reserved "$ROS_PROJECT" "$PARENT_RESERVE" "$PAIRED_RUNS" --retests "$RETESTS"
python3 scripts/run_doorway_failure_comparison.py reserved "$ROS_PROJECT" "$PARENT_RESERVE" "$PAIRED_RUNS" --retests "$RETESTS" --audit-only
python3 scripts/report_reserved_doorway_study.py "$PAIRED_RUNS" "$PAIRED_REPORT"
```

Keep the same comparison criterion as before. Use time until
the team's first full crossing, capped at 120 s. Require a
favourable paired 95% confidence interval and visual crossings
in multiple reserved layouts before independent training and
strong-baseline comparisons.

[Paired schedule and repair evidence](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/paired_manifest.json).

All 12 runs on the fresh layouts passed the audit. The visual
arm generated five doorway redirects. One resulted in a verified
full crossing, on 89821.

| Seed | LiDAR first crossing | Visual first crossing | LiDAR coverage | Visual coverage | Verified visual crossings |
| --- | ---: | ---: | ---: | ---: | ---: |
| 89820 | No crossing | 35.75 s | 65.54% | 95.62% | 0 |
| 89821 | 42.00 s | 52.75 s | 91.91% | 87.13% | 1 |
| 89822 | 90.75 s | No crossing | 55.77% | 55.62% | 0 |
| 89823 | 59.25 s | No crossing | 71.03% | 40.29% | 0 |
| 89824 | 69.50 s | 38.50 s | 80.95% | 96.57% | 0 |
| 89825 | 104.50 s | 25.25 s | 62.35% | 91.31% | 0 |

The capped first-crossing time averaged 81.00 s for LiDAR and
65.38 s for vision. The paired difference was -15.63 s
(95% CI -77.77 to +46.52 s, exact paired p = 0.53125).
Five LiDAR runs and four vision runs crossed. Mean coverage
was 71.26% and 77.76%, respectively (paired difference +6.50
percentage points, 95% CI -17.89 to +30.89). LiDAR near-clearance
entries totalled four in the LiDAR arm and eight in the vision
arm. These entries measure proximity. The two benefit checks
remain unmet. Independent training and strong-baseline
comparisons remain pending.

[Fresh paired summary](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/paired_summary.json)
· [All 12 audited trials](../ros_gazebo/experiments/2026-12-16-doorway-failure-repair/paired_evaluation_runs.csv).

### Doorway reliability on the same six layouts

We traced each of the five registered visual redirects and checked
robot poses against the simulated divider. Four redirects did not
produce a full crossing. On 89820 the controller lost the confirmed
exit segment after approach. The archive contains an earlier safe
segment, so it cannot locate the precise cell that caused the
later rejection. On 89821 the original lane failed exit confirmation.
Replaying the last recorded map and terminal pose found a supported
entry 0.20 m to the side within the same opening. The same run
recorded the only successful visual redirect, on a separate attempt.
On 89824 the generic stall monitor cancelled an attempt while the
controller was turning toward an approach waypoint.

On 89822 the camera selected no alternative scan-supported opening.
The shared controller cancelled its only doorway attempt after the
coordinator lost a fresh clearance sample. The most recent local
tracking sample still recorded 1.05 m of clearance. The robot later
moved 0.14 m beyond the divider before turning back. The physical
crossing criterion requires a 0.55 m advance. On 89823 a similar
telemetry gap ended the only visual redirect during approach. The
last local sample recorded 0.80 m. Replaying the last logged map
could not establish a padded exit from that position. The clearance
gap explains the immediate cancellation. The evidence does not
establish that either run would have completed a crossing by
continuing the same attempt.

Patch 54 stops translation when the coordinator lacks a current
clearance sample. It waits at most the existing three-second rescan
window for fresh telemetry and enforces the existing timeout and
progress limits. A measured low clearance still cancels the
attempt immediately. The controller uses its stationary turn
command for large approach or crossing angle changes. If the
exit cannot be confirmed, it may reapproach through a neighbouring
cell in the same opening before crossing. The cell, route and
short exit segment must pass the existing occupancy and padding
checks. The audit replays any accepted lane change and each
issued exit segment.

The matched retest uses the identical world files, model weights,
seeds, safety settings and within-pair execution orders. Seeds
89822 and 89823 run first. The other four pairs cover the remaining
observed outcomes. These layouts informed the revision and serve
as retests. An independent reserve is needed to establish whether
any improvement generalises. Use the patch 54 checkout and the
archive containing the original 89820–89825 runs.

```sh
python3 scripts/run_doorway_reliability_retests.py "$ROS_PROJECT" "$PAIRED_RUNS" "$MATCHED_RUNS"
python3 scripts/run_doorway_reliability_retests.py "$ROS_PROJECT" "$PAIRED_RUNS" "$MATCHED_RUNS" --audit-only
python3 scripts/report_reserved_doorway_study.py "$MATCHED_RUNS" "$MATCHED_REPORT"
```

[Archived failure evidence](../ros_gazebo/experiments/2026-12-18-doorway-reliability/prior_failure_diagnosis.json)
· [Matched retest manifest](../ros_gazebo/experiments/2026-12-18-doorway-reliability/matched_manifest.json).

On 89823, the retest camera redirected robot 2 to the right opening
at 18.007 s. It reached the approach point at 26.002 s with 0.74 m
of measured clearance. The occupancy replay shows how the approach
became untraversable under the mapped safety margin. Two of the
four cell centres within the physical opening were marked occupied
on each divider row. Applying the existing passage padding blocked
the remaining two. The controller could confirm neither the direct
exit nor a shifted lane and ended the attempt at 29.005 s.
Robot 2 reached the far-side line through the same opening at
35.755 s, after the redirect had ended. The run receives credit for
physical passage and no credit for a completed visual redirect.
The decision snapshots do not distinguish scan endpoints from
inflation in the persistent occupancy map.

[89823 occupancy replay](../ros_gazebo/experiments/2026-12-18-doorway-reliability/seed_89823_exit_replay.json).

All 12 matched runs passed a second audit of the retained outputs.
The visual arm recorded three redirects and two verified crossings,
on 89821 and 89824. The three redirects occurred on different
assignments from those used in the archived diagnosis. Neither
arm experienced a clearance telemetry hold or a lane change.
The hold and lane geometry passed focused regression checks.

| Seed | LiDAR first crossing | Visual first crossing | LiDAR coverage | Visual coverage | Verified visual crossings |
| --- | ---: | ---: | ---: | ---: | ---: |
| 89820 | 38.00 s | 45.50 s | 96.77% | 98.08% | 0 |
| 89821 | 31.75 s | 29.75 s | 94.85% | 84.56% | 1 |
| 89822 | No crossing | 55.00 s | 56.08% | 90.38% | 0 |
| 89823 | 39.75 s | 35.76 s | 95.59% | 92.50% | 0 |
| 89824 | 35.50 s | 75.25 s | 96.88% | 89.10% | 1 |
| 89825 | 102.25 s | 73.50 s | 57.93% | 80.11% | 0 |

Visual runs crossed in six layouts and LiDAR runs crossed in five.
The capped means were 52.46 s and 61.21 s, respectively. The
paired difference was -8.75 s (95% CI -45.85 to +28.35 s,
exact paired p = 0.65625). Visual coverage averaged 89.12% and
LiDAR coverage averaged 83.01% (paired difference +6.11
percentage points, 95% CI -12.80 to +25.01). On 89822 the
visual arm crossed the right opening twice, both after ordinary
frontier activity without a visual redirect. On 89824 the
confirmed visual redirect took longer than the first LiDAR
crossing on the same map. The matched result therefore supports
repeatable execution of visual redirects in some layouts.
The criteria for a stable improvement remain unmet. Independent
training and strong-baseline comparisons remain pending.

[Paired retest summary](../ros_gazebo/experiments/2026-12-18-doorway-reliability/matched_summary.json)
· [All 12 audited runs](../ros_gazebo/experiments/2026-12-18-doorway-reliability/matched_evaluation_runs.csv)
· [Raw output checksums](../ros_gazebo/experiments/2026-12-18-doorway-reliability/matched_raw_sha256.txt).

### Separating LiDAR hits from inflation on 89823

We repeated both conditions on the same map and seed and logged
each scan that entered the mapper. The replay reconstructed all
five recorded veto maps cell for cell. The runs produced different
assignments from the earlier recording, including a visual redirect
to the left opening and an ordinary approach to the right opening.
These runs reproduce the failure mechanism and supply the raw scan
inputs that the earlier decision snapshots lack.

At the right opening, the two central cells in the divider row
at y = 0.70 m were free in the endpoint replay and after the first
inflation. The second inflation marked them occupied. A measured
endpoint appeared in an edge cell at x = 1.90 m, y = 0.90 m. The
replay also found four opening cells marked occupied by the first
inflation alone. Both inflation steps together prevented the next
known waypoint. The left visual redirect failed for the same
reason. The fifth veto concerned an estimated gate outside either
physical opening and had no exit even without padding.

Patch 55 keeps the normal planner and its coarse map. When a
short doorway segment fails the coarse test, the shared controller
can verify it using a 0.05 m local grid built from at least two
fresh scans paired with Waffle Pi Gazebo poses. It retains the
0.20 m circular scan margin and the additional 0.20 m square
passage margin in metric units. Only observed free cells can
support a waypoint. The existing LiDAR stop, tracking shield,
alignment, timeout and crossing criteria remain in force.
The run audit replays every accepted refined waypoint from
the scans in the decision trace.

The regression checks cover a narrow passage that must stay
blocked and missing, stale or invalid scans. The matched test
uses the same six maps, model weights, seed pairs and execution
orders. It evaluates 89823 first, with the fine-clearance option
enabled in both conditions. Recreate it from the patch 55 ROS
tree and the original patch 54 matched archive.

```sh
python3 scripts/run_doorway_reliability_retests.py "$ROS_PROJECT" "$PATCH54_MATCHED" "$FINE_MATCHED" --fine
python3 scripts/run_doorway_reliability_retests.py "$ROS_PROJECT" "$PATCH54_MATCHED" "$FINE_MATCHED" --fine --audit-only
python3 scripts/report_reserved_doorway_study.py "$FINE_MATCHED" "$FINE_REPORT"
```

The scan recorder was enabled only for the diagnostic pair.
The archive includes the recorder overlay, the diagnostic manifest
and the raw-output hashes. To replay the diagnostic, use
`report_doorway_occupancy.py` with the sourced ROS code on
`PYTHONPATH` and the directory containing the two completed
diagnostic runs.

[Scan and inflation replay](../ros_gazebo/experiments/2026-12-18-doorway-occupancy/diagnostic_occupancy_summary.json)
· [Fine clearance comparison manifest](../ros_gazebo/experiments/2026-12-18-doorway-occupancy/fine_matched_manifest.json).

All 12 formal retests passed a second audit. We reproduced 116
fine waypoint commands from the retained scans. Five doorway
attempts that used those commands achieved a verified physical
crossing, across both conditions. On 89823, robot 3 advanced
through the right opening at 59.752 s during a shared doorway
attempt. Robot 2 reached the far side of the left opening at
90.254 s during its visual redirect. The LiDAR condition crossed
earlier overall on the same layout.

| Seed | LiDAR first crossing | Visual first crossing | LiDAR coverage | Visual coverage | Verified visual crossings |
| --- | ---: | ---: | ---: | ---: | ---: |
| 89820 | 53.75 s | 45.00 s | 92.92% | 92.69% | 1 |
| 89821 | 28.50 s | 39.25 s | 91.03% | 80.37% | 0 |
| 89822 | 91.00 s | No crossing | 70.38% | 54.85% | 0 |
| 89823 | 32.75 s | 59.75 s | 97.35% | 91.62% | 1 |
| 89824 | 37.50 s | 59.75 s | 94.28% | 93.06% | 0 |
| 89825 | 86.75 s | 50.00 s | 63.26% | 81.02% | 0 |

Five visual runs and six LiDAR runs crossed. The capped
first-crossing means were 62.29 s and 55.04 s, respectively.
The paired difference was +7.25 s (95% CI -19.68 to +34.18 s,
exact paired p = 0.50). Mean coverage was 82.27% in the
visual condition and 84.87% in the LiDAR condition. The paired
coverage difference was -2.60 percentage points (95% CI -14.70
to +9.49). The visual arm completed two of its three redirects.
These results show that the fine check can recover a usable
doorway in both conditions. Evidence for a stable visual advantage
remains insufficient. The visual arm had no doorway attempt on
89822, so the fine exit check had no opportunity to help that run.
Independent training and strong-baseline comparisons remain pending.

[Fine clearance paired summary](../ros_gazebo/experiments/2026-12-18-doorway-occupancy/fine_paired_summary.json)
· [All 12 retests](../ros_gazebo/experiments/2026-12-18-doorway-occupancy/fine_evaluation_runs.csv)
· [Audited refined attempts](../ros_gazebo/experiments/2026-12-18-doorway-occupancy/fine_refined_attempts.json)
· [Raw output checksums](../ros_gazebo/experiments/2026-12-18-doorway-occupancy/fine_raw_sha256.txt).

### Doorway opportunity selection on 89822 and 89823

The previous visual run on 89822 logged 58 policy waits without an
active frontier. The doorway selector required an active frontier
identifier, including after team coverage stopped growing. That
prerequisite ruled out a door whenever the robot had no goal.
The original trace does not contain the map at each of those
checks. Instrumented repetitions on the same maps exposed another
selection constraint. On 89822 at 62.751 s, robot 2 had a known
route to a nearby opening and 63 unknown cells beyond its entry.
Its active frontier was on the other side of the robot from the
opening, so the frontier association rejected that opportunity.
The replay supports selection of the entry. It does not establish
that the robot could complete a crossing through it.

On 89823, the same robot made the first right-door crossing in both
conditions in the previous matched run. The visual-condition robot
travelled 6.45 m before its first doorway attempt, versus 3.00 m in
the LiDAR condition. It reached the 1 m neighbourhood of the right
door at 44.002 s, versus 14.502 s. The first doorway task started
at 45.252 s and 15.754 s, respectively. From task start to physical
crossing the times were 14.500 s and 16.998 s. The visual condition
lost 29.498 s before the attempt and regained 2.498 s afterwards.
The first attempt in the visual-condition run used a scan-backed
door and carried no visual redirect. The instrumented repetition
started the right-door attempt at 15.773 s when the active
frontier was already in that direction.

Patch 56 retains normal doorway selection as the first choice.
When no robot has taken a door, the same fallback is available to
both conditions. An idle robot can consider a door after a recent
policy wait or a team stall. A robot with an active frontier
can consider another opening if the known route to its entry
fits the existing inspection allowance. The opening must have a
known padded approach, a free padded gate cell and unexplored
space beyond it. The coordinator chooses the shortest eligible
entry across robots. The previous range, retry and cooldown
limits still apply. Entry selection does not authorise crossing.
The two-stage exit checks, fine LiDAR verification and motion
shield retain their previous settings. The audit verifies the
selected entry, route budget and unknown-cell count from the
recorded map. The fallback does not count as visual evidence.

Run the paired study with both options enabled on the patch 56
ROS checkout and the patch 55 matched archive. The six original
maps retain their model weights, seeds and within-pair order.

```sh
python3 scripts/run_doorway_reliability_retests.py "$ROS_PROJECT" "$PATCH55_MATCHED" "$OPPORTUNITY_MATCHED" --opportunities
python3 scripts/run_doorway_reliability_retests.py "$ROS_PROJECT" "$PATCH55_MATCHED" "$OPPORTUNITY_MATCHED" --opportunities --audit-only
python3 scripts/report_reserved_doorway_study.py "$OPPORTUNITY_MATCHED" "$OPPORTUNITY_REPORT"
```

[Timing and candidate evidence](../ros_gazebo/experiments/2026-12-18-doorway-selection/selection_timing_evidence.json)
· [Matched schedule](../ros_gazebo/experiments/2026-12-18-doorway-selection/matched_manifest.json).

The first 12-run comparison verified 17 doorway opportunities.
On 89823 the visual-condition robot accepted a right-door entry
at 16.254 s and completed its first physical crossing at 28.503 s.
The attempt ended before the crossing. The LiDAR condition first
crossed at 35.006 s. Across all six pairs, first crossing at the
120 s cap averaged 55.17 s for the visual condition and 53.67 s
for LiDAR. The paired difference was +1.50 s (95% CI -20.15 to
+23.15 s), and the visual arm recorded one verified visual
redirect crossing. The comparison did not support a stable
visual advantage.

[Paired opportunity summary](../ros_gazebo/experiments/2026-12-18-doorway-selection/matched_summary.json)
· [All 12 opportunity retests](../ros_gazebo/experiments/2026-12-18-doorway-selection/matched_evaluation_runs.csv).

The first opportunity run on 89822 exposed a reversal. Robot 3
had entered the right doorway and still held a southern frontier.
At 29.536 s, the new selector assigned a northbound opening.
The robot returned to the original side before reaching the
south-side evaluation line. The controller also marked the
southern frontier reached when it completed the northbound
doorway task. Those are separate outcomes.

Patch 57 requires an opportunistic door to point in the same
direction as progress towards an active frontier. The archived
route passes the original budget test and fails this directional
check. A doorway completed away from the original frontier now
closes that frontier as replaced. It receives no frontier
completion credit. The direction requirement applies to the
new opportunity selector. The controller still uses the existing
frontier-associated and camera-supported selection paths.
The same paired retest command accepts `--guarded-opportunities`
on the patch 57 checkout. Add `--focus-only` to run or audit the
two priority layouts first. This writes a separate four-run CSV.
The manifest retains all six scheduled pairs so later runs can
reuse the completed focus trials.

[89822 reverse-entry replay](../ros_gazebo/experiments/2026-12-18-doorway-selection/seed_89822_reverse_entry_replay.json).

The focused retest recorded completed crossings in both conditions
on both maps. On 89822 the visual and LiDAR conditions first crossed
at 34.504 s and 35.751 s. Their coverage was 95.92% and 92.00%.
On 89823 they first crossed at 64.502 s and 89.001 s. Their
coverage was 84.26% and 61.91%. The visual runs used the ordinary
scan-backed selection for both first crossings. Neither had a
verified crossing during a visual redirect. Neither visual run
issued an opportunistic doorway assignment. The earlier recorded
reversal provides the direct test of the directional check.

[Four focused retests](../ros_gazebo/experiments/2026-12-18-doorway-selection/guarded_focused_summary.json).

The final 12-run comparison reused the four focus runs and
completed the remaining four pairs. All 12 passed the audit.
It recorded seven short-entry opportunities and no idle
opportunities. A separate counterfactual replay used the
recorded 89822 map and the same pose with the active frontier
removed. A recent wait with fresh clearance enabled a known
1.57 m entry, while an expired wait or clearance at 0.25 m
prevented the selection. This replay verifies eligibility
without claiming a live crossing through that entry.

| Seed | LiDAR first crossing | Visual first crossing | LiDAR coverage | Visual coverage |
| --- | ---: | ---: | ---: | ---: |
| 89820 | 35.51 s | No crossing | 97.31% | 64.54% |
| 89821 | 30.00 s | 33.25 s | 92.13% | 64.19% |
| 89822 | 35.75 s | 34.50 s | 92.00% | 95.92% |
| 89823 | 89.00 s | 64.50 s | 61.91% | 84.26% |
| 89824 | 46.50 s | 68.01 s | 84.68% | 53.51% |
| 89825 | 77.75 s | 112.50 s | 73.93% | 53.89% |

The capped mean time to the first crossing was 72.13 s in the
visual condition and 52.42 s in the LiDAR condition. The paired
difference was +19.71 s (95% CI -19.81 to +59.23 s, exact
paired p = 0.28125). Visual coverage averaged 69.39% and
LiDAR coverage averaged 83.66%. The only visual redirect
started on 89822 after the first crossing and ended without
another verified passage. The comparison did not satisfy the
conditions for a stable visual advantage. Independent training
and strong-baseline comparisons remain pending.

[Guarded comparison](../ros_gazebo/experiments/2026-12-18-doorway-selection/guarded_summary.json)
· [All 12 guarded runs](../ros_gazebo/experiments/2026-12-18-doorway-selection/guarded_evaluation_runs.csv)
· [Idle eligibility replay](../ros_gazebo/experiments/2026-12-18-doorway-selection/seed_89822_idle_gate_replay.json)
· [Raw output checksums](../ros_gazebo/experiments/2026-12-18-doorway-selection/guarded_raw_sha256.txt).

### Camera visibility before doorway assignment

The guarded run on 89820 attempted one doorway at 99.252 s.
Its mapped centre at x = 3.70 m was outside both physical
openings. The controller ended the approach for lack of
progress. The only visual redirect in the six guarded maps
occurred on 89822 at 111.004 s, after the team had already
crossed at 34.504 s. The late evidence met the image-range
check and contained seven unknown cells. The controller still
could not confirm the exit and cancelled the attempt.

The guarded runs retained accepted visual evidence. To diagnose
the earlier rejected measurements, we repeated the visual
condition on both maps with projected widths and live map
snapshots logged every 0.75 s. These are separate trajectories.
On the 89820 diagnostic reproduction, robot 1 accepted a
scan-backed left-door task at 28.006 s and crossed at 42.501 s.
For physical gate centres within 3 m before passage, 70 of 100
robot and gate samples lay outside the measured camera bearings.
Nineteen supported paired width measurements. At 30.002 s the
left door had two usable images, a 5.75 m clear-range estimate
and 52 unknown cells. The same robot was already tracking the
same door. There was no eligible visual alternative in the
sampled pre-crossing window. On the 89822 diagnostic run,
paired scores at candidate gates also failed the range and
unknown-cell checks. The observations describe the diagnostic
repetitions. The original logs cannot reconstruct every earlier
camera rejection.

Patch 58 can inspect an off-axis opening before choosing it.
The preview runs only when the ordinary and cheap scan-backed
selectors have not assigned a door. It requires a known padded
approach, a forward candidate and useful unknown space. The robot
turns in place using the existing 25 to 100 degree inspection
window and four-second limit. A subsequent assignment requires
two fresh aligned frames, the original range and gain checks,
and a renewed scan-backed approach. If the scans already justify
the entry, the controller leaves the assignment to the shared
selector. The revision also filters LiDAR-equivalent gates
before ranking visual alternatives.

The comparison gives both arms the same configuration. Only
the RGB arm may initiate the stationary inspection. Exit
confirmation, motion margins, the range and image freshness
requirements, and the first physical crossing criterion retain
their existing values. A visual-attribution audit additionally
checks that the robot crossed the selected physical opening in
the intended direction.

```sh
python3 scripts/run_doorway_reliability_retests.py "$ROS_PROJECT" "$GUARDED_MATCHED" "$PREVIEW_MATCHED" --rgb-preview
python3 scripts/run_doorway_reliability_retests.py "$ROS_PROJECT" "$GUARDED_MATCHED" "$PREVIEW_MATCHED" --rgb-preview --audit-only
python3 scripts/report_reserved_doorway_study.py "$PREVIEW_MATCHED" "$PREVIEW_REPORT"
```

[Camera eligibility replay](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/diagnostic_eligibility.json)
· [Paired schedule](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/matched_manifest.json).

The stationary preview never started in the six paired layouts.
The visual arm crossed north to south in five layouts and the
LiDAR arm in six. The mean paired difference in time to the
first crossing was −0.96 s, with a 95% interval from −53.20
to 51.29 s. This comparison caps failures at 120 s. Mean
coverage was 86.87% with RGB and 87.21% with LiDAR. On
89820 the RGB arm took a scan-backed task towards the blocked
right exit at 65.50 s and cancelled it when it could not confirm
the exit. On 89823 it made a verified visual redirect through a
physical doorway in the return direction, after the team's first
north-to-south crossing. Neither result establishes a benefit
from the stationary preview.

[Paired results](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/matched_summary.json)
· [Run-level audit](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/matched_evaluation_runs.csv)
· [Raw output checksums](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/matched_raw_sha256.txt).

### Camera observations before a LiDAR doorway candidate

Projecting the retained width profiles towards the physical centres
revealed an earlier opportunity in the diagnostic repeat. The 89820
left-door direction had a 5.75 m paired range estimate and 35
unknown cells at 16.004 s. The 89822 right-door direction had the
same range estimate and 36 unknown cells at 11.254 s. Neither
opening appeared in the scan-backed doorway list at those times.
This was a candidate-generation gap. The physical gate positions
serve only as references for replay and are unavailable to the
controller.

Patch 59 lets the RGB condition take one short observation step
when it measures greater unknown-space gain beyond the LiDAR
mapping radius than the current frontier direction offers.
The entire step must already be known free in the padded scan
map. It uses the existing 0.80 m lookahead and motion shield.
The controller rechecks the path during the step and can hand
off to ordinary doorway selection if the camera has brought
the robot to a better observation position. The step does not
authorise crossing or count as a visual doorway redirect.

On the retained maps at 24.007 s on 89820 and 22.504 s on
89822, the new selector found short observed routes. Replaying
the same inputs rejected stale frames and unobserved routes.
The formal comparison uses the unchanged scan and motion
thresholds in both conditions and logs the camera steps separately.
Run the same schedule with `--camera-step` on the patch 59
checkout. The `--focus-only` option selects 89820 and 89822
and retains the complete schedule for later resumption.

[Early RGB evidence](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/diagnostic_pre_scan_eligibility.json)
· [Safe observation-step replay](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/observation_step_replay.json).

The first two matched evaluation pairs produced eight observation
steps per RGB run and none in either LiDAR run. On 89820, robot 1
started its first step at 13.253 s. Another step took it closer to
the left gate in the lateral direction. The shared selector
assigned a scan-backed left-door task at 34.752 s. Robot 1
confirmed the far side at 48.502 s and the team reached 98.69%
coverage. The matched LiDAR team crossed at 90.257 s and
reached 87.77%. The new step changed the route before the
crossing. The later door task did not carry a camera redirect.

On 89822, robot 3 finished an observation step near the right
gate at 23.252 s and received an RGB redirect at 25.252 s.
The trajectory confirmed north-to-south passage at 40.502 s.
LiDAR crossed 3.752 s sooner. Final coverage was 90.92% with
RGB and 84.46% with LiDAR. The RGB run recorded four entries
inside the near-clearance margin and LiDAR recorded one. These
two layouts show that RGB can change decisions before passage.
They give mixed results for time to the first crossing.

[Focus schedule and inputs](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/step_manifest.json)
· [Focus results and event traces](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/step_focused_summary.json)
· [Focus run audit](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/step_focused_runs.csv)
· [Focus raw output checksums](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/step_focused_raw_sha256.txt).

The full comparison reused the four focus runs and added eight
runs on the other four layouts. The RGB arm made 49 observation
steps. One step handed off directly to a door task, on 89825.
That left-door task ended when the controller could not confirm
the exit. A later scan-backed task crossed through the right
opening. The audit confirmed physical crossings during RGB
redirects on 89821 and 89822. On 89821 the team had already
crossed before that redirect.

The RGB team crossed within 120 s in five of six layouts. The
LiDAR team crossed in all six. Capping failures at 120 s, the
mean crossing time was 62.92 s with RGB and 49.59 s with LiDAR.
The mean paired difference was 13.33 s, with a 95% interval
from −31.60 to 58.27 s. Mean coverage was 82.64% with RGB and
85.62% with LiDAR. The difference was −2.99 percentage points,
with a 95% interval from −22.09 to 16.12. Four layouts had higher
coverage with RGB, but on 89824 the RGB team reached 58.08%
and did not cross. Projecting the seven observation-step
bearings to that layout's physical divider for diagnosis found
that none aligned with either opening. This exposes a limit of
scoring unmapped area as a proxy for useful doorway observation.

The full comparison did not meet the paired crossing-time
criterion. Independent training and the stronger baseline
comparison have not started.

[Full paired results](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/step_full_summary.json)
· [Full run audit](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/step_full_runs.csv)
· [Raw output checksums](../ros_gazebo/experiments/2026-12-21-doorway-rgb-preview/step_full_raw_sha256.txt).
