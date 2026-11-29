# Frontier cooldown after repeated clearance WAITs

The [shield-stall study](shield-stall-study.md) exposed
rapid reassignment after the coordinator retired a goal
on low clearance. In the archived reset run of seed
71901, robot 3 returned to the same target after all
20 early low-clearance WAITs. The next assignment came
1.24–2.01 s later. The retired attempts spent 32.90
robot-seconds in navigation. This observation motivated
a change at frontier selection.

The coordinator records a failure when a MAPPO recheck
retires a frontier within 3 s of assignment on low
clearance. A second failure within 6 s and 0.40 m starts
a 5 s cooldown centred on the most recent failed target.
During cooldown, observations and assignments exclude
nearby targets for that robot. Other robots can still
use them under their normal ownership rules. The
cooldown expires even if no alternate target is
available. The policy can wait until a target becomes
eligible. The controller still uses the regular laser
shield and guarded recovery.

The observation arm records the same failure and
cooldown opportunities. The cooldown arm also uses
them to restrict target selection. Each run uses three
robots and lasts 120 s. Both arms use the same MAPPO,
RGB and DDPG checkpoints and scan map. The formal set
has previously explored layouts with seeds 71426 and
71901 and a new offset-pocket layout with seeds 72001
and 72002. Order alternates between pairs. The smoke
seed is 71424.

A rapid nearby retry counts the next assignment to the
same robot within 3 s and 0.40 m after a recorded
failure. The audit checks the active cooldowns against
each assignment and passage continuation. Coverage,
path length, stuck reports and laser threshold events
capture possible effects beyond the retry count.

Use project revision `011af5f` for the archived study
fingerprints. Prepare and source the ROS workspace
through patch 27.

```sh
python3 scripts/run_wait_retry_study.py smoke "$ROS_PROJECT" "$ACTOR" "$RGB" "$SMOKE_OUT"
python3 scripts/run_wait_retry_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT"
python3 scripts/run_wait_retry_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT" --audit-only
python3 scripts/report_wait_retry_study.py "$FORMAL_OUT" "$ANALYSIS_OUT"
```

The smoke pair completed with two enforced cooldowns
for robot 3. Its assignments respected both expiries.
Coverage was 99.31% in observe and 82.92% in cooldown.
The observe run recorded zero eligible failures, so
this pair verifies enforcement on the observed
trajectory and leaves the comparative effect to the
formal set. An initial observe pilot completed but
lacked the decision-trace mode marker. Its outputs are
preserved separately. Both smoke arms and the formal
runs use the corrected trace source.

## Formal results

Eight runs reached the 120 s horizon and passed the
second audit. The paired manifests record matching
model and map fingerprints.

| Measure | Observe | Cooldown |
| --- | ---: | ---: |
| Mean final coverage | 56.12% | 61.97% |
| Mean team path length | 36.90 m | 36.96 m |
| Stuck reports | 26 | 17 |
| Laser threshold events | 4 | 1 |
| Early low-clearance failures | 24 | 0 |
| Rapid nearby retries | 18 | 0 |
| Enforced cooldowns | 0 | 0 |

Coverage was higher in three of four enabled runs.
The mean paired difference was +5.85 percentage
points. On the new layout the mean difference was
+0.99 points, with a decrease of 9.36 points on seed
72001 and an increase of 11.34 points on seed 72002.
No formal run reached 90% coverage.

The formal enabled runs had zero eligible failures,
so the coordinator never executed the intervention.
Their coverage and retry differences do not estimate
the effect of enforcement. The observe runs logged
ten cooldown opportunities. Eight had a reassignment
to the exact same goal before the five-second window
ended. One selected a different goal and the last
opportunity was followed by the horizon.

The smoke episode report shows two distinct outcomes
when robot 3 entered cooldown. It had three successive
policy ticks without a selectable frontier during the
first window and returned to the same target after
6.74 s. During the second window it selected a
different target after 1.75 s. These traces verify
that the exclusion can either defer the retry or
allow another destination when one is available. The
project keeps the feature opt-in pending comparisons
with matched exposure to low-clearance retries.

[Experiment records](../ros_gazebo/experiments/2026-11-29-wait-retry/)
include the paired tables, plots, episode traces, and
checksums. Generate the episode table with
`python3 scripts/report_wait_retry_episodes.py "$FORMAL_OUT" "$EPISODES_CSV"`.
