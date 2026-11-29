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

Prepare and source the ROS workspace through patch 27.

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
