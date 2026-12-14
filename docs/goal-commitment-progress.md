# Route progress before masking WAIT

The [fixed-window study](goal-commitment-smoke.md) reached 50.99% coverage by
120 seconds with commitment and 63.77% without it. The recorded near-collision
threshold count was zero in both trials. The team travelled 31.71 m and 32.75 m,
respectively. The coverage gap already exceeded seven percentage points at
20 seconds, before the first reported stall.

## Replay

All five stalls in the fixed-window run followed a goal assignment that
produced visible waypoints and nine observations with WAIT masked. The
robots moved 0.003–0.032 m in the initial window. Remaining route length
fell by at most 0.002 m. The lowest clearance during these masks ranged
from 0.272 to 1.207 m, so all passed the old clearance threshold of 0.25 m.
A corner-aware A* route and a fresh clearance reading establish planning
and clearance conditions. They cannot establish that the DDPG controller
is moving along that route. All 45 masked observations before these
five stalls failed the new progress test in replay.

The explorer's default stall detector also resets its three-second
displacement window when the high-level policy retires the waypoint.
Frequent WAIT therefore shortens the time available to register a stall.
The increase from zero to five reported stalls includes this detection
effect. The two training runs produced different checkpoints, so the
original pair cannot isolate the effect of the execution rule.

[Per-stall replay data](../ros_gazebo/experiments/2026-12-14-commitment-progress/prior_stall_replay.csv).

## Retest

Patch 44 adds an opt-in condition to the shared training and deployment
mask. For a given assignment, two fresh waypoint samples 0.65–1.25 seconds
apart must show at least 0.08 m of displacement and 0.10 m of route
shortening. The latest sample may be at most 0.35 seconds old. WAIT stays
available when the evidence is missing or motion stalls. Valid A*, fresh
laser clearance, and the 2.25-second cap still apply.

The frozen comparison runs the progress-gated rule, no commitment, and the
original fixed window on Offset Switchback, seed 88501. All three use the
same 68-update MAPPO checkpoint from the earlier no-commitment arm and
the same frozen DDPG controller. A 300-second run supplies both the
120-second coverage checkpoint and an extended opportunity to reach 90%.
The runner audits the masks against route samples and policy decisions.
One seed provides a diagnostic comparison for this layout.

[Experiment manifest](../ros_gazebo/experiments/2026-12-14-commitment-progress/experiment_manifest.json).

### Frozen-checkpoint results

| Rule | Coverage by 120 s | Coverage by 300 s | Time to 90% | Stalls | Near-collision events | Masked decisions |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| No commitment | 50.66% | 99.12% | 239.25 s | 0 | 1 | 0 |
| Fixed 2.25 s | 74.56% | 99.89% | 171.25 s | 4 | 3 | 91 |
| Require A* route progress | 53.08% | 99.23% | 244.25 s | 0 | 0 | 1 |

With the checkpoint fixed, the ungated window still produced four stalls.
It also reached 90% first in this comparison. The lower coverage in the
earlier train-and-deploy pair therefore did not recur under the frozen
checkpoint. The route-progress rule intervened on one policy decision
over 300 seconds. Its final coverage was close to the disabled control.

[Audited paired results](../ros_gazebo/experiments/2026-12-14-commitment-progress/paired_results.json).

Build and source the ROS workspace through patch 44. Use the runner at the
revision that froze the three conditions, [dd8c2c0](https://github.com/CJayBiuBiuBiu/vision-guided-swarm-exploration/tree/dd8c2c0).
Supply the earlier audited smoke output as `SMOKE_RUNS` and a fresh output
directory as `RUNS`.

```sh
python3 scripts/run_goal_commitment_progress.py "$ROS_PROJECT" "$SMOKE_RUNS" "$RGB" "$RUNS"
python3 scripts/run_goal_commitment_progress.py "$ROS_PROJECT" "$SMOKE_RUNS" "$RGB" "$RUNS" --audit-only
```

## Commanded waypoint follow-up

The coordinator stores an A* path with its starting cell. The original
distance measure adds the distance back to that cell to the cached route
length. A robot following that route can move towards its waypoint while
the measured remaining length stays flat or increases. An exploratory
replay of the first run showed that the route measure rarely identified
motion towards the active waypoint.

Patch 45 retains an anchor while the commanded waypoint stays within
0.05 m of it. It clears the progress history when the assignment or the
anchor changes. The progress test compares continuous distances to the
same anchor. Its displacement, shortening, freshness, clearance and
commitment thresholds match the route-progress arm. The follow-up runs
one 300-second trial with the same checkpoint, layout and seed.

Build and source the workspace through patch 45, use a separate output
directory and pass `--waypoint-only` to both commands above.

[Follow-up manifest](../ros_gazebo/experiments/2026-12-14-commitment-progress/waypoint_experiment_manifest.json).

The waypoint-based rule masked WAIT on 68 policy decisions. Early
cancellations fell from 221 in the disabled control to 105 by 300 seconds.
It reached 90% at 264.75 seconds and finished at 99.89%, with no reported
stalls and one near-collision event. At 120 seconds it covered 50.66%.
The fixed window reached 90% sooner and reported four stalls. The
waypoint gate retained the cancellation-reduction effect with fewer
reported stalls on this seed, with a slower time to 90% than either
control. Additional seeds would be needed to estimate repeatability.

[Audited waypoint result](../ros_gazebo/experiments/2026-12-14-commitment-progress/waypoint_result.json).
