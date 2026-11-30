# Continuing LiDAR MAPPO with far-side starts

The [aligned WAIT study](wait-aligned-training.md) produced three
64-update checkpoints. The policy received no update past 20.01%
team coverage on the previous training rollouts. This continuation
uses the same actor, critic, optimizer states and navigation settings.
It adds training starts in the room beyond a divider so the policy
can observe and act on frontiers there without first having to
negotiate the opening.

Each seed continues for four 108 s episodes. Hu-aligned and
Hu Layout C keep their original starts. Offset pocket and Divided
rooms put all three robots on the far side. Both far-side worlds
are reserved for training in this stage. The scanner builds an empty
map from each new start. There is no prefilled map or forced crossing.
The runner checks spawn clearance against the simulation geometry
and compares recorded initial positions with the frozen spawn poses.
Each episode contributes four 12-transition updates, for 16 extra
updates and 192 team transitions per seed.

The frozen evaluation pairs the 64- and 80-update checkpoints on
Staggered pocket and Offset switchback with the same 120 s horizon
and six evaluation seed blocks as the earlier study. It re-evaluates
the 64-update checkpoints, with launch order alternating. Neither
evaluation world contributes training samples. A second audit checks
checkpoint ancestry, optimizer state, map hashes and completed
rollouts. Final coverage, reaching 90% and 97%, successful crossings
and WAIT preference are recorded for each run.

The comparison estimates the effect of continuing training with the
mixed starts. A north-start-only 80-update control would be needed
to isolate the contribution of the far-side starts from the additional
training budget.

## Reproduce

Build and source the ROS workspace through patch 32, then supply
the completed aligned run directory containing the audited
64-update checkpoints.

```sh
python3 scripts/run_wait_aligned_training.py curriculum "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py curriculum "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_wait_aligned_training.py curriculum "$RUNS" "$ANALYSIS"
```

The [experiment manifest](../ros_gazebo/experiments/2026-11-30-wait-curriculum/experiment_manifest.json)
records the frozen schedule, source tree and input hashes.

## Completed training

All 12 episodes passed the per-run audit. Each of the three
lineages reached 80 updates. The exported tables record each
rollout, checkpoint hash and its relation to the audited
64-update starting point.

| Starting region | Updates | Mean coverage at update | Highest coverage at update | Updates above the earlier maximum of 20.01% |
| --- | ---: | ---: | ---: | ---: |
| Original starts | 24 | 12.08% | 18.45% | 0 |
| Far-side starts | 24 | 37.18% | 48.46% | 24 |

Coverage is measured within each training world. The difference
describes the experience the actor received under the mixed-start
protocol. The paired evaluation tests whether it helps when all
robots start before the divider on layouts absent from training.

[Training episodes and update records](../ros_gazebo/experiments/2026-11-30-wait-curriculum/training/).
