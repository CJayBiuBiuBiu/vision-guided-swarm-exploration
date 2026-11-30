# LiDAR MAPPO with matching WAIT execution

The deployed checkpoint put WAIT ahead of CONTINUE on 181 of 183
recent decisions where these were the two available actions. The
previous trainer cleared its high-level target on WAIT, while the
local controller could keep following its last waypoint. This study
uses explicit waypoint cancellation during training and frozen-policy
evaluation.

The protocol trains and deploys with LiDAR for both policy inputs and
frontier scores. Both phases use the same corner-aware A* planner,
frontier release rule, near-goal tracker, speed shield and plain WAIT
cancellation. The policy receives a regular observation when the
candidate frontier set is empty. That preserves transitions through
stalls and does not declare completion. In training, the simulator's
coverage supplies the reward. Both policy adapters omit reference
coverage from the model input. The fixed-horizon navigation loop uses
observed free area, with coverage-based completion disabled.

## Evaluation protocol

The smoke stage runs two 108 s training episodes, one on each layout,
then evaluates the eight-update checkpoint and its archived control
for 65 s on a reserved map. Its purpose is to verify the action
semantics, reward and checkpoint chain.

The formal stage uses three independent training seeds and alternates
Hu-aligned and Hu Layout C across 16 episodes per seed. Each episode
collects four 12-transition updates. The frozen 32- and 64-update
checkpoints are evaluated at 120 s on staggered pocket and offset
switchback, neither of which is used for training. Each case also
evaluates the matching seed's archived 32-update LiDAR checkpoint.
The archived and aligned checkpoints differ in training layout,
rollout timing and WAIT execution, so this comparison measures the
combined training protocol. The aligned 32-to-64 comparison isolates
the budget within that protocol.

The evaluation records final coverage, time to 90% and 97%, crossing
counts and WAIT preference when both WAIT and CONTINUE are available.
The three pairs per map provide an initial estimate of repeatability.

## Reproduce

Build and source the ROS workspace through patch 32. Supply the raw
`update_32` directory from the earlier matched training extension as
`LEGACY_OUTPUT`. The runner checks all baseline checkpoint hashes.
The shared Gazebo lock serializes the protocol.

```sh
python3 scripts/run_wait_aligned_training.py smoke "$ROS_PROJECT" "$LEGACY_OUTPUT" "$RGB" "$SMOKE"
python3 scripts/run_wait_aligned_training.py smoke "$ROS_PROJECT" "$LEGACY_OUTPUT" "$RGB" "$SMOKE" --audit-only
python3 scripts/run_wait_aligned_training.py formal "$ROS_PROJECT" "$LEGACY_OUTPUT" "$RGB" "$RUNS"
python3 scripts/summarize_wait_aligned_training.py formal "$RUNS" "$ANALYSIS"
```

## Smoke results

Both training episodes reached the fixed horizon and supplied the
expected four updates each. The trainer verified the parent tensor
fingerprint on the second episode. A second audit verified all four
runs. In the launch logs, the local controllers acknowledged each
of the 32 waypoint cancellations caused by a training WAIT and
each of the 61 caused by an evaluation WAIT.

| Checkpoint | 65 s coverage | WAIT selected when only WAIT and CONTINUE were available |
| --- | ---: | ---: |
| Archived LiDAR, 32 updates | 51.44% | 6/6 |
| Aligned LiDAR, 8 updates | 43.62% | 6/6 |

Both runs stayed on the spawn side of the divider. This smoke
confirms the execution path on one reserved map and cannot estimate
a coverage improvement across training budgets.

Earlier diagnostic attempts remain archived. One used the old
launch default with the speed shield off. Another showed that a
temporarily empty frontier set stopped the observation stream and
prevented the trainer from reaching its update count. The accepted
protocol enables the shield in both phases and fixes the empty
frontier arrays and observation flow.

The [smoke tables and formal manifest](../ros_gazebo/experiments/2026-11-30-wait-aligned-training/)
record the accepted inputs and results.

## Completed formal training

All 48 episodes completed and passed the per-run audit. Each
seed produced 64 updates and 768 team transitions. An independent
file check verified every checkpoint SHA-256 and its predecessor
against the frozen manifest. The final coverage column is the
mean across all 16 training episodes for each seed.

| Training seed | Mean final coverage | Best final coverage | Highest coverage at an update |
| --- | ---: | ---: | ---: |
| 62600 | 13.97% | 19.26% | 17.72% |
| 62601 | 13.25% | 19.00% | 17.58% |
| 62602 | 13.98% | 21.47% | 20.01% |

The coordinator recorded 1,220 active goals ending on WAIT and
110 goals reached. The median WAIT cancellation age was 1.50 s.
Of the cancellations, 953 occurred before three seconds and 666
had a fresh lidar clearance value above 0.25 m at that time.
This clearance threshold alone does not establish that the overall
route was safe or that extending the goal would have improved
coverage. No update sampled past 20.01% team coverage, so this
training batch provided little evidence about late exploration.

The [training episodes, update logs and checkpoint audit](../ros_gazebo/experiments/2026-11-30-wait-aligned-training/formal_training/)
record the completed training stage. The matched frozen evaluation
tests the saved checkpoints independently of the training traces.

## Completed frozen evaluation

All 18 runs reached 120 simulation seconds and passed the second
audit. Both new checkpoints matched the hashes of the corresponding
training outputs. The table pools six matched cases per checkpoint
across the two reserved layouts.

| Checkpoint | Mean coverage | Highest coverage | Runs crossing the divider | Runs reaching 90% | WAIT preferred when the only options were WAIT and CONTINUE |
| --- | ---: | ---: | ---: | ---: | ---: |
| Archived 32 updates | 54.87% | 60.13% | 4/6 | 0/6 | 44/44 |
| Aligned 32 updates | 50.05% | 60.49% | 2/6 | 0/6 | 32/32 |
| Aligned 64 updates | 61.25% | 80.18% | 4/6 | 0/6 | 39/59 |

Within the aligned protocol, the 64-update checkpoint gained 11.20
coverage percentage points on average over the 32-update checkpoint.
Four cases improved. Both cases for training seed 62601 tied and
stayed on the spawn side. The 64-update checkpoint led the archived
control in four of six cases and matched its total crossing count.
The two training protocols differ in several settings, which limits
attribution of the archived-control difference.

The lower WAIT fraction at 64 updates came entirely from seed 62602.
It chose CONTINUE on all 20 opportunities across its two cases.
The other two seeds still chose WAIT on all 39 opportunities in
that same action state. This supports further work on goal retention
and training across the divider. No configuration reached 90% or
97% within 120 seconds.

[Run-level metrics, paired differences and coverage figures](../ros_gazebo/experiments/2026-11-30-wait-aligned-training/formal_evaluation/).
