# Short goal commitment in MAPPO

In the [cancellation replay](wait-progress-exposure.md), one trial consumed 189 active-target WAIT actions within two seconds of assignment. The recorded waypoints and clearance were fresh, but none of the cancellations had the movement and route-progress evidence required by the existing rule. This study tests whether a brief execution window gives those assignments time to produce motion.

The coordinator can suppress WAIT for up to 2.25 seconds after a goal is set. It checks that the robot has an active goal outside the arrival threshold, has fresh laser clearance above 0.25 m, can still plan a corner-aware route, and is free to move after recovery. The shared observation adapter applies the same action mask during MAPPO training and inference. The robot's existing speed shield still governs motion. The default setting is zero seconds.

## Paired check

Both arms resume the same 64-update checkpoint from training seed 62601. Each receives four updates in one 108-second Hu layout C episode. The arms share the starting model, LiDAR cue, low-level controller and episode seeds. Each trained actor then runs in one 120-second Offset Switchback trial on the same evaluation seed. This single pair checks whether the rule reaches the training and inference policies.

Each masked observation records its robot, goal, clearance, age and timestamp. The audit joins consumed masks to training decisions and inference actions by robot and observation timestamp. It reports emitted and consumed mask counts separately, so an enabled arm with no eligible observations can be identified.

The first commitment training run logged ten CONTINUE actions and three selections of the current frontier on masked observations. The observation adapter permits both action types. The initial audit accepted only CONTINUE, so it stopped the queue after Gazebo had completed the training run. The [audit revision](../ros_gazebo/experiments/2026-12-08-goal-commitment-smoke/audit_revision_manifest.json) preserves the original plan and recovers that run with its existing checkpoint. The corrected audit still rejects WAIT on a masked observation.

## Results

Both training runs and both evaluation runs passed the corrected audit. The enabled policy chose CONTINUE on all 57 masked evaluation decisions. Cancellations before two seconds of goal age fell from 107 to 3.

Coverage at the last sample by 120 seconds fell from 63.77% to 50.99%. Stuck reports and recovery attempts rose from zero to five each. Both runs recorded zero near-collision threshold entries and ended below 90% coverage. The comparison measures the combined effect of the rule during training and deployment on one seed. It confirms that delaying cancellation changes policy behavior and leaves the cause of the increase in stalls open.

[Evaluation data and checkpoint hashes](../ros_gazebo/experiments/2026-12-08-goal-commitment-smoke/evaluation_at_120_s.json)

## Reproduce

Use the prepared ROS source at the tree hash in the [experiment manifest](../ros_gazebo/experiments/2026-12-08-goal-commitment-smoke/experiment_manifest.json). Build and source the ROS workspace. Set `ALIGNED_RUNS` to the prior aligned training output, `RGB` to the checkpoint required by the shared runner and `RUNS` to a fresh output directory. The manifest records the input hashes.

```sh
python3 scripts/run_wait_aligned_training.py goal_commitment_smoke \
    "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py goal_commitment_smoke \
    "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
```

Use `--plan-only` to verify inputs and record the schedule. Formal runs acquire the shared Gazebo lock. To replay the existing frozen output with the corrected audit, append `--recover-audit` to the audit command.
