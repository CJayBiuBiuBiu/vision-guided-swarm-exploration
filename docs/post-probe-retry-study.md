# Robot-local goal cooldown after an opening probe

In the [opening execution study](opening-execution-study.md),
robot 2 crossed the divider on seed 84011. The next 17 assigned
goals all ended on WAIT. Fourteen selected the same target.
The median front laser clearance in the repeated-selection
period was 0.202 m and the median published forward speed
was 0.00062 m/s.

Patch 36 reuses the [WAIT retry memory](wait-retry-study.md) for
plain WAIT cancellations in the 60 s after the same robot
completes an opening probe. An attempt must end in its first
3 s with a fresh clearance at or below 0.25 m. Two qualifying
attempts within 6 s and 0.40 m of one another start a 5 s
cooldown within 0.40 m of the latest target. During that
period the policy mask and the coordinator's assignment
checks exclude nearby goals for that robot. Its teammates
retain their normal frontier eligibility. The gate expires.
The speed shield and WAIT cancellation continue to apply.

The observation arm records the same eligibility and
proposed cooldowns. The intervention arm enforces them.
Both use the short 0.85 m probe, the same frozen LiDAR MAPPO
and DDPG weights, and a 120 s budget. The cases are seeds
84011 and 84000 with alternating arm order. The archive
includes the exact input hashes.

## Archived replay

The seed 84011 log contained 13 eligible WAITs after the probe
and six cooldown opportunities. Ten archived assignments
fell inside a replayed cooldown. The replay follows the
recorded robot trajectory and action sequence. It measures
eligibility on that sequence.

[Archived replay](../ros_gazebo/experiments/2026-12-03-post-probe-retry/replay.json)
· [Frozen paired protocol](../ros_gazebo/experiments/2026-12-03-post-probe-retry/experiment_manifest.json).

## Paired results

All four runs passed the second audit.

| Seed | Observe coverage | Cooldown coverage | Observe first crossing | Cooldown first crossing | Enforced windows |
| --- | ---: | ---: | ---: | ---: | ---: |
| 84011 | 50.55% | 56.17% | No crossing | 72.00 s | 4 |
| 84000 | 54.53% | 87.45% | 115.00 s | 44.00 s | 0 |

No run reached 90%. On seed 84000 the cooldown did not
activate. On seed 84011 the intervention crossed before the
first cooldown and the observe arm never crossed. This leaves
no pair with comparable exposure after a crossing.

The enabled 84011 run added 3.85 coverage points during the
first 30 s beyond the divider. After each enforced window
began, the next assigned point was 1.41–1.61 m away from the
cooled target. The team gained no coverage after the first
window began at 97.75 s. In the navigation samples between
98 s and 119 s on the ROS clock, robot 2's median front
clearance was 0.201 m and the median published forward speed
was 0.00053 m/s. The robot stayed close to the same position
while the allocator assigned different targets. This case
shows that the cooldown can change assignments while the
low-clearance motion problem persists. The enabled case
recorded two LiDAR near-collision threshold events.

[Coverage curves and per-run diagnostics](../ros_gazebo/experiments/2026-12-03-post-probe-retry/analysis/).

## Reproduce

Use experiment runner revision `3b23724`. Prepare through patch
36. Build and source that workspace.
Set `ARCHIVED_TRACE` to the decisions trace from the short arm
on seed 84011 in the opening execution study.

```sh
python3 scripts/replay_post_probe_retries.py "$ROS_PROJECT" "$ARCHIVED_TRACE" "$REPLAY_JSON"
python3 scripts/run_wait_aligned_training.py opening_exit_retry "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_exit_retry "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_opening_probe.py "$RUNS" "$ANALYSIS"
python3 scripts/plot_opening_probe.py "$RUNS" "$ANALYSIS/coverage.pdf"
```
