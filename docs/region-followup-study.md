# Region follow-up after opening probes and local recovery

An opening probe can reach its target without sustained exploration of the area beyond it. The paired [recovery retest](recovery-window-retest.md) also showed that more completed recoveries can coincide with less coverage over 120 simulation seconds.

The experimental `region_followup_mode:=on` option starts a window after a completed opening probe or a recovery that clears the existing displacement threshold. It uses local scan-map frontiers within 2.8 m of the trigger position. After an opening probe, candidates must lie beyond the inferred opening plane. The coordinator excludes candidates within 1.2 m of a teammate's current goal and reserves eligible neighbouring frontiers while the chosen goal is active. It ranks goals by unknown-corridor cell count per estimated travel second. The estimate includes the length of a corner-aware A* route through observed free cells plus the initial turn and allows the frontier cell itself as the endpoint. The existing waypoint controller applies the LiDAR velocity guard. The window expires at 20 seconds or the evaluation horizon and allows up to three goals. It also releases the region if no feasible candidate remains, the route is blocked or no 0.15 m improvement in remaining route length occurs within five seconds.

The [frozen plan](../ros_gazebo/experiments/2026-12-03-region-followup/experiment_manifest.json) alternates the arm order across seeds 84011, 84000 and 84021. Both arms use the same 64-update LiDAR MAPPO checkpoints and DDPG actor, the same two evaluation layouts, 120 simulation seconds, the 0.85 m opening probe, and the original recovery entry from the previous comparison. Map coverage uses the fixed per-layout reference mask. Region selection uses the observed grid. The plan compares terminal coverage, the fraction of runs reaching 90%, crossing time, coverage in the first 30 seconds after crossing where observable, and near-collision events. Goal logs identify activations, retained targets and release causes.

## Results

All six runs completed the 120-second horizon and passed the input, decision, collision guard and waypoint audits. The controller's displacement threshold for arming a recovery window was 0.15 m in both arms. The previous study also reported the stricter 0.65 m physical escape criterion. These thresholds measure different events. The archived experiment amendments correct the waypoint lookahead replay and use the recorded controller threshold to verify triggers. Both repairs rechecked the finished runs in place.

| Evaluation seed | Control coverage | Region coverage | Difference | Control first crossing | Region first crossing |
| --- | ---: | ---: | ---: | ---: | ---: |
| 84000 | 81.07% | 62.76% | −18.31 pp | 39.25 s | 96.50 s |
| 84011 | 56.06% | 47.69% | −8.37 pp | 114.75 s | None |
| 84021 | 50.66% | 50.66% | 0.00 pp | None | None |
| Mean | 62.60% | 53.70% | −8.89 pp | | |

The enabled arm started seven windows after local recovery and reached six of its seven region goals. No opening probe reached its goal in either arm, so these trials could only exercise the recovery trigger. Five of the seven windows eventually ran out of feasible goals. Seed 84011 never activated the region controller. On seed 84000 the control crossed before the enabled run's first activation. Its next 30 seconds added 16.26 coverage points and the enabled run had less than 30 seconds left when it eventually crossed. Seed 84021 covered the starting side earlier with region follow-up and finished at the same coverage. The two arms each logged one LiDAR near-collision event. Both had zero issued waypoints through observed occupied cells. No run reached 90%.

The evidence supports keeping the region option off by default. The coverage gap includes differences in crossing that appeared before region follow-up could act. Each arm has one run per seed, and the triggered windows show concurrent team coverage. The evidence does not isolate an effect of continuing in a newly entered room. The follow-up experiment should start from matched poses beyond a verified opening and vary only the region controller. A separate end-to-end test should measure whether the robots can reliably reach those poses on unseen layouts.

[Coverage curves](../ros_gazebo/experiments/2026-12-03-region-followup/analysis/coverage.pdf) and [per-run diagnostics](../ros_gazebo/experiments/2026-12-03-region-followup/analysis/run_diagnostics.csv).

## Reproduce

Prepare through patch 40 and source the built ROS workspace. Use the audited 64-update training root as `ALIGNED_RUNS`. For the original frozen run directory, append `--recover-probe-audit` to either runner invocation to verify its published amendments.

```sh
python3 scripts/run_wait_aligned_training.py opening_region_followup "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_region_followup "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_opening_probe.py "$RUNS" "$ANALYSIS"
python3 scripts/plot_opening_probe.py "$RUNS" "$ANALYSIS/coverage.pdf"
```
